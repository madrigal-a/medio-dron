// =====================================================================
//  Medio dron — CONTROL DE ALTURA con PID
//  ESP32 DevKit + BNO055 + VL53L0X + 2 ESC por PWM
//
//  Cómo funciona (una vuelta del lazo, 100 veces por segundo):
//    1. sensores:   IMU (100 Hz) y ToF (~30 Hz)
//    2. estimador:  filtro de Kalman [altura, velocidad]
//                   - PREDICE con la aceleración vertical de la IMU (rápida)
//                   - CORRIGE con la distancia del ToF cuando llega (lenta pero sin deriva)
//    3. control:    PID sobre la altura estimada → corrección en µs
//                   gas = gas de hover + PID
//    4. mezclador:  EscMixer manda el mismo gas a los dos motores (el roll va después)
//    5. seguridad:  latido de la compu, ángulo, ToF perdido, techo del riel
//
//  Librería del equipo usada SIN cambios (lib/control_core):
//    bicopter::PidController  — PID con derivada filtrada sobre la medición y anti-windup
//    bicopter::Kalman1D       — Kalman de 2 estados [posición, velocidad]
//    bicopter::EscMixer       — mezcla empuje + torque y limita el PWM
//
//  Comandos por USB (115200, una línea por comando):
//    a          armar (2 s en 0 %)              s / Enter   PARO
//    m 40       gas manual al 40 % (lazo abierto, para probar o buscar el hover)
//    z 80       sube y se mantiene a 80 mm (despega solo si está abajo)
//    baja       aterrizaje suave                + / -       ±1 % en manual, ±10 mm en altura
//    hover 45   gas de hover estimado (%)       max 60      tope de gas (%)
//    wn 3 | zeta 1 | kifac 0.1   ganancias por modelo
//    kp 2 | ki 0.5 | kd 1        ganancias a mano (en µs por mm, µs por mm·s, µs por mm/s)
//    auto       regresar a ganancias por modelo
//    cero | eje | hz 400 | tof 33 | v 20 | ver | i2c
//    k          "latido": la compu lo manda cada 100 ms; si deja de llegar 0.5 s → PARO
// =====================================================================
#include <Arduino.h>
#include "config.h"
#include "pid_controller.h"
#include "kalman_1d.h"
#include "esc_mixer.h"
#include "motores.h"
#include "sensores.h"

using namespace bicopter;

// ---------------- MODOS ----------------
enum class Modo : uint8_t {
  PARADO,      // desarmado, motores en 1000 µs
  ARMADO,      // armado, gas 0 %
  MANUAL,      // gas fijo que manda la compu (lazo abierto)
  DESPEGUE,    // sube el gas poco a poco hasta que el carrito se levanta (aprende el hover)
  ALTURA,      // PID de altura activo
  ATERRIZAJE   // PID con el setpoint bajando hasta el piso, luego PARO
};
const char* nombreModo(Modo m) {
  switch (m) {
    case Modo::PARADO: return "PARADO";
    case Modo::ARMADO: return "ARMADO";
    case Modo::MANUAL: return "MANUAL";
    case Modo::DESPEGUE: return "DESPEGUE";
    case Modo::ALTURA: return "ALTURA";
    case Modo::ATERRIZAJE: return "ATERRIZAJE";
  }
  return "?";
}

// ---------------- OBJETOS ----------------
SensorState sensor;            // estructura del equipo: z_mm, theta_deg, omega_dps, ...
DatosExtra extra;              // aceleración vertical, inclinación, ...
ControlCommand salida;         // estructura del equipo: esc_left_us, esc_right_us, armed

PidController pidAltura;       // de la librería del equipo
Kalman1D kfAltura(KF_Q_POS, KF_Q_VEL, KF_R_TOF);
EscMixer mezclador(PWM_SAFE_MAX_US, false);   // límites del mezclador apagados: la seguridad
                                              // de abajo usa nuestro cero de altura y ángulo
                                              // (el del mezclador cortaba con z < 0, y el ToF
                                              // da −1..−3 mm de ruido en el piso)

// ---------------- ESTADO ----------------
Modo modo = Modo::PARADO;
uint32_t armadoEn = 0, ultimoLatido = 0;
bool kfIniciado = false;

float hoverUs = HOVER_US_INICIAL;  // µs arriba de 1000 que sostienen el carrito
float gasManualUs = 0;             // µs arriba de 1000 en modo MANUAL
float manualM1Us = -1, manualM2Us = -1;  // MANUAL por motor ("m1"/"m2"); −1 = usar gasManualUs
float trimUs = 0;                  // compensación: +trim al motor 1, −trim al motor 2 (torque del mezclador)
float gasDespegueUs = 0;           // µs arriba de 1000 durante el despegue
float zMaxDespegue = 0;            // m: altura máxima vista durante el despegue (diagnóstico)
bool usarAcel = KF_USAR_ACEL;      // el Kalman usa la aceleración de la IMU ("acel 1" / "acel 0")

// Ruido del Kalman según si usa o no el acelerómetro
void ajustarKalman() {
  kfAltura.set_noise(KF_Q_POS, usarAcel ? KF_Q_VEL : KF_Q_VEL_SIN_ACEL, KF_R_TOF);
}
float gasUs = 0;                   // µs arriba de 1000 que se mandan (antes del mezclador)
uint16_t maxUs = PWM_SAFE_MAX_US;  // tope total en µs (1000 + gas máximo)

float zObjetivo = 0;               // m: la altura que pidieron
float zRef = 0;                    // m: setpoint que sigue al objetivo a Z_VEL_M_S (rampa)
PidOutput ultimoPid{0, 0, 0, 0, 0};

// Ganancias
float wn = WN_ALTURA, zeta = ZETA_ALTURA, kiFactor = KI_FACTOR;
bool gananciasAMano = false;
PidGains gan{0, 0, 0, 0};

int lineasPorSeg = 20;

// =====================================================================
//  GANANCIAS POR MODELO (asignación de polos)
//  Planta cerca del hover:  z'' = b·Δu   con  b = 2·g / u_hover
//  Lazo cerrado con PID:  s² + b·Kd·s + b·Kp = s² + 2ζωn·s + ωn²
//    →  Kp = ωn²/b     Kd = 2ζωn/b     Ki = Kp·ωn·kiFactor
//  (Es la misma fórmula de bicopter::synthesize_pid_gains con amortiguamiento b = 0,
//   pero aquí ζ y Ki se pueden elegir libremente.)
//  Unidades: error en METROS, salida en µs.
// =====================================================================
void calcularGanancias() {
  if (gananciasAMano) return;
  float b = 2.0f * G / hoverUs;                 // (m/s²) por µs
  gan.kp = wn * wn / b;                         // µs por m
  gan.kd = 2.0f * zeta * wn / b;                // µs por (m/s)
  gan.ki = gan.kp * wn * kiFactor;              // µs por (m·s)
  gan.d_filter_tau = 1.0f / (12.0f * wn);       // filtro de la derivada (igual que el equipo)
  pidAltura.set_gains(gan);
}

void imprimirGanancias() {
  Serial.printf("# Ganancias (%s): Kp %.3f us/mm  Ki %.3f us/(mm*s)  Kd %.3f us/(mm/s)  | wn %.2f zeta %.2f kifac %.2f hover %.1f %%\n",
    gananciasAMano ? "a mano" : "por modelo", gan.kp / 1000, gan.ki / 1000, gan.kd / 1000,
    wn, zeta, kiFactor, hoverUs / 10.0f);
}

// =====================================================================
//  PARO Y CAMBIOS DE MODO
// =====================================================================
void paro(const char* motivo) {
  bool estaba = modo != Modo::PARADO;
  modo = Modo::PARADO;
  gasUs = gasManualUs = gasDespegueUs = 0;
  manualM1Us = manualM2Us = -1;
  mezclador.set_state(ArmState::DISARMED);
  salida = ControlCommand{};                 // 1000 µs, desarmado
  motoresEscribir(PWM_MIN_US, PWM_MIN_US);
  pidAltura.reset();
  if (estaba) Serial.printf("PARO: %s\n", motivo);
}

// Altura máxima que se puede pedir: la menor entre Z_MAX_REF_M y (techo − margen).
float alturaMaxima() {
  float porTecho = extra.alturaMaxMm / 1000.0f;
  return constrain(porTecho, 0.0f, Z_MAX_REF_M);
}

bool listoParaGas() {
  if (modo == Modo::PARADO) { Serial.println("# Primero arma con 'a'"); return false; }
  if (millis() - armadoEn < 2000) { Serial.println("# Espera: armando (2 s en 0 %)"); return false; }
  return true;
}

// Pasa a control de altura SIN brinco: el gas actual se toma como hover y se arranca desde la altura actual.
void entrarAltura(float gasActualUs) {
  hoverUs = constrain(gasActualUs, 100.0f, (float)(maxUs - PWM_MIN_US));
  calcularGanancias();
  pidAltura.reset();
  zRef = kfAltura.pos();
  modo = Modo::ALTURA;
}

// =====================================================================
//  SEGURIDAD (cada vuelta, solo si está armado)
// =====================================================================
// Tiempo transcurrido desde 'desde' en ms. Con signo: si 'desde' es un poquito MÁS NUEVO que la
// hora usada (pasa cuando llega un dato en la misma vuelta), da 0 en vez de un número gigante.
int32_t msDesde(uint32_t desde) {
  int32_t d = (int32_t)(millis() - desde);
  return d < 0 ? 0 : d;
}

void revisarSeguridad() {
  if (modo == Modo::PARADO) return;
  if (msDesde(ultimoLatido) > (int32_t)WATCHDOG_MS) { paro("sin latido de la compu (¿se cerró el programa o el USB?)"); return; }
  if (!sensor.imu_ok) { paro("se perdió la IMU"); return; }
  if (extra.inclinacion > ANGLE_CUTOFF_DEG) { paro("brazo inclinado más del corte"); return; }
  bool volando = modo == Modo::DESPEGUE || modo == Modo::ALTURA || modo == Modo::ATERRIZAJE;
  if (volando && msDesde(extra.tofUltimoMs) > (int32_t)TOF_PERDIDO_MS) { paro("sin lecturas del ToF"); return; }
  if (extra.distTechoMm >= 0 && extra.distTechoMm < TECHO_CORTE_MM) { paro("muy cerca del techo"); return; }
  if (sensor.z_mm > alturaMaxima() * 1000 + 30) { paro("subió más de la altura máxima"); return; }
}

// =====================================================================
//  LAZO DE CONTROL (cada dato nuevo de la IMU, ~100 Hz)
// =====================================================================
void lazoControl(float dt) {
  // ---- 1) Estimador de altura (Kalman) ----
  if (!kfIniciado && extra.tofNuevo) { kfAltura.reset(sensor.z_mm / 1000.0f, 0); kfIniciado = true; }
  // El acelerómetro tiene un error fijo pequeño (bias). El Kalman de 2 estados no lo puede
  // estimar y lo integraría (la altura se corre varios mm). Se mide en el piso: sin gas la
  // aceleración real es 0, así que lo que marque es puro bias (promedio lento, ~1 s).
  static float azBias = 0;
  if (modo == Modo::PARADO || modo == Modo::ARMADO) azBias += 0.01f * (extra.azVertical - azBias);
  float az = usarAcel ? extra.azVertical - azBias : 0.0f;   // "acel 0": Kalman solo con el ToF

  if (kfIniciado) {
    kfAltura.predict(az, dt);                                  // predice con el acelerómetro
    if (extra.tofNuevo) kfAltura.update(sensor.z_mm / 1000.0f); // corrige con el ToF
  } else if (modo == Modo::DESPEGUE || modo == Modo::ALTURA || modo == Modo::ATERRIZAJE) {
    paro("todavía no hay lectura del ToF"); return;
  }
  float z = kfAltura.pos();

  // ---- 2) Según el modo, calcula el gas ----
  switch (modo) {
    case Modo::PARADO:
    case Modo::ARMADO:
      gasUs = 0;
      break;

    case Modo::MANUAL:
      gasUs = gasManualUs;
      break;

    case Modo::DESPEGUE: {
      // Sube el gas despacio. En cuanto el carrito se separa del piso, ese gas ≈ hover.
      gasDespegueUs += DESPEGUE_RAMPA_US_S * dt;
      gasUs = gasDespegueUs;
      // Diagnóstico: cada 0.5 s imprime cómo va, y guarda la altura máxima alcanzada.
      static uint32_t tReporte = 0;
      zMaxDespegue = max(zMaxDespegue, max(z, sensor.z_mm / 1000.0f));
      if (millis() - tReporte >= 500) {
        tReporte = millis();
        Serial.printf("# despegue: gas %.1f %% | z Kalman %.1f mm | z ToF %.0f mm | brazo %.1f grados | inclinación %.1f\n",
                      gasDespegueUs / 10, z * 1000, sensor.z_mm, extra.brazoCalibrado ? sensor.theta_deg : NAN, extra.inclinacion);
      }
      // Se detecta con el ToF DIRECTO (medición real), además del Kalman: con los motores
      // vibrando, el acelerómetro mete error y el Kalman puede quedarse abajo de la altura real.
      if (z > DESPEGUE_Z_M || sensor.z_mm / 1000.0f > DESPEGUE_Z_M) {
        kfAltura.reset(sensor.z_mm / 1000.0f, 0);   // arranca el control desde la altura real
        Serial.printf("# DESPEGUE a %.1f %%: hover aprendido = %.1f %%\n",
                      gasDespegueUs / 10.0f, HOVER_APRENDIDO * gasDespegueUs / 10.0f);
        entrarAltura(HOVER_APRENDIDO * gasDespegueUs);
      } else if (PWM_MIN_US + gasDespegueUs >= maxUs) {
        Serial.printf("# El despegue llegó al tope (%.1f %%) y la altura máxima fue %.1f mm (hacían falta %.0f mm)\n",
                      gasDespegueUs / 10, zMaxDespegue * 1000, DESPEGUE_Z_M * 1000);
        paro("no despega con el tope de gas (sube 'max' o revisa la batería)");
      }
      break;
    }

    case Modo::ALTURA:
    case Modo::ATERRIZAJE: {
      // El setpoint se acerca al objetivo a velocidad limitada (sin escalones bruscos)
      float paso = Z_VEL_M_S * dt;
      zRef += constrain(zObjetivo - zRef, -paso, paso);

      // PID de la librería del equipo: setpoint y medición en metros, salida en µs.
      // Límites de la corrección: no bajar de la mitad del hover (se caería) ni pasar el tope.
      float uMin = -0.5f * hoverUs;
      float uMax = (float)(maxUs - PWM_MIN_US) - hoverUs;
      ultimoPid = pidAltura.step(zRef, z, dt, uMin, uMax);
      gasUs = hoverUs + ultimoPid.u;

      if (modo == Modo::ATERRIZAJE && zRef <= 0.001f && z < ATERRIZADO_M) paro("aterrizó");
      break;
    }
  }

  // ---- 3) Mezclador: empuje + torque ----
  //   motor 1 = 1000 + empuje + torque     motor 2 = 1000 + empuje − torque
  //   torque = trim (compensa que un lado empuja más). Después aquí entra el PID de roll.
  //   En MANUAL por motor ("m1"/"m2") el empuje y el torque salen de los dos valores pedidos.
  if (modo != Modo::PARADO) {
    float empuje = gasUs, torque = (gasUs > 0) ? trimUs : 0.0f;   // sin gas no se aplica trim
    if (modo == Modo::MANUAL && (manualM1Us >= 0 || manualM2Us >= 0)) {
      float u1 = manualM1Us >= 0 ? manualM1Us : 0, u2 = manualM2Us >= 0 ? manualM2Us : 0;
      empuje = (u1 + u2) / 2;  torque = (u1 - u2) / 2;
    }
    EscCommand c = mezclador.mix(empuje, torque, sensor.theta_deg, sensor.z_mm / 10.0f);
    salida.esc_left_us = c.pwm_left_us;
    salida.esc_right_us = c.pwm_right_us;
    salida.armed = true;
    motoresEscribir(salida.esc_left_us, salida.esc_right_us);
  }
}

// =====================================================================
//  TELEMETRÍA (CSV)
// =====================================================================
void imprimirCabecera() {
  Serial.println("t_ms,modo,z_obj,z_ref,z_tof,z_kf,vz_kf,u_us,p_us,i_us,d_us,hover_us,brazo,w_brazo,armado,imu_hz,tof_hz,u2_us,trim_us");
}
void imprimirTelemetria() {
  Serial.printf("%lu,%d,%.1f,%.1f,%.0f,%.1f,%.1f,%d,%.1f,%.1f,%.1f,%.0f,%.2f,%.2f,%d,%.0f,%.0f,%d,%.0f\n",
    (unsigned long)millis(), (int)modo, zObjetivo * 1000, zRef * 1000, sensor.z_mm,
    kfAltura.pos() * 1000, kfAltura.vel() * 1000, salida.esc_left_us,
    ultimoPid.p_term, ultimoPid.i_term, ultimoPid.d_term, hoverUs,
    extra.brazoCalibrado ? sensor.theta_deg : NAN, extra.brazoCalibrado ? sensor.omega_dps : NAN,
    modo != Modo::PARADO ? 1 : 0, extra.imuHz, extra.tofHz, salida.esc_right_us, trimUs);
}
void imprimirEstado() {
  Serial.printf("# Modo %s | IMU %s ToF %s | PWM %lu Hz | tope %.1f %% | hover %.1f %% | z obj %.0f mm\n",
    nombreModo(modo), sensor.imu_ok ? "OK" : "NO", sensor.tof_ok ? "OK" : "NO",
    (unsigned long)motoresFrecuencia(), (maxUs - PWM_MIN_US) / 10.0f, hoverUs / 10.0f, zObjetivo * 1000);
  Serial.printf("# Techo a %d mm (ToF mirando arriba) → altura máxima que se puede pedir: %.0f mm\n",
    extra.distTechoMm, alturaMaxima() * 1000);
  imprimirGanancias();
}

// =====================================================================
//  COMANDOS
// =====================================================================
void procesar(String c) {
  c.trim(); c.toLowerCase();
  ultimoLatido = millis();                    // cualquier línea cuenta como latido
  if (c == "k") return;
  if (c.length() == 0 || c == "s" || c == "paro") { paro("manual"); return; }

  int sp = c.indexOf(' ');
  String k = sp < 0 ? c : c.substring(0, sp);
  float v = sp < 0 ? NAN : c.substring(sp + 1).toFloat();
  bool hayV = !isnan(v);
  bool parado = modo == Modo::PARADO;

  if (k == "a") {
    if (!parado) { Serial.println("# Ya está armado"); return; }
    modo = Modo::ARMADO; armadoEn = millis();
    mezclador.set_state(ArmState::ARMED);
    Serial.println("# ARMADO. 2 s en 0 %. Luego 'm 30' (manual) o 'z 80' (altura).");
    return;
  }
  if ((k == "m1" || k == "m2") && hayV) {
    if (!listoParaGas()) return;
    if (modo != Modo::MANUAL) { manualM1Us = manualM2Us = 0; }   // el otro motor queda en 0
    else if (manualM1Us < 0) { manualM1Us = manualM2Us = gasManualUs; }
    float us = min(constrain(v, 0.0f, 100.0f) * 10.0f, (float)(maxUs - PWM_MIN_US));
    if (k == "m1") manualM1Us = us; else manualM2Us = us;
    modo = Modo::MANUAL;
    Serial.printf("# MANUAL por motor: M1 %.1f %%  M2 %.1f %%\n", manualM1Us / 10, manualM2Us / 10);
    return;
  }
  if (k == "trim" && hayV) {
    trimUs = constrain(v, -100.0f, 100.0f);
    Serial.printf("# Trim %+.0f us (motor 1 %+.0f, motor 2 %+.0f)\n", trimUs, trimUs, -trimUs);
    return;
  }
  if (k == "m" && hayV) {
    if (!listoParaGas()) return;
    manualM1Us = manualM2Us = -1;                  // los dos motores con el mismo gas
    gasManualUs = constrain(v, 0.0f, 100.0f) * 10.0f;
    if (PWM_MIN_US + gasManualUs > maxUs) { gasManualUs = maxUs - PWM_MIN_US; Serial.printf("# Recortado al tope de %.1f %%\n", gasManualUs / 10); }
    modo = Modo::MANUAL;
    Serial.printf("# MANUAL %.1f %%\n", gasManualUs / 10);
    return;
  }
  if (k == "z" && hayV) {
    if (!listoParaGas()) return;
    if (!extra.brazoCalibrado) Serial.println("# Ojo: brazo sin calibrar (el corte por ángulo sí funciona si hiciste 'cero')");
    zObjetivo = constrain(v / 1000.0f, 0.0f, alturaMaxima());
    if (v / 1000.0f > zObjetivo + 0.0005f)
      Serial.printf("# %.0f mm es demasiado: el techo deja subir hasta %.0f mm\n", v, zObjetivo * 1000);
    if (modo == Modo::ARMADO || (modo == Modo::MANUAL && kfAltura.pos() < DESPEGUE_Z_M)) {
      // En el piso: despegue que aprende el hover
      gasDespegueUs = (modo == Modo::MANUAL) ? max(gasManualUs, DESPEGUE_INICIO * hoverUs) : DESPEGUE_INICIO * hoverUs;
      modo = Modo::DESPEGUE;
      zMaxDespegue = -1;
      Serial.printf("# DESPEGUE desde %.1f %% hacia %.0f mm\n", gasDespegueUs / 10, zObjetivo * 1000);
    } else if (modo == Modo::MANUAL) {
      entrarAltura(gasManualUs);   // ya está en el aire en manual: toma ese gas como hover
      Serial.printf("# ALTURA (desde manual) hacia %.0f mm\n", zObjetivo * 1000);
    } else if (modo == Modo::ATERRIZAJE) {
      modo = Modo::ALTURA;
      Serial.printf("# ALTURA hacia %.0f mm\n", zObjetivo * 1000);
    } else {
      Serial.printf("# Objetivo %.0f mm\n", zObjetivo * 1000);
    }
    return;
  }
  if (k == "baja") {
    if (modo == Modo::ALTURA || modo == Modo::DESPEGUE) {
      if (modo == Modo::DESPEGUE) entrarAltura(gasDespegueUs);
      zObjetivo = 0; modo = Modo::ATERRIZAJE;
      Serial.println("# ATERRIZANDO");
    } else paro("baja");
    return;
  }
  if (k == "+" || k == "-") {
    float d = (k == "+") ? 1 : -1;
    if (modo == Modo::MANUAL) { gasManualUs = constrain(gasManualUs + d * 10, 0.0f, (float)(maxUs - PWM_MIN_US)); Serial.printf("# MANUAL %.1f %%\n", gasManualUs / 10); }
    else if (modo == Modo::ALTURA) { zObjetivo = constrain(zObjetivo + d * 0.01f, 0.0f, alturaMaxima()); Serial.printf("# Objetivo %.0f mm\n", zObjetivo * 1000); }
    return;
  }
  if (k == "hover" && hayV) { hoverUs = constrain(v * 10, 100.0f, 900.0f); calcularGanancias(); imprimirGanancias(); return; }
  if (k == "max" && hayV) {
    maxUs = constrain((int)(PWM_MIN_US + v * 10), (int)PWM_MIN_US, (int)PWM_ABS_LIMIT_US);
    mezclador.set_max_throttle_us(maxUs);
    Serial.printf("# Tope: %.1f %% = %u us\n", (maxUs - PWM_MIN_US) / 10.0f, maxUs);
    return;
  }
  if (k == "wn" && hayV && v > 0)      { wn = v; gananciasAMano = false; calcularGanancias(); imprimirGanancias(); return; }
  if (k == "zeta" && hayV && v > 0)    { zeta = v; gananciasAMano = false; calcularGanancias(); imprimirGanancias(); return; }
  if (k == "kifac" && hayV && v >= 0)  { kiFactor = v; gananciasAMano = false; calcularGanancias(); imprimirGanancias(); return; }
  // A mano: se escriben en µs por MILÍMETRO (más fácil de leer) y se guardan en µs por metro.
  if ((k == "kp" || k == "ki" || k == "kd") && hayV && v >= 0) {
    gananciasAMano = true;
    if (k == "kp") gan.kp = v * 1000; else if (k == "ki") gan.ki = v * 1000; else gan.kd = v * 1000;
    pidAltura.set_gains(gan); imprimirGanancias(); return;
  }
  if (k == "tofinv") {
    if (!parado && modo != Modo::ARMADO) { Serial.println("# Solo sin gas"); return; }
    sensoresInvertirTof(); kfAltura.reset(0, 0); return;
  }
  if (k == "acel" && hayV) {
    usarAcel = v != 0;
    ajustarKalman();
    Serial.printf("# Kalman %s\n", usarAcel ? "con acelerómetro + ToF" : "SOLO con el ToF (sin acelerómetro)");
    return;
  }
  if (k == "auto") { gananciasAMano = false; calcularGanancias(); imprimirGanancias(); return; }
  if (k == "cero") {
    if (!parado && modo != Modo::ARMADO) { Serial.println("# Solo con el carrito abajo y sin gas"); return; }
    sensoresCero(sensor); kfAltura.reset(0, 0); kfIniciado = true; return;
  }
  if (k == "eje") { if (parado) sensoresEje(); else Serial.println("# Desarma primero"); return; }
  if (k == "hz" && hayV) {
    if (!parado) { Serial.println("# Desarma primero"); return; }
    motoresCambiarFrecuencia(constrain((int)v, 50, 490));
    Serial.printf("# PWM a %lu Hz\n", (unsigned long)motoresFrecuencia()); return;
  }
  if (k == "tof" && hayV) { if (parado) sensoresTofBudget(constrain((int)v, 20, 200) * 1000); return; }
  if (k == "v" && hayV) { lineasPorSeg = constrain((int)v, 0, 50); return; }
  if (k == "ver") { imprimirEstado(); return; }
  if (k == "i2c") { sensoresI2c(); return; }
  if (k == "csv") { imprimirCabecera(); return; }
  Serial.printf("# No entendí \"%s\"\n", c.c_str());
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  motoresIniciar(PWM_FREQ_HZ);               // lo primero: 1000 µs a los ESC
  Serial.begin(115200);
  delay(700);
  Serial.println("\n# ===== Medio dron: CONTROL DE ALTURA =====");
  sensoresIniciar();
  ajustarKalman();
  calcularGanancias();
  imprimirEstado();
  imprimirCabecera();
}

void loop() {
  static String linea;
  static uint32_t tPrevUs = micros(), tTele = 0, tReintento = 0;
  uint32_t ahora = millis();

  // --- comandos de la compu ---
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { procesar(linea); linea = ""; }
    else if (ch != '\r' && linea.length() < 40) linea += ch;
  }

  // --- sensores y control (cuando llega un dato nuevo de la IMU) ---
  if (sensoresLeer(sensor, extra)) {
    uint32_t t = micros();
    float dt = (t - tPrevUs) * 1e-6f;
    tPrevUs = t;
    if (dt > 0.05f) dt = 0.05f;               // después de una pausa larga, no integrar de golpe
    lazoControl(dt);
  }
  revisarSeguridad();

  // --- sensores caídos: reintentar solo con los motores parados (la inicialización tarda ~1 s) ---
  if (modo == Modo::PARADO && (!sensor.imu_ok || !sensor.tof_ok) && ahora - tReintento > 3000) {
    tReintento = ahora;
    sensoresReintentar();
  }

  // --- telemetría ---
  if (lineasPorSeg > 0 && ahora - tTele >= (uint32_t)(1000 / lineasPorSeg)) { tTele = ahora; imprimirTelemetria(); }
}
