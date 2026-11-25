#include "sensores.h"
#include <Wire.h>
#include <VL53L0X.h>
#include <Preferences.h>
#include <math.h>

using namespace bicopter;

namespace {

VL53L0X tof;
Preferences prefs;

bool imuOk = false, tofOk = false;
int imuFallas = 0, tofFallas = 0;
uint32_t tImu = 0, imuUltNueva = 0, tofUltimo = 0;
uint8_t bnoPrev[32];

// Datos crudos de la IMU (ejes del sensor)
float giro[3];        // °/s
float acelLin[3];     // m/s², aceleración SIN gravedad
float grav[3];        // m/s², vector de gravedad

// Calibración del brazo (se guarda en memoria)
float g0[3] = {0, 0, 0};  bool g0Ok = false;
float eje[3] = {1, 0, 0}; bool ejeOk = false;
int zCeroMm = 0;           // distancia al techo (lectura cruda del ToF) con el carrito abajo = altura 0
int distTechoMm = -1;      // última distancia cruda al techo (mm)
float distPromedio = -1;   // promedio suave de la distancia cruda (para tomar el cero)
int tofSigno = 1;        // +1: el ToF mira al TECHO (al subir la distancia baja)
                           // −1: el ToF mira al PISO o a algo que se aleja al subir ("tofinv")

// Para medir a cuántos Hz llegan los datos
uint32_t imuCuenta = 0, tofCuenta = 0, tHz = 0;
float imuHz = 0, tofHz = 0;
int zMm = 0;

// ---------------- vectores 3D ----------------
float punto(const float* a, const float* b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
void cruz(const float* a, const float* b, float* c) {
  c[0] = a[1]*b[2] - a[2]*b[1];  c[1] = a[2]*b[0] - a[0]*b[2];  c[2] = a[0]*b[1] - a[1]*b[0];
}
float norma(const float* a) { return sqrtf(punto(a, a)); }
float anguloEntre(const float* a, const float* b) {     // grados, 0..180
  float c[3]; cruz(a, b, c);
  return atan2f(norma(c), punto(a, b)) * RAD_TO_DEG;
}

// ---------------- BNO055 por registros ----------------
bool bnoEscribir(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(BNO055_I2C_ADDR); Wire.write(reg); Wire.write(valor);
  return Wire.endTransmission() == 0;
}
bool bnoLeerRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(BNO055_I2C_ADDR); Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((int)BNO055_I2C_ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
int16_t s16(const uint8_t* b) { return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8)); }

bool bnoIniciar() {
  uint8_t id = 0;
  if (!bnoLeerRegs(0x00, &id, 1) || id != 0xA0) {
    Serial.printf("# IMU: no hay BNO055 en 0x%02X (id=0x%02X)\n", BNO055_I2C_ADDR, id);
    return false;
  }
  bnoEscribir(0x3D, 0x00); delay(25);          // modo CONFIG
  bnoEscribir(0x3F, 0x20); delay(650);         // reset del chip
  uint32_t t0 = millis(); id = 0;
  while (millis() - t0 < 1000) { if (bnoLeerRegs(0x00, &id, 1) && id == 0xA0) break; delay(10); }
  if (id != 0xA0) { Serial.println("# IMU: no volvió del reset"); return false; }
  delay(50);
  bnoEscribir(0x3E, 0x00); delay(10);          // energía normal
  bnoEscribir(0x07, 0x00);                     // página de registros 0
  bnoEscribir(0x3F, 0x00); delay(10);
  bnoEscribir(0x3D, 0x08); delay(25);          // modo IMU (fusión acel + giro, 100 Hz)
  memset(bnoPrev, 0, sizeof bnoPrev);
  imuUltNueva = millis();
  Serial.println("# IMU: BNO055 OK");
  return true;
}

// Lee de una sola vez los registros 0x14..0x33: giro, Euler, cuaternión, acel. lineal y gravedad.
// Regresa true si el dato es NUEVO (el BNO055 actualiza a 100 Hz).
bool bnoLeer() {
  uint8_t b[32];
  if (!bnoLeerRegs(0x14, b, 32)) {
    if (++imuFallas >= 5) { imuOk = false; Serial.println("# IMU: se perdió la comunicación"); }
    return false;
  }
  imuFallas = 0;
  if (memcmp(b, bnoPrev, 32) == 0) {
    // Mismo dato que antes. Si pasa mucho tiempo así, la IMU se trabó (se reinició y quedó en CONFIG).
    if ((int32_t)(millis() - imuUltNueva) > 300) { imuOk = false; Serial.println("# IMU: congelada"); }
    return false;
  }
  memcpy(bnoPrev, b, 32);
  imuUltNueva = millis();
  for (int i = 0; i < 3; i++) {
    giro[i] = s16(b + 0 + 2*i) / 16.0f;        // 1 °/s = 16 LSB
    acelLin[i] = s16(b + 20 + 2*i) / 100.0f;   // 1 m/s² = 100 LSB
    grav[i] = s16(b + 26 + 2*i) / 100.0f;
  }
  return true;
}

// ---------------- VL53L0X ----------------
bool tofIniciar(uint32_t budgetUs) {
  tof.setBus(&Wire);
  tof.setTimeout(100);
  uint8_t id = tof.readReg(0xC0);
  if (tof.last_status != 0 || id != 0xEE) { Serial.printf("# ToF: no hay VL53L0X en 0x29 (id=0x%02X)\n", id); return false; }
  if (!tof.init()) { Serial.println("# ToF: falló init()"); return false; }
  tof.setMeasurementTimingBudget(budgetUs);
  tof.startContinuous(0);
  Serial.printf("# ToF: VL53L0X OK, budget %lu ms\n", (unsigned long)(budgetUs / 1000));
  return true;
}

// Revisa si hay una medición nueva SIN esperar (no frena el lazo de control).
bool tofLeer(int& mm) {
  uint8_t estado = tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (tof.last_status != 0) {
    if (++tofFallas >= 5) { tofOk = false; Serial.println("# ToF: se perdió la comunicación"); }
    return false;
  }
  if ((estado & 0x07) == 0) return false;                        // todavía no hay medición
  uint16_t lectura = tof.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  if (tof.last_status != 0) { tofFallas++; return false; }
  tofFallas = 0;
  if (lectura >= 8190) return false;                              // 8190/8191 = fuera de rango
  mm = lectura;
  return true;
}

// ---------------- memoria (NVS) ----------------
void cargarCalibracion() {
  prefs.begin("banco", true);                                     // mismo lugar que banco_terminal
  g0Ok = prefs.getBool("g0ok", false);   if (g0Ok) prefs.getBytes("g0", g0, sizeof g0);
  ejeOk = prefs.getBool("ejeok", false); if (ejeOk) prefs.getBytes("eje", eje, sizeof eje);
  tofSigno = prefs.getInt("tofsig", 1);
  prefs.end();
  Serial.printf("# ToF: altura = %s\n", tofSigno > 0 ? "techo al arrancar − techo ahora (mira ARRIBA)"
                                                     : "distancia ahora − distancia al arrancar (signo invertido)");
  Serial.println(g0Ok && ejeOk ? "# Brazo calibrado (de la memoria)"
                               : "# Brazo SIN calibrar: 'cero' horizontal y luego 'eje' con el motor 1 arriba");
}
void guardarCalibracion() {
  prefs.begin("banco", false);
  prefs.putBytes("g0", g0, sizeof g0);    prefs.putBool("g0ok", g0Ok);
  prefs.putBytes("eje", eje, sizeof eje); prefs.putBool("ejeok", ejeOk);
  prefs.end();
}

uint32_t budgetActual = TOF_BUDGET_US;

}  // namespace

// =====================================================================
void sensoresIniciar() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_FREQ_HZ);
  Wire.setTimeOut(50);
  sensoresI2c();
  cargarCalibracion();
  imuOk = bnoIniciar();
  tofOk = tofIniciar(budgetActual);
}

void sensoresReintentar() {
  if (!imuOk) imuOk = bnoIniciar();
  if (!tofOk) tofOk = tofIniciar(budgetActual);
}

bool sensoresLeer(SensorState& s, DatosExtra& x) {
  uint32_t ahora = millis();
  bool imuNueva = false;

  // --- IMU cada 10 ms ---
  if (imuOk && ahora - tImu >= 10) {
    tImu = ahora;
    if (bnoLeer()) {
      imuNueva = true;
      imuCuenta++;
      float ng = norma(grav);
      if (ng > 5.0f) {
        // OJO: el "vector de gravedad" del BNO055 apunta hacia ARRIBA (es lo que mide el
        // acelerómetro en reposo: +9.8 hacia el techo). Aceleración vertical = acel. lineal · (g/|g|)
        x.azVertical = punto(acelLin, grav) / ng;
        // Inclinación total desde el brazo horizontal (o desde "arriba" del sensor si no hay cero)
        x.inclinacion = g0Ok ? anguloEntre(g0, grav) : 0.0f;
        if (g0Ok && ejeOk) {
          // Proyecta g y g0 en el plano perpendicular al eje y mide el ángulo entre ellas (con signo).
          float gp[3], g0p[3], c[3];
          float kg = punto(grav, eje), k0 = punto(g0, eje);
          for (int i = 0; i < 3; i++) { gp[i] = grav[i] - kg * eje[i]; g0p[i] = g0[i] - k0 * eje[i]; }
          cruz(g0p, gp, c);
          s.theta_deg = atan2f(punto(eje, c), punto(g0p, gp)) * RAD_TO_DEG;
          s.omega_dps = -punto(giro, eje);
        }
      }
    }
  }

  // --- ToF cuando haya medición nueva ---
  x.tofNuevo = false;
  int mm;
  if (tofOk && tofLeer(mm)) {
    // El ToF va en el dron MIRANDO HACIA ARRIBA: mide la distancia al techo.
    // Al subir, esa distancia BAJA. Altura = (distancia al techo en el cero) − (distancia ahora).
    distTechoMm = mm;
    // Promedio suave de las últimas ~10 lecturas: el cero se toma con esto y no con una sola
    // lectura (el ToF brinca ±2 mm; con una sola, el piso quedaba en −3 mm, por ejemplo).
    distPromedio = (distPromedio < 0) ? mm : distPromedio + 0.1f * (mm - distPromedio);
    static bool ceroInicial = false;
    if (!ceroInicial) { zCeroMm = mm; ceroInicial = true; }   // al encender se supone que está ABAJO
    zMm = tofSigno * (zCeroMm - mm);
    s.z_mm = (float)zMm;
    x.tofNuevo = true;
    x.tofUltimoMs = ahora;
    tofUltimo = ahora;
    tofCuenta++;
  }

  // --- tasas (cada segundo) ---
  if (ahora - tHz >= 1000) {
    float seg = (ahora - tHz) / 1000.0f;
    imuHz = imuCuenta / seg; tofHz = tofCuenta / seg;
    imuCuenta = tofCuenta = 0; tHz = ahora;
  }

  s.imu_ok = imuOk;
  s.tof_ok = tofOk && (ahora - tofUltimo < 500);
  s.ts_ms = ahora;
  x.brazoCalibrado = g0Ok && ejeOk;
  if (tofSigno > 0) {
    x.distTechoMm = distTechoMm;                       // mira al techo: se puede usar para el corte
    x.alturaMaxMm = zCeroMm - TECHO_MARGEN_MM;
  } else {
    x.distTechoMm = -1;                                // no ve el techo: corte solo por altura máxima
    x.alturaMaxMm = Z_MAX_REF_M * 1000.0f;
  }
  x.imuHz = imuHz; x.tofHz = tofHz;
  return imuNueva;
}

void sensoresCero(SensorState& s) {
  if (imuOk && norma(grav) > 5.0f) {
    for (int i = 0; i < 3; i++) g0[i] = grav[i];
    g0Ok = true;
    guardarCalibracion();
  }
  if (distPromedio > 0) zCeroMm = (int)lroundf(distPromedio);   // la distancia promedio de ahora = altura 0
  zMm = 0; s.z_mm = 0;
  Serial.printf("# Cero: brazo = 0 grados aquí y altura = 0 mm (techo a %d mm: se puede subir ~%d mm)%s\n",
                zCeroMm, zCeroMm - (int)TECHO_MARGEN_MM,
                ejeOk ? "" : ". Falta 'eje' (motor 1 arriba ~25 grados)");
}

bool sensoresEje() {
  if (!imuOk || !g0Ok) { Serial.println("# Primero 'cero' con el brazo horizontal"); return false; }
  float ang = anguloEntre(g0, grav);
  if (ang < 10.0f) { Serial.printf("# Solo %.1f grados: sube más el motor 1 y repite 'eje'\n", ang); return false; }
  float c[3]; cruz(g0, grav, c);
  float n = norma(c);
  for (int i = 0; i < 3; i++) eje[i] = c[i] / n;
  ejeOk = true;
  guardarCalibracion();
  Serial.printf("# Eje del brazo guardado (%.2f, %.2f, %.2f)\n", eje[0], eje[1], eje[2]);
  return true;
}

void sensoresInvertirTof() {
  tofSigno = -tofSigno;
  prefs.begin("banco", false); prefs.putInt("tofsig", tofSigno); prefs.end();
  if (distPromedio > 0) zCeroMm = (int)lroundf(distPromedio);   // nuevo cero aquí
  zMm = 0;
  Serial.printf("# Signo del ToF invertido y guardado (ahora %s). Altura = 0 aquí; sube el carrito a mano y revisa que crezca.\n",
                tofSigno > 0 ? "+1, mira al techo" : "-1");
}

void sensoresTofBudget(uint32_t us) {
  budgetActual = us;
  if (tofOk) tof.stopContinuous();
  tofOk = tofIniciar(budgetActual);
}

void sensoresI2c() {
  Serial.print("# I2C:");
  for (uint8_t a = 0x08; a < 0x78; a++) {
    if (a == BNO055_I2C_ADDR && imuOk) { Serial.printf(" 0x%02X", a); continue; }  // no molestar al BNO (se traba)
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf(" 0x%02X", a);
  }
  Serial.println("  (esperado 0x28 BNO055 y 0x29 VL53L0X)");
}
