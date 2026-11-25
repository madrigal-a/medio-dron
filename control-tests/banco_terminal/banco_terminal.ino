// =====================================================================
//  Medio dron — BANCO POR TERMINAL (hardware del equipo)
//  ESP32 DevKit V1 + BNO055 (0x28) + VL53L0X (0x29) + 2 ESC por PWM.
//
//  Para qué sirve:
//    1. Ver que los dos motores encienden y responden a la orden.
//    2. Leer IMU y ToF y MEDIR a cuántos Hz llegan de verdad.
//    3. Encontrar el gas de hover (u0) subiendo poco a poco.
//    4. Probar PWM a 50 Hz contra 400 Hz (importa para el roll).
//
//  Monitor Serie: 115200 baudios, fin de línea "New Line".
//  Escribe "?" para ver los comandos.
//
//  Librería necesaria: "VL53L0X" de Pololu (Arduino: Gestor de librerías;
//  PlatformIO: ya está en platformio.ini).
//  Compila con core esp32 2.x y 3.x.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <math.h>
#include <Preferences.h>

// ---------------- PINES (PCB del equipo) ----------------
const int PIN_SDA = 21;
const int PIN_SCL = 22;
const int PIN_ESC[2] = {25, 26};   // [0] = motor 1 (ESC izquierdo), [1] = motor 2 (ESC derecho)
const uint8_t BNO_ADDR = 0x28;     // ADD a GND
// El VL53L0X usa 0x29 (fijo de fábrica). XSHUT (GPIO19) no se usa.

// ---------------- LÍMITES Y AJUSTES ----------------
const int US_MIN = 1000;           // 0 % de gas
const int US_FULL = 2000;          // 100 % de gas (recorrido nominal del ESC)
float maxPct = 35.0f;              // 35 % = 1350 us, el límite seguro del equipo. Cambiar con "max N".
float rampaPctS = 50.0f;           // velocidad máxima de cambio de la salida (% por segundo)
float corteDeg = 55.0f;            // corte por ángulo (solo si la IMU está bien)
uint32_t autoParoMs = 20000;       // si no escribes nada en este tiempo con motores girando → paro
uint32_t pwmHz = 50;               // 50 Hz como el equipo; probar 400 con "hz 400"
uint32_t tofBudgetUs = 33000;      // 33 ms → ~30 Hz. Con "tof 20" → ~50 Hz (más ruido)

// ---------------- ESTADO ----------------
bool armado = false;
uint32_t armadoEn = 0;
float objetivo[2] = {0, 0};        // % pedido
float salida[2] = {0, 0};          // % que realmente sale (con rampa)
uint32_t ultimoCmd = 0;

bool imuOk = false, tofOk = false;
uint32_t imuIntento = 0, tofIntento = 0;
int imuFallas = 0, tofFallas = 0;
float eHead = 0, eRoll = 0, ePitch = 0, gx = 0, gy = 0, gz = 0, lax = 0, lay = 0, laz = 0;
float roll0 = 0, pitch0 = 0;
uint8_t calSys = 0, calGyr = 0, calAcc = 0;
uint8_t bnoPrev[32];

// ---- Ángulo del BRAZO (independiente de cómo esté pegada la IMU) ----
// Se usa el vector de gravedad que da el BNO055 (no depende del heading, que deriva).
//  cero: brazo horizontal  -> g0  (gravedad en ejes del sensor)
//  eje : motor 1 ARRIBA    -> eje de giro = g0 x g1 (normalizado)
//  brazo = ángulo de la gravedad alrededor de ese eje, medido desde g0 (+ = motor 1 arriba)
//  wBrazo = velocidad angular del brazo (°/s) = -(giro · eje)
// g0 y el eje se guardan en la memoria (NVS): solo hay que calibrar una vez.
float gv[3] = {0, 0, 0};            // gravedad actual (m/s²) en ejes del sensor
float g0[3] = {0, 0, 0};  bool g0Ok = false;
float ejeA[3] = {1, 0, 0}; bool ejeOk = false;
float corteRef[3] = {0, 0, 1};       // referencia para el corte por ángulo (se fija al armar)
float brazo = NAN, wBrazo = NAN;     // NAN = falta calibrar
float inclinacion = 0;               // ángulo total entre la gravedad actual y corteRef (para el corte)
Preferences prefs;
int zmm = -1, z0 = 0;              // -1 = sin lectura válida
uint32_t imuNuevas = 0, tofNuevas = 0, lazos = 0;
uint32_t imuUltNueva = 0;          // millis() del último dato distinto de la IMU (detecta IMU congelada)
float imuHz = 0, tofHz = 0, lazoHz = 0;

int streamHz = 10;                 // líneas por segundo (0 = apagado)
bool modoCsv = false;

VL53L0X tof;

// =====================================================================
//  PWM (LEDC) — compatible con core 2.x y 3.x
// =====================================================================
uint32_t dutyDe(int us) {
  return (uint32_t)((uint64_t)us * pwmHz * 65536ULL / 1000000ULL);
}
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmIniciar() { for (int i = 0; i < 2; i++) ledcAttach(PIN_ESC[i], pwmHz, 16); }
void pwmCambiarHz() { for (int i = 0; i < 2; i++) ledcChangeFrequency(PIN_ESC[i], pwmHz, 16); }
void pwmEscribir(int i, int us) { ledcWrite(PIN_ESC[i], dutyDe(us)); }
#else
void pwmIniciar() { for (int i = 0; i < 2; i++) { ledcSetup(i, pwmHz, 16); ledcAttachPin(PIN_ESC[i], i); } }
void pwmCambiarHz() { for (int i = 0; i < 2; i++) ledcSetup(i, pwmHz, 16); }
void pwmEscribir(int i, int us) { ledcWrite(i, dutyDe(us)); }
#endif

// diferencia de ángulos en (-180, 180]: evita brincos falsos al cruzar ±180°
float difAng(float a, float b) {
  float d = fmodf(a - b + 180.0f, 360.0f);
  if (d < 0) d += 360.0f;
  return d - 180.0f;
}

int usDe(float pct) { return US_MIN + (int)lroundf(pct * (US_FULL - US_MIN) / 100.0f); }

void escribirMotores() {
  for (int i = 0; i < 2; i++) pwmEscribir(i, usDe(salida[i]));
}

void paro(const char* motivo) {
  bool estaba = armado || salida[0] > 0 || salida[1] > 0;
  armado = false;
  objetivo[0] = objetivo[1] = 0;
  salida[0] = salida[1] = 0;
  escribirMotores();
  if (estaba || motivo[0]) Serial.printf("PARO: %s (motores a %d us, desarmado)\n", motivo[0] ? motivo : "manual", US_MIN);
}

// =====================================================================
//  BNO055 por registros (modo IMU = fusión acel+giro, 100 Hz)
// =====================================================================
bool bnoW(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(BNO_ADDR); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool bnoR(uint8_t reg, uint8_t* b, uint8_t n) {
  Wire.beginTransmission(BNO_ADDR); Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((int)BNO_ADDR, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
int16_t s16(const uint8_t* b) { return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8)); }

bool bnoIniciar() {
  uint8_t id = 0;
  if (!bnoR(0x00, &id, 1) || id != 0xA0) {
    Serial.printf("# IMU: no hay BNO055 en 0x%02X (id=0x%02X). ¿ADD a GND? ¿SDA/SCL?\n", BNO_ADDR, id);
    return false;
  }
  bnoW(0x3D, 0x00); delay(25);               // modo CONFIG
  bnoW(0x3F, 0x20); delay(650);              // reset
  uint32_t t0 = millis(); id = 0;
  while (millis() - t0 < 1000) { if (bnoR(0x00, &id, 1) && id == 0xA0) break; delay(10); }
  if (id != 0xA0) { Serial.println("# IMU: no volvió del reset"); return false; }
  delay(50);
  bnoW(0x3E, 0x00); delay(10);               // energía normal
  bnoW(0x07, 0x00);                          // página 0
  bnoW(0x3F, 0x00); delay(10);
  bnoW(0x3D, 0x08); delay(25);               // modo IMU (sin magnetómetro)
  memset(bnoPrev, 0, sizeof(bnoPrev));
  imuUltNueva = millis();
  Serial.println("# IMU: BNO055 OK en modo IMU");
  return true;
}

// ---- vectores 3D ----
float dot3(const float* a, const float* b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
void cross3(const float* a, const float* b, float* c) {
  c[0] = a[1]*b[2] - a[2]*b[1]; c[1] = a[2]*b[0] - a[0]*b[2]; c[2] = a[0]*b[1] - a[1]*b[0];
}
float norm3(const float* a) { return sqrtf(dot3(a, a)); }
float anguloEntre(const float* a, const float* b) {      // grados, 0..180
  float c[3]; cross3(a, b, c);
  return atan2f(norm3(c), dot3(a, b)) * 57.29578f;
}

void calcularBrazo() {
  if (norm3(gv) < 5.0f) return;                           // gravedad aún no válida (recién iniciado)
  inclinacion = anguloEntre(corteRef, gv);
  if (!(g0Ok && ejeOk)) { brazo = NAN; wBrazo = NAN; return; }
  const float* a = ejeA;
  float gp[3], g0p[3], c[3];
  float kg = dot3(gv, a), k0 = dot3(g0, a);
  for (int i = 0; i < 3; i++) { gp[i] = gv[i] - kg * a[i]; g0p[i] = g0[i] - k0 * a[i]; }
  cross3(g0p, gp, c);
  brazo = atan2f(dot3(a, c), dot3(g0p, gp)) * 57.29578f;
  float giro[3] = {gx, gy, gz};
  wBrazo = -dot3(giro, a);
}

void guardarCalibracion() {
  prefs.begin("banco", false);
  prefs.putBytes("g0", g0, sizeof g0);   prefs.putBool("g0ok", g0Ok);
  prefs.putBytes("eje", ejeA, sizeof ejeA); prefs.putBool("ejeok", ejeOk);
  prefs.end();
}
void cargarCalibracion() {
  prefs.begin("banco", true);
  g0Ok = prefs.getBool("g0ok", false);   if (g0Ok) prefs.getBytes("g0", g0, sizeof g0);
  ejeOk = prefs.getBool("ejeok", false); if (ejeOk) prefs.getBytes("eje", ejeA, sizeof ejeA);
  prefs.end();
  if (g0Ok && ejeOk)
    Serial.printf("# Brazo calibrado (memoria): eje del sensor (%.2f, %.2f, %.2f)\n", ejeA[0], ejeA[1], ejeA[2]);
  else
    Serial.println("# Brazo SIN calibrar: pon el brazo horizontal y escribe 'cero'; luego sube el motor 1 ~25° y escribe 'eje'");
}

void bnoLeer() {
  // 0x14..0x33: giro(6) euler(6) cuaternión(8) acel. lineal(6) gravedad(6)
  uint8_t b[32];
  if (!bnoR(0x14, b, 32)) {
    if (++imuFallas >= 5) {
      imuOk = false; imuIntento = millis();
      Serial.println("# IMU: se perdió la comunicación");
      if (armado || salida[0] > 0 || salida[1] > 0) paro("se perdió la IMU");
    }
    return;
  }
  imuFallas = 0;
  if (memcmp(b, bnoPrev, 32) != 0) { imuNuevas++; imuUltNueva = millis(); memcpy(bnoPrev, b, 32); }
  gx = s16(b + 0) / 16.0f;  gy = s16(b + 2) / 16.0f;  gz = s16(b + 4) / 16.0f;
  eHead = s16(b + 6) / 16.0f; eRoll = s16(b + 8) / 16.0f; ePitch = s16(b + 10) / 16.0f;
  lax = s16(b + 20) / 100.0f; lay = s16(b + 22) / 100.0f; laz = s16(b + 24) / 100.0f;
  gv[0] = s16(b + 26) / 100.0f; gv[1] = s16(b + 28) / 100.0f; gv[2] = s16(b + 30) / 100.0f;
  calcularBrazo();
}

void bnoCalib() {
  uint8_t c;
  if (bnoR(0x35, &c, 1)) { calSys = (c >> 6) & 3; calGyr = (c >> 4) & 3; calAcc = (c >> 2) & 3; }
}

// =====================================================================
//  VL53L0X (librería Pololu), lectura sin bloquear
// =====================================================================
bool tofIniciar() {
  tof.setBus(&Wire);
  tof.setTimeout(100);
  uint8_t id = tof.readReg(0xC0);
  if (tof.last_status != 0 || id != 0xEE) {
    Serial.printf("# ToF: no hay VL53L0X en 0x29 (id=0x%02X, i2c=%u)\n", id, tof.last_status);
    return false;
  }
  if (!tof.init()) { Serial.println("# ToF: falló init()"); return false; }
  if (!tof.setMeasurementTimingBudget(tofBudgetUs)) { Serial.println("# ToF: budget no aceptado"); return false; }
  tof.startContinuous(0);                    // una medición tras otra
  zmm = -1;
  Serial.printf("# ToF: VL53L0X OK, budget %lu ms\n", (unsigned long)(tofBudgetUs / 1000));
  return true;
}

void tofLeer() {
  uint8_t st = tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (tof.last_status != 0) {
    if (++tofFallas >= 5) { tofOk = false; tofIntento = millis(); zmm = -1; Serial.println("# ToF: se perdió la comunicación"); }
    return;
  }
  if ((st & 0x07) == 0) return;              // aún no hay medición nueva
  uint16_t mm = tof.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  if (tof.last_status != 0) { tofFallas++; return; }
  tofFallas = 0;
  tofNuevas++;
  zmm = (mm >= 8190) ? -1 : mm;              // 8190/8191 = fuera de rango
}

// =====================================================================
//  I2C scan
// =====================================================================
void escanearI2c() {
  Serial.print("# I2C:");
  int n = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; }
  }
  Serial.printf("  (%d dispositivos; esperado 0x28 BNO055 y 0x29 VL53L0X)\n", n);
}

// =====================================================================
//  SALIDA
// =====================================================================
void ayuda() {
  Serial.println(F(
    "\n===== COMANDOS (New Line, 115200) =====\n"
    "  a            armar (los motores siguen en 0 %)\n"
    "  s  o Enter   PARO inmediato y desarma\n"
    "  15           ambos motores a 15 %   (igual: g 15)\n"
    "  15 17        motor 1 a 15 %, motor 2 a 17 %\n"
    "  m1 15 / m2 15  un solo motor (el otro se queda)\n"
    "  + / -        ambos +1 % / -1 %      ++ / --  +0.5 / -0.5 %\n"
    "  us 1100      ambos en microsegundos (us 1100 1150 para cada uno)\n"
    "  max 35       tope de gas en % (35 % = 1350 us)\n"
    "  rampa 50     velocidad de cambio en %/s\n"
    "  t 20         auto-paro tras N s sin comandos (5..120)\n"
    "  hz 400       frecuencia PWM de los ESC (50..490, solo desarmado)\n"
    "  tof 33       budget del ToF en ms (20..200)\n"
    "  cero         BRAZO HORIZONTAL: ángulo del brazo = 0 (y z = 0); se guarda\n"
    "  eje          MOTOR 1 ARRIBA ~25°: aprende el eje de giro del brazo; se guarda\n"
    "  v 10         líneas por segundo (0 = callar, max 50)\n"
    "  csv          alterna formato CSV (para grabar datos)\n"
    "  i2c          escanea el bus\n"
    "  ver          estado y ajustes\n"
    "=======================================\n"));
}

void imprimirCabeceraCsv() {
  Serial.println("t_ms,head,roll,pitch,gx,gy,gz,lax,lay,laz,z_mm,us1,us2,armado,imu_hz,tof_hz,brazo,w_brazo");
}

void imprimirLinea() {
  float r = difAng(eRoll, roll0), p = difAng(ePitch, pitch0);
  bool hayZ = zmm >= 0;
  int z = hayZ ? zmm - z0 : -9999;        // -9999 = sin lectura
  if (modoCsv) {
    Serial.printf("%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%.0f,%.0f,%.2f,%.2f\n",
      (unsigned long)millis(), eHead, r, p, gx, gy, gz, lax, lay, laz,
      z, usDe(salida[0]), usDe(salida[1]), armado ? 1 : 0, imuHz, tofHz, brazo, wBrazo);
    return;
  }
  char zs[16], imus[64];
  if (hayZ) snprintf(zs, sizeof zs, "%5d mm", z); else snprintf(zs, sizeof zs, "  ---   ");
  if (imuOk && !isnan(brazo)) snprintf(imus, sizeof imus, "brazo %6.1f deg  w %7.1f deg/s", brazo, wBrazo);
  else if (imuOk) snprintf(imus, sizeof imus, "r %6.1f p %6.1f h %5.1f | g %6.1f %6.1f %6.1f", r, p, eHead, gx, gy, gz);
  else snprintf(imus, sizeof imus, "IMU sin datos                                  ");
  Serial.printf("%7.2f | %s | z %s | M1 %4d M2 %4d us %s | IMU %3.0f Hz ToF %2.0f Hz | cal g%u a%u\n",
    millis() / 1000.0f, imus, zs, usDe(salida[0]), usDe(salida[1]), armado ? "ARM" : "---",
    imuHz, tofHz, calGyr, calAcc);
}

void imprimirEstado() {
  Serial.printf("# Estado: %s | IMU %s | ToF %s | PWM %lu Hz | max %.1f %% (%d us) | rampa %.0f %%/s | auto-paro %lu s | corte %.0f deg\n",
    armado ? "ARMADO" : "desarmado", imuOk ? "OK" : "NO", tofOk ? "OK" : "NO",
    (unsigned long)pwmHz, maxPct, usDe(maxPct), rampaPctS, (unsigned long)(autoParoMs / 1000), corteDeg);
  Serial.printf("# Medido: IMU %.0f Hz nuevas | ToF %.0f Hz | lazo %.0f Hz | ceros: roll %.1f pitch %.1f z %d mm\n",
    imuHz, tofHz, lazoHz, roll0, pitch0, z0);
}

// =====================================================================
//  COMANDOS
// =====================================================================
bool pedirArmado() {
  if (!armado) { Serial.println("# Primero arma con 'a'"); return false; }
  if (millis() - armadoEn < 2000) { Serial.println("# Espera: armando (2 s en 0 %)"); return false; }
  return true;
}
void fijarObjetivo(int i, float pct) {
  if (pct > maxPct) { Serial.printf("# %.1f %% recortado al tope de %.1f %% (usa 'max')\n", pct, maxPct); pct = maxPct; }
  if (pct < 0) pct = 0;
  objetivo[i] = pct;
}
void avisarObjetivo() {
  Serial.printf("# Objetivo: M1 %.1f %% (%d us)  M2 %.1f %% (%d us)\n",
    objetivo[0], usDe(objetivo[0]), objetivo[1], usDe(objetivo[1]));
}

void procesar(String c) {
  c.trim();
  c.toLowerCase();
  ultimoCmd = millis();
  if (c.length() == 0 || c == "s" || c == "stop" || c == "paro") { paro("manual"); return; }
  if (c == "?" || c == "ayuda" || c == "help") { ayuda(); return; }
  if (c == "ver") { imprimirEstado(); return; }
  if (c == "i2c") { escanearI2c(); return; }
  if (c == "csv") { modoCsv = !modoCsv; if (modoCsv) imprimirCabeceraCsv(); else Serial.println("# formato texto"); return; }
  if (c == "cero") {
    if (armado) { Serial.println("# Desarma primero ('s')"); return; }
    if (imuOk && norm3(gv) > 5.0f) {
      roll0 = eRoll; pitch0 = ePitch;
      for (int i = 0; i < 3; i++) g0[i] = gv[i];
      g0Ok = true; guardarCalibracion(); calcularBrazo();
      Serial.printf("# Cero del brazo guardado (gravedad en el sensor: %.2f %.2f %.2f)%s\n", g0[0], g0[1], g0[2],
        ejeOk ? "" : ". Ahora sube el lado del MOTOR 1 ~25 grados y escribe 'eje'");
    } else Serial.println("# Sin IMU: solo se pone en cero la distancia");
    if (zmm >= 0) z0 = zmm;
    Serial.printf("# z = 0 en %d mm\n", z0);
    return;
  }
  if (c == "eje") {
    if (armado) { Serial.println("# Desarma primero ('s')"); return; }
    if (!imuOk || norm3(gv) < 5.0f) { Serial.println("# Sin IMU"); return; }
    if (!g0Ok) { Serial.println("# Primero 'cero' con el brazo horizontal"); return; }
    float ang = anguloEntre(g0, gv);
    if (ang < 10.0f) { Serial.printf("# Solo %.1f grados desde el cero: sube más el motor 1 (15-40 grados) y repite 'eje'\n", ang); return; }
    float c3[3]; cross3(g0, gv, c3);
    float n = norm3(c3);
    for (int i = 0; i < 3; i++) ejeA[i] = c3[i] / n;
    ejeOk = true; guardarCalibracion(); calcularBrazo();
    Serial.printf("# Eje del brazo guardado: (%.2f, %.2f, %.2f) en ejes del sensor. Ahora brazo = %.1f grados (motor 1 arriba = +)\n",
      ejeA[0], ejeA[1], ejeA[2], brazo);
    return;
  }
  if (c == "a") {
    if (armado) { Serial.println("# Ya está armado"); return; }
    armado = true; armadoEn = millis();
    objetivo[0] = objetivo[1] = salida[0] = salida[1] = 0;
    escribirMotores();
    // Corte por ángulo: inclinación total medida con la gravedad (sirve con la IMU pegada de cualquier
    // forma). Referencia = brazo horizontal ('cero') si ya se calibró; si no, la pose al armar.
    if (imuOk && norm3(gv) > 5.0f) {
      for (int i = 0; i < 3; i++) corteRef[i] = g0Ok ? g0[i] : gv[i];
      calcularBrazo();
      Serial.printf("# Corte a %.0f grados desde %s (ahora: %.1f)\n", corteDeg, g0Ok ? "el brazo horizontal" : "esta pose", inclinacion);
    }
    Serial.println("# ARMADO. 2 s en 0 %; luego manda el gas (p. ej. 5). 's' o Enter = paro.");
    return;
  }
  if (c == "+" || c == "-" || c == "++" || c == "--") {
    if (!pedirArmado()) return;
    float d = (c == "+") ? 1 : (c == "-") ? -1 : (c == "++") ? 0.5f : -0.5f;
    for (int i = 0; i < 2; i++) fijarObjetivo(i, objetivo[i] + d);
    avisarObjetivo(); return;
  }

  // comandos con número(s)
  int sp = c.indexOf(' ');
  String k = (sp < 0) ? c : c.substring(0, sp);
  String resto = (sp < 0) ? "" : c.substring(sp + 1); resto.trim();
  float v1 = NAN, v2 = NAN;
  bool kEsNumero = isDigit(k[0]) || k[0] == '.';
  if (kEsNumero) { resto = c; k = "g"; }
  if (resto.length()) {
    int sp2 = resto.indexOf(' ');
    v1 = resto.substring(0, sp2 < 0 ? resto.length() : sp2).toFloat();
    if (sp2 >= 0) { String r2 = resto.substring(sp2 + 1); r2.trim(); if (r2.length()) v2 = r2.toFloat(); }
  }

  if (k == "g" || k == "m1" || k == "m2" || k == "us") {
    if (isnan(v1)) { Serial.println("# Falta el número"); return; }
    if (!pedirArmado()) return;
    if (k == "us") { v1 = (v1 - US_MIN) * 100.0f / (US_FULL - US_MIN); if (!isnan(v2)) v2 = (v2 - US_MIN) * 100.0f / (US_FULL - US_MIN); }
    if (k == "m1") fijarObjetivo(0, v1);
    else if (k == "m2") fijarObjetivo(1, v1);
    else { fijarObjetivo(0, v1); fijarObjetivo(1, isnan(v2) ? v1 : v2); }
    avisarObjetivo(); return;
  }
  if (k == "max" && !isnan(v1)) {
    maxPct = constrain(v1, 0.0f, 100.0f);
    for (int i = 0; i < 2; i++) if (objetivo[i] > maxPct) objetivo[i] = maxPct;
    Serial.printf("# Tope: %.1f %% = %d us%s\n", maxPct, usDe(maxPct), maxPct > 50 ? "  (¡OJO! arriba del límite del equipo, solo sin hélices)" : "");
    return;
  }
  if (k == "rampa" && !isnan(v1)) { rampaPctS = constrain(v1, 1.0f, 1000.0f); Serial.printf("# Rampa %.0f %%/s\n", rampaPctS); return; }
  if (k == "t" && !isnan(v1)) { autoParoMs = (uint32_t)(constrain(v1, 5.0f, 120.0f) * 1000); Serial.printf("# Auto-paro a %lu s sin comandos\n", (unsigned long)(autoParoMs / 1000)); return; }
  if (k == "v" && !isnan(v1)) { streamHz = constrain((int)v1, 0, 50); Serial.printf("# %d líneas/s\n", streamHz); return; }
  if (k == "hz" && !isnan(v1)) {
    if (armado || salida[0] > 0 || salida[1] > 0) { Serial.println("# Desarma primero ('s')"); return; }
    pwmHz = constrain((int)v1, 50, 490);
    pwmCambiarHz(); escribirMotores();
    Serial.printf("# PWM a %lu Hz (periodo %lu us). Vuelve a armar con 'a'.\n", (unsigned long)pwmHz, (unsigned long)(1000000UL / pwmHz));
    return;
  }
  if (k == "tof" && !isnan(v1)) {
    tofBudgetUs = (uint32_t)constrain(v1, 20.0f, 200.0f) * 1000;
    if (tofOk) tof.stopContinuous();
    tofOk = tofIniciar();
    return;
  }
  Serial.printf("# No entendí \"%s\". Escribe ? para ayuda\n", c.c_str());
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  // Lo primero: señal válida de 0 % a los ESC.
  pwmIniciar();
  escribirMotores();

  Serial.begin(115200);
  delay(700);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);                     // el BNO055 estira el reloj: 100 kHz
  Wire.setTimeOut(50);

  Serial.println("\n# ===== Medio dron: BANCO POR TERMINAL =====");
  Serial.printf("# ESC: M1=GPIO%d M2=GPIO%d PWM %lu Hz | I2C SDA=%d SCL=%d 100 kHz\n",
    PIN_ESC[0], PIN_ESC[1], (unsigned long)pwmHz, PIN_SDA, PIN_SCL);
  escanearI2c();
  cargarCalibracion();
  imuOk = bnoIniciar();
  tofOk = tofIniciar();
  imuIntento = tofIntento = millis();
  ayuda();
  Serial.println("# PRIMERO SIN HÉLICES. 'a' para armar, luego '5' (5 %).");
}

void loop() {
  static String linea;
  static uint32_t tPrev = micros(), tImu = 0, tTof = 0, tLinea = 0, tSeg = 0, tCal = 0;
  uint32_t ahora = millis();

  // --- comandos ---
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') { procesar(linea); linea = ""; }
    else if (ch != '\r' && linea.length() < 60) linea += ch;
  }

  // --- sensores ---
  if (imuOk && ahora - tImu >= 10) { tImu = ahora; bnoLeer(); }          // 100 Hz
  if (tofOk && ahora - tTof >= 5)  { tTof = ahora; tofLeer(); }
  if (imuOk && ahora - tCal >= 1000) { tCal = ahora; bnoCalib(); }
  // reintentos solo desarmado (la inicialización bloquea ~1 s)
  bool quieto = !armado && salida[0] == 0 && salida[1] == 0;
  if (quieto && !imuOk && ahora - imuIntento >= 3000) { imuIntento = ahora; imuOk = bnoIniciar(); }
  if (quieto && !tofOk && ahora - tofIntento >= 3000) { tofIntento = ahora; tofOk = tofIniciar(); }

  // --- seguridad ---
  bool girando = salida[0] > 0 || salida[1] > 0 || objetivo[0] > 0 || objetivo[1] > 0;
  // IMU congelada: contesta por I2C pero ya no da datos nuevos (p. ej. se reinició y quedó en modo CONFIG
  // dando ceros). Se trata como IMU perdida: paro si hay motores y se reintenta la inicialización.
  if (imuOk && (int32_t)(millis() - imuUltNueva) > 300) {   // millis(): 'ahora' puede ser de antes de un reinicio
    Serial.println("# IMU: congelada (sin datos nuevos 300 ms), se reinicia");
    imuOk = false; imuIntento = ahora - 3000;
    if (armado || girando) paro("IMU congelada");
  }
  if (armado && imuOk && inclinacion > corteDeg) paro("ángulo mayor al corte");
  if (girando && ahora - ultimoCmd > autoParoMs) paro("auto-paro, nada escrito en el tiempo 't'");

  // --- rampa y salida ---
  uint32_t tu = micros();
  float dt = (tu - tPrev) * 1e-6f; tPrev = tu;
  float paso = rampaPctS * dt;
  bool cambio = false;
  for (int i = 0; i < 2; i++) {
    float o = armado ? objetivo[i] : 0;
    if (salida[i] != o) {
      salida[i] = (salida[i] < o) ? fminf(salida[i] + paso, o) : fmaxf(salida[i] - paso, o);
      cambio = true;
    }
  }
  if (cambio) escribirMotores();

  // --- medición de tasas (cada 1 s) ---
  lazos++;
  if (ahora - tSeg >= 1000) {
    float s = (ahora - tSeg) / 1000.0f;
    imuHz = imuNuevas / s; tofHz = tofNuevas / s; lazoHz = lazos / s;
    imuNuevas = tofNuevas = lazos = 0; tSeg = ahora;
  }

  // --- telemetría ---
  if (streamHz > 0 && ahora - tLinea >= (uint32_t)(1000 / streamHz)) { tLinea = ahora; imprimirLinea(); }
}
