#pragma once
// =====================================================================
//  sensores — BNO055 (IMU) y VL53L0X (distancia) en el mismo bus I2C.
//
//  BNO055: se lee por registros (sin librería), 100 veces por segundo, en modo IMU
//          (acelerómetro + giroscopio con fusión interna, sin magnetómetro).
//  VL53L0X: librería de Pololu, en modo continuo (~30 lecturas/s), lectura sin bloquear.
//
//  Ángulo del BRAZO: la IMU está pegada acostada y de lado, así que sus ángulos de Euler
//  no sirven directo. Se usa el vector de GRAVEDAD que da el BNO055:
//    - "cero" (brazo horizontal) guarda g0
//    - "eje"  (motor 1 arriba)  guarda el eje de giro = g0 × g1
//    - brazo = ángulo de la gravedad alrededor de ese eje, medido desde g0
//  La calibración se guarda en la memoria del ESP32 (la misma que usa banco_terminal).
// =====================================================================
#include <Arduino.h>
#include "config.h"

// Datos extra que el control necesita además de bicopter::SensorState
struct DatosExtra {
  float azVertical = 0;     // aceleración vertical SIN gravedad (m/s²), + hacia arriba
  float inclinacion = 0;    // inclinación total respecto al brazo horizontal (°), para el corte
  bool tofNuevo = false;    // true justo en la vuelta en que llegó una lectura nueva del ToF
  uint32_t tofUltimoMs = 0; // millis() de la última lectura válida del ToF
  bool brazoCalibrado = false;
  int distTechoMm = -1;     // distancia cruda del ToF al techo (mm); el ToF MIRA HACIA ARRIBA
  float alturaMaxMm = 0;    // cuánto puede subir sin acercarse al techo (cero − margen)
  float imuHz = 0, tofHz = 0;
};

void sensoresIniciar();
// Lee lo que toque (IMU cada 10 ms, ToF cuando haya dato) y llena las dos estructuras.
// Regresa true si en esta llamada llegó un dato nuevo de la IMU (= momento de correr el control).
bool sensoresLeer(bicopter::SensorState& s, DatosExtra& x);
void sensoresReintentar();          // vuelve a iniciar los sensores caídos (solo con motores parados)

void sensoresCero(bicopter::SensorState& s);   // brazo horizontal = 0° y altura actual = 0 mm
bool sensoresEje();                            // aprende el eje del brazo (motor 1 arriba)
void sensoresTofBudget(uint32_t us);
void sensoresInvertirTof();                    // cambia el signo de la altura (se guarda en memoria)
void sensoresI2c();                            // escanea el bus e imprime las direcciones
