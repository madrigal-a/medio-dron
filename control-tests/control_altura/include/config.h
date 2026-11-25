#pragma once
// =====================================================================
//  config.h — todos los pines, límites y valores del control en un lugar.
//  La primera parte es IGUAL al config.h del repo del equipo (firmware/include/config.h).
//  La segunda parte ("CONTROL DE ALTURA") es nueva.
// =====================================================================
#include <cstdint>

namespace bicopter {

// ---------------- Igual que el repo del equipo ----------------
// Bus I2C (BNO055 + VL53L0X comparten SDA/SCL)
constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr uint32_t I2C_FREQ_HZ = 100000;   // el equipo tenía 400 kHz; el BNO055 estira el reloj → 100 kHz es más seguro

constexpr uint8_t BNO055_I2C_ADDR = 0x28;  // ADD del BNO055 a GND
constexpr uint8_t TOF_I2C_ADDR = 0x29;     // VL53L0X (dirección de fábrica)

// Salidas PWM a los ESC
constexpr uint8_t ESC_LEFT_PIN = 25;       // motor 1 (izquierdo)
constexpr uint8_t ESC_RIGHT_PIN = 26;      // motor 2 (derecho)

// Límites físicos y de seguridad
constexpr uint32_t PWM_FREQ_HZ = 50;       // se puede cambiar con el comando "hz" (50..490)
constexpr uint16_t PWM_MIN_US = 1000;      // 0 % de gas
// El equipo tenía 1350/1500 µs, pero el hover MEDIDO es 1580 µs (58 %), así que esos límites
// no dejan despegar. Tope = hover + 10 % para que el PID tenga margen de corrección.
constexpr uint16_t PWM_SAFE_MAX_US = 1680; // tope por default (68 %); se cambia con el comando "max"
constexpr uint16_t PWM_ABS_LIMIT_US = 1750;// nunca se pasa de aquí aunque pidan más (75 %)
constexpr float ANGLE_CUTOFF_DEG = 55.0f;  // corte por inclinación del brazo
constexpr float RAIL_MIN_MM = 0.0f;
constexpr float RAIL_MAX_MM = 230.0f;      // largo útil del riel
constexpr uint32_t WATCHDOG_MS = 500;      // sin "latido" de la compu en este tiempo → PARO

// Estructuras de intercambio (las mismas del equipo)
struct SensorState {
    float z_mm = 0.0f;         // altura medida por el ToF, desde el cero (mm)
    float theta_deg = 0.0f;    // ángulo del brazo (°), 0 = horizontal, + = motor 1 arriba
    float omega_dps = 0.0f;    // velocidad angular del brazo (°/s)
    bool tof_ok = false;
    bool imu_ok = false;
    uint32_t ts_ms = 0;
};

struct ControlCommand {
    uint16_t esc_left_us = PWM_MIN_US;
    uint16_t esc_right_us = PWM_MIN_US;
    bool armed = false;
};

// ---------------- CONTROL DE ALTURA (nuevo) ----------------
constexpr float G = 9.81f;                 // m/s²
constexpr uint32_t CONTROL_HZ = 100;       // el lazo corre a la velocidad de la IMU
constexpr uint32_t TOF_BUDGET_US = 33000;  // ~30 lecturas por segundo del VL53L0X

// Modelo de la planta (para calcular las ganancias, ver main.cpp → calcularGanancias)
//   m·z'' = F − m·g,  F ≈ empuje de hover + (dF/du)·Δu
//   Cerca del hover: z'' = b·Δu  con  b = 2·g / u_hover   [ (m/s²) por µs ]
//   (sale de T = a·u²  →  dT/du = 2·T0/u0, con 2 motores y T0 = m·g/2)
constexpr float HOVER_US_INICIAL = 580.0f; // µs ARRIBA de 1000: hover MEDIDO = 1580 µs (58 %). Se reaprende al despegar.
constexpr float WN_ALTURA = 3.0f;          // rad/s: qué tan rápido responde (tiempo de subida ≈ 1.8/wn ≈ 0.6 s)
constexpr float ZETA_ALTURA = 1.0f;        // amortiguamiento: 1 = sin sobrepaso
constexpr float KI_FACTOR = 0.1f;          // Ki = Kp·wn·KI_FACTOR

// Despegue que aprende el hover
constexpr float DESPEGUE_INICIO = 0.8f;    // empieza en 80 % del hover estimado
constexpr float DESPEGUE_RAMPA_US_S = 40;  // y sube 40 µs/s (4 %/s) hasta que el carrito se levanta
constexpr float DESPEGUE_Z_M = 0.015f;     // se considera "despegado" a 15 mm sobre el cero
constexpr float HOVER_APRENDIDO = 0.97f;   // el hover aprendido es el 97 % del gas al despegar

// Altura. OJO: el ToF va en el dron MIRANDO HACIA ARRIBA y mide la distancia al techo.
// La altura z se calcula como (distancia al techo con el carrito abajo) − (distancia ahora):
// z = 0 abajo y crece al subir.
constexpr float Z_VEL_M_S = 0.05f;         // el setpoint se mueve como máximo 5 cm/s (sin escalones)
constexpr float Z_MAX_REF_M = 0.18f;       // altura máxima que se puede pedir (además del límite del techo)
constexpr float TECHO_MARGEN_MM = 35.0f;   // no se puede pedir una altura a menos de 35 mm del techo
constexpr float TECHO_CORTE_MM = 20.0f;    // si el ToF ve el techo a menos de 20 mm → PARO
constexpr float ATERRIZADO_M = 0.012f;     // abajo de esto, aterrizando → se apagan los motores
constexpr uint32_t TOF_PERDIDO_MS = 300;   // en vuelo, sin ToF válido este tiempo → PARO

// Filtro de Kalman de altura (estado [z, vz], entrada = aceleración vertical de la IMU)
// Sintonía: Q chico = confía en el modelo (acelerómetro); R chico = confía en el ToF.
constexpr float KF_Q_POS = 1e-6f;          // ruido de proceso en posición
constexpr float KF_Q_VEL = 0.002f;         // ruido de proceso en velocidad (~ruido del acelerómetro², m²/s³)
constexpr float KF_R_TOF = 4e-6f;          // ruido del ToF: (2 mm)² en m² (medido en el piso: ~1.7 mm)
// Prueba del 25 nov: con los motores prendidos la VIBRACIÓN arruina el acelerómetro
// (el Kalman llegó a −800 mm con el carrito en el piso). Por eso, por default, el Kalman usa
// SOLO el ToF (modelo de velocidad constante). Como ya no "sabe" la aceleración, su ruido de
// proceso en velocidad tiene que ser mayor para poder seguir al carrito cuando acelera.
constexpr bool KF_USAR_ACEL = false;       // "acel 1" para volver a probar con el acelerómetro
constexpr float KF_Q_VEL_SIN_ACEL = 0.5f;  // m²/s³: permite aceleraciones de ~0.7 m/s²

}  // namespace bicopter
