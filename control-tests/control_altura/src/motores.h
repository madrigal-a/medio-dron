#pragma once
// =====================================================================
//  motores — salida PWM a los dos ESC con el periférico LEDC del ESP32.
//  Mismo método que las pruebas del equipo (motor-tests/arrow-control):
//  ledcSetup + ledcAttachPin + ledcWrite, resolución de 16 bits.
// =====================================================================
#include <Arduino.h>

void motoresIniciar(uint32_t frecuenciaHz);          // configura los 2 canales y manda 1000 µs
void motoresCambiarFrecuencia(uint32_t frecuenciaHz); // solo con los motores parados
void motoresEscribir(uint16_t izquierdoUs, uint16_t derechoUs);
uint32_t motoresFrecuencia();
