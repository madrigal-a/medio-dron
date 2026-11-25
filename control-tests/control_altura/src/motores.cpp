#include "motores.h"
#include "config.h"

using namespace bicopter;

namespace {
const uint8_t CANAL_IZQ = 0;     // canal LEDC del motor 1
const uint8_t CANAL_DER = 1;     // canal LEDC del motor 2
const uint8_t BITS = 16;         // resolución: el ciclo completo vale 65536
uint32_t frecuencia = PWM_FREQ_HZ;

// Convierte microsegundos de pulso a "duty" del LEDC.
// Periodo = 1 000 000 / frecuencia µs; duty = us / periodo · 65536.
// Ejemplo a 50 Hz: 1500 µs / 20000 µs · 65536 = 4915.
uint32_t dutyDe(uint16_t us) {
  return (uint32_t)((uint64_t)us * frecuencia * 65536ULL / 1000000ULL);
}
}  // namespace

void motoresIniciar(uint32_t frecuenciaHz) {
  frecuencia = frecuenciaHz;
  ledcSetup(CANAL_IZQ, frecuencia, BITS);
  ledcSetup(CANAL_DER, frecuencia, BITS);
  ledcAttachPin(ESC_LEFT_PIN, CANAL_IZQ);
  ledcAttachPin(ESC_RIGHT_PIN, CANAL_DER);
  motoresEscribir(PWM_MIN_US, PWM_MIN_US);   // lo primero: señal válida de 0 % para que el ESC no arranque
}

void motoresCambiarFrecuencia(uint32_t frecuenciaHz) {
  frecuencia = frecuenciaHz;
  ledcSetup(CANAL_IZQ, frecuencia, BITS);
  ledcSetup(CANAL_DER, frecuencia, BITS);
  motoresEscribir(PWM_MIN_US, PWM_MIN_US);
}

void motoresEscribir(uint16_t izquierdoUs, uint16_t derechoUs) {
  // Doble seguridad: nunca menos de 1000 ni más del límite absoluto, pase lo que pase arriba.
  izquierdoUs = constrain(izquierdoUs, PWM_MIN_US, PWM_ABS_LIMIT_US);
  derechoUs = constrain(derechoUs, PWM_MIN_US, PWM_ABS_LIMIT_US);
  ledcWrite(CANAL_IZQ, dutyDe(izquierdoUs));
  ledcWrite(CANAL_DER, dutyDe(derechoUs));
}

uint32_t motoresFrecuencia() { return frecuencia; }
