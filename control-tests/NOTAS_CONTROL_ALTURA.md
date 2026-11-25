# Control de altura — estado y hallazgos (25 nov 2026)

Rama `feature/control-altura-pid`. Dos proyectos nuevos en `control-tests/`:

| Carpeta | Qué es |
|---|---|
| `banco_terminal/` | Banco de pruebas: motores por % y lectura de sensores. `banco.py` = pantalla en la terminal + gráficas (`--graficas`) + registro automático en `registros/` |
| `control_altura/` | **PID de altura.** Usa SIN cambios `lib/control_core` de `feature/control-core` (PidController, Kalman1D, EscMixer) y el mismo `config.h`. Incluye `dashboard.html` (Web Serial, flechas, gráficas, grabar CSV) y `control.py` (terminal) |

Para usar el dashboard:
```powershell
pio run -d control-tests/control_altura -t upload --upload-port COM5
py -3 -m http.server 8001 --bind 127.0.0.1 --directory control-tests/control_altura
```
Abrir `http://localhost:8001/dashboard.html` en Chrome/Edge → Conectar → `Altura 50`. Espacio/Esc = PARO.

## Qué funciona (probado en el hardware)
- **Sensores:** BNO055 a **100 Hz** (no 10: los 10 Hz eran solo de la prueba), VL53L0X a **~33 Hz** (budget 33 ms).
  El ToF es el sensor lento; el lazo corre a 100 Hz con la IMU.
- **Motores** por PWM 50 Hz en GPIO25/26, en manual (todos, M1 o M2 por separado).
- **Hover medido: 1580 µs (58 %).** Con 1350 µs (límite del equipo) no despega → tope por default 68 % (1680 µs), absoluto 1750 µs.
- **Seguridades** (todas probadas sin hélices o desarmado): latido de la compu cada 100 ms (sin latido 0.5 s → PARO),
  IMU perdida/congelada, brazo > 55°, ToF perdido 0.3 s en vuelo, techo < 20 mm, tope de gas.
- **Ganancias por modelo** (sin prueba y error): `z'' = b·Δu`, `b = 2g/u_hover` (de `T = a·u²`; la masa se cancela).
  `Kp = ωn²/b`, `Kd = 2ζωn/b`, `Ki = Kp·ωn·0.1`, ωn = 3 rad/s, ζ = 1 → Kp 0.266 µs/mm, Ki 0.080, Kd 0.177.
- **Despegue que aprende el hover:** sube el gas 4 %/s desde 80 % del hover hasta que el carrito sube 15 mm.

## Hallazgos importantes
1. **La IMU va acostada y de lado**: los ángulos de Euler (roll/pitch) se mezclan. Se usa el **vector de gravedad**:
   `cero` (brazo horizontal) + `eje` (motor 1 arriba ~25°) → ángulo real del brazo y su velocidad. Se guarda en la NVS del ESP32.
2. **El BNO055 se traba con un escaneo I²C** (sigue contestando pero da ceros). Se detecta (300 ms sin datos nuevos) y se reinicia;
   el escaneo ya no toca la 0x28 si la IMU está bien.
3. **El vector "gravedad" del BNO055 apunta hacia ARRIBA** (como el acelerómetro en reposo). Signo corregido.
4. **Con los motores prendidos la vibración arruina el acelerómetro:** el Kalman ToF+acel llegó a −800 mm con el carrito en el piso.
   → Por default el Kalman usa **solo el ToF** (velocidad constante, `KF_USAR_ACEL = false`). `acel 1` para volver a probar.
5. **El ToF mira hacia arriba** (distancia al techo): altura = techo al arrancar − techo ahora. Techo a ~140 mm → se puede pedir hasta ~105 mm.
   En la última prueba, al subir el gas el ToF marcó altura **negativa** (−3…−15 mm) → **falta confirmar el signo**:
   subir el carrito a mano; si ALTURA baja, botón **Invertir ToF** (`tofinv`, se guarda).
6. **Un motor le gana al otro / a veces solo arranca uno** con el mismo pulso (los dos reciben exactamente lo mismo):
   umbral de arranque o calibración distinta de los ESC. Probar M1 y M2 por separado sin hélices; compensar con **trim** (←/→).
   Con hélices el brazo llegó a ~10° de inclinación en el despegue.
7. **La IMU a veces no contesta al arrancar** (`no hay BNO055 en 0x28`) y en la siguiente conexión sí → revisar soldaduras/cables
   del BNO (vibración). Se reintenta sola cada 3 s mientras está parado.
8. Bugs propios ya corregidos: comparaciones de `millis()` sin signo que daban PARO falso al armar ("sin latido").

## Pendiente (en orden)
1. Confirmar el signo del ToF subiendo el carrito a mano (punto 5).
2. Revisar cables del BNO055 (punto 7).
3. `Altura 50` con Grabar CSV: ver el reporte `# despegue: …` (gas, z Kalman, z ToF, inclinación).
4. Igualar motores (trim) y después el **PID de roll** (falta J del brazo; `b = 2L/J`, ωn 8–12).
