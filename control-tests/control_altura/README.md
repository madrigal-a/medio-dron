# Control de altura (PID) â€” medio dron

Firmware PlatformIO para el ESP32 + programa de la compu (`control.py`).
Usa **sin cambios** la librerÃ­a del equipo `lib/control_core` (rama `feature/control-core` de
`bicopter-rail-2dof`): `PidController`, `Kalman1D` y `EscMixer`, y el mismo `config.h`.

## Archivos
| Archivo | QuÃ© hace |
|---|---|
| `include/config.h` | Pines, lÃ­mites y parÃ¡metros del control (igual al del equipo + secciÃ³n "CONTROL DE ALTURA") |
| `lib/control_core/` | LibrerÃ­a del equipo: PID, Kalman y mezclador (copia exacta) |
| `src/motores.cpp` | PWM a los ESC con LEDC (`ledcSetup`/`ledcWrite`), como `motor-tests/arrow-control` |
| `src/sensores.cpp` | BNO055 por registros a 100 Hz, VL53L0X a ~30 Hz, Ã¡ngulo del brazo con `cero`/`eje` |
| `src/main.cpp` | Modos, lazo de control, seguridad, comandos y telemetrÃ­a |
| `control.py` | Pantalla en la compu + latido + grÃ¡ficas (`--graficas`) |

## Altura
El ToF va en el dron **mirando hacia arriba** (mide la distancia al techo). La altura es
`z = (distancia al techo con el carrito abajo) âˆ’ (distancia ahora)`: 0 abajo, crece al subir.
Con el carrito abajo el techo estÃ¡ a ~136 mm â†’ se puede pedir hasta **~100 mm** (35 mm de margen);
si el ToF ve el techo a menos de 20 mm â†’ PARO.

## CÃ³mo funciona (cada 10 ms)
1. **Sensores:** IMU (100 Hz) y ToF (~30 Hz).
2. **Kalman** `[z, vz]`: predice con la aceleraciÃ³n vertical de la IMU (sin su bias, medido en el piso) y corrige con el ToF.
   En reposo: ToF Â±1.6 mm â†’ Kalman Â±1.0 mm.
3. **PID** sobre la altura estimada: `gas = hover + PID(z_ref âˆ’ z)`.
4. **Mezclador:** el mismo gas a los dos motores (el roll va despuÃ©s).
5. **Seguridad:** sin latido de la compu 0.5 s, IMU perdida, brazo > 55Â°, sin ToF 0.3 s en vuelo, z > 210 mm â†’ **PARO**.

### Ganancias por modelo (no a prueba y error)
Cerca del hover: `z'' = bÂ·Î”u`, con `b = 2g / u_hover` (de `T = aÂ·uÂ²`).
Asignando polos `sÂ² + 2Î¶Ï‰n s + Ï‰nÂ²`:

`Kp = Ï‰nÂ²/b`   `Kd = 2Î¶Ï‰n/b`   `Ki = KpÂ·Ï‰nÂ·kifac`   (Ï‰n = 3 rad/s, Î¶ = 1, kifac = 0.1)

Hover medido: **1580 Âµs (58 %)** â†’ b = 2Â·9.81/580 = 0.0338 (m/sÂ²)/Âµs â†’
Kp = 0.266 Âµs/mm, Ki = 0.080 Âµs/(mmÂ·s), Kd = 0.177 Âµs/(mm/s). Se recalculan solas si el despegue aprende otro hover.
Tope por default 68 % (1680 Âµs), lÃ­mite absoluto 1750 Âµs.

### Despegue que aprende el hover
`z 80` con el carrito abajo: el gas arranca en 80 % del hover estimado y sube 4 %/s. Cuando el carrito
sube 15 mm, ese gas (Ã—0.97) se toma como **hover real**, se recalculan las ganancias y entra el PID.
Si llega al tope sin despegar â†’ PARO con aviso.

## Uso
```powershell
pio run -d control-tests/control_altura -t upload --upload-port COM5
py -3.12 control-tests\control_altura\control.py --graficas --max 60
```
Arranca con el carrito **abajo** (toma el cero solo).

| Comando | QuÃ© hace |
|---|---|
| `m 40` | gas manual 40 % (lazo abierto) |
| `z 80` | sube a 80 mm y se queda (despega solo) |
| `baja` | aterrizaje suave y apaga |
| `â†‘ â†“` / `+ -` | Â±1 % en manual, Â±10 mm en altura |
| `hover 45`, `max 60` | hover estimado, tope de gas |
| `wn 3`, `zeta 1`, `kifac 0.1` | ganancias por modelo |
| `kp 0.2`, `ki 0.06`, `kd 0.14` | ganancias a mano (Âµs/mmâ€¦); `auto` regresa al modelo |
| `cero`, `eje`, `ver`, `hz 400` | calibraciÃ³n y ajustes |
| `s`, Esc, Enter vacÃ­o | **PARO** |

## Pruebas en orden
1. **Sin hÃ©lices:** `m 10` (giran), `s`. Luego `z 50`: el gas sube solo hasta el tope y para con
   "no despega" (sin hÃ©lices nunca se levanta) â†’ prueba el despegue y el paro.
2. **Con hÃ©lices, `--max 60`:** `m` subiendo con â†‘ hasta que el carrito apenas se levanta â†’ anota el %,
   `s`, y escribe `hover <ese %>`.
3. `z 50`: despega, aprende el hover y se queda a 50 mm. Luego `z 100`, `z 30`, `baja`.
4. Si oscila: `zeta 1.3` o `wn 2.5`. Si se queda abajo del objetivo: `kifac 0.15`.
