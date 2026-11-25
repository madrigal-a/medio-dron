# Banco por terminal — hardware del equipo

Firmware para la primera prueba con el ensamble del equipo: **mover los motores desde la terminal y leer los sensores**, midiendo a cuántos Hz llegan de verdad. Es un programa aparte: no toca las ramas del equipo. De ellas solo tomé los pines, las direcciones y los límites de seguridad.

| Qué | Valor |
|---|---|
| Placa | ESP32 DevKit V1 (`esp32dev` / "ESP32 Dev Module") |
| I²C | SDA 21, SCL 22, 100 kHz |
| IMU | BNO055 en 0x28 (ADD a GND), modo IMU, se lee a 100 Hz |
| ToF | VL53L0X en 0x29, budget 33 ms (~30 Hz) |
| ESC | M1 = GPIO25 (izq.), M2 = GPIO26 (der.), PWM 50 Hz, 1000–2000 µs |
| Tope | 35 % = 1350 µs (límite del equipo). Corte a 55°. Auto-paro a 20 s sin comandos |

## Cargar

**PlatformIO** (como el equipo), desde la raíz del repo:
```powershell
pio run -d banco_terminal -t upload --upload-port COM6
pio device monitor -d banco_terminal -p COM6
```
**Arduino IDE:** abrir `banco_terminal.ino`; instalar la librería **VL53L0X de Pololu**; placa **ESP32 Dev Module**. Monitor Serie a **115200** con **New Line**.

Cierra el HTML del equipo o cualquier otro monitor que use COM6.

## Prueba paso a paso

**0. Seguridad.** Primero **sin hélices**. ESP32 solo por USB; LiPo (o fuente con límite de corriente) solo a los ESC; GND común.

**1. Arranque.** Debe salir `# I2C: 0x28 0x29`, `IMU: BNO055 OK` y `ToF: VL53L0X OK`. Si falta uno, `i2c` vuelve a escanear.

**2. Sensores** (motores apagados):
- Mira la columna `IMU __ Hz ToF __ Hz`. Esperado: IMU ~100 Hz, ToF ~30 Hz. **Anótalo.**
- Inclina el brazo hacia el lado del motor 1: ¿cambia `r` o `p`? ¿con qué signo? **Anótalo.**
- Sube el carrito con la mano: ¿`z` aumenta? Luego `cero` en la posición de abajo.

**3. Motores sin hélices:**
- `a` (arma), espera 2 s, luego `5`, `8`, `10`… Anota **a qué % arranca** cada motor.
- `m1 8` y luego `m2 8` (con `s` entre cada uno): confirma cuál es cuál y el sentido de giro.
- `s` o Enter vacío = paro inmediato.

**4. PWM rápido (para el roll):** `s`, `hz 400`, `a`, `8`. Si responden igual que a 50 Hz, podemos controlar el roll a 400 Hz.

**5. Hover (con hélices, carrito en el riel, batería):**
- `rampa 10`, `a`, `15`, luego `+` (1 %) o `++` (0.5 %) hasta que el carrito **apenas despegue**. Ese % es **u₀**. Anota también el voltaje de la batería.
- Si a 35 % no despega: `max 45` y sigue con cuidado.
- `csv` cambia a formato CSV para copiar los datos a un archivo.

## Qué mandarme después
1. Masa de **todo lo que sube y baja** (pesarlo).
2. u₀ (% de hover) y voltaje de la batería.
3. Hz medidos de IMU y ToF.
4. Qué eje (`r` o `p`) es el roll y su signo; si `z` crece al subir.
5. % de arranque de cada motor y si `hz 400` funcionó.

Con 1 y 2 calculo las ganancias del PID de altura (Kp = m·ωn², Kd = 2ζωn·m, Ki ≈ Kp·ωn/10, con ωn ≈ 3 rad/s y ζ ≈ 1).

## Nota
Con PWM los ESC **no responden nada por el serial**: el firmware muestra lo que se les manda (`M1 … M2 … us`) y lo que miden los sensores. Que el motor gira se confirma viéndolo; con hélices también se ve en `z` y en la vibración del giroscopio.

## Comandos
`?` ayuda · `a` armar · `s`/Enter paro · `15` ambos 15 % · `15 17` cada uno · `m1 N`/`m2 N` · `+ - ++ --` · `us 1100` · `max N` · `rampa N` · `t N` auto-paro · `hz N` · `tof N` budget ms · `cero` · `v N` líneas/s · `csv` · `i2c` · `ver`
