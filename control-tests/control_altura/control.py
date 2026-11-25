"""
Medio dron — CONTROL DE ALTURA desde la compu (habla con control_altura/src/main.cpp).

    py -3.12 control.py                   # pantalla con altura, gas y PID
    py -3.12 control.py --graficas        # además gráficas en vivo
    py -3.12 control.py --max 60          # tope de gas desde el arranque
    py -3.12 control.py --guardar vuelo1.csv

Escribe abajo y Enter:
    m 40        gas manual 40 % (lazo abierto; sirve para buscar el hover)
    z 80        sube a 80 mm y se queda ahí (despega solo y aprende el hover)
    baja        aterriza suave            ↑ ↓ / + -   ±1 % en manual, ±10 mm en altura
    hover 45    gas de hover estimado     max 60      tope de gas
    wn 3 | zeta 1 | kifac 0.1             ganancias por modelo
    kp 2 | ki 0.5 | kd 1                  ganancias a mano (µs/mm ...)   auto = volver al modelo
    cero | eje | ver | hz 400
    s, Esc o Enter vacío = PARO           q = salir (manda PARO)

El programa manda un "latido" cada 100 ms. Si se cierra o se cae el USB, el ESP32 para
los motores en 0.5 s.
Reutiliza la conexión y la pantalla de banco_terminal/banco.py.
"""
import argparse
import os
import re
import sys
import threading
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(AQUI, "..", "banco_terminal"))
import banco  # noqa: E402  (conexión serie, registro, teclado, colores)
from banco import (AMARILLO, CIAN, GRIS, NEGRITA, NORMAL, ROJO, VERDE,  # noqa: E402
                   ESC, N_MENSAJES, barra, buscar_puerto, listar_puertos)

# Columnas del CSV del firmware de control (imprimirCabecera en main.cpp)
banco.CSV_CAMPOS = ["t_ms", "modo", "z_obj", "z_ref", "z_tof", "z_kf", "vz_kf", "u_us",
                    "p_us", "i_us", "d_us", "hover_us", "brazo", "w_brazo", "armado", "imu_hz", "tof_hz",
                    "u2_us", "trim_us"]
MODOS = ["PARADO", "ARMADO", "MANUAL", "DESPEGUE", "ALTURA", "ATERRIZAJE"]
COLOR_MODO = [VERDE, AMARILLO, AMARILLO, ROJO, ROJO, AMARILLO]


class Conexion(banco.Banco):
    """La misma conexión de banco.py + el latido."""

    def __init__(self, port, guardar=None):
        super().__init__(port, guardar)
        self.tope = 68.0                    # tope por default del firmware de control (PWM_SAFE_MAX_US)
        threading.Thread(target=self._latido, daemon=True).start()

    def _latido(self):
        while self.vivo:
            try:
                self.ser.write(b"k\n")      # directo (sin registro) para no llenar el archivo
            except Exception:
                pass
            time.sleep(0.1)


class Pantalla(banco.Tui):
    def ejecutar(self, cmd):
        b = self.b
        cmd = cmd.replace("﻿", "").strip().lower()
        if cmd in ("q", "salir", "exit"):
            self.salir = True
            return
        if cmd in ("", "s", "stop", "paro"):
            b.mandar("s")
            return
        m = re.fullmatch(r"m\s+(\d+(?:\.\d+)?)", cmd)
        if m:
            pct = float(m.group(1))
            if pct > b.tope:
                def respuesta(si, cmd=cmd, pct=pct):
                    if si:
                        b.mandar(f"max {pct:g}")
                        time.sleep(0.15)
                    self._con_armado(cmd)
                self.pregunta = (f"Pediste {pct:g} % y el tope es {b.tope:g} %. ¿Subir el tope a {pct:g} %? (s/n)", respuesta)
                return
            self._con_armado(cmd)
            return
        if re.fullmatch(r"z\s+\d+(?:\.\d+)?", cmd):
            self._con_armado(cmd)
            return
        b.mandar(cmd)

    def _con_armado(self, cmd):
        def f():
            self.b.armar()
            self.b.mandar(cmd)
        self.trabajos.put(f)

    def dibujar(self):
        b, u = self.b, self.b.ultimo
        L = []
        fresco = u is not None and time.time() - b.ultimo_t < 1.0
        modo = int(u["modo"]) if fresco else 0
        L.append(f"{NEGRITA}{CIAN} MEDIO DRON — control de altura {NORMAL}  {b.port}   "
                 f"{COLOR_MODO[modo]}{NEGRITA} {MODOS[modo]} {NORMAL}   tope {b.tope:g} %")
        L.append(f" {ROJO}último paro: {b.ultimo_paro}{NORMAL}" if b.ultimo_paro else "")
        L.append(GRIS + "─" * 78 + NORMAL)
        if not fresco:
            L.append(f" {ROJO}Sin datos del ESP32... (¿cargaste control_altura?){NORMAL}")
            L += [""] * 7
        else:
            # Altura: barra de 0 a 200 mm con el objetivo marcado
            z = u["z_kf"]
            escala = lambda mm: max(0.0, min(mm / 2.0, 100.0))   # 200 mm = 100 %
            L.append(f" ALTURA  {AMARILLO}{barra(escala(z), escala(u['z_obj']), 40)}{NORMAL}  {NEGRITA}{z:6.1f} mm{NORMAL}")
            L.append(f"         objetivo {u['z_obj']:5.0f} mm   setpoint {u['z_ref']:6.1f} mm   ToF {u['z_tof']:5.0f} mm   "
                     f"vel {u['vz_kf']:6.1f} mm/s")
            for nombre, campo in (("M1", "u_us"), ("M2", "u2_us")):
                gas = (u[campo] - 1000) / 10
                L.append(f" {nombre}      {AMARILLO if gas > 0 else GRIS}{barra(gas, b.tope, 40)}{NORMAL}  {gas:5.1f} %  "
                         f"({u[campo]:.0f} µs)" + (f"   hover {u['hover_us'] / 10:4.1f} %  trim {u['trim_us']:+.0f}" if nombre == "M1" else ""))
            L.append(f" PID     P {u['p_us']:7.1f}   I {u['i_us']:7.1f}   D {u['d_us']:7.1f}   µs")
            br = "sin calibrar" if u["brazo"] != u["brazo"] else f"{u['brazo']:6.1f}°  ({u['w_brazo']:6.1f} °/s)"
            L.append(f" BRAZO   {br}")
            L.append(f" IMU {VERDE if u['imu_hz'] > 50 else ROJO}{u['imu_hz']:3.0f} Hz{NORMAL}   "
                     f"ToF {VERDE if u['tof_hz'] > 15 else ROJO}{u['tof_hz']:3.0f} Hz{NORMAL}")
            L.append("")
        L.append(GRIS + "─ mensajes " + "─" * 67 + NORMAL)
        msgs = list(b.mensajes)
        L += [" " + m[:77] for m in msgs] + [""] * (N_MENSAJES - len(msgs))
        L.append(GRIS + "─" * 78 + NORMAL)
        L.append(GRIS + " m 40 | z 80 | baja | ↑↓ | hover, max, wn, zeta, kp ki kd, auto | Esc = PARO | q" + NORMAL)
        if self.pregunta:
            L.append(f" {AMARILLO}{self.pregunta[0]}{NORMAL} ")
        else:
            L.append(f" {NEGRITA}>{NORMAL} {self.entrada}█")
        sys.stdout.write(ESC + "H" + "".join(l + ESC + "K\n" for l in L) + ESC + "J")
        sys.stdout.flush()


def graficas(b, tui):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    fig.canvas.manager.set_window_title("Medio dron — control de altura")
    series = [
        (ax[0], "Altura (mm)", [("z_obj", "objetivo"), ("z_ref", "setpoint"), ("z_tof", "ToF"), ("z_kf", "Kalman")]),
        (ax[1], "Gas (µs)", [("u_us", "ESC"), ("hover_us", "hover + 1000")]),
        (ax[2], "PID (µs)", [("p_us", "P"), ("i_us", "I"), ("d_us", "D")]),
        (ax[3], "Brazo (°)", [("brazo", "brazo")]),
    ]
    lineas = []
    for a, titulo, campos in series:
        a.set_ylabel(titulo)
        a.grid(True, alpha=0.3)
        for campo, nombre in campos:
            (l,) = a.plot([], [], label=nombre, lw=1.2)
            lineas.append((campo, l))
        a.legend(loc="upper left", fontsize=8)
    ax[3].set_xlabel("tiempo (s)")
    fig.tight_layout()

    def actualizar(_):
        if tui.salir or not b.vivo:
            plt.close(fig)
            return []
        filas = list(b.datos)
        if not filas:
            return []
        t = [f["t_ms"] / 1000 for f in filas]
        for campo, l in lineas:
            l.set_data(t, [f[campo] + (1000 if campo == "hover_us" else 0) for f in filas])
        for a in ax:
            a.relim()
            a.autoscale_view()
        ax[3].set_xlim(max(t[0], t[-1] - banco.VENTANA_S), t[-1] + 0.01)
        return []

    anim = FuncAnimation(fig, actualizar, interval=100, cache_frame_data=False)  # noqa: F841
    plt.show()
    tui.salir = True


def main():
    ap = argparse.ArgumentParser(description="Control de altura del medio dron")
    ap.add_argument("--port")
    ap.add_argument("--graficas", action="store_true")
    ap.add_argument("--guardar")
    ap.add_argument("--max", type=float, help="tope de gas en %% desde el arranque")
    ap.add_argument("--sin-cero", action="store_true", help="no tomar el cero automático al arrancar")
    ap.add_argument("--puertos", action="store_true")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    if args.puertos:
        listar_puertos()
        return

    port = args.port or buscar_puerto()
    print(f"Abriendo {port} (el ESP32 se reinicia al abrir)...")
    b = Conexion(port, args.guardar)
    tui = Pantalla(b)
    try:
        time.sleep(2.5)
        b.mandar("v 20")
        if args.max is not None:
            b.mandar(f"max {args.max:g}")
        b.config_lista = True
        if not args.sin_cero:
            t_fin = time.time() + 5
            while time.time() < t_fin and not (b.ultimo and b.ultimo["imu_hz"] > 0 and b.ultimo["tof_hz"] > 0):
                time.sleep(0.1)
            time.sleep(0.3)
            b.mandar("cero")
            b.msg(">> Cero automático: aquí brazo = 0° y altura = 0 mm (arranca con el carrito ABAJO)")
        if args.graficas:
            hilo = threading.Thread(target=tui.correr, daemon=True)
            hilo.start()
            graficas(b, tui)
            hilo.join(1)
        else:
            tui.correr()
    except KeyboardInterrupt:
        b.msg(">> Ctrl+C")
    except Exception as e:
        b.msg(f"!! Error del programa: {e!r}")
    finally:
        b.cerrar()
        print("Últimos mensajes:")
        for m in b.mensajes:
            print("   ", m)
        if b.ultimo_paro:
            print(f"Último paro: {b.ultimo_paro}")
        print(f"Registro completo: {b.registro_ruta}")
        print(">> PARO mandado. Adiós.")


if __name__ == "__main__":
    main()
