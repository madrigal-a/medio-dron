"""
Medio dron — motores y sensores desde la compu (habla con banco_terminal.ino).

    py -3.12 banco.py                    # pantalla fija con los valores y una línea para escribir
    py -3.12 banco.py --graficas         # además abre gráficas en vivo de los sensores
    py -3.12 banco.py --port COM5
    py -3.12 banco.py --guardar prueba1.csv   # guarda los datos para el reporte

Escribe abajo y presiona Enter:
    50          ambos motores al 50 %
    10 11       motor 1 al 10 %, motor 2 al 11 %
    m1 12       solo el motor 1      (m2 12 = solo el motor 2)
    + / -       ambos +1 % / -1 %    (++ / -- = 0.5 %)   también con las flechas ↑ ↓
    s           PARO (también Enter vacío o Esc)
    q           salir (manda PARO antes)
    Otros comandos del firmware pasan tal cual: ver, i2c, cero, hz 400, t 60, max 40, ?

El programa arma solo ('a' + 2 s) la primera vez que pides gas, y si pides más del
tope (35 % por default) te pregunta antes de subirlo.
Al salir (q, Ctrl+C, cerrar la ventana o error) SIEMPRE manda 's'.
"""
import argparse
import collections
import os
import queue
import re
import sys
import threading
import time

import serial
from serial.tools import list_ports

CSV_CAMPOS = ["t_ms", "head", "roll", "pitch", "gx", "gy", "gz", "lax", "lay", "laz",
              "z_mm", "us1", "us2", "armado", "imu_hz", "tof_hz", "brazo", "w_brazo"]
VENTANA_S = 10          # segundos que se ven en las gráficas
N_MENSAJES = 9          # renglones de mensajes en la pantalla


# =====================================================================
#  Conexión con el ESP32
# =====================================================================
class Banco:
    def __init__(self, port, guardar=None):
        self.port = port
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.armado = False
        self.armado_en = 0.0
        self.tope = 35.0
        self.pwm_hz = 50
        self.auto_paro_s = 20
        self.ultimo_cmd = time.time()
        self.vivo = True
        self.datos = collections.deque(maxlen=50 * VENTANA_S)
        self.ultimo = None
        self.ultimo_t = 0.0
        self.mensajes = collections.deque(maxlen=N_MENSAJES)
        self.ultimo_paro = ""
        self.reinicios = 0
        self.t0 = time.time()
        self.config_lista = False       # ya mandamos v/csv: un banner nuevo = el ESP se reinició
        # registro de TODO (comandos y respuestas) para revisar después qué pasó
        os.makedirs(os.path.join(os.path.dirname(os.path.abspath(__file__)), "registros"), exist_ok=True)
        self.registro_ruta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "registros",
                                          time.strftime("banco_%Y%m%d_%H%M%S.txt"))
        self.registro = open(self.registro_ruta, "w", encoding="utf-8")
        self.log = open(guardar, "a", encoding="utf-8") if guardar else None
        if self.log and self.log.tell() == 0:
            self.log.write("pc_t," + ",".join(CSV_CAMPOS) + "\n")
        threading.Thread(target=self._leer, daemon=True).start()

    def msg(self, texto):
        # un mensaje que ya está en la lista se mueve al final y cuenta las veces: "(x3)"
        n = 1
        for viejo in list(self.mensajes):
            if re.sub(r"  \(x\d+\)$", "", viejo) == texto:
                m = re.search(r"\(x(\d+)\)$", viejo)
                n = (int(m.group(1)) if m else 1) + 1
                self.mensajes.remove(viejo)
                break
        self.mensajes.append(texto if n == 1 else f"{texto}  (x{n})")

    # ---------- lo que llega del ESP ----------
    def _leer(self):
        buf = b""
        while self.vivo:
            try:
                buf += self.ser.read(512)
            except (serial.SerialException, OSError, TypeError):
                self.msg("!! Se perdió el puerto serie: el USB se desconectó (¿ruido de los motores? ¿cable?)")
                self.ultimo_paro = "se perdió el USB del ESP32"
                self._reg("!! puerto perdido")
                self.vivo = False
                return
            while b"\n" in buf:
                linea, buf = buf.split(b"\n", 1)
                texto = linea.decode(errors="replace").rstrip("\r")
                self._reg("<  " + texto)
                self._linea(texto)

    def _reg(self, texto):
        try:
            self.registro.write(f"{time.time() - self.t0:9.3f}  {texto}\n")
        except ValueError:
            pass                        # ya cerrado

    def _reinicio(self):
        """El ESP32 se reinició solo: los motores se apagaron. Volver a configurar (sin armar)."""
        self.reinicios += 1
        self.armado = False
        self.ultimo_paro = "EL ESP32 SE REINICIÓ (caída de voltaje o ruido de los motores)"
        self.msg(f"!! EL ESP32 SE REINICIÓ SOLO (vez {self.reinicios}). Los motores se apagaron. "
                 "Suele ser ruido/caída de voltaje de los motores en el USB.")
        tope, t = self.tope, self.auto_paro_s

        def reconfigurar():
            time.sleep(2.0)
            self.mandar("v 20"); self.mandar("csv")
            if tope != 35:
                self.mandar(f"max {tope:g}")
            if t != 20:
                self.mandar(f"t {t}")
        threading.Thread(target=reconfigurar, daemon=True).start()

    def _linea(self, t):
        if "===== Medio dron" in t and self.config_lista:     # banner de arranque de cualquier firmware nuestro
            self._reinicio()
        partes = t.split(",")
        if len(partes) == len(CSV_CAMPOS) and partes[0].isdigit():
            try:
                fila = dict(zip(CSV_CAMPOS, map(float, partes)))
            except ValueError:
                return
            self.datos.append(fila)
            self.ultimo, self.ultimo_t = fila, time.time()
            self.armado = bool(fila["armado"])
            if self.log:
                self.log.write(f"{time.time():.3f},{t}\n")
            return
        if "===== COMANDOS" in t:
            self._en_ayuda = True
        if getattr(self, "_en_ayuda", False):       # la ayuda del firmware no cabe: se salta
            if t.startswith("======="):
                self._en_ayuda = False
            return
        t = t.strip()
        if (not t or t.startswith("t_ms,") or re.match(r"^\d+\.\d+ \|", t)
                or not (t.startswith("#") or t.startswith("PARO"))):   # arranque del chip, avisos del core
            return                                  # cabecera CSV / telemetría en texto del arranque
        if t.startswith("# ARMADO"):
            self.armado, self.armado_en = True, time.time()
        elif t.startswith("PARO"):
            self.armado = False
            m = re.match(r"PARO:\s*([^(]*)", t)
            self.ultimo_paro = (m.group(1).strip() if m else t)
            t = "!! " + t                           # resaltado
        elif t.startswith("# Tope:"):
            m = re.search(r"Tope:\s*([\d.]+)", t)
            if m:
                self.tope = float(m.group(1))
        elif t.startswith("# PWM a"):
            m = re.search(r"PWM a (\d+)", t)
            if m:
                self.pwm_hz = int(m.group(1))
        elif t.startswith("# Auto-paro a"):
            m = re.search(r"a (\d+) s", t)
            if m:
                self.auto_paro_s = int(m.group(1))
        elif t.startswith("# formato texto") or t.startswith("# ") and "líneas/s" in t:
            return                                  # ruido de la configuración inicial
        self.msg(t)

    # ---------- lo que mandamos ----------
    def mandar(self, cmd):
        self.ultimo_cmd = time.time()
        self._reg(">  " + cmd)
        try:
            self.ser.write((cmd + "\n").encode())
        except (serial.SerialException, OSError):
            self.msg(f"!! No se pudo mandar '{cmd}': el puerto no responde")

    def armar(self):
        if self.armado:
            restante = 2.1 - (time.time() - self.armado_en)
            if restante > 0:
                time.sleep(restante)
            return
        self.mandar("a")
        self.msg(">> armando (2 s en 0 %)...")
        time.sleep(2.2)

    def cerrar(self):
        if self.registro.closed:
            return
        try:
            self.mandar("s")
            self.ser.flush()
            time.sleep(0.2)
        except Exception:
            pass
        self.vivo = False
        try:
            self.ser.close()
        except Exception:
            pass
        self._reg("fin")
        self.registro.close()
        if self.log:
            self.log.close()


CHIPS_USB = ("cp210", "ch340", "ch341", "ch343", "ch910", "silicon labs", "wch", "ftdi", "usb serial", "usb-serial")


def es_esp(p):
    desc = f"{p.description} {p.manufacturer or ''}".lower()
    return any(k in desc for k in CHIPS_USB) and "bluetooth" not in desc


def listar_puertos():
    ps = sorted(list_ports.comports(), key=lambda p: p.device)
    if not ps:
        print("No hay ningún puerto COM. ¿Está conectado el USB? ¿El cable es de datos (no solo de carga)?")
    for p in ps:
        marca = "  <- parece el ESP32" if es_esp(p) else ""
        print(f"   {p.device:6} {p.description}{marca}")
    return ps


def buscar_puerto():
    """Elige el COM del ESP32 solo. Si hay varios o ninguno, pregunta."""
    for intento in range(2):
        candidatos = [p for p in list_ports.comports() if es_esp(p)]
        if len(candidatos) == 1:
            p = candidatos[0]
            print(f"ESP32 encontrado: {p.device} ({p.description})")
            return p.device
        if candidatos or intento == 1:
            break
        print("No veo el ESP32 todavía; espero 3 s por si lo estás conectando...")
        time.sleep(3)
    print("Puertos COM disponibles:")
    ps = listar_puertos()
    if not ps:
        sys.exit(1)
    opciones = candidatos or ps
    if len(candidatos) > 1:
        print("Hay más de un posible ESP32.")
    for i, p in enumerate(opciones, 1):
        print(f"  {i}) {p.device}")
    r = input("¿Cuál uso? (número o COMx, Enter = salir): ").strip()
    if not r:
        sys.exit(0)
    if r.isdigit() and 1 <= int(r) <= len(opciones):
        return opciones[int(r) - 1].device
    return r.upper()


NUM = r"\d+(?:\.\d+)?"


def porcentajes(cmd):
    """Lista de % que pide un comando de gas, o None si no es de gas."""
    if re.fullmatch(rf"{NUM}(\s+{NUM})?", cmd):
        return [float(x) for x in cmd.split()]
    m = re.fullmatch(rf"(?:m1|m2|g)\s+({NUM})", cmd)
    return [float(m.group(1))] if m else None


# =====================================================================
#  Pantalla (TUI con códigos ANSI, sin librerías extra)
# =====================================================================
ESC = "\x1b["
VERDE, ROJO, AMARILLO, CIAN, GRIS, NEGRITA, NORMAL = (
    ESC + "32m", ESC + "31m", ESC + "33m", ESC + "36m", ESC + "90m", ESC + "1m", ESC + "0m")


def pct_de(us):
    return (us - 1000) / 10.0


def barra(pct, tope, ancho=30):
    llenos = int(round(max(0.0, min(pct, 100.0)) / 100 * ancho))
    marca = int(round(min(tope, 100.0) / 100 * ancho))
    s = ""
    for i in range(ancho):
        if i < llenos:
            s += "█"
        elif i == marca:
            s += "│"
        else:
            s += "·"
    return s


class Tui:
    def __init__(self, b):
        self.b = b
        self.entrada = ""
        self.pregunta = None            # (texto, callback(si: bool))
        self.trabajos = queue.Queue()   # acciones que pueden tardar (armar)
        self.salir = False
        threading.Thread(target=self._trabajador, daemon=True).start()

    # ---------- acciones ----------
    def _trabajador(self):
        while True:
            f = self.trabajos.get()
            try:
                f()
            except Exception as e:      # el puerto se cerró, etc.
                self.b.msg(f"!! {e}")

    def ejecutar(self, cmd):
        b = self.b
        cmd = cmd.replace("﻿", "").strip().lower()
        if cmd in ("q", "salir", "exit"):
            self.salir = True
            return
        if cmd in ("", "s", "stop", "paro"):
            b.mandar("s")                       # el paro nunca espera en la cola
            return
        if cmd == "csv" or cmd.startswith("v "):
            b.msg(">> Eso lo maneja este programa (usa --graficas o --guardar).")
            return
        pcts = porcentajes(cmd)
        if pcts is not None:
            mayor = max(pcts)
            if mayor > b.tope:
                def respuesta(si, cmd=cmd, mayor=mayor):
                    if si:
                        b.mandar(f"max {mayor:g}")
                        time.sleep(0.15)
                    else:
                        b.msg(">> El firmware lo va a recortar al tope.")
                    self._gas(cmd, mayor)
                self.pregunta = (f"Pediste {mayor:g} % y el tope es {b.tope:g} %. ¿Subir el tope a {mayor:g} %? (s/n)", respuesta)
                return
            self._gas(cmd, mayor)
            return
        if cmd in ("+", "++"):
            u = b.ultimo
            if u and max(pct_de(u["us1"]), pct_de(u["us2"])) >= b.tope - 0.05:
                b.msg(f">> Ya estás en el tope de {b.tope:g} %. Para seguir subiendo escribe: max {b.tope + 10:g}")
                return
            if not b.armado:
                self._gas(cmd, 1)
                return
        b.mandar(cmd)

    def _gas(self, cmd, mayor):
        def f():
            if mayor > 0:
                self.b.armar()
            self.b.mandar(cmd)
        self.trabajos.put(f)

    # ---------- teclado (Windows) ----------
    def teclado(self):
        import msvcrt
        while msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):          # tecla especial
                k = msvcrt.getwch()
                if not self.pregunta:
                    if k == "H":
                        self.ejecutar("+")
                    elif k == "P":
                        self.ejecutar("-")
                continue
            if ch == "\x03":
                raise KeyboardInterrupt
            if ch == "\x1b":                    # Esc = PARO
                self.entrada, self.pregunta = "", None
                self.b.mandar("s")
                continue
            if self.pregunta:
                if ch.lower() in ("s", "y", "n"):
                    _, cb = self.pregunta
                    self.pregunta = None
                    si = ch.lower() in ("s", "y")
                    self.trabajos.put(lambda: cb(si))
                continue
            if ch in ("\r", "\n"):
                cmd, self.entrada = self.entrada, ""
                self.ejecutar(cmd)
            elif ch == "\b":
                self.entrada = self.entrada[:-1]
            elif ch.isprintable() and len(self.entrada) < 40:
                self.entrada += ch

    # ---------- dibujo ----------
    def dibujar(self):
        b, u = self.b, self.b.ultimo
        L = []
        fresco = u is not None and time.time() - b.ultimo_t < 1.0
        est = f"{ROJO}{NEGRITA} ARMADO {NORMAL}" if b.armado else f"{VERDE}desarmado{NORMAL}"
        L.append(f"{NEGRITA}{CIAN} MEDIO DRON — banco {NORMAL}  {b.port}  {est}   "
                 f"tope {b.tope:g} %   PWM {b.pwm_hz} Hz   auto-paro {b.auto_paro_s} s")
        if b.ultimo_paro:
            L.append(f" {ROJO}último paro: {b.ultimo_paro}{NORMAL}"
                     + (f"   {ROJO}{NEGRITA}reinicios del ESP32: {b.reinicios}{NORMAL}" if b.reinicios else ""))
        else:
            L.append("")
        L.append(GRIS + "─" * 78 + NORMAL)

        # motores
        for i, (nombre, campo) in enumerate((("M1 izq", "us1"), ("M2 der", "us2"))):
            us = u[campo] if u else 1000
            p = pct_de(us)
            color = AMARILLO if p > 0 else GRIS
            L.append(f" {nombre}  {color}{barra(p, b.tope)}{NORMAL}  {p:5.1f} %  {us:4.0f} µs")
        girando = u is not None and (u["us1"] > 1000 or u["us2"] > 1000)
        if girando:
            falta = b.auto_paro_s - (time.time() - b.ultimo_cmd)
            L.append(f"         {AMARILLO}auto-paro en {max(0, falta):4.1f} s si no escribes nada (cámbialo con 't 60'){NORMAL}")
        else:
            L.append("")
        L.append(GRIS + "─" * 78 + NORMAL)

        # sensores
        if not fresco:
            L.append(f" {ROJO}Sin datos del ESP32...{NORMAL}")
            L += ["", "", "", ""]
        else:
            if u["imu_hz"] > 0:
                if u["brazo"] == u["brazo"]:            # no es NaN: ya está calibrado
                    L.append(f" BRAZO {NEGRITA}{u['brazo']:7.1f}°{NORMAL}   vel {u['w_brazo']:7.1f} °/s   "
                             f"{GRIS}(0 = horizontal, + = motor 1 arriba){NORMAL}")
                else:
                    L.append(f" BRAZO {AMARILLO}sin calibrar: brazo horizontal → 'cero', luego motor 1 arriba ~25° → 'eje'{NORMAL}")
                L.append(f" IMU  {VERDE}{u['imu_hz']:3.0f} Hz{NORMAL}   {GRIS}crudos: roll {u['roll']:6.1f}  pitch {u['pitch']:6.1f}  head {u['head']:6.1f}{NORMAL}")
                L.append(f"      giro  {u['gx']:7.1f} {u['gy']:7.1f} {u['gz']:7.1f} °/s    acel {u['lax']:6.2f} {u['lay']:6.2f} {u['laz']:6.2f} m/s²")
            else:
                L.append(f" IMU  {ROJO}sin datos (BNO055 no contesta en 0x28){NORMAL}")
                L += ["", ""]
            if u["z_mm"] != -9999:
                L.append(f" ToF  {VERDE}{u['tof_hz']:3.0f} Hz{NORMAL}   z {u['z_mm']:6.0f} mm")
            else:
                L.append(f" ToF  {ROJO}sin datos (VL53L0X no contesta en 0x29){NORMAL}")
            L.append("")
        L.append(GRIS + "─ mensajes " + "─" * 67 + NORMAL)
        msgs = list(b.mensajes)
        L += [" " + m[:77] for m in msgs] + [""] * (N_MENSAJES - len(msgs))
        L.append(GRIS + "─" * 78 + NORMAL)
        L.append(GRIS + " 50 | 10 11 | m1 12 | ↑↓ ±1 % | Esc/Enter/s = PARO | cero, eje, ver, hz 400 | q salir" + NORMAL)
        if self.pregunta:
            L.append(f" {AMARILLO}{self.pregunta[0]}{NORMAL} ")
        else:
            L.append(f" {NEGRITA}>{NORMAL} {self.entrada}█")

        sys.stdout.write(ESC + "H" + "".join(l + ESC + "K\n" for l in L) + ESC + "J")
        sys.stdout.flush()

    def correr(self):
        os.system("")                                   # activa los códigos ANSI en Windows
        sys.stdout.write(ESC + "?1049h" + ESC + "?25l")  # pantalla aparte, sin cursor
        try:
            while not self.salir and self.b.vivo:
                self.teclado()
                self.dibujar()
                time.sleep(0.05)
        finally:
            sys.stdout.write(ESC + "?25h" + ESC + "?1049l")
            sys.stdout.flush()


# =====================================================================
#  Gráficas
# =====================================================================
def graficas(b, tui):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    fig.canvas.manager.set_window_title("Medio dron — sensores en vivo")
    series = [
        (ax[0], "Ángulo brazo (°)", [("brazo", "brazo (0 = horizontal)")]),
        (ax[1], "Vel. brazo (°/s)", [("w_brazo", "vel. brazo")]),
        (ax[2], "Altura ToF (mm)", [("z_mm", "z")]),
        (ax[3], "Motores (µs)", [("us1", "M1"), ("us2", "M2")]),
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
            l.set_data(t, [float("nan") if (campo == "z_mm" and f[campo] == -9999) else f[campo] for f in filas])
        for a in ax:
            a.relim()
            a.autoscale_view()
        ax[3].set_xlim(max(t[0], t[-1] - VENTANA_S), t[-1] + 0.01)
        return []

    anim = FuncAnimation(fig, actualizar, interval=100, cache_frame_data=False)  # noqa: F841
    plt.show()
    tui.salir = True                    # cerrar la ventana también cierra el programa


def main():
    ap = argparse.ArgumentParser(description="Motores y sensores del medio dron")
    ap.add_argument("--port", help="puerto del ESP32 (ej. COM5)")
    ap.add_argument("--graficas", action="store_true", help="gráficas en vivo de los sensores")
    ap.add_argument("--guardar", help="archivo CSV donde guardar los datos de los sensores")
    ap.add_argument("--max", type=float, help="tope de gas en %% desde el arranque (default del firmware: 35)")
    ap.add_argument("--puertos", action="store_true", help="solo lista los puertos COM y sale")
    ap.add_argument("--sin-cero", action="store_true", help="no tomar el cero automático al arrancar")
    args = ap.parse_args()
    try:
        sys.stdout.reconfigure(encoding="utf-8")     # para █ ─ ° en cualquier consola
    except Exception:
        pass
    if args.puertos:
        listar_puertos()
        return

    port = args.port or buscar_puerto()
    print(f"Abriendo {port} (el ESP32 se reinicia al abrir)...")
    b = Banco(port, args.guardar)
    tui = Tui(b)
    try:
        time.sleep(2.5)                     # arranque del ESP32
        b.mandar("v 20")                    # 20 datos por segundo, en CSV
        b.mandar("csv")
        if args.max is not None:
            b.mandar(f"max {args.max:g}")
        b.config_lista = True
        if not args.sin_cero:
            # La posición en la que arranca el programa es el cero (brazo y altura).
            # Se espera a que la IMU dé datos (máx. 5 s); 'cero' se puede repetir cuando quieras.
            t_fin = time.time() + 5
            while time.time() < t_fin and not (b.ultimo and b.ultimo["imu_hz"] > 0):
                time.sleep(0.1)
            if b.ultimo and b.ultimo["imu_hz"] > 0:
                time.sleep(0.3)                     # que el filtro del BNO se asiente
                b.mandar("cero")
                b.msg(">> Cero automático: esta posición es brazo = 0° y z = 0 (escribe 'cero' para repetirlo)")
            else:
                b.msg(">> Sin IMU al arrancar: no se tomó el cero automático")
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
        b._reg(f"!! excepción {e!r}")
    finally:
        b.cerrar()
        # Resumen en la pantalla normal, para que se vea por qué terminó
        if tui.salir:
            print(">> Saliste con q.")
        elif not b.vivo and b.ultimo_paro.startswith("se perdió"):
            print("!! El programa terminó porque SE DESCONECTÓ EL USB del ESP32.")
        print("Últimos mensajes:")
        for m in b.mensajes:
            print("   ", m)
        if b.ultimo_paro:
            print(f"Último paro: {b.ultimo_paro}")
        if b.reinicios:
            print(f"!! El ESP32 se reinició solo {b.reinicios} vez/veces.")
        print(f"Registro completo: {b.registro_ruta}")
        print(">> PARO mandado. Adiós.")


if __name__ == "__main__":
    main()
