"""Visor del CleanBot por UDP: estado, mapa de limpieza, RPM y PWM de las ruedas en vivo,
ordenes remotas (limpiar, detener, velocidad, ventilador) y registro en CSV.

La ESP32 puente reenvia cada 100 ms la linea de la Pico:
    seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b,
    tof_mm,tof,borde,succion,succion_permitida,vel,choque,inclinacion,imu_fallos,pausa,
    rumbo_meta,rutina,imu_muestras,ordenes_rechazadas
(tambien se aceptan las lineas de firmwares anteriores, de 7, 13, 16, 18, 19 o 23 campos,
y cualquier linea de 23 campos o mas: los campos que vengan despues se ignoran).
borde: 0 = piso, 1 = vacio a la izquierda, 2 = a la derecha, 3 = ambos (choque igual).
La franja de sensores marca en gris los bordes y parachoques que aun no se han visto
cambiar ("sin probar"): tocar cada parachoques y levantar el robot los deja en verde.
Las RPM van en el sentido del carro: positivo = hacia adelante en las dos ruedas.

Uso:
    pip install matplotlib
    python trayectoria_udp.py              # escucha en el puerto 5005
    python trayectoria_udp.py --puerto 6000

Teclas: z limpiar, espacio detener (pausa), c continuar, r restablecer tras una falla,
- / + velocidad, v ventilador, b rebote, l linea recta.

En Windows, la primera vez aparece el aviso del firewall: permitir Python en
redes privadas. El PC y la ESP32 deben estar en la misma red (p. ej. el hotspot).
No hace falta configurar ninguna IP. El CSV queda en herramientas/datos/.
"""
import argparse
import csv
import math
import os
import socket
import time
from collections import deque
from datetime import datetime

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Arc, Circle, FancyBboxPatch, Polygon

# Paleta igual a la pagina del celular
FONDO, TARJETA, TEXTO, SUAVE, LINEA = "#f3f5f8", "#ffffff", "#15181d", "#6b7380", "#e3e7ee"
AZUL, AZUL_SUAVE, NARANJA, VERDE = "#2563eb", "#c9d8fb", "#f97316", "#16a34a"
AMBAR, AMBAR_SUAVE, ROJO, ROJO_SUAVE, PISO = "#d97706", "#fdf0d9", "#dc2626", "#fde3e3", "#eef2f7"
TONOS = {"limpiando": (AZUL, "#dbe7ff"), "aviso": (AMBAR, AMBAR_SUAVE),
         "error": (ROJO, ROJO_SUAVE), "quieto": (SUAVE, PISO)}

# Estado del robot en palabras: titulo, mensaje, tono, icono
MODOS = {
    "CALIBRANDO": ("Preparando", "Calibrando sensores. No muevas el robot.", "quieto", "reloj"),
    "REPOSO": ("Listo", "Ponlo en el piso y oprime Limpiar.", "quieto", "ok"),
    "LIMPIEZA": ("Limpiando", "Recorriendo el piso.", "limpiando", "robot"),
    "EVASION": ("Esquivando", "Encontró un obstáculo y busca otro camino.", "aviso", "aviso"),
    "ESPERA_TOF": ("Revisando el camino", "Espera una lectura del sensor de distancia.", "aviso", "reloj"),
    "BORDE": ("Borde detectado", "Hay un escalón o vacío. Se aleja de él.", "aviso", "aviso"),
    "CHOQUE": ("Choque", "Tocó algo con el parachoques y retrocede.", "aviso", "aviso"),
    "SEGURIDAD": ("Detenido", "Se detuvo por seguridad.", "error", "error"),
    "DEPOSITO_LLENO": ("Depósito lleno", "Vacía el depósito y oprime Continuar.", "error", "cubo"),
}
ALERTAS = {
    "deposito lleno": "Vacía el depósito y oprime Continuar.",
    "vuelco": "Se volcó. Ponlo derecho sobre el piso, oprime Continuar (R) y luego Limpiar (Z).",
    "atasco": "Una rueda está trabada. Revisa que nada la frene.",
    "ToF fallo": "Falla del sensor de distancia. Revisa su conexión; si quedó en pausa, Continuar (C).",
    "evasion bloqueada": "Quedó encerrado. Muévelo a un lugar despejado.",
    "borde": "Detectó un borde o quedó levantado. Ponlo en piso firme, oprime Continuar (R) y luego Limpiar (Z).",
    "choques repetidos": "Chocó varias veces seguidas. Despeja el camino.",
    "giro trabado": "No logra girar. Revisa que nada lo trabe.",
    "encoder invertido": "Falla en el sensor de un motor.",
    "IMU sin datos": "No llegan datos del sensor de giro (IMU). Revisa su conexión; al volver, oprime Continuar.",
    "recorrido terminado": "Terminó de limpiar el área. Oprime Limpiar (Z) para otro recorrido.",
}
RUTINAS = {"rebote": "Avanza y gira al encontrar un obstáculo.",
           "zigzag": "Recorre el piso en carriles.",
           "recta": "Avanza en línea recta."}
ACTIVOS = ("LIMPIEZA", "EVASION", "ESPERA_TOF", "BORDE", "CHOQUE")
FALLAS = ("SEGURIDAD", "DEPOSITO_LLENO")          # Continuar manda R (restablecer)
EVENTOS = {"EVASION": "Obstáculo", "BORDE": "Borde", "CHOQUE": "Choque"}   # marcas en el mapa

ANCHO_LIMPIEZA_MM = 180   # franja que cubre el robot al pasar
CELDA_MM = 50             # resolucion para estimar el area
VENTANA_S = 30.0          # segundos que se ven en las graficas de RPM y PWM
PASO_VEL = 10             # RPM por cada toque de - / +
VEL_MIN, VEL_MAX = 30, 150
PUERTO_HOLA = 5006        # la ESP escucha aqui el aviso de que el PC esta conectado
ORDEN_REINTENTOS = 3      # envios UDP por orden, espaciados sin bloquear la ventana
ORDEN_INTERVALO_S = 0.1
LIMPIAR_ESPERA_S = 3.0    # plazo para confirmar que la Pico arranco antes de borrar el mapa
RUTINA_DE_ORDEN = {"B": "rebote", "Z": "zigzag", "L": "recta"}
CARPETA_DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
COLUMNAS = ["seq", "t_ms", "x_mm", "y_mm", "yaw_deg", "modo", "alerta",
            "meta_a", "rpm_a", "meta_b", "rpm_b", "pwm_a", "pwm_b", "tof_mm", "tof", "borde",
            "succion", "succion_permitida", "vel", "choque", "inclinacion", "imu_fallos", "pausa",
            "rumbo_meta", "rutina", "imu_muestras", "ordenes_rechazadas"]

# Se liberan las teclas que matplotlib usa por defecto (l = escala log, r = vista inicial...)
for _clave, _tecla in (("keymap.yscale", "l"), ("keymap.home", "r"), ("keymap.forward", "v"),
                       ("keymap.back", "b"), ("keymap.back", "c")):
    if _clave in plt.rcParams and _tecla in plt.rcParams[_clave]:
        plt.rcParams[_clave].remove(_tecla)
plt.rcParams.update({"font.family": ["Segoe UI", "DejaVu Sans"], "font.size": 10, "text.color": TEXTO,
                     "axes.edgecolor": LINEA, "axes.labelcolor": SUAVE,
                     "xtick.color": SUAVE, "ytick.color": SUAVE})


def parsear(linea):
    """Convierte una linea CSV en dict; devuelve None si viene mal formada."""
    partes = linea.strip().split(",")
    if len(partes) not in (7, 13, 16, 18, 19) and len(partes) < 23:
        return None
    try:
        m = {"seq": int(partes[0]), "t_ms": int(partes[1]), "x": float(partes[2]),
             "y": float(partes[3]), "yaw": float(partes[4]), "modo": partes[5], "alerta": partes[6]}
        if len(partes) >= 13:
            (m["meta_a"], m["rpm_a"], m["meta_b"], m["rpm_b"],
             m["pwm_a"], m["pwm_b"]) = (float(v) for v in partes[7:13])
        if len(partes) >= 16:
            m["tof_mm"], m["tof"], m["borde"] = int(partes[13]), partes[14], int(partes[15])
        if len(partes) >= 18:
            m["succion"], m["succion_permitida"] = int(partes[16]), int(partes[17])
        if len(partes) >= 19:
            m["vel"] = float(partes[18])
        if len(partes) >= 23:
            m["choque"], m["incl"] = int(partes[19]), float(partes[20])
            m["imu_fallos"], m["pausa"] = int(partes[21]), int(partes[22])
        if len(partes) >= 27:
            m["rumbo_meta"], m["rutina"] = float(partes[23]), partes[24]
            m["imu_muestras"], m["ordenes_rechazadas"] = int(partes[25]), int(partes[26])
        return m
    except ValueError:
        return None


def formato_tiempo(s):
    return f"{int(s) // 60}:{int(s) % 60:02d}"


def coma(v, dec=1):
    return f"{v:.{dec}f}".replace(".", ",")


class Boton:
    """Boton redondeado dibujado en su propio eje; se oprime con clic."""

    def __init__(self, fig, rect, texto, al_oprimir, fondo=TARJETA, color=TEXTO, borde=LINEA, tam=11):
        self.ax = fig.add_axes(rect)
        self.ax.set_axis_off()
        fig.patches.append(FancyBboxPatch(rect[:2], rect[2], rect[3], boxstyle="round,pad=0,rounding_size=0.012",
                                          transform=fig.transFigure, facecolor=fondo, edgecolor=borde, lw=1.5))
        self.texto = fig.text(rect[0] + rect[2] / 2, rect[1] + rect[3] / 2, texto, ha="center", va="center",
                              fontsize=tam, fontweight="bold", color=color)
        self.al_oprimir = al_oprimir
        # matplotlib guarda los metodos con referencia debil: con lambda el boton no se pierde
        fig.canvas.mpl_connect("button_press_event", lambda e: self._clic(e))

    def _clic(self, evento):
        if evento.inaxes is self.ax:
            self.al_oprimir()


def main():
    ap = argparse.ArgumentParser(description="Visor del CleanBot por UDP")
    ap.add_argument("--puerto", type=int, default=5005)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.bind(("0.0.0.0", args.puerto))
    sock.setblocking(False)

    os.makedirs(CARPETA_DATOS, exist_ok=True)
    nombre_csv = os.path.join(CARPETA_DATOS, datetime.now().strftime("trayectoria_%Y%m%d_%H%M%S.csv"))
    archivo = open(nombre_csv, "w", newline="")
    escritor = csv.writer(archivo)
    escritor.writerow(COLUMNAS)
    print(f"Escuchando UDP en el puerto {args.puerto}. Guardando en {nombre_csv}")

    # Recorrido actual (se reinicia con cada recorrido nuevo o si la Pico se reinicia)
    xs, ys, celdas, eventos = [], [], set(), []
    serie = {k: deque() for k in ("t", "meta_a", "rpm_a", "meta_b", "rpm_b", "pwm_a", "pwm_b")}
    est = {"ultimo": None, "seq_previo": None, "perdidos": 0, "recibidos": 0, "t_ultimo": None,
           "t_hola": 0.0, "ip_esp": None, "tiempo_s": 0.0, "dist_mm": 0.0, "t_previo": None,
           "modo_previo": None, "vista": None, "icono": None, "vel_pedida": None, "t_pedida": 0.0,
           "imu_n": None, "imu_t": 0.0, "reenvio": None, "pendiente_limpiar": None}
    # Lecturas vistas de cada borde y parachoques: probado cuando ya cambio al menos una vez
    vistos = {k: set() for k in ("borde_izq", "borde_der", "choque_izq", "choque_der")}

    fig = plt.figure(figsize=(14, 8), facecolor=FONDO)
    fig.canvas.manager.set_window_title("CleanBot")

    def tarjeta(x0, y0, w, h):
        fig.patches.append(FancyBboxPatch((x0, y0), w, h, boxstyle="round,pad=0,rounding_size=0.012",
                                          transform=fig.transFigure, facecolor=TARJETA,
                                          edgecolor=LINEA, lw=1, zorder=-5))

    # Encabezado y conexion
    fig.text(0.03, 0.945, "CleanBot", fontsize=20, fontweight="bold")
    fig.patches.append(FancyBboxPatch((0.845, 0.93), 0.13, 0.04, boxstyle="round,pad=0,rounding_size=0.02",
                                      transform=fig.transFigure, facecolor=TARJETA, edgecolor=LINEA))
    t_punto = fig.text(0.856, 0.943, "●", color=SUAVE, fontsize=10)
    t_conexion = fig.text(0.871, 0.943, "Esperando al robot", color=SUAVE, fontsize=10)

    # Tarjeta de estado y cifras
    tarjeta(0.03, 0.78, 0.94, 0.13)
    fondo_icono = FancyBboxPatch((0.045, 0.80), 0.05, 0.09, boxstyle="round,pad=0,rounding_size=0.012",
                                 transform=fig.transFigure, facecolor=PISO, edgecolor="none", zorder=-4)
    fig.patches.append(fondo_icono)
    ax_ic = fig.add_axes((0.045, 0.80, 0.05, 0.09))
    t_titulo = fig.text(0.11, 0.855, "Conectando...", fontsize=20, fontweight="bold")
    t_mensaje = fig.text(0.11, 0.818, "Buscando al robot en la red", fontsize=11, color=SUAVE)
    t_cifras = []
    for i, nombre in enumerate(("Tiempo limpiando", "Área cubierta", "Recorrido", "Datos recibidos")):
        x0 = 0.42 + i * 0.14
        fig.add_artist(plt.Line2D([x0 - 0.012, x0 - 0.012], [0.80, 0.89], transform=fig.transFigure, color=LINEA))
        t_cifras.append(fig.text(x0, 0.852, "-", fontsize=18, fontweight="bold"))
        fig.text(x0, 0.818, nombre, fontsize=10, color=SUAVE)

    def dibujar_icono(nombre, color):
        ax_ic.clear()
        ax_ic.set_xlim(-1, 1)
        ax_ic.set_ylim(-1, 1)
        ax_ic.set_aspect("equal")
        ax_ic.set_axis_off()
        k = {"color": color, "lw": 2.4, "solid_capstyle": "round"}
        if nombre == "robot":
            ax_ic.add_patch(Circle((0, 0), 0.55, fill=False, ec=color, lw=2.4))
            ax_ic.add_patch(Arc((0, 0), 0.75, 0.75, theta1=40, theta2=140, color=color, lw=2.4))
            ax_ic.add_patch(Circle((0, -0.05), 0.13, color=color))
        elif nombre == "ok":
            ax_ic.add_patch(Circle((0, 0), 0.55, fill=False, ec=color, lw=2.4))
            ax_ic.plot([-0.25, -0.05, 0.28], [0.0, -0.2, 0.2], **k)
        elif nombre == "aviso":
            ax_ic.add_patch(Polygon([(0, 0.6), (-0.62, -0.45), (0.62, -0.45)], closed=True,
                                    fill=False, ec=color, lw=2.4, joinstyle="round"))
            ax_ic.plot([0, 0], [0.22, -0.08], **k)
            ax_ic.plot([0], [-0.25], "o", color=color, ms=3)
        elif nombre == "error":
            ax_ic.add_patch(Circle((0, 0), 0.55, fill=False, ec=color, lw=2.4))
            ax_ic.plot([0, 0], [0.3, -0.05], **k)
            ax_ic.plot([0], [-0.25], "o", color=color, ms=3)
        elif nombre == "cubo":
            ax_ic.add_patch(Polygon([(-0.45, 0.3), (0.45, 0.3), (0.35, -0.55), (-0.35, -0.55)],
                                    closed=True, fill=False, ec=color, lw=2.4))
            ax_ic.plot([-0.58, 0.58], [0.3, 0.3], **k)
            ax_ic.plot([-0.18, -0.18, 0.18, 0.18], [0.3, 0.5, 0.5, 0.3], **k)
        else:   # reloj
            ax_ic.add_patch(Circle((0, 0), 0.55, fill=False, ec=color, lw=2.4))
            ax_ic.plot([0, 0, 0.22], [0.32, 0, -0.14], **k)

    # Franja de sensores: verde normal, ambar detecta algo, rojo falla, gris sin probar
    tarjeta(0.03, 0.695, 0.94, 0.065)
    fig.text(0.045, 0.735, "Sensores", fontsize=12, fontweight="bold", va="center")
    fig.text(0.045, 0.712, "gris = sin probar", fontsize=8, color=SUAVE, va="center")
    chips = {}
    for i, (clave, nombre) in enumerate((("tof", "ToF"), ("borde_izq", "Borde izq."), ("borde_der", "Borde der."),
                                         ("choque_izq", "Choque izq."), ("choque_der", "Choque der."),
                                         ("incl", "Inclinación"), ("imu", "IMU"))):
        x0 = 0.125 + i * 0.12
        fig.patches.append(FancyBboxPatch((x0, 0.705), 0.112, 0.045, boxstyle="round,pad=0,rounding_size=0.012",
                                          transform=fig.transFigure, facecolor=FONDO, edgecolor="none", zorder=-4))
        chips[clave] = (fig.text(x0 + 0.006, 0.7275, "●", color=LINEA, fontsize=11, va="center"),
                        fig.text(x0 + 0.022, 0.737, nombre, fontsize=8.5, color=SUAVE, va="center"),
                        fig.text(x0 + 0.022, 0.717, "-", fontsize=10, fontweight="bold", va="center"))

    def pintar_chip(clave, valor, color, probado=True):
        punto, nombre, texto = chips[clave]
        punto.set_color(color if probado else "#b8c0cc")
        texto.set_text(valor)
        texto.set_color(color if color in (AMBAR, ROJO) else TEXTO)
        base = nombre.get_text().rstrip(" ✓")
        nombre.set_text(base + (" ✓" if probado and clave in vistos else ""))

    # Mapa de limpieza
    tarjeta(0.03, 0.10, 0.50, 0.575)
    fig.text(0.05, 0.64, "Mapa de limpieza", fontsize=13, fontweight="bold")
    t_escala = fig.text(0.51, 0.64, "", fontsize=9, color=SUAVE, ha="right")
    ax = fig.add_axes((0.05, 0.125, 0.46, 0.50), facecolor=PISO)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_xticks([])
    ax.set_yticks([])
    (l_rejilla,) = ax.plot([], [], ".", color="#cfd7e3", ms=3, zorder=1)
    (l_franja,) = ax.plot([], [], color=AZUL_SUAVE, solid_capstyle="round", solid_joinstyle="round", zorder=2)
    (l_tray,) = ax.plot([], [], color=AZUL, lw=1.2, alpha=0.6, zorder=3)
    (p_inicio,) = ax.plot([], [], "o", ms=9, color=VERDE, mec="white", mew=2, zorder=4)
    (p_eventos,) = ax.plot([], [], "o", ms=9, color=AMBAR, mec="white", mew=1.5, zorder=4)
    robot = {"cuerpo": Circle((0, 0), 85, color=AZUL, zorder=5, visible=False),
             "frente": Arc((0, 0), 130, 130, color="white", lw=2.5, zorder=6, visible=False),
             "ojo": Circle((0, 0), 17, color="white", zorder=6, visible=False)}
    for p in robot.values():
        ax.add_patch(p)
    textos_eventos = []

    # Velocidad de las ruedas
    tarjeta(0.55, 0.40, 0.42, 0.275)
    fig.text(0.57, 0.64, "Velocidad de las ruedas", fontsize=13, fontweight="bold")
    fig.text(0.72, 0.64, "— Rueda A", fontsize=10, color=AZUL, fontweight="bold")
    fig.text(0.785, 0.64, "— Rueda B", fontsize=10, color=NARANJA, fontweight="bold")
    fig.text(0.95, 0.64, "— medida   - - meta", fontsize=9, color=SUAVE, ha="right")
    ax_rpm = fig.add_axes((0.59, 0.43, 0.36, 0.19), facecolor=TARJETA)
    (l_meta_a,) = ax_rpm.plot([], [], "--", color=AZUL, alpha=0.5, lw=1.2)
    (l_meta_b,) = ax_rpm.plot([], [], "--", color=NARANJA, alpha=0.5, lw=1.2)
    (l_rpm_a,) = ax_rpm.plot([], [], color=AZUL, lw=2)
    (l_rpm_b,) = ax_rpm.plot([], [], color=NARANJA, lw=2)
    ax_rpm.set_ylabel("RPM")

    # Potencia a los motores
    tarjeta(0.55, 0.10, 0.42, 0.28)
    fig.text(0.57, 0.345, "Potencia a los motores", fontsize=13, fontweight="bold")
    fig.text(0.95, 0.345, f"últimos {VENTANA_S:.0f} s", fontsize=9, color=SUAVE, ha="right")
    ax_pwm = fig.add_axes((0.59, 0.135, 0.36, 0.18), facecolor=TARJETA, sharex=ax_rpm)
    (l_pwm_a,) = ax_pwm.plot([], [], color=AZUL, lw=1.8)
    (l_pwm_b,) = ax_pwm.plot([], [], color=NARANJA, lw=1.8)
    rellenos = []
    ax_pwm.set_ylabel("PWM (%)")
    ax_pwm.set_xlabel("tiempo (s)")
    ax_pwm.set_ylim(-105, 105)
    for a in (ax_rpm, ax_pwm):
        for s in ("top", "right", "left"):
            a.spines[s].set_visible(False)
        a.grid(axis="y", color=LINEA, lw=1)
        a.tick_params(length=0)
        a.set_xlim(0, VENTANA_S)
    ax_rpm.set_ylim(-120, 120)

    def limpiar():
        xs.clear()
        ys.clear()
        celdas.clear()
        eventos.clear()
        for t in textos_eventos:
            t.remove()
        textos_eventos.clear()
        for d in serie.values():
            d.clear()
        est.update(tiempo_s=0.0, dist_mm=0.0, t_previo=None, vista=None)

    def marcar_area(x0, y0, x1, y1):
        r = ANCHO_LIMPIEZA_MM / 2
        n = max(1, math.ceil(math.hypot(x1 - x0, y1 - y0) / 25))
        pasos = range(-int(r), int(r) + 1, CELDA_MM)
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            for dx in pasos:
                for dy in pasos:
                    if dx * dx + dy * dy <= r * r:
                        celdas.add((round((x + dx) / CELDA_MM), round((y + dy) / CELDA_MM)))

    def mandar_hola():
        """Cada segundo avisa a la ESP que este PC escucha: asi le envia directo y no en
        difusion, que en Wi-Fi pierde paquetes. Sale por cada red del PC."""
        if time.time() - est["t_hola"] < 1.0:
            return
        est["t_hola"] = time.time()
        destinos = {"255.255.255.255"}
        try:
            for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                ip = info[4][0]
                if not ip.startswith("127."):
                    destinos.add(ip.rsplit(".", 1)[0] + ".255")
        except OSError:
            pass
        for d in destinos:
            try:
                sock.sendto(b"hola", (d, PUERTO_HOLA))
            except OSError:
                pass

    def registrar(m):
        """Agrega una linea recibida al recorrido, las series y el CSV."""
        previo = est["seq_previo"]
        if previo is not None:
            if m["seq"] < previo:          # la Pico se reinicio
                limpiar()
                est["pendiente_limpiar"] = None
                print("seq volvio a empezar: la Pico se reinicio, limpio la grafica")
            elif m["seq"] > previo + 1:
                est["perdidos"] += m["seq"] - previo - 1
        est["seq_previo"] = m["seq"]
        est["recibidos"] += 1
        est["ultimo"] = m
        est["t_ultimo"] = time.time()

        # Borrar el mapa solo cuando la Pico confirme que arranco la rutina nueva
        activo = m["modo"] in ACTIVOS
        pend = est["pendiente_limpiar"]
        if pend is not None:
            rutina_ok = "rutina" not in m or m["rutina"] == pend["rutina"]
            transicion = activo and est["modo_previo"] not in ACTIVOS and rutina_ok
            reinicio_pose = (activo and rutina_ok and bool(xs) and math.hypot(m["x"], m["y"]) < 30.0
                             and math.hypot(xs[-1], ys[-1]) > 120.0)
            if transicion or reinicio_pose:
                limpiar()
                est["pendiente_limpiar"] = None
            elif time.time() - pend["t"] > LIMPIAR_ESPERA_S:
                est["pendiente_limpiar"] = None

        # Tiempo, recorrido y area: solo cuentan mientras trabaja
        if activo and est["t_previo"] is not None:
            est["tiempo_s"] += min(max(m["t_ms"] - est["t_previo"], 0), 2000) / 1000.0
        est["t_previo"] = m["t_ms"]
        if activo and (not xs or math.hypot(xs[-1] - m["x"], ys[-1] - m["y"]) > 10):
            if xs:
                est["dist_mm"] += math.hypot(xs[-1] - m["x"], ys[-1] - m["y"])
                marcar_area(xs[-1], ys[-1], m["x"], m["y"])
            xs.append(m["x"])
            ys.append(m["y"])
        if m["modo"] in EVENTOS and m["modo"] != est["modo_previo"]:
            eventos.append((m["x"], m["y"], EVENTOS[m["modo"]]))
        est["modo_previo"] = m["modo"]

        fila = [m["seq"], m["t_ms"], m["x"], m["y"], m["yaw"], m["modo"], m["alerta"]]
        if "rpm_a" in m:
            t = m["t_ms"] / 1000.0
            serie["t"].append(t)
            for k in ("meta_a", "rpm_a", "meta_b", "rpm_b", "pwm_a", "pwm_b"):
                serie[k].append(m[k])
                fila.append(m[k])
            while serie["t"] and serie["t"][0] < t - VENTANA_S:
                for d in serie.values():
                    d.popleft()
        for k in ("tof_mm", "tof", "borde", "succion", "succion_permitida", "vel",
                  "choque", "incl", "imu_fallos", "pausa",
                  "rumbo_meta", "rutina", "imu_muestras", "ordenes_rechazadas"):
            if k in m:
                fila.append(m[k])
        escritor.writerow(fila)

    def leer_socket():
        """Vacia todo lo que haya llegado desde el ultimo cuadro."""
        while True:
            try:
                datos, origen = sock.recvfrom(256)
            except BlockingIOError:
                return
            except ConnectionResetError:   # Windows a veces lo lanza en UDP
                continue
            m = parsear(datos.decode("ascii", errors="replace"))
            if m is not None:
                est["ip_esp"] = origen[0]       # a esta IP se mandan las ordenes
                registrar(m)

    def pintar_estado(m, sin_datos):
        if sin_datos:
            titulo, mensaje, tono, icono = "Sin conexión", "No llegan datos del robot.", "quieto", "error"
        else:
            titulo, mensaje, tono, icono = MODOS.get(m["modo"], (m["modo"], "", "quieto", "robot"))
            rutina = m.get("rutina")
            if m["modo"] == "LIMPIEZA" and rutina in RUTINAS:
                titulo = f"{titulo} · {rutina}"
                mensaje = f"{RUTINAS[rutina]} Rumbo {m['yaw']:.0f}°, meta {m['rumbo_meta']:.0f}°."
            elif m["modo"] in ACTIVOS and rutina in RUTINAS:
                titulo = f"{titulo} · {rutina}"
            elif m["modo"] == "REPOSO" and m.get("pausa") and rutina in RUTINAS:
                titulo = f"En pausa · {rutina}"
                mensaje = "Oprime Continuar (C) para seguir donde iba."
            if m["alerta"] != "ninguna" and m["alerta"] in ALERTAS:
                if m["modo"] == "REPOSO" and m["alerta"] == "recorrido terminado":
                    titulo = "Recorrido terminado"
                elif m["modo"] == "REPOSO" and m["alerta"] == "IMU sin datos":
                    tono, icono = "aviso", "aviso"
                mensaje = ALERTAS[m["alerta"]]
        t_titulo.set_text(titulo)
        t_mensaje.set_text(mensaje)
        color, fondo = TONOS[tono]
        fondo_icono.set_facecolor(fondo)
        if est["icono"] != (icono, color):
            est["icono"] = (icono, color)
            dibujar_icono(icono, color)
        t_punto.set_color(SUAVE if sin_datos else VERDE)
        t_conexion.set_text("Sin datos" if sin_datos else "Conectado")

        total = est["recibidos"] + est["perdidos"]
        t_cifras[0].set_text(formato_tiempo(est["tiempo_s"]))
        t_cifras[1].set_text(coma(len(celdas) * CELDA_MM * CELDA_MM / 1e6) + " m²")
        t_cifras[2].set_text(coma(est["dist_mm"] / 1000) + " m")
        t_cifras[3].set_text(f"{100 * est['recibidos'] / total:.0f} %" if total else "-")

    def pintar_mapa(m):
        # Encuadre: todo el recorrido con margen, suavizado para que no salte
        todos_x, todos_y = xs + [m["x"]], ys + [m["y"]]
        x0, x1, y0, y1 = min(todos_x), max(todos_x), min(todos_y), max(todos_y)
        meta = ((x0 + x1) / 2, (y0 + y1) / 2, max(x1 - x0, y1 - y0, 800) + 800)
        v = est["vista"] or meta
        v = tuple(a + (b - a) * 0.5 for a, b in zip(v, meta))
        est["vista"] = v
        cx, cy, ancho = v
        bbox = ax.get_window_extent()          # misma escala en x y en y: el lado corto ve 'ancho'
        lado = min(bbox.width, bbox.height)
        ax.set_xlim(cx - ancho * bbox.width / lado / 2, cx + ancho * bbox.width / lado / 2)
        ax.set_ylim(cy - ancho * bbox.height / lado / 2, cy + ancho * bbox.height / lado / 2)

        # Rejilla de puntos, como baldosas
        paso = 1000 if ancho > 4000 else 500
        gx = range(math.ceil((cx - ancho) / paso) * paso, int(cx + ancho), paso)
        gy = range(math.ceil((cy - ancho) / paso) * paso, int(cy + ancho), paso)
        l_rejilla.set_data([x for x in gx for _ in gy], [y for _ in gx for y in gy])
        t_escala.set_text(f"Cada punto: {paso // 10} cm")

        # Zona limpia: franja del ancho del robot, en puntos de pantalla
        mm_a_pt = lado / ancho * 72 / fig.dpi
        l_franja.set_linewidth(max(ANCHO_LIMPIEZA_MM * mm_a_pt, 4))
        l_franja.set_data(xs, ys)
        l_tray.set_data(xs, ys)
        p_inicio.set_data(xs[:1], ys[:1])

        # Eventos
        p_eventos.set_data([e[0] for e in eventos], [e[1] for e in eventos])
        while len(textos_eventos) < len(eventos):
            ex, ey, nombre = eventos[len(textos_eventos)]
            textos_eventos.append(ax.annotate(nombre, (ex, ey), xytext=(8, 8), textcoords="offset points",
                                              fontsize=9, color=AMBAR, fontweight="bold", zorder=7))

        # Robot visto desde arriba, con el frente hacia el rumbo
        rx, ry, yaw = m["x"], m["y"], m["yaw"]
        robot["cuerpo"].center = (rx, ry)
        robot["frente"].center = (rx, ry)
        robot["frente"].theta1, robot["frente"].theta2 = yaw - 60, yaw + 60
        robot["ojo"].center = (rx + 32 * math.cos(math.radians(yaw)), ry + 32 * math.sin(math.radians(yaw)))
        for p in robot.values():
            p.set_visible(True)

    def pintar_ruedas():
        for r in rellenos:
            r.remove()
        rellenos.clear()
        if not serie["t"]:
            return
        t = list(serie["t"])
        l_rpm_a.set_data(t, list(serie["rpm_a"]))
        l_meta_a.set_data(t, list(serie["meta_a"]))
        l_rpm_b.set_data(t, list(serie["rpm_b"]))
        l_meta_b.set_data(t, list(serie["meta_b"]))
        l_pwm_a.set_data(t, list(serie["pwm_a"]))
        l_pwm_b.set_data(t, list(serie["pwm_b"]))
        rellenos.append(ax_pwm.fill_between(t, list(serie["pwm_a"]), color=AZUL, alpha=0.12, lw=0))
        rellenos.append(ax_pwm.fill_between(t, list(serie["pwm_b"]), color=NARANJA, alpha=0.12, lw=0))
        ax_rpm.set_xlim(max(0.0, t[-1] - VENTANA_S), max(t[-1], VENTANA_S))
        valores = list(serie["rpm_a"]) + list(serie["rpm_b"]) + list(serie["meta_a"]) + list(serie["meta_b"])
        alto = max(20.0, max(abs(v) for v in valores) * 1.15)
        ax_rpm.set_ylim(-alto, alto)

    def pintar_sensores(m):
        if "tof" in m:
            if m["tof"] in ("FALLO", "SIN_DATOS"):
                pintar_chip("tof", "Falla" if m["tof"] == "FALLO" else "Sin datos", ROJO)
            else:
                pintar_chip("tof", f"{m['tof_mm']} mm · {m['tof'].lower().replace('_', ' ')}",
                            AMBAR if m["tof"] == "OBSTACULO" else VERDE)
            for clave, bit, nombres in (("borde_izq", 1, ("Piso", "Vacío")), ("borde_der", 2, ("Piso", "Vacío"))):
                activo = bool(m["borde"] & bit)
                vistos[clave].add(activo)
                pintar_chip(clave, nombres[activo], AMBAR if activo else VERDE, len(vistos[clave]) == 2)
        if "choque" not in m:
            return
        for clave, bit in (("choque_izq", 1), ("choque_der", 2)):
            activo = bool(m["choque"] & bit)
            vistos[clave].add(activo)
            pintar_chip(clave, "Tocado" if activo else "Libre", AMBAR if activo else VERDE, True in vistos[clave])
        incl = m["incl"]
        pintar_chip("incl", f"{incl:.0f}°", ROJO if incl >= 45 else AMBAR if incl >= 20 else VERDE)
        # Fallas del IMU que subieron en los ultimos 2 s = el bus I2C esta fallando
        if est["imu_n"] is None or m["imu_fallos"] < est["imu_n"]:
            est["imu_n"], est["imu_t"] = m["imu_fallos"], 0.0
        elif m["imu_fallos"] > est["imu_n"]:
            est["imu_n"], est["imu_t"] = m["imu_fallos"], time.time()
        if time.time() - est["imu_t"] < 2.0:
            pintar_chip("imu", "Fallando", ROJO)
        elif m["modo"] == "CALIBRANDO":
            pintar_chip("imu", "Calibrando", AMBAR)
        else:
            pintar_chip("imu", "Bien", VERDE)

    def pintar_controles(m):
        falla = m["modo"] in FALLAS
        b_continuar.texto.set_text("Continuar  (R)" if falla else "Continuar  (C)")
        b_continuar.texto.set_color(TEXTO if falla or m.get("pausa") else SUAVE)
        if "vel" in m:
            # Muestra lo que reporta la Pico; lo pedido se ve en gris mientras llega la confirmacion
            pendiente = est["vel_pedida"] is not None and time.time() - est["t_pedida"] < 1.5
            esperando = pendiente and est["vel_pedida"] != round(m["vel"])
            t_vel.set_text(f"{est['vel_pedida'] if esperando else m['vel']:.0f} RPM")
            t_vel.set_color(SUAVE if esperando else TEXTO)
        if "succion" in m:
            permitida = bool(m["succion_permitida"])
            fondo_inter.set_facecolor(VERDE if permitida else LINEA)
            perilla.center = (0.7435 if permitida else 0.7325, 0.050)
            if m["succion"]:
                t_succion.set_text("Encendido")
                t_succion.set_color(VERDE)
            elif permitida:
                t_succion.set_text("En espera")
                t_succion.set_color(AMBAR)
            else:
                t_succion.set_text("Apagado")
                t_succion.set_color(SUAVE)

    def atender_reenvio():
        """Completa los reenvios UDP pendientes de la ultima orden sin bloquear la ventana."""
        r = est["reenvio"]
        if r is None or est["ip_esp"] is None:
            return
        ahora = time.time()
        if ahora - r["t_ultimo"] >= ORDEN_INTERVALO_S:
            try:
                sock.sendto(b"orden:" + r["texto"].encode(), (est["ip_esp"], PUERTO_HOLA))
            except OSError:
                pass
            r["restantes"] -= 1
            r["t_ultimo"] = ahora
            if r["restantes"] <= 0:
                est["reenvio"] = None

    def actualizar(_cuadro):
        mandar_hola()
        atender_reenvio()
        leer_socket()
        m = est["ultimo"]
        if m is None:
            return
        sin_datos = time.time() - est["t_ultimo"] > 1.0
        pintar_estado(m, sin_datos)
        pintar_mapa(m)
        pintar_ruedas()
        pintar_sensores(m)
        pintar_controles(m)
        archivo.flush()

    def mandar(texto, aviso):
        """Manda la orden 3 veces a la ESP (cancela reenvios viejos) y espera arranque para limpiar."""
        if est["ip_esp"] is None:
            print("Todavia no llegan datos de la ESP: no se sabe a donde mandar la orden")
            return
        try:
            sock.sendto(b"orden:" + texto.encode(), (est["ip_esp"], PUERTO_HOLA))
        except OSError:
            pass
        est["reenvio"] = {"texto": texto, "restantes": ORDEN_REINTENTOS - 1, "t_ultimo": time.time()}
        print(f"Orden enviada (x{ORDEN_REINTENTOS}): {aviso}")
        if texto in RUTINA_DE_ORDEN:
            est["pendiente_limpiar"] = {"rutina": RUTINA_DE_ORDEN[texto], "t": time.time()}
        elif texto in ("D", "C", "R"):
            est["pendiente_limpiar"] = None

    def continuar():
        m = est["ultimo"] or {}
        if m.get("modo") in FALLAS:
            mandar("R", "restablecer")
        else:
            mandar("C", "continuar")

    def cambiar_velocidad(signo):
        m = est["ultimo"] or {}
        pendiente = est["vel_pedida"] is not None and time.time() - est["t_pedida"] < 1.5
        base = est["vel_pedida"] if pendiente else m.get("vel", 60)
        nueva = int(min(VEL_MAX, max(VEL_MIN, base + signo * PASO_VEL)))
        est["vel_pedida"], est["t_pedida"] = nueva, time.time()
        mandar(f"M{nueva}", f"velocidad {nueva} RPM")

    def alternar_ventilador():
        m = est["ultimo"] or {}
        permitir = not m.get("succion_permitida", 0)
        mandar("V" if permitir else "A", "ventilador " + ("encendido" if permitir else "apagado"))

    # Barra de control: recorrido, velocidad, ventilador y pruebas tecnicas
    Boton(fig, (0.03, 0.022, 0.12, 0.056), "Limpiar  (Z)", lambda: mandar("Z", "limpiar"),
          fondo=AZUL, color="white", borde=AZUL)
    Boton(fig, (0.16, 0.022, 0.12, 0.056), "Detener  (espacio)", lambda: mandar("D", "detener"),
          color=ROJO, borde=ROJO)
    b_continuar = Boton(fig, (0.29, 0.022, 0.12, 0.056), "Continuar  (C)", continuar)

    tarjeta(0.43, 0.022, 0.215, 0.056)
    fig.text(0.442, 0.050, "Velocidad", fontsize=10, color=SUAVE, va="center")
    Boton(fig, (0.505, 0.031, 0.03, 0.038), "−", lambda: cambiar_velocidad(-1), fondo=FONDO, tam=15)
    t_vel = fig.text(0.567, 0.050, "-", fontsize=14, fontweight="bold", ha="center", va="center")
    Boton(fig, (0.605, 0.031, 0.03, 0.038), "+", lambda: cambiar_velocidad(+1), fondo=FONDO, tam=15)

    tarjeta(0.655, 0.022, 0.17, 0.056)
    fig.text(0.667, 0.050, "Ventilador", fontsize=10, color=SUAVE, va="center")
    fondo_inter = FancyBboxPatch((0.722, 0.038), 0.032, 0.024, boxstyle="round,pad=0,rounding_size=0.012",
                                 transform=fig.transFigure, facecolor=LINEA, edgecolor="none")
    fig.patches.append(fondo_inter)
    perilla = Circle((0.7325, 0.050), 0.0095, transform=fig.transFigure, facecolor="white", edgecolor="none")
    fig.patches.append(perilla)
    t_succion = fig.text(0.761, 0.050, "-", fontsize=10, fontweight="bold", color=SUAVE, va="center")
    ax_inter = fig.add_axes((0.72, 0.034, 0.036, 0.032))   # zona de clic del interruptor
    ax_inter.set_axis_off()
    fig.canvas.mpl_connect("button_press_event",
                           lambda e: alternar_ventilador() if e.inaxes is ax_inter else None)

    Boton(fig, (0.835, 0.022, 0.062, 0.056), "Rebote (B)", lambda: mandar("B", "rebote"), color=SUAVE, tam=9)
    Boton(fig, (0.905, 0.022, 0.065, 0.056), "Línea recta (L)", lambda: mandar("L", "línea recta"),
          color=SUAVE, tam=9)

    teclas = {"z": lambda: mandar("Z", "limpiar"), " ": lambda: mandar("D", "detener"),
              "c": continuar, "r": lambda: mandar("R", "restablecer"), "b": lambda: mandar("B", "rebote"),
              "l": lambda: mandar("L", "línea recta"), "v": alternar_ventilador,
              "-": lambda: cambiar_velocidad(-1), "+": lambda: cambiar_velocidad(+1),
              "=": lambda: cambiar_velocidad(+1)}
    fig.canvas.mpl_connect("key_press_event",
                           lambda e: teclas[e.key]() if e.key in teclas else None)

    dibujar_icono("robot", SUAVE)
    _anim = FuncAnimation(fig, actualizar, interval=100, cache_frame_data=False)
    try:
        plt.show()
    finally:
        archivo.close()
        sock.close()
        print(f"Listo. {est['recibidos']} puntos guardados en {nombre_csv}")


if __name__ == "__main__":
    main()
