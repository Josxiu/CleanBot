"""Receptor UDP del CleanBot: dibuja en vivo la trayectoria, las RPM y el PWM de las
ruedas, y lo guarda en CSV.

La ESP32 puente reenvia cada 100 ms, en difusion a toda la red, la linea de la Pico:
    seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b,tof_mm,tof,borde,succion,succion_permitida
(tambien se aceptan las lineas de firmwares anteriores, de 7, 13 o 16 campos).
borde: 0 = piso, 1 = vacio a la izquierda, 2 = a la derecha, 3 = ambos.
Las RPM van en el sentido del carro: positivo = hacia adelante en las dos ruedas.

Uso:
    pip install matplotlib
    python trayectoria_udp.py              # escucha en el puerto 5005
    python trayectoria_udp.py --puerto 6000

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
from matplotlib.widgets import Button

# Ordenes remotas: (letra que entiende la Pico, nombre del boton, tecla)
ORDENES = [("B", "Rebote", "b"), ("Z", "Zigzag", "z"), ("L", "Línea recta", "l"),
           ("D", "Detener", "espacio"), ("R", "Restablecer", "r"),
           ("V", "Ventilador", "v"), ("A", "Apagar vent.", "a")]
# Se liberan las teclas que matplotlib usa por defecto (l = escala log, r = vista inicial)
for _clave, _tecla in (("keymap.yscale", "l"), ("keymap.home", "r"), ("keymap.forward", "v")):
    if _clave in plt.rcParams and _tecla in plt.rcParams[_clave]:
        plt.rcParams[_clave].remove(_tecla)

LARGO_FLECHA_MM = 120.0   # tamano de la flecha que indica el rumbo
VENTANA_S = 30.0          # segundos que se ven en las graficas de RPM y PWM
PUERTO_HOLA = 5006        # la ESP escucha aqui el aviso de que el PC esta conectado
CARPETA_DATOS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "datos")
COLUMNAS = ["seq", "t_ms", "x_mm", "y_mm", "yaw_deg", "modo", "alerta",
            "meta_a", "rpm_a", "meta_b", "rpm_b", "pwm_a", "pwm_b", "tof_mm", "tof", "borde",
            "succion", "succion_permitida"]
NOMBRE_BORDE = {0: "piso", 1: "vacio IZQ", 2: "vacio DER", 3: "vacio AMBOS"}


def parsear(linea):
    """Convierte una linea CSV en dict; devuelve None si viene mal formada."""
    partes = linea.strip().split(",")
    if len(partes) not in (7, 13, 16, 18):
        return None
    try:
        m = {
            "seq": int(partes[0]),
            "t_ms": int(partes[1]),
            "x": float(partes[2]),
            "y": float(partes[3]),
            "yaw": float(partes[4]),
            "modo": partes[5],
            "alerta": partes[6],
        }
        if len(partes) >= 13:
            (m["meta_a"], m["rpm_a"], m["meta_b"], m["rpm_b"],
             m["pwm_a"], m["pwm_b"]) = (float(v) for v in partes[7:13])
        if len(partes) >= 16:
            m["tof_mm"] = int(partes[13])
            m["tof"] = partes[14]
            m["borde"] = int(partes[15])
        if len(partes) == 18:
            m["succion"] = int(partes[16])
            m["succion_permitida"] = int(partes[17])
        return m
    except ValueError:
        return None


def main():
    ap = argparse.ArgumentParser(description="Trayectoria y RPM del CleanBot por UDP")
    ap.add_argument("--puerto", type=int, default=5005)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.bind(("0.0.0.0", args.puerto))
    sock.setblocking(False)
    t_hola = [0.0]

    os.makedirs(CARPETA_DATOS, exist_ok=True)
    nombre_csv = os.path.join(CARPETA_DATOS,
                              datetime.now().strftime("trayectoria_%Y%m%d_%H%M%S.csv"))
    archivo = open(nombre_csv, "w", newline="")
    escritor = csv.writer(archivo)
    escritor.writerow(COLUMNAS)
    print(f"Escuchando UDP en el puerto {args.puerto}. Guardando en {nombre_csv}")

    xs, ys = [], []
    # Series de tiempo de las ruedas (solo los ultimos VENTANA_S segundos)
    serie = {k: deque() for k in ("t", "meta_a", "rpm_a", "meta_b", "rpm_b", "pwm_a", "pwm_b")}
    estado = {"ultimo": None, "seq_previo": None, "perdidos": 0,
              "recibidos": 0, "t_ultimo": None}

    fig = plt.figure(figsize=(13, 7))
    rejilla = fig.add_gridspec(2, 2, width_ratios=(1.15, 1), height_ratios=(2, 1))
    ax = fig.add_subplot(rejilla[:, 0])
    ax_rpm = fig.add_subplot(rejilla[0, 1])
    ax_pwm = fig.add_subplot(rejilla[1, 1], sharex=ax_rpm)

    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title("Trayectoria en vivo")
    (linea_tray,) = ax.plot([], [], "-", lw=1.5, label="trayectoria")
    (punto_ini,) = ax.plot([], [], "o", color="green", label="inicio")
    (punto_robot,) = ax.plot([], [], "o", color="red", ms=8, label="robot")
    flecha = [None]
    ax.legend(loc="upper left")
    texto = ax.text(0.01, 0.01, "Esperando datos...", transform=ax.transAxes,
                    fontsize=9, family="monospace", va="bottom")

    ax_rpm.set_title("Velocidad de las ruedas")
    ax_rpm.set_ylabel("RPM")
    ax_rpm.grid(True, alpha=0.3)
    (l_rpm_a,) = ax_rpm.plot([], [], "-", color="tab:blue", label="A medida")
    (l_meta_a,) = ax_rpm.plot([], [], "--", color="tab:blue", alpha=0.6, label="A meta")
    (l_rpm_b,) = ax_rpm.plot([], [], "-", color="tab:orange", label="B medida")
    (l_meta_b,) = ax_rpm.plot([], [], "--", color="tab:orange", alpha=0.6, label="B meta")
    ax_rpm.legend(loc="upper left", fontsize=8, ncol=2)

    ax_pwm.set_ylabel("PWM (%)")
    ax_pwm.set_xlabel("t (s)")
    ax_pwm.grid(True, alpha=0.3)
    ax_pwm.set_ylim(-105, 105)
    (l_pwm_a,) = ax_pwm.plot([], [], "-", color="tab:blue", label="A")
    (l_pwm_b,) = ax_pwm.plot([], [], "-", color="tab:orange", label="B")
    ax_pwm.legend(loc="upper left", fontsize=8, ncol=2)

    def limpiar():
        xs.clear()
        ys.clear()
        for d in serie.values():
            d.clear()

    def mandar_hola():
        """Cada segundo avisa a la ESP que este PC escucha: asi le envia directo y no en
        difusion, que en Wi-Fi pierde paquetes. Sale por cada red del PC."""
        if time.time() - t_hola[0] < 1.0:
            return
        t_hola[0] = time.time()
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
            if m is None:
                continue
            estado["ip_esp"] = origen[0]       # a esta IP se mandan las ordenes

            previo = estado["seq_previo"]
            if previo is not None:
                if m["seq"] < previo:          # la Pico se reinicio
                    limpiar()
                    print("seq volvio a empezar: la Pico se reinicio, limpio la grafica")
                elif m["seq"] > previo + 1:
                    estado["perdidos"] += m["seq"] - previo - 1
            estado["seq_previo"] = m["seq"]
            estado["recibidos"] += 1
            estado["ultimo"] = m
            estado["t_ultimo"] = time.time()

            xs.append(m["x"])
            ys.append(m["y"])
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
            if "tof" in m:
                fila += [m["tof_mm"], m["tof"], m["borde"]]
            if "succion" in m:
                fila += [m["succion"], m["succion_permitida"]]
            escritor.writerow(fila)

    def actualizar(_cuadro):
        mandar_hola()
        leer_socket()
        m = estado["ultimo"]
        if m is None or not xs:
            return

        linea_tray.set_data(xs, ys)
        punto_ini.set_data([xs[0]], [ys[0]])
        punto_robot.set_data([m["x"]], [m["y"]])

        if flecha[0] is not None:
            flecha[0].remove()
        yaw = math.radians(m["yaw"])
        flecha[0] = ax.arrow(m["x"], m["y"],
                             LARGO_FLECHA_MM * math.cos(yaw),
                             LARGO_FLECHA_MM * math.sin(yaw),
                             width=15, color="red", length_includes_head=True)

        # Margen alrededor del recorrido para que no quede pegado al borde.
        margen = 300.0
        ax.set_xlim(min(xs) - margen, max(xs) + margen)
        ax.set_ylim(min(ys) - margen, max(ys) + margen)

        # Graficas de las ruedas
        if serie["t"]:
            t = list(serie["t"])
            l_rpm_a.set_data(t, list(serie["rpm_a"]))
            l_meta_a.set_data(t, list(serie["meta_a"]))
            l_rpm_b.set_data(t, list(serie["rpm_b"]))
            l_meta_b.set_data(t, list(serie["meta_b"]))
            l_pwm_a.set_data(t, list(serie["pwm_a"]))
            l_pwm_b.set_data(t, list(serie["pwm_b"]))
            ax_rpm.set_xlim(max(0.0, t[-1] - VENTANA_S), max(t[-1], 1.0))
            valores = (list(serie["rpm_a"]) + list(serie["rpm_b"])
                       + list(serie["meta_a"]) + list(serie["meta_b"]))
            alto = max(20.0, max(abs(v) for v in valores) * 1.15)
            ax_rpm.set_ylim(-alto, alto)

        sin_datos = time.time() - estado["t_ultimo"]
        aviso = "  (SIN DATOS)" if sin_datos > 1.0 else ""
        ruedas = ""
        if "rpm_a" in m:
            ruedas = (f"\nA: {m['rpm_a']:.0f} RPM ({m['pwm_a']:.0f} %)   "
                      f"B: {m['rpm_b']:.0f} RPM ({m['pwm_b']:.0f} %)")
        if "tof" in m:
            ruedas += (f"\nToF: {m['tof']} {m['tof_mm']} mm   "
                       f"borde: {NOMBRE_BORDE.get(m['borde'], m['borde'])}")
        if "succion" in m:
            ruedas += ("   ventilador: " + ("ON" if m["succion"] else
                                            ("espera" if m["succion_permitida"] else "OFF")))
        texto.set_text(
            f"t={m['t_ms'] / 1000:.1f} s  modo={m['modo']}  alerta={m['alerta']}{aviso}\n"
            f"x={m['x']:.0f} mm  y={m['y']:.0f} mm  yaw={m['yaw']:.1f} deg{ruedas}\n"
            f"recibidos={estado['recibidos']}  perdidos={estado['perdidos']}"
        )
        texto.set_color("red" if m["alerta"] != "ninguna" or aviso else "black")
        archivo.flush()

    def mandar_orden(letra, nombre):
        """Manda la orden a la ESP, que la pasa a la Pico."""
        ip = estado.get("ip_esp")
        if ip is None:
            print("Todavia no llegan datos de la ESP: no se sabe a donde mandar la orden")
            return
        sock.sendto(b"orden:" + letra.encode(), (ip, PUERTO_HOLA))
        print(f"Orden enviada: {nombre}")
        if letra in "BZL":                     # recorrido nuevo: arranca desde (0, 0)
            limpiar()

    _anim = FuncAnimation(fig, actualizar, interval=100, cache_frame_data=False)
    fig.suptitle("CleanBot en vivo")
    fig.tight_layout(rect=(0, 0.07, 1, 1))

    # Fila de botones abajo; las mismas ordenes con el teclado
    botones = []
    for i, (letra, nombre, tecla) in enumerate(ORDENES):
        eje = fig.add_axes((0.04 + i * 0.125, 0.015, 0.115, 0.05))
        b = Button(eje, f"{nombre} ({tecla})",
                   color="#f4c7c3" if letra == "D" else "0.92", hovercolor="0.8")
        b.on_clicked(lambda _e, l=letra, n=nombre: mandar_orden(l, n))
        botones.append(b)

    def al_teclear(evento):
        for letra, nombre, tecla in ORDENES:
            if evento.key == tecla.replace("espacio", " "):
                mandar_orden(letra, nombre)

    fig.canvas.mpl_connect("key_press_event", al_teclear)
    try:
        plt.show()
    finally:
        archivo.close()
        sock.close()
        print(f"Listo. {estado['recibidos']} puntos guardados en {nombre_csv}")


if __name__ == "__main__":
    main()
