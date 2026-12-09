# Puente Wi-Fi del CleanBot en MicroPython (ESP32-S3 DevKitC-1).
#
# La Pico manda cada 100 ms por su UART una linea:
#   seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b,tof_mm,tof,borde,succion,succion_permitida,vel,
#   choque,inclinacion,imu_fallos,pausa,rumbo_meta,rutina,imu_muestras,ordenes_rechazadas
# (la pagina lee los campos que vengan: tambien sirve con lineas de firmwares anteriores)
# La ESP la reenvia por UDP al puerto 5005, donde la recibe trayectoria_udp.py. El visor
# manda "hola" cada segundo al puerto 5006: mientras llegue, la ESP le envia directo al PC
# (con reintentos del Wi-Fi); si no, envia en difusion a toda la red.
#
# Ordenes remotas (carga de una letra, o M + 2 o 3 digitos de RPM):
#   B rebote, Z zigzag, L recta, D pausar, C continuar, R restablecer, V ventilador, A apagar ventilador
#   M + RPM fija la velocidad de avance
# Llegan del visor ("orden:Z" u "orden:M80" al puerto 5006) o de la pagina (/orden?c=M80).
# A la Pico van por GPIO13 como trama #carga*XX + fin de linea, con XX = XOR de la carga en hex
# (ej. #B*42, #M80*45); la Pico descarta lo que no cumpla, asi el ruido del cable no da ordenes.
#
# Conexiones (las cuatro juntas al final de la fila izquierda de la ESP):
#   Pico GP4 (UART1 TX, pin 6)  ->  ESP GPIO14 (RX)
#   Pico GP5 (UART1 RX, pin 7)  <-  ESP GPIO13 (TX)
#   Pico VBUS (pin 40)          ->  ESP 5V0     (solo en el carro; en banco cada una con su USB)
#   Pico GND (pin 8)            --  ESP GND
#
# LED RGB: rojo = sin Wi-Fi, azul = Wi-Fi sin datos de la Pico, verde = todo bien.
# Redes y claves en secretos.py (no se sube a git); se conecta a la primera que encuentre.

import time
import json
import network
import socket
import select
import neopixel
from machine import UART, Pin

from secretos import REDES

NOMBRE = "cleanbot"         # pagina en http://cleanbot.local/
PUERTO_UDP = 5005           # el PC escucha aqui
PUERTO_HOLA = 5006          # aqui llegan el "hola" y las ordenes del visor
PC_VIGENTE_MS = 3000        # sin hola en 3 s se vuelve a la difusion
PIN_RX_PICO = 14            # llega del GP4 (TX) de la Pico
PIN_TX_PICO = 13            # va al GP5 (RX) de la Pico
PICO_VIGENTE_MS = 1000      # sin lineas en 1 s se considera sin datos
REINTENTO_MS = 10000        # reintento de conexion si se cae el Wi-Fi
ORDENES = b"BZLDCRVA"

uart = UART(1, 115200, rx=PIN_RX_PICO, tx=PIN_TX_PICO, rxbuf=4096)
led = neopixel.NeoPixel(Pin(48), 1)

network.hostname(NOMBRE)
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.config(pm=wlan.PM_NONE)   # sin ahorro de energia: los paquetes salen sin retraso

udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
udp.bind(("0.0.0.0", PUERTO_HOLA))
udp.setblocking(False)
try:
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
except (AttributeError, OSError):
    pass

web = socket.socket()
web.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
web.bind(("0.0.0.0", 80))
web.listen(3)
web.setblocking(False)
sondeo = select.poll()
sondeo.register(web, select.POLLIN)

with open("pagina.html", "rb") as f:
    PAGINA = f.read()

pendiente = b""          # bytes de la linea que va llegando
ultima = ""              # ultima linea completa
t_ultima = 0
lineas = 0
paquetes = 0
difusion = None          # direccion de difusion de la red (ej. 192.168.137.255)
ip_pc = None             # PC que mando el ultimo hola
t_pc = 0


def poner_led(r, g, b):
    led[0] = (r // 8, g // 8, b // 8)
    led.write()


def calcular_difusion():
    ip, mascara = wlan.ifconfig()[:2]
    a = [int(v) for v in ip.split(".")]
    m = [int(v) for v in mascara.split(".")]
    return ".".join(str(a[i] | (~m[i] & 255)) for i in range(4))


def conectar():
    """Busca las redes de secretos.py y se conecta a la primera que este al aire."""
    try:
        visibles = [r[0].decode() for r in wlan.scan()]
    except OSError:
        visibles = []
    for ssid, clave in REDES:
        if ssid in visibles:
            print("Conectando a '%s'..." % ssid)
            try:
                wlan.connect(ssid, clave)
            except OSError as e:
                print("Error al conectar:", e)
            return
    print("Ninguna red conocida al aire:", ", ".join(s for s, _ in REDES))


def mandar_orden(texto):
    """Una letra de ORDENES, o M y 2 o 3 digitos de RPM (ej. b"M80"); sale como #carga*XX."""
    if len(texto) == 1 and texto[0] in ORDENES:
        print("Orden a la Pico:", texto.decode())
    elif texto[:1] == b"M" and 3 <= len(texto) <= 4 and texto[1:].isdigit():
        print("Velocidad a la Pico:", texto[1:].decode(), "RPM")
    else:
        print("Orden no valida:", texto)
        return
    suma = 0
    for b in texto:
        suma ^= b
    uart.write(b"#" + texto + b"*" + ("%02X" % suma).encode() + b"\n")


def pc_activo():
    return ip_pc is not None and time.ticks_diff(time.ticks_ms(), t_pc) < PC_VIGENTE_MS


def pico_activa():
    return lineas > 0 and time.ticks_diff(time.ticks_ms(), t_ultima) < PICO_VIGENTE_MS


def leer_udp():
    global ip_pc, t_pc
    try:
        datos, origen = udp.recvfrom(64)
    except OSError:
        return
    if datos.startswith(b"orden:") and len(datos) > 6:
        mandar_orden(datos[6:].strip())
    if ip_pc != origen[0]:
        print("PC conectado:", origen[0])
    ip_pc = origen[0]
    t_pc = time.ticks_ms()


def leer_pico():
    global pendiente, ultima, t_ultima, lineas, paquetes
    datos = uart.read()
    if not datos:
        return
    pendiente += datos
    while b"\n" in pendiente:
        linea, pendiente = pendiente.split(b"\n", 1)
        linea = linea.strip(b"\x00\xff\r ")   # basura de la UART al reiniciar la Pico
        if not linea or len(linea) > 250:
            continue
        ultima = linea.decode("ascii", "replace")
        t_ultima = time.ticks_ms()
        lineas += 1
        if difusion:
            try:
                destino = ip_pc if pc_activo() else difusion
                udp.sendto(linea + b"\n", (destino, PUERTO_UDP))
                paquetes += 1
            except OSError:
                pass
    if len(pendiente) > 512:      # basura sin fin de linea: se descarta
        pendiente = b""


def estado_json():
    """Ultima linea de la Pico como JSON para la pagina."""
    e = {"pico": pico_activa()}
    c = ultima.split(",")
    try:
        if len(c) >= 7:
            e.update(seq=int(c[0]), t=int(c[1]), x=float(c[2]), y=float(c[3]),
                     yaw=float(c[4]), modo=c[5], alerta=c[6])
        if len(c) >= 13:
            e.update(rpm_a=float(c[8]), rpm_b=float(c[10]))
        if len(c) >= 16:
            e.update(tof_mm=int(c[13]), tof=c[14], borde=int(c[15]))
        if len(c) >= 18:
            e.update(succion=int(c[16]), succion_permitida=int(c[17]))
        if len(c) >= 19:
            e.update(vel=float(c[18]))
        if len(c) >= 23:
            e.update(choque=int(c[19]), incl=float(c[20]), imu_fallos=int(c[21]), pausa=int(c[22]))
        if len(c) >= 27:
            e.update(rumbo_meta=float(c[23]), rutina=c[24], imu_muestras=int(c[25]), rechazadas=int(c[26]))
    except ValueError:
        pass
    return json.dumps(e).encode()


def responder(cli, tipo, cuerpo):
    cli.send(b"HTTP/1.1 200 OK\r\nContent-Type: %s\r\nCache-Control: no-store\r\n"
             b"Content-Length: %d\r\nConnection: close\r\n\r\n" % (tipo, len(cuerpo)))
    cli.sendall(cuerpo)


def atender_web():
    if not sondeo.poll(0):
        return
    try:
        cli, _ = web.accept()
    except OSError:
        return
    try:
        cli.settimeout(0.5)
        pedido = cli.recv(512).split(b" ")
        ruta = pedido[1] if len(pedido) > 1 else b"/"
        if ruta.startswith(b"/estado"):
            responder(cli, b"application/json", estado_json())
        elif ruta.startswith(b"/orden?c=") and len(ruta) > 9:
            mandar_orden(ruta[9:])
            responder(cli, b"text/plain", b"ok")
        else:
            responder(cli, b"text/html; charset=utf-8", PAGINA)
    except OSError:
        pass
    cli.close()


poner_led(255, 0, 0)
conectar()
t_reintento = t_led = t_reporte = time.ticks_ms()

while True:
    ahora = time.ticks_ms()

    # Estado del Wi-Fi: al conectar se calcula la difusion; si se cae, se reintenta
    if wlan.isconnected():
        if difusion is None:
            difusion = calcular_difusion()
            print("Puente listo en '%s': http://%s.local/ (o http://%s/), UDP %d"
                  % (wlan.config("essid"), NOMBRE, wlan.ifconfig()[0], PUERTO_UDP))
    else:
        if difusion is not None:
            print("Se perdio el Wi-Fi")
            difusion = None
        if time.ticks_diff(ahora, t_reintento) > REINTENTO_MS:
            t_reintento = ahora
            wlan.disconnect()
            conectar()

    leer_pico()
    if difusion:
        leer_udp()
        atender_web()

    if time.ticks_diff(ahora, t_led) > 200:
        t_led = ahora
        if not difusion:
            poner_led(255, 0, 0)
        elif not pico_activa():
            poner_led(0, 0, 255)
        else:
            poner_led(0, 255, 0)

    if time.ticks_diff(ahora, t_reporte) > 5000:
        t_reporte = ahora
        print("[puente] lineas de la Pico %d | paquetes al PC %d (%s) | ultima: %s"
              % (lineas, paquetes, ip_pc if pc_activo() else "difusion", ultima or "(ninguna)"))

    time.sleep_ms(2)
