/* Configuracion Wi-Fi: credenciales del hotspot y puerto de la trayectoria. */
#ifndef WIFI_CONFIG_H
#define WIFI_CONFIG_H

/* Red y clave en wifi_secrets.h (no se sube a git). */
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#define WIFI_SSID               "TU_RED_WIFI"
#define WIFI_PASS               "TU_CLAVE_WIFI"
#endif

#define WIFI_UDP_PUERTO         5005u   /* el PC escucha aqui con trayectoria_udp.py */
#define WIFI_ENVIO_PERIODO_MS   100u    /* una linea de trayectoria cada 100 ms */
#define WIFI_REINTENTO_MS       10000u  /* reintento si la conexion falla o se cae */

#endif /* WIFI_CONFIG_H */
