/* Subsistema Wi-Fi nativo de la Pico W: modo STA, pagina HTTP (GET /) y trayectoria por UDP. */
#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include "navegacion.h"

/* Inicializa CYW43, empieza a conectarse sin esperar y abre el servidor HTTP en puerto 80. */
bool wifi_iniciar(void);

/* Atiende lwIP, revisa la conexion y manda la trayectoria cada 100 ms (con flag_wifi). */
void wifi_atender(void);

/* Actualiza los datos de la pagina GET / y de la trayectoria. */
void wifi_actualizar_estado(const navegacion_estado_t *e);

/* Sin uso en esta version: las ordenes remotas solo llegan por el puente ESP32. */
void wifi_registrar_orden(void (*al_recibir)(char orden));

/* Indica si el enlace Wi-Fi STA esta activo. */
bool wifi_conectado(void);

#endif /* WIFI_H */
