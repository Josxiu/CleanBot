/* Subsistema Wi-Fi por puente ESP32: estado por UART a la ESP (UDP y HTTP) y ordenes remotas de vuelta. */
#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include "navegacion.h"

/* Inicia la UART con la ESP32 (TX con DMA, RX por sondeo). */
bool wifi_iniciar(void);

/* Lee las ordenes recibidas y manda una linea de estado cada WIFI_ENVIO_PERIODO_MS (con flag_wifi). */
void wifi_atender(void);

/* Funcion que ejecuta cada orden de una letra que llega de la ESP32. */
void wifi_registrar_orden(void (*al_recibir)(char orden));

/* Actualiza los datos que se mandan a la ESP32. */
void wifi_actualizar_estado(const navegacion_estado_t *e);

/* Indica si la UART hacia la ESP32 quedo lista. */
bool wifi_conectado(void);

#endif /* WIFI_H */
