/* Subsistema Wi-Fi por puente ESP32: estado por UART, la ESP lo pasa al PC (UDP y HTTP). */
#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include "navegacion.h"

/* Inicia la UART hacia la ESP32 y el canal DMA que la alimenta. */
bool wifi_iniciar(void);

/* Manda una linea de estado cada WIFI_ENVIO_PERIODO_MS (con flag_wifi). */
void wifi_atender(void);

/* Actualiza los datos que se mandan a la ESP32. */
void wifi_actualizar_estado(const navegacion_estado_t *e);

/* Indica si la UART hacia la ESP32 quedo lista. */
bool wifi_conectado(void);

#endif /* WIFI_H */
