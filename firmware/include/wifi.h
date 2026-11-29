/* Subsistema Wi-Fi nativo de la Pico W: modo STA y servidor HTTP minimo (GET /). */
#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include "navegacion.h"

/* Inicializa CYW43, conecta al AP de wifi_config.h y abre el servidor HTTP en puerto 80. */
bool wifi_iniciar(void);

/* Atiende la pila lwIP (llamar solo desde main controlado por flag_wifi). */
void wifi_atender(void);

/* Actualiza los datos mostrados por la pagina GET /. */
void wifi_actualizar_estado(const navegacion_estado_t *e);

/* Indica si el enlace Wi-Fi STA esta activo. */
bool wifi_conectado(void);

#endif /* WIFI_H */
