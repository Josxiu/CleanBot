/* Subsistema Wi-Fi por puente ESP32: estado por UART a la ESP (UDP y HTTP) y ordenes remotas de vuelta. */
#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include <stdint.h>
#include "navegacion.h"

/* Inicia la UART con la ESP32 (TX con DMA, RX por sondeo). */
bool wifi_iniciar(void);

/* Lee las ordenes recibidas y manda una linea de estado cada WIFI_ENVIO_PERIODO_MS (con flag_wifi). */
void wifi_atender(void);

/* Funcion que ejecuta cada orden de una letra que llega de la ESP32. */
void wifi_registrar_orden(void (*al_recibir)(char orden));

/* Funcion que recibe la velocidad de la orden M (trama #M120*7E = 120 RPM). */
void wifi_registrar_velocidad(void (*al_recibir)(float rpm));

/* Lecturas de sensores para revisar el carro desde el visor y el celular. */
typedef struct {
    uint8_t  borde;          /* 1 vacio izquierda, 2 derecha, 3 ambos */
    uint8_t  choque;         /* 1 parachoques izquierdo, 2 derecho, 3 ambos */
    float    inclinacion;    /* mayor de |roll| y |pitch| en grados */
    uint32_t imu_fallos;     /* lecturas del IMU abortadas desde el arranque */
    uint32_t imu_muestras;   /* lecturas buenas del IMU: si no sube, la IMU no esta leyendo */
} wifi_sensores_t;

void wifi_actualizar_sensores(const wifi_sensores_t *s);

/* Actualiza los datos que se mandan a la ESP32. */
void wifi_actualizar_estado(const navegacion_estado_t *e);

/* Indica si la UART hacia la ESP32 quedo lista. */
bool wifi_conectado(void);

#endif /* WIFI_H */
