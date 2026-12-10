/** @file wifi.h
 * @brief Subsistema Wi-Fi nativo de la Pico W (CYW43): estado por UDP, pagina HTTP para el celular y ordenes remotas.
 */
#ifndef WIFI_H
#define WIFI_H

#include <stdbool.h>
#include <stdint.h>
#include "navegacion.h"

/** Inicia el chip CYW43 (bloqueante, solo en iniciar()), empieza a conectarse sin esperar y abre UDP y HTTP. */
bool wifi_iniciar(void);

/** Sondea lwIP, revisa la conexion, ejecuta las ordenes recibidas y manda el estado cada WIFI_ENVIO_PERIODO_MS (con flag_wifi). */
void wifi_atender(void);

/** Funcion que ejecuta cada orden de una letra (B, Z, L, D, C, R, V, A). */
void wifi_registrar_orden(void (*al_recibir)(char orden));

/** Funcion que recibe la velocidad de la orden M (orden:M120 = 120 RPM). */
void wifi_registrar_velocidad(void (*al_recibir)(float rpm));

/** Lecturas de sensores para revisar el carro desde el visor y el celular. */
typedef struct {
    uint8_t  borde;          /**< 1 vacio izquierda, 2 derecha, 3 ambos */
    uint8_t  choque;         /**< 1 parachoques izquierdo, 2 derecho, 3 ambos */
    float    inclinacion;    /**< mayor de |roll| y |pitch| en grados */
    uint32_t imu_fallos;     /**< lecturas del IMU abortadas desde el arranque */
    uint32_t imu_muestras;   /**< lecturas buenas del IMU: si no sube, la IMU no esta leyendo */
} wifi_sensores_t;

void wifi_actualizar_sensores(const wifi_sensores_t *s);

/** Actualiza los datos que se mandan por UDP y a la pagina. */
void wifi_actualizar_estado(const navegacion_estado_t *e);

/** Indica si el enlace Wi-Fi esta activo y con IP. */
bool wifi_conectado(void);

#endif /* WIFI_H */
