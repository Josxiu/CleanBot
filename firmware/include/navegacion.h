/* Subsistema de navegacion: Kalman 1D (yaw), odometria (x,y), modos y deposito por tiempo. */
#ifndef NAVEGACION_H
#define NAVEGACION_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MODO_CALIBRANDO = 0,
    MODO_REPOSO,
    MODO_LIMPIEZA,
    MODO_DEPOSITO_LLENO,
    MODO_SEGURIDAD
} modo_t;

typedef enum {
    ALERTA_NINGUNA = 0,
    ALERTA_DEPOSITO_LLENO,
    ALERTA_VUELCO,
    ALERTA_ATASCO
} alerta_t;

typedef struct {
    float    x_mm;
    float    y_mm;
    float    yaw_deg;
    float    kalman_p;              /* varianza estimada del rumbo (grados^2) */
    modo_t   modo;
    alerta_t alerta;
    uint32_t tiempo_operacion_s;
} navegacion_estado_t;

/* Inicializa odometria, filtro de Kalman 1D y maquina de estados. */
void navegacion_iniciar(void);

/* Reinicia coordenadas (x, y, yaw) y varianza del filtro de Kalman a cero. */
void navegacion_reiniciar_pose(void);

/* Inicia un avance recto de distancia_mm (por ejemplo 2000 mm para PA-01). */
void navegacion_iniciar_recta(float distancia_mm);

/* Inicia el recorrido basico en zigzag (carriles paralelos). */
void navegacion_iniciar_zigzag(void);

/* Detiene el movimiento y vuelve a reposo. */
void navegacion_detener(void);

/* Restablece alertas de seguridad o deposito lleno tras intervencion del usuario. */
void navegacion_restablecer(void);

/* Ejecuta un paso de estimacion, supervision y control de trayectoria (50 ms). */
void navegacion_atender(void);

/* Copia el estado actual de navegacion. */
void navegacion_obtener_estado(navegacion_estado_t *out);

/* Nombres legibles para telemetria USB y pagina HTTP. */
const char *navegacion_nombre_modo(modo_t m);
const char *navegacion_nombre_alerta(alerta_t a);

#endif /* NAVEGACION_H */
