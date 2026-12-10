/** @file navegacion.h
 * @brief Subsistema de navegacion: Kalman 1D (yaw), odometria (x,y), modos y deposito por tiempo.
 */
#ifndef NAVEGACION_H
#define NAVEGACION_H

#include <stdbool.h>
#include <stdint.h>
#include "evasion.h"

typedef enum {
    MODO_CALIBRANDO = 0,
    MODO_REPOSO,
    MODO_LIMPIEZA,
    MODO_DEPOSITO_LLENO,
    MODO_SEGURIDAD,
    MODO_EVASION,
    MODO_ESPERA_TOF,
    MODO_BORDE,
    MODO_CHOQUE
} modo_t;

typedef enum {
    ALERTA_NINGUNA = 0,
    ALERTA_DEPOSITO_LLENO,
    ALERTA_VUELCO,
    ALERTA_ATASCO,
    ALERTA_TOF,
    ALERTA_EVASION,
    ALERTA_BORDE,
    ALERTA_GIRO,
    ALERTA_ENCODER,
    ALERTA_CHOQUE,
    ALERTA_IMU,                     /**< 1 s sin datos de la IMU: pausa hasta que vuelva */
    ALERTA_RECORRIDO_TERMINADO      /* zigzag completo: termino el area y volvio a reposo */
} alerta_t;

typedef enum {
    RUTINA_NINGUNA = 0,
    RUTINA_RECTA,
    RUTINA_ZIGZAG,
    RUTINA_REBOTE
} rutina_t;

typedef struct {
    float    x_mm;
    float    y_mm;
    float    yaw_deg;
    float    kalman_p;              /**< varianza estimada del rumbo (grados^2) */
    modo_t   modo;
    alerta_t alerta;
    uint32_t tiempo_operacion_s;
    evasion_fase_t fase_evasion;
    tof_estado_t estado_tof;
    uint16_t distancia_mm;
    bool permiso_tof;
    bool tof_valida;
    bool tof_activo;
    uint32_t escapes;               /**< maniobras de escape del rebote (avisa al buzzer) */
    bool pausada;                  /**< D detuvo una rutina que C puede retomar */
    float rumbo_meta_deg;           /**< rumbo que busca la rutina (se copia al pedir el estado) */
    rutina_t rutina;                /**< la que va en curso, o la pausada si D la detuvo */
} navegacion_estado_t;

/** Inicializa odometria, filtro de Kalman 1D y maquina de estados. */
void navegacion_iniciar(void);

/** Reinicia coordenadas (x, y, yaw) y varianza del filtro de Kalman a cero. */
void navegacion_reiniciar_pose(void);

/** Inicia un avance recto de distancia_mm (por ejemplo 2000 mm para PA-01). */
void navegacion_iniciar_recta(float distancia_mm);

/** Inicia el recorrido basico en zigzag (carriles paralelos). */
void navegacion_iniciar_zigzag(void);

/** Avanza sin parar y, ante un obstaculo o un vacio, gira y sigue (como los primeros robots aspiradores). */
void navegacion_iniciar_rebote(void);

/** Evita el arranque automatico (se llama si la Pico se reinicio por watchdog). */
void navegacion_inhibir_arranque(void);

/** Detiene el movimiento y vuelve a reposo. */
void navegacion_detener(void);

/** Orden R: desde seguridad vuelve a reposo con todo limpio; desde deposito lleno deja la rutina en pausa;
 * en reposo solo borra alertas y el tiempo de deposito (no quita la pausa). "IMU sin datos" sigue hasta que vuelva. */
void navegacion_restablecer(void);

/** Ejecuta un paso de estimacion, supervision y control de trayectoria (50 ms). */
void navegacion_atender(void);

/** Activar si el ToF inicio bien; sin llamarla la navegacion no usa el ToF. */
void navegacion_activar_tof(void);
/** Llamar antes de traccion_atender y cada vez que se atienda el ToF. */
void navegacion_supervisar_tof(const navegacion_tof_t *t, uint64_t ahora_us);
/** Parada de seguridad enclavada; no se autoriza el arranque desde este estado. */
void navegacion_fallo(alerta_t alerta);

/** Reacciona a los sensores anticaida: frena y arranca la evasion (cada tick tras borde_atender). */
void navegacion_atender_borde(void);

/** Reacciona al parachoques: retrocede, gira alejandose del contacto y sigue (RF-03). */
void navegacion_atender_parachoques(bool izq, bool der);

/** Orden remota de una letra: B rebote, Z zigzag, L recta, D pausar, C continuar, R restablecer, V/A ventilador.
 * Con la IMU sin datos se ignoran B, Z, L y C. */
void navegacion_ejecutar_orden(char orden);

/** Orden C: retoma la rutina que D pauso, sin reiniciar la posicion. */
void navegacion_continuar(void);

/** Orden remota M: fija la velocidad de avance en carriles (recortada a los limites de config.h). */
void navegacion_fijar_velocidad(float rpm);
float navegacion_velocidad(void);

/** Copia el estado actual de navegacion. */
void navegacion_obtener_estado(navegacion_estado_t *out);

/** true si el modo es de limpieza (incluye evasiones): ahi puede ir la succion. */
bool navegacion_andando(modo_t m);

/** Nombres legibles para telemetria USB y pagina HTTP. */
const char *navegacion_nombre_modo(modo_t m);
const char *navegacion_nombre_alerta(alerta_t a);
const char *navegacion_nombre_rutina(rutina_t r);

#endif /* NAVEGACION_H */
