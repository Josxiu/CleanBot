/** @file traccion.h
 * @brief Subsistema de traccion: TB6612FNG, encoders por IRQ, control PI y atasco.
 */
#ifndef TRACCION_H
#define TRACCION_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float meta_a, meta_b;       /**< velocidad objetivo en RPM */
    float rpm_a, rpm_b;         /**< velocidad medida en RPM */
    float pwm_a, pwm_b;         /**< salida aplicada en % (-100 a +100) */
    float ds_a, ds_b;           /**< avance del ultimo paso de control en mm */
    float dt;                   /**< duracion del ultimo paso en segundos */
    bool  signo_incorrecto;     /**< realimentacion opuesta a la consigna */
    bool  atasco;               /**< true si alguna rueda se bloqueo (RF-06) */
} traccion_estado_t;

/** Configura pines del TB6612FNG (PWM 1 kHz) y las IRQ de ambos encoders. */
void traccion_iniciar(void);

/** Activa o desactiva el pin STBY del driver TB6612FNG. */
void traccion_habilitar(bool activo);

/** Fija las velocidades objetivo (RPM) de rueda A (izq) y rueda B (der). */
void traccion_fijar_metas(float rpm_a, float rpm_b);

/** Frena ambas ruedas de inmediato y reinicia los integradores PI. */
void traccion_detener(void);

/** Ejecuta un paso de lectura de encoders, control PI y deteccion de atasco (50 ms). */
void traccion_atender(void);

/** Indica si hay condicion de atasco activa (RF-06). */
bool traccion_hay_atasco(void);

/** true si una rueda giro firme al reves de su meta (encoder o motor invertido). */
bool traccion_signo_incorrecto(void);

/** Limpia el estado de atasco tras liberar el robot. */
void traccion_limpiar_atasco(void);

/** Copia el estado del ultimo paso de control. */
void traccion_obtener_estado(traccion_estado_t *out);

#endif /* TRACCION_H */
