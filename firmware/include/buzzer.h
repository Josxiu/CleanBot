/** @file buzzer.h
 * @brief Subsistema de buzzer (RNF-03): patrones de pitidos segun el modo y las alertas, sin bloquear.
 */
#ifndef BUZZER_H
#define BUZZER_H

#include "navegacion.h"

/** Configura GP_BUZZER apagado (GPIO si es activo, PWM a BUZZER_HZ si es pasivo). */
void buzzer_iniciar(void);

/** Llamar en cada paso de control (50 ms): detecta cambios de modo, alerta o escapes y avanza el patron. */
void buzzer_atender(const navegacion_estado_t *est);

#endif /* BUZZER_H */
