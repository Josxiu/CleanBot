/** @file succion.h
 * @brief Subsistema de succion: ventilador por PWM en GP_SUCCION con transistor (RF-06 la apaga en seguridad).
 */
#ifndef SUCCION_H
#define SUCCION_H

#include <stdbool.h>

/** Configura el PWM del ventilador a SUCCION_PWM_HZ, apagado y con pull-down. */
void succion_iniciar(void);

/** Llamar en cada paso de control: prende SUCCION_RETARDO_MS despues de empezar a andar y apaga al parar. */
void succion_atender(bool andando);

/** Orden remota: true (V) deja prender el ventilador, false (A) lo apaga hasta nueva orden. */
void succion_permitir(bool permitida);

/** Estado actual para telemetria. */
bool succion_encendida(void);
bool succion_permitida(void);

#endif /* SUCCION_H */
