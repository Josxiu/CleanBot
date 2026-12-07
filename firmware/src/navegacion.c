/* Subsistema de navegacion: Kalman 1D en grados, odometria y modos basicos. */
#include "navegacion.h"
#include "borde.h"
#include "config.h"
#include "imu.h"
#include "traccion.h"

#include <math.h>
#include <string.h>

typedef enum {
    RUTINA_NINGUNA = 0,
    RUTINA_RECTA,
    RUTINA_ZIGZAG
} rutina_t;

typedef enum {
    ZZ_CARRIL = 0,
    ZZ_GIRO_1,
    ZZ_PASO,
    ZZ_GIRO_2
} zigzag_fase_t;

static navegacion_estado_t est;
static float yaw_anterior = 0.0f;
static uint32_t tiempo_operacion_ms = 0u;

static rutina_t rutina = RUTINA_NINGUNA;
static zigzag_fase_t zz_fase = ZZ_CARRIL;
static float tramo_meta_mm = 0.0f;
static float tramo_recorrido_mm = 0.0f;
static float rumbo_meta_deg = 0.0f;
static bool usar_tof;
static navegacion_tof_t ultimo_tof;
static evasion_t ev;
static uint64_t ahora_tof, inicio_espera;
static int   zz_sentido_giro = 1;       /* +1 izquierda, -1 derecha */

static float limitar(float x, float min_v, float max_v) {
    if (x < min_v) {
        return min_v;
    }
    if (x > max_v) {
        return max_v;
    }
    return x;
}

/* Mantiene el avance recto corrigiendo el desvio respecto a rumbo_meta_deg. */
static void comandar_recto(float rpm_base) {
    const float error_deg = rumbo_meta_deg - est.yaw_deg;
    const float corr = limitar(K_RUMBO * error_deg, -CORR_RUMBO_MAX, CORR_RUMBO_MAX);
    traccion_fijar_metas(rpm_base - corr, rpm_base + corr);
}

/* Gira en el sitio hacia rumbo_meta_deg; retorna true cuando llega dentro de tolerancia. */
static bool comandar_giro(void) {
    const float error_deg = rumbo_meta_deg - est.yaw_deg;
    if (fabsf(error_deg) <= GIRO_TOLERANCIA_DEG) {
        traccion_detener();
        return true;
    }
    const float dir = (error_deg > 0.0f) ? 1.0f : -1.0f;
    traccion_fijar_metas(-dir * VEL_GIRO_RPM, dir * VEL_GIRO_RPM);
    return false;
}

/* Filtro de Kalman 1D en grados (prediccion: giroscopio Z; actualizacion: encoders). */
static void actualizar_kalman_y_pose(float ds_a, float ds_b, float d_yaw_imu_deg) {
    /* Prediccion con el incremento del giroscopio Z */
    const float yaw_pred = est.yaw_deg + d_yaw_imu_deg;
    const float p_pred = est.kalman_p + KALMAN_Q_DEG2;

    /* Medicion: incremento de angulo por diferencia de encoders sumado al yaw previo */
    const float d_yaw_enc_deg = ((ds_b - ds_a) / ANCHO_MM) * GRADOS_POR_RAD;
    const float z_yaw = yaw_anterior + d_yaw_enc_deg;

    /* Actualizacion de Kalman */
    const float k = p_pred / (p_pred + KALMAN_R_DEG2);
    est.yaw_deg = yaw_pred + k * (z_yaw - yaw_pred);
    est.kalman_p = (1.0f - k) * p_pred;

    /* Integracion de posicion (x, y) por punto medio */
    const float ds = 0.5f * (ds_a + ds_b);
    const float yaw_medio_rad = 0.5f * (yaw_anterior + est.yaw_deg) * RAD_POR_GRADO;
    est.x_mm += ds * cosf(yaw_medio_rad);
    est.y_mm += ds * sinf(yaw_medio_rad);
    yaw_anterior = est.yaw_deg;
}

/* Supervisión rápida: la parada no espera el periodo de control de 50 ms. */
void navegacion_fallo(alerta_t alerta) {
    traccion_detener();
    rutina = RUTINA_NINGUNA;
    if (est.modo != MODO_SEGURIDAD) est.alerta = alerta;
    est.modo = MODO_SEGURIDAD;
    if (ev.fase != EV_INACTIVA && ev.fase != EV_FIN) ev.fase = EV_ABORTO;
    est.fase_evasion = ev.fase;
}

void navegacion_activar_tof(void) {
    usar_tof = true;
    est.tof_activo = true;
    est.estado_tof = TOF_SIN_DATOS;
    est.permiso_tof = false;
    ultimo_tof = (navegacion_tof_t){ .estado = TOF_SIN_DATOS };
}

static void comenzar_evasion(void) {
    traccion_detener();
    evasion_iniciar(&ev, est.yaw_deg, zz_sentido_giro, ahora_tof);
    est.fase_evasion = ev.fase;
    est.modo = MODO_EVASION;
}

static void atender_evasion(float ds) {
    const evasion_accion_t accion = evasion_atender(&ev, &ultimo_tof,
                                                    est.yaw_deg, ds, ahora_tof);
    est.fase_evasion = ev.fase;
    if (ev.fase == EV_ABORTO) {
        navegacion_fallo(ALERTA_EVASION);
        return;
    }
    if (ev.fase == EV_FIN) {
        traccion_detener();
        rumbo_meta_deg = ev.rumbo_objetivo;
        zz_sentido_giro = -ev.sentido;
        zz_fase = ZZ_CARRIL;
        tramo_recorrido_mm = 0.0f;
        est.modo = MODO_LIMPIEZA;
        return;
    }
    switch (accion) {
        case EV_GIRAR: {
            const float error = ev.rumbo_objetivo - est.yaw_deg;
            const float rpm = fabsf(error) < 15.0f ? VEL_EVASION_FINO_RPM : VEL_EVASION_GIRO_RPM;
            const float dir = error > 0.0f ? 1.0f : -1.0f;
            traccion_fijar_metas(-dir * rpm, dir * rpm);
            break;
        }
        case EV_AVANZAR:
            /* No hay traslación lateral si se pierde el permiso frontal. */
            if (!ultimo_tof.permiso) navegacion_fallo(ALERTA_TOF);
            else traccion_fijar_metas(VEL_EVASION_PASO_RPM, VEL_EVASION_PASO_RPM);
            break;
        default: traccion_detener(); break;
    }
}

/* Falla del ToF: el robot sigue sin el (zigzag por distancia fija) y queda la alerta. */
static void desactivar_tof(void) {
    usar_tof = false;
    est.tof_activo = false;
    est.alerta = ALERTA_TOF;
    if (est.modo == MODO_EVASION || est.modo == MODO_ESPERA_TOF) {
        traccion_detener();
        ev.fase = EV_INACTIVA;
        est.fase_evasion = EV_INACTIVA;
        zz_fase = ZZ_CARRIL;
        tramo_recorrido_mm = 0.0f;
        rumbo_meta_deg = est.yaw_deg;
        est.modo = MODO_LIMPIEZA;
    }
}

void navegacion_supervisar_tof(const navegacion_tof_t *t, uint64_t ahora_us) {
    if (!usar_tof || !t) return;
    ultimo_tof = *t;
    ahora_tof = ahora_us;
    est.estado_tof = t->estado;
    est.distancia_mm = t->mm;
    est.tof_valida = t->valida;
    est.permiso_tof = t->permiso;
    if (imu_hay_vuelco()) { navegacion_fallo(ALERTA_VUELCO); return; }
    if (traccion_hay_atasco()) { navegacion_fallo(ALERTA_ATASCO); return; }
    if (t->estado == TOF_FALLO) { desactivar_tof(); return; }
    if (est.modo == MODO_SEGURIDAD || est.modo == MODO_DEPOSITO_LLENO) {
        traccion_detener(); return;
    }
    if (est.modo == MODO_EVASION) { atender_evasion(0.0f); return; }
    if (est.modo == MODO_ESPERA_TOF) {
        traccion_detener();
        if (ahora_us - inicio_espera >= TOF_ESPERA_MAX_US) {
            desactivar_tof();
        } else if (t->estado == TOF_OBSTACULO && t->valida && t->edad_ms < 100u) {
            comenzar_evasion();
        } else if (t->permiso && t->valida) {
            est.modo = MODO_LIMPIEZA;
        }
        return;
    }
    if (est.modo != MODO_LIMPIEZA || t->permiso) return;
    traccion_detener();
    if (rutina == RUTINA_RECTA) {
        /* Recta de aceptación: detener, no evadir. Requiere nueva orden. */
        navegacion_detener();
        return;
    }
    if (rutina != RUTINA_ZIGZAG) { navegacion_fallo(ALERTA_TOF); return; }
    if (t->estado == TOF_OBSTACULO && t->valida && t->edad_ms < 100u) {
        comenzar_evasion();
    } else {
        est.modo = MODO_ESPERA_TOF;
        inicio_espera = ahora_us;
    }
}

/* ---- Evasion de vacios (sensores anticaida) ---- */
typedef enum {
    BD_RETROCESO = 0,
    BD_GIRO
} borde_fase_t;

static borde_fase_t bd_fase = BD_RETROCESO;
static float    bd_retro_mm = 0.0f;     /* distancia retrocedida en la evasion actual */
static float    bd_giro_deg = 0.0f;     /* giro programado (+ izquierda, - derecha) */
static float    bd_rumbo_plan = 0.0f;   /* rumbo de la rutina al detectar el vacio */
static uint32_t bd_tiempo_ms = 0u;      /* duracion de la evasion actual */
static uint32_t bd_seguidas = 0u;       /* evasiones sin avanzar BORDE_REARME_MM entre ellas */
static float    bd_avance_mm = 0.0f;    /* avance acumulado desde la ultima evasion */

static void reiniciar_borde(void) {
    bd_fase = BD_RETROCESO;
    bd_retro_mm = 0.0f;
    bd_giro_deg = 0.0f;
    bd_rumbo_plan = 0.0f;
    bd_tiempo_ms = 0u;
    bd_seguidas = 0u;
    bd_avance_mm = 0.0f;
}

/* Frena de inmediato, mantiene el rumbo actual y retrocede; el giro se programa al terminar. */
static void iniciar_evasion_borde(borde_lado_t lado) {
    traccion_detener();
    if (++bd_seguidas > BORDE_MAX_EVASIONES) {
        navegacion_fallo(ALERTA_BORDE);
        return;
    }
    bd_fase = BD_RETROCESO;
    bd_retro_mm = 0.0f;
    bd_tiempo_ms = 0u;
    bd_avance_mm = 0.0f;
    if (lado == BORDE_IZQ) {
        bd_giro_deg = -BORDE_GIRO_DEG;          /* vacio a la izquierda: gira a la derecha */
    } else if (lado == BORDE_DER) {
        bd_giro_deg = BORDE_GIRO_DEG;           /* vacio a la derecha: gira a la izquierda */
    } else {
        bd_giro_deg = BORDE_GIRO_AMBOS_DEG;
    }
    if (est.modo != MODO_BORDE) {
        bd_rumbo_plan = rumbo_meta_deg;         /* rumbo de la rutina antes de la evasion */
    }
    ev.fase = EV_INACTIVA;                      /* el vacio manda sobre la evasion del ToF */
    est.fase_evasion = EV_INACTIVA;
    rumbo_meta_deg = est.yaw_deg;               /* retrocede en linea recta, sin girar */
    est.modo = MODO_BORDE;
    comandar_recto(-VEL_RETROCESO_RPM);
}

/* En zigzag el vacio hace de pared: termina el carril y el patron sigue su curso. */
static void reanudar_zigzag_tras_vacio(void) {
    est.modo = MODO_LIMPIEZA;
    if (usar_tof) {
        comenzar_evasion();                     /* mismo cambio de carril que ante un obstaculo */
        return;
    }
    rumbo_meta_deg = bd_rumbo_plan;
    if (zz_fase == ZZ_CARRIL) {
        tramo_recorrido_mm = 0.0f;
        rumbo_meta_deg += 90.0f * (float)zz_sentido_giro;
        zz_fase = ZZ_GIRO_1;
    } else if (zz_fase == ZZ_PASO) {
        tramo_recorrido_mm = 0.0f;
        rumbo_meta_deg += 90.0f * (float)zz_sentido_giro;
        zz_fase = ZZ_GIRO_2;
    }                                           /* en un giro se repite el mismo giro, ya alejado del borde */
}

/* Un paso (50 ms) de la evasion: retroceder hasta ver piso y luego girar alejandose del vacio. */
static void ejecutar_borde(float ds_paso) {
    bd_tiempo_ms += CONTROL_PERIODO_MS;
    if (bd_tiempo_ms >= BORDE_EVASION_TIMEOUT_MS) {
        navegacion_fallo(ALERTA_BORDE);
        return;
    }
    const borde_lado_t vacio = borde_lado_actual();

    if (bd_fase == BD_RETROCESO) {
        if (ds_paso < 0.0f) {
            bd_retro_mm -= ds_paso;             /* solo cuenta el movimiento hacia atras */
        }
        if (vacio != BORDE_NINGUNO && bd_retro_mm >= BORDE_RETROCESO_MAX_MM) {
            navegacion_fallo(ALERTA_BORDE);     /* robot levantado o sensor defectuoso */
        } else if (vacio == BORDE_NINGUNO && bd_retro_mm >= BORDE_RETROCESO_MM) {
            traccion_detener();
            if (rutina == RUTINA_ZIGZAG) {
                reanudar_zigzag_tras_vacio();
            } else {
                rumbo_meta_deg = est.yaw_deg + bd_giro_deg;
                bd_fase = BD_GIRO;
            }
        } else {
            comandar_recto(-VEL_RETROCESO_RPM);
        }
        return;
    }

    /* BD_GIRO: si el giro lleva un sensor sobre el vacio, vuelve a retroceder. */
    if (vacio != BORDE_NINGUNO) {
        iniciar_evasion_borde(vacio);
        return;
    }
    if (comandar_giro()) {
        est.modo = MODO_LIMPIEZA;               /* la rutina sigue con el nuevo rumbo */
    }
}

/* Reaccion inmediata a un vacio: no espera al paso de control de 50 ms. */
void navegacion_atender_borde(void) {
    if (est.modo != MODO_LIMPIEZA && est.modo != MODO_EVASION && est.modo != MODO_ESPERA_TOF) {
        if (est.modo != MODO_BORDE) {
            (void)borde_consumir_evento();      /* quieto o en seguridad: nada que evadir */
        }
        return;
    }
    const borde_lado_t lado = borde_consumir_evento();
    if (lado != BORDE_NINGUNO) {
        iniciar_evasion_borde(lado);
    }
}

static void ejecutar_zigzag(float ds_paso) {
    if (usar_tof) {
        if (!ultimo_tof.permiso) { traccion_detener(); return; }
        tramo_recorrido_mm += fmaxf(ds_paso, 0.0f);
        if (tramo_recorrido_mm >= CARRIL_LARGO_MM) {
            traccion_detener();
            if (ultimo_tof.valida) comenzar_evasion();
        } else comandar_recto(VEL_TOF_AVANCE_RPM);
        return;
    }
    switch (zz_fase) {
        case ZZ_CARRIL:
            tramo_recorrido_mm += fabsf(ds_paso);
            if (tramo_recorrido_mm >= CARRIL_LARGO_MM) {
                tramo_recorrido_mm = 0.0f;
                rumbo_meta_deg += 90.0f * (float)zz_sentido_giro;
                zz_fase = ZZ_GIRO_1;
            } else {
                comandar_recto(VEL_LIMPIEZA_RPM);
            }
            break;

        case ZZ_GIRO_1:
            if (comandar_giro()) {
                tramo_recorrido_mm = 0.0f;
                zz_fase = ZZ_PASO;
            }
            break;

        case ZZ_PASO:
            tramo_recorrido_mm += fabsf(ds_paso);
            if (tramo_recorrido_mm >= CARRIL_PASO_MM) {
                tramo_recorrido_mm = 0.0f;
                rumbo_meta_deg += 90.0f * (float)zz_sentido_giro;
                zz_fase = ZZ_GIRO_2;
            } else {
                comandar_recto(VEL_LIMPIEZA_RPM);
            }
            break;

        case ZZ_GIRO_2:
            if (comandar_giro()) {
                tramo_recorrido_mm = 0.0f;
                zz_sentido_giro = -zz_sentido_giro;
                zz_fase = ZZ_CARRIL;
            }
            break;
    }
}

void navegacion_iniciar(void) {
    memset(&est, 0, sizeof(est));
    memset(&ev, 0, sizeof(ev));
    usar_tof = false;
    reiniciar_borde();
    est.modo = MODO_CALIBRANDO;
    est.alerta = ALERTA_NINGUNA;
    est.kalman_p = 1.0f;
    yaw_anterior = 0.0f;
    tiempo_operacion_ms = 0u;
    rutina = RUTINA_NINGUNA;
}

void navegacion_reiniciar_pose(void) {
    est.x_mm = 0.0f;
    est.y_mm = 0.0f;
    est.yaw_deg = 0.0f;
    est.kalman_p = 1.0f;
    yaw_anterior = 0.0f;
    (void)imu_tomar_delta_yaw();
}

void navegacion_iniciar_recta(float distancia_mm) {
    if (est.modo != MODO_REPOSO || (usar_tof && !ultimo_tof.permiso)) {
        return;
    }
    navegacion_reiniciar_pose();
    reiniciar_borde();
    rutina = RUTINA_RECTA;
    tramo_meta_mm = distancia_mm;
    tramo_recorrido_mm = 0.0f;
    rumbo_meta_deg = 0.0f;
    est.modo = MODO_LIMPIEZA;
}

void navegacion_iniciar_zigzag(void) {
    if (est.modo != MODO_REPOSO || (usar_tof && !ultimo_tof.permiso)) {
        return;
    }
    navegacion_reiniciar_pose();
    reiniciar_borde();
    rutina = RUTINA_ZIGZAG;
    zz_fase = ZZ_CARRIL;
    ev.fase = EV_INACTIVA;
    est.fase_evasion = EV_INACTIVA;
    zz_sentido_giro = 1;
    tramo_recorrido_mm = 0.0f;
    rumbo_meta_deg = 0.0f;
    est.modo = MODO_LIMPIEZA;
}

void navegacion_detener(void) {
    traccion_detener();
    rutina = RUTINA_NINGUNA;
    reiniciar_borde();
    if (est.modo == MODO_LIMPIEZA || est.modo == MODO_EVASION || est.modo == MODO_ESPERA_TOF ||
        est.modo == MODO_BORDE) {
        est.modo = MODO_REPOSO;
        ev.fase = EV_INACTIVA;
        est.fase_evasion = EV_INACTIVA;
    }
}

void navegacion_restablecer(void) {
    traccion_detener();
    if (usar_tof && (est.modo == MODO_SEGURIDAD || !ultimo_tof.permiso)) return;
    imu_limpiar_vuelco();
    traccion_limpiar_atasco();
    rutina = RUTINA_NINGUNA;
    tiempo_operacion_ms = 0u;
    est.tiempo_operacion_s = 0u;
    est.alerta = ALERTA_NINGUNA;
    est.modo = imu_calibrada() ? MODO_REPOSO : MODO_CALIBRANDO;
}

void navegacion_atender(void) {
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    const float d_yaw_imu = imu_tomar_delta_yaw();

    if (est.modo == MODO_SEGURIDAD || est.modo == MODO_DEPOSITO_LLENO) {
        traccion_detener(); return;
    }
    if (!imu_calibrada()) {
        est.modo = MODO_CALIBRANDO;
        traccion_detener();
        return;
    }
    if (est.modo == MODO_CALIBRANDO) {
        navegacion_reiniciar_pose();
        est.modo = MODO_REPOSO;
#if MODO_ARRANQUE == ARRANQUE_RECTA_2M
        navegacion_iniciar_recta(PA01_DISTANCIA_MM);
#elif MODO_ARRANQUE == ARRANQUE_ZIGZAG
        navegacion_iniciar_zigzag();
#endif
    }

    /* Protecciones prioritarias: vuelco (> 45 grados) y atasco (< 1 s, RF-06). */
    if (imu_hay_vuelco()) {
        traccion_detener();
        rutina = RUTINA_NINGUNA;
        est.modo = MODO_SEGURIDAD;
        est.alerta = ALERTA_VUELCO;
        return;
    }
    if (traccion_hay_atasco()) {
        traccion_detener();
        rutina = RUTINA_NINGUNA;
        est.modo = MODO_SEGURIDAD;
        est.alerta = ALERTA_ATASCO;
        return;
    }
    if (est.modo == MODO_SEGURIDAD || est.modo == MODO_DEPOSITO_LLENO) {
        traccion_detener();
        return;
    }

    actualizar_kalman_y_pose(tr.ds_a, tr.ds_b, d_yaw_imu);

    if (est.modo != MODO_LIMPIEZA && est.modo != MODO_EVASION && est.modo != MODO_ESPERA_TOF &&
        est.modo != MODO_BORDE) {
        return;
    }

    /* Aviso de deposito lleno por tiempo de operacion (Simplificacion #6). */
    tiempo_operacion_ms += CONTROL_PERIODO_MS;
    est.tiempo_operacion_s = tiempo_operacion_ms / 1000u;
    if (est.tiempo_operacion_s >= DEPOSITO_TIEMPO_MAX_S) {
        traccion_detener();
        rutina = RUTINA_NINGUNA;
        est.modo = MODO_DEPOSITO_LLENO;
        est.alerta = ALERTA_DEPOSITO_LLENO;
        return;
    }

    const float ds_paso = 0.5f * (tr.ds_a + tr.ds_b);
    if (est.modo == MODO_BORDE) { ejecutar_borde(ds_paso); return; }

    /* Tras avanzar lo suficiente, las evasiones de borde seguidas vuelven a contarse desde cero. */
    bd_avance_mm += fabsf(ds_paso);
    if (bd_avance_mm >= BORDE_REARME_MM) {
        bd_avance_mm = BORDE_REARME_MM;
        bd_seguidas = 0u;
    }
    if (est.modo == MODO_ESPERA_TOF) { traccion_detener(); return; }
    if (est.modo == MODO_EVASION) { atender_evasion(ds_paso); return; }
    if (usar_tof && !ultimo_tof.permiso) { traccion_detener(); return; }
    if (rutina == RUTINA_RECTA) {
        tramo_recorrido_mm += fabsf(ds_paso);
        if (tramo_recorrido_mm >= tramo_meta_mm) {
            navegacion_detener();
        } else {
            comandar_recto(usar_tof ? VEL_TOF_AVANCE_RPM : VEL_LIMPIEZA_RPM);
        }
    } else if (rutina == RUTINA_ZIGZAG) {
        ejecutar_zigzag(ds_paso);
    }
}

void navegacion_obtener_estado(navegacion_estado_t *out) {
    *out = est;
}

const char *navegacion_nombre_modo(modo_t m) {
    switch (m) {
        case MODO_CALIBRANDO:     return "CALIBRANDO";
        case MODO_REPOSO:         return "REPOSO";
        case MODO_LIMPIEZA:       return "LIMPIEZA";
        case MODO_DEPOSITO_LLENO: return "DEPOSITO_LLENO";
        case MODO_SEGURIDAD:      return "SEGURIDAD";
        case MODO_EVASION:        return "EVASION";
        case MODO_ESPERA_TOF:     return "ESPERA_TOF";
        case MODO_BORDE:          return "BORDE";
        default:                  return "DESCONOCIDO";
    }
}

const char *navegacion_nombre_alerta(alerta_t a) {
    switch (a) {
        case ALERTA_NINGUNA:        return "ninguna";
        case ALERTA_DEPOSITO_LLENO: return "deposito lleno";
        case ALERTA_VUELCO:         return "vuelco";
        case ALERTA_ATASCO:         return "atasco";
        case ALERTA_TOF:            return "ToF fallo";
        case ALERTA_EVASION:        return "evasion bloqueada";
        case ALERTA_BORDE:          return "borde";
        default:                    return "desconocida";
    }
}
