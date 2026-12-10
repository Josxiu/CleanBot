/** @file navegacion.c
 * @brief Subsistema de navegacion: Kalman 1D en grados, odometria y modos basicos.
 */
#include "navegacion.h"
#include "borde.h"
#include "config.h"
#include "imu.h"
#include "succion.h"
#include "traccion.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

typedef enum {
    ZZ_CARRIL = 0,
    ZZ_ALINEAR,                 /* giro en el sitio al rumbo planeado tras pausa/retirada */
    ZZ_GIRO_1,
    ZZ_PASO,
    ZZ_GIRO_2
} zigzag_fase_t;

typedef enum {
    PAUSA_NORMAL = 0,
    PAUSA_EV_LATERAL,           /* pausado durante evasion antes de completar el paso lateral */
    PAUSA_EV_RETORNO,           /* pausado durante evasion tras el paso lateral */
    PAUSA_RETIRADA              /* pausado durante MODO_BORDE o MODO_CHOQUE */
} pausa_origen_t;

static navegacion_estado_t est;
static float yaw_anterior = 0.0f;
static uint32_t tiempo_operacion_ms = 0u;

static rutina_t rutina = RUTINA_NINGUNA;
static rutina_t rutina_pausada = RUTINA_NINGUNA;   /**< la que pauso D; C la retoma */
static zigzag_fase_t zz_fase = ZZ_CARRIL;
static float tramo_meta_mm = 0.0f;
static float tramo_recorrido_mm = 0.0f;
static float rumbo_meta_deg = 0.0f;
static float zz_rumbo_carril_deg = 0.0f;    /**< rumbo planeado del carril (multiplo de 180 grados) */
static bool  zz_lado_fijado = false;        /**< true tras el primer cambio de carril exitoso */
static uint32_t zz_bloqueos = 0u;           /**< bloqueos seguidos sin lograr cambiar de carril */
static pausa_origen_t pausa_origen = PAUSA_NORMAL;
static int   pausa_ev_sentido = 1;
static bool  pausa_ev_alt = false;
static float pausa_ev_recorrido = 0.0f;
static bool usar_tof;
static navegacion_tof_t ultimo_tof;
static evasion_t ev;
static uint64_t ahora_tof, inicio_espera;
static int   zz_sentido_giro = 1;       /**< +1 izquierda, -1 derecha */
static bool  arranque_inhibido = false; /**< true tras reinicio por watchdog */
static float vel_avance_rpm = VEL_LIMPIEZA_RPM; /**< avance en carriles, ajustable con la orden M */

/** Salud de la IMU por paso: 1 s sin datos andando activa la alerta y el rumbo sigue con los encoders. */
static uint32_t imu_pasos_sin_datos = 0u;   /**< pasos seguidos sin IMU sana, andando */
static uint32_t imu_pasos_sana = 0u;        /**< pasos seguidos con IMU sana mientras dura la alerta */
static bool     imu_sin_datos = false;      /**< enclavado: ignora B, Z, L y C hasta que vuelva */
static bool     pausa_por_imu = false;      /**< falta pausar al terminar la maniobra en curso */
static uint32_t pausa_espera_ms = 0u;       /**< tiempo esperando el fin de esa maniobra */
static bool     imu_sana_previa = false;    /**< el paso anterior tuvo IMU sana */

static float limitar(float x, float min_v, float max_v) {
    if (x < min_v) {
        return min_v;
    }
    if (x > max_v) {
        return max_v;
    }
    return x;
}

/** Mantiene el avance recto corrigiendo el desvio respecto a rumbo_meta_deg. */
static void comandar_recto(float rpm_base) {
    const float error_deg = rumbo_meta_deg - est.yaw_deg;
    const float corr = limitar(K_RUMBO * error_deg, -CORR_RUMBO_MAX, CORR_RUMBO_MAX);
    traccion_fijar_metas(rpm_base - corr, rpm_base + corr);
}

/** Velocidad de avance: la fijada (orden M), menor si el ToF no ve pared y en la zona de frenado. */
static float vel_avance(void) {
    if (!usar_tof) {
        return vel_avance_rpm;
    }
    if (ultimo_tof.estado == TOF_SIN_RETORNO) {
        return fminf(vel_avance_rpm, VEL_SIN_RETORNO_RPM);
    }
    if (ultimo_tof.valida && (float)ultimo_tof.mm < FRENADO_INICIO_MM) {
        /* baja en linea recta de la velocidad normal a VEL_FRENADO_MIN_RPM entre 400 y 150 mm */
        const float f = limitar(((float)ultimo_tof.mm - FRENADO_FIN_MM) / (FRENADO_INICIO_MM - FRENADO_FIN_MM),
                                0.0f, 1.0f);
        return fminf(vel_avance_rpm, VEL_FRENADO_MIN_RPM + f * (vel_avance_rpm - VEL_FRENADO_MIN_RPM));
    }
    return vel_avance_rpm;
}

typedef enum {
    GIRO_EN_CURSO = 0,
    GIRO_LISTO,
    GIRO_TRABADO,
    GIRO_OPUESTO
} giro_resultado_t;

/** Vigilancia del giro en curso: objetivo, avance acumulado y pasos sin progresar. */
static float giro_objetivo = 0.0f;
static float giro_avance_deg = 0.0f;
static uint32_t giro_pasos_sin_progreso = 0u;
static bool giro_vigilado = false;

static void reiniciar_giro(void) {
    giro_vigilado = false;
    giro_objetivo = 0.0f;
    giro_avance_deg = 0.0f;
    giro_pasos_sin_progreso = 0u;
}

/** Unico control de giro (rebote, borde, choque, zigzag y evasion), con zona lenta al final.
 * d_yaw_vigilancia es del giroscopio si su giro es valido; si no, de los encoders. */
static giro_resultado_t comandar_giro(float d_yaw_vigilancia) {
    const float error_deg = rumbo_meta_deg - est.yaw_deg;
    const float error_abs = fabsf(error_deg);
    if (error_abs <= GIRO_TOLERANCIA_DEG) {
        traccion_detener();
        reiniciar_giro();
        return GIRO_LISTO;
    }
    const float dir = (error_deg > 0.0f) ? 1.0f : -1.0f;
    if (!giro_vigilado || rumbo_meta_deg != giro_objetivo) {
        giro_vigilado = true;                   /* giro nuevo: empieza la vigilancia */
        giro_objetivo = rumbo_meta_deg;
        giro_avance_deg = 0.0f;
        giro_pasos_sin_progreso = 0u;
    } else {
        giro_avance_deg += dir * d_yaw_vigilancia;
        if (giro_avance_deg <= -GIRO_SIGNO_OPUESTO_DEG) {
            traccion_detener();
            reiniciar_giro();
            return GIRO_OPUESTO;                /* gira hacia el lado contrario */
        }
        if (giro_avance_deg >= GIRO_PROGRESO_DEG) {
            giro_avance_deg = 0.0f;             /* avanzo lo suficiente: reinicia el plazo */
            giro_pasos_sin_progreso = 0u;
        } else if (++giro_pasos_sin_progreso * CONTROL_PERIODO_MS >= GIRO_TRABADO_MS) {
            traccion_detener();
            reiniciar_giro();
            return GIRO_TRABADO;                /* no gira: trabado o patinando */
        }
    }
    const float rpm = (error_abs <= GIRO_ZONA_LENTA_DEG) ? VEL_GIRO_FINO_RPM : VEL_GIRO_RPM;
    traccion_fijar_metas(-dir * rpm, dir * rpm);
    return GIRO_EN_CURSO;
}

/** Filtro de Kalman 1D en grados (prediccion: giroscopio Z; actualizacion: encoders).
 * Sin giro valido del giroscopio el paso usa solo los encoders; con patinaje, solo el giroscopio. */
static void actualizar_kalman_y_pose(float ds_a, float ds_b, float d_yaw_imu_deg, bool giro_imu_valido) {
    /* Prediccion con el incremento del giroscopio Z */
    const float yaw_pred = est.yaw_deg + d_yaw_imu_deg;
    const float p_pred = est.kalman_p + KALMAN_Q_DEG2;

    /* Medicion: incremento de angulo por diferencia de encoders sumado al yaw previo */
    const float d_yaw_enc_deg = ((ds_b - ds_a) / ANCHO_MM) * GRADOS_POR_RAD;
    const float z_yaw = yaw_anterior + d_yaw_enc_deg;

    if (!giro_imu_valido) {
        est.yaw_deg = z_yaw;                    /* giroscopio incompleto este paso: giro de los encoders */
        est.kalman_p = p_pred;
    } else if (fabsf(d_yaw_enc_deg - d_yaw_imu_deg) > PATINAJE_DEG) {
        est.yaw_deg = yaw_pred;                 /* patinaje: las ruedas giran mas que el cuerpo */
        est.kalman_p = p_pred;
    } else {
        /* Actualizacion de Kalman */
        const float k = p_pred / (p_pred + KALMAN_R_DEG2);
        est.yaw_deg = yaw_pred + k * (z_yaw - yaw_pred);
        est.kalman_p = (1.0f - k) * p_pred;
    }

    /* Integracion de posicion (x, y) por punto medio */
    const float ds = 0.5f * (ds_a + ds_b);
    const float yaw_medio_rad = 0.5f * (yaw_anterior + est.yaw_deg) * RAD_POR_GRADO;
    est.x_mm += ds * cosf(yaw_medio_rad);
    est.y_mm += ds * sinf(yaw_medio_rad);
    yaw_anterior = est.yaw_deg;
}

static void reiniciar_borde(void);
static void pausar(void);
static void iniciar_retirada(bool choque, unsigned lado);
static void atender_atasco(void);

/** Supervisión rápida: detiene tracción y succión de inmediato (RF-06 < 1 s) y limpia estado. */
void navegacion_fallo(alerta_t alerta) {
    traccion_detener();
    succion_atender(false);
    reiniciar_giro();
    reiniciar_borde();
    rutina = RUTINA_NINGUNA;
    rutina_pausada = RUTINA_NINGUNA;
    est.pausada = false;
    pausa_origen = PAUSA_NORMAL;
    pausa_por_imu = false;
    if (est.modo != MODO_SEGURIDAD) {
        est.alerta = alerta;
    }
    est.modo = MODO_SEGURIDAD;
    ev.fase = EV_INACTIVA;
    est.fase_evasion = EV_INACTIVA;
}

void navegacion_activar_tof(void) {
    usar_tof = true;
    vel_avance_rpm = VEL_TOF_AVANCE_RPM;   /* arranque prudente con ToF */
    est.tof_activo = true;
    est.estado_tof = TOF_SIN_DATOS;
    est.permiso_tof = false;
    ultimo_tof = (navegacion_tof_t){ .estado = TOF_SIN_DATOS };
}

/** Falla del ToF: el robot sigue sin el (zigzag por distancia fija) y queda la alerta. */
static void desactivar_tof(void) {
    usar_tof = false;
    est.tof_activo = false;
    if (!imu_sin_datos && est.modo != MODO_SEGURIDAD && est.modo != MODO_DEPOSITO_LLENO) {
        est.alerta = ALERTA_TOF;
    }
    if (est.modo == MODO_EVASION || est.modo == MODO_ESPERA_TOF) {
        const bool en_retorno = (est.modo == MODO_EVASION)
                                && (ev.fase == EV_FRENO_RETORNO
                                    || ev.fase == EV_GIRO_RETORNO
                                    || ev.fase == EV_VERIFICAR_RETORNO);
        const int sentido_ev = ev.sentido;
        traccion_detener();
        reiniciar_giro();
        ev.fase = EV_INACTIVA;
        est.fase_evasion = EV_INACTIVA;
        if (rutina == RUTINA_ZIGZAG) {
            if (en_retorno) {
                zz_rumbo_carril_deg += 180.0f * (float)sentido_ev;
                zz_sentido_giro = -sentido_ev;
                zz_lado_fijado = true;
            }
            zz_fase = ZZ_ALINEAR;
            tramo_recorrido_mm = 0.0f;
            rumbo_meta_deg = zz_rumbo_carril_deg;
        }
        est.modo = MODO_LIMPIEZA;
    }
}

static void zigzag_bloqueado(void);

static void comenzar_evasion(void) {
    traccion_detener();
    reiniciar_giro();
    evasion_iniciar(&ev, zz_rumbo_carril_deg, zz_sentido_giro, !zz_lado_fijado, ahora_tof);
    rumbo_meta_deg = ev.rumbo_objetivo;
    est.fase_evasion = ev.fase;
    est.modo = MODO_EVASION;
}

static void atender_evasion(float ds, bool paso_control, float d_yaw_giro) {
    const evasion_accion_t accion = evasion_atender(&ev, &ultimo_tof, ds, ahora_tof);
    est.fase_evasion = ev.fase;
    if (ev.fase == EV_ABORTO) {
        zigzag_bloqueado();
        return;
    }
    if (ev.fase == EV_FIN) {
        traccion_detener();
        reiniciar_giro();
        zz_rumbo_carril_deg = ev.rumbo_objetivo;
        rumbo_meta_deg = zz_rumbo_carril_deg;
        zz_sentido_giro = -ev.sentido;
        zz_lado_fijado = true;
        zz_fase = ZZ_CARRIL;
        zz_bloqueos = 0u;                       /* cambio de carril logrado */
        tramo_recorrido_mm = 0.0f;
        est.modo = MODO_LIMPIEZA;
        return;
    }
    switch (accion) {
        case EV_GIRAR:
            rumbo_meta_deg = ev.rumbo_objetivo;
            if (paso_control) {
                const giro_resultado_t res = comandar_giro(d_yaw_giro);
                if (res == GIRO_LISTO) {
                    evasion_giro_terminado(&ev, &ultimo_tof, ahora_tof);
                    est.fase_evasion = ev.fase;
                } else if (res != GIRO_EN_CURSO) {
                    navegacion_fallo(ALERTA_GIRO);
                }
            }
            break;
        case EV_AVANZAR:
            reiniciar_giro();
            rumbo_meta_deg = ev.rumbo_objetivo;
            if (!ultimo_tof.permiso) {
                traccion_detener();
            } else {
                const float v = (ultimo_tof.estado == TOF_SIN_RETORNO)
                              ? fminf(VEL_EVASION_PASO_RPM, VEL_SIN_RETORNO_RPM) : VEL_EVASION_PASO_RPM;
                comandar_recto(v);
            }
            break;
        default:
            reiniciar_giro();
            traccion_detener();
            break;
    }
}

/** ---- Rebote: avanza sin parar; ante un obstaculo retrocede un poco y gira al azar ---- */
typedef enum {
    RB_AVANCE = 0,
    RB_DUDA,        /* lectura invalida suelta: quieto esperando una lectura buena */
    RB_RETROCESO,
    RB_GIRO,
    RB_ESPERA
} rebote_fase_t;

static rebote_fase_t rb_fase = RB_AVANCE;
static uint32_t rb_giros_seguidos = 0u; /**< giros sin haber avanzado REBOTE_REARME_MM */
static uint32_t rb_escapes = 0u;        /**< escapes sin haber avanzado REBOTE_REARME_MM */
static uint32_t rb_espera_ms = 0u;      /**< tiempo en la fase actual (duda, retroceso o espera) */
static float    rb_avance_mm = 0.0f;    /**< avance desde el ultimo giro */
static float    rb_retro_meta_mm = 0.0f;
static float    rb_retro_mm = 0.0f;
static float    rb_giro_deg = 0.0f;     /**< giro pendiente tras el retroceso (+ izquierda) */
static float    rb_sentido = 1.0f;      /**< +1 izquierda, -1 derecha */
static uint32_t rb_semilla = 12345u;

/** Los dos lados bloqueados: media vuelta por el mismo carril; si se repite, sigue en rebote. */
static void zigzag_bloqueado(void) {
    traccion_detener();
    reiniciar_giro();
    ev.fase = EV_INACTIVA;
    est.fase_evasion = EV_INACTIVA;
    est.modo = MODO_LIMPIEZA;
    if (++zz_bloqueos < ZZ_BLOQUEOS_A_REBOTE) {
        zz_rumbo_carril_deg += 180.0f;
        zz_sentido_giro = -zz_sentido_giro;     /* sigue avanzando hacia el mismo lado del cuarto */
        zz_lado_fijado = false;
        zz_fase = ZZ_ALINEAR;
        tramo_recorrido_mm = 0.0f;
        rumbo_meta_deg = zz_rumbo_carril_deg;
        return;
    }
    zz_bloqueos = 0u;
    rutina = RUTINA_REBOTE;                     /* sin carril libre: limpia rebotando */
    rb_fase = RB_AVANCE;
    rb_giros_seguidos = 0u;
    rb_escapes = 0u;
    rb_espera_ms = 0u;
    rb_avance_mm = 0.0f;
    rumbo_meta_deg = est.yaw_deg;
}

/** Numero pseudoaleatorio en [0, 1) (generador congruencial). */
static float azar(void) {
    rb_semilla = rb_semilla * 1664525u + 1013904223u;
    return (float)(rb_semilla >> 8) / 16777216.0f;
}

/** Obstaculo o bloqueo de giro: elige otro giro (azar, reintento o escape) y retrocede antes de girar.
 * Ante obstaculo ToF normal no retrocede mas de lo avanzado; en escape o giro trabado retrocede REBOTE_RETROCESO_MM. */
static void rebote_obstaculo(bool por_giro_trabado) {
    traccion_detener();
    reiniciar_giro();
    bool es_escape = false;
    if (++rb_giros_seguidos > REBOTE_GIROS_ESCAPE) {
        if (++rb_escapes > REBOTE_MAX_ESCAPES) {
            navegacion_fallo(ALERTA_EVASION);   /* encerrado: los escapes no encontraron salida */
            return;
        }
        es_escape = true;
        rb_giros_seguidos = 0u;
        est.escapes++;
        rb_sentido = (azar() < 0.5f) ? 1.0f : -1.0f;
        rb_giro_deg = rb_sentido * (REBOTE_ESCAPE_GIRO_DEG + (2.0f * azar() - 1.0f) * REBOTE_ESCAPE_AZAR_DEG);
    } else if (rb_giros_seguidos == 1u) {
        rb_semilla ^= (uint32_t)ahora_tof;      /* el instante del obstaculo cambia la secuencia */
        rb_sentido = (azar() < 0.5f) ? 1.0f : -1.0f;
        rb_giro_deg = rb_sentido * (REBOTE_GIRO_MIN_DEG + azar() * (REBOTE_GIRO_MAX_DEG - REBOTE_GIRO_MIN_DEG));
    } else {
        if (por_giro_trabado) {
            rb_sentido = -rb_sentido;           /* trabado hacia ese lado: intenta girar al contrario */
        }
        rb_giro_deg = rb_sentido * REBOTE_GIRO_REINTENTO_DEG;   /* sigue bloqueado: un poco mas */
    }
    rb_retro_meta_mm = (por_giro_trabado || es_escape)
                       ? REBOTE_RETROCESO_MM
                       : fminf(REBOTE_RETROCESO_MM, rb_avance_mm);
    rb_retro_mm = 0.0f;
    rb_espera_ms = 0u;
    rb_avance_mm = 0.0f;
    rumbo_meta_deg = est.yaw_deg;               /* retrocede recto */
    rb_fase = RB_RETROCESO;
}

/** Sin permiso del ToF: obstaculo real gira; lectura invalida suelta solo espera. */
static void rebote_sin_permiso(void) {
    traccion_detener();
    reiniciar_giro();
    if (ultimo_tof.estado == TOF_OBSTACULO) {
        rebote_obstaculo(false);
    } else {
        rb_espera_ms = 0u;
        rb_fase = RB_DUDA;
    }
}

/** Un paso (50 ms) del rebote. Girar en el sitio no necesita permiso del ToF; avanzar si. */
static void ejecutar_rebote(float ds_paso, float d_yaw_giro) {
    switch (rb_fase) {
        case RB_DUDA:
            traccion_detener();
            rb_espera_ms += CONTROL_PERIODO_MS;
            if (ultimo_tof.permiso) {
                rb_fase = RB_AVANCE;
            } else if (ultimo_tof.estado == TOF_OBSTACULO || rb_espera_ms >= REBOTE_DUDA_MS) {
                rebote_obstaculo(false);        /* obstaculo real o lecturas malas seguidas */
            }
            break;

        case RB_RETROCESO:
            rb_espera_ms += CONTROL_PERIODO_MS;
            if (ds_paso < 0.0f) {
                rb_retro_mm -= ds_paso;
            }
            if (rb_retro_mm >= rb_retro_meta_mm || rb_espera_ms >= REBOTE_RETRO_MAX_MS) {
                traccion_detener();
                reiniciar_giro();
                rumbo_meta_deg = est.yaw_deg + rb_giro_deg;
                rb_fase = RB_GIRO;
            } else {
                comandar_recto(-VEL_RETROCESO_RPM);
            }
            break;

        case RB_GIRO: {
            const giro_resultado_t res = comandar_giro(d_yaw_giro);
            if (res == GIRO_LISTO) {
                rb_fase = RB_ESPERA;
                rb_espera_ms = 0u;
            } else if (res == GIRO_TRABADO) {
                rebote_obstaculo(true);         /* trabado: retrocede y gira de nuevo (cuenta para escape) */
            } else if (res == GIRO_OPUESTO) {
                navegacion_fallo(ALERTA_GIRO);
            }
            break;
        }

        case RB_ESPERA:
            traccion_detener();
            rb_espera_ms += CONTROL_PERIODO_MS;
            if (rb_espera_ms >= REBOTE_ASENTAR_MS) {
                if (!usar_tof || ultimo_tof.permiso) {
                    rb_fase = RB_AVANCE;
                } else {
                    rebote_sin_permiso();
                }
            }
            break;

        case RB_AVANCE:
            if (usar_tof && !ultimo_tof.permiso) {
                rebote_sin_permiso();
                break;
            }
            rb_avance_mm += fmaxf(ds_paso, 0.0f);
            if (rb_avance_mm >= REBOTE_REARME_MM) {
                rb_giros_seguidos = 0u;         /* ya salio: el proximo obstaculo es un giro nuevo */
                rb_escapes = 0u;
            }
            comandar_recto(vel_avance());
            break;
    }
}

/** Resuelve la espera del ToF ante un obstaculo, sin apagar el ToF. */
static void espera_tof_como_obstaculo(void) {
    if (rutina == RUTINA_ZIGZAG) {
        comenzar_evasion();
    } else {
        navegacion_detener();                   /* recta u otra rutina: detener sin apagar el ToF */
    }
}

void navegacion_supervisar_tof(const navegacion_tof_t *t, uint64_t ahora_us) {
    if (!usar_tof || !t) {
        return;
    }
    ultimo_tof = *t;
    ahora_tof = ahora_us;
    est.estado_tof = t->estado;
    est.distancia_mm = t->mm;
    est.tof_valida = t->valida;
    est.permiso_tof = t->permiso;
    if (est.modo == MODO_SEGURIDAD || est.modo == MODO_DEPOSITO_LLENO) {
        traccion_detener();                     /* inclinarlo para vaciarlo no borra la pausa */
        return;
    }
    if (imu_hay_vuelco()) {
        navegacion_fallo(ALERTA_VUELCO);
        return;
    }
    if (traccion_hay_atasco()) {
        atender_atasco();
        return;
    }
    if (traccion_signo_incorrecto()) {
        navegacion_fallo(ALERTA_ENCODER);
        return;
    }
    if (t->estado == TOF_FALLO) {
        desactivar_tof();
        return;
    }
    if (est.modo == MODO_ESPERA_TOF) {
        traccion_detener();
        if (inicio_espera == 0u) {
            inicio_espera = ahora_us;
        }
        if (t->permiso) {
            est.modo = MODO_LIMPIEZA;
        } else if (ahora_us - inicio_espera >= TOF_ESPERA_MAX_US) {
            if (t->estado == TOF_OBSTACULO) {
                espera_tof_como_obstaculo();
            } else {
                pausar();                       /* sin lecturas validas: pausa con aviso y C reintenta */
                if (!imu_sin_datos) {
                    est.alerta = ALERTA_TOF;
                }
            }
        } else if (rutina != RUTINA_RECTA
                   && t->estado == TOF_OBSTACULO && t->valida && t->edad_ms < 100u) {
            espera_tof_como_obstaculo();
        }
        return;
    }
    if (rutina == RUTINA_REBOTE) {
        if (est.modo == MODO_LIMPIEZA && rb_fase == RB_AVANCE && !t->permiso) {
            rebote_sin_permiso();               /* frena ya, sin esperar el paso de 50 ms */
        }
        return;
    }
    if (est.modo == MODO_EVASION) {
        if (t->valida && t->edad_ms < 100u && t->mm < EVASION_MIN_GIRO_MM) {
            iniciar_retirada(true, (unsigned)(BORDE_IZQ | BORDE_DER));  /* a menos de 4 cm: como choque de frente */
            return;
        }
        atender_evasion(0.0f, false, 0.0f);
        return;
    }
    if (est.modo != MODO_LIMPIEZA || t->permiso) {
        return;
    }
    if (rutina == RUTINA_ZIGZAG && zz_fase == ZZ_ALINEAR) {
        return;                                 /* girar en el sitio no necesita permiso del ToF */
    }
    traccion_detener();
    if (rutina == RUTINA_RECTA) {
        if (t->estado == TOF_OBSTACULO && t->valida && t->edad_ms < 100u) {
            /* Recta de aceptacion: ante obstaculo real detiene, no evade. */
            navegacion_detener();
        } else {
            reiniciar_giro();
            est.modo = MODO_ESPERA_TOF;
            inicio_espera = ahora_us;
        }
        return;
    }
    if (rutina != RUTINA_ZIGZAG) {
        navegacion_fallo(ALERTA_TOF);
        return;
    }
    if (t->estado == TOF_OBSTACULO && t->valida && t->edad_ms < 100u) {
        comenzar_evasion();
    } else {
        reiniciar_giro();
        est.modo = MODO_ESPERA_TOF;
        inicio_espera = ahora_us;
    }
}

/** ---- Retirada ante un vacio (sensores anticaida) o un choque (parachoques) ---- */
typedef enum {
    BD_RETROCESO = 0,
    BD_GIRO
} borde_fase_t;

static borde_fase_t bd_fase = BD_RETROCESO;
static float    bd_retro_mm = 0.0f;     /**< distancia retrocedida en la evasion actual */
static bool     bd_choque = false;      /**< true: la retirada viene del parachoques */
static unsigned bd_lado = 0u;           /**< bits de borde_lado_t: lados del vacio o del contacto */
static float    bd_rumbo_plan = 0.0f;   /**< rumbo de la rutina al detectar el vacio */
static uint32_t bd_tiempo_ms = 0u;      /**< duracion de la evasion actual */
static uint32_t bd_seguidas = 0u;       /**< evasiones sin avanzar BORDE_REARME_MM entre ellas */
static bool     bd_por_atasco = false;  /**< la retirada en curso la pidio un atasco */
static float    bd_avance_mm = 0.0f;    /**< avance acumulado desde la ultima evasion */
static evasion_fase_t bd_fase_ev = EV_INACTIVA; /**< fase del cambio de carril que interrumpio la retirada */

static void reiniciar_borde(void) {
    bd_fase = BD_RETROCESO;
    bd_retro_mm = 0.0f;
    bd_choque = false;
    bd_lado = 0u;
    bd_rumbo_plan = 0.0f;
    bd_tiempo_ms = 0u;
    bd_seguidas = 0u;
    bd_avance_mm = 0.0f;
    bd_fase_ev = EV_INACTIVA;
}

static bool en_retirada(void) {
    return est.modo == MODO_BORDE || est.modo == MODO_CHOQUE;
}

/** Frena de inmediato, mantiene el rumbo actual y retrocede; el giro se decide al terminar. */
static void iniciar_retirada(bool choque, unsigned lado) {
    traccion_detener();
    reiniciar_giro();
    (void)borde_consumir_evento();              /* descarta vacio pendiente viejo; el actual lo vigila ejecutar_retirada */
    if (++bd_seguidas > BORDE_MAX_EVASIONES) {
        navegacion_fallo(bd_por_atasco ? ALERTA_ATASCO : (choque ? ALERTA_CHOQUE : ALERTA_BORDE));
        return;
    }
    if (!en_retirada()) {
        bd_rumbo_plan = rumbo_meta_deg;         /* rumbo de la rutina antes de la retirada */
        bd_fase_ev = (est.modo == MODO_EVASION) ? ev.fase : EV_INACTIVA;
    }
    bd_fase = BD_RETROCESO;
    bd_retro_mm = 0.0f;
    bd_tiempo_ms = 0u;
    bd_avance_mm = 0.0f;
    bd_choque = choque;
    bd_lado = lado;
    ev.fase = EV_INACTIVA;                      /* el vacio o el choque mandan sobre la evasion del ToF */
    rb_fase = RB_AVANCE;                        /* en rebote, tras el giro sigue avanzando */
    rb_avance_mm = 0.0f;                        /* lo ya avanzado se gasto en esta retirada */
    est.fase_evasion = EV_INACTIVA;
    rumbo_meta_deg = est.yaw_deg;               /* retrocede en linea recta, sin girar */
    est.modo = choque ? MODO_CHOQUE : MODO_BORDE;
    comandar_recto(-VEL_RETROCESO_RPM);
}

/** Atasco (RF-06): para de inmediato; andando en una rutina, retrocede y gira para zafarse
 * como ante un choque de frente; tras BORDE_MAX_EVASIONES seguidas sin avanzar, seguridad. */
static void atender_atasco(void) {
    traccion_detener();
    succion_atender(false);
    if (rutina == RUTINA_NINGUNA || !navegacion_andando(est.modo)) {
        navegacion_fallo(ALERTA_ATASCO);
        return;
    }
    traccion_limpiar_atasco();
    bd_por_atasco = true;
    iniciar_retirada(true, (unsigned)BORDE_IZQ | (unsigned)BORDE_DER);
    bd_por_atasco = false;
}

/** Giro tras la retirada: se aleja del lado tocado (+ izquierda, - derecha). */
static float giro_retirada(void) {
    if (bd_lado == BORDE_IZQ) {
        return bd_choque ? -PARACHOQUES_GIRO_DEG : -BORDE_GIRO_DEG;
    }
    if (bd_lado == BORDE_DER) {
        return bd_choque ? PARACHOQUES_GIRO_DEG : BORDE_GIRO_DEG;
    }
    /* los dos lados: de frente */
    if (bd_choque) {
        rb_semilla ^= (uint32_t)ahora_tof ^ tiempo_operacion_ms;
        return (azar() < 0.5f) ? PARACHOQUES_GIRO_DEG : -PARACHOQUES_GIRO_DEG;
    }
    return BORDE_GIRO_AMBOS_DEG;
}

/** En zigzag el vacio hace de pared: termina el carril y el patron sigue su curso. */
static void reanudar_zigzag_tras_vacio(void) {
    reiniciar_giro();
    est.modo = MODO_LIMPIEZA;
    if (usar_tof) {
        /* choque o vacio yendo de lado: ese lado cuenta como bloqueado */
        if (bd_fase_ev == EV_GIRO_LATERAL || bd_fase_ev == EV_VERIFICAR_LATERAL || bd_fase_ev == EV_PASO) {
            if (ev.alternativo) {
                zigzag_bloqueado();             /* lado bloqueado sin otro lado que probar */
                return;
            }
            evasion_iniciar(&ev, zz_rumbo_carril_deg, -ev.sentido, false, ahora_tof);  /* lado opuesto */
        } else if (bd_fase_ev == EV_FRENO_RETORNO || bd_fase_ev == EV_GIRO_RETORNO
                   || bd_fase_ev == EV_VERIFICAR_RETORNO) {
            evasion_reanudar_retorno(&ev, zz_rumbo_carril_deg, ev.sentido, ahora_tof);  /* sin otro paso */
        } else {
            comenzar_evasion();                 /* mismo cambio de carril que ante un obstaculo */
            return;
        }
        rumbo_meta_deg = ev.rumbo_objetivo;
        est.fase_evasion = ev.fase;
        est.modo = MODO_EVASION;
        return;
    }
    if (zz_fase == ZZ_CARRIL || zz_fase == ZZ_ALINEAR) {
        tramo_recorrido_mm = 0.0f;
        rumbo_meta_deg = zz_rumbo_carril_deg + 90.0f * (float)zz_sentido_giro;
        zz_fase = ZZ_GIRO_1;
    } else if (zz_fase == ZZ_PASO) {
        tramo_recorrido_mm = 0.0f;
        rumbo_meta_deg = zz_rumbo_carril_deg + 180.0f * (float)zz_sentido_giro;
        zz_fase = ZZ_GIRO_2;
    } else {
        rumbo_meta_deg = bd_rumbo_plan;         /* en un giro se repite el mismo giro, ya alejado del borde */
    }
}

/** Un paso (50 ms) de la retirada: retroceder hasta ver piso y luego girar alejandose. */
static void ejecutar_retirada(float ds_paso, float d_yaw_giro) {
    bd_tiempo_ms += CONTROL_PERIODO_MS;
    if (bd_tiempo_ms >= BORDE_EVASION_TIMEOUT_MS) {
        navegacion_fallo(bd_choque ? ALERTA_CHOQUE : ALERTA_BORDE);
        return;
    }
    const float retro_min = bd_choque ? PARACHOQUES_RETROCESO_MM : BORDE_RETROCESO_MM;
    const borde_lado_t vacio = borde_lado_actual();

    if (bd_fase == BD_RETROCESO) {
        if (ds_paso < 0.0f) {
            bd_retro_mm -= ds_paso;             /* solo cuenta el movimiento hacia atras */
        }
        if (vacio != BORDE_NINGUNO && bd_retro_mm >= BORDE_RETROCESO_MAX_MM) {
            navegacion_fallo(ALERTA_BORDE);     /* robot levantado o sensor defectuoso */
        } else if (vacio == BORDE_NINGUNO && bd_retro_mm >= retro_min) {
            traccion_detener();
            if (rutina == RUTINA_ZIGZAG) {
                reanudar_zigzag_tras_vacio();
            } else {
                reiniciar_giro();
                rumbo_meta_deg = est.yaw_deg + giro_retirada();
                bd_fase = BD_GIRO;
            }
        } else {
            comandar_recto(-VEL_RETROCESO_RPM);
        }
        return;
    }

    /* BD_GIRO: si el giro lleva un sensor sobre el vacio, vuelve a retroceder. */
    if (vacio != BORDE_NINGUNO) {
        iniciar_retirada(false, (unsigned)vacio);
        return;
    }
    const giro_resultado_t res = comandar_giro(d_yaw_giro);
    if (res == GIRO_LISTO) {
        est.modo = MODO_LIMPIEZA;               /* la rutina sigue con el nuevo rumbo */
    } else if (res != GIRO_EN_CURSO) {
        navegacion_fallo(ALERTA_GIRO);
    }
}

/** Reaccion inmediata a un vacio: no espera al paso de control de 50 ms. */
void navegacion_atender_borde(void) {
    const borde_lado_t lado = borde_consumir_evento();
    if (en_retirada() && bd_fase == BD_RETROCESO) {
        if (!bd_choque) {
            bd_lado |= (unsigned)lado;          /* el otro sensor llego tarde: borde de frente */
        }
        return;                                 /* ya va hacia atras; ejecutar_retirada vigila el vacio actual */
    }
    if (est.modo != MODO_LIMPIEZA && est.modo != MODO_EVASION && est.modo != MODO_ESPERA_TOF
        && !en_retirada()) {
        return;                                 /* quieto o en seguridad: evento ya descartado */
    }
    if (lado != BORDE_NINGUNO) {
        iniciar_retirada(false, (unsigned)lado);
    }
}

/** Reaccion inmediata a un contacto del parachoques (izq/der: pulsaciones nuevas de este tick). */
void navegacion_atender_parachoques(bool izq, bool der) {
    const unsigned lado = (izq ? (unsigned)BORDE_IZQ : 0u) | (der ? (unsigned)BORDE_DER : 0u);
    if (lado == 0u) {
        return;
    }
    if (en_retirada() && bd_fase == BD_RETROCESO) {
        if (bd_choque) {
            bd_lado |= lado;                    /* el otro lado llego tarde: choque de frente */
        }
        return;                                 /* ya va hacia atras */
    }
    if (est.modo == MODO_LIMPIEZA || est.modo == MODO_EVASION || est.modo == MODO_ESPERA_TOF
        || en_retirada()) {
        iniciar_retirada(true, lado);           /* en un giro de retirada: vuelve a empezar */
    }
}

static void ejecutar_zigzag(float ds_paso, float d_yaw_giro) {
    if (zz_fase == ZZ_ALINEAR) {
        rumbo_meta_deg = zz_rumbo_carril_deg;
        const giro_resultado_t res = comandar_giro(d_yaw_giro);
        if (res == GIRO_LISTO) {
            tramo_recorrido_mm = 0.0f;
            zz_fase = ZZ_CARRIL;
        } else if (res != GIRO_EN_CURSO) {
            navegacion_fallo(ALERTA_GIRO);
        }
        return;
    }
    if (usar_tof) {
        if (!ultimo_tof.permiso) {
            traccion_detener();
            return;
        }
        rumbo_meta_deg = zz_rumbo_carril_deg;
        tramo_recorrido_mm += fmaxf(ds_paso, 0.0f);
        if (tramo_recorrido_mm >= CARRIL_TOPE_TOF_MM) {
            comenzar_evasion();
        } else {
            comandar_recto(vel_avance());
        }
        return;
    }
    switch (zz_fase) {
        case ZZ_CARRIL:
            rumbo_meta_deg = zz_rumbo_carril_deg;
            tramo_recorrido_mm += fabsf(ds_paso);
            if (tramo_recorrido_mm >= CARRIL_LARGO_MM) {
                reiniciar_giro();
                tramo_recorrido_mm = 0.0f;
                rumbo_meta_deg = zz_rumbo_carril_deg + 90.0f * (float)zz_sentido_giro;
                zz_fase = ZZ_GIRO_1;
            } else {
                comandar_recto(vel_avance_rpm);
            }
            break;

        case ZZ_GIRO_1: {
            const giro_resultado_t res = comandar_giro(d_yaw_giro);
            if (res == GIRO_LISTO) {
                tramo_recorrido_mm = 0.0f;
                zz_fase = ZZ_PASO;
            } else if (res != GIRO_EN_CURSO) {
                navegacion_fallo(ALERTA_GIRO);
            }
            break;
        }

        case ZZ_PASO:
            tramo_recorrido_mm += fabsf(ds_paso);
            if (tramo_recorrido_mm >= CARRIL_PASO_MM) {
                reiniciar_giro();
                tramo_recorrido_mm = 0.0f;
                rumbo_meta_deg = zz_rumbo_carril_deg + 180.0f * (float)zz_sentido_giro;
                zz_fase = ZZ_GIRO_2;
            } else {
                comandar_recto(vel_avance_rpm);
            }
            break;

        case ZZ_GIRO_2: {
            const giro_resultado_t res = comandar_giro(d_yaw_giro);
            if (res == GIRO_LISTO) {
                zz_rumbo_carril_deg = rumbo_meta_deg;
                tramo_recorrido_mm = 0.0f;
                zz_sentido_giro = -zz_sentido_giro;
                zz_lado_fijado = true;
                zz_fase = ZZ_CARRIL;
            } else if (res != GIRO_EN_CURSO) {
                navegacion_fallo(ALERTA_GIRO);
            }
            break;
        }

        default:
            zz_fase = ZZ_CARRIL;
            break;
    }
}

void navegacion_iniciar(void) {
    memset(&est, 0, sizeof(est));
    memset(&ev, 0, sizeof(ev));
    usar_tof = false;
    reiniciar_borde();
    reiniciar_giro();
    est.modo = MODO_CALIBRANDO;
    est.alerta = ALERTA_NINGUNA;
    est.kalman_p = 1.0f;
    yaw_anterior = 0.0f;
    tiempo_operacion_ms = 0u;
    rutina = RUTINA_NINGUNA;
    zz_rumbo_carril_deg = 0.0f;
    zz_lado_fijado = false;
    pausa_origen = PAUSA_NORMAL;
}

void navegacion_reiniciar_pose(void) {
    est.x_mm = 0.0f;
    est.y_mm = 0.0f;
    est.yaw_deg = 0.0f;
    est.kalman_p = 1.0f;
    yaw_anterior = 0.0f;
    (void)imu_tomar_delta_yaw(NULL);
}

/** Arranca la rutina en limpieza si el ToF da permiso, o en espera si falta permiso temporal. */
static void entrar_modo_rutina(void) {
    if (est.alerta == ALERTA_RECORRIDO_TERMINADO || est.alerta == ALERTA_TOF) {
        est.alerta = usar_tof ? ALERTA_NINGUNA : ALERTA_TOF;    /* si el ToF falla, desactivar_tof la pone */
    }
    if (usar_tof && ultimo_tof.estado == TOF_FALLO) {
        desactivar_tof();
    }
    const bool en_giro_local = (rutina == RUTINA_ZIGZAG && zz_fase == ZZ_ALINEAR);
    if (usar_tof && !ultimo_tof.permiso && rutina != RUTINA_REBOTE && !en_giro_local) {
        est.modo = MODO_ESPERA_TOF;
        inicio_espera = 0u;
    } else {
        est.modo = MODO_LIMPIEZA;
    }
}

void navegacion_iniciar_recta(float distancia_mm) {
    if (est.modo != MODO_REPOSO || imu_sin_datos) {
        return;
    }
    navegacion_reiniciar_pose();
    reiniciar_borde();
    reiniciar_giro();
    rutina = RUTINA_RECTA;
    rutina_pausada = RUTINA_NINGUNA;
    pausa_origen = PAUSA_NORMAL;
    est.pausada = false;
    tramo_meta_mm = distancia_mm;
    tramo_recorrido_mm = 0.0f;
    rumbo_meta_deg = 0.0f;
    entrar_modo_rutina();
}

void navegacion_iniciar_zigzag(void) {
    if (est.modo != MODO_REPOSO || imu_sin_datos) {
        return;
    }
    navegacion_reiniciar_pose();
    reiniciar_borde();
    reiniciar_giro();
    rutina = RUTINA_ZIGZAG;
    rutina_pausada = RUTINA_NINGUNA;
    pausa_origen = PAUSA_NORMAL;
    est.pausada = false;
    zz_fase = ZZ_CARRIL;
    ev.fase = EV_INACTIVA;
    est.fase_evasion = EV_INACTIVA;
    zz_sentido_giro = 1;
    zz_rumbo_carril_deg = 0.0f;
    zz_lado_fijado = false;
    zz_bloqueos = 0u;
    tramo_recorrido_mm = 0.0f;
    rumbo_meta_deg = 0.0f;
    entrar_modo_rutina();
}

void navegacion_inhibir_arranque(void) {
    arranque_inhibido = true;
}

void navegacion_iniciar_rebote(void) {
    if (est.modo != MODO_REPOSO || imu_sin_datos) {
        return;                                 /* si arranca bloqueado, el primer paso es girar */
    }
    navegacion_reiniciar_pose();
    reiniciar_borde();
    reiniciar_giro();
    rutina = RUTINA_REBOTE;
    rutina_pausada = RUTINA_NINGUNA;
    pausa_origen = PAUSA_NORMAL;
    est.pausada = false;
    rb_fase = RB_AVANCE;
    rb_giros_seguidos = 0u;
    rb_escapes = 0u;
    rb_avance_mm = 0.0f;
    rumbo_meta_deg = 0.0f;
    entrar_modo_rutina();
}

/** Orden D: detiene y guarda la rutina en curso (y si estaba evadiendo o retirandose) para C. */
static void pausar(void) {
    const rutina_t en_curso = rutina;
    const modo_t modo_prev = est.modo;
    const evasion_t ev_prev = ev;
    navegacion_detener();
    if (est.modo == MODO_REPOSO && en_curso != RUTINA_NINGUNA) {
        rutina_pausada = en_curso;
        est.pausada = true;
        if (en_curso == RUTINA_ZIGZAG && modo_prev == MODO_EVASION) {
            pausa_ev_sentido = ev_prev.sentido;
            pausa_ev_alt = ev_prev.alternativo;
            if (ev_prev.fase == EV_FRENO_RETORNO || ev_prev.fase == EV_GIRO_RETORNO
                || ev_prev.fase == EV_VERIFICAR_RETORNO) {
                pausa_origen = PAUSA_EV_RETORNO;
                pausa_ev_recorrido = 0.0f;
            } else {
                pausa_origen = PAUSA_EV_LATERAL;
                pausa_ev_recorrido = (ev_prev.fase == EV_PASO) ? ev_prev.recorrido : 0.0f;
            }
        } else if (modo_prev == MODO_BORDE || modo_prev == MODO_CHOQUE) {
            pausa_origen = PAUSA_RETIRADA;
        } else {
            pausa_origen = PAUSA_NORMAL;
        }
    }
}

/** Giro o retroceso en curso que se deja terminar con los encoders si falta la IMU. */
static bool en_maniobra(void) {
    if (en_retirada()) {
        return true;                            /* retroceso y giro tras un borde o un choque */
    }
    if (est.modo == MODO_EVASION) {
        return ev.fase == EV_GIRO_LATERAL || ev.fase == EV_GIRO_RETORNO;
    }
    if (est.modo != MODO_LIMPIEZA) {
        return false;
    }
    if (rutina == RUTINA_REBOTE) {
        return rb_fase == RB_RETROCESO || rb_fase == RB_GIRO;
    }
    return rutina == RUTINA_ZIGZAG
           && (zz_fase == ZZ_ALINEAR || zz_fase == ZZ_GIRO_1 || zz_fase == ZZ_GIRO_2);
}

/** Alerta tras IMU_SIN_DATOS_MS sin IMU sana andando; se quita tras IMU_VUELVE_MS sana. */
static void vigilar_imu(bool sana) {
    if (sana) {
        imu_pasos_sin_datos = 0u;
        if (imu_sin_datos && ++imu_pasos_sana >= IMU_VUELVE_MS / CONTROL_PERIODO_MS) {
            imu_sin_datos = false;              /* volvio: si ya pauso, C continua */
            pausa_por_imu = false;              /* si aun no pausaba, sigue limpiando */
            if (est.alerta == ALERTA_IMU) {
                est.alerta = usar_tof ? ALERTA_NINGUNA : ALERTA_TOF;   /* sin ToF el aviso sigue */
            }
        }
    } else {
        imu_pasos_sana = 0u;
        if (!navegacion_andando(est.modo)) {
            imu_pasos_sin_datos = 0u;           /* solo cuenta andando */
        } else if (!imu_sin_datos && ++imu_pasos_sin_datos >= IMU_SIN_DATOS_MS / CONTROL_PERIODO_MS) {
            imu_sin_datos = true;
            est.alerta = ALERTA_IMU;            /* sigue andando con el rumbo de los encoders */
        }
    }
    if (!navegacion_andando(est.modo)) {
        pausa_por_imu = false;                  /* ya quieto (D, R, deposito o seguridad) */
    } else if (pausa_por_imu) {
        pausa_espera_ms += CONTROL_PERIODO_MS;
        if (!en_maniobra() || pausa_espera_ms >= IMU_ESPERA_MANIOBRA_MS) {
            pausa_por_imu = false;
            pausar();                           /* en recta para ya; si giraba, al terminar */
        }
    }
}

void navegacion_continuar(void) {
    if (est.modo != MODO_REPOSO || rutina_pausada == RUTINA_NINGUNA || imu_sin_datos) {
        return;
    }
    reiniciar_borde();
    reiniciar_giro();                   /* un giro retomado empieza su plazo de progreso de nuevo */
    rutina = rutina_pausada;
    rutina_pausada = RUTINA_NINGUNA;
    est.pausada = false;
    const pausa_origen_t origen = pausa_origen;
    pausa_origen = PAUSA_NORMAL;

    if (rutina == RUTINA_ZIGZAG && (origen == PAUSA_EV_LATERAL || origen == PAUSA_EV_RETORNO)) {
        tramo_recorrido_mm = 0.0f;      /* nunca arrastra el tramo del carril anterior */
        if (usar_tof && ultimo_tof.estado == TOF_FALLO) {
            desactivar_tof();
        }
        if (usar_tof) {
            if (origen == PAUSA_EV_RETORNO) {
                evasion_reanudar_retorno(&ev, zz_rumbo_carril_deg, pausa_ev_sentido, ahora_tof);
            } else {
                evasion_reanudar_lateral(&ev, zz_rumbo_carril_deg, pausa_ev_sentido,
                                         pausa_ev_alt, pausa_ev_recorrido, ahora_tof);
            }
            rumbo_meta_deg = ev.rumbo_objetivo;
            est.fase_evasion = ev.fase;
            est.modo = MODO_EVASION;
            return;
        }
        if (origen == PAUSA_EV_RETORNO) {
            zz_rumbo_carril_deg += 180.0f * (float)pausa_ev_sentido;
            zz_sentido_giro = -pausa_ev_sentido;
            zz_lado_fijado = true;
        }
        rumbo_meta_deg = zz_rumbo_carril_deg;
        zz_fase = ZZ_ALINEAR;
        entrar_modo_rutina();
        return;
    }

    if (origen == PAUSA_RETIRADA) {
        if (rutina == RUTINA_ZIGZAG) {
            tramo_recorrido_mm = 0.0f;
            rumbo_meta_deg = zz_rumbo_carril_deg;
            zz_fase = ZZ_ALINEAR;       /* alinea en el sitio al carril antes de avanzar */
        } else {
            rumbo_meta_deg = est.yaw_deg;
        }
    } else if (rutina == RUTINA_ZIGZAG && zz_fase == ZZ_CARRIL) {
        rumbo_meta_deg = zz_rumbo_carril_deg;
        if (fabsf(zz_rumbo_carril_deg - est.yaw_deg) > GIRO_ZONA_LENTA_DEG) {
            zz_fase = ZZ_ALINEAR;
        }
    }
    entrar_modo_rutina();
}

void navegacion_ejecutar_orden(char orden) {
    printf("Orden remota: %c\n", orden);
    if (imu_sin_datos && (orden == 'B' || orden == 'Z' || orden == 'L' || orden == 'C')) {
        return;                                 /* sin IMU no hay deteccion de vuelco: no arranca */
    }
    switch (orden) {
        case 'B': navegacion_iniciar_rebote(); break;
        case 'Z': navegacion_iniciar_zigzag(); break;
        case 'L': navegacion_iniciar_recta(PA01_DISTANCIA_MM); break;
        case 'D': pausar(); break;
        case 'C': navegacion_continuar(); break;
        case 'R': navegacion_restablecer(); break;
        case 'V': succion_permitir(true); break;
        case 'A': succion_permitir(false); break;
        default: break;
    }
}

void navegacion_fijar_velocidad(float rpm) {
    const float max_rpm = usar_tof ? VEL_AVANCE_MAX_TOF_RPM : VEL_AVANCE_MAX_RPM;
    vel_avance_rpm = limitar(rpm, VEL_AVANCE_MIN_RPM, max_rpm);
    printf("Velocidad de avance: %.0f RPM\n", vel_avance_rpm);
}

float navegacion_velocidad(void) {
    return vel_avance_rpm;
}

void navegacion_detener(void) {
    traccion_detener();
    rutina = RUTINA_NINGUNA;
    reiniciar_borde();
    reiniciar_giro();
    if (est.modo == MODO_LIMPIEZA || est.modo == MODO_EVASION || est.modo == MODO_ESPERA_TOF ||
        en_retirada()) {
        est.modo = MODO_REPOSO;
        ev.fase = EV_INACTIVA;
        est.fase_evasion = EV_INACTIVA;
    }
}

/** R en reposo no borra la pausa (R repetida no cambia nada). Si la causa de la falla sigue
 * (inclinado, rueda trabada), la supervision la vuelve a detectar. */
void navegacion_restablecer(void) {
    traccion_detener();
    reiniciar_giro();
    imu_limpiar_vuelco();
    traccion_limpiar_atasco();
    tiempo_operacion_ms = 0u;
    est.tiempo_operacion_s = 0u;
    if (imu_sin_datos) {
        est.alerta = ALERTA_IMU;                /* la de IMU sigue hasta que vuelva */
    } else {
        est.alerta = usar_tof ? ALERTA_NINGUNA : ALERTA_TOF;
    }
    pausa_por_imu = false;
    if (est.modo == MODO_DEPOSITO_LLENO) {
        est.modo = MODO_REPOSO;                 /* la rutina quedo en pausa al llenarse: C la retoma */
        return;
    }
    if (est.modo == MODO_REPOSO) {
        return;
    }
    rutina = RUTINA_NINGUNA;
    rutina_pausada = RUTINA_NINGUNA;
    pausa_origen = PAUSA_NORMAL;
    est.pausada = false;
    reiniciar_borde();
    ev.fase = EV_INACTIVA;
    est.fase_evasion = EV_INACTIVA;
    est.modo = imu_calibrada() ? MODO_REPOSO : MODO_CALIBRANDO;
}

void navegacion_atender(void) {
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    uint32_t frescas = 0u;
    const float d_yaw_imu = imu_tomar_delta_yaw(&frescas);
    const bool imu_sana = frescas >= IMU_MUESTRAS_MIN_PASO;   /* la salud sale solo de este conteo */
    const bool giro_imu_valido = imu_sana && imu_sana_previa; /* sano este paso y el anterior */
    imu_sana_previa = imu_sana;

    if (est.modo == MODO_SEGURIDAD || est.modo == MODO_DEPOSITO_LLENO) {
        traccion_detener();
        return;
    }
    if (!imu_calibrada()) {
        est.modo = MODO_CALIBRANDO;
        traccion_detener();
        return;
    }
    if (est.modo == MODO_CALIBRANDO) {
        navegacion_reiniciar_pose();
        est.modo = MODO_REPOSO;
        if (arranque_inhibido) {
            return;                             /* tras un reinicio por watchdog se queda quieto */
        }
#if MODO_ARRANQUE == ARRANQUE_RECTA_2M
        navegacion_iniciar_recta(PA01_DISTANCIA_MM);
#elif MODO_ARRANQUE == ARRANQUE_ZIGZAG
        navegacion_iniciar_zigzag();
#elif MODO_ARRANQUE == ARRANQUE_REBOTE
        navegacion_iniciar_rebote();
#endif
    }

    /* Protecciones prioritarias: vuelco (> 45 grados) y atasco (< 1 s, RF-06). */
    if (imu_hay_vuelco()) {
        navegacion_fallo(ALERTA_VUELCO);
        return;
    }
    if (tr.atasco) {
        atender_atasco();
        return;
    }
    if (tr.signo_incorrecto) {
        navegacion_fallo(ALERTA_ENCODER);       /* rueda girando al reves de la meta */
        return;
    }
    if (est.modo == MODO_SEGURIDAD || est.modo == MODO_DEPOSITO_LLENO) {
        traccion_detener();
        return;
    }

    const float yaw_previo = est.yaw_deg;
    actualizar_kalman_y_pose(tr.ds_a, tr.ds_b, d_yaw_imu, giro_imu_valido);
    const float d_yaw_giro = giro_imu_valido ? d_yaw_imu : (est.yaw_deg - yaw_previo);
    vigilar_imu(imu_sana);

    if (est.modo != MODO_LIMPIEZA && est.modo != MODO_EVASION && est.modo != MODO_ESPERA_TOF &&
        !en_retirada()) {
        return;
    }

    /* Aviso de deposito lleno por tiempo de operacion (Simplificacion #6). */
    tiempo_operacion_ms += CONTROL_PERIODO_MS;
    est.tiempo_operacion_s = tiempo_operacion_ms / 1000u;
    if (est.tiempo_operacion_s >= DEPOSITO_TIEMPO_MAX_S) {
        pausar();                               /* como la orden D: tras R, C sigue donde iba */
        est.modo = MODO_DEPOSITO_LLENO;
        est.alerta = ALERTA_DEPOSITO_LLENO;
        return;
    }

    const float ds_paso = 0.5f * (tr.ds_a + tr.ds_b);
    if (en_retirada()) {
        ejecutar_retirada(ds_paso, d_yaw_giro);
        return;
    }

    /* Tras avanzar lo suficiente, las evasiones de borde seguidas vuelven a contarse desde cero. */
    bd_avance_mm += fabsf(ds_paso);
    if (bd_avance_mm >= BORDE_REARME_MM) {
        bd_avance_mm = BORDE_REARME_MM;
        bd_seguidas = 0u;
    }
    if (est.modo == MODO_ESPERA_TOF) {
        traccion_detener();
        return;
    }
    if (est.modo == MODO_EVASION) {
        atender_evasion(ds_paso, true, d_yaw_giro);
        return;
    }
    if (rutina == RUTINA_REBOTE) {
        ejecutar_rebote(ds_paso, d_yaw_giro);
        return;
    }
    if (usar_tof && !ultimo_tof.permiso
        && !(rutina == RUTINA_ZIGZAG && zz_fase == ZZ_ALINEAR)) {
        traccion_detener();
        return;
    }
    if (rutina == RUTINA_RECTA) {
        tramo_recorrido_mm += fabsf(ds_paso);
        if (tramo_recorrido_mm >= tramo_meta_mm) {
            navegacion_detener();
        } else {
            comandar_recto(vel_avance());
        }
    } else if (rutina == RUTINA_ZIGZAG) {
        ejecutar_zigzag(ds_paso, d_yaw_giro);
    }
}

void navegacion_obtener_estado(navegacion_estado_t *out) {
    *out = est;
    out->rumbo_meta_deg = rumbo_meta_deg;
    out->rutina = (rutina != RUTINA_NINGUNA) ? rutina : rutina_pausada;
}

bool navegacion_andando(modo_t m) {
    return m == MODO_LIMPIEZA || m == MODO_EVASION || m == MODO_ESPERA_TOF ||
           m == MODO_BORDE || m == MODO_CHOQUE;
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
        case MODO_CHOQUE:         return "CHOQUE";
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
        case ALERTA_CHOQUE:         return "choques repetidos";
        case ALERTA_GIRO:           return "giro trabado";
        case ALERTA_ENCODER:        return "encoder invertido";
        case ALERTA_IMU:                 return "IMU sin datos";
        case ALERTA_RECORRIDO_TERMINADO: return "recorrido terminado";
        default:                         return "desconocida";
    }
}

const char *navegacion_nombre_rutina(rutina_t r) {
    switch (r) {
        case RUTINA_RECTA:  return "recta";
        case RUTINA_ZIGZAG: return "zigzag";
        case RUTINA_REBOTE: return "rebote";
        default:            return "ninguna";
    }
}
