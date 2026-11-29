/* Subsistema de navegacion: Kalman 1D en grados, odometria y modos basicos. */
#include "navegacion.h"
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

static void ejecutar_zigzag(float ds_paso) {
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
    if (est.modo != MODO_REPOSO) {
        return;
    }
    navegacion_reiniciar_pose();
    rutina = RUTINA_RECTA;
    tramo_meta_mm = distancia_mm;
    tramo_recorrido_mm = 0.0f;
    rumbo_meta_deg = 0.0f;
    est.modo = MODO_LIMPIEZA;
}

void navegacion_iniciar_zigzag(void) {
    if (est.modo != MODO_REPOSO) {
        return;
    }
    navegacion_reiniciar_pose();
    rutina = RUTINA_ZIGZAG;
    zz_fase = ZZ_CARRIL;
    zz_sentido_giro = 1;
    tramo_recorrido_mm = 0.0f;
    rumbo_meta_deg = 0.0f;
    est.modo = MODO_LIMPIEZA;
}

void navegacion_detener(void) {
    traccion_detener();
    rutina = RUTINA_NINGUNA;
    if (est.modo == MODO_LIMPIEZA) {
        est.modo = MODO_REPOSO;
    }
}

void navegacion_restablecer(void) {
    traccion_detener();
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

    if (est.modo != MODO_LIMPIEZA) {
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
    if (rutina == RUTINA_RECTA) {
        tramo_recorrido_mm += fabsf(ds_paso);
        if (tramo_recorrido_mm >= tramo_meta_mm) {
            navegacion_detener();
        } else {
            comandar_recto(VEL_LIMPIEZA_RPM);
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
        default:                  return "DESCONOCIDO";
    }
}

const char *navegacion_nombre_alerta(alerta_t a) {
    switch (a) {
        case ALERTA_NINGUNA:        return "ninguna";
        case ALERTA_DEPOSITO_LLENO: return "deposito lleno";
        case ALERTA_VUELCO:         return "vuelco";
        case ALERTA_ATASCO:         return "atasco";
        default:                    return "desconocida";
    }
}
