/* Subsistema IMU: MPU-6500 (WHO_AM_I = 0x70) en I2C1 por IRQ sin bit-banging. */
#include "imu.h"
#include "config.h"

#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"

/* Registros del MPU-6500 */
#define REG_SMPLRT_DIV      0x19u
#define REG_CONFIG          0x1Au
#define REG_GYRO_CONFIG     0x1Bu
#define REG_ACCEL_CONFIG    0x1Cu
#define REG_ACCEL_CONFIG2   0x1Du
#define REG_ACCEL_XOUT_H    0x3Bu
#define REG_PWR_MGMT_1      0x6Bu
#define REG_WHO_AM_I        0x75u

#define SENS_ACEL           16384.0f    /* LSB/g para +-2 g */
#define SENS_GIRO           65.5f       /* LSB/(grados/s) para +-500 grados/s */
#define N_BYTES             14u
#define IMU_REPETIDAS_MAX   3u          /* 3 lecturas iguales seguidas (>= 15 ms): sensor congelado */

volatile bool flag_imu_lista = false;

static bool ocupado = false;
static bool abortada = false;           /* la lectura en curso se aborto por trabada */
static bool hay_anterior = false;
static uint32_t t_pedido_us = 0u;
static uint32_t t_anterior_us = 0u;
static uint8_t b_anterior[N_BYTES];     /* ultima lectura distinta */
static uint32_t repetidas = 0u;         /* lecturas seguidas iguales a b_anterior */

static imu_estado_t est;
static float bias_gx = 0.0f, bias_gy = 0.0f;
static float delta_yaw_acum = 0.0f;
static uint32_t frescas_acum = 0u;      /* muestras integradas desde imu_tomar_delta_yaw */
static uint32_t cont_vuelco = 0u;

/* Acumuladores de calibracion en reposo */
static uint32_t calib_n = 0u;
static double calib_sg[3];
static double calib_sg2[3];
static double calib_sa[3];

static bool escribir_reg(uint8_t reg, uint8_t valor) {
    const uint8_t buf[2] = { reg, valor };
    return i2c_write_timeout_us(BUS_I2C, MPU_DIR, buf, 2, false, BUS_TIMEOUT_US) == 2;
}

static bool leer_reg(uint8_t reg, uint8_t *valor) {
    if (i2c_write_timeout_us(BUS_I2C, MPU_DIR, &reg, 1, true, BUS_TIMEOUT_US) != 1) {
        return false;
    }
    return i2c_read_timeout_us(BUS_I2C, MPU_DIR, valor, 1, false, BUS_TIMEOUT_US) == 1;
}

static int16_t unir_int16(uint8_t alto, uint8_t bajo) {
    return (int16_t)((alto << 8) | bajo);
}

static void angulos_de_acel(float ax, float ay, float az, float *roll, float *pitch) {
    *roll = atan2f(ay, az) * GRADOS_POR_RAD;
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * GRADOS_POR_RAD;
}

/* ISR de I2C1: limpia STOP_DET y TX_ABRT y levanta la bandera sin bucles. */
static void isr_i2c(void) {
    i2c_hw_t *hw = i2c_get_hw(BUS_I2C);
    (void)hw->clr_tx_abrt;
    (void)hw->clr_stop_det;
    flag_imu_lista = true;
}

static void reiniciar_acumuladores_calib(void) {
    calib_n = 0u;
    for (int i = 0; i < 3; i++) {
        calib_sg[i] = 0.0;
        calib_sg2[i] = 0.0;
        calib_sa[i] = 0.0;
    }
}

static void procesar_calibracion(float ax, float ay, float az, float gx, float gy, float gz) {
    const float g[3] = { gx, gy, gz };
    const float a[3] = { ax, ay, az };
    for (int i = 0; i < 3; i++) {
        calib_sg[i] += g[i];
        calib_sg2[i] += (double)g[i] * g[i];
        calib_sa[i] += a[i];
    }
    calib_n++;
    if (calib_n < IMU_CALIB_MUESTRAS) {
        return;
    }

    const double n = (double)calib_n;
    float media[3];
    for (int i = 0; i < 3; i++) {
        media[i] = (float)(calib_sg[i] / n);
        const double var = calib_sg2[i] / n - (double)media[i] * media[i];
        const float std = (var > 0.0) ? sqrtf((float)var) : 0.0f;
        if (std > IMU_CALIB_MAX_STD_DPS) {
            reiniciar_acumuladores_calib();     /* se movio: repetir calibracion */
            return;
        }
    }

    bias_gx = media[0];
    bias_gy = media[1];
    est.bias_gz = media[2];
    angulos_de_acel((float)(calib_sa[0] / n), (float)(calib_sa[1] / n),
                    (float)(calib_sa[2] / n), &est.roll, &est.pitch);
    delta_yaw_acum = 0.0f;
    frescas_acum = 0u;
    hay_anterior = false;
    cont_vuelco = 0u;
    est.vuelco = false;
    est.calibrada = true;
}

bool imu_iniciar(void) {
    irq_set_enabled(BUS_I2C_IRQ, false);
    i2c_init(BUS_I2C, BUS_I2C_HZ);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);

    i2c_hw_t *hw = i2c_get_hw(BUS_I2C);
    hw->enable = 0u;
    hw->tar = MPU_DIR;
    hw->enable = 1u;
    hw->intr_mask = I2C_IC_INTR_MASK_M_STOP_DET_BITS | I2C_IC_INTR_MASK_M_TX_ABRT_BITS;

    if (!escribir_reg(REG_PWR_MGMT_1, 0x80u)) {
        return false;
    }
    sleep_ms(100);
    if (!escribir_reg(REG_PWR_MGMT_1, 0x01u)) {
        return false;
    }
    sleep_ms(10);

    uint8_t id = 0u;
    if (!leer_reg(REG_WHO_AM_I, &id) || id != MPU_WHO_AM_I) {
        return false;
    }

    const uint8_t divisor = (uint8_t)(1000u / MPU_FRECUENCIA_HZ - 1u);
    const bool ok = escribir_reg(REG_CONFIG, 0x03u)          /* filtro pasa-bajos ~41 Hz */
                 && escribir_reg(REG_SMPLRT_DIV, divisor)    /* 200 Hz */
                 && escribir_reg(REG_GYRO_CONFIG, 0x08u)     /* +-500 grados/s */
                 && escribir_reg(REG_ACCEL_CONFIG, 0x00u)    /* +-2 g */
                 && escribir_reg(REG_ACCEL_CONFIG2, 0x03u);  /* filtro acelerometro MPU-6500 */
    if (!ok) {
        return false;
    }

    memset(&est, 0, sizeof(est));
    memset(b_anterior, 0, sizeof(b_anterior));
    repetidas = 0u;
    ocupado = false;
    abortada = false;
    hay_anterior = false;
    delta_yaw_acum = 0.0f;
    frescas_acum = 0u;
    cont_vuelco = 0u;
    flag_imu_lista = false;
    reiniciar_acumuladores_calib();

    (void)hw->clr_intr;
    irq_set_exclusive_handler(BUS_I2C_IRQ, isr_i2c);
    irq_set_priority(BUS_I2C_IRQ, PRIORIDAD_IRQ_I2C);
    irq_set_enabled(BUS_I2C_IRQ, true);
    return true;
}

/* Vacia la FIFO RX para que no se mezclen bytes de una lectura con los de otra. */
static void vaciar_rx(i2c_hw_t *hw) {
    while (hw->rxflr > 0u) {
        (void)hw->data_cmd;
    }
}

void imu_pedir_lectura(void) {
    i2c_hw_t *hw = i2c_get_hw(BUS_I2C);
    if (ocupado) {
        const uint32_t espera_us = time_us_32() - t_pedido_us;
        if (espera_us < IMU_LECTURA_MAX_US) {
            return;
        }
        if (!abortada) {
            /* Lectura trabada: el I2C manda STOP, vacia la FIFO TX y avisa con TX_ABRT (isr_i2c). */
            hw->enable = I2C_IC_ENABLE_ENABLE_BITS | I2C_IC_ENABLE_ABORT_BITS;
            abortada = true;
            return;
        }
        const bool abortando = (hw->enable & I2C_IC_ENABLE_ABORT_BITS) != 0u;
        if (espera_us < 2u * IMU_LECTURA_MAX_US || (abortando && espera_us < 4u * IMU_LECTURA_MAX_US)) {
            return;   /* el aborto sigue en curso */
        }
        if (abortando) {
            hw->enable = 0u;   /* ultimo recurso: apagar y prender el bloque vacia las FIFO (tar y mascara se conservan) */
            hw->enable = I2C_IC_ENABLE_ENABLE_BITS;
        }
        /* Sin interrupcion tras el aborto (o tras reiniciar el bloque): se libera a mano. */
        (void)hw->clr_tx_abrt;   /* la FIFO TX queda bloqueada hasta leerlo */
        vaciar_rx(hw);
        est.fallos++;
        ocupado = false;
        abortada = false;
        return;
    }
    if (hw->txflr != 0u || (hw->status & I2C_IC_STATUS_MST_ACTIVITY_BITS)) {
        return;   /* todavia hay una transferencia en el bus */
    }
    vaciar_rx(hw);
    ocupado = true;
    t_pedido_us = time_us_32();

    /* 15 comandos en la FIFO TX (capacidad 16): registro inicial + 14 lecturas. */
    hw->data_cmd = REG_ACCEL_XOUT_H;
    for (uint32_t i = 0u; i < N_BYTES; i++) {
        uint32_t cmd = I2C_IC_DATA_CMD_CMD_BITS;
        if (i == 0u) {
            cmd |= I2C_IC_DATA_CMD_RESTART_BITS;
        }
        if (i == N_BYTES - 1u) {
            cmd |= I2C_IC_DATA_CMD_STOP_BITS;
        }
        hw->data_cmd = cmd;
    }
}

bool imu_atender(void) {
    if (!ocupado) {
        return false;   /* STOP_DET posterior a un TX_ABRT ya atendido */
    }
    ocupado = false;

    /* Lectura fallida o abortada: no se integra, pero se conserva la referencia de tiempo
     * y la siguiente buena integra el hueco con su dt real (si es menor que IMU_DT_MAX_S). */
    i2c_hw_t *hw = i2c_get_hw(BUS_I2C);
    if (abortada || hw->rxflr != N_BYTES) {
        vaciar_rx(hw);
        abortada = false;
        est.fallos++;
        return false;
    }

    uint8_t b[N_BYTES];
    for (uint32_t i = 0u; i < N_BYTES; i++) {
        b[i] = (uint8_t)hw->data_cmd;
    }
    /* Repetir los mismos 14 bytes una o dos veces es normal (relojes distintos); 3 seguidas = congelado. */
    if (memcmp(b, b_anterior, N_BYTES) == 0) {
        if (++repetidas >= IMU_REPETIDAS_MAX) {
            est.fallos++;
            return false;
        }
    } else {
        repetidas = 0u;
        memcpy(b_anterior, b, N_BYTES);
    }

    const float ax = unir_int16(b[0], b[1]) / SENS_ACEL;
    const float ay = unir_int16(b[2], b[3]) / SENS_ACEL;
    const float az = unir_int16(b[4], b[5]) / SENS_ACEL;
    const float gx = unir_int16(b[8], b[9]) / SENS_GIRO;
    const float gy = unir_int16(b[10], b[11]) / SENS_GIRO;
    const float gz = unir_int16(b[12], b[13]) / SENS_GIRO;

    est.ax = ax;
    est.ay = ay;
    est.az = az;
    est.muestras++;

    if (!est.calibrada) {
        procesar_calibracion(ax, ay, az, gx, gy, gz);
        return true;
    }

    est.gx = gx - bias_gx;
    est.gy = gy - bias_gy;
    est.gz = gz - est.bias_gz;

    if (hay_anterior) {
        const float dt = (float)(t_pedido_us - t_anterior_us) * 1e-6f;
        if (dt > 0.0f && dt < IMU_DT_MAX_S) {
            delta_yaw_acum += (float)IMU_YAW_SENTIDO * est.gz * dt;
            frescas_acum++;

            /* Roll y pitch solo para deteccion de vuelco (> 45 grados). */
            const float roll_gir = est.roll + est.gx * dt;
            const float pitch_gir = est.pitch + est.gy * dt;
            const float mag = sqrtf(ax * ax + ay * ay + az * az);
            if (fabsf(mag - 1.0f) < IMU_VENTANA_G) {
                float roll_ac = 0.0f, pitch_ac = 0.0f;
                angulos_de_acel(ax, ay, az, &roll_ac, &pitch_ac);
                est.roll = IMU_ALFA * roll_gir + (1.0f - IMU_ALFA) * roll_ac;
                est.pitch = IMU_ALFA * pitch_gir + (1.0f - IMU_ALFA) * pitch_ac;
            } else {
                est.roll = roll_gir;
                est.pitch = pitch_gir;
            }
        }
    }
    t_anterior_us = t_pedido_us;
    hay_anterior = true;

    if (fabsf(est.roll) > IMU_VUELCO_GRADOS || fabsf(est.pitch) > IMU_VUELCO_GRADOS) {
        if (cont_vuelco < IMU_VUELCO_MUESTRAS) {
            cont_vuelco++;
        }
        if (cont_vuelco >= IMU_VUELCO_MUESTRAS) {
            est.vuelco = true;
        }
    } else {
        cont_vuelco = 0u;
    }
    return true;
}

void imu_recalibrar(void) {
    est.calibrada = false;
    est.vuelco = false;
    cont_vuelco = 0u;
    delta_yaw_acum = 0.0f;
    frescas_acum = 0u;
    hay_anterior = false;
    reiniciar_acumuladores_calib();
}

float imu_tomar_delta_yaw(uint32_t *frescas) {
    const float d = delta_yaw_acum;
    if (frescas != NULL) {
        *frescas = frescas_acum;
    }
    delta_yaw_acum = 0.0f;
    frescas_acum = 0u;
    return d;
}

bool imu_calibrada(void) {
    return est.calibrada;
}

bool imu_hay_vuelco(void) {
    return est.vuelco;
}

void imu_limpiar_vuelco(void) {
    est.vuelco = false;
    cont_vuelco = 0u;
}

void imu_obtener_estado(imu_estado_t *out) {
    *out = est;
}
