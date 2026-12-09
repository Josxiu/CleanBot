/* Subsistema IMU: MPU-6500 por I2C1 con IRQ, calibracion y deteccion de vuelco. */
#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

/* Bandera levantada por isr_i2c al terminar una transferencia de 14 bytes. */
extern volatile bool flag_imu_lista;

typedef struct {
    float ax, ay, az;           /* aceleracion en g */
    float gx, gy, gz;           /* velocidad angular sin sesgo en grados/s */
    float roll, pitch;          /* inclinacion en grados (para deteccion de vuelco) */
    float bias_gz;              /* sesgo calibrado del eje Z en grados/s */
    bool  calibrada;
    bool  vuelco;               /* true si |roll| o |pitch| supera 45 grados */
    uint32_t muestras;          /* total de lecturas validas */
    uint32_t fallos;            /* lecturas abortadas, incompletas o congeladas (3.a repetida seguida en adelante) */
} imu_estado_t;

/* Configura I2C1 a 100 kHz, verifica WHO_AM_I = 0x70 y activa la IRQ del bus. */
bool imu_iniciar(void);

/* Inicia una lectura no bloqueante de 14 bytes (llamar desde main, nunca en ISR);
 * si la anterior lleva IMU_LECTURA_MAX_US sin terminar, la aborta. */
void imu_pedir_lectura(void);

/* Vacia la FIFO RX y actualiza calibracion, roll/pitch, gz y vuelco. */
bool imu_atender(void);

/* Reinicia la calibracion del giroscopio (el robot debe estar quieto). */
void imu_recalibrar(void);

/* Devuelve el giro acumulado en Z (grados) desde la ultima consulta y lo pone en 0;
 * en frescas (puede ser NULL) deja cuantas muestras nuevas se integraron (~10 cada 50 ms). */
float imu_tomar_delta_yaw(uint32_t *frescas);

/* Indica si ya termino la calibracion inicial. */
bool imu_calibrada(void);

/* Indica si hay condicion de vuelco activa (> 45 grados, RF-06). */
bool imu_hay_vuelco(void);

/* Limpia el estado de vuelco tras restablecer el robot. */
void imu_limpiar_vuelco(void);

/* Copia el estado actual de la IMU. */
void imu_obtener_estado(imu_estado_t *out);

#endif /* IMU_H */
