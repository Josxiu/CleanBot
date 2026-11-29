/* Pines y parametros del CleanBot (Raspberry Pi Pico W). */
#ifndef CONFIG_H
#define CONFIG_H

#define RAD_POR_GRADO           0.0174532925f
#define GRADOS_POR_RAD          57.2957795f

/* --- Bus I2C1 para la IMU (GY-521 con MPU-6500) --- */
#define BUS_I2C                 i2c1
#define BUS_I2C_IRQ             I2C1_IRQ
#define PIN_I2C_SDA             26u
#define PIN_I2C_SCL             27u
#define BUS_I2C_HZ              100000u
#define BUS_TIMEOUT_US          5000u

/* --- IMU MPU-6500 (direccion fija 0x68, WHO_AM_I = 0x70) --- */
#define MPU_DIR                 0x68u
#define MPU_WHO_AM_I            0x70u
#define MPU_FRECUENCIA_HZ       200u
#define IMU_CALIB_MUESTRAS      500u    /* 2,5 s quieto a 200 Hz */
#define IMU_CALIB_MIN_MUESTRAS  50u
#define IMU_CALIB_MAX_STD_DPS   0.5f    /* dispersion maxima aceptada en reposo */
#define IMU_DT_MAX_S            0.1f
#define IMU_ALFA                0.98f   /* peso del giroscopio en roll y pitch */
#define IMU_VENTANA_G           0.25f   /* ventana alrededor de 1 g para usar acelerometro */
#define IMU_VUELCO_GRADOS       45.0f   /* umbral de vuelco (RF-06) */
#define IMU_VUELCO_MUESTRAS     20u     /* 20 x 5 ms = 100 ms seguidos sobre 45 grados */

/* --- Prioridades de interrupcion (0x00 mas alta, 0xC0 mas baja) --- */
#define PRIORIDAD_IRQ_GPIO      0x00u   /* encoders: no perder flancos */
#define PRIORIDAD_SYSTICK       2u      /* M0+ usa 2 bits (2 equivale a 0x80) */
#define PRIORIDAD_IRQ_I2C       0x80u

/* --- Base de tiempo y periodos de tareas (multiplos de PERIODO_BASE_MS) --- */
#define PERIODO_BASE_MS         5u      /* SysTick cada 5 ms (200 Hz) */
#define CONTROL_PERIODO_MS      50u     /* lazo de traccion y navegacion (20 Hz) */
#define WIFI_PERIODO_MS         25u     /* atencion de la pila lwIP (40 Hz) */
#define TELEMETRIA_PERIODO_MS   100u    /* salida simple por USB para PA-01 (10 Hz) */
#define CONTROL_DT_MAX_S        0.5f

/* --- Driver TB6612FNG --- */
#define PIN_STBY                12u
#define PIN_A_PWM               15u
#define PIN_A_IN1               13u
#define PIN_A_IN2               14u
#define PIN_B_PWM               9u
#define PIN_B_IN1               11u
#define PIN_B_IN2               10u
#define MOTOR_PWM_HZ            1000u

/* --- Encoders en cuadratura --- */
#define PIN_A_ENC_C1            2u      /* alternativa: GP19 */
#define PIN_A_ENC_C2            3u      /* alternativa: GP20 */
/* #define PIN_A_ENC_C1         19u */
/* #define PIN_A_ENC_C2         20u */
#define PIN_B_ENC_C1            6u
#define PIN_B_ENC_C2            7u

/* Sentido de montaje de cada rueda (+1 adelante con IN1=1, -1 en espejo). */
#define RUEDA_A_SENTIDO         (-1)
#define RUEDA_B_SENTIDO         (+1)
#define ENCODER_SENTIDO         (-1)

/* --- Parametros mecanicos --- */
#define PULSOS_POR_VUELTA       848.0f
#define RUEDA_DIAMETRO_MM       43.0f
#define ANCHO_MM                190.0f
#define MM_POR_PULSO            (3.14159265f * RUEDA_DIAMETRO_MM / PULSOS_POR_VUELTA)

/* --- Control PI de velocidad --- */
#define PI_KP                   0.12f
#define PI_KI                   1.5f
#define PI_KFF                  0.2f
#define PI_INTEGRAL_MAX         120.0f

/* --- Deteccion de atasco (RF-06) --- */
#define ATASCO_PWM_MIN          70.0f   /* % de PWM minimo para sospechar atasco */
#define ATASCO_FRACCION         0.25f   /* fraccion minima de la meta esperada */
#define ATASCO_RPM_MIN          8.0f    /* RPM minimas esperadas en movimiento */
#define ATASCO_META_MIN         15.0f   /* metas menores no se evaluan */
#define ATASCO_TICKS            6u      /* 6 x 50 ms = 0,3 s (< 1 s) */

/* --- Navegacion, filtro de Kalman 1D (RF-01) y deposito por tiempo (Simp. #6) --- */
#define KALMAN_Q_DEG2           0.05f   /* varianza de proceso del giroscopio Z */
#define KALMAN_R_DEG2           4.0f    /* varianza de medicion del giro por encoders */
#define VEL_LIMPIEZA_RPM        60.0f
#define VEL_GIRO_RPM            40.0f
#define K_RUMBO                 1.5f    /* RPM de correccion por grado de desvio */
#define CORR_RUMBO_MAX          25.0f
#define GIRO_TOLERANCIA_DEG     2.0f
#define PA01_DISTANCIA_MM       2000.0f /* recorrido recto de 2 m para PA-01 */
#define CARRIL_LARGO_MM         1400.0f
#define CARRIL_PASO_MM          200.0f
#define DEPOSITO_TIEMPO_MAX_S   300u    /* tiempo de operacion para aviso de deposito lleno */

/* Comportamiento automatico al terminar la calibracion de la IMU. */
#define ARRANQUE_REPOSO         0
#define ARRANQUE_RECTA_2M       1
#define ARRANQUE_ZIGZAG         2
#define MODO_ARRANQUE           ARRANQUE_RECTA_2M

/* --- Pines reservados para modulos de companeros (integracion futura) ---
 * ToF VL53L0X (RF-02):        definir bus I2C / XSHUT
 * Parachoques (RF-03):        definir GP_PARACHOQUES_IZQ / DER
 * Succion MOSFET:             definir GP_SUCCION
 * Boton START/STOP, LED, buz: definir GP_BOTON, GP_LED, GP_BUZZER
 */

#endif /* CONFIG_H */
