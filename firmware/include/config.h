/** @file config.h
 * @brief Pines y parametros del CleanBot (Raspberry Pi Pico W).
 */
#ifndef CONFIG_H
#define CONFIG_H

#define RAD_POR_GRADO           0.0174532925f
#define GRADOS_POR_RAD          57.2957795f

/** --- Bus I2C1 para la IMU (GY-521 con MPU-6500) --- */
#define BUS_I2C                 i2c1
#define BUS_I2C_IRQ             I2C1_IRQ
#define PIN_I2C_SDA             26u
#define PIN_I2C_SCL             27u
#define BUS_I2C_HZ              100000u
#define BUS_TIMEOUT_US          5000u
#define IMU_LECTURA_MAX_US      20000u  /**< lectura sin terminar tras 20 ms: se aborta (normal ~1,7 ms) */

/** --- IMU MPU-6500 (direccion fija 0x68, WHO_AM_I = 0x70) --- */
#define MPU_DIR                 0x68u
#define MPU_WHO_AM_I            0x70u
#define MPU_FRECUENCIA_HZ       200u
#define IMU_CALIB_MUESTRAS      500u    /**< 2,5 s quieto a 200 Hz */
#define IMU_CALIB_MIN_MUESTRAS  50u
#define IMU_CALIB_MAX_STD_DPS   0.5f    /**< dispersion maxima aceptada en reposo */
#define IMU_DT_MAX_S            0.1f
#define IMU_ALFA                0.98f   /**< peso del giroscopio en roll y pitch */
#define IMU_VENTANA_G           0.25f   /**< ventana alrededor de 1 g para usar acelerometro */
#define IMU_VUELCO_GRADOS       45.0f   /**< umbral de vuelco (RF-06) */
#define IMU_VUELCO_MUESTRAS     20u     /**< 20 x 5 ms = 100 ms seguidos sobre 45 grados */

/** --- Prioridades de interrupcion (0x00 mas alta, 0xC0 mas baja) --- */
#define PRIORIDAD_IRQ_GPIO      0x00u   /**< encoders: no perder flancos */
#define PRIORIDAD_SYSTICK       2u      /**< M0+ usa 2 bits (2 equivale a 0x80) */
#define PRIORIDAD_IRQ_I2C       0x80u

/** --- Base de tiempo y periodos de tareas (multiplos de PERIODO_BASE_MS) --- */
#define PERIODO_BASE_MS         5u      /**< SysTick cada 5 ms (200 Hz) */
#define CONTROL_PERIODO_MS      50u     /**< lazo de traccion y navegacion (20 Hz) */
#define WIFI_PERIODO_MS         5u      /**< sondeo de lwIP y del chip CYW43 en cada tick */
#define WIFI_ENVIO_PERIODO_MS   100u    /**< una linea de estado por UDP cada 100 ms */
#define TELEMETRIA_PERIODO_MS   100u    /**< salida simple por USB para PA-01 (10 Hz) */
#define CONTROL_DT_MAX_S        0.5f
#define WATCHDOG_MS             500u    /**< si el programa se cuelga, la Pico se reinicia y no arranca sola */

/** --- Driver TB6612FNG --- */
#define PIN_STBY                12u
/** A = rueda izquierda, B = rueda derecha (comprobado con prueba_giro: antes estaban al reves) */
#define PIN_A_PWM               9u
#define PIN_A_IN1               11u
#define PIN_A_IN2               10u
#define PIN_B_PWM               15u
#define PIN_B_IN1               13u
#define PIN_B_IN2               14u
#define MOTOR_PWM_HZ            1000u

/** --- Encoders en cuadratura --- */
#define PIN_A_ENC_C1            2u      /**< pin 4 */
#define PIN_A_ENC_C2            3u      /**< pin 5 */
#define PIN_B_ENC_C1            6u      /**< pin 9 */
#define PIN_B_ENC_C2            7u      /**< pin 10 */

/** --- Wi-Fi nativo de la Pico W (CYW43 usa GP23, GP24, GP25 y GP29: no asignarlos) --- */
#define WIFI_NOMBRE             "cleanbot"  /**< http://cleanbot.local/ (mDNS) y nombre DHCP; la IP sale por USB */
#define WIFI_UDP_PUERTO         5005u   /**< el visor escucha aqui la linea de estado */
#define WIFI_HOLA_PUERTO        5006u   /**< aqui llegan "hola" y "orden:Z" del visor */
#define WIFI_PC_VIGENTE_MS      3000u   /**< sin hola en 3 s se vuelve a la difusion */
#define WIFI_REINTENTO_MS       10000u  /**< sin conexion: se prueba la siguiente red de la lista */

/** Sentido de montaje de cada rueda (+1 adelante con IN1=1, -1 en espejo). */
#define RUEDA_A_SENTIDO         (+1)
#define RUEDA_B_SENTIDO         (-1)
#define ENCODER_A_SENTIDO       (-1)
#define ENCODER_B_SENTIDO       (-1)
#define IMU_YAW_SENTIDO         (+1)    /**< signo natural: con A/B corregidas coincide con los encoders */

/** --- Parametros mecanicos --- */
#define PULSOS_POR_VUELTA       1344.0f /**< medido: 50 cm empujado a mano = 5216 pulsos (antes 848, contaba 1,5x de mas) */
#define RUEDA_DIAMETRO_MM       41.0f   /**< medido con regla: algo mas de 4 cm */
#define ANCHO_MM                165.0f  /**< entre centros de llanta: 180 mm por fuera - 15 mm de una llanta */
#define MM_POR_PULSO            (3.14159265f * RUEDA_DIAMETRO_MM / PULSOS_POR_VUELTA)

/** --- Control PI de velocidad --- */
#define PI_KP                   0.19f   /**< 0,12 x 1,6: recupera la ganancia de lazo probada con las RPM infladas */
#define PI_KI                   2.4f    /**< 1,5 x 1,6, por lo mismo */
#define PI_KFF                  0.5f    /**< provisional: PWM de regimen / RPM de prueba_traccion (medido ~22 % a 40 RPM) */
#define PI_INTEGRAL_MAX         120.0f

/** --- Deteccion de atasco (RF-06) --- */
#define ATASCO_PWM_MIN          70.0f   /**< % de PWM minimo para sospechar atasco */
#define ATASCO_RPM_MIN          5.0f    /**< menos que esto con PWM alto = rueda bloqueada */
#define ATASCO_META_MIN         15.0f   /**< metas menores no se evaluan */
#define ATASCO_TICKS            6u      /**< 6 x 50 ms = 0,3 s (< 1 s) */
#define ENCODER_SIGNO_MIN_RPM   8.0f    /**< rueda girando al reves de la meta: encoder o motor invertido */
#define ENCODER_SIGNO_TICKS     6u      /**< 6 x 50 ms = 0,3 s seguidos */

/** --- Navegacion, filtro de Kalman 1D (RF-01) y deposito por tiempo (Simp. #6) --- */
#define KALMAN_Q_DEG2           0.05f   /**< varianza de proceso del giroscopio Z */
#define KALMAN_R_DEG2           4.0f    /**< varianza de medicion del giro por encoders */
#define IMU_MUESTRAS_MIN_PASO   5u      /**< IMU sana en un paso de 50 ms: al menos 5 de ~10 muestras frescas */
#define PATINAJE_DEG            1.0f    /**< encoders y giroscopio difieren mas en un paso: no se usan los encoders */
#define IMU_SIN_DATOS_MS        1000u   /**< andando tanto tiempo sin IMU sana: alerta y pausa */
#define IMU_VUELVE_MS           500u    /**< sana tanto tiempo seguido: se quita la alerta */
#define IMU_ESPERA_MANIOBRA_MS  5000u   /**< tope para terminar con encoders el giro o retroceso en curso */
#define VEL_LIMPIEZA_RPM        60.0f   /**< avance normal (~129 mm/s con rueda de 41 mm); se cambia con la orden M */
#define VEL_AVANCE_MIN_RPM      30.0f   /**< limites de la orden remota M (velocidad de avance) */
#define VEL_AVANCE_MAX_RPM      150.0f
#define VEL_AVANCE_MAX_TOF_RPM  150.0f  /**< tope con ToF activo: la zona de frenado baja la velocidad */
#define VEL_GIRO_RPM            40.0f   /**< ~60 grados/s de giro en el sitio */
#define VEL_GIRO_FINO_RPM       20.0f   /**< ~30 grados/s (~1,5 grados/paso) en los ultimos grados */
#define GIRO_ZONA_LENTA_DEG     20.0f   /**< desde aqui baja a VEL_GIRO_FINO_RPM */
#define K_RUMBO                 1.0f    /**< RPM/grado (~1,5 grados/s por grado, tau ~0,7 s; signo comprobado con prueba_giro) */
#define CORR_RUMBO_MAX          15.0f   /**< tope de correccion diferencial en RPM */
#define GIRO_TOLERANCIA_DEG     2.0f
#define GIRO_PROGRESO_DEG       4.0f    /**< avance minimo del giro ... */
#define GIRO_TRABADO_MS         1500u   /**< ... cada 1,5 s; si no, giro trabado */
#define GIRO_SIGNO_OPUESTO_DEG  8.0f    /**< alejarse 8 grados del objetivo = gira al lado contrario */
#define PA01_DISTANCIA_MM       2000.0f /**< recorrido recto de 2 m para PA-01 (RF-01) */
#define CARRIL_LARGO_MM         2000.0f /**< largo fijo de carril cuando el ToF esta inactivo */
#define CARRIL_TOPE_TOF_MM      5000.0f /**< tope de seguridad pared a pared con ToF activo */
#define CARRIL_PASO_MM          40.0f   /**< menor que la franja de succion (48 mm): las pasadas se traslapan */
#define ZZ_BLOQUEOS_A_REBOTE    3u      /**< bloqueos seguidos de los dos lados: pasa a rebote */
#define DEPOSITO_TIEMPO_MAX_S   900u    /**< 15 min de operacion para aviso de deposito lleno (pruebas) */

/** Comportamiento automatico al terminar la calibracion de la IMU. */
#define ARRANQUE_REPOSO         0
#define ARRANQUE_RECTA_2M       1
#define ARRANQUE_ZIGZAG         2
#define ARRANQUE_REBOTE         3
/** Modo de prueba temporal para probar sin el celular; cambiar a ARRANQUE_REPOSO para la entrega final. */
#define MODO_ARRANQUE           ARRANQUE_ZIGZAG

/** --- ToF VL53L0X (RF-02): I2C0 aparte de la IMU --- */
#define TOF_BUS_I2C             i2c0
#define TOF_PIN_SDA             0u      /**< pin 1 */
#define TOF_PIN_SCL             1u      /**< pin 2 */
#define TOF_PIN_IRQ             8u      /**< pin 11, GPIO1 del modulo (medicion lista) */
#define TOF_BUS_HZ              100000u

/** --- Evasion con ToF: cambio de carril reactivo (valores iniciales, ajustar en el chasis) --- */
#define VEL_TOF_AVANCE_RPM      60.0f   /**< avance con ToF activo, lejos de obstaculos */
#define VEL_SIN_RETORNO_RPM     150.0f  /**< sin pared a la vista (8190): sin reduccion, va a la velocidad fijada */
#define VEL_FRENADO_MIN_RPM     20.0f   /**< velocidad al final de la zona de frenado */
#define FRENADO_INICIO_MM       400.0f  /**< desde aqui baja la velocidad en linea recta ... */
#define FRENADO_FIN_MM          150.0f  /**< ... hasta VEL_FRENADO_MIN_RPM; a 100 mm para (obstaculo.h) */
#define VEL_EVASION_PASO_RPM    30.0f
#define EVASION_MIN_GIRO_MM     40u     /**< evadiendo, mas cerca que esto: retirada como choque de frente */
#define EVASION_ASENTAR_US      150000ull
#define EVASION_VERIFICAR_US    1500000ull
#define EVASION_GIRO_MAX_US     10000000ull
#define EVASION_PASO_MAX_US     6000000ull
#define EVASION_TOTAL_US        35000000ull
#define TOF_ESPERA_MAX_US       2000000ull  /**< sin permiso tanto tiempo: obstaculo si lo ve; si no, pausa con aviso */

/** --- Rebote: avanza y gira al azar ante un obstaculo --- */
#define REBOTE_GIRO_MIN_DEG     90.0f   /**< primer giro: entre 90 y 180 grados, lado al azar */
#define REBOTE_GIRO_MAX_DEG     180.0f
#define REBOTE_GIRO_REINTENTO_DEG 60.0f /**< si sigue bloqueado, gira 60 grados mas al mismo lado */
#define REBOTE_GIROS_ESCAPE     4u      /**< giros seguidos sin avanzar: maniobra de escape */
#define REBOTE_MAX_ESCAPES      3u      /**< escapes seguidos sin avanzar: seguridad (encerrado) */
#define REBOTE_ESCAPE_GIRO_DEG  180.0f  /**< escape: media vuelta +- REBOTE_ESCAPE_AZAR_DEG */
#define REBOTE_ESCAPE_AZAR_DEG  30.0f
#define REBOTE_RETROCESO_MM     50.0f   /**< retroceso antes de girar ante un obstaculo del ToF o escape */
#define REBOTE_RETRO_MAX_MS     3000u   /**< si no logra retroceder en este tiempo, gira igual */
#define REBOTE_DUDA_MS          300u    /**< lectura invalida suelta: espera antes de tratarla como obstaculo */
#define REBOTE_ASENTAR_MS       200u    /**< quieto tras girar para que el ToF mida de nuevo */
#define REBOTE_REARME_MM        100.0f  /**< avance que reinicia la cuenta de giros seguidos */

/** --- Sensores anticaida: 2 x MH Sensor Series (salida digital), alimentados a 3V3 --- */
#define BORDE_ACTIVO            1       /**< 0 = modulo inactivo (simplificacion #2) */
#define PIN_BORDE_IZQ           21u     /**< sensor inferior izquierdo (pin fisico 27) */
#define PIN_BORDE_DER           22u     /**< sensor inferior derecho (pin fisico 29) */
#define BORDE_NIVEL_VACIO       1u      /**< OUT=1: sin reflejo (vacio); OUT=0: hay piso */
#define BORDE_CONFIRMA_VACIO_MS 10u     /**< piso -> vacio: 2 muestras de 5 ms */
#define BORDE_CONFIRMA_PISO_MS  50u     /**< vacio -> piso: 10 muestras de 5 ms */

/** --- Evasion de vacios --- */
#define VEL_RETROCESO_RPM       20.0f   /**< retroceso lento (~43 mm/s): no hay sensor atras */
#define BORDE_RETROCESO_MM      80.0f   /**< retroceso minimo (PA-03 usa 5 a 10 cm) */
#define BORDE_RETROCESO_MAX_MM  150.0f  /**< si sigue viendo vacio: levantado o sensor fallando */
#define BORDE_GIRO_DEG          60.0f   /**< giro alejandose del lado con vacio */
#define BORDE_GIRO_AMBOS_DEG    150.0f  /**< vacio en ambos sensores (borde de frente) */
#define BORDE_EVASION_TIMEOUT_MS 8000u  /**< duracion maxima de una evasion */
#define BORDE_MAX_EVASIONES     8u      /**< choques, bordes o atascos seguidos sin avanzar antes de seguridad */
#define BORDE_REARME_MM         300.0f  /**< avance que reinicia el conteo de evasiones seguidas */

/** --- Parachoques (RF-03): 2 microinterruptores frontales, entre el pin y GND --- */
#define GP_PARACHOQUES_IZQ      17u     /**< pin fisico 22 (comprobado presionando: antes estaban al reves) */
#define GP_PARACHOQUES_DER      16u     /**< pin fisico 21 */
#define PARACHOQUES_NIVEL_ACTIVO 0u     /**< 0: normalmente abierto (pulsado = GND); 1: normalmente cerrado */
#define PARACHOQUES_CONFIRMA_MS 20u     /**< antirrebote: 4 muestras de 5 ms */
#define PARACHOQUES_RETROCESO_MM 60.0f  /**< retroceso tras el choque, para poder girar */
#define PARACHOQUES_GIRO_DEG    90.0f   /**< giro alejandose del lado tocado */

/** --- Succion: ventilador con 2N2222 (low-side) y diodo en paralelo, fuente 2 x 3,7 V --- */
#define GP_SUCCION              18u     /**< pin fisico 24, a la base por 270 ohm */
#define SUCCION_PWM_HZ          25000u  /**< fuera del rango audible: sin pitido */
#define SUCCION_CICLO_UTIL      50u     /**< 0,50 x 7,4 V = 3,7 V promedio */
#define SUCCION_RETARDO_MS      3000u   /**< prende 3 s despues de empezar a andar */

/** --- Buzzer de alarmas (RNF-03): activo con 2N2222, o modulo con transistor --- */
#define GP_BUZZER               19u     /**< pin fisico 25 */
#define BUZZER_PASIVO           0       /**< 1 = buzzer pasivo por PWM (usar GP20: GP19 comparte PWM con GP18) */
#define BUZZER_HZ               2700u   /**< tono del buzzer pasivo */

/** --- Pines reservados para modulos de companeros (integracion futura) ---
 * Boton START/STOP, LED: definir GP_BOTON, GP_LED
 */

#endif /* CONFIG_H */
