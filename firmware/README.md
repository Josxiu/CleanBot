# Firmware del CleanBot (C, Pico SDK)

Programa de la Raspberry Pi Pico W en C con el Pico SDK 2.3.1. Maneja la tracción con control PI, estima la posición con encoders e IMU (filtro de Kalman 1D para el rumbo), evita obstáculos con el ToF y el parachoques, detecta vacíos con los sensores anticaídas y envía el estado por el Wi-Fi nativo de la Pico W.

## Conexiones

Todos los pines y parámetros están en `include/config.h` (GP = GPIO, entre paréntesis el pin físico).

| Bloque | Pico |
|---|---|
| TB6612FNG | PWMA GP15 (20), AIN1 GP13 (17), AIN2 GP14 (19), STBY GP12 (16), BIN1 GP11 (15), BIN2 GP10 (14), PWMB GP9 (12) |
| Encoder rueda A | C1 GP6 (9), C2 GP7 (10) |
| Encoder rueda B | C1 GP2 (4), C2 GP3 (5) |
| IMU GY-521 (MPU-6500), I2C1 | SDA GP26 (31), SCL GP27 (32), AD0 a GND, VCC 3V3 |
| ToF VL53L0X, I2C0 | SDA GP0 (1), SCL GP1 (2), GPIO1 del módulo a GP8 (11) |
| Anticaídas (2 × MH Sensor) | Izquierdo GP21 (27), derecho GP22 (29), alimentados a 3V3 |
| Parachoques (2 microinterruptores a GND) | Izquierdo GP16 (21), derecho GP17 (22) |
| Wi-Fi (CYW43 interno) | GP23, GP24, GP25 y GP29 los usa el chip: no conectar nada ahí |

La alimentación de los motores (VM del TB6612) va aparte de la Pico, con GND común.

## Estructura

Un par `.h`/`.c` por subsistema:

| Archivo | Qué hace |
|---|---|
| `config.h` | Pines, medidas del carro, ganancias y umbrales |
| `systick` | SysTick de 5 ms (base de tiempo de todo el programa) |
| `traccion` | TB6612FNG, encoders por interrupción, PI de velocidad y detección de atasco |
| `imu` | MPU-6500 por I2C con interrupción, calibración del giroscopio y detección de vuelco |
| `navegacion` | Kalman 1D del rumbo, odometría (x, y), modos (zigzag, rebote, línea recta) y alertas |
| `distancia`, `obstaculo`, `tof` | Driver del VL53L0X, filtro de la medida y decisión de obstáculo |
| `evasion` | Cambio de carril cuando el ToF ve un obstáculo |
| `borde` | Sensores anticaídas con filtro por conteo |
| `microinterruptores` | Parachoques con antirrebote por conteo |
| `wifi` | Wi-Fi nativo (CYW43 + lwIP): estado por UDP, página HTTP para el celular y órdenes remotas |

`apps/main.c` es el programa del robot. En `test/` hay una prueba en placa por subsistema: `prueba_imu`, `prueba_traccion`, `prueba_recta`, `prueba_tof`, `prueba_borde`, `prueba_parachoques` y `prueba_wifi`.

## Flujo del programa

Polling + interrupciones. Las interrupciones solo atienden el hardware y levantan banderas: el SysTick marca cada 5 ms, el I2C avisa cuando llega una lectura de la IMU o del ToF y los encoders cuentan pulsos. El ciclo de `main.c` revisa las banderas, hace los cálculos y duerme con `__wfi()` hasta la siguiente interrupción.

| Tarea | Periodo |
|---|---|
| Lectura de IMU, anticaídas y parachoques | 5 ms |
| Control de tracción y navegación | 50 ms |
| Sondeo del Wi-Fi (lwIP y órdenes) | 5 ms |
| Línea de estado por UDP y telemetría USB | 100 ms |

Un watchdog de 500 ms reinicia la Pico si el programa se cuelga; tras ese reinicio el robot queda quieto.

## Compilar y cargar

Antes de compilar, copiar `include/wifi_secrets_ejemplo.h` como `include/wifi_secrets.h` con las redes de 2,4 GHz. Con la extensión de Raspberry Pi Pico en VS Code: abrir la carpeta `firmware`, compilar y copiar el `.uf2` a la Pico en modo BOOTSEL. El programa del robot es `cleanbot.uf2`; los demás son las pruebas.

## Uso

Al encender, la Pico calibra el giroscopio (el carro debe estar quieto unos segundos) y queda en reposo. Las órdenes llegan desde el visor del PC (`herramientas/trayectoria_udp.py`) o desde la página del celular que sirve la Pico (`http://cleanbot.local/`, o la IP que sale por USB al conectar):

| Orden | Acción |
|---|---|
| Z | Limpieza en zigzag por carriles |
| B | Rebote: avanza y gira al azar ante un obstáculo |
| L | Línea recta de 2 m (prueba PA-01) |
| D | Detener |
| R | Restablecer después de una alerta |

Por USB (115200) sale una línea de telemetría cada 100 ms: `t_ms,x_mm,y_mm,yaw_deg,modo,alerta,tof_mm,tof,borde`.
