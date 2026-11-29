# Firmware del CleanBot (C, Pico SDK)

Primera parte del firmware: tracción y orientación. Controla la velocidad de las dos ruedas con un PI, estima la posición con los encoders y el giroscopio, y avisa si una rueda patina o se bloquea. Por ahora el carro se maneja con comandos de una letra desde el PC, para poder probarlo.

Compila con el SDK 2.3.1 para la Raspberry Pi Pico. La reorganización más reciente (lecturas de la IMU por interrupciones) **todavía no se ha probado en la placa**.

## Conexiones

| Bloque | Pico (GPIO y pin físico) |
|---|---|
| TB6612FNG | PWMA GP15 (20), AIN2 GP14 (19), AIN1 GP13 (17), STBY GP12 (16), BIN1 GP11 (15), BIN2 GP10 (14), PWMB GP9 (12) |
| Encoder A (rueda izquierda) | C1 GP19 (25), C2 GP20 (26) |
| Encoder B (rueda derecha) | C1 GP6 (9), C2 GP7 (10) |
| GY-521 (IMU) | VCC 3V3(OUT) (36), GND (38), SDA GP26 (31), SCL GP27 (32), INT GP22 (29), AD0 a GND |
| UART1 (opcional) | GP4 TX (6), GP5 RX (7), 115200 8N1 |

La alimentación de los motores (VM del TB6612) va aparte de la Pico, con GND común. Todos los pines y parámetros están en `include/config.h`.

## Estructura

```
include/ + src/
  config.h        pines, motores y ruedas, ganancias y umbrales
  mpu6050         driver de la IMU por I2C; las lecturas van por interrupciones
  rueda           una rueda: canal del TB6612 (PWM + IN1/IN2) y encoder
  enlace          envía y recibe texto por USB y por la UART1
  uart_tx_irq     transmisión UART por interrupciones
  systick         temporizador SysTick: marca los 5 ms del ciclo
  imu             calibración del giroscopio, yaw, roll y pitch
  control_vel     PI con prealimentación de la velocidad de cada rueda
  odometria       posición x, y con los encoders y el rumbo del giroscopio
  detector        patinaje al girar y rueda bloqueada
  manejo          comandos -> meta de RPM de cada rueda
  protocolo       comandos del PC y líneas de telemetría
apps/
  main_carro.c    el programa del carro
  main_imu.c      calibra y entrega yaw, roll y pitch por USB
test/
  prueba_mpu6050.c       (placa) lecturas de la IMU
  pruebas_pc.c           (PC) imu
  pruebas_traccion_pc.c  (PC) control_vel, odometria, detector, manejo y protocolo
```

Los módulos de cálculo (`imu`, `control_vel`, `odometria`, `detector`, `manejo`, `protocolo`) no usan el SDK, por eso se prueban en el PC. Todo va en el sentido del carro: positivo es hacia adelante y el rumbo es positivo al girar a la izquierda. El espejo de la rueda A solo aparece en `config.h` y en `rueda.c`.

## Flujo del programa

Polling + interrupciones. Las interrupciones atienden el hardware y avisan: el SysTick pide una lectura de la IMU cada 5 ms y marca las banderas del control (50 ms) y de la telemetría (100 ms), el I2C guarda la lectura, los encoders cuentan pulsos y la UART transmite. El ciclo principal de `main_carro.c` consulta lo pendiente, hace los cálculos y duerme hasta la siguiente interrupción.

## Compilar y cargar

Con la extensión de Raspberry Pi Pico en VS Code: abrir la carpeta `firmware`, compilar y copiar el `.uf2` a la Pico en modo BOOTSEL. Salen tres programas: `main_carro`, `main_imu` y `prueba_mpu6050`. Para la Pico W: `cmake -B build -DPICO_BOARD=pico_w`.

## Manejar el carro

Con `main_carro` cargado, abrir el monitor serie del USB (115200). Al arrancar calibra el giroscopio unos 2,5 s: el carro debe estar quieto.

| Tecla | Acción |
|---|---|
| `w` `s` | adelante, atrás |
| `a` `d` | girar a la izquierda, a la derecha |
| espacio | parar |
| `q` `e` | giro de 90 grados a la izquierda, a la derecha |
| `+` `-` | subir o bajar la velocidad |
| `r` | poner la trayectoria en cero |
| `c` | recalibrar la IMU (con el carro quieto) |

El carro responde con dos líneas de texto: `D,...` cada 100 ms (posición, rumbo, velocidades) y `P,...` cada 50 ms (detalle de cada paso del control). Los campos están en `include/protocolo.h`. Los mismos comandos y líneas pasan por la UART1, por si se conecta un módulo inalámbrico.

## Pruebas

En el PC, desde la carpeta `firmware`, con gcc:

```
gcc -std=c11 -Wall -Wextra -I include test/pruebas_pc.c src/imu.c -lm -o pruebas_pc
gcc -std=c11 -Wall -Wextra -I include test/pruebas_traccion_pc.c src/control_vel.c src/odometria.c src/detector.c src/manejo.c src/protocolo.c -lm -o pruebas_traccion_pc
```

Deben terminar con "Todos los casos OK" y "TODO OK (0 fallas)".

En la placa:

- `prueba_mpu6050`: cada segundo imprime las lecturas recibidas (deben ser 200), los fallos y la última lectura. Con la placa quieta y plana, az es cercano a 1 g y los demás valores cercanos a 0. Si no llega ninguna lectura, casi siempre es el cable INT (GP22).
- `main_imu`: calibra con la placa quieta y luego imprime `t_ms,yaw,roll,pitch` a 20 Hz. Teclas: `z` pone el yaw en cero y `c` recalibra.
