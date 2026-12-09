# CleanBot — Reglas de firmware para asistentes de IA

Proyecto final de Electrónica Digital III (UdeA 2026-2), Equipo Pantera.
Si usas una IA (Claude, ChatGPT, Gemini u otra) para trabajar en este repositorio, pásale este archivo primero. La IA ayuda, pero cada integrante debe entender y poder explicar todo el código que sube.
Fuente de verdad de requisitos: `docs/Entrega2.pdf` (RF-01 a RF-06, RNF-01 a RNF-03, PA-01 a PA-09).

## 1. Flujo antes de escribir código
1. Proponer primero la **estructura de archivos** (un solo par `.h`/`.c` por subsistema) y la **tabla de ISR + banderas `volatile bool`** (máximo 2 líneas por ISR).
2. Esperar aprobación explícita de quien pide el cambio antes de editar o crear código. Si el cambio toca un módulo de otro integrante o `main.c`, avisar al equipo antes de subirlo.
3. Implementar y validar un módulo a la vez en la placa. Indicar siempre qué quedó probado en placa y qué solo compila.
4. Antes de empezar, hacer `git pull`. Commits pequeños, uno por cambio, y solo cuando el integrante lo pida.

## 2. Hardware y target vigentes
- **Placa:** Raspberry Pi Pico W (`set(PICO_BOARD pico_w CACHE STRING "Board type")`).
- **Wi-Fi:** por una ESP32-S3 de puente (el módulo Wi-Fi de la Pico W se dañó). La Pico manda el estado por UART1 TX GP4 con DMA y la ESP (MicroPython, `esp32_puente/main.py`) lo reenvía por UDP 5005 al PC (directo al PC que manda "hola" al 5006, o en difusión) y sirve la página para celular (`esp32_puente/pagina.html`). Las órdenes remotas vuelven por ESP GPIO13 → Pico GP5 (RX, sondeo con `flag_wifi`) en tramas `#carga*XX\n` con checksum XOR en hex (ej. `#Z*5A\n`, `#M45*4C\n`): `B` rebote, `Z` zigzag, `L` recta 2 m, `D` pausar, `C` continuar, `R` restablecer, `V` permitir ventilador, `A` apagar ventilador (`navegacion_ejecutar_orden`) y `M<rpm>` velocidad de avance (`navegacion_fijar_velocidad`). Temporalmente `MODO_ARRANQUE` en `config.h` está en `ARRANQUE_REBOTE` como **modo de prueba** sin celular; para la entrega final se cambia a `ARRANQUE_REPOSO`.
- **Credenciales:** la lista `REDES` va en `esp32_puente/secretos.py`, que está en `.gitignore`. Nunca subir claves al repositorio.
- **Respaldos:** versión Arduino del puente en `respaldo/esp32_puente_arduino/`; Wi-Fi nativo de la Pico W en `respaldo/wifi_pico_w/`.
- **IMU:** módulo GY-521 con chip **MPU-6500** (`WHO_AM_I = 0x70`), dirección fija `0x68` en `i2c1` a 100 kHz. No agregar soporte para otros chips ni escáneres de direcciones.
- **Pines y parámetros:** centralizados en `firmware/include/config.h` (confirmar siempre contra el cableado real antes de compilar).
- **Reutilización:** conservar `systick.c` (módulo propio del curso) y los encoders en cuadratura por interrupción GPIO.

## 3. Patrón obligatorio: polling + interrupciones
- **Toda ISR:**
  - Solo reconoce/limpia la interrupción del hardware.
  - Guarda únicamente un dato crítico si posponerlo hace perder precisión o datos (conteo de cuadratura en `traccion.c` o timestamp `time_us_32()`).
  - Levanta una bandera `volatile bool`.
  - **Prohibido en ISR:** ciclos `for`/`while`, funciones que escriben o leen tramas I2C/SPI/UART (como `imu_pedir_lectura()`), antirrebote, máquinas de estado, control PI, `printf` o esperas.
- **`main.c`:**
  - Solo contiene `iniciar()`, el ciclo `while (true)` despachando banderas (`if (bandera) { bandera = false; tarea(); }`) y `dormir()` con sección crítica + `__wfi()`.
  - **Nada se llama sin condición dentro de `while (true)` salvo `dormir()`.**
  - La lógica de calibración, control, odometría, seguridad, evasión o Wi-Fi va en su módulo, no en `main.c`.
- **Fuera de `iniciar()`:** cero funciones bloqueantes (`sleep_ms`, `i2c_*_blocking`, esperas activas).

## 4. Cero sobre-ingeniería y trazabilidad a `Entrega2.pdf`
- **Cada archivo y función debe responder a un requisito de `docs/Entrega2.pdf`:**
  - RF-01: Navegación en zigzag + estimación de posición con filtro de Kalman 1D para el rumbo (giroscopio Z + giro de encoders; roll/pitch solo para vuelco > 45°).
  - RF-02: Detección frontal con ToF VL53L0X (< 10 cm).
  - RF-03: Parachoques con microinterruptores + rutina de evasión (< 100 ms).
  - RF-04: Reemplazado por la simplificación #6 de `docs/Entrega2.pdf` §3.3 (aviso de depósito lleno por tiempo de operación).
  - RF-05: Alerta por Wi-Fi local (Pico → UART → ESP32-S3 → red local, < 2 s).
  - RF-06: Protección de vuelco (> 45° con IMU) y atasco (encoders), apagando tracción y succión (< 1 s).
  - RNF-03: Botón START/STOP, LED y buzzer (< 2 s).
- **Prohibido:**
  - Pruebas unitarias de PC (`*_pc.c`). Solo pruebas cortas en placa (`firmware/test/prueba_*.c`) que sirvan como evidencia para el informe.
  - Doxygen extenso (`@defgroup`, `@param[in]`, `@retval`). Usar comentarios breves de una línea.
  - Recuperación I2C por bit-banging, escáneres I2C, teleoperación compleja y funciones que no se usan.
  - Fragmentar en muchos módulos pequeños: **un solo par `.h`/`.c` por subsistema**.
- **Estilo:** nombres claros y en español, consistentes con los que ya existen. Llaves K&R, `if` siempre con llaves.
