# Wi-Fi por puente ESP32-S3 (respaldo)

Versión que se usó mientras el chip Wi-Fi de la Pico W estaba dañado. La Pico manda la línea de estado por UART1 (TX GP4 con DMA, 115200) a una ESP32-S3 con MicroPython, que la reenvía por UDP 5005 y sirve la página del celular. Las órdenes vuelven por ESP GPIO13 → Pico GP5 en tramas `#carga*XX\n` con XOR en hex. Se reemplazó por el Wi-Fi nativo de la Pico W nueva (`firmware/src/wifi.c`).

Contenido:
- `wifi.c`, `wifi.h`: subsistema Wi-Fi de la Pico por UART (misma API que la versión nativa).
- `config_uart.h`: bloque de pines de la UART que iba en `firmware/include/config.h`.
- `esp32_puente/`: programa de la ESP (`main.py`), página y `secretos_ejemplo.py`.

Para volver a usarla:
1. Copiar `wifi.c` a `firmware/src/` y `wifi.h` a `firmware/include/`; pegar `config_uart.h` en `config.h` en lugar del bloque del Wi-Fi nativo y dejar `WIFI_PERIODO_MS` en 25.
2. En `firmware/CMakeLists.txt`, cambiar `pico_cyw43_arch_lwip_poll` por `hardware_uart` y `hardware_dma`.
3. En la ESP32-S3 con MicroPython, copiar `main.py`, `pagina.html` y un `secretos.py` con las redes (a partir de `secretos_ejemplo.py`).
4. Cableado: Pico GP4 (pin 6) → ESP GPIO14, Pico GP5 (pin 7) ← ESP GPIO13, GND común.
