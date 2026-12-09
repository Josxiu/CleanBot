# Wi-Fi nativo de la Pico W: primera versión (respaldo)

La versión vigente está en `firmware/src/wifi.c` (agrega órdenes remotas, página completa del celular y envío directo al PC). Esta carpeta queda solo como referencia.

Versión del subsistema Wi-Fi que usaba el CYW43 de la Pico W: página HTTP de estado (RF-05) y trayectoria por UDP en difusión al puerto 5005. Se reemplazó por el puente ESP32 porque el módulo Wi-Fi de la Pico W del equipo se dañó. Funcionó en placa (≈92 % de líneas recibidas en el PC).

Para volver a usarla con una Pico W nueva:
1. Copiar `wifi.c` a `firmware/src/`; `wifi.h`, `wifi_config.h` y `lwipopts.h` a `firmware/include/`; `prueba_wifi.c` a `firmware/test/`.
2. En `firmware/CMakeLists.txt`, cambiar `hardware_uart` y `hardware_dma` por `pico_cyw43_arch_lwip_poll` en `target_link_libraries(cleanbot_lib ...)`.
3. Crear `firmware/include/wifi_secrets.h` con `WIFI_SSID` y `WIFI_PASS` (está en `.gitignore`).

`main.c` no cambia: usa las mismas funciones `wifi_iniciar`, `wifi_atender`, `wifi_registrar_orden`, `wifi_actualizar_estado` y `wifi_conectado`. En esta versión `wifi_registrar_orden` no hace nada: los botones del visor y del celular (órdenes remotas) solo funcionan con el puente ESP32.
