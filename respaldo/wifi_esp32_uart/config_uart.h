/* --- UART hacia la ESP32-S3 (puente Wi-Fi) --- */
#define UART_ESP                uart1
#define PIN_UART_ESP_TX         4u      /* pin 6 -> GPIO14 de la ESP (GND en pin 8) */
#define PIN_UART_ESP_RX         5u      /* pin 7 <- GPIO13 de la ESP (ordenes remotas) */
#define UART_ESP_BAUDIOS        115200u

