// Puente Wi-Fi del CleanBot: Pico (UART) -> PC (UDP en difusion) + pagina HTTP de estado.
//
// La Pico manda cada 100 ms una linea por su UART:
//   seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b
// La ESP la reenvia tal cual a toda la red por UDP (puerto 5005), donde la recibe
// trayectoria_udp.py, y muestra modo, alerta y posicion en http://cleanbot.local/ (RF-05).
//
// Conexiones (tres cables, juntos en el extremo de la ESP):
//   Pico GP4 (UART1 TX, pin 6)  ->  ESP GPIO14 (RX)
//   Pico VBUS (pin 40)          ->  ESP 5V
//   Pico GND (pin 8)            --  ESP GND
// Un solo USB conectado: el de la Pico (alimenta a la ESP por VBUS).
//
// LED de la placa: rojo = sin Wi-Fi, azul = Wi-Fi sin datos de la Pico, verde = todo bien.
//
// Placa: ESP32S3 Dev Module, USB CDC On Boot: Disabled (mensajes por el USB marcado COM).
// La primera vez copia secrets.h.example como secrets.h con la red de 2,4 GHz.

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>

#include "secrets.h"
#include "conexion_wifi.h"
#include "led_rgb.h"

const char* MI_NOMBRE = "cleanbot";        // pagina en http://cleanbot.local/
const uint16_t PUERTO_UDP = 5005;          // el PC escucha aqui
const int PIN_RX_PICO = 14;                // llega del GP4 (TX) de la Pico
const uint32_t BAUDIOS_PICO = 115200;
const unsigned long PICO_VIGENTE_MS = 1000; // sin lineas en 1 s se considera sin datos

WiFiUDP udp;
WebServer web(80);
LedRgb led(48, 30);

char linea[200];              // linea que va llegando de la Pico
size_t nLinea = 0;
bool lineaLarga = false;      // se paso del tamano: se descarta hasta el proximo '\n'
char ultima[200] = "";        // ultima linea completa, para la pagina
unsigned long ultimaPico = 0;
uint32_t lineas = 0, paquetes = 0;

bool picoActiva() {
  return lineas > 0 && millis() - ultimaPico < PICO_VIGENTE_MS;
}

// Copia el campo numero 'indice' (desde 0) de la ultima linea en 'destino'.
void campo(int indice, char* destino, size_t tam) {
  const char* p = ultima;
  for (int i = 0; i < indice && p; i++) {
    p = strchr(p, ',');
    if (p) p++;
  }
  size_t n = 0;
  while (p && *p && *p != ',' && *p != '\n' && n + 1 < tam) destino[n++] = *p++;
  destino[n] = '\0';
}

void paginaEstado() {
  char t[16], x[16], y[16], yaw[16], modo[24], alerta[24];
  campo(1, t, sizeof(t));
  campo(2, x, sizeof(x));
  campo(3, y, sizeof(y));
  campo(4, yaw, sizeof(yaw));
  campo(5, modo, sizeof(modo));
  campo(6, alerta, sizeof(alerta));

  char html[700];
  snprintf(html, sizeof(html),
           "<!DOCTYPE html><html><head><meta charset='utf-8'>"
           "<meta http-equiv='refresh' content='1'><title>CleanBot</title></head><body>"
           "<h2>CleanBot</h2>"
           "<p><b>Modo:</b> %s</p>"
           "<p style='color:%s'><b>Alerta:</b> %s</p>"
           "<p><b>Tiempo:</b> %.1f s</p>"
           "<p><b>Posicion:</b> x=%s mm, y=%s mm, yaw=%s deg</p>"
           "<p>%s</p></body></html>",
           modo, strcmp(alerta, "ninguna") == 0 ? "black" : "red", alerta,
           atol(t) / 1000.0, x, y, yaw,
           picoActiva() ? "" : "<b style='color:red'>Sin datos de la Pico</b>");
  web.send(200, "text/html; charset=utf-8", html);
}

void enviarLinea(const char* texto, size_t n) {
  memcpy(ultima, texto, n);
  ultima[n] = '\0';
  ultimaPico = millis();
  lineas++;
  if (wifiConectado()) {
    udp.beginPacket(WiFi.broadcastIP(), PUERTO_UDP);   // p. ej. 192.168.137.255
    udp.write((const uint8_t*)texto, n);
    udp.endPacket();
    paquetes++;
  }
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);   // sin Monitor Serie abierto, los print no frenan el puente
#endif
  delay(500);

  Serial1.setRxBufferSize(2048);
  Serial1.begin(BAUDIOS_PICO, SERIAL_8N1, PIN_RX_PICO, -1);   // solo recibe

  led.poner(255, 0, 0);
  wifiIniciar(WIFI_SSID, WIFI_PASSWORD, MI_NOMBRE);
  WiFi.setSleep(false);       // sin ahorro de energia: los paquetes salen sin retraso
}

void loop() {
  static bool webIniciada = false;
  if (wifiRevisar()) {
    if (!webIniciada) {       // al reconectar no se vuelve a abrir el servidor
      web.on("/", paginaEstado);
      web.begin();
      webIniciada = true;
    }
    Serial.printf("Puente listo: pagina http://%s.local/ (o http://%s/), UDP %u\n",
                  MI_NOMBRE, WiFi.localIP().toString().c_str(), PUERTO_UDP);
  }
  if (wifiConectado()) web.handleClient();

  // Pico -> PC: cada linea completa sale en su propio paquete
  while (Serial1.available()) {
    char c = Serial1.read();
    if (c == '\n') {
      if (!lineaLarga && nLinea > 0) {
        linea[nLinea++] = '\n';
        enviarLinea(linea, nLinea);
      }
      nLinea = 0;
      lineaLarga = false;
    } else if (nLinea < sizeof(linea) - 2) {
      linea[nLinea++] = c;
    } else {
      lineaLarga = true;
    }
  }

  // LED de estado y reporte por USB
  static unsigned long ultimoLed = 0, ultimoReporte = 0;
  if (millis() - ultimoLed > 200) {
    ultimoLed = millis();
    if (!wifiConectado()) led.poner(255, 0, 0);
    else if (!picoActiva()) led.poner(0, 0, 255);
    else led.poner(0, 255, 0);
  }
  if (millis() - ultimoReporte > 5000) {
    ultimoReporte = millis();
    Serial.printf("[puente] lineas de la Pico %lu | paquetes al PC %lu | ultima: %s",
                  lineas, paquetes, lineas ? ultima : "(ninguna)\n");
  }
  delay(1);
}
