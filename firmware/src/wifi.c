/* Subsistema Wi-Fi por puente ESP32: la Pico manda el estado por UART con DMA y la ESP
 * lo reenvia al PC por UDP y lo muestra en su pagina HTTP (RF-05). Las ordenes remotas
 * vuelven por la misma UART en tramas #carga*XX (XX = XOR de la carga) y se leen por sondeo con flag_wifi. */
#include "wifi.h"
#include "config.h"
#include "succion.h"
#include "traccion.h"

#include <stdio.h>
#include <string.h>
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "pico/time.h"

#define LLAMADAS_ENVIO  (WIFI_ENVIO_PERIODO_MS / WIFI_PERIODO_MS)
#define LINEA_MAX       250u    /* la ESP descarta lineas mas largas */
#define TRAMA_MAX       7u      /* lo mas largo entre # y fin de linea: M150*79 */
#define UART_ERRORES    (UART_UARTDR_FE_BITS | UART_UARTDR_PE_BITS | UART_UARTDR_BE_BITS | UART_UARTDR_OE_BITS)

static const char ORDENES[] = "BZLDCRVA";

static bool iniciado = false;
static navegacion_estado_t estado_web;
static wifi_sensores_t sensores;
static char linea[LINEA_MAX];   /* el DMA la lee mientras sale por la UART */
static int canal_dma = -1;
static uint32_t seq = 0u;
static void (*al_recibir_orden)(char) = NULL;
static void (*al_recibir_velocidad)(float) = NULL;
static char trama[TRAMA_MAX];   /* lo recibido despues de # */
static uint32_t n_trama = 0u;
static bool en_trama = false;   /* false: se espera el # de la siguiente trama */
static uint32_t ordenes_rechazadas = 0u;   /* tramas descartadas: mide el ruido en GP5 */

/* Arma seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b,
 * tof_mm,tof,borde,succion,succion_permitida,vel,choque,inclinacion,imu_fallos,pausa,
 * rumbo_meta,rutina,imu_muestras,ordenes_rechazadas
 * y la deja saliendo por la UART sin esperar. */
static void enviar_trayectoria(void) {
    if (dma_channel_is_busy((uint)canal_dma)) {
        return;   /* la linea anterior no ha terminado de salir: se salta esta */
    }
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    const uint32_t t_ms = to_ms_since_boot(get_absolute_time());
    const int n = snprintf(linea, sizeof(linea),
                           "%lu,%lu,%.1f,%.1f,%.2f,%s,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%s,%u,%u,%u,%.0f,%u,%.1f,%lu,%u,%.1f,%s,%lu,%lu\n",
                           (unsigned long)seq, (unsigned long)t_ms,
                           estado_web.x_mm, estado_web.y_mm, estado_web.yaw_deg,
                           navegacion_nombre_modo(estado_web.modo),
                           navegacion_nombre_alerta(estado_web.alerta),
                           tr.meta_a, tr.rpm_a, tr.meta_b, tr.rpm_b, tr.pwm_a, tr.pwm_b,
                           (unsigned)estado_web.distancia_mm,
                           obstaculo_nombre(estado_web.estado_tof),
                           (unsigned)sensores.borde,
                           (unsigned)succion_encendida(), (unsigned)succion_permitida(),
                           navegacion_velocidad(), (unsigned)sensores.choque, sensores.inclinacion,
                           (unsigned long)sensores.imu_fallos, (unsigned)estado_web.pausada,
                           estado_web.rumbo_meta_deg, navegacion_nombre_rutina(estado_web.rutina),
                           (unsigned long)sensores.imu_muestras, (unsigned long)ordenes_rechazadas);
    if (n <= 0 || (size_t)n >= sizeof(linea)) {
        return;
    }
    dma_channel_transfer_from_buffer_now((uint)canal_dma, linea, (uint32_t)n);
    seq++;
}

/* Valor de un digito hexadecimal en mayuscula, o -1 si no lo es. */
static int valor_hex(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

/* Revisa "carga*XX" y ejecuta la orden; false si algo falla y la trama se descarta entera. */
static bool ejecutar_trama(void) {
    if (n_trama < 4u || trama[n_trama - 3u] != '*') {
        return false;
    }
    const uint32_t n_carga = n_trama - 3u;
    uint8_t suma = 0u;
    for (uint32_t i = 0u; i < n_carga; i++) {
        suma ^= (uint8_t)trama[i];
    }
    const int alto = valor_hex(trama[n_trama - 2u]);
    const int bajo = valor_hex(trama[n_trama - 1u]);
    if (alto < 0 || bajo < 0 || suma != (uint8_t)(alto * 16 + bajo)) {
        return false;
    }
    if (n_carga == 1u && memchr(ORDENES, trama[0], sizeof(ORDENES) - 1u) != NULL) {
        if (al_recibir_orden != NULL) {
            al_recibir_orden(trama[0]);
        }
        return true;
    }
    if (trama[0] != 'M' || n_carga < 3u) {
        return false;
    }
    uint32_t rpm = 0u;
    for (uint32_t i = 1u; i < n_carga; i++) {
        if (trama[i] < '0' || trama[i] > '9') {
            return false;
        }
        rpm = rpm * 10u + (uint32_t)(trama[i] - '0');
    }
    if (al_recibir_velocidad != NULL) {
        al_recibir_velocidad((float)rpm);
    }
    return true;
}

/* Abandona la trama a medias, si habia una, y la cuenta como rechazada. */
static void descartar_trama(void) {
    if (en_trama) {
        ordenes_rechazadas++;
    }
    en_trama = false;
}

/* Junta los bytes entre # y fin de linea; # reinicia la trama y si sobran bytes se descarta. */
static void leer_caracter(char c) {
    if (c == '#') {
        descartar_trama();
        en_trama = true;
        n_trama = 0u;
    } else if (!en_trama) {
        return;
    } else if (c == '\n') {
        en_trama = false;
        if (!ejecutar_trama()) {
            ordenes_rechazadas++;
        }
    } else if (n_trama >= TRAMA_MAX) {
        descartar_trama();
    } else {
        trama[n_trama++] = c;
    }
}

bool wifi_iniciar(void) {
    estado_web = (navegacion_estado_t){ 0 };

    uart_init(UART_ESP, UART_ESP_BAUDIOS);
    gpio_set_function(PIN_UART_ESP_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_UART_ESP_RX, GPIO_FUNC_UART);
    gpio_pull_up(PIN_UART_ESP_RX);   /* sin cable queda en reposo y no llega basura */

    /* DMA de 8 bits de la linea al registro de datos, al ritmo que pida la UART */
    canal_dma = dma_claim_unused_channel(false);
    if (canal_dma < 0) {
        return false;
    }
    dma_channel_config c = dma_channel_get_default_config((uint)canal_dma);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, true);
    channel_config_set_write_increment(&c, false);
    channel_config_set_dreq(&c, uart_get_dreq_num(UART_ESP, true));
    dma_channel_configure((uint)canal_dma, &c, &uart_get_hw(UART_ESP)->dr, linea, 0u, false);

    iniciado = true;
    printf("Wi-Fi: UART con la ESP32 (TX GP%u, RX GP%u, %lu baudios)\n",
           (unsigned)PIN_UART_ESP_TX, (unsigned)PIN_UART_ESP_RX, (unsigned long)UART_ESP_BAUDIOS);
    return true;
}

void wifi_atender(void) {
    static uint32_t n_envio = 0u;

    if (!iniciado) {
        return;
    }
    /* La FIFO guarda 32 bytes: a 25 ms entre lecturas no se pierde ninguna orden */
    while (uart_is_readable(UART_ESP)) {
        const uint32_t dato = uart_get_hw(UART_ESP)->dr;
        if (dato & UART_ERRORES) {
            descartar_trama();   /* byte con error de trama, paridad, break o desborde */
        } else {
            leer_caracter((char)(dato & 0xFFu));
        }
    }
    if (++n_envio >= LLAMADAS_ENVIO) {
        n_envio = 0u;
        enviar_trayectoria();
    }
}

void wifi_registrar_orden(void (*al_recibir)(char orden)) {
    al_recibir_orden = al_recibir;
}

void wifi_registrar_velocidad(void (*al_recibir)(float rpm)) {
    al_recibir_velocidad = al_recibir;
}

void wifi_actualizar_sensores(const wifi_sensores_t *s) {
    sensores = *s;
}

void wifi_actualizar_estado(const navegacion_estado_t *e) {
    estado_web = *e;
}

bool wifi_conectado(void) {
    return iniciado;
}
