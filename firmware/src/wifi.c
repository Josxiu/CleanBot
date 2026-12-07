/* Subsistema Wi-Fi por puente ESP32: la Pico manda el estado por UART con DMA y la ESP
 * lo reenvia al PC por UDP y lo muestra en su pagina HTTP (RF-05). */
#include "wifi.h"
#include "borde.h"
#include "config.h"
#include "traccion.h"

#include <stdio.h>
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "pico/time.h"

#define LLAMADAS_ENVIO  (WIFI_ENVIO_PERIODO_MS / WIFI_PERIODO_MS)
#define LINEA_MAX       160u

static bool iniciado = false;
static navegacion_estado_t estado_web;
static char linea[LINEA_MAX];   /* el DMA la lee mientras sale por la UART */
static int canal_dma = -1;
static uint32_t seq = 0u;

/* Arma seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b,
 * tof_mm,tof,borde y la deja saliendo por la UART sin esperar. */
static void enviar_trayectoria(void) {
    if (dma_channel_is_busy((uint)canal_dma)) {
        return;   /* la linea anterior no ha terminado de salir: se salta esta */
    }
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    const uint32_t t_ms = to_ms_since_boot(get_absolute_time());
    const int n = snprintf(linea, sizeof(linea),
                           "%lu,%lu,%.1f,%.1f,%.2f,%s,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%s,%u\n",
                           (unsigned long)seq, (unsigned long)t_ms,
                           estado_web.x_mm, estado_web.y_mm, estado_web.yaw_deg,
                           navegacion_nombre_modo(estado_web.modo),
                           navegacion_nombre_alerta(estado_web.alerta),
                           tr.meta_a, tr.rpm_a, tr.meta_b, tr.rpm_b, tr.pwm_a, tr.pwm_b,
                           (unsigned)estado_web.distancia_mm,
                           obstaculo_nombre(estado_web.estado_tof),
                           (unsigned)borde_lado_actual());
    if (n <= 0 || (size_t)n >= sizeof(linea)) {
        return;
    }
    dma_channel_transfer_from_buffer_now((uint)canal_dma, linea, (uint32_t)n);
    seq++;
}

bool wifi_iniciar(void) {
    estado_web = (navegacion_estado_t){ 0 };

    /* Solo TX: la Pico no recibe nada de la ESP */
    uart_init(UART_ESP, UART_ESP_BAUDIOS);
    gpio_set_function(PIN_UART_ESP_TX, GPIO_FUNC_UART);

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
    printf("Wi-Fi: datos a la ESP32 por UART (GP%u, %lu baudios)\n",
           (unsigned)PIN_UART_ESP_TX, (unsigned long)UART_ESP_BAUDIOS);
    return true;
}

void wifi_atender(void) {
    static uint32_t n_envio = 0u;

    if (!iniciado) {
        return;
    }
    if (++n_envio >= LLAMADAS_ENVIO) {
        n_envio = 0u;
        enviar_trayectoria();
    }
}

void wifi_actualizar_estado(const navegacion_estado_t *e) {
    estado_web = *e;
}

bool wifi_conectado(void) {
    return iniciado;
}
