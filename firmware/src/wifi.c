/* Subsistema Wi-Fi Pico W: pico_cyw43_arch_lwip_poll + servidor HTTP minimo en puerto 80. */
#include "wifi.h"
#include "wifi_config.h"

#include <stdio.h>
#include <string.h>
#include "pico/cyw43_arch.h"
#include "lwip/netif.h"
#include "lwip/tcp.h"

#define WIFI_CONEXION_TIMEOUT_MS    15000u
#define HTTP_PUERTO                 80u

static bool iniciado = false;
static navegacion_estado_t estado_web;

static void cerrar_conexion(struct tcp_pcb *pcb) {
    tcp_arg(pcb, NULL);
    tcp_recv(pcb, NULL);
    tcp_sent(pcb, NULL);
    if (tcp_close(pcb) != ERR_OK) {
        tcp_abort(pcb);
    }
}

static err_t al_enviar(void *arg, struct tcp_pcb *pcb, u16_t len) {
    (void)arg;
    (void)len;
    cerrar_conexion(pcb);
    return ERR_OK;
}

static err_t al_recibir(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    (void)arg;
    if (p == NULL) {
        cerrar_conexion(pcb);
        return ERR_OK;
    }
    if (err != ERR_OK) {
        pbuf_free(p);
        return err;
    }

    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);

    char cuerpo[384];
    const int n_cuerpo = snprintf(
        cuerpo, sizeof(cuerpo),
        "<!DOCTYPE html><html><head><meta charset='utf-8'>"
        "<meta http-equiv='refresh' content='1'>"
        "<title>CleanBot</title></head><body>"
        "<h2>CleanBot</h2>"
        "<p><b>Modo:</b> %s</p>"
        "<p><b>Alerta:</b> %s</p>"
        "<p><b>Tiempo de operacion:</b> %lu s</p>"
        "<p><b>Posicion:</b> x=%.1f mm, y=%.1f mm, yaw=%.1f deg</p>"
        "</body></html>",
        navegacion_nombre_modo(estado_web.modo),
        navegacion_nombre_alerta(estado_web.alerta),
        (unsigned long)estado_web.tiempo_operacion_s,
        estado_web.x_mm, estado_web.y_mm, estado_web.yaw_deg
    );

    char resp[512];
    const int n_resp = snprintf(
        resp, sizeof(resp),
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: text/html; charset=utf-8\r\n"
        "Content-Length: %d\r\n"
        "Connection: close\r\n\r\n%s",
        n_cuerpo, cuerpo
    );

    if (n_resp > 0 && (size_t)n_resp < sizeof(resp)) {
        tcp_sent(pcb, al_enviar);
        if (tcp_write(pcb, resp, (u16_t)n_resp, TCP_WRITE_FLAG_COPY) == ERR_OK) {
            tcp_output(pcb);
        } else {
            cerrar_conexion(pcb);
        }
    } else {
        cerrar_conexion(pcb);
    }
    return ERR_OK;
}

static err_t al_aceptar(void *arg, struct tcp_pcb *nuevo, err_t err) {
    (void)arg;
    if (err != ERR_OK || nuevo == NULL) {
        return ERR_VAL;
    }
    tcp_recv(nuevo, al_recibir);
    return ERR_OK;
}

bool wifi_iniciar(void) {
    memset(&estado_web, 0, sizeof(estado_web));

    if (cyw43_arch_init() != 0) {
        printf("Wi-Fi: error al iniciar CYW43.\n");
        return false;
    }
    iniciado = true;
    cyw43_arch_enable_sta_mode();

    printf("Wi-Fi: conectando a '%s'...\n", WIFI_SSID);
    if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASS,
                                           CYW43_AUTH_WPA2_AES_PSK,
                                           WIFI_CONEXION_TIMEOUT_MS) != 0) {
        printf("Wi-Fi: no se pudo conectar.\n");
        return false;
    }

    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    printf("Wi-Fi conectado. Abrir http://%s/\n",
           ip4addr_ntoa(netif_ip4_addr(netif_default)));

    struct tcp_pcb *srv = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (srv == NULL) {
        return false;
    }
    if (tcp_bind(srv, IP_ADDR_ANY, HTTP_PUERTO) != ERR_OK) {
        tcp_close(srv);
        return false;
    }
    struct tcp_pcb *escucha = tcp_listen_with_backlog(srv, 4);
    if (escucha == NULL) {
        tcp_close(srv);
        return false;
    }
    tcp_accept(escucha, al_aceptar);
    return true;
}

void wifi_atender(void) {
    if (iniciado) {
        cyw43_arch_poll();
    }
}

void wifi_actualizar_estado(const navegacion_estado_t *e) {
    estado_web = *e;
}

bool wifi_conectado(void) {
    if (!iniciado) {
        return false;
    }
    return cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_UP;
}
