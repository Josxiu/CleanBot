/* Subsistema Wi-Fi Pico W: pico_cyw43_arch_lwip_poll, pagina HTTP de estado (RF-05)
 * y trayectoria por UDP en difusion para el PC. */
#include "wifi.h"
#include "config.h"
#include "traccion.h"
#include "wifi_config.h"

#include <stdio.h>
#include <string.h>
#include "pico/cyw43_arch.h"
#include "pico/time.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "lwip/udp.h"

#define HTTP_PUERTO                 80u
#define LLAMADAS_ENVIO              (WIFI_ENVIO_PERIODO_MS / WIFI_PERIODO_MS)
#define LLAMADAS_REINTENTO          (WIFI_REINTENTO_MS / WIFI_PERIODO_MS)
#define LINEA_MAX                   160u

static bool iniciado = false;
static navegacion_estado_t estado_web;
static struct udp_pcb *pcb_udp = NULL;
static uint32_t seq = 0u;
static int estado_enlace = CYW43_LINK_DOWN;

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

/* Manda seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b
 * a la direccion de difusion de la red. */
static void enviar_trayectoria(void) {
    char linea[LINEA_MAX];
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    const uint32_t t_ms = to_ms_since_boot(get_absolute_time());
    const int n = snprintf(linea, sizeof(linea),
                           "%lu,%lu,%.1f,%.1f,%.2f,%s,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n",
                           (unsigned long)seq, (unsigned long)t_ms,
                           estado_web.x_mm, estado_web.y_mm, estado_web.yaw_deg,
                           navegacion_nombre_modo(estado_web.modo),
                           navegacion_nombre_alerta(estado_web.alerta),
                           tr.meta_a, tr.rpm_a, tr.meta_b, tr.rpm_b, tr.pwm_a, tr.pwm_b);
    if (n <= 0 || (size_t)n >= sizeof(linea)) {
        return;
    }
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)n, PBUF_RAM);
    if (p == NULL) {
        return;
    }
    memcpy(p->payload, linea, (size_t)n);

    /* Difusion dirigida: IP de la Pico con los bits de host en 1 (ej. 192.168.137.255) */
    const uint32_t ip = ip4_addr_get_u32(netif_ip4_addr(netif_default));
    const uint32_t mascara = ip4_addr_get_u32(netif_ip4_netmask(netif_default));
    ip_addr_t destino;
    ip_addr_set_ip4_u32(&destino, ip | ~mascara);
    if (udp_sendto(pcb_udp, p, &destino, WIFI_UDP_PUERTO) == ERR_OK) {
        seq++;
    }
    pbuf_free(p);
}

/* Informa por USB los cambios del enlace y prende el LED al conectar. */
static void revisar_enlace(int nuevo) {
    if (nuevo == estado_enlace) {
        return;
    }
    estado_enlace = nuevo;
    if (nuevo == CYW43_LINK_UP) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
        printf("Wi-Fi conectado. Pagina: http://%s/  Trayectoria: UDP %u\n",
               ip4addr_ntoa(netif_ip4_addr(netif_default)), (unsigned)WIFI_UDP_PUERTO);
    } else {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
        const char *texto = "desconectado";
        if (nuevo == CYW43_LINK_JOIN || nuevo == CYW43_LINK_NOIP) {
            texto = "conectando...";
        } else if (nuevo == CYW43_LINK_BADAUTH) {
            texto = "clave incorrecta";
        } else if (nuevo == CYW43_LINK_NONET) {
            texto = "no encuentra la red (nombre o banda de 5 GHz)";
        } else if (nuevo == CYW43_LINK_FAIL) {
            texto = "fallo la conexion";
        }
        printf("Wi-Fi '%s': %s\n", WIFI_SSID, texto);
    }
}

bool wifi_iniciar(void) {
    memset(&estado_web, 0, sizeof(estado_web));

    if (cyw43_arch_init() != 0) {
        printf("Wi-Fi: error al iniciar CYW43.\n");
        return false;
    }
    iniciado = true;
    cyw43_arch_enable_sta_mode();
    /* Sin ahorro de energia: con el, los paquetes salen con cientos de ms de retraso */
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);

    /* La conexion sigue en segundo plano; wifi_atender revisa el resultado */
    printf("Wi-Fi: conectando a '%s'...\n", WIFI_SSID);
    cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASS, CYW43_AUTH_WPA2_AES_PSK);

    pcb_udp = udp_new_ip_type(IPADDR_TYPE_V4);
    if (pcb_udp == NULL) {
        return false;
    }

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
    static uint32_t n_envio = 0u;
    static uint32_t n_reintento = 0u;

    if (!iniciado) {
        return;
    }
    cyw43_arch_poll();

    const int enlace = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    revisar_enlace(enlace);

    if (enlace == CYW43_LINK_UP) {
        n_reintento = 0u;
        if (++n_envio >= LLAMADAS_ENVIO) {
            n_envio = 0u;
            enviar_trayectoria();
        }
        return;
    }
    /* Sin conexion (fallo o se cayo la red): reintentar cada WIFI_REINTENTO_MS */
    if (enlace != CYW43_LINK_JOIN && enlace != CYW43_LINK_NOIP
            && ++n_reintento >= LLAMADAS_REINTENTO) {
        n_reintento = 0u;
        cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASS, CYW43_AUTH_WPA2_AES_PSK);
    }
}

void wifi_registrar_orden(void (*al_recibir)(char orden)) {
    (void)al_recibir;   /* este Wi-Fi no recibe ordenes remotas */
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
