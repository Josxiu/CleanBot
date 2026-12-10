/* Subsistema Wi-Fi nativo de la Pico W (RF-05): pico_cyw43_arch_lwip_poll sondeado con flag_wifi.
 * - UDP 5005: linea de estado cada 100 ms al PC que manda "hola" al 5006, o en difusion.
 * - UDP 5006: "hola" del visor y ordenes "orden:Z" / "orden:M80".
 * - HTTP 80: pagina del celular en http://cleanbot.local/ o la IP (GET /), estado en JSON (GET /estado) y ordenes (GET /orden?c=Z).
 * Los callbacks de lwIP corren dentro de cyw43_arch_poll() (contexto de main, no ISR): solo
 * validan y encolan la orden; se ejecuta en wifi_atender despues del sondeo. */
#include "wifi.h"
#include "config.h"
#include "succion.h"
#include "traccion.h"

#include <stdio.h>
#include <string.h>
#include "pico/cyw43_arch.h"
#include "pico/time.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "lwip/udp.h"
#include "lwip/apps/mdns.h"

#include "pagina_html.h"   /* PAGINA_HTML[]: firmware/web/pagina.html, generado por CMake */

/** Redes y claves en wifi_secrets.h (no se sube a git); ver wifi_secrets_ejemplo.h. */
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#warning "Falta firmware/include/wifi_secrets.h: el robot no se conectara a ninguna red"
#define WIFI_REDES { { "TU_RED_WIFI", "TU_CLAVE_WIFI" } }
#endif

#define HTTP_PUERTO     80u
#define LLAMADAS_ENVIO  (WIFI_ENVIO_PERIODO_MS / WIFI_PERIODO_MS)
#define LINEA_MAX       250u    /**< el visor lee hasta 256 bytes por paquete */
#define JSON_MAX        640u
#define CARGA_MAX       4u      /**< lo mas largo: M150 */
#define COLA_ORDENES    8u
#define CONEXIONES      6u      /**< la pagina pide /estado cada 500 ms; varios celulares a la vez */
#define HTTP_POLL_MAX   10u     /**< tcp_poll cada ~1 s: una conexion trabada se aborta a los 10 s */

typedef struct {
    const char *ssid;
    const char *clave;
} red_t;

typedef struct {
    char carga[CARGA_MAX];
    uint8_t n;
} orden_t;

typedef struct {
    bool en_uso;
    bool respondida;
    struct tcp_pcb *pcb;
    const uint8_t *datos;   /* resto del cuerpo que falta escribir (pagina en flash) */
    uint32_t restante;
    uint32_t sin_confirmar; /* bytes escritos que el celular aun no confirma */
    uint8_t polls;
} conexion_t;

static const char ORDENES[] = "BZLDCRVA";
static const red_t REDES[] = WIFI_REDES;
#define N_REDES (sizeof(REDES) / sizeof(REDES[0]))

static bool iniciado = false;
static navegacion_estado_t estado_web;
static wifi_sensores_t sensores;
static void (*al_recibir_orden)(char) = NULL;
static void (*al_recibir_velocidad)(float) = NULL;

static struct udp_pcb *pcb_udp = NULL;
static ip_addr_t ip_pc;
static bool hay_pc = false;
static uint32_t t_pc_ms = 0u;
static uint32_t seq = 0u;
static uint32_t ordenes_rechazadas = 0u;   /**< ordenes con formato invalido */
static int estado_enlace = CYW43_LINK_DOWN;
static uint32_t red_actual = 0u;

static orden_t cola[COLA_ORDENES];
static uint32_t cola_ini = 0u;
static uint32_t cola_n = 0u;

static conexion_t conexiones[CONEXIONES];

static uint32_t ahora_ms(void) {
    return to_ms_since_boot(get_absolute_time());
}

/** Una letra de ORDENES, o M y 2 o 3 digitos de RPM; si cumple, queda en cola para wifi_atender. */
static void recibir_orden(const char *carga, uint32_t n) {
    bool valida = (n == 1u && memchr(ORDENES, carga[0], sizeof(ORDENES) - 1u) != NULL);
    if (!valida && n >= 3u && n <= CARGA_MAX && carga[0] == 'M') {
        valida = true;
        for (uint32_t i = 1u; i < n; i++) {
            if (carga[i] < '0' || carga[i] > '9') {
                valida = false;
            }
        }
    }
    if (!valida || cola_n >= COLA_ORDENES) {
        ordenes_rechazadas++;
        return;
    }
    orden_t *o = &cola[(cola_ini + cola_n) % COLA_ORDENES];
    memcpy(o->carga, carga, n);
    o->n = (uint8_t)n;
    cola_n++;
}

/** Ejecuta las ordenes encoladas por los callbacks de UDP y HTTP. */
static void ejecutar_ordenes(void) {
    while (cola_n > 0u) {
        const orden_t o = cola[cola_ini];
        cola_ini = (cola_ini + 1u) % COLA_ORDENES;
        cola_n--;
        if (o.n == 1u) {
            if (al_recibir_orden != NULL) {
                al_recibir_orden(o.carga[0]);
            }
            continue;
        }
        uint32_t rpm = 0u;
        for (uint32_t i = 1u; i < o.n; i++) {
            rpm = rpm * 10u + (uint32_t)(o.carga[i] - '0');
        }
        if (al_recibir_velocidad != NULL) {
            al_recibir_velocidad((float)rpm);
        }
    }
}

/** seq,t_ms,x_mm,y_mm,yaw_deg,modo,alerta,meta_a,rpm_a,meta_b,rpm_b,pwm_a,pwm_b,
 * tof_mm,tof,borde,succion,succion_permitida,vel,choque,inclinacion,imu_fallos,pausa,
 * rumbo_meta,rutina,imu_muestras,ordenes_rechazadas (27 campos, la linea de trayectoria_udp.py). */
static int armar_linea(char *linea, size_t tam) {
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    return snprintf(linea, tam,
                    "%lu,%lu,%.1f,%.1f,%.2f,%s,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%u,%s,%u,%u,%u,%.0f,%u,%.1f,%lu,%u,%.1f,%s,%lu,%lu\n",
                    (unsigned long)seq, (unsigned long)ahora_ms(),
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
}

/** Mismos campos en JSON, con las claves que lee pagina.html. */
static int armar_json(char *json, size_t tam) {
    traccion_estado_t tr;
    traccion_obtener_estado(&tr);
    return snprintf(json, tam,
                    "{\"pico\":true,\"seq\":%lu,\"t\":%lu,\"x\":%.1f,\"y\":%.1f,\"yaw\":%.2f,"
                    "\"modo\":\"%s\",\"alerta\":\"%s\",\"rpm_a\":%.1f,\"rpm_b\":%.1f,"
                    "\"tof_mm\":%u,\"tof\":\"%s\",\"borde\":%u,\"succion\":%u,\"succion_permitida\":%u,"
                    "\"vel\":%.0f,\"choque\":%u,\"incl\":%.1f,\"imu_fallos\":%lu,\"pausa\":%u,"
                    "\"rumbo_meta\":%.1f,\"rutina\":\"%s\",\"imu_muestras\":%lu,\"rechazadas\":%lu}",
                    (unsigned long)seq, (unsigned long)ahora_ms(),
                    estado_web.x_mm, estado_web.y_mm, estado_web.yaw_deg,
                    navegacion_nombre_modo(estado_web.modo),
                    navegacion_nombre_alerta(estado_web.alerta),
                    tr.rpm_a, tr.rpm_b,
                    (unsigned)estado_web.distancia_mm, obstaculo_nombre(estado_web.estado_tof),
                    (unsigned)sensores.borde,
                    (unsigned)succion_encendida(), (unsigned)succion_permitida(),
                    navegacion_velocidad(), (unsigned)sensores.choque, sensores.inclinacion,
                    (unsigned long)sensores.imu_fallos, (unsigned)estado_web.pausada,
                    estado_web.rumbo_meta_deg, navegacion_nombre_rutina(estado_web.rutina),
                    (unsigned long)sensores.imu_muestras, (unsigned long)ordenes_rechazadas);
}

static bool pc_activo(void) {
    return hay_pc && (ahora_ms() - t_pc_ms) < WIFI_PC_VIGENTE_MS;
}

/** Manda la linea al PC del ultimo "hola" o, sin PC, a la difusion de la red (ej. 192.168.137.255). */
static void enviar_trayectoria(void) {
    char linea[LINEA_MAX];
    const int n = armar_linea(linea, sizeof(linea));
    if (n <= 0 || (size_t)n >= sizeof(linea)) {
        return;
    }
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)n, PBUF_RAM);
    if (p == NULL) {
        return;
    }
    memcpy(p->payload, linea, (size_t)n);
    ip_addr_t destino;
    if (pc_activo()) {
        ip_addr_copy(destino, ip_pc);
    } else {
        const uint32_t ip = ip4_addr_get_u32(netif_ip4_addr(netif_default));
        const uint32_t mascara = ip4_addr_get_u32(netif_ip4_netmask(netif_default));
        ip_addr_set_ip4_u32(&destino, ip | ~mascara);
    }
    if (udp_sendto(pcb_udp, p, &destino, WIFI_UDP_PUERTO) == ERR_OK) {
        seq++;
    }
    pbuf_free(p);
}

/** Cualquier paquete al 5006 marca al PC como vigente; "orden:<carga>" ademas trae una orden. */
static void al_recibir_udp(void *arg, struct udp_pcb *pcb, struct pbuf *p, const ip_addr_t *origen, u16_t puerto) {
    (void)arg;
    (void)pcb;
    (void)puerto;
    char datos[32];
    uint32_t n = pbuf_copy_partial(p, datos, sizeof(datos), 0u);
    pbuf_free(p);
    if (!hay_pc || !ip_addr_cmp(&ip_pc, origen)) {
        printf("Wi-Fi: PC conectado %s\n", ipaddr_ntoa(origen));
    }
    ip_addr_copy(ip_pc, *origen);
    hay_pc = true;
    t_pc_ms = ahora_ms();

    if (n <= 6u || memcmp(datos, "orden:", 6u) != 0) {
        return;
    }
    while (n > 6u && (datos[n - 1u] == '\n' || datos[n - 1u] == '\r' || datos[n - 1u] == ' ')) {
        n--;
    }
    recibir_orden(&datos[6], n - 6u);
}

static void liberar_conexion(conexion_t *c) {
    c->en_uso = false;
    c->pcb = NULL;
}

/** Cierra la conexion; si lwIP no puede, la aborta (devuelve ERR_ABRT para el callback). */
static err_t cerrar_conexion(conexion_t *c) {
    struct tcp_pcb *pcb = c->pcb;
    liberar_conexion(c);
    tcp_arg(pcb, NULL);
    tcp_recv(pcb, NULL);
    tcp_sent(pcb, NULL);
    tcp_err(pcb, NULL);
    tcp_poll(pcb, NULL, 0u);
    if (tcp_close(pcb) != ERR_OK) {
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    return ERR_OK;
}

/** Escribe lo que quepa del cuerpo en flash (sin copiar); el resto sigue en al_enviar_tcp. */
static err_t seguir_enviando(conexion_t *c) {
    while (c->restante > 0u) {
        uint32_t n = tcp_sndbuf(c->pcb);
        if (n > c->restante) {
            n = c->restante;
        }
        if (n == 0u) {
            break;
        }
        const u8_t banderas = (n < c->restante) ? TCP_WRITE_FLAG_MORE : 0u;
        if (tcp_write(c->pcb, c->datos, (u16_t)n, banderas) != ERR_OK) {
            break;   /* cola de lwIP llena: se reintenta cuando confirme lo enviado */
        }
        c->datos += n;
        c->restante -= n;
        c->sin_confirmar += n;
    }
    tcp_output(c->pcb);
    return ERR_OK;
}

static err_t al_enviar_tcp(void *arg, struct tcp_pcb *pcb, u16_t len) {
    (void)pcb;
    conexion_t *c = (conexion_t *)arg;
    c->polls = 0u;
    c->sin_confirmar = (len < c->sin_confirmar) ? c->sin_confirmar - len : 0u;
    if (c->restante > 0u) {
        return seguir_enviando(c);
    }
    if (c->sin_confirmar == 0u) {
        return cerrar_conexion(c);
    }
    return ERR_OK;
}

/** Arma la cabecera y el cuerpo; textos cortos se copian, la pagina sale de flash por tramos. */
static err_t responder(conexion_t *c, const char *tipo, const uint8_t *cuerpo, uint32_t n_cuerpo, bool copiar) {
    char cab[160];
    const int n_cab = snprintf(cab, sizeof(cab),
                               "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nCache-Control: no-store\r\n"
                               "Content-Length: %lu\r\nConnection: close\r\n\r\n",
                               tipo, (unsigned long)n_cuerpo);
    if (n_cab <= 0 || (size_t)n_cab >= sizeof(cab)
            || tcp_write(c->pcb, cab, (u16_t)n_cab, TCP_WRITE_FLAG_COPY | TCP_WRITE_FLAG_MORE) != ERR_OK) {
        return cerrar_conexion(c);
    }
    c->sin_confirmar = (uint32_t)n_cab;
    if (copiar) {
        if (tcp_write(c->pcb, cuerpo, (u16_t)n_cuerpo, TCP_WRITE_FLAG_COPY) != ERR_OK) {
            return cerrar_conexion(c);
        }
        c->sin_confirmar += n_cuerpo;
        c->restante = 0u;
        tcp_output(c->pcb);
        return ERR_OK;
    }
    c->datos = cuerpo;
    c->restante = n_cuerpo;
    return seguir_enviando(c);
}

/** Lee la ruta de "GET /ruta HTTP/1.1" y responde una sola vez por conexion. */
static err_t al_recibir_tcp(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
    conexion_t *c = (conexion_t *)arg;
    if (p == NULL) {
        return cerrar_conexion(c);   /* el celular cerro su lado */
    }
    if (err != ERR_OK) {
        pbuf_free(p);
        return err;
    }
    char pedido[64];
    const uint32_t n = pbuf_copy_partial(p, pedido, sizeof(pedido) - 1u, 0u);
    tcp_recved(pcb, p->tot_len);
    pbuf_free(p);
    if (c->respondida) {
        return ERR_OK;
    }
    c->respondida = true;
    pedido[n] = '\0';

    const char *ruta = strchr(pedido, ' ');
    ruta = (ruta != NULL) ? ruta + 1 : "/";
    if (strncmp(ruta, "/estado", 7) == 0) {
        char json[JSON_MAX];
        const int n_json = armar_json(json, sizeof(json));
        if (n_json <= 0 || (size_t)n_json >= sizeof(json)) {
            return cerrar_conexion(c);
        }
        return responder(c, "application/json", (const uint8_t *)json, (uint32_t)n_json, true);
    }
    if (strncmp(ruta, "/orden?c=", 9) == 0) {
        const char *carga = ruta + 9;
        const char *fin = strchr(carga, ' ');
        recibir_orden(carga, (fin != NULL) ? (uint32_t)(fin - carga) : 0u);
        return responder(c, "text/plain", (const uint8_t *)"ok", 2u, true);
    }
    return responder(c, "text/html; charset=utf-8", PAGINA_HTML, (uint32_t)sizeof(PAGINA_HTML), false);
}

/** lwIP ya libero el pcb (reset o error): solo se libera la ranura. */
static void al_fallar_tcp(void *arg, err_t err) {
    (void)err;
    if (arg != NULL) {
        liberar_conexion((conexion_t *)arg);
    }
}

/** Cada ~1 s: reintenta escribir y aborta la conexion si lleva 10 s sin avanzar. */
static err_t al_sondear_tcp(void *arg, struct tcp_pcb *pcb) {
    conexion_t *c = (conexion_t *)arg;
    if (++c->polls >= HTTP_POLL_MAX) {
        liberar_conexion(c);
        tcp_arg(pcb, NULL);
        tcp_abort(pcb);
        return ERR_ABRT;
    }
    if (c->restante > 0u) {
        return seguir_enviando(c);
    }
    return ERR_OK;
}

static err_t al_aceptar(void *arg, struct tcp_pcb *nuevo, err_t err) {
    (void)arg;
    if (err != ERR_OK || nuevo == NULL) {
        return ERR_VAL;
    }
    conexion_t *c = NULL;
    for (uint32_t i = 0u; i < CONEXIONES; i++) {
        if (!conexiones[i].en_uso) {
            c = &conexiones[i];
            break;
        }
    }
    if (c == NULL) {
        tcp_abort(nuevo);   /* sin ranura libre: el navegador reintenta */
        return ERR_ABRT;
    }
    *c = (conexion_t){ .en_uso = true, .pcb = nuevo };
    tcp_arg(nuevo, c);
    tcp_recv(nuevo, al_recibir_tcp);
    tcp_sent(nuevo, al_enviar_tcp);
    tcp_err(nuevo, al_fallar_tcp);
    tcp_poll(nuevo, al_sondear_tcp, 2u);
    return ERR_OK;
}

static void conectar(void) {
    const red_t *r = &REDES[red_actual];
    const uint32_t auth = (r->clave[0] == '\0') ? CYW43_AUTH_OPEN : CYW43_AUTH_WPA2_AES_PSK;
    printf("Wi-Fi: conectando a '%s'...\n", r->ssid);
    cyw43_arch_wifi_connect_async(r->ssid, r->clave, auth);
}

/** Informa por USB los cambios del enlace y prende el LED de la placa al conectar. */
static void revisar_enlace(int nuevo) {
    if (nuevo == estado_enlace) {
        return;
    }
    estado_enlace = nuevo;
    if (nuevo == CYW43_LINK_UP) {
        static bool mdns_activo = false;
        struct netif *n = &cyw43_state.netif[CYW43_ITF_STA];
        if (!mdns_activo) {
            mdns_activo = (mdns_resp_add_netif(n, WIFI_NOMBRE) == ERR_OK);
            if (mdns_activo) {
                mdns_resp_add_service(n, WIFI_NOMBRE, "_http", DNSSD_PROTO_TCP, HTTP_PUERTO, NULL, NULL);
            }
        } else {
            mdns_resp_restart(n);   /* se reconecto: anunciar el nombre otra vez */
        }
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
        printf("Wi-Fi conectado a '%s'. Pagina: http://%s.local/ o http://%s/  Estado: UDP %u\n",
               REDES[red_actual].ssid, WIFI_NOMBRE, ip4addr_ntoa(netif_ip4_addr(netif_default)),
               (unsigned)WIFI_UDP_PUERTO);
        return;
    }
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
    printf("Wi-Fi '%s': %s\n", REDES[red_actual].ssid, texto);
}

bool wifi_iniciar(void) {
    estado_web = (navegacion_estado_t){ 0 };

    if (cyw43_arch_init() != 0) {
        printf("Wi-Fi: el chip CYW43 no responde; el robot sigue sin Wi-Fi.\n");
        return false;
    }
    cyw43_arch_enable_sta_mode();
    netif_set_hostname(&cyw43_state.netif[CYW43_ITF_STA], WIFI_NOMBRE);
    mdns_resp_init();
    /* Sin ahorro de energia: con el, los paquetes salen con cientos de ms de retraso */
    cyw43_wifi_pm(&cyw43_state, CYW43_NONE_PM);

    pcb_udp = udp_new_ip_type(IPADDR_TYPE_V4);
    if (pcb_udp == NULL || udp_bind(pcb_udp, IP_ANY_TYPE, WIFI_HOLA_PUERTO) != ERR_OK) {
        return false;
    }
    udp_recv(pcb_udp, al_recibir_udp, NULL);

    struct tcp_pcb *srv = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (srv == NULL) {
        return false;
    }
    if (tcp_bind(srv, IP_ANY_TYPE, HTTP_PUERTO) != ERR_OK) {
        tcp_close(srv);
        return false;
    }
    struct tcp_pcb *escucha = tcp_listen_with_backlog(srv, CONEXIONES);
    if (escucha == NULL) {
        tcp_close(srv);
        return false;
    }
    tcp_accept(escucha, al_aceptar);

    iniciado = true;
    conectar();   /* sigue en segundo plano; wifi_atender revisa el resultado */
    return true;
}

void wifi_atender(void) {
    static uint32_t n_envio = 0u;
    static uint32_t t_intento_ms = 0u;

    if (!iniciado) {
        return;
    }
    cyw43_arch_poll();          /* lwIP y el chip: aqui corren los callbacks de UDP y HTTP */
    ejecutar_ordenes();

    const int enlace = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
    revisar_enlace(enlace);
    if (enlace == CYW43_LINK_UP) {
        t_intento_ms = ahora_ms();
        if (++n_envio >= LLAMADAS_ENVIO) {
            n_envio = 0u;
            enviar_trayectoria();
        }
        return;
    }
    /* Sin conexion (fallo o se cayo la red): probar la siguiente red cada WIFI_REINTENTO_MS */
    if (enlace != CYW43_LINK_JOIN && enlace != CYW43_LINK_NOIP
            && ahora_ms() - t_intento_ms >= WIFI_REINTENTO_MS) {
        t_intento_ms = ahora_ms();
        red_actual = (red_actual + 1u) % N_REDES;
        conectar();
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
    return iniciado && cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) == CYW43_LINK_UP;
}
