/* Servicio de distancia: independiente de motores, LED, USB y Wi-Fi. */
#include "tof.h"
#include "distancia.h"
#include "pico/stdlib.h"
#include "hardware/irq.h"
#include <string.h>

#define CONSULTA_NIVEL_US 5000u
static distancia_t sensor;
static obstaculo_t detector;
static muestra_t muestra;
static tof_config_t cfg;
static tof_info_t info;
static volatile uint32_t irq_total;
static uint32_t irq_atendidas;
static uint64_t ultima_consulta;
static bool iniciado, intento;

/* Manejador raw solo para este pin, compatible con otros IRQ de GPIO. */
static void al_gpio(void) {
    uint32_t eventos = gpio_get_irq_event_mask(cfg.irq);
    if (eventos & GPIO_IRQ_EDGE_FALL) {
        gpio_acknowledge_irq(cfg.irq, GPIO_IRQ_EDGE_FALL);
        irq_total++;
    }
}

static void fallo(const char *motivo) {
    obstaculo_fallo(&detector);
    info.motivo = motivo;
    info.valida = false;
    if (iniciado) gpio_set_irq_enabled(cfg.irq, GPIO_IRQ_EDGE_FALL, false);
}

bool tof_iniciar(const tof_config_t *config) {
    /* Un solo arranque por encendido; para recuperar un fallo, reiniciar. */
    if (intento) return iniciado && detector.estado != TOF_FALLO;
    intento = true;
    memset(&info, 0, sizeof(info));
    obstaculo_iniciar(&detector, time_us_64());
    info.motivo = "inicio";
    if (!config || !config->bus || config->irq >= 30u ||
        config->sda >= 30u || config->scl >= 30u ||
        config->irq == config->sda || config->irq == config->scl ||
        config->sda == config->scl || config->frecuencia_hz == 0u) {
        fallo("configuracion"); return false;
    }
    cfg = *config;
    sensor.bus = cfg.bus;
    info.frecuencia_hz = i2c_init(cfg.bus, cfg.frecuencia_hz);
    gpio_set_function(cfg.sda, GPIO_FUNC_I2C);
    gpio_set_function(cfg.scl, GPIO_FUNC_I2C);
    gpio_pull_up(cfg.sda);
    gpio_pull_up(cfg.scl);
    gpio_init(cfg.irq);
    gpio_set_dir(cfg.irq, GPIO_IN);
    gpio_disable_pulls(cfg.irq); /* Pull-up del carrier, no imponer 3.3 V. */
    sleep_ms(100);
    if (!distancia_iniciar(&sensor)) { fallo(sensor.etapa); return false; }
    gpio_add_raw_irq_handler_masked(1u << cfg.irq, al_gpio);
    gpio_acknowledge_irq(cfg.irq, GPIO_IRQ_EDGE_FALL);
    gpio_set_irq_enabled(cfg.irq, GPIO_IRQ_EDGE_FALL, true);
    irq_set_enabled(IO_IRQ_BANK0, true); /* No modificar prioridad de encoders. */
    iniciado = true;
    if (!distancia_continua_iniciar(&sensor)) { fallo(sensor.etapa); return false; }
    obstaculo_iniciar(&detector, time_us_64());
    info.motivo = "esperando_datos";
    return true;
}

void tof_vigilar(void) {
    if (!iniciado || detector.estado == TOF_FALLO) return;
    obstaculo_vigilar(&detector, time_us_64());
    if (detector.estado == TOF_FALLO) fallo("sin_muestras_150ms");
    else if (detector.estado == TOF_NO_VALIDO) info.motivo = "sin_distancia_valida";
}

void tof_atender(void) {
    tof_vigilar();
    if (!iniciado || detector.estado == TOF_FALLO) return;
    uint64_t ahora = time_us_64();
    uint32_t irq = irq_total;
    bool evento = irq != irq_atendidas;
    bool nivel = !gpio_get(cfg.irq) && ahora - ultima_consulta >= CONSULTA_NIVEL_US;
    if (!evento && !nivel) return;
    irq_atendidas = irq;
    ultima_consulta = ahora;
    bool listo;
    if (!distancia_resultado_listo(&sensor, &listo)) { fallo(sensor.etapa); return; }
    if (!listo) return;
    if (!distancia_continua_leer(&sensor, &muestra)) { fallo(sensor.etapa); return; }
    ahora = time_us_64();
    info.intervalo_us = info.muestras ? (uint32_t)(ahora - detector.ultima_muestra_us) : 0u;
    info.muestras++;
    if (!evento) info.por_nivel++;
    if (!muestra.candidata) info.invalidas++;
    info.raw_mm = muestra.mm;
    info.estado_bruto = muestra.estado_bruto;
    info.lectura_us = muestra.espera_us;
    info.valida = muestra.candidata;
    const bool sin_retorno = obstaculo_codigo_sin_retorno(muestra.estado_bruto, muestra.mm);
    if (sin_retorno) obstaculo_actualizar_sin_retorno(&detector, ahora);
    else obstaculo_actualizar(&detector, muestra.candidata, muestra.mm, ahora);
    if (detector.estado == TOF_FALLO) fallo("sin_muestras_150ms");
    else if (sin_retorno) info.motivo = detector.estado == TOF_SIN_RETORNO ? "sin_retorno_marcha_reducida" : "confirmando_sin_retorno";
    else if (!muestra.candidata && (muestra.mm == 8190u || muestra.mm == 8191u)) info.motivo = "codigo_819x_no_valido";
    else if (detector.estado == TOF_NO_VALIDO) info.motivo = "sin_distancia_valida";
    else if (!muestra.candidata) info.motivo = "invalida_transitoria";
    /* El permiso degradado no certifica que el camino este libre. */
    else info.motivo = "ok";
}

bool tof_puede_avanzar(void) {
    return iniciado && obstaculo_puede_avanzar(&detector, time_us_64());
}

void tof_obtener_estado(tof_info_t *out) {
    if (!out) return;
    *out = info;
    out->estado = detector.estado;
    out->filtro_mm = detector.filtrada_mm;
    out->invalidas_seguidas = detector.invalidas_seguidas;
    out->irq = irq_total;
    out->puede_avanzar = tof_puede_avanzar();
    uint64_t edad = detector.hay_valida ? (time_us_64() - detector.ultima_valida_us)/1000u : UINT32_MAX;
    out->edad_valida_ms = edad > UINT32_MAX ? UINT32_MAX : (uint32_t)edad;
}
