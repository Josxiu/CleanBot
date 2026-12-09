/* Diagnostico del chip Wi-Fi CYW43 de la Pico W: inicia el chip, parpadea su LED y busca redes. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

static int redes = 0;
static int mejor_rssi = -127;

static int al_encontrar_red(void *dato, const cyw43_ev_scan_result_t *r) {
    (void)dato;
    if (r) {
        redes++;
        if (r->rssi > mejor_rssi) {
            mejor_rssi = r->rssi;
        }
    }
    return 0;
}

int main(void) {
    stdio_init_all();
    sleep_ms(3000);
    printf("Prueba CYW43: iniciando el chip Wi-Fi...\n");
    const int err = cyw43_arch_init();
    if (err != 0) {
        while (true) {
            printf("FALLA: cyw43_arch_init devolvio %d (el chip no responde)\n", err);
            sleep_ms(2000);
        }
    }
    printf("Chip iniciado. El LED de la placa debe parpadear.\n");
    cyw43_arch_enable_sta_mode();

    while (true) {
        redes = 0;
        mejor_rssi = -127;
        cyw43_wifi_scan_options_t opciones = { 0 };
        const int e = cyw43_wifi_scan(&cyw43_state, &opciones, NULL, al_encontrar_red);
        if (e != 0) {
            printf("FALLA: no se pudo iniciar la busqueda (%d)\n", e);
        }
        for (int i = 0; i < 20; i++) {          /* 5 s parpadeando mientras busca */
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, i % 2);
            sleep_ms(250);
        }
        printf("Busqueda: %d resultados, mejor senal %d dBm, buscando=%d\n",
               redes, mejor_rssi, (int)cyw43_wifi_scan_active(&cyw43_state));
    }
}
