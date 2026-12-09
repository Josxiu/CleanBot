/* Prueba en placa del cableado del ToF: pregunta su identificador por I2C cada 0,5 s y dice si responde. */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#include "config.h"

#define TOF_DIRECCION   0x29u       /* direccion I2C del VL53L0X */
#define REG_MODELO      0xC0u       /* identificador del modelo: 0xEE en el VL53L0X */
#define ESPERA_US       5000u       /* sin respuesta en 5 ms: no responde */

int main(void) {
    stdio_init_all();
    i2c_init(TOF_BUS_I2C, 100000u);
    gpio_set_function(TOF_PIN_SDA, GPIO_FUNC_I2C);
    gpio_set_function(TOF_PIN_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(TOF_PIN_SDA);
    gpio_pull_up(TOF_PIN_SCL);
    gpio_init(TOF_PIN_IRQ);
    gpio_set_dir(TOF_PIN_IRQ, GPIO_IN);
    gpio_pull_up(TOF_PIN_IRQ);
    sleep_ms(1500);
    printf("Prueba de conexion del ToF: SDA=GP%u (pin 1), SCL=GP%u (pin 2), GPIO1=GP%u (pin 11)\n",
           TOF_PIN_SDA, TOF_PIN_SCL, TOF_PIN_IRQ);

    uint32_t n = 0u;
    while (true) {
        uint8_t reg = REG_MODELO;
        uint8_t id = 0u;
        int r = i2c_write_timeout_us(TOF_BUS_I2C, TOF_DIRECCION, &reg, 1, true, ESPERA_US);
        if (r == 1) {
            r = i2c_read_timeout_us(TOF_BUS_I2C, TOF_DIRECCION, &id, 1, false, ESPERA_US);
        }
        const bool sda = gpio_get(TOF_PIN_SDA);
        const bool scl = gpio_get(TOF_PIN_SCL);
        if (r == 1 && id == 0xEEu) {
            printf("[%lu] OK: el ToF responde (ID 0x%02X) | GPIO1=%u\n", (unsigned long)n, id,
                   (unsigned)gpio_get(TOF_PIN_IRQ));
        } else if (r == 1) {
            printf("[%lu] RARO: algo responde en 0x29 pero con ID 0x%02X\n", (unsigned long)n, id);
        } else {
            printf("[%lu] NO RESPONDE (codigo %d) | lineas en reposo: SDA=%u SCL=%u%s\n",
                   (unsigned long)n, r, (unsigned)sda, (unsigned)scl,
                   (!sda || !scl) ? "  <- linea en 0: cable a GND o sensor trabado" : "");
        }
        n++;
        sleep_ms(500);
    }
}
