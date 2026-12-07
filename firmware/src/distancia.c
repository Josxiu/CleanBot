/* Inicializacion VL53L0X adaptada a C/Pico SDK de Adafruit CircuitPython
 * VL53L0X (Tony DiCola, 2017) y Pololu VL53L0X Arduino (2017-2022).
 * Ver docs/LICENCIAS.txt. Perfil fijo de diagnostico; no es la API ST completa. */
#include "distancia.h"
#include "pico/stdlib.h"
#include <string.h>
#define IO_US 5000u
#define ESPERA_US 500000u

typedef struct { uint8_t reg, val; } par_t;

bool distancia_leer(distancia_t *d, uint8_t reg, uint8_t *datos, size_t n) {
    return i2c_write_timeout_us(d->bus, TOF_ADDR, &reg, 1, true, IO_US)==1 &&
           i2c_read_timeout_us(d->bus, TOF_ADDR, datos, n, false, IO_US)==(int)n;
}
static bool escribir(distancia_t *d, uint8_t reg, const uint8_t *datos, size_t n) {
    uint8_t buf[8];
    if (n>sizeof(buf)-1) return false;
    buf[0]=reg; memcpy(buf+1,datos,n);
    return i2c_write_timeout_us(d->bus, TOF_ADDR, buf, n+1, false, IO_US)==(int)(n+1);
}
static bool w(distancia_t *d,uint8_t r,uint8_t v) { return escribir(d,r,&v,1); }
static bool w16(distancia_t *d,uint8_t r,uint16_t v) {
    uint8_t b[]={ (uint8_t)(v>>8),(uint8_t)v }; return escribir(d,r,b,2);
}
static bool modificar(distancia_t *d,uint8_t r,uint8_t quitar,uint8_t poner) {
    uint8_t v; return distancia_leer(d,r,&v,1) && w(d,r,(uint8_t)((v&~quitar)|poner));
}
static bool secuencia(distancia_t *d,const par_t *p,size_t n) {
    for(size_t i=0;i<n;i++) if(!w(d,p[i].reg,p[i].val)) return false;
    return true;
}
#define SEC(d,...) secuencia(d,(const par_t[]){__VA_ARGS__},sizeof((const par_t[]){__VA_ARGS__})/sizeof(par_t))
#define CHECK(x) do { if(!(x)) return false; } while(0)
static bool esperar(distancia_t *d,uint8_t reg,uint8_t mask,bool activo) {
    uint64_t inicio=time_us_64();
    do {
        uint8_t v;
        if(!distancia_leer(d,reg,&v,1)) return false;
        if(((v&mask)!=0)==activo) return true;
        sleep_us(500);
    } while(time_us_64()-inicio<ESPERA_US);
    return false;
}
static bool spads(distancia_t *d) {
    uint8_t info, mapa[6];
    CHECK(SEC(d,{0x80,1},{0xFF,1},{0x00,0},{0xFF,6}));
    CHECK(modificar(d,0x83,0,4));
    CHECK(SEC(d,{0xFF,7},{0x81,1},{0x80,1},{0x94,0x6B},{0x83,0}));
    CHECK(esperar(d,0x83,0xFF,true));
    CHECK(w(d,0x83,1)); CHECK(distancia_leer(d,0x92,&info,1));
    CHECK(SEC(d,{0x81,0},{0xFF,6})); CHECK(modificar(d,0x83,4,0));
    CHECK(SEC(d,{0xFF,1},{0x00,1},{0xFF,0},{0x80,0}));
    CHECK(distancia_leer(d,0xB0,mapa,6));
    CHECK(SEC(d,{0xFF,1},{0x4F,0},{0x4E,0x2C},{0xFF,0},{0xB6,0xB4}));
    unsigned primero=(info&0x80)?12:0, total=info&0x7F, usados=0;
    for(unsigned i=0;i<48;i++) {
        uint8_t bit=(uint8_t)(1u<<(i%8));
        if(i<primero || usados==total) mapa[i/8]&=(uint8_t)~bit;
        else if(mapa[i/8]&bit) usados++;
    }
    CHECK(total>0 && usados==total);
    return escribir(d,0xB0,mapa,6);
}
static bool calibrar(distancia_t *d,uint8_t config,uint8_t vhv) {
    CHECK(w(d,0x01,config)); CHECK(w(d,0x00,(uint8_t)(1|vhv)));
    CHECK(esperar(d,0x13,7,true)); CHECK(w(d,0x0B,1)); return w(d,0x00,0);
}
/* Tabla de ajustes internos del fabricante usada por las bibliotecas citadas. */
static const par_t ajustes[]={
{0xFF,1},{0x00,0},{0xFF,0},{0x09,0},{0x10,0},{0x11,0},{0x24,1},{0x25,0xFF},{0x75,0},
{0xFF,1},{0x4E,0x2C},{0x48,0},{0x30,0x20},{0xFF,0},{0x30,9},{0x54,0},{0x31,4},{0x32,3},
{0x40,0x83},{0x46,0x25},{0x60,0},{0x27,0},{0x50,6},{0x51,0},{0x52,0x96},{0x56,8},{0x57,0x30},
{0x61,0},{0x62,0},{0x64,0},{0x65,0},{0x66,0xA0},{0xFF,1},{0x22,0x32},{0x47,0x14},{0x49,0xFF},
{0x4A,0},{0xFF,0},{0x7A,0x0A},{0x7B,0},{0x78,0x21},{0xFF,1},{0x23,0x34},{0x42,0},
{0x44,0xFF},{0x45,0x26},{0x46,5},{0x40,0x40},{0x0E,6},{0x20,0x1A},{0x43,0x40},{0xFF,0},
{0x34,3},{0x35,0x44},{0xFF,1},{0x31,4},{0x4B,9},{0x4C,5},{0x4D,4},{0xFF,0},
{0x44,0},{0x45,0x20},{0x47,8},{0x48,0x28},{0x67,0},{0x70,4},{0x71,1},{0x72,0xFE},{0x76,0},
{0x77,0},{0xFF,1},{0x0D,1},{0xFF,0},{0x80,1},{0x01,0xF8},{0xFF,1},{0x8E,1},{0x00,1},{0xFF,0},{0x80,0}};
/* Presupuesto fijo de 33 ms: perfil E8, pre-range 14 PCLK, final 10 PCLK.
 * Macros de tiempo y overheads de la API de referencia; conservamos ajustes
 * por defecto, sin calibracion de offset ni de diafonia. */
static uint32_t macro_ns(unsigned pclks) { return (2304u*pclks*1655u+500u)/1000u; }
static uint32_t a_us(uint32_t mclks,unsigned pclks) { uint32_t m=macro_ns(pclks);return (mclks*m+m/2)/1000; }
static uint16_t codificar(uint32_t mclks) { unsigned e=0; uint32_t v=mclks?mclks-1:0;while(v>255){v>>=1;e++;}return (uint16_t)((e<<8)|v); }
static bool presupuesto(distancia_t *d) {
    /* DSS + pre-range + final-range, con los valores de la tabla anterior. */
    uint32_t usado=1320+960+2*(a_us(38,14)+690)+a_us(151,14)+660+550;
    uint32_t m=macro_ns(10); CHECK(usado<33000);
    uint32_t final=((33000-usado)*1000u+m/2)/m+151;
    return w16(d,0x71,codificar(final));
}
bool distancia_iniciar(distancia_t *d) {
    uint8_t id;
    d->etapa="identificacion"; CHECK(distancia_leer(d,0xC0,&id,1)&&id==TOF_MODEL_ID);
    d->etapa="configuracion inicial";
    /* Modo de interfaz de 2.8 V interno (carrier con adaptacion de niveles). */
    CHECK(modificar(d,0x89,0,1));
    CHECK(SEC(d,{0x88,0},{0x80,1},{0xFF,1},{0x00,0}));
    CHECK(distancia_leer(d,0x91,&d->stop_variable,1));
    CHECK(SEC(d,{0x00,1},{0xFF,0},{0x80,0}));
    CHECK(modificar(d,0x60,0,0x12)); CHECK(w16(d,0x44,32)); CHECK(w(d,0x01,0xFF));
    d->etapa="SPAD"; CHECK(spads(d));
    d->etapa="ajustes internos"; CHECK(secuencia(d,ajustes,sizeof(ajustes)/sizeof(ajustes[0])));
    CHECK(w(d,0x0A,4)); CHECK(modificar(d,0x84,0x10,0)); CHECK(w(d,0x0B,1));
    CHECK(w(d,0x01,0xE8)); CHECK(presupuesto(d));
    d->etapa="calibracion VHV"; CHECK(calibrar(d,1,0x40));
    d->etapa="calibracion fase"; CHECK(calibrar(d,2,0)); CHECK(w(d,0x01,0xE8));
    d->etapa="listo"; return true;
}
/* Modo continuo back-to-back (referencia: Pololu startContinuous(0)).
 * El sensor activa GPIO1 en bajo al terminar una medicion. */
bool distancia_continua_iniciar(distancia_t *d) {
    d->etapa = "inicio continuo";
    CHECK(SEC(d,{0x80,1},{0xFF,1},{0x00,0},{0x91,d->stop_variable},
                {0x00,1},{0xFF,0},{0x80,0}));
    CHECK(w(d,0x0B,1));  /* Reconocer cualquier evento anterior. */
    CHECK(w(d,0x00,2));  /* Modo continuo sin periodo adicional. */
    d->etapa = "continuo";
    return true;
}

bool distancia_resultado_listo(distancia_t *d, bool *listo) {
    uint8_t estado;
    d->etapa = "estado continuo";
    CHECK(distancia_leer(d,0x13,&estado,1));
    *listo = (estado & 7u) != 0;
    return true;
}

/* Llamar solo si el registro de estado confirma un resultado disponible. */
bool distancia_continua_leer(distancia_t *d, muestra_t *m) {
    uint8_t datos[12];
    memset(m,0,sizeof(*m));
    uint64_t inicio = time_us_64();
    d->etapa = "lectura continua";
    CHECK(distancia_leer(d,0x14,datos,sizeof(datos)));
    CHECK(w(d,0x0B,1));  /* Libera GPIO1 y reconoce el resultado. */
    m->mm = (uint16_t)((datos[10] << 8) | datos[11]);
    m->estado_bruto = (datos[0] >> 3) & 0x0Fu;
    m->espera_us = (uint32_t)(time_us_64() - inicio); /* Solo lectura I2C. */
    m->candidata = m->estado_bruto == 11 && m->mm > 0 && m->mm <= 2000;
    d->etapa = "continuo";
    return true;
}
