/* Copiar como wifi_secrets.h (no se sube a git) con las redes de 2,4 GHz.
 * La Pico intenta la primera y, si falla, la siguiente cada WIFI_REINTENTO_MS. Clave "" = red abierta. */
#ifndef WIFI_SECRETS_H
#define WIFI_SECRETS_H

#define WIFI_REDES { \
    { "hotspot_del_pc", "clave" }, \
    { "hotspot_del_celular", "clave" }, \
}

#endif /* WIFI_SECRETS_H */
