# CleanBot

Robot aspirador autónomo para interiores residenciales, basado en la Raspberry Pi Pico W.

Proyecto final de **Electrónica Digital III (2598571)** — Universidad de Antioquia, semestre 2026-2.
Profesor: Ricardo Andrés Velásquez Vélez.

**Equipo Pantera:** Johan David Rojas Martínez · Daniela Álvarez Berna · Juan José Vásquez Urrutia · Camilo Andrés Medina Herrera

---

## Estado del proyecto

| Entrega | Contenido | Documento |
|---|---|---|
| 1 | Idea inicial y motivación | [docs/Entrega1.pdf](docs/Entrega1.pdf) |
| 2 | Idea reformulada, viabilidad económica, Fases 1, 2 y 3 (delimitación, requisitos y plan de verificación) | [docs/Entrega2.pdf](docs/Entrega2.pdf) |

Estado actual: **implementación e integración**. El firmware ya maneja tracción con control PI, IMU con filtro de Kalman, ToF, parachoques, sensores anticaídas, succión, buzzer y Wi-Fi nativo de la Pico W (estado por UDP, página para el celular y órdenes remotas). Falta integrar el botón START/STOP con LED. La celda de carga se reemplazó por el aviso de depósito lleno por tiempo de operación (simplificación #6 de la entrega 2).

---

## Descripción (versión 2)

CleanBot es un robot aspirador autónomo de tamaño pequeño, pensado para limpiar pisos lisos de interiores. Se desplaza con dos motores DC con encoders y una rueda loca, y aspira suciedad liviana con un ventilador de succión de 12 V que la deposita en un recipiente con filtro.

- **Navegación:** como en interiores no hay GPS, la posición se estima fusionando la odometría de los encoders con una IMU (MPU-6050) mediante un filtro de Kalman. El área se recorre en un patrón de zigzag.
- **Obstáculos:** parachoques flotante con microinterruptores y un sensor de distancia ToF (VL53L0X) al frente.
- **Depósito:** celda de carga de 1 kg con HX711. La lectura se toma solo con el robot detenido y se filtra con promedio móvil.
- **Alertas:** notificación por Wi-Fi al celular del usuario usando el módulo inalámbrico de la Pico W.
- **Seguridad:** detección de vuelco (IMU) y atasco (encoders). La etapa de potencia de la succión se aísla con desacople, diodo de libre circulación y MOSFET de nivel lógico.

### Cambios respecto a la idea inicial

| Idea inicial | Idea reformulada | Razón |
|---|---|---|
| Navegación solo con ultrasonido | Encoders + IMU con filtro de Kalman, recorrido en zigzag | Sin GPS en interiores, la navegación es el principal reto |
| Sensor piezoeléctrico en el parachoques | Parachoques flotante con microinterruptores + ToF | El piezo responde a impactos rápidos, no a contactos suaves |
| Alerta por transmisión serial | Alerta por Wi-Fi (Pico W) | Un cable no es viable en un robot móvil |
| Celda de carga leída en movimiento | Lectura con el robot detenido + promedio móvil | Las vibraciones generan ruido en la medición |
| Motor de succión sin protección | Desacople, diodo y MOSFET de nivel lógico | Evitar reinicios del microcontrolador |
| Acelerómetro para vuelco | IMU de 6 ejes | Un sensor sirve para navegación y vuelco |
| Sensor de temperatura del motor | Eliminado | El ventilador es de baja potencia; los bloqueos se detectan con encoders |

---

## Componentes principales

| Subsistema | Componentes |
|---|---|
| Control | Raspberry Pi Pico W (RP2040, Wi-Fi) |
| Tracción | 2 motorreductores N20 12 V con encoder, driver TB6612FNG, rueda loca |
| Navegación | IMU MPU-6050, sensor ToF VL53L0X, microinterruptores, sensores anticaídas IR |
| Limpieza | Ventilador de 12 V, depósito con filtro, cepillos laterales |
| Medición | Celda de carga 1 kg + HX711 |
| Energía | 3 × 18650 (3S), BMS 3S, fusible, regulador LM2596 |

Costo estimado: **$382.910 COP** (incluye 10 % de imprevistos). El presupuesto detallado y el plan de simplificaciones están en el documento de la entrega 2.

---

## Requisitos (resumen)

| ID | Requisito |
|---|---|
| RF-01 | Estimar la posición fusionando encoders e IMU con filtro de Kalman |
| RF-02 | Detenerse ante un obstáculo frontal detectado por el ToF |
| RF-03 | Detectar contacto con el parachoques y ejecutar la rutina de evasión |
| RF-04 | Medir la masa del depósito con la celda de carga |
| RF-05 | Enviar alerta por Wi-Fi cuando el depósito se llene o haya una falla |
| RF-06 | Detectar vuelco o atasco y apagar los actuadores |
| RNF-01 | Aislamiento de la etapa de potencia para evitar reinicios |
| RNF-02 | Autonomía mínima de operación continua |
| RNF-03 | Tiempo de respuesta de la interfaz |
| RA-01 | Protección de las baterías de litio con BMS |
| RA-02 | Nivel de ruido acústico aceptable para interiores |

Las fichas de prueba (PA-01 a PA-09) y la matriz de trazabilidad requisito–prueba están en el documento de la entrega 2.

---

## Estructura del repositorio


```
CleanBot/
├── docs/            # Entregas 1 y 2 (PDF)
├── firmware/        # Código en C para la Pico W (Pico SDK) y página para el celular (web/)
├── herramientas/    # Visor de trayectoria en el PC (Python)
├── respaldo/        # Puente Wi-Fi por ESP32-S3 (MicroPython y Arduino) y primera versión del Wi-Fi nativo
└── README.md
```

## Cómo probarlo

1. Compilar `firmware/` y cargar `cleanbot.uf2` en la Pico (ver [firmware/README.md](firmware/README.md)).
2. Antes de compilar, copiar `firmware/include/wifi_secrets_ejemplo.h` como `wifi_secrets.h` con las redes (de 2,4 GHz). Al conectarse, la Pico imprime por USB su IP.
3. Con el PC en la misma red, correr `python herramientas/trayectoria_udp.py` para ver la trayectoria y guardar el CSV, o abrir `http://cleanbot.local/` en el celular (si el celular no resuelve `.local`, usar la IP que la Pico imprime por USB).
4. Al encender, la Pico calibra la IMU (quieta unos segundos). Órdenes remotas (desde el visor o la página): **Z** zigzag, **B** rebote, **L** línea recta 2 m (PA-01), **D** pausar, **C** continuar, **R** restablecer, **V**/**A** permitir/apagar ventilador y **M\<rpm\>** velocidad de avance. Temporalmente `MODO_ARRANQUE` en `config.h` está en `ARRANQUE_REBOTE` para pruebas sin celular (para la entrega final pasa a `ARRANQUE_REPOSO`).

