# CleanBot

Robot aspirador autónomo para interiores residenciales, basado en la Raspberry Pi Pico W.

Proyecto final de **Electrónica Digital III (2598571)** — Universidad de Antioquia, semestre 2026-2.
Profesor: Ricardo Andrés Velásquez Vélez.

**Equipo Pantera:** Johan David Rojas Martínez · Daniela Álvarez Berna · Juan José Vásquez Urrutia · Camilo Andrés Medina Herrera

---

## Estado del proyecto

| Entrega | Contenido | Documento |
|---|---|---|
| 1 | Idea inicial y motivación | [docs/entrega1](docs/entrega1) |
| 2 | Idea reformulada, viabilidad económica, Fases 1, 2 y 3 (delimitación, requisitos y plan de verificación) | [docs/entrega2](docs/entrega2) |

Estado actual: **definición del proyecto**. La implementación aún no ha iniciado.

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
├── docs/
│   ├── entrega1/     # Propuesta inicial
│   └── entrega2/     # Segunda iteración (Fases 1–3)
├── hardware/         # Esquemáticos y lista de materiales (próximamente)
├── firmware/         # Código en C con el Pico SDK (próximamente)
└── README.md
```

