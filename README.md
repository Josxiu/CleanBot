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
| 2 (correcciones) | Requisitos reescritos sin marcas comerciales y con parámetros medibles, prueba PA-01 en un ciclo de zigzag y PA-04 por tiempo de operación | [docs/Entrega2_correcciones.md](docs/Entrega2_correcciones.md) |

Estado actual: **implementación e integración**. El firmware ya maneja tracción con control PI, IMU con filtro de Kalman, ToF, parachoques, sensores anticaídas, succión, buzzer y Wi-Fi nativo de la Pico W (estado por UDP, página para el celular y órdenes remotas). Falta integrar el botón START/STOP con LED. La celda de carga se reemplazó por el aviso de depósito lleno por tiempo de operación (simplificación #6 de la entrega 2).

---

## Descripción (versión 2)

CleanBot es un robot aspirador autónomo de tamaño pequeño, pensado para limpiar pisos lisos de interiores. Se desplaza con dos motores DC con encoders y una rueda loca, y aspira suciedad liviana con un ventilador de succión de 12 V que la deposita en un recipiente con filtro.

- **Navegación:** como en interiores no hay GPS, la posición se estima fusionando la odometría de los encoders con una IMU (MPU-6500) mediante un filtro de Kalman de una dimensión para el rumbo. El área se recorre en un patrón de zigzag.
- **Obstáculos:** parachoques flotante con microinterruptores y un sensor de distancia ToF (VL53L0X) al frente.
- **Depósito:** aviso de depósito lleno según el tiempo acumulado de operación (simplificación 6 de la entrega 2, que reemplazó la celda de carga).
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
| Navegación | IMU MPU-6500 (módulo GY-521), sensor ToF VL53L0X, microinterruptores, sensores anticaídas IR |
| Limpieza | Ventilador de 12 V, depósito con filtro, cepillos laterales |
| Depósito | Aviso por tiempo de operación (la celda de carga se eliminó con la simplificación 6) |
| Energía | 3 × 18650 (3S), BMS 3S, fusible, regulador LM2596 |

Costo estimado: **$382.910 COP** (incluye 10 % de imprevistos). El presupuesto detallado y el plan de simplificaciones están en el documento de la entrega 2.

---

## Requisitos (resumen)

Los requisitos se expresan en términos de variables medibles, sin marcas ni modelos comerciales. La tabla completa, con fuente y criterio de verificación, está en [docs/Entrega2_correcciones.md](docs/Entrega2_correcciones.md).

| ID | Requisito |
|---|---|
| RF-01.1 | El robot deberá estimar su posición y orientación combinando el desplazamiento de las ruedas y la velocidad angular del chasis, con error medio menor a 10 cm tras un ciclo de dos carriles con sus giros |
| RF-01.2 | El robot deberá recorrer la zona de 1,5 m × 1,5 m en carriles paralelos separados como máximo 4 cm (la franja de succión mide 4,8 cm) |
| RF-02 | El robot deberá detenerse a entre 5 cm y 10 cm de un obstáculo frontal, sin tocarlo |
| RF-03.1 | El robot deberá detectar el contacto frontal, izquierdo o derecho e identificar el lado |
| RF-03.2 | El robot deberá detenerse y empezar a retroceder en menos de 100 ms tras un contacto, y girar alejándose del lado tocado |
| RF-04 | El robot deberá avisar depósito lleno por tiempo acumulado de operación, con error menor a 2 s, y detener la limpieza |
| RF-05.1 | El robot deberá enviar estado y alertas a un dispositivo móvil por la red local con retraso menor a 2 s a 10 m |
| RF-05.2 | El robot deberá ejecutar las órdenes del dispositivo móvil en menos de 2 s |
| RF-06.1 | El robot deberá cortar tracción y succión en menos de 1 s con inclinación mayor a 45° |
| RF-06.2 | El robot deberá cortar tracción y succión en menos de 1 s con una rueda bloqueada |
| RNF-01.1 | Los picos en el riel lógico de 3,3 V deberán ser menores a 300 mV pico a pico |
| RNF-01.2 | El sistema deberá operar 30 min sin reinicios ni bloqueos del bus de sensores |
| RNF-02 | La alimentación deberá dar al menos 25 min de limpieza continua |
| RNF-03 | El robot deberá responder a la orden de inicio y avisar eventos críticos en menos de 2 s |
| RA-01 | Las baterías de litio deberán estar protegidas contra sobrecarga, sobredescarga (menos de 3,0 V por celda) y cortocircuito |
| RA-02 | El ruido acústico deberá ser de máximo 68 dBA a 1 m |

Las fichas de prueba (PA-01 a PA-09) y la matriz de trazabilidad requisito–prueba están en el documento de la entrega 2. Las fichas PA-01 y PA-04 corregidas están en [docs/Entrega2_correcciones.md](docs/Entrega2_correcciones.md).

---

## Estructura del repositorio


```
CleanBot/
├── docs/            # Entregas 1 y 2 (PDF) y correcciones de la entrega 2
├── firmware/        # Código en C para la Pico W (Pico SDK) y página para el celular (web/)
├── herramientas/    # Visor de trayectoria en el PC (Python)
└── README.md
```

## Cómo probarlo

1. Compilar `firmware/` y cargar `cleanbot.uf2` en la Pico (ver [firmware/README.md](firmware/README.md)).
2. Antes de compilar, copiar `firmware/include/wifi_secrets_ejemplo.h` como `wifi_secrets.h` con las redes (de 2,4 GHz). Al conectarse, la Pico imprime por USB su IP.
3. Con el PC en la misma red, correr `python herramientas/trayectoria_udp.py` para ver la trayectoria y guardar el CSV, o abrir `http://cleanbot.local/` en el celular (si el celular no resuelve `.local`, usar la IP que la Pico imprime por USB).
4. Al encender, la Pico calibra la IMU (quieta unos segundos). Órdenes remotas (desde el visor o la página): **Z** zigzag (usado en la prueba PA-01), **B** rebote, **L** línea recta 2 m, **D** pausar, **C** continuar, **R** restablecer, **V**/**A** permitir/apagar ventilador y **M\<rpm\>** velocidad de avance. Temporalmente `MODO_ARRANQUE` en `config.h` está en `ARRANQUE_ZIGZAG` para pruebas sin celular (para la entrega final pasa a `ARRANQUE_REPOSO`).

## Documentación del código

El firmware está documentado con comentarios en formato Doxygen: cada archivo tiene una descripción breve y cada función, estructura y constante pública tiene su comentario. Para generar la documentación en HTML se instala Doxygen y se ejecuta `doxygen Doxyfile` dentro de `firmware/`. El resultado queda en `firmware/doc/html/index.html`.
