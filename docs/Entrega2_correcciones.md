# CleanBot – Correcciones a la Entrega 2 (Fases 2 y 3)

Equipo Pantera · Electrónica Digital III · UdeA 2026-2

Este documento reemplaza la tabla de requisitos (sección 5) y las fichas de las pruebas PA-01 y PA-04 (sección 6) de [Entrega2.pdf](Entrega2.pdf), según las observaciones de la segunda ronda. Las demás secciones de la entrega se mantienen sin cambios.

Los requisitos se reescribieron sin marcas ni referencias comerciales. Cada uno expresa una sola necesidad e indica la variable física que se debe cumplir, con su rango, tolerancia o tiempo de respuesta, de forma que siga siendo válido si un sensor o un circuito integrado se cambia por otro equivalente. Los valores numéricos se justifican en la columna de fuente. Los requisitos que antes juntaban dos necesidades se dividieron con un subíndice (por ejemplo, RF-01.1 y RF-01.2) para conservar la numeración de las pruebas. También se incorporó la simplificación 6 de la sección 3.3, ya que la medición de masa del depósito se reemplazó por un aviso basado en el tiempo de operación. Por último, la prueba PA-01 se redefinió para evaluar la estimación de posición en un ciclo real del patrón en zigzag, con dos carriles y sus giros, en lugar de un recorrido en línea recta.

## 5. Especificación de requisitos (Fase 2)

### 5.1 Requisitos funcionales

| ID | Requisito | Fuente | Criterio de verificación |
|---|---|---|---|
| RF-01.1 | El robot deberá estimar su posición (x, y) y su orientación en el plano combinando el desplazamiento medido de cada rueda con la velocidad angular del chasis. | En interiores no hay referencia externa de posición, por lo que se estima a bordo. Un error de 10 cm es el 7 % del lado de la zona de 1,5 m y permite saber en qué parte de la zona está el robot. | T (PA-01): tras un ciclo de dos carriles de 1,2 m con sus dos giros de 90°, el error medio de posición final debe ser menor a 10 cm y el de orientación menor a 10°, en 5 repeticiones. |
| RF-01.2 | El robot deberá recorrer la zona de 1,5 m × 1,5 m en carriles paralelos separados como máximo 4 cm. | La boca de succión aspira una franja de 4,8 cm de ancho útil. Con carriles cada 4 cm, las franjas se traslapan unos 8 mm y no quedan zonas sin aspirar. Con 37 carriles de 1,2 m a unos 13 cm/s, el recorrido toma cerca de 10 min, dentro de la autonomía de RNF-02. | D: en la trayectoria registrada y medida en el piso, la separación entre carriles consecutivos debe estar entre 3 cm y 4,5 cm. |
| RF-02 | El robot deberá detenerse a una distancia de entre 5 cm y 10 cm de un obstáculo frontal, sin tocarlo. | A la velocidad nominal de 60 RPM con ruedas de 41 mm, el robot avanza unos 13 cm/s, es decir, 1,3 cm en 100 ms de reacción. Detenerse a partir de 10 cm deja margen para frenar sin llegar al contacto. | T (PA-02): con un obstáculo de superficie mate en la trayectoria y el robot a velocidad nominal, debe detenerse dentro del rango en al menos 9 de 10 intentos. |
| RF-03.1 | El robot deberá detectar el contacto físico frontal, izquierdo o derecho, e identificar el lado del impacto. | Hay obstáculos bajos u oscuros que no se detectan sin contacto. | T (PA-03): al presionar cada lado, el lado reportado debe coincidir en 10 de 10 intentos. |
| RF-03.2 | El robot deberá detener los motores y empezar a retroceder en menos de 100 ms tras detectar un contacto, y luego girar alejándose del lado tocado. | Limitar la fuerza del choque sobre los muebles y el chasis. A 13 cm/s, en 100 ms el robot avanza 1,3 cm. | T (PA-03): tiempo medido con video o registro menor a 100 ms, y giro hacia el lado contrario, en 10 de 10 intentos. |
| RF-04 | El robot deberá avisar que el depósito está lleno cuando el tiempo acumulado de operación alcance un límite configurable, y detener la limpieza. | Simplificación 6 de la sección 3.3. El límite se fija según el tiempo que tarda en llenarse el depósito con la suciedad de prueba. | T (PA-04): el aviso debe activarse con un error menor a 2 s respecto al cronómetro, con la tracción y la succión detenidas. |
| RF-05.1 | El robot deberá enviar su estado y las alertas de depósito lleno y de falla a un dispositivo móvil por la red inalámbrica local, con un retraso menor a 2 s. | El usuario no está junto al robot. El valor de 2 s viene de la Entrega 2 y 10 m cubre una vivienda pequeña. | D (PA-05): con el dispositivo a 10 m del robot, cada alerta debe aparecer en menos de 2 s en 10 de 10 intentos. |
| RF-05.2 | El robot deberá ejecutar en menos de 2 s las órdenes de inicio, pausa y velocidad recibidas desde el dispositivo móvil. | Controlar el robot sin tocarlo. | D (PA-05): cada orden debe ejecutarse en menos de 2 s en 10 de 10 intentos. |
| RF-06.1 | El robot deberá cortar la tracción y la succión en menos de 1 s cuando la inclinación del chasis supere 45°. | Evitar que siga funcionando volcado o alzado. Un piso de interior nunca llega a esa inclinación. | T (PA-06): inclinar el robot más de 45° y medir el tiempo hasta el corte. |
| RF-06.2 | El robot deberá cortar la tracción y la succión en menos de 1 s cuando una rueda quede bloqueada, es decir, con velocidad menor a 5 RPM mientras el mando supera el 70 % durante 0,3 s. | Proteger los motores y el circuito de potencia del sobrecalentamiento. | T (PA-06): bloquear una rueda con la mano y medir el tiempo hasta el corte. |

### 5.2 Requisitos no funcionales

| ID | Requisito | Fuente | Criterio de verificación |
|---|---|---|---|
| RNF-01.1 | Los picos de voltaje en el riel lógico de 3,3 V deberán ser menores a 300 mV pico a pico con la tracción y la succión conmutando. | Los motores generan ruido que puede alterar las lecturas de los sensores. El límite de 300 mV es el sugerido en la retroalimentación de la entrega. | A/T (PA-07): medición del riel con osciloscopio. |
| RNF-01.2 | El sistema deberá operar 30 min continuos sin reinicios del microcontrolador ni bloqueos del bus de sensores. | Confiabilidad durante un ciclo completo de limpieza. | T (PA-07): registro de reinicios y de fallas del bus durante 30 min. |
| RNF-02 | La alimentación deberá dar al menos 25 min de limpieza continua con una sola carga. | Un recorrido completo de la zona toma cerca de 10 min (RF-01.2), por lo que 25 min permiten más de dos pasadas. | T (PA-08): tiempo con cronómetro desde la carga completa hasta el corte por batería baja. |
| RNF-03 | El robot deberá iniciar la calibración o la limpieza, y avisar los eventos críticos, en menos de 2 s tras la orden o el evento. | Usabilidad. El valor viene de la Entrega 2. | T (PA-09): tiempo medido en video. |

### 5.3 Requisitos ambientales y normativos

| ID | Requisito | Fuente | Criterio de verificación |
|---|---|---|---|
| RA-01 | Las baterías de litio deberán estar protegidas contra sobrecarga, sobredescarga (menos de 3,0 V por celda) y cortocircuito. | Manipulación segura de celdas de litio. 3,0 V es el límite de descarga habitual de estas celdas. | I/T (PA-08): verificar con multímetro el corte por descarga y ante un cortocircuito en la salida. |
| RA-02 | El ruido acústico del robot en funcionamiento deberá ser de máximo 68 dBA a 1 m. | Confort en interiores. El valor viene de la Entrega 2. | T (PA-09): medición con decibelímetro a 1 m en modo de limpieza. |

Métodos de verificación: T prueba, D demostración, A análisis, I inspección.

## 6. Planificación de la verificación (Fase 3)

### PA-01 – Prueba de estimación de posición en un ciclo de zigzag

| Campo | Descripción |
|---|---|
| Requisito asociado | RF-01.1 |
| Condición inicial | Robot encendido, calibrado y quieto en el origen (0, 0) de la zona de prueba de 1,5 m × 1,5 m, sobre piso liso. El origen y la dirección inicial (0°) se marcan con cinta en el piso. La rutina de zigzag se configura con carriles de 1,2 m separados 4 cm, que es la separación real de operación (RF-01.2), y el registro de estado por la red local queda activo en el PC. |
| Procedimiento | 1. Marcar en el piso el origen, la dirección inicial y las dos líneas de carril previstas. 2. Ubicar el centro del eje de las ruedas sobre el origen, mirando hacia la dirección inicial. 3. Enviar la orden de zigzag. El robot recorre el primer carril de 1,2 m, gira 90°, avanza 4 cm, gira otros 90° y recorre el segundo carril de regreso. 4. Al terminar el segundo carril, enviar la orden de pausa y leer la posición (x, y) y la orientación que reporta el robot. 5. Marcar en el piso la posición real del centro del eje y medir sus coordenadas respecto al origen, y su orientación respecto a la dirección inicial. 6. Repetir 5 veces, alternando el sentido del primer giro (izquierda y derecha). |
| Medición e instrumentos | Flexómetro, cinta de enmascarar, transportador y PC con el registro del estado recibido por la red local (archivo CSV). Opcionalmente, una cámara fija sobre la zona para registrar la trayectoria real. |
| Criterio de aprobación | En las 5 repeticiones, el error medio de posición final, calculado como la distancia entre la posición estimada y la medida, debe ser menor a 10 cm, y ninguna repetición debe superar 15 cm. El error medio de orientación final debe ser menor a 10°. |
| Evidencia | Tabla con las coordenadas estimadas y reales de cada repetición y el error de cada una, archivo CSV de cada recorrido con la trayectoria estimada, figura de la trayectoria estimada sobre las líneas reales y fotografía o video del robot sobre la zona marcada. |

Esta prueba evalúa los giros de 90° del patrón en zigzag, donde el deslizamiento de las ruedas y la deriva del giroscopio degradan más la estimación. En un recorrido recto estos efectos no aparecen, por lo que la prueba anterior de 2 m en línea recta no los evaluaba. El recorrido total es de unos 2,4 m, con dos giros de 90° y un paso lateral corto, igual que en la operación real.

### PA-04 – Prueba del aviso de depósito lleno por tiempo de operación

Como el requisito RF-04 cambió por la simplificación 6, la ficha PA-04 también se ajustó.

| Campo | Descripción |
|---|---|
| Requisito asociado | RF-04 |
| Condición inicial | Robot calibrado, con el contador de tiempo de operación en cero y el límite configurado en un valor de prueba corto (por ejemplo, 2 min). |
| Procedimiento | 1. Iniciar la limpieza y el cronómetro al mismo tiempo. 2. Dejar al robot operando hasta que se active el aviso de depósito lleno. 3. Anotar el tiempo del cronómetro y el tiempo de operación que reporta el robot. 4. Verificar que la tracción y la succión quedaron detenidas y que la alerta llegó al dispositivo móvil. 5. Repetir 3 veces. |
| Medición e instrumentos | Cronómetro y PC o dispositivo móvil con la interfaz del robot. |
| Criterio de aprobación | El aviso debe activarse con un error menor a 2 s respecto al cronómetro, con la tracción y la succión detenidas, en las 3 repeticiones. |
| Evidencia | Tabla de tiempos (cronómetro y robot), captura de la alerta en el dispositivo móvil y video de la detención. |

### Matriz de trazabilidad (filas modificadas)

| Requisito | Prueba | Método | Evidencia esperada |
|---|---|---|---|
| RF-01.1 | PA-01 | Prueba funcional | Tabla de coordenadas estimadas y reales en 5 ciclos de dos carriles con sus giros, CSV de cada recorrido, figura de la trayectoria y fotografía o video sobre la zona marcada. |
| RF-01.2 | PA-01 | Demostración | Separación entre carriles medida en el piso y en la trayectoria registrada. |
| RF-04 | PA-04 | Prueba funcional | Registro del tiempo de operación al activarse el aviso, comparado con el cronómetro, y video de la detención del robot. |

Las demás filas de la matriz de trazabilidad de la Entrega 2 se mantienen. Los requisitos divididos (RF-03, RF-05, RF-06 y RNF-01) se verifican con las mismas pruebas de antes (PA-03, PA-05, PA-06 y PA-07).
