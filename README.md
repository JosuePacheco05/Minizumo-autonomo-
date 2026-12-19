# FERRAS · Robot minisumo autónomo

Firmware de un robot minisumo con ESP32: tres sensores de distancia VL53L1X buscan al oponente, dos QTR-1A evitan que se salga del dohyo y un puente H DRV8833 mueve los dos motores.

Proyecto final de Sensores y Acondicionamiento de Señales, Ingeniería Mecatrónica, IPN UPIIH (junio 2025). Hecho en equipo con Carlos Alberto García Mera y Daniel Zúñiga Barrera; el diseño, la electrónica y la programación los trabajamos los tres.

<p align="center">
  <img src="docs/fotos/robot_frente.jpg" width="32%" alt="FERRAS de frente: chasis rojo impreso en 3D con sensores al frente"/>
  <img src="docs/fotos/robot_lateral.jpg" width="32%" alt="FERRAS de lado, con su rueda y la cuchilla baja"/>
  <img src="docs/fotos/cableado.jpg" width="32%" alt="Cableado del ESP32, los sensores y el puente H dentro del chasis"/>
</p>

<p align="center">
  <a href="docs/video.mp4"><img src="docs/video_portada.jpg" width="35%" alt="FERRAS moviéndose"/></a>
  <br><sub>▶ Video en funcionamiento</sub>
</p>

## Requisitos

**Hardware**

| Parte | Componente |
|---|---|
| Control | ESP32 (ESP-WROOM-32) |
| Oponente | 3 sensores ToF VL53L1X: frontal y dos laterales inclinados |
| Borde del dohyo | 2 sensores QTR-1A al frente, viendo hacia abajo |
| Motores | 2 motorreductores de 400 RPM con puente H DRV8833 |
| Arranque | Receptor infrarrojo del módulo de arranque |
| Energía | Batería LiPo 3S de 2200 mAh |
| Estructura | Chasis impreso en 3D, llantas de 33 × 20 mm y cuchilla frontal de acero |

**Software**

- Arduino IDE con el paquete **esp32** de Espressif en versión **2.x**. El código usa `ledcSetup` y `ledcAttachPin`, que cambiaron en la 3.0 y ya no compilan ahí.
- Biblioteca **VL53L1X** de Pololu (desde el gestor de bibliotecas)

## Conexiones

| Señal | GPIO del ESP32 |
|---|---|
| Motor izquierdo IN1 / IN2 / PWM | 25 / 26 / 32 |
| Motor derecho IN1 / IN2 / PWM | 27 / 14 / 33 |
| QTR izquierdo / derecho (analógicos) | 34 / 35 |
| XSHUT del VL53L1X frontal / izquierdo / derecho | 19 / 18 / 5 |
| I²C de los tres VL53L1X | 21 SDA / 22 SCL |
| Receptor de arranque | 23 |

Los tres VL53L1X traen la misma dirección I²C. Al arrancar, el programa los prende uno por uno con su `XSHUT` y les asigna `0x30`, `0x31` y `0x32`, así que los tres XSHUT tienen que estar conectados.

## Cómo cargarlo y probarlo

1. Abre `firmware/minisumo_ferras/minisumo_ferras.ino`, elige la placa **ESP32 Dev Module** y súbelo.
2. Abre el monitor serie a **115200 baudios**. Al arrancar:
   - confirma cada sensor (`Sensor frontal OK`, ...) o avisa `ERROR: Sensor ...`;
   - mueve cada motor medio segundo (prueba de motores);
   - espera la señal del receptor IR.
3. Con el robot activo imprime cada segundo `QTR: izq,der | VL53: frente,izq,der | Estado: n`. Con esas lecturas se ajustan los umbrales en el dohyo de la competencia.
4. Para detenerlo durante las pruebas manda `d` por el monitor serie. Una vez arrancado por IR solo se apaga así o con reset.

## Cómo decide

Cada ciclo revisa tres prioridades, en orden:

| Prioridad | Si… | Entonces… |
|---|---|---|
| 1. No salirse | un QTR ve el borde | retrocede girando hacia el otro lado; si lo ven los dos, retrocede y da media vuelta |
| 2. Atacar | algún VL53L1X ve algo a menos de 40 cm | al frente, empuja a toda potencia; a un lado, gira hacia él |
| 3. Buscar | no ve nada | alterna avanzar 0.5 s y girar ~20° |

Las maniobras se cronometran con `millis()` en lugar de `delay()`, para que siga leyendo sensores mientras se mueve. Si el rival lleva más de 2 s pegado al frente, hace un giro evasivo para zafarse.

## Configuración

Al inicio del `.ino`:

| Constante | Para qué |
|---|---|
| `umbral_qtr_min`, `umbral_qtr_max` | Rango de lectura del QTR que cuenta como línea; cambia con cada dohyo |
| `DISTANCIA_ATAQUE`, `DISTANCIA_CERCANA` | mm para atacar y para considerar al rival pegado |
| `TIEMPO_BUSQUEDA_AVANCE`, `TIEMPO_BUSQUEDA_GIRO` | ms de cada tramo de la búsqueda |
| `TIEMPO_RETROCESO`, `TIEMPO_GIRO_180` | ms de las maniobras para no salirse |
| `POTENCIA_MAXIMA`, `POTENCIA_GIRO`, `POTENCIA_AVANCE` | PWM de 0 a 255 |

## Si algo no funciona

- **No compila `ledcSetup`:** el paquete esp32 es 3.x; instala una versión 2.x desde el gestor de placas.
- **`ERROR: Sensor ...`:** revisa el XSHUT de ese sensor y el bus I²C; si un XSHUT queda suelto, dos sensores pelean por la misma dirección.
- **Se sale del dohyo o retrocede sin ver la línea:** ajusta los umbrales del QTR con las lecturas que imprime el monitor serie.

## Estructura

```
firmware/minisumo_ferras/minisumo_ferras.ino   todo el firmware
docs/fotos/                                    robot, cableado, modelo 3D y competencia
```

<p align="center">
  <img src="docs/fotos/modelo_3d.jpg" width="48%" alt="Modelo 3D del chasis"/>
  <img src="docs/fotos/competencia.jpg" width="30%" alt="El equipo en la competencia, con FERRAS en el dohyo"/>
</p>
