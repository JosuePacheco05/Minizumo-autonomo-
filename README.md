# FERRAS · Robot minisumo autónomo

Robot de la categoría minisumo: dentro del dohyo busca al oponente, lo empuja fuera y evita salirse del ring, todo de forma autónoma con un **ESP32**, tres sensores de distancia **VL53L1X** y dos sensores de línea **QTR-1A**.

Proyecto final de Sensores y Acondicionamiento de Señales, Ingeniería Mecatrónica, IPN UPIIH (junio 2025). Hecho en equipo con Carlos Alberto García Mera y Daniel Zúñiga Barrera; el diseño, la electrónica y la programación los trabajamos los tres en conjunto.

<p align="center">
  <img src="docs/fotos/robot_frente.jpg" width="32%" alt="FERRAS de frente: chasis rojo impreso en 3D con sensores al frente"/>
  <img src="docs/fotos/robot_lateral.jpg" width="32%" alt="FERRAS de lado, con su rueda y la cuchilla baja"/>
  <img src="docs/fotos/cableado.jpg" width="32%" alt="Cableado del ESP32, los sensores y el puente H dentro del chasis"/>
</p>

## Cómo decide

El ciclo principal lee los cinco sensores y actúa con tres prioridades, en este orden:

| Prioridad | Si… | Entonces… |
|---|---|---|
| 1. No salirse | un QTR ve el borde blanco | retrocede girando hacia el lado contrario; si lo ven los dos, retrocede y da media vuelta |
| 2. Atacar | algún VL53L1X ve algo a menos de 40 cm | al frente: empuja a toda potencia; a un lado: gira hacia él |
| 3. Buscar | no ve nada | alterna avanzar 0.5 s y girar ~20° hasta encontrarlo |

Cada maniobra es un pequeño estado con su tiempo (`RETROCEDIENDO`, `GIRANDO_180`…) que se revisa con `millis()` en lugar de `delay()`, así el robot sigue leyendo los sensores mientras se mueve. Si el oponente se queda pegado al frente más de 2 s sin moverse, hace un giro evasivo para no quedar atorado.

## Detalles de implementación

- **Tres VL53L1X en el mismo bus I²C:** todos salen de fábrica con la misma dirección, así que al arrancar se encienden uno por uno con sus pines `XSHUT` y a cada uno se le asigna su propia dirección (0x30, 0x31, 0x32). Miden en modo continuo cada 50 ms.
- **Motores:** puente H DRV8833 con PWM de 8 bits a 1 kHz en los canales LEDC del ESP32.
- **Arranque:** el robot espera la señal de un receptor infrarrojo (como pide el reglamento) y se mantiene activo hasta reiniciarlo; por el puerto serie se puede detener con `d` durante las pruebas.
- **Depuración:** cada segundo imprime por serie las lecturas de los sensores y el estado actual.

## Hardware

| Parte | Componente |
|---|---|
| Control | ESP32 (ESP-WROOM-32) |
| Oponente | 3 sensores ToF VL53L1X: frontal y dos laterales inclinados |
| Borde del dohyo | 2 sensores QTR-1A al frente, viendo hacia abajo |
| Motores | 2 motorreductores de 400 RPM con puente H DRV8833 |
| Energía | Batería LiPo 3S 2200 mAh |
| Estructura | Chasis impreso en 3D, llantas de minisumo 33 × 20 mm y cuchilla frontal de acero |

<p align="center">
  <img src="docs/fotos/modelo_3d.jpg" width="70%" alt="Modelo 3D del chasis"/>
</p>

## En la competencia

<p align="center">
  <img src="docs/fotos/competencia.jpg" width="38%" alt="El equipo en la competencia, con FERRAS en el dohyo"/>
</p>

## Pines (ESP32)

| Señal | GPIO |
|---|---|
| Motor izquierdo IN1 / IN2 / PWM | 25 / 26 / 32 |
| Motor derecho IN1 / IN2 / PWM | 27 / 14 / 33 |
| QTR izquierdo / derecho (analógicos) | 34 / 35 |
| XSHUT frontal / izquierdo / derecho | 19 / 18 / 5 |
| I²C (VL53L1X) | 21 SDA / 22 SCL |
| Receptor de arranque | 23 |

## Cómo compilarlo

1. Arduino IDE con el paquete de placas **esp32** de Espressif en versión **2.x** (el código usa `ledcSetup` y `ledcAttachPin`, que cambiaron en la 3.0).
2. Biblioteca **VL53L1X** de Pololu (desde el gestor de bibliotecas).
3. Abre [`firmware/minisumo_ferras/minisumo_ferras.ino`](firmware/minisumo_ferras/minisumo_ferras.ino), elige *ESP32 Dev Module* y súbelo.

Los umbrales del QTR (`umbral_qtr_min`, `umbral_qtr_max`) y las distancias de ataque están al inicio del archivo para ajustarlos al dohyo de cada competencia.
