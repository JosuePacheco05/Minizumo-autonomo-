// Minisumo Ferras: ESP32 con DRV8833, 3 VL53L1X (frente, izq, der) y 2 QTR para la línea
#include <Wire.h>
#include <VL53L1X.h>

// Pines del DRV8833
#define MOTOR_IZQ_A 25
#define MOTOR_IZQ_B 26
#define MOTOR_DER_A 27
#define MOTOR_DER_B 14
#define PWM_IZQ 32
#define PWM_DER 33

// Pines de sensores QTR
#define QTR_IZQ 34
#define QTR_DER 35

// Receptor IR del módulo de arranque
#define PIN_ACTIVACION 23

// Configuración PWM
#define PWM_FREQ 1000
#define PWM_RESOLUTION 8
#define PWM_CHANNEL_IZQ 0
#define PWM_CHANNEL_DER 1

// Sensores VL53L1X
VL53L1X sensor_frontal;
VL53L1X sensor_izquierdo;
VL53L1X sensor_derecho;

// Direcciones I2C de los sensores
#define ADDR_FRONTAL 0x30
#define ADDR_IZQUIERDO 0x31
#define ADDR_DERECHO 0x32

// Los tres VL53L1X traen la misma dirección I2C; con XSHUT se prenden uno por uno
// para cambiársela (ver configurar_sensores_vl53)
#define XSHUT_FRONTAL 19
#define XSHUT_IZQ 18
#define XSHUT_DER 5

float multiplicador_vl53 = 1.0;
// lecturas del QTR entre estos dos valores cuentan como línea
int umbral_qtr_min = 100;
int umbral_qtr_max = 3000;

bool robot_activo = false;
unsigned long tiempo_deteccion_cercana = 0;
bool detectando_cercana = false;
unsigned long tiempo_busqueda = 0;

unsigned long tiempo_accion_actual = 0;
unsigned long tiempo_giro_evasivo = 0;
bool en_giro_evasivo = false;

enum EstadoEvitacion {
  NORMAL,
  RETROCEDIENDO_IZQ,
  RETROCEDIENDO_DER,
  RETROCEDIENDO_AMBOS,
  GIRANDO_180
};
EstadoEvitacion estado_evitacion = NORMAL;

#define DISTANCIA_ATAQUE 400  // mm
#define DISTANCIA_CERCANA 30  // mm
#define TIEMPO_DETECCION_CERCANA 2000  // ms
#define TIEMPO_BUSQUEDA_AVANCE 500    // ms
#define TIEMPO_BUSQUEDA_GIRO 100      // ~20° de giro
#define TIEMPO_RETROCESO 400
#define TIEMPO_GIRO_180 1000          // ~180°
#define TIEMPO_GIRO_EVASIVO 300
#define POTENCIA_MAXIMA 255
#define POTENCIA_GIRO 200
#define POTENCIA_AVANCE 180

bool busqueda_avanzando = true;

void setup() {
  Serial.begin(115200);
  Serial.println("Iniciando robot minisumo...");

  pinMode(MOTOR_IZQ_A, OUTPUT);
  pinMode(MOTOR_IZQ_B, OUTPUT);
  pinMode(MOTOR_DER_A, OUTPUT);
  pinMode(MOTOR_DER_B, OUTPUT);

  ledcSetup(PWM_CHANNEL_IZQ, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_DER, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PWM_IZQ, PWM_CHANNEL_IZQ);
  ledcAttachPin(PWM_DER, PWM_CHANNEL_DER);

  pinMode(QTR_IZQ, INPUT);
  pinMode(QTR_DER, INPUT);
  pinMode(PIN_ACTIVACION, INPUT); // sin pull-up

  pinMode(XSHUT_FRONTAL, OUTPUT);
  pinMode(XSHUT_IZQ, OUTPUT);
  pinMode(XSHUT_DER, OUTPUT);

  Wire.begin();
  Serial.println("Bus I2C inicializado");

  configurar_sensores_vl53();

  Serial.println("Robot minisumo inicializado - LISTO PARA COMPETIR");
  Serial.println("Esperando señal del sensor IR para activar...");
  Serial.println("Envía 'd' por serial para desactivar manualmente");

  tiempo_busqueda = millis();

  // al prender mueve cada motor medio segundo para ver que todos respondan
  Serial.println("Test inicial de motores...");
  test_motores();
}

void loop() {
  verificar_activacion();

  if (!robot_activo) {
    detener_motores();
    return;
  }

  int qtr_izq = analogRead(QTR_IZQ);
  int qtr_der = analogRead(QTR_DER);

  uint16_t dist_frontal = leer_sensor_vl53(sensor_frontal);
  uint16_t dist_izq = leer_sensor_vl53(sensor_izquierdo);
  uint16_t dist_der = leer_sensor_vl53(sensor_derecho);

  static unsigned long ultimo_debug = 0;
  if (millis() - ultimo_debug > 1000) {
    Serial.printf("QTR: %d,%d | VL53: %d,%d,%d | Estado: %d\n",
                  qtr_izq, qtr_der, dist_frontal, dist_izq, dist_der, estado_evitacion);
    ultimo_debug = millis();
  }

  // Primero no salirse del dohyo, luego atacar, y si no ve a nadie, buscar
  if (manejar_evitacion_linea(qtr_izq, qtr_der)) {
    return;
  }

  if (manejar_ataque(dist_frontal, dist_izq, dist_der)) {
    return;
  }

  manejar_busqueda();
}

void test_motores() {
  Serial.println("Probando motor izquierdo adelante...");
  avanzar_solo_izquierdo(150);
  delay(500);

  Serial.println("Probando motor derecho adelante...");
  avanzar_solo_derecho(150);
  delay(500);

  Serial.println("Probando ambos motores adelante...");
  avanzar(150);
  delay(500);

  Serial.println("Probando giro izquierda...");
  girar_izquierda(150);
  delay(500);

  Serial.println("Probando giro derecha...");
  girar_derecha(150);
  delay(500);

  detener_motores();
  Serial.println("Test de motores completado");
}

void verificar_activacion() {
  static unsigned long ultimo_cambio = 0;
  static bool ultimo_estado = false;

  // HIGH = llegó la señal de arranque
  bool estado_actual = digitalRead(PIN_ACTIVACION) == HIGH;

  if (estado_actual != ultimo_estado && millis() - ultimo_cambio > 50) {
    if (estado_actual && !robot_activo) {
      robot_activo = true;
      tiempo_busqueda = millis();
      busqueda_avanzando = true;
      estado_evitacion = NORMAL;
      en_giro_evasivo = false;
      detectando_cercana = false;
      Serial.println("¡ROBOT ACTIVADO POR SENSOR IR!");
    }
    ultimo_cambio = millis();
  }
  ultimo_estado = estado_actual;

  // Una vez arrancado ya no se apaga con el IR, solo con reset
  // o mandando 'd' por serial (para pruebas)
  if (Serial.available()) {
    char comando = Serial.read();
    if (comando == 'd' || comando == 'D') {
      robot_activo = false;
      estado_evitacion = NORMAL;
      en_giro_evasivo = false;
      detectando_cercana = false;
      detener_motores();
      Serial.println("Robot desactivado manualmente");
    }
  }
}

bool manejar_evitacion_linea(int qtr_izq, int qtr_der) {
  bool linea_izq = (qtr_izq >= umbral_qtr_min && qtr_izq <= umbral_qtr_max);
  bool linea_der = (qtr_der >= umbral_qtr_min && qtr_der <= umbral_qtr_max);

  if (!linea_izq && !linea_der && estado_evitacion == NORMAL) {
    return false;
  }

  switch (estado_evitacion) {
    case NORMAL:
      if (linea_izq && linea_der) {
        Serial.println("Línea en ambos lados - Retrocediendo");
        estado_evitacion = RETROCEDIENDO_AMBOS;
        tiempo_accion_actual = millis();
        retroceder(200);
      } else if (linea_izq) {
        Serial.println("Línea izquierda - Retroceso derecha");
        estado_evitacion = RETROCEDIENDO_IZQ;
        tiempo_accion_actual = millis();
        retroceder_girando_derecha(200);
      } else if (linea_der) {
        Serial.println("Línea derecha - Retroceso izquierda");
        estado_evitacion = RETROCEDIENDO_DER;
        tiempo_accion_actual = millis();
        retroceder_girando_izquierda(200);
      }
      break;

    case RETROCEDIENDO_AMBOS:
      if (millis() - tiempo_accion_actual >= 300) {
        Serial.println("Iniciando giro 180°");
        estado_evitacion = GIRANDO_180;
        tiempo_accion_actual = millis();
        girar_izquierda(POTENCIA_GIRO);
      }
      break;

    case RETROCEDIENDO_IZQ:
    case RETROCEDIENDO_DER:
      if (millis() - tiempo_accion_actual >= TIEMPO_RETROCESO) {
        Serial.println("Retroceso completado");
        estado_evitacion = NORMAL;
        detener_motores();
      }
      break;

    case GIRANDO_180:
      if (millis() - tiempo_accion_actual >= TIEMPO_GIRO_180) {
        Serial.println("Giro 180° completado");
        estado_evitacion = NORMAL;
        detener_motores();
      }
      break;
  }

  return true;
}

bool manejar_ataque(uint16_t dist_frontal, uint16_t dist_izq, uint16_t dist_der) {
  if (en_giro_evasivo) {
    if (millis() - tiempo_giro_evasivo >= TIEMPO_GIRO_EVASIVO) {
      en_giro_evasivo = false;
      detectando_cercana = false;
      Serial.println("Giro evasivo completado");
      detener_motores();
    }
    return true;
  }

  if (dist_frontal > DISTANCIA_ATAQUE && dist_izq > DISTANCIA_ATAQUE && dist_der > DISTANCIA_ATAQUE) {
    detectando_cercana = false;
    return false;
  }

  // Si el rival lleva más de 2 s pegado al frente, giro para zafarme
  if (dist_frontal < DISTANCIA_CERCANA) {
    if (!detectando_cercana) {
      detectando_cercana = true;
      tiempo_deteccion_cercana = millis();
    } else if (millis() - tiempo_deteccion_cercana > TIEMPO_DETECCION_CERCANA) {
      Serial.println("Oponente muy cerca - Iniciando giro evasivo");
      en_giro_evasivo = true;
      tiempo_giro_evasivo = millis();
      girar_derecha(POTENCIA_MAXIMA);
      return true;
    }
  } else {
    detectando_cercana = false;
  }

  if (dist_frontal < DISTANCIA_ATAQUE) {
    Serial.println("Atacando al frente");
    avanzar(POTENCIA_MAXIMA);
  } else if (dist_izq < DISTANCIA_ATAQUE) {
    Serial.println("Girando hacia izquierda");
    girar_izquierda(POTENCIA_GIRO);
  } else if (dist_der < DISTANCIA_ATAQUE) {
    Serial.println("Girando hacia derecha");
    girar_derecha(POTENCIA_GIRO);
  }

  return true;
}

void manejar_busqueda() {
  if (busqueda_avanzando) {
    if (millis() - tiempo_busqueda >= TIEMPO_BUSQUEDA_AVANCE) {
      busqueda_avanzando = false;
      tiempo_busqueda = millis();
      Serial.println("Búsqueda: girando");
      girar_izquierda(POTENCIA_GIRO);
    } else {
      avanzar(POTENCIA_AVANCE);
    }
  } else {
    if (millis() - tiempo_busqueda >= TIEMPO_BUSQUEDA_GIRO) {
      busqueda_avanzando = true;
      tiempo_busqueda = millis();
      Serial.println("Búsqueda: avanzando");
      avanzar(POTENCIA_AVANCE);
    } else {
      girar_izquierda(POTENCIA_GIRO);
    }
  }
}

void configurar_sensores_vl53() {
  Serial.println("Configurando sensores VL53L1X...");

  digitalWrite(XSHUT_FRONTAL, LOW);
  digitalWrite(XSHUT_IZQ, LOW);
  digitalWrite(XSHUT_DER, LOW);
  delay(100);

  // se prenden de uno en uno y a cada uno se le da su dirección
  digitalWrite(XSHUT_FRONTAL, HIGH);
  delay(50);
  if (sensor_frontal.init()) {
    sensor_frontal.setAddress(ADDR_FRONTAL);
    sensor_frontal.setTimeout(500);
    sensor_frontal.startContinuous(50);
    Serial.println("Sensor frontal OK");
  } else {
    Serial.println("ERROR: Sensor frontal");
  }

  digitalWrite(XSHUT_IZQ, HIGH);
  delay(50);
  if (sensor_izquierdo.init()) {
    sensor_izquierdo.setAddress(ADDR_IZQUIERDO);
    sensor_izquierdo.setTimeout(500);
    sensor_izquierdo.startContinuous(50);
    Serial.println("Sensor izquierdo OK");
  } else {
    Serial.println("ERROR: Sensor izquierdo");
  }

  digitalWrite(XSHUT_DER, HIGH);
  delay(50);
  if (sensor_derecho.init()) {
    sensor_derecho.setAddress(ADDR_DERECHO);
    sensor_derecho.setTimeout(500);
    sensor_derecho.startContinuous(50);
    Serial.println("Sensor derecho OK");
  } else {
    Serial.println("ERROR: Sensor derecho");
  }
}

uint16_t leer_sensor_vl53(VL53L1X &sensor) {
  uint16_t distancia = sensor.read();
  if (sensor.timeoutOccurred()) {
    return 8000;
  }
  return distancia * multiplicador_vl53;
}
void avanzar(int potencia) {
  Serial.printf("Avanzar: %d\n", potencia);
  digitalWrite(MOTOR_IZQ_A, HIGH);
  digitalWrite(MOTOR_IZQ_B, LOW);
  digitalWrite(MOTOR_DER_A, HIGH);
  digitalWrite(MOTOR_DER_B, LOW);
  ledcWrite(PWM_CHANNEL_IZQ, potencia);
  ledcWrite(PWM_CHANNEL_DER, potencia);
}

void retroceder(int potencia) {
  Serial.printf("Retroceder: %d\n", potencia);
  digitalWrite(MOTOR_IZQ_A, LOW);
  digitalWrite(MOTOR_IZQ_B, HIGH);
  digitalWrite(MOTOR_DER_A, LOW);
  digitalWrite(MOTOR_DER_B, HIGH);
  ledcWrite(PWM_CHANNEL_IZQ, potencia);
  ledcWrite(PWM_CHANNEL_DER, potencia);
}

void girar_izquierda(int potencia) {
  Serial.printf("Girar izquierda: %d\n", potencia);
  digitalWrite(MOTOR_IZQ_A, LOW);
  digitalWrite(MOTOR_IZQ_B, HIGH);
  digitalWrite(MOTOR_DER_A, HIGH);
  digitalWrite(MOTOR_DER_B, LOW);
  ledcWrite(PWM_CHANNEL_IZQ, potencia);
  ledcWrite(PWM_CHANNEL_DER, potencia);
}

void girar_derecha(int potencia) {
  Serial.printf("Girar derecha: %d\n", potencia);
  digitalWrite(MOTOR_IZQ_A, HIGH);
  digitalWrite(MOTOR_IZQ_B, LOW);
  digitalWrite(MOTOR_DER_A, LOW);
  digitalWrite(MOTOR_DER_B, HIGH);
  ledcWrite(PWM_CHANNEL_IZQ, potencia);
  ledcWrite(PWM_CHANNEL_DER, potencia);
}

void retroceder_girando_izquierda(int potencia) {
  Serial.printf("Retroceso giro izq: %d\n", potencia);
  digitalWrite(MOTOR_IZQ_A, LOW);
  digitalWrite(MOTOR_IZQ_B, LOW);  // izquierdo parado
  digitalWrite(MOTOR_DER_A, LOW);
  digitalWrite(MOTOR_DER_B, HIGH); // derecho hacia atrás
  ledcWrite(PWM_CHANNEL_IZQ, 0);
  ledcWrite(PWM_CHANNEL_DER, potencia);
}

void retroceder_girando_derecha(int potencia) {
  Serial.printf("Retroceso giro der: %d\n", potencia);
  digitalWrite(MOTOR_IZQ_A, LOW);
  digitalWrite(MOTOR_IZQ_B, HIGH);  // izquierdo hacia atrás
  digitalWrite(MOTOR_DER_A, LOW);
  digitalWrite(MOTOR_DER_B, LOW);   // derecho parado
  ledcWrite(PWM_CHANNEL_IZQ, potencia);
  ledcWrite(PWM_CHANNEL_DER, 0);
}

void avanzar_solo_izquierdo(int potencia) {
  digitalWrite(MOTOR_IZQ_A, HIGH);
  digitalWrite(MOTOR_IZQ_B, LOW);
  digitalWrite(MOTOR_DER_A, LOW);
  digitalWrite(MOTOR_DER_B, LOW);
  ledcWrite(PWM_CHANNEL_IZQ, potencia);
  ledcWrite(PWM_CHANNEL_DER, 0);
}

void avanzar_solo_derecho(int potencia) {
  digitalWrite(MOTOR_IZQ_A, LOW);
  digitalWrite(MOTOR_IZQ_B, LOW);
  digitalWrite(MOTOR_DER_A, HIGH);
  digitalWrite(MOTOR_DER_B, LOW);
  ledcWrite(PWM_CHANNEL_IZQ, 0);
  ledcWrite(PWM_CHANNEL_DER, potencia);
}

void detener_motores() {
  digitalWrite(MOTOR_IZQ_A, LOW);
  digitalWrite(MOTOR_IZQ_B, LOW);
  digitalWrite(MOTOR_DER_A, LOW);
  digitalWrite(MOTOR_DER_B, LOW);
  ledcWrite(PWM_CHANNEL_IZQ, 0);
  ledcWrite(PWM_CHANNEL_DER, 0);
}
