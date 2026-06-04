#include <Servo.h>

#define PIN_SENSOR A0
#define PIN_SERVO  9

Servo miServo;

//tabla con valores de prueba 
const int   NUM_PUNTOS = 5;
const float rawTabla[NUM_PUNTOS]  = {179, 191, 239, 250, 254};
const float distTabla[NUM_PUNTOS] = { 15,  20,  30,  40,  45};

//PID 
float Kp      = 2.2;
float Ki      = 0.2;
float Kd      = 1.0;
float setPoint = 25.0;

int servoMin  = 70;
int servoMax  = 110;
int servoMid  = 90;

float integralMax =  20.0;
float integralMin = -20.0;
float alfa        =  0.3;

#define RAW_SIN_PELOTA 262

float error         = 0;
float errorPrev     = 0;
float integral      = 0;
float errorFiltrado = 0;
float errorFiltPrev = 0;
bool  pelotaPresente = false;

unsigned long tiempoActual = 0;
unsigned long tiempoPrev   = 0;
float dt = 0;

//conversión RAW a distancia
float rawADistancia(int raw) {
  for (int i = 0; i < NUM_PUNTOS - 1; i++) {
    float rA = rawTabla[i];
    float rB = rawTabla[i + 1];
    float dA = distTabla[i];
    float dB = distTabla[i + 1];
    if (raw >= rA && raw <= rB) {
      float t = (raw - rA) / (rB - rA);
      return dA + t * (dB - dA);
    }
  }
  if (raw <= rawTabla[0]) return distTabla[0];
  return distTabla[NUM_PUNTOS - 1];
}

//lectura del sensor 
float leerSensor(bool &hayPelota) {
  float suma = 0;
  for (int i = 0; i < 5; i++) {
    suma += analogRead(PIN_SENSOR);
    delay(2);
  }
  int raw = (int)(suma / 5.0);

  //Serial.print("RAW:"); Serial.print(raw); Serial.print(" ");

  //pelota muy cerca del sensor (zona ciega >290)
  if (raw > 290) {
    hayPelota = true;
    return 10.0;
  }

  //no pelota
  if (raw > RAW_SIN_PELOTA) {
    hayPelota = false;
    return -1;
  }

  hayPelota = true;
  return constrain(rawADistancia(raw), 15.0, 45.0);
}

void setup() {
  Serial.begin(9600);
  miServo.attach(PIN_SERVO);
  miServo.write(servoMid);
  delay(1500);
  tiempoPrev = millis();
  Serial.println("RAW | SP,Pos,Err,Servo");
}

void loop() {

 if (Serial.available()) {
  String msg = Serial.readStringUntil('\n');
  msg.trim();
  if (msg.startsWith("KP:")) {
    int i1 = msg.indexOf("KP:") + 3;
    int i2 = msg.indexOf(",KI:");
    int i3 = msg.indexOf(",KD:");
    int i4 = msg.indexOf(",SP:");
    Kp       = msg.substring(i1, i2).toFloat();
    Ki       = msg.substring(i2 + 4, i3).toFloat();
    Kd       = msg.substring(i3 + 4, i4).toFloat();
    setPoint = msg.substring(i4 + 4).toFloat();
    Serial.print("ACK:KP="); Serial.print(Kp);
    Serial.print(",KI=");    Serial.print(Ki);
    Serial.print(",KD=");    Serial.print(Kd);
    Serial.print(",SP=");    Serial.println(setPoint);
  }
}

  tiempoActual = millis();
  dt = (tiempoActual - tiempoPrev) / 1000.0;
  if (dt <= 0.001) return;

  float posicion = leerSensor(pelotaPresente);

  //no pelota 
  if (!pelotaPresente) {
    miServo.write(servoMid);
    integral      = 0;
    errorPrev     = 0;
    errorFiltPrev = 0;
    Serial.print(setPoint); Serial.print(",0,0,");
    Serial.println(servoMid);
    tiempoPrev = tiempoActual;
    delay(10);
    return;
  }

  //PID 
  float errorRaw = setPoint - posicion;

  errorFiltrado = alfa * errorFiltPrev + (1.0 - alfa) * errorRaw;
  errorFiltPrev = errorFiltrado;
  error         = errorRaw;

  float P = Kp * error;

  integral += error * dt;
  integral  = constrain(integral, integralMin, integralMax);
  float I   = Ki * integral;

  float derivada = (errorFiltrado - errorPrev) / dt;
  float D        = Kd * derivada;
  errorPrev      = errorFiltrado;

  float salida = P + I + D;
  salida = constrain(salida, -(servoMid - servoMin), servoMax - servoMid);

  int anguloServo = constrain((int)(servoMid + salida), servoMin, servoMax);
  miServo.write(anguloServo);

  tiempoPrev = tiempoActual;

  Serial.print(setPoint);  Serial.print(",");
  Serial.print(posicion);  Serial.print(",");
  Serial.print(error);     Serial.print(",");
  Serial.println(anguloServo);

  delay(10);
}