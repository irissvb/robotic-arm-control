#include <Wire.h>
#include <AS5600.h>

AS5600 as5600;

const uint8_t TCA_ADDR = 0x70;
const uint8_t CANAL_ENCODER[3] = {0, 1, 2}; // 0: Base, 1: Hombro, 2: Codo

// Pines de motores (Arduino Mega)
const uint8_t M_BASE_IN1   = 12, M_BASE_IN2   = 11; // Eje 0 (Base)
const uint8_t M_HOMBRO_IN1 = 8,  M_HOMBRO_IN2 = 7;  // Eje 1 (Hombro)
const uint8_t M_CODO_IN1   = 10, M_CODO_IN2   = 9;  // Eje 2 (Codo)

// Límites de seguridad para cortar el motor automáticamente si se acerca a los topes
const float ANGULO_MIN[3] = {0.0,   0.0, 125.0};
const float ANGULO_MAX[3] = {600.0, 110.0, 268.0};

uint8_t ejeActivo = 1; // 0 = Base, 1 = Hombro, 2 = Codo
int pwmActual = 0;     // Rango: -255 a +255
int pasoPwm = 5;       // Incremento por cada '+' o '-'

// Variables multivuelta de Base
float ultimaLecturaCrudaBase = 0.0;
long vueltasBase = 0;
float offsetCeroBase = 0.0;

// =====================================================================
// MULTIPLEXOR Y ENCODERS
// =====================================================================
void seleccionarCanalTCA(uint8_t canal) {
  if (canal > 7) return;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << canal);
  Wire.endTransmission();
}

float leerEncoderCrudo(uint8_t eje) {
  seleccionarCanalTCA(CANAL_ENCODER[eje]);
  if (!as5600.isConnected()) return -1.0;
  return as5600.rawAngle() * (360.0 / 4096.0);
}

float leerEncoderBaseMultivuelta() {
  float crudo = leerEncoderCrudo(0);
  if (crudo < 0) return -9999.0;

  float delta = crudo - ultimaLecturaCrudaBase;
  if (delta > 180.0) vueltasBase--;
  else if (delta < -180.0) vueltasBase++;
  ultimaLecturaCrudaBase = crudo;

  return (vueltasBase * 360.0 + crudo) - offsetCeroBase;
}

float leerEncoder(uint8_t eje) {
  if (eje == 0) return leerEncoderBaseMultivuelta();
  return leerEncoderCrudo(eje);
}

void ponerCeroBase() {
  float crudo = leerEncoderCrudo(0);
  if (crudo >= 0) {
    ultimaLecturaCrudaBase = crudo;
    vueltasBase = 0;
    offsetCeroBase = crudo;
  }
}

// =====================================================================
// CONTROL DIRECTO DE PWM
// =====================================================================
void soltarMotor(uint8_t eje) {
  uint8_t pin1 = (eje == 0) ? M_BASE_IN1 : ((eje == 1) ? M_HOMBRO_IN1 : M_CODO_IN1);
  uint8_t pin2 = (eje == 0) ? M_BASE_IN2 : ((eje == 1) ? M_HOMBRO_IN2 : M_CODO_IN2);
  digitalWrite(pin1, LOW);
  digitalWrite(pin2, LOW);
}

void frenarMotor(uint8_t eje) {
  uint8_t pin1 = (eje == 0) ? M_BASE_IN1 : ((eje == 1) ? M_HOMBRO_IN1 : M_CODO_IN1);
  uint8_t pin2 = (eje == 0) ? M_BASE_IN2 : ((eje == 1) ? M_HOMBRO_IN2 : M_CODO_IN2);
  digitalWrite(pin1, HIGH);
  digitalWrite(pin2, HIGH);
}

void aplicarPwm(uint8_t eje, int pwm) {
  uint8_t pin1 = (eje == 0) ? M_BASE_IN1 : ((eje == 1) ? M_HOMBRO_IN1 : M_CODO_IN1);
  uint8_t pin2 = (eje == 0) ? M_BASE_IN2 : ((eje == 1) ? M_HOMBRO_IN2 : M_CODO_IN2);

  if (pwm == 0) {
    soltarMotor(eje);
    return;
  }

  int potencia = constrain(abs(pwm), 0, 255);
  if (pwm > 0) {
    analogWrite(pin1, potencia);
    digitalWrite(pin2, LOW);
  } else {
    digitalWrite(pin1, LOW);
    analogWrite(pin2, potencia);
  }
}

void imprimirEstado(float ang) {
  Serial.print(F("Eje: ")); Serial.print(ejeActivo);
  Serial.print(F(" | PWM: ")); Serial.print(pwmActual);
  Serial.print(F(" | Angulo: ")); Serial.print(ang, 2);
  Serial.println(F(" deg"));
}

void imprimirAyuda() {
  Serial.println(F("\n--- CALIBRADOR DIRECTO DE PWM ---"));
  Serial.println(F("  e0 / e1 / e2  -> Seleccionar eje (0:Base, 1:Hombro, 2:Codo)"));
  Serial.println(F("  +             -> Sumar paso al PWM actual e imprimir"));
  Serial.println(F("  -             -> Restar paso al PWM actual e imprimir"));
  Serial.println(F("  p65 / p-40    -> Fijar PWM directo (-255 a 255)"));
  Serial.println(F("  k2            -> Cambiar tamaño del paso (+ / -) (defecto: 5)"));
  Serial.println(F("  f             -> Freno dinámico (PWM = 0, bobinas cortocircuitadas)"));
  Serial.println(F("  x             -> Parada libre (PWM = 0, motor suelto)"));
  Serial.println(F("  z             -> Calibrar cero de la Base\n"));
}

// =====================================================================
// SETUP Y LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  Wire.begin();

  pinMode(M_BASE_IN1, OUTPUT);   pinMode(M_BASE_IN2, OUTPUT);
  pinMode(M_HOMBRO_IN1, OUTPUT); pinMode(M_HOMBRO_IN2, OUTPUT);
  pinMode(M_CODO_IN1, OUTPUT);   pinMode(M_CODO_IN2, OUTPUT);

  soltarMotor(0); soltarMotor(1); soltarMotor(2);

  Wire.beginTransmission(TCA_ADDR);
  while (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: TCA9548A no detectado en 0x70"));
    delay(1000);
    Wire.beginTransmission(TCA_ADDR);
  }

  for (uint8_t i = 0; i < 3; i++) {
    seleccionarCanalTCA(CANAL_ENCODER[i]);
    as5600.begin();
  }

  ponerCeroBase();
  imprimirAyuda();
}

void loop() {
  // Mantiene actualizada la lectura del encoder (y vueltas de base) sin imprimir
  float angBase = leerEncoderBaseMultivuelta();
  float ang = (ejeActivo == 0) ? angBase : leerEncoder(ejeActivo);

  if (Serial.available() > 0) {
    String linea = Serial.readStringUntil('\n');
    linea.trim();
    if (linea.length() == 0) return;

    char cmd = linea.charAt(0);
    String val = linea.substring(1);
    val.trim();

    if (cmd == 'e' || cmd == 'E') {
      soltarMotor(ejeActivo);
      pwmActual = 0;
      ejeActivo = constrain(val.toInt(), 0, 2);
      Serial.print(F("Eje activo cambiado a: ")); Serial.println(ejeActivo);
    } else if (cmd == '+') {
      pwmActual = constrain(pwmActual + pasoPwm, -255, 255);
      aplicarPwm(ejeActivo, pwmActual);
      imprimirEstado(ang);
    } else if (cmd == '-') {
      pwmActual = constrain(pwmActual - pasoPwm, -255, 255);
      aplicarPwm(ejeActivo, pwmActual);
      imprimirEstado(ang);
    } else if (cmd == 'p' || cmd == 'P') {
      pwmActual = constrain(val.toInt(), -255, 255);
      aplicarPwm(ejeActivo, pwmActual);
    } else if (cmd == 'k' || cmd == 'K') {
      pasoPwm = constrain(val.toInt(), 1, 50);
      Serial.print(F("Nuevo paso PWM: ")); Serial.println(pasoPwm);
    } else if (cmd == 'f' || cmd == 'F') {
      pwmActual = 0;
      frenarMotor(ejeActivo);
      Serial.println(F("Motor frenado (HIGH/HIGH)."));
    } else if (cmd == 'x' || cmd == 'X') {
      pwmActual = 0;
      soltarMotor(ejeActivo);
      Serial.println(F("Motor suelto (LOW/LOW)."));
    } else if (cmd == 'z' || cmd == 'Z') {
      ponerCeroBase();
      Serial.println(F("Cero de base calibrado."));
    }
  }

  // Protección automática de límites físicos (excepto en Base)
  if (ejeActivo != 0 && ang >= 0) {
    if (ang <= ANGULO_MIN[ejeActivo] || ang >= ANGULO_MAX[ejeActivo]) {
      if (pwmActual != 0) {
        Serial.print(F("LIMITE ALCANZADO (")); Serial.print(ang, 1); Serial.println(F(" deg) -> Motor frenado."));
        pwmActual = 0;
        frenarMotor(ejeActivo);
      }
    }
  }
}