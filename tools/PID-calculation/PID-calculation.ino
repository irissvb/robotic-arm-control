#include <Wire.h>
#include <AS5600.h>

AS5600 as5600;

const uint8_t TCA_ADDR = 0x70;
const uint8_t CANAL_ENCODER[3] = {0, 1, 2}; // 0: Base, 1: Hombro, 2: Codo

// Pines de motores (Arduino Mega)
const uint8_t M_BASE_IN1   = 12, M_BASE_IN2   = 11; // Eje 0 (Base - Timer 1, 16-bit)
const uint8_t M_HOMBRO_IN1 = 8,  M_HOMBRO_IN2 = 7;  // Eje 1 (Hombro - Timer 4, 16-bit)
const uint8_t M_CODO_IN1   = 10, M_CODO_IN2   = 9;  // Eje 2 (Codo - Timer 2, 8-bit)

// =====================================================================
// LÍMITES FÍSICOS DE SEGURIDAD {Base, Hombro, Codo}
// Hombro: 16.0° = ABAJO (horizontal) | 102.0° = ARRIBA (vertical)
// Codo:  125.0° = ARRIBA (recogido)  | 268.0° = ABAJO (estirado)
// =====================================================================
const float ANGULO_MIN[3] = {0.0,   16.0, 125.0};
const float ANGULO_MAX[3] = {600.0, 102.0, 268.0};

// =====================================================================
// PARÁMETROS DE LINEALIZACIÓN MEDIDOS EN HARDWARE
// =====================================================================
// Hombro (Eje 1): mantiene horiz a 130, vence subida a 160 (+30), baja a -42
float KG_HOMBRO = 130.0;
const float ANGULO_HORIZ_HOMBRO   = 17.0;
const float ANGULO_VERT_HOMBRO    = 104.0;
const float FRICCION_SUBIR_HOMBRO = 30.0;
const float MIN_PWM_BAJAR_HOMBRO  = 42.0;

// Codo (Eje 2) - INTOCADO
const float MIN_PWM_SUBIR_CODO        = 88.0;
const float MIN_PWM_BAJAR_CODO_ARRIBA = 40.0;
const float MIN_PWM_BAJAR_CODO_HORIZ  = 18.0;

// Base (Eje 0)
const float MIN_PWM_BASE = 35.0;

const int MAX_PWM_EJE[3] = {180, 220, 200};
bool invertirSentidoMotor[3] = {false, false, false};

// =====================================================================
// PARÁMETROS PID LINEALES (Codo Eje 2 INTOCADO)
// =====================================================================
float Kp[3] = {0.80, 0.9834, 1.80};
float Ki[3] = {0.20, 0.2779, 0.25};
float Kd[3] = {0.05, 0.1257, 0.02};

const float ZONA_ENTRADA_GRADOS = 2.0;
const float ZONA_SALIDA_GRADOS  = 3.5;

// Estado del controlador principal
uint8_t ejeActivo = 1;
float consigna = 60.0;
bool controlActivo = false;
bool enZonaObjetivo = false;
bool telemetriaActiva = false;

float errorAcumulado = 0.0;
float errorAnterior = 0.0;
float dFiltrada = 0.0;
float anguloAnteriorEstable = 0.0;
unsigned long tiempoQuietoMs = 0;
unsigned long tiempoAnterior = 0;
unsigned long ultimoEnvioTelemetria = 0;

// Estado independiente para sujetar el Codo en background (comando f125 / f0)
bool codoFijoActivo = false;
float consignaCodoFijo = 125.0;
bool enZonaObjetivoCodoFijo = false;
float errorAcumuladoCodoFijo = 0.0;
float errorAnteriorCodoFijo = 0.0;
float dFiltradaCodoFijo = 0.0;
float anguloAnteriorEstableCodoFijo = 0.0;
unsigned long tiempoQuietoMsCodoFijo = 0;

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
// CONTROL PID Y ACTUACIÓN LINEALIZADA
// =====================================================================
float calcular_pid(uint8_t eje, float setpoint, float anguloActual, float dt) {
  float error = setpoint - anguloActual;

  // Auto-freno si lleva > 400 ms quieto (menos de 0.15° de cambio) dentro de ±3.0°
  if (!enZonaObjetivo && abs(error) <= 3.0) {
    if (abs(anguloActual - anguloAnteriorEstable) < 0.15) {
      tiempoQuietoMs += (unsigned long)(dt * 1000.0);
      if (tiempoQuietoMs >= 400) {
        enZonaObjetivo = true;
      }
    } else {
      tiempoQuietoMs = 0;
      anguloAnteriorEstable = anguloActual;
    }
  } else {
    tiempoQuietoMs = 0;
    anguloAnteriorEstable = anguloActual;
  }

  if (enZonaObjetivo) {
    if (abs(error) > ZONA_SALIDA_GRADOS) {
      enZonaObjetivo = false;
      tiempoQuietoMs = 0;
    }
  } else {
    if (abs(error) <= ZONA_ENTRADA_GRADOS) {
      enZonaObjetivo = true;
    }
  }

  if (enZonaObjetivo) {
    errorAcumulado = 0.0;
    errorAnterior = error;
    dFiltrada = 0.0;
    return 0.0;
  }

  float P_out = Kp[eje] * error;

  if ((error > 0 && errorAnterior < 0) || (error < 0 && errorAnterior > 0)) {
    errorAcumulado = 0.0;
  }
  float posibleIntegral = errorAcumulado + (error * dt);
  float I_out = Ki[eje] * posibleIntegral;
  if (abs(P_out + I_out) < 100.0) {
    errorAcumulado = posibleIntegral;
  } else {
    I_out = Ki[eje] * errorAcumulado;
  }

  // Derivada con filtro paso bajo para evitar picos por ruido del encoder
  float D_raw = Kd[eje] * ((error - errorAnterior) / dt);
  dFiltrada = (0.70 * dFiltrada) + (0.30 * D_raw);
  float D_out = dFiltrada;

  errorAnterior = error;

  return P_out + I_out + D_out;
}

void frenarMotor(uint8_t eje) {
  uint8_t pin1 = (eje == 0) ? M_BASE_IN1 : ((eje == 1) ? M_HOMBRO_IN1 : M_CODO_IN1);
  uint8_t pin2 = (eje == 0) ? M_BASE_IN2 : ((eje == 1) ? M_HOMBRO_IN2 : M_CODO_IN2);
  digitalWrite(pin1, HIGH);
  digitalWrite(pin2, HIGH);
}

void soltarMotor(uint8_t eje) {
  uint8_t pin1 = (eje == 0) ? M_BASE_IN1 : ((eje == 1) ? M_HOMBRO_IN1 : M_CODO_IN1);
  uint8_t pin2 = (eje == 0) ? M_BASE_IN2 : ((eje == 1) ? M_HOMBRO_IN2 : M_CODO_IN2);
  digitalWrite(pin1, LOW);
  digitalWrite(pin2, LOW);
}

// Escala 0-799 en Timers 1 y 4 (20 kHz) y 0-255 en Timer 2 (31.3 kHz)
void escribirPwmEje(uint8_t eje, uint8_t pin, int pwm255) {
  pwm255 = constrain(pwm255, 0, 255);
  if (eje == 0 || eje == 1) {
    int pwm799 = map(pwm255, 0, 255, 0, 799);
    analogWrite(pin, pwm799);
  } else {
    analogWrite(pin, pwm255);
  }
}

void aplicarSalidaLinealizada(uint8_t eje, float u_pid, float anguloActual) {
  if (abs(u_pid) < 0.2) {
    frenarMotor(eje);
    return;
  }

  float pwmFinal = 0.0;

  if (eje == 1) {
    // =================================================================
    // HOMBRO (Eje 1): subida intacta + bajada suave sin invertir polaridad
    // 17° = abajo horizontal (máx. gravedad) | 104° = arriba vertical
    // =================================================================
    float rad = (ANGULO_HORIZ_HOMBRO - anguloActual) * DEG_TO_RAD;
    float factorGrav = constrain(cos(rad), 0.0, 1.0);
    float G_out = KG_HOMBRO * factorGrav;
    float errorAbs = abs(consigna - anguloActual);

    if (u_pid > 0) {
      // SUBIR: 130*cos + 30 (en horizontal = 160 PWM) + u_pid
      float escalaFriccion = constrain(errorAbs / 8.0, 0.0, 1.0);
      float ayudaFriccion = FRICCION_SUBIR_HOMBRO * escalaFriccion;
      pwmFinal = G_out + ayudaFriccion + u_pid;
      pwmFinal = constrain(pwmFinal, 0.0, (float)MAX_PWM_EJE[1]);
    } else {
      // BAJAR SUAVE SIN INVERTIR POLARIDAD: desbloquea solo si está parado y frena suavemente con la gravedad
      float frenoBase = G_out * 0.25;
      float frenoFinal = (G_out * 0.58) + u_pid;
      float tFreno = 1.0 - constrain(errorAbs / 15.0, 0.0, 1.0);
      pwmFinal = frenoBase + tFreno * (frenoFinal - frenoBase);

      // Solo si el brazo está prácticamente parado lejos del objetivo, da el toque de -42 PWM para vencer fricción
      if (errorAbs > 6.0 && abs(dFiltrada) < 0.6) {
        pwmFinal = -MIN_PWM_BAJAR_HOMBRO;
      }
      pwmFinal = constrain(pwmFinal, -MIN_PWM_BAJAR_HOMBRO, (float)MAX_PWM_EJE[1]);
    }

  } else if (eje == 2) {
    // =================================================================
    // CODO (Eje 2): INTOCADO
    // =================================================================
    if (u_pid < 0) {
      pwmFinal = -MIN_PWM_SUBIR_CODO + u_pid;
      pwmFinal = constrain(pwmFinal, -(float)MAX_PWM_EJE[2], -MIN_PWM_SUBIR_CODO);
    } else {
      float t = constrain((anguloActual - 140.0) / (200.0 - 140.0), 0.0, 1.0);
      float offsetBajada = MIN_PWM_BAJAR_CODO_ARRIBA + t * (MIN_PWM_BAJAR_CODO_HORIZ - MIN_PWM_BAJAR_CODO_ARRIBA);
      pwmFinal = offsetBajada + u_pid;
      pwmFinal = constrain(pwmFinal, MIN_PWM_BAJAR_CODO_HORIZ, (float)MAX_PWM_EJE[2]);
    }

  } else {
    // BASE (Eje 0)
    pwmFinal = (u_pid > 0) ? (MIN_PWM_BASE + u_pid) : (-MIN_PWM_BASE + u_pid);
    pwmFinal = constrain(pwmFinal, -(float)MAX_PWM_EJE[0], (float)MAX_PWM_EJE[0]);
  }

  if (invertirSentidoMotor[eje]) pwmFinal = -pwmFinal;

  uint8_t pin1 = (eje == 0) ? M_BASE_IN1 : ((eje == 1) ? M_HOMBRO_IN1 : M_CODO_IN1);
  uint8_t pin2 = (eje == 0) ? M_BASE_IN2 : ((eje == 1) ? M_HOMBRO_IN2 : M_CODO_IN2);
  int pwmEntero = (int)abs(pwmFinal);

  if (pwmEntero == 0) {
    frenarMotor(eje);
  } else if (pwmFinal > 0) {
    escribirPwmEje(eje, pin1, pwmEntero);
    digitalWrite(pin2, LOW);
  } else {
    digitalWrite(pin1, LOW);
    escribirPwmEje(eje, pin2, pwmEntero);
  }
}

void actualizarCodoFijo(float dt) {
  if (!codoFijoActivo || ejeActivo == 2) return;

  float angCodo = leerEncoderCrudo(2);
  if (angCodo < 0 || angCodo < ANGULO_MIN[2] - 5.0 || angCodo > ANGULO_MAX[2] + 5.0) {
    codoFijoActivo = false;
    frenarMotor(2);
    return;
  }

  bool bakZona = enZonaObjetivo;
  float bakAcum = errorAcumulado, bakAnt = errorAnterior, bakD = dFiltrada, bakEst = anguloAnteriorEstable;
  unsigned long bakQuieto = tiempoQuietoMs;

  enZonaObjetivo = enZonaObjetivoCodoFijo;
  errorAcumulado = errorAcumuladoCodoFijo;
  errorAnterior = errorAnteriorCodoFijo;
  dFiltrada = dFiltradaCodoFijo;
  anguloAnteriorEstable = anguloAnteriorEstableCodoFijo;
  tiempoQuietoMs = tiempoQuietoMsCodoFijo;

  float u_codo = calcular_pid(2, consignaCodoFijo, angCodo, dt);
  aplicarSalidaLinealizada(2, u_codo, angCodo);

  enZonaObjetivoCodoFijo = enZonaObjetivo;
  errorAcumuladoCodoFijo = errorAcumulado;
  errorAnteriorCodoFijo = errorAnterior;
  dFiltradaCodoFijo = dFiltrada;
  anguloAnteriorEstableCodoFijo = anguloAnteriorEstable;
  tiempoQuietoMsCodoFijo = tiempoQuietoMs;

  enZonaObjetivo = bakZona;
  errorAcumulado = bakAcum;
  errorAnterior = bakAnt;
  dFiltrada = bakD;
  anguloAnteriorEstable = bakEst;
  tiempoQuietoMs = bakQuieto;
}

void imprimirEstado(float anguloActual) {
  if (telemetriaActiva) return;
  Serial.print(F("Eje ")); Serial.print(ejeActivo);
  Serial.print(F(" | Ang: ")); Serial.print(anguloActual, 2);
  Serial.print(F(" -> Obj: ")); Serial.print(consigna, 2);
  Serial.print(F(" | PID: [")); Serial.print(Kp[ejeActivo], 4);
  Serial.print(F(", ")); Serial.print(Ki[ejeActivo], 4);
  Serial.print(F(", ")); Serial.print(Kd[ejeActivo], 4);
  Serial.println(F("]"));
}

void imprimirPosiciones(float angBase) {
  float angHombro = leerEncoderCrudo(1);
  float angCodo   = leerEncoderCrudo(2);
  Serial.print(F("POS -> Base: ")); Serial.print(angBase, 2);
  Serial.print(F(" | Hombro: ")); Serial.print(angHombro, 2);
  Serial.print(F(" | Codo: "));   Serial.println(angCodo, 2);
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

  // Timer 1 (Base, pines 11 y 12) -> Fast PWM 20.0 kHz exactos (TOP = ICR1 = 799)
  TCCR1A = (TCCR1A & 0b11111100) | 0x02;
  TCCR1B = (TCCR1B & 0b11100000) | 0x19;
  ICR1 = 799;

  // Timer 4 (Hombro, pines 7 y 8) -> Fast PWM 20.0 kHz exactos (TOP = ICR4 = 799)
  TCCR4A = (TCCR4A & 0b11111100) | 0x02;
  TCCR4B = (TCCR4B & 0b11100000) | 0x19;
  ICR4 = 799;

  // Timer 2 (Codo, pines 9 y 10) -> 31.3 kHz ultrasónico silencioso (8-bit, 0-255)
  TCCR2B = (TCCR2B & 0b11111000) | 0x01;

  soltarMotor(0); soltarMotor(1); soltarMotor(2);

  Wire.beginTransmission(TCA_ADDR);
  while (Wire.endTransmission() != 0) {
    delay(500);
    Wire.beginTransmission(TCA_ADDR);
  }

  for (uint8_t i = 0; i < 3; i++) {
    seleccionarCanalTCA(CANAL_ENCODER[i]);
    as5600.begin();
  }

  ponerCeroBase();
  tiempoAnterior = millis();
  Serial.println(F("READY"));
}

void loop() {
  float angBase = leerEncoderBaseMultivuelta();
  float anguloActual = (ejeActivo == 0) ? angBase : leerEncoder(ejeActivo);

  if (Serial.available() > 0) {
    String linea = Serial.readStringUntil('\n');
    linea.trim();
    if (linea.length() == 0) return;

    char cmd = linea.charAt(0);
    String val = linea.substring(1);
    val.trim();

    if (cmd == 'e' || cmd == 'E') {
      controlActivo = false;
      frenarMotor(ejeActivo);
      ejeActivo = constrain(val.toInt(), 0, 2);
      anguloActual = leerEncoder(ejeActivo);
      consigna = anguloActual;
      imprimirEstado(anguloActual);
    } else if (cmd == 's' || cmd == 'S') {
      float nuevoObj = val.toFloat();
      if (ejeActivo != 0) {
        nuevoObj = constrain(nuevoObj, ANGULO_MIN[ejeActivo], ANGULO_MAX[ejeActivo]);
      }
      consigna = nuevoObj;
      controlActivo = true;
      enZonaObjetivo = false;
      tiempoQuietoMs = 0;
      anguloAnteriorEstable = anguloActual;
      errorAcumulado = 0.0;
      errorAnterior = consigna - anguloActual;
      dFiltrada = 0.0;
      tiempoAnterior = millis();
      imprimirEstado(anguloActual);
    } else if (cmd == 'f' || cmd == 'F') {
      float angFijo = val.toFloat();
      if (angFijo <= 0.0) {
        codoFijoActivo = false;
        soltarMotor(2);
        if (!telemetriaActiva) Serial.println(F("CODO_FIJO_OFF"));
      } else {
        consignaCodoFijo = constrain(angFijo, ANGULO_MIN[2], ANGULO_MAX[2]);
        codoFijoActivo = true;
        enZonaObjetivoCodoFijo = false;
        tiempoQuietoMsCodoFijo = 0;
        anguloAnteriorEstableCodoFijo = leerEncoderCrudo(2);
        errorAcumuladoCodoFijo = 0.0;
        errorAnteriorCodoFijo = consignaCodoFijo - anguloAnteriorEstableCodoFijo;
        dFiltradaCodoFijo = 0.0;
        if (!telemetriaActiva) {
          Serial.print(F("CODO_FIJO_ON -> "));
          Serial.println(consignaCodoFijo, 2);
        }
      }
    } else if (cmd == 'm' || cmd == 'M') {
      telemetriaActiva = (val.toInt() == 1);
      if (!telemetriaActiva) Serial.println(F("TELEMETRY_OFF"));
    } else if (cmd == 'g' || cmd == 'G') {
      KG_HOMBRO = val.toFloat();
      imprimirEstado(anguloActual);
    } else if (cmd == 'p' || cmd == 'P') {
      Kp[ejeActivo] = val.toFloat();
      imprimirEstado(anguloActual);
    } else if (cmd == 'i' || cmd == 'I') {
      Ki[ejeActivo] = val.toFloat();
      imprimirEstado(anguloActual);
    } else if (cmd == 'd' || cmd == 'D') {
      Kd[ejeActivo] = val.toFloat();
      imprimirEstado(anguloActual);
    } else if (cmd == 'l' || cmd == 'L') {
      imprimirPosiciones(angBase);
    } else if (cmd == 'x' || cmd == 'X') {
      controlActivo = false;
      codoFijoActivo = false;
      telemetriaActiva = false;
      soltarMotor(0); soltarMotor(1); soltarMotor(2);
      Serial.println(F("STOPPED"));
    } else if (cmd == '?') {
      imprimirEstado(anguloActual);
    }
  }

  unsigned long ahora = millis();
  float dt = (ahora - tiempoAnterior) / 1000.0;
  if (dt < 0.010) return; // Bucle fijo a 100 Hz
  tiempoAnterior = ahora;

  if (controlActivo) {
    if (ejeActivo != 0 && (anguloActual < ANGULO_MIN[ejeActivo] - 5.0 || anguloActual > ANGULO_MAX[ejeActivo] + 5.0)) {
      controlActivo = false;
      frenarMotor(ejeActivo);
      if (!telemetriaActiva) Serial.println(F("LIMIT_ABORT"));
      return;
    }

    float u_pid = calcular_pid(ejeActivo, consigna, anguloActual, dt);
    aplicarSalidaLinealizada(ejeActivo, u_pid, anguloActual);
  }

  actualizarCodoFijo(dt);

  if (telemetriaActiva && (ahora - ultimoEnvioTelemetria >= 20)) {
    ultimoEnvioTelemetria = ahora;
    Serial.print(ahora);
    Serial.print(',');
    Serial.print(consigna, 2);
    Serial.print(',');
    Serial.println(anguloActual, 2);
  }
}