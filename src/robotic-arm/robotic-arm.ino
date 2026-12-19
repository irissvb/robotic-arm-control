#include <Wire.h>
#include <AS5600.h>
#include <Servo.h>

AS5600 as5600;
Servo servoPinza;

// Bluetooth HC-05 / HC-06 en Arduino Mega: TX1=18, RX1=19
HardwareSerial& BT = Serial1;
const unsigned long BT_BAUD = 9600;

const uint8_t TCA_ADDR = 0x70;
const uint8_t CANAL_ENCODER[2] = {0, 1}; // 0: Base, 1: Hombro (Codo unido al hombro)

// =====================================================================
// 1. CONFIGURACIÓN DE PINES (Arduino Mega)
// =====================================================================
const uint8_t M_BASE_IN1   = 12, M_BASE_IN2   = 11; // Eje 0 (Base - Timer 1, 16-bit)
const uint8_t M_HOMBRO_IN1 = 8,  M_HOMBRO_IN2 = 7;  // Eje 1 (Hombro - Timer 4, 16-bit)
const uint8_t M_CODO_IN1   = 10, M_CODO_IN2   = 9;  // Codo (Timer 2, 8-bit - fijo con bridas)

const uint8_t PIN_SERVO_PINZA = 4; // Pinza

// =====================================================================
// 2. PARÁMETROS PID POR EJE {Base, Hombro}
// =====================================================================
const float Kp[2] = {0.3400, 0.6000};
const float Ki[2] = {1.5000, 0.3500};
const float Kd[2] = {0.0100, 0.0300};

// Límites físicos de seguridad {Base, Hombro}
const float ANGULO_MIN[2] = {0.0,   275.0};
const float ANGULO_MAX[2] = {540.0, 315.0};

// Posiciones Home de referencia
const float HOME_BASE   = 90.0;
const float HOME_HOMBRO = 275.0;
const int   HOME_PINZA  = 90;

// --- Seguridad de la base ---
const float MARGEN_BASE = 15.0; // limite de parada: -15.0 a 555.0

// --- Seguridad del encoder del hombro ---
const float MARGEN_INF_HOMBRO = 30.0;   // limite inferior de parada: 245.0
const float MARGEN_SUP_HOMBRO = 25.0;   // limite superior de parada: 340.0
const float MAX_SALTO_HOMBRO  = 10.0;
const uint8_t MAX_FALLOS_HOMBRO = 5;

// Límites físicos de la Pinza
const int PINZA_ABIERTA = 90;
const int PINZA_CERRADA = 45;
const int PINZA_MIN     = 45;
const int PINZA_MAX     = 90;

// =====================================================================
// 3. LINEALIZACIÓN {Base, Hombro}
// =====================================================================
const float MIN_PWM_BASE = 35.0;

const float KG_HOMBRO              = 150.0;
const float ANGULO_HORIZ_HOMBRO    = 350.0;
const float IMPULSO_SUBIR_HOMBRO   = 58.0;
const float FACTOR_RETENCION_BAJAR = 0.45;
const float OFFSET_BAJAR_HOMBRO    = 25.0;

const int MAX_PWM_EJE[2] = {180, 250};
bool invertirSentidoMotor[2] = {true, false};

const float ZONA_ENTRADA_EJE[2] = {2.0, 1.8};
const float ZONA_SALIDA_EJE[2]  = {3.5, 3.0};

// =====================================================================
// 4. VARIABLES DE ESTADO
// =====================================================================
float setpointUsuario[2]        = {0.0, HOME_HOMBRO};
float errorAcumulado[2]         = {0.0, 0.0};
float errorAnterior[2]          = {0.0, 0.0};
float dFiltrada[2]              = {0.0, 0.0};
bool  enZonaObjetivo[2]         = {false, false};
float anguloAnteriorEstable[2]  = {0.0, 0.0};
unsigned long tiempoQuietoMs[2] = {0, 0};

int anguloPinza = HOME_PINZA;
bool pinzaAcoplada = false;

float ultimaLecturaCrudaBase = 0.0;
long vueltasBase = 0;
float offsetCeroBase = 0.0;

float ultimoHombro = -1.0;
uint8_t fallosHombro = 0;

bool controlActivo = false;
unsigned long tiempoAnterior = 0;
const unsigned long TS_MS = 10;

String bufUSB = "";
String bufBT  = "";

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
  if (eje >= 2) return -1.0;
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

float leerEje(uint8_t eje) {
  if (eje == 0) return leerEncoderBaseMultivuelta();
  if (eje == 1) return leerEncoderCrudo(1);
  return -1.0;
}

float leerHombroFiltrado() {
  float a = leerEncoderCrudo(1);
  float dif = 0.0;
  if (a >= 0 && ultimoHombro >= 0) {
    dif = fabs(a - ultimoHombro);
    if (dif > 180.0) dif = 360.0 - dif;
  }
  if (a >= 0 && (ultimoHombro < 0 || dif <= MAX_SALTO_HOMBRO)) {
    ultimoHombro = a;
    fallosHombro = 0;
    return a;
  }
  if (++fallosHombro > MAX_FALLOS_HOMBRO) return -1.0;
  return ultimoHombro;
}

float aElevacion(float lectura) {
  float d = ANGULO_HORIZ_HOMBRO - lectura;
  while (d > 180.0) d -= 360.0;
  while (d < -180.0) d += 360.0;
  return d;
}

float setpointControl(uint8_t eje) {
  return (eje == 1) ? aElevacion(setpointUsuario[1]) : setpointUsuario[eje];
}

void resetearEstadoPID(uint8_t eje, float anguloActual) {
  errorAcumulado[eje] = 0.0;
  errorAnterior[eje] = setpointControl(eje) - anguloActual;
  dFiltrada[eje] = 0.0;
  enZonaObjetivo[eje] = false;
  anguloAnteriorEstable[eje] = anguloActual;
  tiempoQuietoMs[eje] = 0;
}

void ponerCeroBase() {
  float crudo = leerEncoderCrudo(0);
  if (crudo >= 0) {
    ultimaLecturaCrudaBase = crudo;
    vueltasBase = 0;
    offsetCeroBase = crudo;
    setpointUsuario[0] = 0.0;
    resetearEstadoPID(0, 0.0);
  }
}

// =====================================================================
// MOTORES Y PINZA
// =====================================================================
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

void apagarTodosLosMotores() {
  soltarMotor(0);
  soltarMotor(1);
  soltarMotor(2); // Codo suelto, sujeto con bridas al hombro
}

void pararPorSeguridadHombro(const __FlashStringHelper* motivo, float ang) {
  controlActivo = false;
  frenarMotor(0);
  frenarMotor(1);
  soltarMotor(2);
  Serial.print(F("PARADA DE SEGURIDAD HOMBRO: "));
  Serial.print(motivo);
  Serial.print(F(" (lectura = "));
  Serial.print(ang, 2);
  Serial.println(F(")"));
  BT.println(F("ERR,HOMBRO"));
}

void escribirPwmEje(uint8_t eje, uint8_t pin, int pwm255) {
  pwm255 = constrain(pwm255, 0, 255);
  int pwm799 = map(pwm255, 0, 255, 0, 799);
  analogWrite(pin, pwm799);
}

void moverPinza(int grados) {
  if (!pinzaAcoplada) {
    servoPinza.attach(PIN_SERVO_PINZA);
    pinzaAcoplada = true;
  }
  anguloPinza = constrain(grados, PINZA_MIN, PINZA_MAX);
  servoPinza.write(anguloPinza);
}

// =====================================================================
// PID BASE Y HOMBRO
// =====================================================================
float calcularPID(uint8_t eje, float setpoint, float anguloActual, float dt) {
  float error = setpoint - anguloActual;

  if (eje == 0) {
    if (!enZonaObjetivo[0] && abs(error) <= 2.5) {
      if (abs(anguloActual - anguloAnteriorEstable[0]) < 0.15) {
        tiempoQuietoMs[0] += (unsigned long)(dt * 1000.0);
        if (tiempoQuietoMs[0] >= 400) enZonaObjetivo[0] = true;
      } else {
        tiempoQuietoMs[0] = 0;
        anguloAnteriorEstable[0] = anguloActual;
      }
    } else {
      tiempoQuietoMs[0] = 0;
      anguloAnteriorEstable[0] = anguloActual;
    }
  }

  if (enZonaObjetivo[eje]) {
    if (abs(error) > ZONA_SALIDA_EJE[eje]) {
      enZonaObjetivo[eje] = false;
      tiempoQuietoMs[eje] = 0;
    }
  } else if (abs(error) <= ZONA_ENTRADA_EJE[eje]) {
    enZonaObjetivo[eje] = true;
  }

  if (enZonaObjetivo[eje]) {
    errorAcumulado[eje] = 0.0;
    errorAnterior[eje] = error;
    dFiltrada[eje] = 0.0;
    return 0.0;
  }

  float P_out = Kp[eje] * error;
  if ((error > 0 && errorAnterior[eje] < 0) || (error < 0 && errorAnterior[eje] > 0)) {
    errorAcumulado[eje] = 0.0;
  }
  float posibleIntegral = errorAcumulado[eje] + (error * dt);
  float I_out = Ki[eje] * posibleIntegral;
  if (abs(P_out + I_out) < 100.0) {
    errorAcumulado[eje] = posibleIntegral;
  } else {
    I_out = Ki[eje] * errorAcumulado[eje];
  }

  float D_raw = Kd[eje] * ((error - errorAnterior[eje]) / dt);
  dFiltrada[eje] = (0.70 * dFiltrada[eje]) + (0.30 * D_raw);
  errorAnterior[eje] = error;

  return P_out + I_out + dFiltrada[eje];
}

void aplicarSalidaLinealizada(uint8_t eje, float u_pid, float anguloActual) {
  if (!controlActivo) {
    frenarMotor(eje);
    return;
  }

  if (abs(u_pid) < 0.2) {
    if (eje == 1) {
      float radHold = anguloActual * DEG_TO_RAD;
      float gHold = KG_HOMBRO * constrain(cos(radHold), 0.0, 1.0) * 0.92;
      if (invertirSentidoMotor[1]) gHold = -gHold;
      int pwmHold = (int)abs(gHold);
      if (pwmHold < 5) {
        frenarMotor(1);
      } else if (gHold > 0) {
        escribirPwmEje(1, M_HOMBRO_IN1, pwmHold);
        digitalWrite(M_HOMBRO_IN2, LOW);
      } else {
        digitalWrite(M_HOMBRO_IN1, LOW);
        escribirPwmEje(1, M_HOMBRO_IN2, pwmHold);
      }
    } else {
      frenarMotor(eje);
    }
    return;
  }

  float pwmFinal = 0.0;
  if (eje == 1) {
    float rad = anguloActual * DEG_TO_RAD;
    float G_out = KG_HOMBRO * constrain(cos(rad), 0.0, 1.0);
    if (u_pid > 0) {
      pwmFinal = G_out + IMPULSO_SUBIR_HOMBRO + constrain(u_pid, 0.0, 60.0);
      pwmFinal = constrain(pwmFinal, 0.0, (float)MAX_PWM_EJE[1]);
    } else {
      pwmFinal = (G_out * FACTOR_RETENCION_BAJAR - OFFSET_BAJAR_HOMBRO) + constrain(u_pid, -15.0, 0.0);
      pwmFinal = constrain(pwmFinal, -28.0, (float)MAX_PWM_EJE[1]);
    }
  } else {
    pwmFinal = (u_pid > 0) ? (MIN_PWM_BASE + u_pid) : (-MIN_PWM_BASE + u_pid);
    pwmFinal = constrain(pwmFinal, -(float)MAX_PWM_EJE[0], (float)MAX_PWM_EJE[0]);
  }

  if (invertirSentidoMotor[eje]) pwmFinal = -pwmFinal;
  uint8_t pin1 = (eje == 0) ? M_BASE_IN1 : M_HOMBRO_IN1;
  uint8_t pin2 = (eje == 0) ? M_BASE_IN2 : M_HOMBRO_IN2;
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

void imprimirEstado() {
  Serial.print(F("Activo: ")); Serial.println(controlActivo ? F("SI") : F("NO"));

  float ang0 = leerEje(0);
  Serial.print(F("  Base (0)   -> Actual: ")); Serial.print(ang0, 2);
  Serial.print(F(" | Objetivo: ")); Serial.println(setpointUsuario[0], 2);

  float ang1 = leerEje(1);
  Serial.print(F("  Hombro (1) -> Actual: ")); Serial.print(ang1, 2);
  Serial.print(F(" | Objetivo: ")); Serial.println(setpointUsuario[1], 2);

  Serial.print(F("  Pinza (4)  -> "));
  if (!pinzaAcoplada) {
    Serial.println(F("INACTIVA (sin mover)"));
  } else {
    Serial.print(F("Posicion: ")); Serial.print(anguloPinza);
    Serial.println(anguloPinza >= (PINZA_ABIERTA - 3) ? F(" [ABIERTA]") : (anguloPinza <= (PINZA_CERRADA + 3) ? F(" [CERRADA]") : F("")));
  }
}

// Formato compatible con showAngles de la app: A,<base>,<hombro>,<codo_fijo>,<pinza>
void enviarAngulosBT() {
  float ang0 = leerEje(0);
  float ang1 = leerEje(1);
  int bVal = (ang0 > -9000.0) ? (int)round(ang0) : 0;
  int hVal = (ang1 >= 0.0) ? (int)round(ang1) : (int)HOME_HOMBRO;
  int cVal = 0;
  int gVal = anguloPinza;

  BT.print(F("A,"));
  BT.print(bVal); BT.print(',');
  BT.print(hVal); BT.print(',');
  BT.print(cVal); BT.print(',');
  BT.println(gVal);
}

void establecerDestino(float spBase, float spHombro) {
  setpointUsuario[0] = constrain(spBase, ANGULO_MIN[0], ANGULO_MAX[0]);
  if (spHombro != setpointUsuario[1]) {
    setpointUsuario[1] = constrain(spHombro, ANGULO_MIN[1], ANGULO_MAX[1]);
  }

  float ang0 = leerEje(0);
  float ang1 = leerEje(1);
  if (ang0 > -9000.0) resetearEstadoPID(0, ang0);
  if (ang1 >= 0.0)     resetearEstadoPID(1, aElevacion(ang1));

  ultimoHombro = -1.0;
  fallosHombro = 0;

  controlActivo = true;
  imprimirEstado();
}

void procesarLinea(String linea, bool desdeBT) {
  linea.trim();
  if (linea.endsWith("\\n")) {
    linea.remove(linea.length() - 2);
    linea.trim();
  }
  if (linea.length() == 0) return;

  // Comandos de la app
  if (linea.equalsIgnoreCase("A") || linea.equalsIgnoreCase("P")) {
    if (desdeBT) enviarAngulosBT();
    else imprimirEstado();
    return;
  }
  if (linea.equalsIgnoreCase("S")) {
    controlActivo = false;
    apagarTodosLosMotores();
    Serial.println(F("PARADA DE EMERGENCIA (BT/APP)"));
    if (desdeBT) BT.println(F("OK,STOP"));
    return;
  }
  if (linea.equalsIgnoreCase("H") || linea.equalsIgnoreCase("home")) {
    moverPinza(HOME_PINZA);
    establecerDestino(HOME_BASE, HOME_HOMBRO);
    if (desdeBT) BT.println(F("OK,HOME"));
    return;
  }

  // Formato J,<n>,<valor> de la app (1: Base, 2: Hombro, 3: ignorado/codo fijo, 5 o 4: Pinza)
  char cmd = toupper(linea.charAt(0));
  if (cmd == 'J') {
    int c1 = linea.indexOf(',');
    int c2 = (c1 >= 0) ? linea.indexOf(',', c1 + 1) : -1;
    if (c1 > 0 && c2 > c1) {
      int joint = linea.substring(c1 + 1, c2).toInt();
      float val = linea.substring(c2 + 1).toFloat();
      if (joint == 1) {
        establecerDestino(val, setpointUsuario[1]);
      } else if (joint == 2) {
        establecerDestino(setpointUsuario[0], val);
      } else if (joint == 4 || joint == 5) {
        moverPinza((int)round(val));
        imprimirEstado();
      }
    }
    return;
  }

  // Comandos clásicos por serie/BT
  char c = tolower(linea.charAt(0));
  String resto = linea.substring(1);
  resto.trim();

  if (c == 'm') {
    float vals[3];
    int count = 0;
    int start = 0;
    while (count < 3 && start < (int)resto.length()) {
      int esp = resto.indexOf(' ', start);
      if (esp == -1) esp = resto.length();
      String token = resto.substring(start, esp);
      token.trim();
      if (token.length() > 0) vals[count++] = token.toFloat();
      start = esp + 1;
    }
    if (count == 2) {
      establecerDestino(vals[0], vals[1]);
    } else if (count == 3) {
      moverPinza((int)vals[2]);
      establecerDestino(vals[0], vals[1]);
    }
  } else if (c == 'b') {
    establecerDestino(resto.toFloat(), setpointUsuario[1]);
  } else if (c == 'h') {
    establecerDestino(setpointUsuario[0], resto.toFloat());
  } else if (c == 'g') {
    moverPinza(resto.toInt());
    imprimirEstado();
  } else if (c == 'o') {
    moverPinza(PINZA_ABIERTA);
    imprimirEstado();
  } else if (c == 'p') {
    moverPinza(PINZA_CERRADA);
    imprimirEstado();
  } else if (c == 'z') {
    controlActivo = false;
    apagarTodosLosMotores();
    ponerCeroBase();
    Serial.println(F("Base calibrada a 0.00 grados en la posicion actual."));
    imprimirEstado();
  } else if (c == 'l') {
    imprimirEstado();
  } else if (c == 'x') {
    controlActivo = false;
    apagarTodosLosMotores();
    Serial.println(F("PARADA DE EMERGENCIA"));
    imprimirEstado();
  }
}

void leerPuertosSerie() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n') {
      procesarLinea(bufUSB, false);
      bufUSB = "";
    } else if (ch != '\r') {
      bufUSB += ch;
    }
  }

  while (BT.available() > 0) {
    char ch = (char)BT.read();
    if (ch == '\n') {
      procesarLinea(bufBT, true);
      bufBT = "";
    } else if (ch != '\r') {
      bufBT += ch;
    }
  }
}

// =====================================================================
// SETUP Y LOOP PRINCIPAL
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);
  BT.begin(BT_BAUD);
  Wire.begin();

  pinMode(M_BASE_IN1, OUTPUT);   pinMode(M_BASE_IN2, OUTPUT);
  pinMode(M_HOMBRO_IN1, OUTPUT); pinMode(M_HOMBRO_IN2, OUTPUT);
  pinMode(M_CODO_IN1, OUTPUT);   pinMode(M_CODO_IN2, OUTPUT);

  // Timer 1 (Base, pines 11 y 12) -> 20.0 kHz
  TCCR1A = (TCCR1A & 0b11111100) | 0x02;
  TCCR1B = (TCCR1B & 0b11100000) | 0x19;
  ICR1 = 799;

  // Timer 4 (Hombro, pines 7 y 8) -> 20.0 kHz
  TCCR4A = (TCCR4A & 0b11111100) | 0x02;
  TCCR4B = (TCCR4B & 0b11100000) | 0x19;
  ICR4 = 799;

  // Timer 2 (Codo, pines 9 y 10) -> 31.3 kHz
  TCCR2B = (TCCR2B & 0b11111000) | 0x01;

  apagarTodosLosMotores();

  Wire.beginTransmission(TCA_ADDR);
  while (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: TCA9548A no detectado en 0x70."));
    delay(1000);
    Wire.beginTransmission(TCA_ADDR);
  }

  for (uint8_t i = 0; i < 2; i++) {
    seleccionarCanalTCA(CANAL_ENCODER[i]);
    as5600.begin();
    if (!as5600.isConnected()) {
      Serial.print(F("AVISO: Revisa encoder eje ")); Serial.println(i);
    }
  }

  ponerCeroBase();

  float angHombro = leerEje(1);
  if (angHombro >= 0) {
    setpointUsuario[1] = angHombro;
    resetearEstadoPID(1, aElevacion(angHombro));
  }

  Serial.println(F("=== BRAZO LISTO (USB + BT Serial1) ==="));
  imprimirEstado();
  tiempoAnterior = millis();
}

void loop() {
  unsigned long ahora = millis();
  leerPuertosSerie();

  if (ahora - tiempoAnterior >= TS_MS) {
    float dt = (ahora - tiempoAnterior) / 1000.0;
    tiempoAnterior = ahora;

    float ang0 = leerEncoderBaseMultivuelta();
    if (ang0 < -9000.0) return;

    if (!controlActivo) return;

    if (ang0 < ANGULO_MIN[0] - MARGEN_BASE || ang0 > ANGULO_MAX[0] + MARGEN_BASE) {
      controlActivo = false;
      frenarMotor(0);
      frenarMotor(1);
      soltarMotor(2);
      Serial.print(F("PARADA DE SEGURIDAD BASE: fuera de rango ("));
      Serial.print(ang0, 2);
      Serial.println(F(")"));
      BT.println(F("ERR,BASE"));
      return;
    }

    float ang1 = leerHombroFiltrado();
    if (ang1 < 0) {
      pararPorSeguridadHombro(F("lecturas invalidas/saltos"), ang1);
      return;
    }
    if (ang1 < ANGULO_MIN[1] - MARGEN_INF_HOMBRO || ang1 > ANGULO_MAX[1] + MARGEN_SUP_HOMBRO) {
      pararPorSeguridadHombro(F("fuera de rango"), ang1);
      return;
    }

    float elev1 = aElevacion(ang1);
    float u0 = calcularPID(0, setpointUsuario[0], ang0, dt);
    float u1 = calcularPID(1, setpointControl(1), elev1, dt);
    aplicarSalidaLinealizada(0, u0, ang0);
    aplicarSalidaLinealizada(1, u1, elev1);
  }
}