#include <Wire.h>
#include <AS5600.h>

#ifdef ARDUINO_SAMD_VARIANT_COMPLIANCE
  #define SERIAL SerialUSB
#else
  #define SERIAL Serial
#endif

AS5600 as5600;

void setup() 
{
  SERIAL.begin(115200);
  Wire.begin();
  
  SERIAL.println("Iniciando AS5600...");

  as5600.begin();

  // Esperar a detectar comunicación I2C
  while (!as5600.isConnected()) {
    SERIAL.println("Esperando conexión I2C con AS5600...");
    delay(1000);
  }

  // Esperar a que el imán esté detectado y bien alineado
  while (!as5600.detectMagnet()) {
    SERIAL.println("Imán no detectado. Acerque el imán al sensor.");
    delay(1000);
  }

  SERIAL.println("¡Imán detectado correctamente!");
}

void loop() {
  // 1. Obtener ángulo absoluto sin convertir (0 a 4095)
  uint16_t rawAngle = as5600.rawAngle();

  // 2. Obtener ángulo absoluto en grados (0.0° a 360.0°)
  float grados = rawAngle * (360.0 / 4096.0);

  // Imprimir lecturas
  SERIAL.print("Raw (0-4095): ");
  SERIAL.print(rawAngle);
  SERIAL.print("  |  Ángulo: ");
  SERIAL.print(grados, 2);
  SERIAL.println(" °");

  delay(100);
}