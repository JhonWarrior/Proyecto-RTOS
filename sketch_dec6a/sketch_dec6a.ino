#include <Wire.h>

const int I2C_SDA = 21;
const int I2C_SCL = 22;

/* Libera el bus por si el MPU se quedo trabado con SDA en bajo */
void liberarI2C(int sda, int scl)
{
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, HIGH);
  delayMicroseconds(10);

  for (int i = 0; i < 9 && digitalRead(sda) == LOW; i++) {
    digitalWrite(scl, LOW);
    delayMicroseconds(10);
    digitalWrite(scl, HIGH);
    delayMicroseconds(10);
  }

  pinMode(sda, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda, LOW);
  delayMicroseconds(10);
  digitalWrite(scl, HIGH);
  delayMicroseconds(10);
  digitalWrite(sda, HIGH);
  delayMicroseconds(10);

  pinMode(sda, INPUT);
  pinMode(scl, INPUT);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\r\n=== Escaner I2C ===");

  /* Estado de las lineas antes de iniciar: ambas deben estar en 1 */
  pinMode(I2C_SDA, INPUT);
  pinMode(I2C_SCL, INPUT);
  Serial.printf("SDA = %d, SCL = %d (deben ser 1)\r\n",
                digitalRead(I2C_SDA), digitalRead(I2C_SCL));

  liberarI2C(I2C_SDA, I2C_SCL);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
}

void loop() {
  int encontrados = 0;

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("Dispositivo en 0x%02X\r\n", addr);
      encontrados++;

      /* Si es el MPU, leer WHO_AM_I (registro 0x75) */
      if (addr == 0x68 || addr == 0x69) {
        Wire.beginTransmission(addr);
        Wire.write(0x75);
        Wire.endTransmission(false);
        Wire.requestFrom(addr, (uint8_t)1);
        if (Wire.available()) {
          uint8_t id = Wire.read();
          Serial.printf("  WHO_AM_I = 0x%02X", id);
          if (id == 0x70) Serial.println("  -> MPU6500");
          else if (id == 0x71) Serial.println("  -> MPU9250");
          else if (id == 0x73) Serial.println("  -> MPU9255");
          else if (id == 0x68) Serial.println("  -> MPU6050");
          else Serial.println("  -> desconocido");
        }
      }
    }
  }

  if (encontrados == 0)
    Serial.println("No se encontro ningun dispositivo");

  Serial.println("----");
  delay(3000);
}