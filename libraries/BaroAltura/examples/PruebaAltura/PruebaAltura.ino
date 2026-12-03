// Prueba del barometro BMP280 (HW-611) con ESP32: SDA=21, SCL=22, dir 0x76.
// Serial Plotter a 115200: cruda, filtrada, final (metros).
// Boton BOOT o 'z' = re-cero manual ; 'c' = recalibrar.
#include <BaroAltura.h>

#define PIN_SDA   21
#define PIN_SCL   22
#define BMP_ADDR  0x76
#define PIN_BOTON 0
#define PLOT_EXTRA 0          // 1: agrega canales mov / tierra / atipico

BaroAltura baro;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BOTON, INPUT_PULLUP);
  baro.setLog(&Serial);
  if (!baro.begin(PIN_SDA, PIN_SCL, BMP_ADDR)) {
    Serial.println("# ERROR: no se detecta el BMP280 (ID 0x58) en 0x76. Revisa cableado.");
    Serial.printf("# ID leido: 0x%02X (0x60 = BME280, otra libreria)\n", baro.chipId());
    while (true) delay(1000);
  }
  baro.calibrar();                       // ~21 s con el sensor quieto
  Serial.println("# Listo. Abre el Serial Plotter.");
}

void loop() {
  static uint32_t prox = millis();
  static bool botonPrev = true;
  prox += 50;                            // 20 Hz

  if (baro.actualizar(false)) {          // false = sin IMU todavia
    Serial.printf("cruda:%.3f,filtrada:%.3f,final:%.3f", baro.cruda(), baro.filtrada(), baro.final());
#if PLOT_EXTRA
    Serial.printf(",mov:%.2f,tierra:%.2f,atipico:%.2f",
                  baro.enMovimiento() ? 0.10f : 0.f, baro.enTierra() ? 0.05f : 0.f, baro.atipico() ? 0.15f : 0.f);
#endif
    Serial.println();
  }

  bool boton = digitalRead(PIN_BOTON);
  if (!boton && botonPrev) { baro.reCero(); Serial.println("# re-cero manual"); }
  botonPrev = boton;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'z') { baro.reCero(); Serial.println("# re-cero manual"); }
    if (c == 'c') { baro.calibrar(); prox = millis(); }
  }

  int32_t espera = (int32_t)(prox - millis());
  if (espera > 0) delay(espera); else prox = millis();
}
