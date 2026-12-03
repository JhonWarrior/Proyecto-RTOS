#pragma once
#include <Arduino.h>
#include <Wire.h>

struct BMP280Calib {
  uint16_t T1; int16_t T2, T3;
  uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9;
};

// Driver minimo del BMP280: x16 presion, x2 temperatura, IIR apagado, modo forzado.
class BMP280Min {
 public:
  bool begin(TwoWire &w, uint8_t addr);
  uint8_t id() const { return id_; }
  // Dispara una medida y espera (~40 ms). Devuelve presion [Pa] y temperatura [C].
  bool medir(float &presionPa, float &tempC);
  // Formulas de compensacion del datasheet Bosch (version 32/64 bit enteros).
  static void compensar(const BMP280Calib &c, int32_t adcT, int32_t adcP, float &tempC, float &presionPa);
 private:
  TwoWire *w_ = nullptr; uint8_t addr_ = 0x76, id_ = 0; BMP280Calib c_{};
  bool leer_(uint8_t reg, uint8_t *dst, uint8_t n);
  bool escribir_(uint8_t reg, uint8_t val);
};
