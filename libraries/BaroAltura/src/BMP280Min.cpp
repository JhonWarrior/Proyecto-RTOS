#include "BMP280Min.h"

bool BMP280Min::escribir_(uint8_t reg, uint8_t val) {
  w_->beginTransmission(addr_); w_->write(reg); w_->write(val);
  return w_->endTransmission() == 0;
}

bool BMP280Min::leer_(uint8_t reg, uint8_t *dst, uint8_t n) {
  w_->beginTransmission(addr_); w_->write(reg);
  if (w_->endTransmission(false) != 0) return false;
  if (w_->requestFrom((int)addr_, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) dst[i] = w_->read();
  return true;
}

bool BMP280Min::begin(TwoWire &w, uint8_t addr) {
  w_ = &w; addr_ = addr;
  if (!leer_(0xD0, &id_, 1)) return false;
  if (id_ != 0x58) return false;                 // 0x58 = BMP280 (0x60 seria un BME280)
  escribir_(0xE0, 0xB6); delay(10);              // reset por software
  uint8_t b[24];
  if (!leer_(0x88, b, 24)) return false;
  auto u16 = [&](int i) { return (uint16_t)(b[i] | (b[i + 1] << 8)); };
  c_.T1 = u16(0);  c_.T2 = (int16_t)u16(2);  c_.T3 = (int16_t)u16(4);
  c_.P1 = u16(6);  c_.P2 = (int16_t)u16(8);  c_.P3 = (int16_t)u16(10);
  c_.P4 = (int16_t)u16(12); c_.P5 = (int16_t)u16(14); c_.P6 = (int16_t)u16(16);
  c_.P7 = (int16_t)u16(18); c_.P8 = (int16_t)u16(20); c_.P9 = (int16_t)u16(22);
  return escribir_(0xF5, 0x00);                  // IIR apagado, standby irrelevante en modo forzado
}

bool BMP280Min::medir(float &presionPa, float &tempC) {
  // ctrl_meas: osrs_t=x2 (010), osrs_p=x16 (101), mode=forzado (01) -> 0x55
  if (!escribir_(0xF4, 0x55)) return false;
  delay(2);
  uint32_t t0 = millis();
  uint8_t st = 0x08;
  while (st & 0x08) {                            // bit "measuring"
    if (millis() - t0 > 80) return false;        // tiempo maximo de medida ~43 ms
    delay(1);
    if (!leer_(0xF3, &st, 1)) return false;
  }
  uint8_t d[6];
  if (!leer_(0xF7, d, 6)) return false;          // lectura en rafaga (recomendada por Bosch)
  int32_t adcP = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
  int32_t adcT = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
  compensar(c_, adcT, adcP, tempC, presionPa);
  return !isnan(presionPa) && presionPa > 30000.0f && presionPa < 110000.0f;
}

void BMP280Min::compensar(const BMP280Calib &c, int32_t adcT, int32_t adcP, float &tempC, float &presionPa) {
  int32_t v1i = ((((adcT >> 3) - ((int32_t)c.T1 << 1))) * ((int32_t)c.T2)) >> 11;
  int32_t v2i = (((((adcT >> 4) - (int32_t)c.T1) * ((adcT >> 4) - (int32_t)c.T1)) >> 12) * (int32_t)c.T3) >> 14;
  int32_t tFine = v1i + v2i;
  tempC = ((tFine * 5 + 128) >> 8) / 100.0f;

  int64_t v1 = (int64_t)tFine - 128000;
  int64_t v2 = v1 * v1 * (int64_t)c.P6;
  v2 = v2 + ((v1 * (int64_t)c.P5) << 17);
  v2 = v2 + (((int64_t)c.P4) << 35);
  v1 = ((v1 * v1 * (int64_t)c.P3) >> 8) + ((v1 * (int64_t)c.P2) << 12);
  v1 = (((((int64_t)1) << 47) + v1)) * ((int64_t)c.P1) >> 33;
  if (v1 == 0) { presionPa = NAN; return; }
  int64_t p = 1048576 - adcP;
  p = (((p << 31) - v2) * 3125) / v1;
  v1 = (((int64_t)c.P9) * (p >> 13) * (p >> 13)) >> 25;
  v2 = (((int64_t)c.P8) * p) >> 19;
  p = ((p + v1 + v2) >> 8) + (((int64_t)c.P7) << 4);
  presionPa = (float)p / 256.0f;
}
