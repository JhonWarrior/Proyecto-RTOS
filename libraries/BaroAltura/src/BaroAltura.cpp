#include "BaroAltura.h"

bool BaroAltura::begin(int sda, int scl, uint8_t addr, uint32_t i2cHz) {
  Wire.begin(sda, scl); Wire.setClock(i2cHz);
  delay(100);
  return bmp_.begin(Wire, addr);
}

bool BaroAltura::calibrar(uint32_t calMs, uint16_t n) {
  if (n > MAX_CAL) n = MAX_CAL;
  if (n < 20) n = 20;
  if (log_) log_->println("# Calentamiento: no muevas ni soples el sensor...");
  float p, t;
  uint32_t t0 = millis();
  while (millis() - t0 < calMs) { bmp_.medir(p, t); delay(5); }

  uint16_t k = 0; uint32_t prox = millis(), intentos = 0;
  while (k < n && intentos < (uint32_t)n * 3) {
    intentos++;
    if (bmp_.medir(p, t)) buf_[k++] = p;
    prox += 50; int32_t e = (int32_t)(prox - millis()); if (e > 0) delay(e);
  }
  if (k < n) return false;

  double m = 0; for (uint16_t i = 0; i < k; i++) m += buf_[i]; m /= k;
  double s = 0; for (uint16_t i = 0; i < k; i++) s += (buf_[i] - m) * (buf_[i] - m); s = sqrt(s / k);
  double m2 = 0; uint16_t c = 0;
  for (uint16_t i = 0; i < k; i++) if (fabs(buf_[i] - m) <= 3 * s) { m2 += buf_[i]; c++; }
  m2 /= (c ? c : 1);
  double s2 = 0; for (uint16_t i = 0; i < k; i++) if (fabs(buf_[i] - m) <= 3 * s) s2 += (buf_[i] - m2) * (buf_[i] - m2);
  s2 = sqrt(s2 / (c ? c : 1));
  double a = 0, b = 0;
  for (uint16_t i = 0; i < k / 2; i++) a += buf_[i];
  for (uint16_t i = k / 2; i < k; i++) b += buf_[i];
  a /= (k / 2); b /= (k - k / 2);

  est.iniciar((float)m2, (float)s2);
  float paPorM = (float)m2 * 9.80665f / (287.05f * est.p.tempK);
  sigmaCm_  = est.sigmaM * 100.0f;
  derivaCm_ = (float)((b - a) / paPorM * -100.0);
  tPrevUs_ = micros();
  if (log_) {
    log_->printf("# P0=%.1f Pa | sigma=%.2f Pa = %.1f cm | %.2f Pa/m\n", m2, s2, sigmaCm_, paPorM);
    if (fabsf(derivaCm_) > 8.0f)
      log_->printf("# AVISO: deriva de %.1f cm durante la calibracion. Repite la calibracion.\n", derivaCm_);
  }
  return true;
}

bool BaroAltura::actualizar(bool movImu) {
  float p, t;
  if (!bmp_.medir(p, t)) { fallos_++; return false; }
  p_ = p; t_ = t;
  uint32_t ahora = micros();
  float dt = (ahora - tPrevUs_) * 1e-6f; tPrevUs_ = ahora;
  if (dt < 0.02f) dt = 0.02f;
  if (dt > 0.2f)  dt = 0.2f;
  est.actualizar(p, movImu, dt);
  return true;
}
