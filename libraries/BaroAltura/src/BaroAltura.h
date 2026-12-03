#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "BMP280Min.h"
#include "AlturaEstimador.h"

// Uso tipico:
//   BaroAltura baro;
//   baro.begin();            // SDA 21, SCL 22, 0x76
//   baro.calibrar();         // reposo, ~21 s
//   cada 50 ms: baro.actualizar(); baro.final()
class BaroAltura {
 public:
  EstimadorAltura est;       // acceso a est.p.* para ajustar parametros

  bool begin(int sda = 21, int scl = 22, uint8_t addr = 0x76, uint32_t i2cHz = 400000);
  uint8_t chipId() const { return bmp_.id(); }

  // Calentamiento + n muestras (a 20 Hz) con el sensor quieto. Bloqueante.
  bool calibrar(uint32_t calentamientoMs = 15000, uint16_t n = 120);

  // Una medida nueva (bloquea ~45 ms). movImu: true si el IMU indica movimiento.
  bool actualizar(bool movImu = false);

  float cruda()    const { return est.cruda_relativa(); }  // m, sin filtrar
  float filtrada() const { return est.hFiltrada; }         // m, con signo
  float final()    const { return est.hFinal; }            // m, >= 0 (para la maquina de estados)
  bool  enTierra() const { return est.enTierra; }
  bool  enMovimiento() const { return est.enMovimiento; }
  bool  atipico()  const { return est.atipico; }
  void  reCero()   { est.reCero(); }

  float presionPa() const { return p_; }
  float tempC()     const { return t_; }
  float sigmaCalCm()  const { return sigmaCm_; }  // ruido medido en calibracion
  float derivaCalCm() const { return derivaCm_; } // deriva durante la calibracion (si es > 8 cm, repetir)
  uint32_t fallos() const { return fallos_; }
  void setLog(Print *p) { log_ = p; }

 private:
  static const uint16_t MAX_CAL = 200;
  BMP280Min bmp_; TwoWire *w_ = &Wire; Print *log_ = nullptr;
  float p_ = 0, t_ = 0, sigmaCm_ = 0, derivaCm_ = 0; uint32_t fallos_ = 0, tPrevUs_ = 0;
  float buf_[MAX_CAL];
};
