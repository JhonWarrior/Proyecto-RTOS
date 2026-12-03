#pragma once
// ======================================================================
//  ESTIMADOR DE ALTURA BAROMÉTRICA (sin dependencias de Arduino)
//  Hampel (solo atípicos) -> Kalman escalar de Q conmutada
//  (reposo/movimiento por IMU + detector CUSUM) -> suelo adaptativo
//  -> salida >= 0 con cerrojo cerca de cero.
//  Todas las alturas en metros.
// ======================================================================
#include <stdint.h>
#include <math.h>

struct ParamsAltura {
  // Física
  float tempK          = 293.15f; // temperatura media del aire [K] (Pa -> m)
  // Ruido de medida (sigma se mide en la calibración y se limita a este rango)
  float sigmaMin       = 0.03f;   // [m]
  float sigmaMax       = 0.20f;   // [m]
  // Hampel
  uint8_t hampelN      = 5;       // ventana impar (3..9)
  float   hampelK      = 3.0f;    // umbral en "sigmas" (piso = sigma de calibración)
  // Kalman: cuánto puede cambiar la altura REAL entre dos muestras (desv. típica)
  float qReposoM       = 0.003f;  // [m/muestra]  reposo  -> filtrado fuerte
  float qMovM          = 0.060f;  // [m/muestra]  movimiento -> filtrado rápido
  float holdMovS       = 0.50f;   // [s] se mantiene "movimiento" tras el último indicio
  // Detector de cambio real por barómetro (CUSUM sobre la innovación normalizada)
  bool  usarCusum      = true;
  float cusumRef       = 0.5f;    // k  (en sigmas)
  float cusumUmbral    = 6.0f;    // h  (en sigmas acumuladas)
  // Suelo (recalibración automática)
  bool  permitirReCero = true;    // la máquina de estados puede ponerlo en false en vuelo
  float tRestoTierraS  = 1.5f;    // reposo continuo requerido [s]
  float bandaTierraIn  = 0.08f;   // |h| < banda para considerarse "en tierra" [m]
  float bandaTierraOut = 0.12f;   // histéresis de salida [m]
  float betaCero       = 0.002f;  // ganancia por muestra del re-cero (tau ~ 25 s a 20 Hz)
  // Salida >= 0 con cerrojo en cero (0 y 0 => solo max(0,h))
  float cerrojoOn      = 0.03f;   // por debajo de esto se fija en 0 [m]
  float cerrojoOff     = 0.06f;   // por encima de esto se libera [m]
};

class EstimadorAltura {
 public:
  ParamsAltura p;

  // ---- Salidas ----
  float zCruda     = 0;   // altura instantánea respecto a la presión de referencia
  float hFiltrada  = 0;   // altura filtrada CON signo, respecto al suelo estimado
  float hFinal     = 0;   // altura >= 0 -> ESTA es la que usa la máquina de estados
  bool  atipico    = false, enMovimiento = false, enTierra = false;
  float sigmaM     = 0.1f;  // sigma de medida en uso [m]

  void iniciar(float presionRefPa, float sigmaPresionPa) {
    pref_ = presionRefPa;
    kh_   = 287.05f * p.tempK / 9.80665f;           // R*T/g  [m]
    float s = kh_ * sigmaPresionPa / pref_;          // Pa -> m
    sigmaM = s < p.sigmaMin ? p.sigmaMin : (s > p.sigmaMax ? p.sigmaMax : s);
    r_ = sigmaM * sigmaM;
    x_ = 0; pk_ = r_; gOff_ = 0;
    nH_ = 0; iH_ = 0; sPos_ = sNeg_ = 0; tMov_ = 0; tReposo_ = 0;
    enTierra = false; enMovimiento = false; cerrojo_ = true;
    hFiltrada = hFinal = 0;
  }

  // presionPa: Pa ; movImu: true si el IMU indica movimiento ; dt: segundos
  void actualizar(float presionPa, bool movImu, float dt) {
    // 0) Pa -> metros respecto a la referencia (log: exacto para cualquier tamaño)
    zCruda = kh_ * logf(pref_ / presionPa);

    // 1) Hampel: solo sustituye picos aislados por la mediana
    buf_[iH_] = zCruda; iH_ = (iH_ + 1) % p.hampelN; if (nH_ < p.hampelN) nH_++;
    float zl = zCruda; atipico = false;
    if (nH_ == p.hampelN) {
      float med = mediana_(buf_, p.hampelN);
      float dev[9];
      for (uint8_t i = 0; i < p.hampelN; i++) dev[i] = fabsf(buf_[i] - med);
      float sig = 1.4826f * mediana_(dev, p.hampelN);
      if (sig < sigmaM) sig = sigmaM;                // piso: evita falsos atípicos
      if (fabsf(zCruda - med) > p.hampelK * sig) { zl = med; atipico = true; }
    }

    // 2) Detector de cambio real por barómetro (CUSUM bilateral)
    bool cusum = false;
    if (p.usarCusum) {
      float e = (zl - x_) / sigmaM;
      sPos_ = fmaxf(0.f, sPos_ + e - p.cusumRef);
      sNeg_ = fmaxf(0.f, sNeg_ - e - p.cusumRef);
      if (sPos_ > p.cusumUmbral || sNeg_ > p.cusumUmbral) { cusum = true; sPos_ = sNeg_ = 0; }
    }

    // 3) Modo reposo / movimiento
    if (movImu || cusum) tMov_ = p.holdMovS; else if (tMov_ > 0) tMov_ -= dt;
    enMovimiento = (tMov_ > 0);
    if (enMovimiento) tReposo_ = 0; else tReposo_ += dt;

    // 4) Kalman escalar (modelo: paseo aleatorio) con Q conmutada
    float q = enMovimiento ? p.qMovM : p.qReposoM;
    pk_ += q * q;
    float K = pk_ / (pk_ + r_);
    x_  += K * (zl - x_);
    pk_ *= (1.f - K);

    // 5) Suelo: solo con reposo prolongado y altura cercana a cero
    float h = x_ - gOff_;
    float banda = enTierra ? p.bandaTierraOut : p.bandaTierraIn;
    enTierra = (tReposo_ >= p.tRestoTierraS) && (fabsf(h) < banda);
    if (enTierra && p.permitirReCero) gOff_ += p.betaCero * (x_ - gOff_);

    // 6) Salida: el estado interno NO se recorta; solo la salida
    hFiltrada = x_ - gOff_;
    if (p.cerrojoOff <= 0) {
      hFinal = hFiltrada > 0 ? hFiltrada : 0;
    } else {
      if (cerrojo_) { if (hFiltrada > p.cerrojoOff) cerrojo_ = false; }
      else          { if (hFiltrada < p.cerrojoOn)  cerrojo_ = true;  }
      hFinal = cerrojo_ ? 0.f : hFiltrada;
    }
  }

  void reCero()               { gOff_ = x_; }                 // "esto es el suelo"
  float cruda_relativa() const { return zCruda - gOff_; }      // para graficar

 private:
  float pref_ = 101325, kh_ = 8580, r_ = 0.01f, x_ = 0, pk_ = 0.01f, gOff_ = 0;
  float buf_[9] = {0}; uint8_t nH_ = 0, iH_ = 0;
  float sPos_ = 0, sNeg_ = 0, tMov_ = 0, tReposo_ = 0;
  bool cerrojo_ = true;

  static float mediana_(const float* a, uint8_t n) {
    float t[9];
    for (uint8_t i = 0; i < n; i++) t[i] = a[i];
    for (uint8_t i = 1; i < n; i++) { float v = t[i]; int8_t j = i - 1;
      while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; } t[j + 1] = v; }
    return t[n / 2];
  }
};
