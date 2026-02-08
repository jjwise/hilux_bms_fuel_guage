#include "soc_estimator.h"

#include <math.h>

#include "debug_log.h"

static float clamp_percent(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 100.0f) return 100.0f;
  return x;
}

static float apply_voltage_correction(float voltageV, float currentA, const SocEstimatorConfig &cfg) {
  // Placeholder for later V + I*Rint correction.
  return voltageV + (currentA * cfg.rintOhm);
}

void soc_estimator_init(SocEstimatorState &st, const SocEstimatorConfig &cfg,
                        float ocvSocPercent, uint32_t nowMs, float packVoltageV) {
  st.initialized = true;
  if (ocvSocPercent >= 0.0f) {
    st.socPercent = clamp_percent(ocvSocPercent);
  } else {
    st.socPercent = clamp_percent(cfg.initialSocPercent);
  }
  st.lastMs = nowMs;
  st.lastV = packVoltageV;
  st.restAccumMs = 0;
}

float soc_estimator_update(SocEstimatorState &st, const SocEstimatorConfig &cfg,
                           uint32_t nowMs, float packVoltageV,
                           float currentA, float ocvSocPercent) {
  if (!st.initialized) {
    soc_estimator_init(st, cfg, ocvSocPercent, nowMs, packVoltageV);
    return st.socPercent;
  }

  uint32_t deltaTimeMs = nowMs - st.lastMs;
  if (deltaTimeMs == 0) return st.socPercent;
  float deltaTimeS = deltaTimeMs / 1000.0f;

  float correctedVoltageV = apply_voltage_correction(packVoltageV, currentA, cfg);

  // Coulomb counting
  if (cfg.capacityAh > 0.0f) {
    float signedCurrentA = currentA * cfg.currentSign;
    float deltaAh = signedCurrentA * deltaTimeS / 3600.0f;
    float deltaPercent = (deltaAh / cfg.capacityAh) * 100.0f;
    st.socPercent = clamp_percent(st.socPercent - deltaPercent);
  }

  // Rest detection for OCV recalibration
  float deltaVoltageV = correctedVoltageV - st.lastV;
  float deltaVoltagePerSecond = deltaVoltageV / deltaTimeS;
  bool wasRestReady = (st.restAccumMs >= cfg.restMinMs);
  if (fabsf(currentA) <= cfg.restCurrentA && fabsf(deltaVoltagePerSecond) <= cfg.restDvDtVs) {
    st.restAccumMs += deltaTimeMs;
  } else {
    st.restAccumMs = 0;
  }

  if (st.restAccumMs >= cfg.restMinMs && ocvSocPercent >= 0.0f) {
    float recalibrationAlpha = cfg.recalAlpha;
    if (recalibrationAlpha < 0.0f) recalibrationAlpha = 0.0f;
    if (recalibrationAlpha > 1.0f) recalibrationAlpha = 1.0f;
    st.socPercent = clamp_percent((st.socPercent * (1.0f - recalibrationAlpha)) + (ocvSocPercent * recalibrationAlpha));
    if (!wasRestReady) {
      DBG_PRINTF("SOC recal: est=%.1f%% ocv=%.1f%% alpha=%.2f restMs=%lu\n",
                 st.socPercent, ocvSocPercent, recalibrationAlpha, (unsigned long)st.restAccumMs);
    }
  }

  st.lastMs = nowMs;
  st.lastV = correctedVoltageV;
  return st.socPercent;
}
