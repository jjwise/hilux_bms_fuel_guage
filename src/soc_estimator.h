#pragma once

#include <Arduino.h>

struct SocEstimatorConfig {
  float capacityAh;         // Nominal capacity (Ah)
  float restCurrentA;       // Rest detection threshold (A)
  float restDvDtVs;         // Rest detection threshold (V/s)
  uint32_t restMinMs;       // Minimum rest time before OCV recal (ms)
  float rintOhm;            // Optional V + I*Rint correction (set 0 for now)
  float currentSign;        // +1: positive current means discharge
  float recalAlpha;         // 0..1 blend toward OCV when resting
  float initialSocPercent;  // Fallback SOC if no OCV yet
};

struct SocEstimatorState {
  bool initialized;
  float socPercent;
  uint32_t lastMs;
  float lastV;
  uint32_t restAccumMs;
};

void soc_estimator_init(SocEstimatorState &st, const SocEstimatorConfig &cfg,
                        float ocvSocPercent, uint32_t nowMs, float packVoltageV);

float soc_estimator_update(SocEstimatorState &st, const SocEstimatorConfig &cfg,
                           uint32_t nowMs, float packVoltageV,
                           float currentA, float ocvSocPercent);
