#pragma once

#include <Arduino.h>

namespace socEstimatorConstants {
static constexpr float kRintFilterAlpha = 0.15f;
static constexpr float kRintMinDeltaCurrentA = 8.0f;
static constexpr float kRintMinDeltaVoltageV = 0.08f;
static constexpr float kRintMinOhm = 0.002f;
static constexpr float kRintMaxOhm = 0.120f;
static constexpr float kRintUpdateAlpha = 0.10f;
static constexpr uint32_t kRintLoadSettleMs = 500;
static constexpr uint32_t kRintMaxRestAgeMs = 120000;
}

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
  bool ocvBootstrapApplied;
  float socPercent;
  float lastVoltageSocPercent;
  float userDisplaySocPercent;
  uint32_t lastMs;
  float lastV;
  uint32_t restAccumMs;
  bool rintFilterInitialized;
  float filteredVoltageV;
  float filteredCurrentA;
  float lastFilteredVoltageV;
  uint32_t rintRestAccumMs;
  bool restSnapshotValid;
  float restSnapshotVoltageV;
  float restSnapshotCurrentA;
  uint32_t restSnapshotMs;
  bool loadSamplePending;
  uint32_t loadDetectMs;
};

void soc_estimator_init(SocEstimatorState &st, const SocEstimatorConfig &cfg,
                        uint32_t nowMs, float packVoltageV, float currentA, uint8_t cellCount);

float soc_estimator_update(SocEstimatorState &st, SocEstimatorConfig &cfg,
                           uint32_t nowMs, float packVoltageV,
                           float currentA, uint8_t cellCount);
