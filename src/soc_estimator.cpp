#include "soc_estimator.h"

#include <math.h>

#include "debug_log.h"

static float clamp_percent(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 100.0f) return 100.0f;
  return x;
}

static float clamp_unit(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 1.0f) return 1.0f;
  return x;
}

static float apply_voltage_correction(float voltageV, float currentA, const SocEstimatorConfig &cfg) {
  return voltageV + (currentA * cfg.rintOhm);
}

static void update_rint_estimate(SocEstimatorState &st, SocEstimatorConfig &cfg,
                                 uint32_t nowMs, uint32_t deltaTimeMs,
                                 float packVoltageV, float currentA) {
  if (!st.rintFilterInitialized) {
    st.rintFilterInitialized = true;
    st.filteredVoltageV = packVoltageV;
    st.filteredCurrentA = currentA;
    st.lastFilteredVoltageV = packVoltageV;
    return;
  }

  st.filteredVoltageV += socEstimatorConstants::kRintFilterAlpha * (packVoltageV - st.filteredVoltageV);
  st.filteredCurrentA += socEstimatorConstants::kRintFilterAlpha * (currentA - st.filteredCurrentA);

  float deltaTimeS = deltaTimeMs / 1000.0f;
  if (deltaTimeS <= 0.0f) {
    st.lastFilteredVoltageV = st.filteredVoltageV;
    return;
  }

  float deltaVoltageV = st.filteredVoltageV - st.lastFilteredVoltageV;
  float deltaVoltagePerSecond = deltaVoltageV / deltaTimeS;
  bool isRestNow = fabsf(st.filteredCurrentA) <= cfg.restCurrentA &&
                   fabsf(deltaVoltagePerSecond) <= cfg.restDvDtVs;

  if (isRestNow) {
    st.rintRestAccumMs += deltaTimeMs;
  } else {
    st.rintRestAccumMs = 0;
  }

  if (st.rintRestAccumMs >= cfg.restMinMs) {
    st.restSnapshotValid = true;
    st.restSnapshotVoltageV = st.filteredVoltageV;
    st.restSnapshotCurrentA = st.filteredCurrentA;
    st.restSnapshotMs = nowMs;
    st.loadSamplePending = false;
  }

  if (st.restSnapshotValid) {
    uint32_t restAgeMs = nowMs - st.restSnapshotMs;
    float deltaCurrentFromRestA = st.filteredCurrentA - st.restSnapshotCurrentA;

    if (!st.loadSamplePending &&
        restAgeMs <= socEstimatorConstants::kRintMaxRestAgeMs &&
        fabsf(deltaCurrentFromRestA) >= socEstimatorConstants::kRintMinDeltaCurrentA) {
      st.loadSamplePending = true;
      st.loadDetectMs = nowMs;
    }

    if (st.loadSamplePending) {
      if (restAgeMs > socEstimatorConstants::kRintMaxRestAgeMs) {
        st.loadSamplePending = false;
        st.restSnapshotValid = false;
      } else if ((nowMs - st.loadDetectMs) >= socEstimatorConstants::kRintLoadSettleMs) {
        float settledDeltaCurrentA = st.filteredCurrentA - st.restSnapshotCurrentA;
        float settledDeltaVoltageV = st.restSnapshotVoltageV - st.filteredVoltageV;
        if (fabsf(settledDeltaCurrentA) >= socEstimatorConstants::kRintMinDeltaCurrentA &&
            fabsf(settledDeltaVoltageV) >= socEstimatorConstants::kRintMinDeltaVoltageV) {
          float rintCandidateOhm = settledDeltaVoltageV / settledDeltaCurrentA;
          if (isfinite(rintCandidateOhm) &&
              rintCandidateOhm >= socEstimatorConstants::kRintMinOhm &&
              rintCandidateOhm <= socEstimatorConstants::kRintMaxOhm) {
            float alpha = clamp_unit(socEstimatorConstants::kRintUpdateAlpha);
            cfg.rintOhm += alpha * (rintCandidateOhm - cfg.rintOhm);
            DBG_PRINTF("Rint update: cand=%.5f ohm, new=%.5f ohm\n",
                       rintCandidateOhm, cfg.rintOhm);
          }
        }
        st.loadSamplePending = false;
        st.restSnapshotValid = false;
      }
    }
  }

  st.lastFilteredVoltageV = st.filteredVoltageV;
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
  st.rintFilterInitialized = false;
  st.filteredVoltageV = packVoltageV;
  st.filteredCurrentA = 0.0f;
  st.lastFilteredVoltageV = packVoltageV;
  st.rintRestAccumMs = 0;
  st.restSnapshotValid = false;
  st.restSnapshotVoltageV = packVoltageV;
  st.restSnapshotCurrentA = 0.0f;
  st.restSnapshotMs = nowMs;
  st.loadSamplePending = false;
  st.loadDetectMs = nowMs;
}

float soc_estimator_update(SocEstimatorState &st, SocEstimatorConfig &cfg,
                           uint32_t nowMs, float packVoltageV,
                           float currentA, float ocvSocPercent) {
  if (!st.initialized) {
    soc_estimator_init(st, cfg, ocvSocPercent, nowMs, packVoltageV);
    return st.socPercent;
  }

  uint32_t deltaTimeMs = nowMs - st.lastMs;
  if (deltaTimeMs == 0) return st.socPercent;
  float deltaTimeS = deltaTimeMs / 1000.0f;

  update_rint_estimate(st, cfg, nowMs, deltaTimeMs, packVoltageV, currentA);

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
