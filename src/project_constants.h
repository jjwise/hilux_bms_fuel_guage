#pragma once

#include <Arduino.h>

namespace projectConstants {
namespace app {
static constexpr uint8_t ignitionPin = 12;
static constexpr uint8_t chargePin = 13;
static constexpr gpio_num_t canRxPin = GPIO_NUM_4;
static constexpr gpio_num_t canTxPin = GPIO_NUM_5;
static constexpr uint8_t shuntAdcAddr = 0x4B;
static constexpr float isoGain = 8.2f;
static constexpr float shuntResistanceUohm = 125.0f;
static constexpr uint32_t socUpdateMs = 100;
static constexpr uint32_t wsUpdateMs = 500;
static constexpr float packVoltageAdcFallbackV = 121.5f;
}

namespace nvs {
static constexpr const char *rintNamespace = "bms";
static constexpr const char *rintKey = "rintOhm";
static constexpr float rintSaveThresholdOhm = 0.001f;
static constexpr uint32_t rintSaveIntervalMs = 5UL * 60UL * 1000UL;
}

namespace webUi {
static constexpr size_t jsonDocSize = 8192;
static constexpr uint16_t invalidCellMinMv = 0xFFFF;
static constexpr uint16_t rawCellRoundOffset = 5;
static constexpr uint16_t rawCellToMvDivisor = 10;
static constexpr const char *eventNameBms = "bms";
}

namespace bmsMetrics {
static constexpr float cellLvcV = 3.55f;
static constexpr float cellHvcV = 4.05f;
static constexpr float rawToVoltScale = 0.0001f;
static constexpr float percentScale = 100.0f;
static constexpr uint32_t logIntervalMs = 2000;
}

namespace socDefaults {
static constexpr float capacityAh = 80.0f;
static constexpr float restCurrentA = 10.0f;
static constexpr float restDvDtVs = 0.1f;
static constexpr uint32_t restMinMs = 30000;
static constexpr float rintOhm = 0.032f;
static constexpr float currentSign = 1.0f;
static constexpr float recalAlpha = 0.2f;
static constexpr float initialSocPercent = 50.0f;
}

namespace socModel {
// Temporary Leaf Gen2 OCV->SOC curve.
// TODO: Replace with measured rested OCV data for your modules (temperature-aware if possible).
static constexpr float leafGen2OcvV[] = {
  3.20f, 3.35f, 3.46f, 3.55f, 3.63f, 3.70f, 3.75f, 3.79f, 3.84f, 3.90f, 3.98f, 4.06f, 4.14f
};
static constexpr float leafGen2SocPct[] = {
  0.0f, 5.0f, 10.0f, 18.0f, 28.0f, 38.0f, 48.0f, 58.0f, 68.0f, 78.0f, 88.0f, 95.0f, 100.0f
};
static constexpr size_t leafGen2PointCount = sizeof(leafGen2OcvV) / sizeof(leafGen2OcvV[0]);
}

namespace wifiAp {
static constexpr uint8_t retryLimit = 30;
static constexpr uint32_t retryDelayMs = 100;
}

namespace fuelGauge {
static constexpr float curveA = 86.77f;
static constexpr float curveB = 0.001649f;
static constexpr float curveC = -25.79f;
static constexpr float curveD = -0.02403f;
static constexpr float euler = 2.71828f;
static constexpr float dutyScale = 2.55f;

static constexpr uint8_t gaugePin = 15;
static constexpr uint8_t minPackVoltageV = 110;
static constexpr uint8_t maxPackVoltageV = 123;

static constexpr uint8_t channel = 0;
static constexpr uint8_t resolutionBits = 8;
static constexpr int pwmFreqHz = 5000;
}
}
