#include <Arduino.h>
#include <SPI.h>
#include <FS.h>
#include <SPIFFS.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <math.h>

#include <fuel_guage.h>
#include <MAX14921.h>
#include <Adafruit_ADS1X15.h>

#include "bms_can.h"
#include "bms_metrics.h"
#include "soc_estimator.h"
#include "web_ui.h"
#include "wifi_ap.h"
#include "debug_log.h"
#include "project_constants.h"

Adafruit_ADS1115 shuntAdc;

AsyncWebServer webServer(80);
AsyncWebSocket webSocket("/ws");
AsyncEventSource sseEvents("/events");

const char *WIFI_SSID = "Ute";
const char *WIFI_PASSWORD = NULL;

static SocEstimatorConfig gSocConfig = {
  projectConstants::socDefaults::capacityAh,
  projectConstants::socDefaults::restCurrentA,
  projectConstants::socDefaults::restDvDtVs,
  projectConstants::socDefaults::restMinMs,
  projectConstants::socDefaults::rintOhm,
  projectConstants::socDefaults::currentSign,
  projectConstants::socDefaults::recalAlpha,
  projectConstants::socDefaults::initialSocPercent
};

static SocEstimatorState gSocState = {};

static Preferences rintPrefs;
static float lastSavedRint = NAN;
static uint32_t lastRintSaveMs = 0;

static uint8_t pack_cell_count() {
  uint8_t totalCells = 0;
  for (uint8_t ltcIndex = 0; ltcIndex < bms_pack_ltc_count(); ltcIndex++) {
    totalCells += cells_in_ltc(ltcIndex);
  }
  return totalCells;
}

static float loadRintFromNvs(float defaultRint) {
  rintPrefs.begin(projectConstants::nvs::rintNamespace, true);
  float rint = rintPrefs.getFloat(projectConstants::nvs::rintKey, defaultRint);
  rintPrefs.end();
  return rint;
}

static void saveRintToNvs(float rint) {
  rintPrefs.begin(projectConstants::nvs::rintNamespace, false);
  rintPrefs.putFloat(projectConstants::nvs::rintKey, rint);
  rintPrefs.end();
}

static void maybeSaveRint(float rint, uint32_t nowMs) {
  if (!isfinite(rint)) return;
  bool firstSave = isnan(lastSavedRint);
  bool bigChange = !firstSave && fabsf(rint - lastSavedRint) >= projectConstants::nvs::rintSaveThresholdOhm;
  bool timeElapsed = (nowMs - lastRintSaveMs) >= projectConstants::nvs::rintSaveIntervalMs;
  if (firstSave || bigChange || timeElapsed) {
    saveRintToNvs(rint);
    lastSavedRint = rint;
    lastRintSaveMs = nowMs;
  }
}

static float to_voltage(int16_t adcValue) {
    return shuntAdc.computeVolts(adcValue);
}

float measure_current() {
    //read adc voltage at current sense pin, convert to current
    //use instance of adc associated with corect address
    int16_t adcValue = shuntAdc.readADC_Differential_2_3();
    float currentA = (to_voltage(adcValue) / (projectConstants::app::shuntResistanceUohm * 1e-6f)) / projectConstants::app::isoGain; // some maths

    return currentA;
}

// -------------------- Setup / Loop --------------------
void setup() {
  Serial.begin(115200);

  SPIFFS.begin();
  SPI.begin(); // sets CS to output and pull high

  shuntAdc.begin(projectConstants::app::shuntAdcAddr);
  shuntAdc.setGain(GAIN_ONE);

  // TWAI init
  bms_can_init(projectConstants::app::canTxPin, projectConstants::app::canRxPin);

  // Fuel gauge PWM setup (from your headers)
  ledcSetup(projectConstants::fuelGauge::channel, projectConstants::fuelGauge::pwmFreqHz, projectConstants::fuelGauge::resolutionBits);
  ledcAttachPin(projectConstants::fuelGauge::gaugePin, projectConstants::fuelGauge::channel);

  wifi_start_ap(WIFI_SSID, WIFI_PASSWORD);

  gSocConfig.rintOhm = loadRintFromNvs(gSocConfig.rintOhm);
  lastSavedRint = gSocConfig.rintOhm;
  lastRintSaveMs = millis();

  if (MDNS.begin("esp32")) {
    DBG_PRINTLN("MDNS responder started");
  }
  MDNS.addService("http", "tcp", 80);

  web_ui_setup(webServer, webSocket, sseEvents);
}

void loop() {
  // 1) CAN RX
  bms_service_can_rx();

  // 2) Poll for cell voltages
  bms_service_can_poll();

  // 3) SOC estimator update + gauge
  static uint32_t lastSocUpdateMs = 0;
  static float lastCurrentA = 0.0f;
  static float lastPackVoltageV = 0.0f;
  static float lastSocPercent = 0.0f;
  static float lastVoltageSocPercent = -1.0f;
  static float lastDisplaySocPercent = 0.0f;
  uint32_t nowMs = millis();
  if (nowMs - lastSocUpdateMs >= projectConstants::app::socUpdateMs) {
    lastSocUpdateMs = nowMs;
    lastCurrentA = measure_current();
    uint8_t totalCellCount = pack_cell_count();
    lastPackVoltageV = bms_pack_voltage_from_cells(gPrimaryBmsc);
    lastSocPercent = soc_estimator_update(
      gSocState, gSocConfig, nowMs, lastPackVoltageV, lastCurrentA, totalCellCount
    );
    lastVoltageSocPercent = gSocState.lastVoltageSocPercent;
    lastDisplaySocPercent = isfinite(gSocState.userDisplaySocPercent)
      ? gSocState.userDisplaySocPercent
      : lastSocPercent;
    set_battery_guage(lastDisplaySocPercent);
    maybeSaveRint(gSocConfig.rintOhm, nowMs);

    DBG_LOG_EVERY_MS(socDebug, 2000,
      "SOC=%.1f%% VSOC=%.1f%% UI=%.1f%% I=%.2fA Vpack=%.2fV\n",
      lastSocPercent, lastVoltageSocPercent, lastDisplaySocPercent, lastCurrentA, lastPackVoltageV
    );
  }

  // 4) Stream to WS at fixed rate
  static uint32_t lastWsUpdateMs = 0;
  if (nowMs - lastWsUpdateMs >= projectConstants::app::wsUpdateMs) {
    lastWsUpdateMs = nowMs;
    float motorPowerW = lastCurrentA * lastPackVoltageV;

    web_ui_send_data(
      webSocket,
      sseEvents,
      lastPackVoltageV,
      projectConstants::app::packVoltageAdcFallbackV,
      lastCurrentA,
      motorPowerW,
      lastDisplaySocPercent,
      lastSocPercent,
      lastVoltageSocPercent,
      gSocConfig.rintOhm,
      lastSavedRint
    );
  }

  webSocket.cleanupClients();
  delay(1);
}
