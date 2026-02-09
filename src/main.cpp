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

// -------------------- Your existing constants --------------------
const uint8_t IGNITION_PIN = 12; // also tdi
const uint8_t CHARGE_PIN   = 13; // also tck

// TWAI pins (GPIO matrix routable)
static const gpio_num_t CAN_RX = GPIO_NUM_4;
static const gpio_num_t CAN_TX = GPIO_NUM_5;

#define SHUNT_ADC_ADDR 0x4B
const float ISO_GAIN = 8.2f;
const float SHUNT_RESISTANCE_UOHM = 125.0f; // micro-ohms
Adafruit_ADS1115 shuntAdc;

AsyncWebServer webServer(80);
AsyncWebSocket webSocket("/ws");
AsyncEventSource sseEvents("/events");

const char *WIFI_SSID = "Ute";
const char *WIFI_PASSWORD = NULL;

static const uint32_t SOC_UPDATE_MS = 100;

static SocEstimatorConfig gSocConfig = {
  64.0f,  // capacity (Ah) 0.8 * 0.64 * 128 Ah
  10.0f,   // restCurrentA (A)
  0.05f,  // restDvDtVs (V/s)
  30000,  // restMinMs (ms)
  0.032f, // rintOhm 
  1.0f,   // currentSign (+1: positive current = discharge)
  0.2f,   // recalAlpha (0..1)
  50.0f   // initialSocPercent
};

static SocEstimatorState gSocState = {};

static Preferences rintPrefs;
static const char *rintPrefsNamespace = "bms";
static const char *rintPrefsKey = "rintOhm";
static const float rintSaveThreshold = 0.001f;
static const uint32_t rintSaveIntervalMs = 5UL * 60UL * 1000UL;
static float lastSavedRint = NAN;
static uint32_t lastRintSaveMs = 0;

static float loadRintFromNvs(float defaultRint) {
  rintPrefs.begin(rintPrefsNamespace, true);
  float rint = rintPrefs.getFloat(rintPrefsKey, defaultRint);
  rintPrefs.end();
  return rint;
}

static void saveRintToNvs(float rint) {
  rintPrefs.begin(rintPrefsNamespace, false);
  rintPrefs.putFloat(rintPrefsKey, rint);
  rintPrefs.end();
}

static void maybeSaveRint(float rint, uint32_t nowMs) {
  if (!isfinite(rint)) return;
  bool firstSave = isnan(lastSavedRint);
  bool bigChange = !firstSave && fabsf(rint - lastSavedRint) >= rintSaveThreshold;
  bool timeElapsed = (nowMs - lastRintSaveMs) >= rintSaveIntervalMs;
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
    float currentA = (to_voltage(adcValue) / (SHUNT_RESISTANCE_UOHM * 1e-6f)) / ISO_GAIN; // some maths

    return currentA;
}

// -------------------- Setup / Loop --------------------
void setup() {
  Serial.begin(115200);

  SPIFFS.begin();
  SPI.begin(); // sets CS to output and pull high

  shuntAdc.begin(SHUNT_ADC_ADDR);
  shuntAdc.setGain(GAIN_ONE);

  // TWAI init
  bms_can_init(CAN_TX, CAN_RX);

  // Fuel gauge PWM setup (from your headers)
  ledcSetup(CHANNEL, FREQ, RESOLUTION);
  ledcAttachPin(GUAGE_PIN, CHANNEL);

  wifi_start_ap(WIFI_SSID, WIFI_PASSWORD);

  gSocConfig.rintOhm = loadRintFromNvs(gSocConfig.rintOhm);
  lastSavedRint = gSocConfig.rintOhm;
  lastRintSaveMs = millis();

  if (MDNS.begin("esp32")) {
    Serial.println("MDNS responder started");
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
  uint32_t nowMs = millis();
  if (nowMs - lastSocUpdateMs >= SOC_UPDATE_MS) {
    lastSocUpdateMs = nowMs;
    lastCurrentA = measure_current();
    lastPackVoltageV = bms_pack_voltage_from_cells(gPrimaryBmsc);
    float ocvSocPercent = bms_battery_percent_from_cells(gPrimaryBmsc);
    lastSocPercent = soc_estimator_update(
      gSocState, gSocConfig, nowMs, lastPackVoltageV, lastCurrentA, ocvSocPercent
    );
    set_battery_guage(lastSocPercent);
    maybeSaveRint(gSocConfig.rintOhm, nowMs);

    DBG_LOG_EVERY_MS(socDebug, 2000,
      "SOC=%.1f%% OCV=%.1f%% I=%.2fA Vpack=%.2fV\n",
      lastSocPercent, ocvSocPercent, lastCurrentA, lastPackVoltageV
    );
  }

  // 4) Stream to WS at fixed rate
  static uint32_t lastWsUpdateMs = 0;
  if (nowMs - lastWsUpdateMs >= 500) {
    lastWsUpdateMs = nowMs;
    float motorPowerW = lastCurrentA * lastPackVoltageV;

    web_ui_send_data(webSocket, sseEvents, lastCurrentA, motorPowerW, lastSocPercent);
  }

  webSocket.cleanupClients();
  delay(1);
}
