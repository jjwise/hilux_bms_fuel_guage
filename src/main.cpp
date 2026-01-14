#include <Arduino.h>
#include <SPI.h>
#include <FS.h>
#include <SPIFFS.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>

#include <fuel_guage.h>
#include <MAX14921.h>

#include "bms_can.h"
#include "bms_metrics.h"
#include "web_ui.h"
#include "wifi_ap.h"

// -------------------- Your existing constants --------------------
const uint8_t IGNITION_PIN = 12; // also tdi
const uint8_t CHARGE_PIN   = 13; // also tck

// TWAI pins (GPIO matrix routable)
static const gpio_num_t CAN_RX = GPIO_NUM_4;
static const gpio_num_t CAN_TX = GPIO_NUM_5;

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
AsyncEventSource events("/events");

const char *ssid = "Ute";
const char *password = NULL;

// -------------------- Setup / Loop --------------------
void setup() {
  Serial.begin(115200);

  SPIFFS.begin();
  SPI.begin(); // sets CS to output and pull high

  // TWAI init
  bms_can_init(CAN_TX, CAN_RX);

  // Fuel gauge PWM setup (from your headers)
  ledcSetup(CHANNEL, FREQ, RESOLUTION);
  ledcAttachPin(GUAGE_PIN, CHANNEL);

  wifi_start_ap(ssid, password);

  if (MDNS.begin("esp32")) {
    Serial.println("MDNS responder started");
  }
  MDNS.addService("http", "tcp", 80);

  web_ui_setup(server, ws, events);
}

void loop() {
  // 1) CAN RX
  bms_service_can_rx();

  // 2) Poll for cell voltages
  bms_service_can_poll();

  // 3) Update gauge
  float battery_percent = bms_battery_percent_from_cells(g_primary_bmsc);
  set_battery_guage(battery_percent);

  // 4) Stream to WS at fixed rate
  static uint32_t lastWsMs = 0;
  uint32_t now = millis();
  if (now - lastWsMs >= 250) {
    lastWsMs = now;
    web_ui_send_data(ws);
  }
}
