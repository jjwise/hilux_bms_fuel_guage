#include "web_ui.h"

#include <Arduino.h>
#include <SPIFFS.h>
#include <ArduinoJson.h>

#include "bms_can.h"
#include "bms_metrics.h"

// -------------------- WebSocket event handler --------------------
static void webSocketEvent(AsyncWebSocket *serverPtr, AsyncWebSocketClient *client,
                           AwsEventType type, void *arg, uint8_t *payload, size_t len) {
  switch(type) {
    case WS_EVT_DISCONNECT:
      Serial.printf("[%u] Disconnected\n", client->id());
      break;
    case WS_EVT_CONNECT:
      Serial.printf("[%u] Connected\n", client->id());
      client->ping();
      break;
    case WS_EVT_ERROR:
      Serial.printf("ws[%s][%u] error(%u): %s\n",
                    serverPtr->url(), client->id(),
                    *((uint16_t*)arg), (char*)payload);
      break;
    case WS_EVT_PONG:
      Serial.printf("ws[%s][%u] pong[%u]\n", serverPtr->url(), client->id(), (unsigned)len);
      break;
    case WS_EVT_DATA:
      // Implement commands here if you want (enable/disable polling, etc.)
      Serial.println("WS data received");
      break;
  }
}

// -------------------- WebSocket sending --------------------
void web_ui_send_data(AsyncWebSocket& ws) {
  DynamicJsonDocument doc(8192);
  JsonObject root = doc.to<JsonObject>();

  root["ts_ms"] = millis();

  // SOC% and pack voltage
  float soc = bms_battery_percent_from_cells(g_primary_bmsc);
  root["soc_percent"] = soc;

  // If you have ADC pack voltage, put it here
  float pack_v_adc = 120.0f;
  root["pack_v_adc"] = pack_v_adc;

  float pack_v_cells = bms_pack_voltage_from_cells(g_primary_bmsc);
  root["pack_v_cells"] = pack_v_cells;

  // Cells: exactly 30 values (12+12+6) for the primary BMSC
  JsonArray cells = root.createNestedArray("cells_mV");
  for (uint8_t l = 0; l < bms_pack_ltc_count(); l++) {
    uint8_t cN = cells_in_ltc(l);
    for (uint8_t c = 0; c < cN; c++) {
      if (g_bms.cell_valid[g_primary_bmsc][l][c]) {
        uint16_t mV = (g_bms.cell_raw[g_primary_bmsc][l][c] + 5) / 10; // 0.1mV -> mV
        cells.add(mV);
      } else {
        cells.add(nullptr);
      }
    }
  }

  // min/max cell stats for UI
  uint16_t min_mV = 65535, max_mV = 0;
  for (uint8_t l = 0; l < bms_pack_ltc_count(); l++) {
    uint8_t cN = cells_in_ltc(l);
    for (uint8_t c = 0; c < cN; c++) {
      if (!g_bms.cell_valid[g_primary_bmsc][l][c]) continue;
      uint16_t mV = (g_bms.cell_raw[g_primary_bmsc][l][c] + 5) / 10;
      if (mV < min_mV) min_mV = mV;
      if (mV > max_mV) max_mV = mV;
    }
  }
  if (max_mV > 0 && min_mV < 65535) {
    root["cell_min_mV"] = min_mV;
    root["cell_max_mV"] = max_mV;
    root["cell_delta_mV"] = (uint16_t)(max_mV - min_mV);
  }

  String out;
  serializeJson(doc, out);
  ws.textAll(out);
}

void web_ui_setup(AsyncWebServer& server, AsyncWebSocket& ws, AsyncEventSource& events) {
  ws.onEvent(webSocketEvent);
  server.addHandler(&ws);
  server.addHandler(&events);

  server.serveStatic("/", SPIFFS, "/").setDefaultFile("bms_data.html");

  server.on("/styleSheet.css", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(SPIFFS, "/styleSheet.css", "text/css");
  });

  server.on("/jquery-1.11.3.min.js", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(SPIFFS, "/jquery-1.11.3.min.js", "text/javascript");
  });

  server.on("/jquery.mobile-1.4.5.min.js", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(SPIFFS, "/jquery.mobile-1.4.5.min.js", "text/javascript");
  });

  server.onNotFound([](AsyncWebServerRequest *request){
    request->send(404);
  });

  server.begin();
}
