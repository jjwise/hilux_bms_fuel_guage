#include "web_ui.h"

#include <Arduino.h>
#include <SPIFFS.h>
#include <ArduinoJson.h>

#include "bms_can.h"
#include "bms_metrics.h"

// -------------------- WebSocket event handler --------------------
static void webSocketEvent(AsyncWebSocket *serverPtr, AsyncWebSocketClient *client,
                           AwsEventType type, void *eventArg, uint8_t *payload, size_t payloadLen) {
  switch(type) {
    case WS_EVT_DISCONNECT:
      Serial.printf("[%u] Disconnected\n", client->id());
      break;
    case WS_EVT_CONNECT:
      Serial.printf("[%u] Connected\n", client->id());
      client->ping();
      break;
    case WS_EVT_ERROR:
      Serial.printf("ws[%s][%u] error(%u) len=%u\n",
                    serverPtr->url(), client->id(),
                    *((uint16_t*)eventArg), (unsigned)payloadLen);
      if (payload && payloadLen > 0) {
        Serial.print("ws error payload (hex): ");
        for (size_t byteIndex = 0; byteIndex < payloadLen; byteIndex++) {
          Serial.printf("%02X", payload[byteIndex]);
          if (byteIndex + 1 < payloadLen) Serial.print(' ');
        }
        Serial.println();
      }
      break;
    case WS_EVT_PONG:
      Serial.printf("ws[%s][%u] pong[%u]\n", serverPtr->url(), client->id(), (unsigned)payloadLen);
      break;
    case WS_EVT_DATA:
      // Implement commands here if you want (enable/disable polling, etc.)
      // Serial.println("WS data received");
      break;
  }
}

// -------------------- WebSocket sending --------------------
void web_ui_send_data(AsyncWebSocket& webSocket, AsyncEventSource& sseEvents,
                      float motorCurrentA, float motorPowerW, float socPercent) {
  const bool hasWsClients = webSocket.count() > 0;
  const bool hasSseClients = sseEvents.count() > 0;
  if (!hasWsClients && !hasSseClients) {
    return;
  }

  DynamicJsonDocument jsonDoc(8192);
  JsonObject rootObj = jsonDoc.to<JsonObject>();

  rootObj["ts_ms"] = millis();

  // SOC% and pack voltage
  rootObj["soc_percent"] = socPercent;

  // If you have ADC pack voltage, put it here
  float packVoltageAdc = 120.0f;
  rootObj["pack_v_adc"] = packVoltageAdc;

  float packVoltageCells = bms_pack_voltage_from_cells(gPrimaryBmsc);
  rootObj["pack_v_cells"] = packVoltageCells;

  rootObj["motor_current_a"] = motorCurrentA;
  rootObj["motor_power_w"] = motorPowerW;

  // Cells: exactly 30 values (12+12+6) for the primary BMSC
  JsonArray cellMvArray = rootObj.createNestedArray("cells_mV");
  for (uint8_t ltcIndex = 0; ltcIndex < bms_pack_ltc_count(); ltcIndex++) {
    uint8_t cellCountInLtc = cells_in_ltc(ltcIndex);
    for (uint8_t cellIndex = 0; cellIndex < cellCountInLtc; cellIndex++) {
      if (gBms.cellValid[gPrimaryBmsc][ltcIndex][cellIndex]) {
        uint16_t cellMv = (gBms.cellRaw[gPrimaryBmsc][ltcIndex][cellIndex] + 5) / 10; // 0.1mV -> mV
        cellMvArray.add(cellMv);
      } else {
        cellMvArray.add(nullptr);
      }
    }
  }

  // min/max cell stats for UI
  uint16_t minCellMv = 65535, maxCellMv = 0;
  for (uint8_t ltcIndex = 0; ltcIndex < bms_pack_ltc_count(); ltcIndex++) {
    uint8_t cellCountInLtc = cells_in_ltc(ltcIndex);
    for (uint8_t cellIndex = 0; cellIndex < cellCountInLtc; cellIndex++) {
      if (!gBms.cellValid[gPrimaryBmsc][ltcIndex][cellIndex]) continue;
      uint16_t cellMv = (gBms.cellRaw[gPrimaryBmsc][ltcIndex][cellIndex] + 5) / 10;
      if (cellMv < minCellMv) minCellMv = cellMv;
      if (cellMv > maxCellMv) maxCellMv = cellMv;
    }
  }
  if (maxCellMv > 0 && minCellMv < 65535) {
    rootObj["cell_min_mV"] = minCellMv;
    rootObj["cell_max_mV"] = maxCellMv;
    rootObj["cell_delta_mV"] = (uint16_t)(maxCellMv - minCellMv);
  }

  String jsonOut;
  serializeJson(jsonDoc, jsonOut);
  if (hasWsClients) {
    webSocket.textAll(jsonOut);
  }
  if (hasSseClients) {
    sseEvents.send(jsonOut.c_str(), "bms", millis());
  }
}

void web_ui_setup(AsyncWebServer& webServer, AsyncWebSocket& webSocket, AsyncEventSource& sseEvents) {
  webSocket.onEvent(webSocketEvent);
  webServer.addHandler(&webSocket);
  webServer.addHandler(&sseEvents);

  webServer.serveStatic("/", SPIFFS, "/").setDefaultFile("bms_data.html");

  webServer.on("/styleSheet.css", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(SPIFFS, "/styleSheet.css", "text/css");
  });

  webServer.on("/jquery-1.11.3.min.js", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(SPIFFS, "/jquery-1.11.3.min.js", "text/javascript");
  });

  webServer.on("/jquery.mobile-1.4.5.min.js", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(SPIFFS, "/jquery.mobile-1.4.5.min.js", "text/javascript");
  });

  webServer.onNotFound([](AsyncWebServerRequest *request){
    request->send(404);
  });

  webServer.begin();
}
