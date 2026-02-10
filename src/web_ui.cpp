#include "web_ui.h"

#include <Arduino.h>
#include <SPIFFS.h>
#include <ArduinoJson.h>

#include "bms_can.h"
#include "project_constants.h"
#include "debug_log.h"

// -------------------- WebSocket event handler --------------------
static void webSocketEvent(AsyncWebSocket *serverPtr, AsyncWebSocketClient *client,
                           AwsEventType type, void *eventArg, uint8_t *payload, size_t payloadLen) {
  switch(type) {
    case WS_EVT_DISCONNECT:
      DBG_PRINTF("[%u] Disconnected\n", client->id());
      break;
    case WS_EVT_CONNECT:
      DBG_PRINTF("[%u] Connected\n", client->id());
      client->ping();
      break;
    case WS_EVT_ERROR:
      DBG_PRINTF("ws[%s][%u] error(%u) len=%u\n",
                 serverPtr->url(), client->id(),
                 *((uint16_t*)eventArg), (unsigned)payloadLen);
      if (payload && payloadLen > 0) {
        DBG_PRINTF("ws error payload (hex): ");
        for (size_t byteIndex = 0; byteIndex < payloadLen; byteIndex++) {
          DBG_PRINTF("%02X", payload[byteIndex]);
          if (byteIndex + 1 < payloadLen) DBG_PRINTF(" ");
        }
        DBG_PRINTF("\n");
      }
      break;
    case WS_EVT_PONG:
      DBG_PRINTF("ws[%s][%u] pong[%u]\n", serverPtr->url(), client->id(), (unsigned)payloadLen);
      break;
    case WS_EVT_DATA:
      // Implement commands here if you want (enable/disable polling, etc.)
      // DBG_PRINTLN("WS data received");
      break;
  }
}

// -------------------- WebSocket sending --------------------
void web_ui_send_data(AsyncWebSocket& webSocket, AsyncEventSource& sseEvents,
                      float packVoltageCellsV, float packVoltageAdcV,
                      float motorCurrentA, float motorPowerW,
                      float socDisplayPercent, float socInternalPercent, float socVoltagePercent,
                      float rintOhm, float rintSavedOhm) {
  const bool hasWsClients = webSocket.count() > 0;
  const bool hasSseClients = sseEvents.count() > 0;
  if (!hasWsClients && !hasSseClients) {
    return;
  }

  JsonDocument jsonDoc;
  JsonObject rootObj = jsonDoc.to<JsonObject>();

  rootObj["ts_ms"] = millis();

  // SOC% and pack voltage
  rootObj["soc_percent"] = socDisplayPercent;
  rootObj["soc_internal_percent"] = socInternalPercent;
  rootObj["soc_voltage_percent"] = socVoltagePercent;

  rootObj["pack_v_adc"] = packVoltageAdcV;
  rootObj["pack_v_cells"] = packVoltageCellsV;

  rootObj["motor_current_a"] = motorCurrentA;
  rootObj["motor_power_w"] = motorPowerW;
  rootObj["rint_ohm"] = rintOhm;
  rootObj["rint_saved_ohm"] = rintSavedOhm;

  // Cells: exactly 30 values (12+12+6) for the primary BMSC
  JsonArray cellMvArray = rootObj["cells_mV"].to<JsonArray>();
  for (uint8_t ltcIndex = 0; ltcIndex < bms_pack_ltc_count(); ltcIndex++) {
    uint8_t cellCountInLtc = cells_in_ltc(ltcIndex);
    for (uint8_t cellIndex = 0; cellIndex < cellCountInLtc; cellIndex++) {
      if (gBms.cellValid[gPrimaryBmsc][ltcIndex][cellIndex]) {
        uint16_t cellMv = (
          gBms.cellRaw[gPrimaryBmsc][ltcIndex][cellIndex] +
          projectConstants::webUi::rawCellRoundOffset
        ) / projectConstants::webUi::rawCellToMvDivisor; // 0.1mV -> mV
        cellMvArray.add(cellMv);
      } else {
        cellMvArray.add(nullptr);
      }
    }
  }

  // min/max cell stats for UI
  uint16_t minCellMv = projectConstants::webUi::invalidCellMinMv, maxCellMv = 0;
  for (uint8_t ltcIndex = 0; ltcIndex < bms_pack_ltc_count(); ltcIndex++) {
    uint8_t cellCountInLtc = cells_in_ltc(ltcIndex);
    for (uint8_t cellIndex = 0; cellIndex < cellCountInLtc; cellIndex++) {
      if (!gBms.cellValid[gPrimaryBmsc][ltcIndex][cellIndex]) continue;
      uint16_t cellMv = (
        gBms.cellRaw[gPrimaryBmsc][ltcIndex][cellIndex] +
        projectConstants::webUi::rawCellRoundOffset
      ) / projectConstants::webUi::rawCellToMvDivisor;
      if (cellMv < minCellMv) minCellMv = cellMv;
      if (cellMv > maxCellMv) maxCellMv = cellMv;
    }
  }
  if (maxCellMv > 0 && minCellMv < projectConstants::webUi::invalidCellMinMv) {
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
    sseEvents.send(jsonOut.c_str(), projectConstants::webUi::eventNameBms, millis());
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
