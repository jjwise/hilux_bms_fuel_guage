#pragma once

#include <ESPAsyncWebServer.h>

void web_ui_setup(AsyncWebServer& webServer, AsyncWebSocket& webSocket, AsyncEventSource& sseEvents);
void web_ui_send_data(AsyncWebSocket& webSocket, AsyncEventSource& sseEvents,
                      float motorCurrentA, float motorPowerW, float socPercent);
