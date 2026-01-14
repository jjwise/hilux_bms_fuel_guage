#pragma once

#include <ESPAsyncWebServer.h>

void web_ui_setup(AsyncWebServer& server, AsyncWebSocket& ws, AsyncEventSource& events);
void web_ui_send_data(AsyncWebSocket& ws);
