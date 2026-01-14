#include "wifi_ap.h"

#include <WiFi.h>

static const uint8_t WIFI_RETRIES = 30;

extern const char *ssid;
extern const char *password;

bool wifi_off() {
  int conn_tries = 0;
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_OFF);

  while ((WiFi.status() == WL_CONNECTED) && (conn_tries++ < WIFI_RETRIES)) {
    delay(100);
  }
  return (WiFi.status() != WL_CONNECTED);
}

bool wifi_on() {
  int conn_tries = 0;
  WiFi.softAP(ssid, password);

  while ((WiFi.status() != WL_CONNECTED) && (conn_tries++ < WIFI_RETRIES)) {
    delay(100);
  }
  return (WiFi.status() == WL_CONNECTED);
}

void wifi_start_ap(const char* ssid, const char* password) {
  WiFi.softAP(ssid, password);
  IPAddress IP = WiFi.softAPIP();
  Serial.print("AP IP address: ");
  Serial.println(IP);
}
