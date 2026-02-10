#include "wifi_ap.h"

#include <WiFi.h>
#include "project_constants.h"
#include "debug_log.h"

extern const char *WIFI_SSID;
extern const char *WIFI_PASSWORD;

bool wifi_off() {
  int connectionTries = 0;
  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_OFF);

  while ((WiFi.status() == WL_CONNECTED) && (connectionTries++ < projectConstants::wifiAp::retryLimit)) {
    delay(projectConstants::wifiAp::retryDelayMs);
  }
  return (WiFi.status() != WL_CONNECTED);
}

bool wifi_on() {
  int connectionTries = 0;
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);

  while ((WiFi.status() != WL_CONNECTED) && (connectionTries++ < projectConstants::wifiAp::retryLimit)) {
    delay(projectConstants::wifiAp::retryDelayMs);
  }
  return (WiFi.status() == WL_CONNECTED);
}

void wifi_start_ap(const char* apSsid, const char* apPassword) {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.softAP(apSsid, apPassword);
  IPAddress apIp = WiFi.softAPIP();
  DBG_PRINTF("AP IP address: %u.%u.%u.%u\n", apIp[0], apIp[1], apIp[2], apIp[3]);
}
