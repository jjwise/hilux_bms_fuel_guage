#pragma once

#include <Arduino.h>

bool wifi_off();
bool wifi_on();
void wifi_start_ap(const char* apSsid, const char* apPassword);
