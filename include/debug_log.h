#pragma once

#include <Arduino.h>

// Set to 1 to enable debug logging at compile time.
#ifndef DEBUG_LOG
#define DEBUG_LOG 0
#endif

#if DEBUG_LOG
  #define DBG_PRINTLN(x)  Serial.println(x)
  #define DBG_PRINTF(...) Serial.printf(__VA_ARGS__)
  #define DBG_LOG_EVERY_MS(tag, intervalMs, ...)                     \
    do {                                                             \
      static uint32_t tag##_lastMs = 0;                               \
      uint32_t tag##_nowMs = millis();                                \
      if (tag##_nowMs - tag##_lastMs >= (uint32_t)(intervalMs)) {     \
        tag##_lastMs = tag##_nowMs;                                   \
        Serial.printf(__VA_ARGS__);                                   \
      }                                                              \
    } while (0)
#else
  #define DBG_PRINTLN(x)  ((void)0)
  #define DBG_PRINTF(...) ((void)0)
  #define DBG_LOG_EVERY_MS(tag, intervalMs, ...) ((void)0)
#endif
