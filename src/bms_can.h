#pragma once

#include <Arduino.h>
#include "driver/twai.h"

constexpr uint8_t MAX_BMSC = 4;
constexpr uint8_t MAX_LTC = 8;
constexpr uint8_t CELLS_PER_LTC = 12;

struct BmsSnapshot {
  uint16_t cell_raw[MAX_BMSC][MAX_LTC][CELLS_PER_LTC];
  bool     cell_valid[MAX_BMSC][MAX_LTC][CELLS_PER_LTC];

  // How many LTCs exist on each BMSC; 0 means unknown
  uint8_t  ltc_count[MAX_BMSC] = {0, 0, 0, 0};

  uint32_t last_cell_update_ms[MAX_BMSC][MAX_LTC] = {{0}};
};

extern BmsSnapshot g_bms;
extern uint8_t g_primary_bmsc;

uint8_t cells_in_ltc(uint8_t ltc);
uint8_t bms_pack_ltc_count();

void bms_can_init(gpio_num_t can_tx, gpio_num_t can_rx);
void bms_service_can_rx();
void bms_service_can_poll();
