#pragma once

#include <Arduino.h>

bool bms_cell_stats(uint8_t bmsc, float &v_avg, float &v_min, float &v_max);
float bms_pack_voltage_from_cells(uint8_t bmsc);
float bms_battery_percent_from_cells(uint8_t bmsc);
