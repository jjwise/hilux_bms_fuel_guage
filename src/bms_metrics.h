#pragma once

#include <Arduino.h>

bool bms_cell_stats(uint8_t bmscId, float &avgCellVoltageV, float &minCellVoltageV, float &maxCellVoltageV);
float bms_pack_voltage_from_cells(uint8_t bmscId);
float bms_battery_percent_from_cells(uint8_t bmscId);
