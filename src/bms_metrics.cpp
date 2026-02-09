#include "bms_metrics.h"

#include "bms_can.h"
#include "project_constants.h"

static float clamp01(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 1.0f) return 1.0f;
  return x;
}

bool bms_cell_stats(uint8_t bmscId, float &avgCellVoltageV, float &minCellVoltageV, float &maxCellVoltageV) {
  uint32_t sumRaw = 0;
  uint32_t cellCount = 0;
  uint16_t minRaw = 0xFFFF;
  uint16_t maxRaw = 0;

  uint8_t ltcCount = gBms.ltcCount[bmscId];
  if (ltcCount == 0) ltcCount = bms_pack_ltc_count();           // fallback
  if (ltcCount > MAX_LTC) ltcCount = MAX_LTC;

  for (uint8_t ltcIndex = 0; ltcIndex < ltcCount; ltcIndex++) {
    uint8_t cellCountInLtc = cells_in_ltc(ltcIndex);
    for (uint8_t cellIndex = 0; cellIndex < cellCountInLtc; cellIndex++) {
      if (!gBms.cellValid[bmscId][ltcIndex][cellIndex]) continue;
      uint16_t rawCell = gBms.cellRaw[bmscId][ltcIndex][cellIndex];  // 0.1mV
      sumRaw += rawCell;
      cellCount++;
      if (rawCell < minRaw) minRaw = rawCell;
      if (rawCell > maxRaw) maxRaw = rawCell;
    }
  }

  if (cellCount == 0) return false;

  avgCellVoltageV = (sumRaw / (float)cellCount) * projectConstants::bmsMetrics::rawToVoltScale;
  minCellVoltageV = minRaw * projectConstants::bmsMetrics::rawToVoltScale;
  maxCellVoltageV = maxRaw * projectConstants::bmsMetrics::rawToVoltScale;
  return true;
}

float bms_pack_voltage_from_cells(uint8_t bmscId) {
  float avgCellVoltageV=0, minCellVoltageV=0, maxCellVoltageV=0;
  if (!bms_cell_stats(bmscId, avgCellVoltageV, minCellVoltageV, maxCellVoltageV)) return 0.0f;

  // pack voltage = sum of all cell voltages (approx)
  // We can compute directly by summing raw; here we approximate: avg * cell_count
  uint8_t totalCellCount = 0;
  uint8_t ltcCount = gBms.ltcCount[bmscId];
  if (ltcCount == 0) ltcCount = bms_pack_ltc_count();
  if (ltcCount > bms_pack_ltc_count()) ltcCount = bms_pack_ltc_count();
  for (uint8_t ltcIndex = 0; ltcIndex < ltcCount; ltcIndex++) totalCellCount += cells_in_ltc(ltcIndex);

  return avgCellVoltageV * (float)totalCellCount;
}

float bms_battery_percent_from_cells(uint8_t bmscId) {
  float avgCellVoltageV=0, minCellVoltageV=0, maxCellVoltageV=0;
  if (!bms_cell_stats(bmscId, avgCellVoltageV, minCellVoltageV, maxCellVoltageV)) return 0.0f;

  float socFromAvg = clamp01((avgCellVoltageV - projectConstants::bmsMetrics::cellLvcV) /
                             (projectConstants::bmsMetrics::cellHvcV - projectConstants::bmsMetrics::cellLvcV));
  float socFromMin = clamp01((minCellVoltageV - projectConstants::bmsMetrics::cellLvcV) /
                             (projectConstants::bmsMetrics::cellHvcV - projectConstants::bmsMetrics::cellLvcV));

  float socFraction = (socFromMin < socFromAvg) ? socFromMin : socFromAvg;

  static uint32_t lastLogMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastLogMs >= projectConstants::bmsMetrics::logIntervalMs) {
    lastLogMs = nowMs;
    Serial.print("Battery Avg V: ");
    Serial.println(avgCellVoltageV);
    Serial.print("Battery percentage: ");
    Serial.println(socFromAvg * projectConstants::bmsMetrics::percentScale);
  }

  // Issues with some cells being less than cell_lvc_v
  return socFraction * projectConstants::bmsMetrics::percentScale;
}
