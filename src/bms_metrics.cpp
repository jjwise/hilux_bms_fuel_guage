#include "bms_metrics.h"

#include "bms_can.h"

// Battery percent from voltage (per-cell thresholds)  <<< ADAPT THESE >>>
static constexpr float CELL_LVC_V = 3.55f; // "0%" reference per-cell voltage
static constexpr float CELL_HVC_V = 4.05f; // "100%" reference per-cell voltage

static float clamp01(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 1.0f) return 1.0f;
  return x;
}

bool bms_cell_stats(uint8_t bmsc, float &v_avg, float &v_min, float &v_max) {
  uint32_t sum_raw = 0;
  uint32_t count = 0;
  uint16_t min_raw = 0xFFFF;
  uint16_t max_raw = 0;

  uint8_t ltcN = g_bms.ltc_count[bmsc];
  if (ltcN == 0) ltcN = bms_pack_ltc_count();           // fallback
  if (ltcN > MAX_LTC) ltcN = MAX_LTC;

  for (uint8_t l = 0; l < ltcN; l++) {
    uint8_t cN = cells_in_ltc(l);
    for (uint8_t c = 0; c < cN; c++) {
      if (!g_bms.cell_valid[bmsc][l][c]) continue;
      uint16_t raw = g_bms.cell_raw[bmsc][l][c];  // 0.1mV
      sum_raw += raw;
      count++;
      if (raw < min_raw) min_raw = raw;
      if (raw > max_raw) max_raw = raw;
    }
  }

  if (count == 0) return false;

  v_avg = (sum_raw / (float)count) * 0.0001f;
  v_min = min_raw * 0.0001f;
  v_max = max_raw * 0.0001f;
  return true;
}

float bms_pack_voltage_from_cells(uint8_t bmsc) {
  float v_avg=0, v_min=0, v_max=0;
  if (!bms_cell_stats(bmsc, v_avg, v_min, v_max)) return 0.0f;

  // pack voltage = sum of all cell voltages (approx)
  // We can compute directly by summing raw; here we approximate: avg * cell_count
  uint8_t total_cells = 0;
  uint8_t ltcN = g_bms.ltc_count[bmsc];
  if (ltcN == 0) ltcN = bms_pack_ltc_count();
  if (ltcN > bms_pack_ltc_count()) ltcN = bms_pack_ltc_count();
  for (uint8_t l=0; l<ltcN; l++) total_cells += cells_in_ltc(l);

  return v_avg * (float)total_cells;
}

float bms_battery_percent_from_cells(uint8_t bmsc) {
  float v_avg=0, v_min=0, v_max=0;
  if (!bms_cell_stats(bmsc, v_avg, v_min, v_max)) return 0.0f;

  float soc_avg = clamp01((v_avg - CELL_LVC_V) / (CELL_HVC_V - CELL_LVC_V));
  float soc_min = clamp01((v_min - CELL_LVC_V) / (CELL_HVC_V - CELL_LVC_V));

  float soc = (soc_min < soc_avg) ? soc_min : soc_avg;

  Serial.print("Battery Avg V: ");
  Serial.println(v_avg);
  Serial.print("Battery percentage: ");
  Serial.println(soc_avg * 100.0f);

  // Issues with some cells being less than cell_lvc_v
  return soc * 100.0f;
}
