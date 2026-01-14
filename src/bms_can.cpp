#include "bms_can.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// -------------------- Thunderstruck BMS CAN decode --------------------
// IDs from your spec (29-bit extended)
static constexpr uint32_t DD_BMS_STATUS_IND          = 0x01dd0001;

static constexpr uint32_t DD_BMS_CVCUR_REQ           = 0x01de0800;
static constexpr uint32_t DD_BMS_CVCUR_C1_TO_C4_RSP  = 0x01df0900;
static constexpr uint32_t DD_BMS_CVCUR_C5_TO_C8_RSP  = 0x01df0a00;
static constexpr uint32_t DD_BMS_CVCUR_C9_TO_C12_RSP = 0x01df0b00;

// masks (applied to low byte of ID)
static constexpr uint8_t  DD_BMSC_MASK8 = 0x30; // bits 4..5
static constexpr uint8_t  DD_LTC_MASK8  = 0x07; // bits 0..2

// plausible range for a cell in 0.1mV units (2.0V..5.0V)
static constexpr uint16_t CELL_RAW_MIN = 20000;
static constexpr uint16_t CELL_RAW_MAX = 50000;

// Your pack layout: 3 LTC with 12 + 12 + 6 cells
static constexpr uint8_t PACK_LTC_COUNT = 3;
static const uint8_t CELLS_PER_LTC_MAP[PACK_LTC_COUNT] = {12, 12, 6};

// Polling (usually required to get cell frames)
static bool     g_poll_enabled = true;
static uint8_t  g_poll_bmsc = 0;
static uint8_t  g_poll_ltc  = 0;
static uint32_t g_last_poll_ms = 0;
static constexpr uint32_t POLL_INTERVAL_MS = 50; // start conservative

// Some BMS expect RTR for request; many accept DLC=0 data frame
static constexpr bool CVCUR_REQ_USE_RTR = false;

BmsSnapshot g_bms;
uint8_t g_primary_bmsc = 0;

uint8_t cells_in_ltc(uint8_t ltc) {
  if (ltc < PACK_LTC_COUNT) return CELLS_PER_LTC_MAP[ltc];
  return CELLS_PER_LTC;
}

uint8_t bms_pack_ltc_count() {
  return PACK_LTC_COUNT;
}

static inline uint16_t u16_le(const uint8_t* p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint16_t decode_cell_raw(const uint8_t* p) {
  // prefer LE, but if it looks wrong, try BE
  uint16_t le = u16_le(p);
  if (le >= CELL_RAW_MIN && le <= CELL_RAW_MAX) return le;

  uint16_t be = ((uint16_t)p[0] << 8) | (uint16_t)p[1];
  if (be >= CELL_RAW_MIN && be <= CELL_RAW_MAX) return be;

  return le;
}

static inline uint32_t make_cvcur_req_id(uint8_t bmsc, uint8_t ltc) {
  uint32_t low = ((uint32_t)(bmsc & 0x03) << 4) | ((uint32_t)(ltc & 0x07));
  return (DD_BMS_CVCUR_REQ | low);
}

static bool twai_send(uint32_t id, const uint8_t* data, uint8_t len, bool extd, bool rtr) {
  twai_message_t msg = {};
  msg.identifier = id;
  msg.extd = extd ? 1 : 0;
  msg.rtr  = rtr  ? 1 : 0;
  msg.data_length_code = len;

  for (uint8_t i = 0; i < len && i < 8; i++) {
    msg.data[i] = data ? data[i] : 0;
  }

  esp_err_t err = twai_transmit(&msg, pdMS_TO_TICKS(10));
  return (err == ESP_OK);
}

// -------------------- BMS handlers --------------------
static void handle_bms_status(const uint8_t* data, uint8_t len) {
  // expected 5 bytes: flags, bmscId, bmscFault, ltcFault, ltcCount
  if (len < 5) return;

  uint8_t bmscId   = data[1] & 0x03;
  uint8_t ltcCount = data[4];

  Serial.print("BMS ID: ");
  Serial.println(bmscId);
  Serial.print("LTC Count (reported): ");
  Serial.println(ltcCount);

  if (bmscId < MAX_BMSC) {
    // You told us the pack is 3 LTC (12+12+6). Force it.
    g_bms.ltc_count[bmscId] = PACK_LTC_COUNT;
    g_primary_bmsc = bmscId;
  }
}

static void handle_cell_reply(uint32_t id, const uint8_t* data, uint8_t len) {
  if (len != 8) return; // 4x uint16

  uint8_t low  = (uint8_t)(id & 0xFF);
  uint8_t bmsc = (low & DD_BMSC_MASK8) >> 4;
  uint8_t ltc  = (low & DD_LTC_MASK8);

  // This assumes the "group" byte is at (id >> 8). If you never match, log bytes and adjust.
  uint8_t gg = (uint8_t)((id >> 8) & 0xFF); // 0x09/0x0A/0x0B

  if (bmsc >= MAX_BMSC || ltc >= MAX_LTC) return;

  int baseCell = -1;
  if      (gg == 0x09) baseCell = 0;  // cells 1..4  -> index 0..3
  else if (gg == 0x0A) baseCell = 4;  // cells 5..8  -> index 4..7
  else if (gg == 0x0B) baseCell = 8;  // cells 9..12 -> index 8..11
  else return;

  uint8_t validCells = cells_in_ltc(ltc);
  for (int i = 0; i < 4; i++) {
    int cellIndex = baseCell + i;
    if (cellIndex < 0 || cellIndex >= validCells) continue; // ignore non-existent cells

    uint16_t raw = decode_cell_raw(&data[i * 2]); // 0.1mV units
    g_bms.cell_raw[bmsc][ltc][cellIndex] = raw;
    g_bms.cell_valid[bmsc][ltc][cellIndex] = true;
  }

  g_bms.last_cell_update_ms[bmsc][ltc] = millis();
}

void bms_service_can_rx() {
  twai_message_t msg;

  // drain RX queue (non-blocking)
  while (twai_receive(&msg, 0) == ESP_OK) {
    const uint32_t id  = msg.identifier;
    const uint8_t  len = msg.data_length_code;

    // Helpful debug when you're not matching expected IDs:
    // Serial.printf("CAN RX ext=%d rtr=%d id=0x%08lX len=%u\n", msg.extd, msg.rtr, (unsigned long)id, len);

    uint8_t data[8] = {0};
    for (uint8_t i = 0; i < len && i < 8; i++) data[i] = msg.data[i];

    if (id == DD_BMS_STATUS_IND) {
      handle_bms_status(data, len);
      continue;
    }

    uint32_t idMasked = (id & 0xFFFFFF00);
    if (idMasked == DD_BMS_CVCUR_C1_TO_C4_RSP ||
        idMasked == DD_BMS_CVCUR_C5_TO_C8_RSP ||
        idMasked == DD_BMS_CVCUR_C9_TO_C12_RSP) {
      handle_cell_reply(id, data, len);
      continue;
    }
  }
}

void bms_service_can_poll() {
  if (!g_poll_enabled) return;

  uint32_t now = millis();
  if (now - g_last_poll_ms < POLL_INTERVAL_MS) return;
  g_last_poll_ms = now;

  uint8_t ltcN = g_bms.ltc_count[g_poll_bmsc];
  if (ltcN == 0) ltcN = PACK_LTC_COUNT;
  if (ltcN > PACK_LTC_COUNT) ltcN = PACK_LTC_COUNT;

  // If you only have one BMSC, keep it pinned:
  // g_poll_bmsc = g_primary_bmsc;

  uint32_t req_id = make_cvcur_req_id(g_poll_bmsc, g_poll_ltc);
  twai_send(req_id, nullptr, 0, /*extd=*/true, /*rtr=*/CVCUR_REQ_USE_RTR);

  // Advance ltc/bmsc
  g_poll_ltc++;
  if (g_poll_ltc >= ltcN) {
    g_poll_ltc = 0;
    g_poll_bmsc = (g_poll_bmsc + 1) % MAX_BMSC;
  }
}

void bms_can_init(gpio_num_t can_tx, gpio_num_t can_rx) {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(can_tx, can_rx, TWAI_MODE_NORMAL);
  twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
  if (err != ESP_OK) {
    Serial.printf("twai_driver_install failed: %d\n", err);
    while (true) delay(1000);
  }

  err = twai_start();
  if (err != ESP_OK) {
    Serial.printf("twai_start failed: %d\n", err);
    while (true) delay(1000);
  }
}
