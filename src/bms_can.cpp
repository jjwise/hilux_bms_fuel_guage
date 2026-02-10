#include "bms_can.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "debug_log.h"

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
static constexpr uint16_t CELL_RAW_MIN = 33000;
static constexpr uint16_t CELL_RAW_MAX = 42000;

// Your pack layout: 3 LTC with 12 + 12 + 6 cells
static constexpr uint8_t PACK_LTC_COUNT = 3;
static const uint8_t CELLS_PER_LTC_MAP[PACK_LTC_COUNT] = {12, 12, 6};

// Polling (usually required to get cell frames)
static bool     gPollEnabled = true;
static uint8_t  gPollBmscId = 0;
static uint8_t  gPollLtcIndex  = 0;
static uint32_t gLastPollMs = 0;
static constexpr uint32_t POLL_INTERVAL_MS = 50; // start conservative

// Some BMS expect RTR for request; many accept DLC=0 data frame
static constexpr bool CVCUR_REQ_USE_RTR = false;

BmsSnapshot gBms;
uint8_t gPrimaryBmsc = 0;

uint8_t cells_in_ltc(uint8_t ltcIndex) {
  if (ltcIndex < PACK_LTC_COUNT) return CELLS_PER_LTC_MAP[ltcIndex];
  return CELLS_PER_LTC;
}

uint8_t bms_pack_ltc_count() {
  return PACK_LTC_COUNT;
}

static inline uint16_t u16_le(const uint8_t* data) {
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static inline uint16_t decode_cell_raw(const uint8_t* data) {
  // prefer LE, but if it looks wrong, try BE
  uint16_t le = u16_le(data);
  if (le >= CELL_RAW_MIN && le <= CELL_RAW_MAX) return le;

  uint16_t be = ((uint16_t)data[0] << 8) | (uint16_t)data[1];
  if (be >= CELL_RAW_MIN && be <= CELL_RAW_MAX) return be;

  return le;
}

static inline uint32_t make_cvcur_req_id(uint8_t bmscId, uint8_t ltcIndex) {
  uint32_t lowByte = ((uint32_t)(bmscId & 0x03) << 4) | ((uint32_t)(ltcIndex & 0x07));
  return (DD_BMS_CVCUR_REQ | lowByte);
}

static bool twai_send(uint32_t messageId, const uint8_t* payload, uint8_t payloadLen,
                      bool isExtended, bool isRtr) {
  twai_message_t txMessage = {};
  txMessage.identifier = messageId;
  txMessage.extd = isExtended ? 1 : 0;
  txMessage.rtr  = isRtr  ? 1 : 0;
  txMessage.data_length_code = payloadLen;

  for (uint8_t byteIndex = 0; byteIndex < payloadLen && byteIndex < 8; byteIndex++) {
    txMessage.data[byteIndex] = payload ? payload[byteIndex] : 0;
  }

  esp_err_t err = twai_transmit(&txMessage, pdMS_TO_TICKS(10));
  return (err == ESP_OK);
}

// -------------------- BMS handlers --------------------
static void handle_bms_status(const uint8_t* payload, uint8_t payloadLen) {
  // expected 5 bytes: flags, bmscId, bmscFault, ltcFault, ltcCount
  if (payloadLen < 5) return;

  uint8_t bmscId   = payload[1] & 0x03;
  uint8_t ltcCount = payload[4];

  DBG_PRINTF("BMS ID: %u\n", bmscId);
  DBG_PRINTF("LTC Count (reported): %u\n", ltcCount);

  if (bmscId < MAX_BMSC) {
    // You told us the pack is 3 LTC (12+12+6). Force it.
    gBms.ltcCount[bmscId] = PACK_LTC_COUNT;
    gPrimaryBmsc = bmscId;
  }
}

static void handle_cell_reply(uint32_t messageId, const uint8_t* payload, uint8_t payloadLen) {
  if (payloadLen != 8) return; // 4x uint16

  uint8_t idLowByte  = (uint8_t)(messageId & 0xFF);
  uint8_t bmscId = (idLowByte & DD_BMSC_MASK8) >> 4;
  uint8_t ltcIndex  = (idLowByte & DD_LTC_MASK8);

  // This assumes the "group" byte is at (id >> 8). If you never match, log bytes and adjust.
  uint8_t groupByte = (uint8_t)((messageId >> 8) & 0xFF); // 0x09/0x0A/0x0B

  if (bmscId >= MAX_BMSC || ltcIndex >= MAX_LTC) return;

  int baseCellIndex = -1;
  if      (groupByte == 0x09) baseCellIndex = 0;  // cells 1..4  -> index 0..3
  else if (groupByte == 0x0A) baseCellIndex = 4;  // cells 5..8  -> index 4..7
  else if (groupByte == 0x0B) baseCellIndex = 8;  // cells 9..12 -> index 8..11
  else return;

  uint8_t validCellCount = cells_in_ltc(ltcIndex);
  for (int cellOffset = 0; cellOffset < 4; cellOffset++) {
    int cellIndex = baseCellIndex + cellOffset;
    if (cellIndex < 0 || cellIndex >= validCellCount) continue; // ignore non-existent cells

    uint16_t rawCell = decode_cell_raw(&payload[cellOffset * 2]); // 0.1mV units
    gBms.cellRaw[bmscId][ltcIndex][cellIndex] = rawCell;
    gBms.cellValid[bmscId][ltcIndex][cellIndex] = true;
  }

  gBms.lastCellUpdateMs[bmscId][ltcIndex] = millis();
}

void bms_service_can_rx() {
  twai_message_t rxMessage;

  // drain RX queue (non-blocking)
  uint16_t processedCount = 0;
  const uint16_t MAX_MESSAGES_PER_LOOP = 64;
  while (processedCount < MAX_MESSAGES_PER_LOOP && twai_receive(&rxMessage, 0) == ESP_OK) {
    processedCount++;
    const uint32_t messageId  = rxMessage.identifier;
    const uint8_t  payloadLen = rxMessage.data_length_code;

    // Helpful debug when you're not matching expected IDs:
    // DBG_PRINTF("CAN RX ext=%d rtr=%d id=0x%08lX len=%u\n", rxMessage.extd, rxMessage.rtr, (unsigned long)messageId, payloadLen);

    uint8_t payload[8] = {0};
    for (uint8_t byteIndex = 0; byteIndex < payloadLen && byteIndex < 8; byteIndex++) {
      payload[byteIndex] = rxMessage.data[byteIndex];
    }

    if (messageId == DD_BMS_STATUS_IND) {
      handle_bms_status(payload, payloadLen);
      continue;
    }

    uint32_t maskedId = (messageId & 0xFFFFFF00);
    if (maskedId == DD_BMS_CVCUR_C1_TO_C4_RSP ||
        maskedId == DD_BMS_CVCUR_C5_TO_C8_RSP ||
        maskedId == DD_BMS_CVCUR_C9_TO_C12_RSP) {
      handle_cell_reply(messageId, payload, payloadLen);
      continue;
    }
  }
}

void bms_service_can_poll() {
  if (!gPollEnabled) return;

  uint32_t nowMs = millis();
  if (nowMs - gLastPollMs < POLL_INTERVAL_MS) return;
  gLastPollMs = nowMs;

  uint8_t ltcCount = gBms.ltcCount[gPollBmscId];
  if (ltcCount == 0) ltcCount = PACK_LTC_COUNT;
  if (ltcCount > PACK_LTC_COUNT) ltcCount = PACK_LTC_COUNT;

  // If you only have one BMSC, keep it pinned:
  // gPollBmscId = gPrimaryBmsc;

  uint32_t requestId = make_cvcur_req_id(gPollBmscId, gPollLtcIndex);
  twai_send(requestId, nullptr, 0, /*extd=*/true, /*rtr=*/CVCUR_REQ_USE_RTR);

  // Advance ltc/bmsc
  gPollLtcIndex++;
  if (gPollLtcIndex >= ltcCount) {
    gPollLtcIndex = 0;
    gPollBmscId = (gPollBmscId + 1) % MAX_BMSC;
  }
}

void bms_can_init(gpio_num_t canTx, gpio_num_t canRx) {
  twai_general_config_t generalConfig = TWAI_GENERAL_CONFIG_DEFAULT(canTx, canRx, TWAI_MODE_NORMAL);
  twai_timing_config_t  timingConfig = TWAI_TIMING_CONFIG_250KBITS();
  twai_filter_config_t  filterConfig = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  esp_err_t result = twai_driver_install(&generalConfig, &timingConfig, &filterConfig);
  if (result != ESP_OK) {
    DBG_PRINTF("twai_driver_install failed: %d\n", result);
    while (true) delay(1000);
  }

  result = twai_start();
  if (result != ESP_OK) {
    DBG_PRINTF("twai_start failed: %d\n", result);
    while (true) delay(1000);
  }
}
