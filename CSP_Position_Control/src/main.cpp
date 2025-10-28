#include <Arduino.h>
#include "driver/twai.h"
#include "esp_timer.h"
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <limits.h>

/* ========= User config ========= */
// Node and timing
static const uint8_t  NODE_ID           = 1;          // YZ motor node ID
static const int      SYNC_HZ           = 1000;       // 1 kHz SYNC

// Encoder geometry (YZ single-turn absolute = 32768 counts/rev)
static const int      CPR               = 32768*2;      // DO NOT double this

// Position sign
static const int32_t  POS_POLARITY      = +1;         // invert if needed

// Command/feedback behavior
static const uint32_t FEEDBACK_DELAY_MS = 25;         // CHK print delay after command
static const int32_t  MAX_STEP_COUNTS   = 200;        // per-SYNC slew, gentle to avoid twitch
static const bool     USE_SOFT_LIMITS   = true;       // widen soft limits while testing

// Startup behavior: move to absolute mechanical zero (= encoder 0 counts)
static const bool     AUTO_HOME_ON_BOOT = true;       // true = go to 0 on power-up
static const int32_t  HOME_COUNTS       = 0;          // absolute 0 counts

// If 0x6075 cannot be read, use this for current scaling
static const float    RATED_CURRENT_A_FALLBACK = 5.0f;

/* ========= State ========= */
static TaskHandle_t  hCsp            = nullptr;
static QueueHandle_t qTarget         = nullptr;   // mailbox for target counts

static volatile int32_t  g_pos_counts = 0;        // latest SDO-polled pos (counts)
static volatile uint16_t g_sw         = 0;        // statusword (0x6041)
static int16_t           g_cur_raw    = 0;        // 0x6078 raw current
static float             g_rated_current_A = NAN; // from 0x6075 or fallback

// Command path
static int32_t           g_target_counts = 0;     // user target (counts, absolute frame)
static int32_t           g_cached_counts = 0;     // ramped target actually sent

// Runtime zero (for printing/math only). Choose whether your “0 deg” is absolute 0 counts
// (g_zero_offs_counts = 0) or the shaft angle at boot (g_zero_offs_counts = startup 6064).
static int32_t           g_zero_offs_counts = 0;  // degrees are measured relative to this

/* ========= GPIO pins (override with build_flags, optional) ========= */
#ifndef CONFIG_EXAMPLE_TWAI_TX_GPIO
#  define CONFIG_EXAMPLE_TWAI_TX_GPIO  GPIO_NUM_17
#endif
#ifndef CONFIG_EXAMPLE_TWAI_RX_GPIO
#  define CONFIG_EXAMPLE_TWAI_RX_GPIO  GPIO_NUM_16
#endif

/* ========= CANopen COB-IDs ========= */
#define COB_SYNC         0x080
#define COB_NMT          0x000
#define COB_SDO_TX(nid)  (0x600 + (nid))  // master->device
#define COB_SDO_RX(nid)  (0x580 + (nid))  // device->master
#define COB_RPDO4(nid)   (0x500 + (nid))  // RPDO4: 607A (Target Position)

/* ========= Helpers ========= */
static bool twai_tx_std(uint32_t cobid, const uint8_t *data, uint8_t dlc) {
  twai_message_t msg = {};
  msg.identifier = cobid;
  msg.extd = 0;
  msg.rtr  = 0;
  msg.data_length_code = dlc;
  if (dlc && data) memcpy(msg.data, data, dlc);
  return (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK);
}

/* SDO expedited download (1/2/4 bytes only) */
static bool sdo_dn_exp(uint8_t nid, uint16_t idx, uint8_t sub, uint32_t val, uint8_t nbytes) {
  uint8_t cmd = 0x20 | 0x0F;    // expedited + size indicated
  switch (nbytes) {
    case 1: cmd |= 0x0C; break;
    case 2: cmd |= 0x08; break;
    case 4: cmd |= 0x00; break;
    default: return false;
  }
  uint8_t d[8] = {
    cmd, (uint8_t)(idx & 0xFF), (uint8_t)(idx >> 8), sub,
    (uint8_t)(val & 0xFF), (uint8_t)((val >> 8) & 0xFF),
    (uint8_t)((val >> 16) & 0xFF), (uint8_t)((val >> 24) & 0xFF)
  };
  return twai_tx_std(COB_SDO_TX(nid), d, 8);
}

/* Robust SDO expedited upload (reads 1/2/4 bytes) */
static bool sdo_up_exp(uint8_t nid, uint16_t idx, uint8_t sub, uint32_t *val_out, uint8_t *nbytes_out) {
  uint8_t rq[8] = { 0x40, (uint8_t)(idx & 0xFF), (uint8_t)(idx >> 8), sub, 0,0,0,0 };
  if (!twai_tx_std(COB_SDO_TX(nid), rq, 8)) return false;

  uint64_t t_end = esp_timer_get_time() + 50000ULL; // 50 ms window
  twai_message_t rx;
  while ((int64_t)(esp_timer_get_time() - t_end) < 0) {
    if (twai_receive(&rx, pdMS_TO_TICKS(5)) != ESP_OK) continue;
    if (rx.identifier != COB_SDO_RX(nid) || rx.data_length_code != 8) continue;

    uint8_t cmd = rx.data[0];
    if ((cmd & 0xE0) != 0x40) continue; // expect expedited upload response
    uint8_t empty = (cmd >> 2) & 0x03;
    uint8_t nbytes = 4 - empty;
    uint32_t v = (uint32_t)rx.data[4] |
                 ((uint32_t)rx.data[5] << 8) |
                 ((uint32_t)rx.data[6] << 16) |
                 ((uint32_t)rx.data[7] << 24);
    if (val_out) *val_out = v;
    if (nbytes_out) *nbytes_out = nbytes;
    return true;
  }
  return false;
}

static bool nmt_cmd(uint8_t cs, uint8_t nid) {
  uint8_t d[2] = { cs, nid };   // 0x01 start, 0x80 pre-op, etc.
  return twai_tx_std(COB_NMT, d, 2);
}

static bool send_sync(uint8_t cnt) {        // DLC=1 counter (safer across vendors)
  return twai_tx_std(COB_SYNC, &cnt, 1);
}

/* Degree↔Counts using a runtime-chosen zero (g_zero_offs_counts) */
static inline int32_t deg_to_counts(double deg) {
  // degrees relative to g_zero_offs_counts
  double rel = round((deg * (double)CPR) / 360.0);
  int64_t counts = (int64_t)g_zero_offs_counts + (int64_t)POS_POLARITY * (int64_t)rel;
  if (counts > INT32_MAX) counts = INT32_MAX;
  if (counts < INT32_MIN) counts = INT32_MIN;
  return (int32_t)counts;
}
static inline double counts_to_deg(int32_t counts) {
  int32_t rel = POS_POLARITY * (counts - g_zero_offs_counts);
  return ((double)rel * 360.0) / (double)CPR;
}

/* RPDO4 Target Position payload (607A:00, 32-bit LE) */
static bool rpdo4_target_position(uint8_t nid, int32_t counts) {
  uint8_t d[4] = {
    (uint8_t)(counts),
    (uint8_t)(counts >> 8),
    (uint8_t)(counts >> 16),
    (uint8_t)(counts >> 24)
  };
  return twai_tx_std(COB_RPDO4(nid), d, 4);
}

/* ========= Slew helper ========= */
static inline int32_t slew_towards(int32_t cur, int32_t tgt, int32_t step) {
  if (tgt > cur + step) return cur + step;
  if (tgt < cur - step) return cur - step;
  return tgt;
}

/* ========= Fault helpers ========= */
static void fault_reset_sequence() {
  sdo_dn_exp(NODE_ID, 0x6040, 0x00, 0x0080, 2); vTaskDelay(pdMS_TO_TICKS(5)); // Fault reset
  sdo_dn_exp(NODE_ID, 0x6040, 0x00, 0x0006, 2); vTaskDelay(pdMS_TO_TICKS(5)); // Shutdown
  sdo_dn_exp(NODE_ID, 0x6040, 0x00, 0x0007, 2); vTaskDelay(pdMS_TO_TICKS(5)); // Switch On
  sdo_dn_exp(NODE_ID, 0x6040, 0x00, 0x000F, 2); vTaskDelay(pdMS_TO_TICKS(5)); // Enable Operation
}

/* ========= TWAI bring-up ========= */
static void twai_init_1m() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CONFIG_EXAMPLE_TWAI_TX_GPIO,
    (gpio_num_t)CONFIG_EXAMPLE_TWAI_RX_GPIO,
    TWAI_MODE_NORMAL
  );
  g.tx_queue_len = 20;
  g.rx_queue_len = 20;

  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  ESP_ERROR_CHECK(twai_driver_install(&g, &t, &f));
  ESP_ERROR_CHECK(twai_start());
}

/* ========= CSP 1 kHz task ========= */
static void task_csp(void* arg) {
  vTaskDelay(pdMS_TO_TICKS(50));
  nmt_cmd(0x80, 0);  // Pre-Operational (all)
  vTaskDelay(pdMS_TO_TICKS(10));

  // Heartbeat = 1000 ms
  sdo_dn_exp(NODE_ID, 0x1017, 0x00, 1000, 2);

  // SYNC enable (0x1005) + period = 1000 us (0x1006)
  sdo_dn_exp(NODE_ID, 0x1005, 0x00, 0x00000080, 4);
  sdo_dn_exp(NODE_ID, 0x1006, 0x00, 1000, 2);

  // (Vendor) sync mode so RPDO executes on SYNC (ok if drive ignores)
  sdo_dn_exp(NODE_ID, 0x261C, 0x00, 1, 2);

  // Optional: widen software position limits while testing
  if (USE_SOFT_LIMITS) {
    sdo_dn_exp(NODE_ID, 0x607D, 0x01, (uint32_t)0x80000000u, 4); // Min = INT32_MIN
    sdo_dn_exp(NODE_ID, 0x607D, 0x02, (uint32_t)0x7FFFFFFFu, 4); // Max = INT32_MAX
  }

  // Map RPDO4: Target Position (607A:00, 32-bit), SYNC-driven (type=1)
  sdo_dn_exp(NODE_ID, 0x1403, 0x01, 0x80000000u | (uint32_t)COB_RPDO4(NODE_ID), 4); // disable while mapping
  sdo_dn_exp(NODE_ID, 0x1603, 0x00, 0, 1);
  sdo_dn_exp(NODE_ID, 0x1603, 0x01, 0x607A0020, 4); // 607A:00 len 32
  sdo_dn_exp(NODE_ID, 0x1603, 0x00, 1, 1);
  sdo_dn_exp(NODE_ID, 0x1403, 0x02, 1, 1);          // Transmission Type = 1 (SYNC)
  sdo_dn_exp(NODE_ID, 0x1403, 0x01, (uint32_t)COB_RPDO4(NODE_ID), 4); // enable

  // CSP mode
  sdo_dn_exp(NODE_ID, 0x6060, 0x00, 8, 1);

  // ---- Operational ----
  nmt_cmd(0x01, 0);
  vTaskDelay(pdMS_TO_TICKS(10));

  // CiA-402 enable via SDO
  fault_reset_sequence();

  // Rated current (0x6075) via SDO (for 0x6078 scaling)
  {
    uint32_t v6075 = 0; uint8_t nB = 0;
    if (sdo_up_exp(NODE_ID, 0x6075, 0x00, &v6075, &nB) && v6075 > 0) {
      if (v6075 < 2000)           g_rated_current_A = (float)v6075 / 10.0f;    // 0.1A
      else if (v6075 < 100000)    g_rated_current_A = (float)v6075 / 1000.0f;  // mA
      else                        g_rated_current_A = (float)v6075;            // A
    } else {
      g_rated_current_A = RATED_CURRENT_A_FALLBACK;
    }
  }

  // Read startup position and choose printing zero/reference
  {
    uint32_t pos_u32=0; uint8_t nb=0;
    if (sdo_up_exp(NODE_ID, 0x6064, 0x00, &pos_u32, &nb)) {
      int32_t pos0 = (int32_t)pos_u32;

      // Command frame is absolute (encoder counts). Seed cached/target at current
      g_cached_counts = g_target_counts = pos0;
      g_pos_counts    = pos0;

      // Choose how prints define "0 deg":
      //  - If you want degrees to be absolute encoder degrees, leave zero=0.
      //  - If you want degrees to read 0.00 at the current shaft angle, set zero=pos0.
      g_zero_offs_counts = 0;                 // ABSOLUTE degrees (0 deg at counts==0)
      // g_zero_offs_counts = pos0;           // RELATIVE degrees (0 deg at power-up)
    }
  }

  // If requested, auto-home to absolute 0 counts at boot
  if (AUTO_HOME_ON_BOOT) {
    g_target_counts = HOME_COUNTS;           // move to encoder 0
  }

  // ===== 1 kHz loop (SYNC + ramp/send target) =====
  const TickType_t period = pdMS_TO_TICKS(1000 / SYNC_HZ);
  TickType_t t0 = xTaskGetTickCount();
  uint8_t  sync_cnt = 0;
  uint32_t lastEnablePollMs = 0;

  for (;;) {
    // Keep the drive enabled (check 0x6041 ~20 Hz); if it drops, re-enable.
    uint32_t nowMs = (uint32_t)(esp_timer_get_time() / 1000ULL);
    if ((nowMs - lastEnablePollMs) >= 50) {
      lastEnablePollMs = nowMs;
      uint32_t sw_u32=0; uint8_t nb=0;
      if (sdo_up_exp(NODE_ID, 0x6041, 0x00, &sw_u32, &nb)) {
        g_sw = (uint16_t)(sw_u32 & 0xFFFF);
        if ((g_sw & 0x0007) != 0x0007) {
          fault_reset_sequence();
        }
      }
    }

    // Fetch latest command, then slew toward it
    int32_t cmd_counts;
    if (qTarget && xQueueReceive(qTarget, &cmd_counts, 0) == pdTRUE) {
      g_target_counts = cmd_counts;
    }
    g_cached_counts = slew_towards(g_cached_counts, g_target_counts, MAX_STEP_COUNTS);

    // Send target + SYNC (execute)
    rpdo4_target_position(NODE_ID, g_cached_counts);
    send_sync(sync_cnt++);

    vTaskDelayUntil(&t0, period);
  }
}

/* ========= One-shot check machinery ========= */
struct CheckReq {
  int32_t  cmd_counts;
  double   cmd_deg;
  uint64_t t_send_ms;
  uint64_t t_due_ms;
};
static CheckReq g_checks[8];
static volatile uint8_t g_chk_head = 0, g_chk_tail = 0;

static inline uint64_t now_ms() { return (uint64_t)(esp_timer_get_time() / 1000ULL); }

static void enqueueCheck(int32_t cmd_counts, double cmd_deg, uint32_t delay_ms) {
  uint8_t next = (uint8_t)((g_chk_head + 1) & 0x07);
  if (next == g_chk_tail) g_chk_tail = (uint8_t)((g_chk_tail + 1) & 0x07); // drop oldest
  uint64_t t = now_ms();
  g_checks[g_chk_head] = { cmd_counts, cmd_deg, t, t + delay_ms };
  g_chk_head = next;
}

static void serviceChecks() {
  while (g_chk_tail != g_chk_head) {
    CheckReq &q = g_checks[g_chk_tail];
    if (now_ms() < q.t_due_ms) break;

    // Poll position/current/status via SDO for a clean snapshot
    { uint32_t pv=0; uint8_t nb=0; if (sdo_up_exp(NODE_ID, 0x6064, 0x00, &pv, &nb)) g_pos_counts = (int32_t)pv; }
    { uint32_t cr=0; uint8_t nb=0; if (sdo_up_exp(NODE_ID, 0x6078, 0x00, &cr, &nb) && nb>=2) g_cur_raw = (int16_t)(cr & 0xFFFF); }
    { uint32_t sw=0; uint8_t nb=0; if (sdo_up_exp(NODE_ID, 0x6041, 0x00, &sw, &nb)) g_sw = (uint16_t)(sw & 0xFFFF); }

    int32_t pos = g_pos_counts;
    double  pos_deg = counts_to_deg(pos);
    int32_t err_counts = pos - q.cmd_counts;
    double  err_deg = pos_deg - q.cmd_deg;
    float   I_A = ((float)g_cur_raw / 2000.0f) * g_rated_current_A;

    Serial.print(F("[CHK] dt=")); Serial.print((uint32_t)(now_ms() - q.t_send_ms));
    Serial.print(F(" ms  cmd=")); Serial.print(q.cmd_counts); Serial.print(F(" (")); Serial.print(q.cmd_deg, 3); Serial.print(F(" deg)"));
    Serial.print(F("  pos=")); Serial.print(pos); Serial.print(F(" (")); Serial.print(pos_deg, 3); Serial.print(F(" deg)"));
    Serial.print(F("  err=")); Serial.print(err_counts); Serial.print(F(" (")); Serial.print(err_deg, 3); Serial.print(F(" deg)"));
    Serial.print(F("  Iraw=")); Serial.print((int)g_cur_raw);
    Serial.print(F("  I=")); Serial.print(I_A, 3); Serial.print(F(" A"));
    Serial.print(F("  SW=0x")); Serial.println(g_sw, HEX);

    g_chk_tail = (uint8_t)((g_chk_tail + 1) & 0x07);
  }
}

/* ======== RX handler (optional placeholder) ======== */
static void handleRx() {
  twai_message_t rx;
  while (twai_receive(&rx, 0) == ESP_OK) {
    if (rx.extd) continue;
    // Add TPDO handlers if you later choose to map them.
  }
}

/* ========= Serial parsing (degrees -> counts) ========= */
static void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line.trim();
      if (line.length() > 0) {
        double deg = line.toDouble();
        int32_t counts = deg_to_counts(deg);     // convert using runtime zero
        if (qTarget) (void)xQueueSend(qTarget, &counts, 0);
        enqueueCheck(counts, deg, FEEDBACK_DELAY_MS);
        Serial.printf("[CMD] deg=%.6f -> counts=%ld\n", deg, (long)counts);
      }
      line = "";
    } else {
      if (line.length() < 64) line += c;
    }
  }
}

/* ========= Arduino entry points ========= */
void setup() {
  Serial.begin(115200);
  delay(100);

  twai_init_1m();
  Serial.print(F("TWAI @1M, TX pin=")); Serial.print((int)CONFIG_EXAMPLE_TWAI_TX_GPIO);
  Serial.print(F(" RX pin=")); Serial.println((int)CONFIG_EXAMPLE_TWAI_RX_GPIO);
  Serial.println(F("Type a degree value (e.g. 90 or -45.5) and press Enter."));

  qTarget = xQueueCreate(8, sizeof(int32_t));

  xTaskCreatePinnedToCore(
    task_csp, "task_csp",
    4096, nullptr,
    configMAX_PRIORITIES - 2,
    &hCsp,
    1
  );
}

void loop() {
  handleSerial();
  handleRx();
  serviceChecks();                 // prints ONLY when a checkpoint is due
  vTaskDelay(pdMS_TO_TICKS(2));
}
