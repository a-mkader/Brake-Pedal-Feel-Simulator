// ==============================
// ESP32 + YZ CANopen CSP (position) + ADS1220 (force)
// MATLAB I/O only:
//   TX: 0xAA + 4 floats (read_deg, cmd_deg, force, motor_A) + CRLF @ 10ms
//   RX:
//     - Legacy: 0xAA + [float deg] + CRLF
//     - Opcode: 0xAA + op + [payload] + CRLF
//         op=0x01: [float deg] -> set target (deg)
//         (tare/cal/offset opcodes are ignored)
// ==============================

#include <Arduino.h>
#include "driver/twai.h"
#include "esp_timer.h"
#include <SPI.h>
#include <math.h>
#include <stdint.h>

/* ========= Node & motion ========= */
static const uint8_t  NODE_ID           = 1;
static const int      SYNC_HZ           = 1000;           // 1 kHz SYNC
static const int      CPR               = 32768*2;        // counts / rev
static const int32_t  POS_POLARITY      = -1;
// slew removed
static const bool     AUTO_HOME_ON_BOOT = false;
static const int32_t  HOME_COUNTS       = 0;
static const float    RATED_CURRENT_A_FALLBACK = 5.0f;

/* ========= ADS1220 ========= */
static constexpr int PIN_CS   = 21;
static constexpr int PIN_DRDY = 22;
static constexpr int PIN_SCLK = 18;
static constexpr int PIN_MISO = 19;
static constexpr int PIN_MOSI = 23;

static constexpr uint8_t CMD_RESET     = 0x06;
static constexpr uint8_t CMD_STARTSYNC = 0x08;
static constexpr uint8_t CMD_RDATA     = 0x10;
static constexpr uint8_t CMD_RREG      = 0x20;
static constexpr uint8_t CMD_WREG      = 0x40;

enum class RefMode { INTERNAL, EXTERNAL_RATIOMETRIC };
static constexpr RefMode REF_MODE = RefMode::INTERNAL;
static constexpr float VREF_INTERNAL_V = 2.048f;
static constexpr float EXCITATION_V    = 5.000f;
static int PGA_GAIN = 128; // fixed

static constexpr uint32_t DRDY_TIMEOUT_MS = 250;
static constexpr uint16_t AVG_SAMPLES     = 64;

/* ===== Units/output ===== */
#define FORCE_OUTPUT_N  0   // 0 = kg (default), 1 = N
static constexpr float KG_PER_CODE = 1.0f / 1.393e4f;  // hard-coded slope: kg per ADC code
static constexpr float KG_TO_N     = 9.80665f;
static inline float UNIT_SCALE() { return FORCE_OUTPUT_N ? KG_TO_N : 1.0f; }

/* ========= MATLAB link ========= */
static constexpr uint8_t MAT_START = 0xAA;
static constexpr uint8_t OP_SET_POS = 0x01;
// (other opcodes intentionally ignored)

/* ========= State ========= */
static TaskHandle_t hTaskCSP=nullptr, hTaskADS=nullptr, hTaskMATtx=nullptr, hTaskMATrx=nullptr;

// CANopen state
static volatile int32_t  g_pos_counts      = 0;
static int16_t           g_cur_raw         = 0;
static float             g_rated_current_A = NAN;

// Commands/targets
static int32_t g_target_counts = 0;
static int32_t g_zero_offs_counts = 0;

// Telemetry for MATLAB
static volatile float read_pos_deg = 0.0f;
static volatile float cmd_pos_deg  = 0.0f;
static volatile float force_val    = 0.0f;  // kg or N
static volatile float motor_A      = 0.0f;

// Motion enable (true = normal CSP; false = hold)
static volatile bool active = true;

/* ========= ADS1220 helpers ========= */
static TaskHandle_t s_adsTaskHandle = nullptr;
static inline uint8_t xfer(uint8_t b) { return SPI.transfer(b); }
static inline float current_vref(){ return (REF_MODE==RefMode::INTERNAL) ? VREF_INTERNAL_V : EXCITATION_V; }
static inline float code_to_volts(int32_t code){
  constexpr float FS = 8388608.0f; // 2^23
  return ((float)code / FS) * (current_vref() / (float)PGA_GAIN);
}
void ads_cmd(uint8_t c){ digitalWrite(PIN_CS,LOW); xfer(c); digitalWrite(PIN_CS,HIGH); }
void ads_wregs(uint8_t startReg,const uint8_t* vals,uint8_t n){
  digitalWrite(PIN_CS,LOW);
  xfer(CMD_WREG | ((startReg<<2)|(n-1)));
  for(uint8_t i=0;i<n;++i) xfer(vals[i]);
  digitalWrite(PIN_CS,HIGH);
}
void ads_rregs(uint8_t startReg,uint8_t* vals,uint8_t n){
  digitalWrite(PIN_CS,LOW);
  xfer(CMD_RREG | ((startReg<<2)|(n-1)));
  for(uint8_t i=0;i<n;++i) vals[i]=xfer(0x00);
  digitalWrite(PIN_CS,HIGH);
}
bool ads_read24_blocking(int32_t &code_out){
  uint32_t t0 = millis();
  while (digitalRead(PIN_DRDY) != LOW) {
    if (millis() - t0 > DRDY_TIMEOUT_MS) return false;
    delayMicroseconds(50);
  }
  digitalWrite(PIN_CS,LOW);
  xfer(CMD_RDATA);
  uint32_t b0=xfer(0x00), b1=xfer(0x00), b2=xfer(0x00);
  digitalWrite(PIN_CS,HIGH);
  uint32_t raw=(b0<<16)|(b1<<8)|b2;
  if(raw&0x800000) raw|=0xFF000000;
  code_out=(int32_t)raw;
  return true;
}

/* ===== Calibration (no manual tare/cal) ===== */
static float   slope_units_per_code = KG_PER_CODE;  // fixed kg/code
static int32_t tare_code            = 0;            // auto-tare at boot
static float   offset_units         = 0.1f;         // normally 0

// Simple moving average with warm-reset
class SimpleAvg {
public:
  explicit SimpleAvg(size_t n)
  : N(n), sum(0), idx(0), cnt(0) { buf = new int32_t[N](); }
  ~SimpleAvg() { delete[] buf; }

  int32_t add(int32_t v){
    if (cnt < N){ sum += v; buf[idx++]=v; cnt++; if(idx>=N) idx=0; return (int32_t)(sum/(int64_t)cnt); }
    sum -= buf[idx]; buf[idx]=v; sum += v; idx++; if(idx>=N) idx=0; return (int32_t)(sum/(int64_t)N);
  }
  void reset(int32_t seed=0){
    for(size_t k=0;k<N;++k) buf[k]=seed;
    sum=(int64_t)seed*(int64_t)N; idx=0; cnt=N;
  }
private:
  size_t N, idx, cnt; int64_t sum; int32_t* buf;
};
static SimpleAvg lcAvg(AVG_SAMPLES);

void ads_apply_gain(int /*ignored*/){
  PGA_GAIN = 128;
  uint8_t gainBits = 0b111; // 128
  uint8_t vref_bits = (REF_MODE==RefMode::INTERNAL) ? 0b00 : 0b01;
  uint8_t reg0=(0b0000<<4)|(gainBits<<1)|0;
  uint8_t reg1=(0b000<<5)|(0b00<<3)|(1<<2)|(0<<1)|0;  // continuous mode
  uint8_t reg2=(vref_bits<<6)|(0b11<<4)|(0<<3)|(0b000);
  uint8_t reg3=(0b000<<5)|(0b000<<2)|(0<<1)|0;
  uint8_t regs[4]={reg0,reg1,reg2,reg3};
  ads_wregs(0x00,regs,4);
}

static bool ads_avg_samples(int n, int32_t &avg_code){
  int64_t acc = 0; int32_t code=0;
  for(int i=0;i<n;++i){ if(!ads_read24_blocking(code)) return false; acc += code; }
  avg_code = (int32_t)(acc / n);
  return true;
}

static void ads_auto_tare_boot() {
  int32_t avg = 0;
  if (ads_avg_samples(64, avg)) {
    tare_code = avg;   // zero out current bias
    lcAvg.reset(0);    // warm-start filter at zero
  }
}

void ads_init(){
  pinMode(PIN_CS,OUTPUT); digitalWrite(PIN_CS,HIGH);
  pinMode(PIN_DRDY,INPUT_PULLUP);
  SPI.begin(PIN_SCLK,PIN_MISO,PIN_MOSI,PIN_CS);
  SPI.beginTransaction(SPISettings(1000000,MSBFIRST,SPI_MODE1));
  delayMicroseconds(60);
  ads_cmd(CMD_RESET);
  delayMicroseconds(60);
  ads_apply_gain(128);
  ads_cmd(CMD_STARTSYNC);
  ads_auto_tare_boot();     // silent one-shot zero
}

void IRAM_ATTR drdy_isr(){
  BaseType_t hpw = pdFALSE;
  vTaskNotifyGiveFromISR(hTaskADS, &hpw);
  if (hpw) portYIELD_FROM_ISR();
}

/* ========= CANopen/TWAI ========= */
#ifndef CONFIG_EXAMPLE_TWAI_TX_GPIO
#  define CONFIG_EXAMPLE_TWAI_TX_GPIO  GPIO_NUM_17
#endif
#ifndef CONFIG_EXAMPLE_TWAI_RX_GPIO
#  define CONFIG_EXAMPLE_TWAI_RX_GPIO  GPIO_NUM_16
#endif

#define COB_SYNC         0x080
#define COB_NMT          0x000
#define COB_SDO_TX(nid)  (0x600 + (nid))
#define COB_SDO_RX(nid)  (0x580 + (nid))
#define COB_RPDO4(nid)   (0x500 + (nid))  // 607A target position

static bool twai_tx_std(uint32_t cobid, const uint8_t *data, uint8_t dlc) {
  twai_message_t msg = {};
  msg.identifier = cobid; msg.extd=0; msg.rtr=0; msg.data_length_code=dlc;
  if (dlc && data) memcpy(msg.data, data, dlc);
  return (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK);
}

static bool sdo_dn_exp(uint8_t nid, uint16_t idx, uint8_t sub, uint32_t val, uint8_t nbytes) {
  uint8_t cmd = 0x20 | 0x0F;
  switch(nbytes){ case 1: cmd|=0x0C; break; case 2: cmd|=0x08; break; case 4: default: break; }
  uint8_t d[8]={cmd,(uint8_t)idx,(uint8_t)(idx>>8),sub,(uint8_t)val,(uint8_t)(val>>8),(uint8_t)(val>>16),(uint8_t)(val>>24)};
  if(!twai_tx_std(COB_SDO_TX(nid),d,8)) return false;
  twai_message_t r;
  if(twai_receive(&r, pdMS_TO_TICKS(20)) != ESP_OK) return false;
  return (r.identifier==COB_SDO_RX(nid) && r.data[0]==0x60);
}

static bool sdo_up_exp(uint8_t nid, uint16_t idx, uint8_t sub, uint32_t *val_out, uint8_t *nbytes_out) {
  uint8_t rq[8] = {0x40,(uint8_t)idx,(uint8_t)(idx>>8),sub,0,0,0,0};
  if(!twai_tx_std(COB_SDO_TX(nid), rq, 8)) return false;
  uint64_t t_end = esp_timer_get_time() + 50000ULL;
  twai_message_t rx;
  while ((int64_t)(esp_timer_get_time() - t_end) < 0) {
    if (twai_receive(&rx, pdMS_TO_TICKS(5)) != ESP_OK) continue;
    if (rx.identifier != COB_SDO_RX(nid) || rx.data_length_code != 8) continue;
    uint8_t cmd = rx.data[0];
    if ((cmd & 0xE0) != 0x40) continue;
    uint8_t empty = (cmd >> 2) & 0x03;
    uint8_t nbytes = 4 - empty;
    uint32_t v = (uint32_t)rx.data[4] | ((uint32_t)rx.data[5]<<8) | ((uint32_t)rx.data[6]<<16) | ((uint32_t)rx.data[7]<<24);
    if (val_out) *val_out = v;
    if (nbytes_out) *nbytes_out = nbytes;
    return true;
  }
  return false;
}

static inline int32_t deg_to_counts(double deg) {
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

/* ========= Tasks ========= */
// CSP loop (1 kHz)
static void task_csp(void*){
  vTaskDelay(pdMS_TO_TICKS(50));
  // Pre-Op: SYNC + RPDO4 mapping
  sdo_dn_exp(NODE_ID, 0x1005, 0x00, 0x00000080, 4);
  sdo_dn_exp(NODE_ID, 0x1006, 0x00, 1000, 2);
  sdo_dn_exp(NODE_ID, 0x1403, 0x01, 0x80000000u|(uint32_t)COB_RPDO4(NODE_ID), 4);
  sdo_dn_exp(NODE_ID, 0x1603, 0x00, 0, 1);
  sdo_dn_exp(NODE_ID, 0x1603, 0x01, 0x607A0020, 4);
  sdo_dn_exp(NODE_ID, 0x1603, 0x00, 1, 1);
  sdo_dn_exp(NODE_ID, 0x1403, 0x02, 1, 1);
  sdo_dn_exp(NODE_ID, 0x1403, 0x01, (uint32_t)COB_RPDO4(NODE_ID), 4);
  // CSP + enable
  sdo_dn_exp(NODE_ID, 0x6060, 0x00, 8, 1);
  // NMT start + CiA402 enable
  twai_message_t nmt = {}; nmt.identifier=0x000; nmt.data_length_code=2; nmt.data[0]=0x01; nmt.data[1]=0x00; twai_transmit(&nmt, pdMS_TO_TICKS(20));
  sdo_dn_exp(NODE_ID,0x6040,0x00,0x0080,2); vTaskDelay(pdMS_TO_TICKS(5));
  sdo_dn_exp(NODE_ID,0x6040,0x00,0x0006,2); vTaskDelay(pdMS_TO_TICKS(5));
  sdo_dn_exp(NODE_ID,0x6040,0x00,0x0007,2); vTaskDelay(pdMS_TO_TICKS(5));
  sdo_dn_exp(NODE_ID,0x6040,0x00,0x000F,2); vTaskDelay(pdMS_TO_TICKS(5));
  // Rated current
  { uint32_t v=0; uint8_t nb=0;
    if (sdo_up_exp(NODE_ID,0x6075,0x00,&v,&nb) && v>0){
      if (v<2000) g_rated_current_A = (float)v/10.0f;
      else if (v<100000) g_rated_current_A = (float)v/1000.0f;
      else g_rated_current_A = (float)v;
    } else g_rated_current_A = RATED_CURRENT_A_FALLBACK;
  }
  // Seed pos
  { uint32_t pv=0; uint8_t nb=0;
    if (sdo_up_exp(NODE_ID,0x6064,0x00,&pv,&nb)) {
      int32_t p=(int32_t)pv;
      g_pos_counts=p; g_target_counts=p;
      read_pos_deg = counts_to_deg(p);
      cmd_pos_deg  = counts_to_deg(g_target_counts);
    }
  }
  if (AUTO_HOME_ON_BOOT) g_target_counts = HOME_COUNTS;

  const TickType_t period = pdMS_TO_TICKS(1000/SYNC_HZ);
  TickType_t t0 = xTaskGetTickCount();
  uint8_t sync_cnt=0; uint32_t poll=0;

  for(;;){
    if (!active) g_target_counts = g_pos_counts; // hold

    // Send target directly (slew removed)
    int32_t send_counts = g_target_counts;
    uint8_t d[4]={(uint8_t)send_counts,(uint8_t)(send_counts>>8),(uint8_t)(send_counts>>16),(uint8_t)(send_counts>>24)};
    twai_tx_std(COB_RPDO4(NODE_ID), d, 4);
    twai_tx_std(COB_SYNC, &sync_cnt, 1);
    sync_cnt++;

    if ((poll++ % 10)==0){
      uint32_t r=0; uint8_t nb=0;
      if (sdo_up_exp(NODE_ID,0x6064,0x00,&r,&nb)){ g_pos_counts=(int32_t)r; read_pos_deg = counts_to_deg(g_pos_counts); }
      if (sdo_up_exp(NODE_ID,0x6078,0x00,&r,&nb)){ g_cur_raw=(int16_t)(r & 0xFFFF); motor_A = (float)g_cur_raw/2000.0f; }
      cmd_pos_deg = counts_to_deg(g_target_counts);
    }
    vTaskDelayUntil(&t0, period);
  }
}

static void task_ads(void*)
{
  hTaskADS = xTaskGetCurrentTaskHandle();
  attachInterrupt(digitalPinToInterrupt(PIN_DRDY), drdy_isr, FALLING);

  for (;;) {
    if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200))) continue;

    digitalWrite(PIN_CS, LOW);
    xfer(CMD_RDATA);
    uint32_t b0 = xfer(0x00), b1 = xfer(0x00), b2 = xfer(0x00);
    digitalWrite(PIN_CS, HIGH);

    uint32_t raw = (b0 << 16) | (b1 << 8) | b2;
    if (raw & 0x00800000UL) raw |= 0xFF000000UL;
    const int32_t code = (int32_t)raw;

    const int32_t code_z   = code - tare_code;   // boot-tare only
    const int32_t code_avg = lcAvg.add(code_z);

    // kilograms (or Newtons if FORCE_OUTPUT_N==1)
    const float units_kg = slope_units_per_code * (float)code_avg - offset_units;
    force_val = units_kg * UNIT_SCALE();
  }
}

/* ========= MATLAB TX: 4 floats ========= */
static void task_mat_tx(void *){
  const TickType_t period = pdMS_TO_TICKS(1);
  TickType_t last = xTaskGetTickCount();
  uint8_t frame[1 + 4*4 + 2];
  frame[0] = MAT_START;
  frame[1+4*4]   = 0x0D;
  frame[1+4*4+1] = 0x0A;
  for(;;){
    float f0 = read_pos_deg;
    float f1 = cmd_pos_deg;
    float f2 = force_val;
    float f3 = motor_A;
    memcpy(&frame[1],     &f0, 4);
    memcpy(&frame[1+4],   &f1, 4);
    memcpy(&frame[1+8],   &f2, 4);
    memcpy(&frame[1+12],  &f3, 4);
    Serial.write(frame, sizeof(frame));
    vTaskDelayUntil(&last, period);
  }
}

/* ========= MATLAB RX (legacy + set-pos opcode only) =========
   Legacy: 0xAA [float deg] CR LF
   Opcode: 0xAA 0x01 [float deg] CR LF
*/
static void task_mat_rx(void*){
  enum { WAIT_START, READ_AFTER_START, READ_F4, WAIT_CR, WAIT_LF } st = WAIT_START;
  uint8_t op = 0;
  uint8_t buf[4];
  size_t  i=0;

  for(;;){
    while (Serial.available()){
      uint8_t b = Serial.read();
      switch(st){
        case WAIT_START:
          if (b==MAT_START){ st=READ_AFTER_START; i=0; }
          break;

        case READ_AFTER_START:
          if (b==OP_SET_POS){ op = b; i = 0; st = READ_F4; }
          else { op = 0xFF; buf[i++] = b; st = READ_F4; } // legacy float
          break;

        case READ_F4:
          buf[i++] = b;
          if (i>=4) st=WAIT_CR;
          break;

        case WAIT_CR:
          st = (b==0x0D) ? WAIT_LF : WAIT_START;
          break;

        case WAIT_LF:
          if (b==0x0A){
            float deg; memcpy(&deg, buf, 4);
            int32_t counts = deg_to_counts(deg);
            g_target_counts = counts;
            cmd_pos_deg = counts_to_deg(g_target_counts);
            active = true;
          }
          st=WAIT_START; i=0; op=0;
          break;
      }
    }
    vTaskDelay(1);
  }
}

/* ========= TWAI bring-up ========= */
static void twai_init_1m(){
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
    (gpio_num_t)CONFIG_EXAMPLE_TWAI_TX_GPIO,
    (gpio_num_t)CONFIG_EXAMPLE_TWAI_RX_GPIO,
    TWAI_MODE_NORMAL
  );
  g.tx_queue_len=20; g.rx_queue_len=20;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  ESP_ERROR_CHECK(twai_driver_install(&g,&t,&f));
  ESP_ERROR_CHECK(twai_start());
}

/* ========= Arduino ========= */
void setup(){
  Serial.setTxBufferSize(16384);
  Serial.begin(1000000);

  twai_init_1m();
  ads_init();

  xTaskCreatePinnedToCore(task_csp,   "CSP",     4096, nullptr, 3, &hTaskCSP,   1);
  xTaskCreatePinnedToCore(task_ads,   "ADS1220", 4096, nullptr, 2, &hTaskADS,   0);
  xTaskCreatePinnedToCore(task_mat_tx,"MAT_TX",  4096, nullptr, 2, &hTaskMATtx, 0);
  xTaskCreatePinnedToCore(task_mat_rx,"MAT_RX",  4096, nullptr, 2, &hTaskMATrx, 0);
}

void loop(){ vTaskDelay(pdMS_TO_TICKS(20)); }
