// main.cpp — ESP32 + ADS1220 load-cell test (rewritten)
// Board: ESP32 DevKit (esp32doit-devkit-v1), Framework: Arduino

#include <Arduino.h>
#include <SPI.h>

/* ========================= Pin map (VSPI) ========================= */
static constexpr int PIN_CS   = 21;  // ADS1220 CS
static constexpr int PIN_DRDY = 22;  // ADS1220 DRDY (active low)
static constexpr int PIN_SCLK = 18;  // VSPI SCLK
static constexpr int PIN_MISO = 19;  // VSPI MISO (DOUT)
static constexpr int PIN_MOSI = 23;  // VSPI MOSI (DIN)

/* ========================= ADS1220 Commands ========================= */
static constexpr uint8_t CMD_RESET     = 0x06;
static constexpr uint8_t CMD_STARTSYNC = 0x08;
static constexpr uint8_t CMD_RDATA     = 0x10;
static constexpr uint8_t CMD_RREG      = 0x20; // RREG | ((start<<2)|(num-1))
static constexpr uint8_t CMD_WREG      = 0x40; // WREG | ((start<<2)|(num-1))

/* ========================= User configuration =========================
   Choose ONE reference mode:

   1) INTERNAL reference (simple; not ratiometric):
      - Leave REFP0/REFN0 unconnected.
      - Keep ADS1220 AVDD/DVDD at 3V3.
      - Load cell can be excited at 5V (shared GND).
      - More drift if excitation supply moves.

   2) EXTERNAL_RATIOMETRIC reference (recommended):
      - Tie REFP0 to +Exc, REFN0 to −Exc of load cell.
      - Set EXCITATION_V to your actual excitation voltage (e.g., 5.000f).
      - Dramatically reduces drift/walking.
*/
enum class RefMode { INTERNAL, EXTERNAL_RATIOMETRIC };
static constexpr RefMode REF_MODE = RefMode::INTERNAL;   // <— change to EXTERNAL_RATIOMETRIC when you wire REFP0/REFN0

// If INTERNAL:
static constexpr float VREF_INTERNAL_V = 2.048f;

// If EXTERNAL_RATIOMETRIC:
static constexpr float EXCITATION_V     = 5.000f;  // set to your real excitation voltage

// PGA gain (1..128)
static int PGA_GAIN = 128;

// Output smoothing
static constexpr uint16_t AVG_SAMPLES       = 16;
static constexpr uint32_t PRINT_INTERVAL_MS = 100;

// Simple calibration storage
static float   slope_units_per_code = 0.0f;  // set after 'c' calibration
static int32_t tare_code            = 0;     // set by 't' (and by 'z')
static float   offset_units         = 0.0f;  // subtract from computed units (e.g., 0.400 for 400 g if units=kg)

// DRDY safety
static constexpr uint32_t DRDY_TIMEOUT_MS = 500;

/* ========================= Helpers ========================= */
uint8_t xfer(uint8_t b) { return SPI.transfer(b); }

void ads_cmd(uint8_t c) {
  digitalWrite(PIN_CS, LOW);
  xfer(c);
  digitalWrite(PIN_CS, HIGH);
}

void ads_wregs(uint8_t startReg, const uint8_t *vals, uint8_t n) {
  digitalWrite(PIN_CS, LOW);
  xfer(CMD_WREG | ((startReg << 2) | (n - 1)));
  for (uint8_t i = 0; i < n; ++i) xfer(vals[i]);
  digitalWrite(PIN_CS, HIGH);
}

void ads_rregs(uint8_t startReg, uint8_t *vals, uint8_t n) {
  digitalWrite(PIN_CS, LOW);
  xfer(CMD_RREG | ((startReg << 2) | (n - 1)));
  for (uint8_t i = 0; i < n; ++i) vals[i] = xfer(0x00);
  digitalWrite(PIN_CS, HIGH);
}

// Read one 24-bit signed conversion using RDATA, with DRDY wait + timeout
bool ads_read24(int32_t &code_out) {
  uint32_t t0 = millis();
  while (digitalRead(PIN_DRDY) != LOW) {
    if (millis() - t0 > DRDY_TIMEOUT_MS) return false;
    delayMicroseconds(50);
  }
  digitalWrite(PIN_CS, LOW);
  xfer(CMD_RDATA);
  uint32_t b0 = xfer(0x00);
  uint32_t b1 = xfer(0x00);
  uint32_t b2 = xfer(0x00);
  digitalWrite(PIN_CS, HIGH);

  uint32_t raw = (b0 << 16) | (b1 << 8) | b2;
  if (raw & 0x800000) raw |= 0xFF000000; // sign-extend 24->32
  code_out = (int32_t)raw;
  return true;
}

// Compute reference voltage based on mode
float current_vref() {
  if (REF_MODE == RefMode::INTERNAL) return VREF_INTERNAL_V;
  return EXCITATION_V; // when ratiometric, reference = excitation
}

// Convert ADC code to differential input volts @ ADC pins
float code_to_volts(int32_t code) {
  constexpr float FS = 8388608.0f; // 2^23
  return ( (float)code / FS ) * (current_vref() / (float)PGA_GAIN);
}

// Simple moving average (int32_t)
class SimpleAvg {
public:
  explicit SimpleAvg(size_t n): N(n), sum(0), idx(0), count(0) { buf = new int32_t[N](); }
  ~SimpleAvg(){ delete[] buf; }
  int32_t add(int32_t v){
    sum -= buf[idx];
    buf[idx] = v;
    sum += v;
    idx = (idx + 1) % N;
    if (count < N) count++;
    return (int32_t)(sum / (int32_t)count);
  }
private:
  size_t N, idx, count;
  int64_t sum;
  int32_t *buf;
};
SimpleAvg avg(AVG_SAMPLES);

/* ========================= ADS1220 configuration =========================
   Reg0: [MUX(4) | GAIN(3) | PGA_BYP(1)]
   Reg1: [DR(3) | MODE(2) | CM(1) | TS(1) | BCS(1)]
   Reg2: [VREF(2) | 50/60(2) | PSW(1) | IDAC(3)]
   Reg3: [I1MUX(3) | I2MUX(3) | DRDYM(1) | RESERVED(1)]
*/
void ads_init() {
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_DRDY, INPUT_PULLUP);

  SPI.begin(PIN_SCLK, PIN_MISO, PIN_MOSI, PIN_CS);
  // ADS1220 uses SPI Mode 1 (CPOL=0, CPHA=1)
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));

  delayMicroseconds(60);
  ads_cmd(CMD_RESET);
  delayMicroseconds(60);

  // --- Reg0: MUX=AIN0-AIN1 (0000), GAIN=128 (111), PGA enabled (0)
  uint8_t reg0 = (0b0000 << 4) | (0b111 << 1) | 0;

  // --- Reg1: DR=20SPS (000), MODE=normal (00), CM=1 (continuous), TS=0, BCS=0
  uint8_t reg1 = (0b000 << 5) | (0b00 << 3) | (1 << 2) | (0 << 1) | 0;

  // --- Reg2: VREF selection:
  // INTERNAL => VREF=00, 50/60Hz rejection=11, PSW=0, IDAC=000
  // EXTERNAL (REFP0/REFN0) => VREF=01, same rest
  uint8_t vref_bits = (REF_MODE == RefMode::INTERNAL) ? 0b00 : 0b01;
  uint8_t reg2 = (vref_bits << 6) | (0b11 << 4) | (0 << 3) | (0b000);

  // --- Reg3: I1MUX=000, I2MUX=000, DRDYM=0 (use DRDY pin)
  uint8_t reg3 = (0b000 << 5) | (0b000 << 2) | (0 << 1) | 0;

  uint8_t regs[4] = {reg0, reg1, reg2, reg3};
  ads_wregs(0x00, regs, 4);

  ads_cmd(CMD_STARTSYNC);  // start conversions

  PGA_GAIN = 128;
}

/* ========================= Serial UI =========================
   't' : tare (zero current average)
   'c' : one-point calibration (enter known units)
   'v' : view config and calibration
   'r' : single read
   'O' : set/read constant offset in current units (subtracts from display)
   'z' : zero at current load (keeps offset)
*/
void zeroAtCurrent() {
  if (slope_units_per_code == 0.0f) {
    Serial.println("Zero: calibrate first (press 'c').");
    return;
  }
  // units = slope*(code - tare) - offset  -> want 0 at current code
  int32_t acc = 0;
  const int N = 32;
  int32_t code;
  for (int i = 0; i < N; ++i) {
    if (!ads_read24(code)) { Serial.println("Zero: DRDY timeout."); return; }
    acc += code;
  }
  int32_t code_now = acc / N;
  tare_code = code_now - (int32_t)lroundf(offset_units / slope_units_per_code);
  Serial.printf("Zeroed: tare=%ld (offset=%.6f)\n", (long)tare_code, offset_units);
}

void handle_serial() {
  if (!Serial.available()) return;
  char ch = (char)Serial.read();

  if (ch == 't') {
    int32_t acc = 0, code = 0;
    const int N = 32;
    for (int i = 0; i < N; ++i) {
      if (!ads_read24(code)) { Serial.println("Tare: DRDY timeout."); return; }
      acc += code;
    }
    tare_code = (acc / N);
    Serial.printf("TARE set to code = %ld\n", (long)tare_code);
  }
  else if (ch == 'c') {
    Serial.println("Enter known load (in your desired units, e.g., kg or N): ");
    while (!Serial.available()) {}
    float known_units = Serial.parseFloat();

    int32_t acc = 0, code = 0;
    const int N = 64;
    for (int i = 0; i < N; ++i) {
      if (!ads_read24(code)) { Serial.println("Cal: DRDY timeout."); return; }
      acc += (code - tare_code);
    }
    int32_t avg_code = acc / N;
    if (fabs(known_units) > 1e-9f && avg_code != 0) {
      slope_units_per_code = known_units / (float)avg_code;
      Serial.printf("Calibration done. slope = %.9g units/code (avg_code=%ld)\n",
                    slope_units_per_code, (long)avg_code);
    } else {
      Serial.println("Invalid known load (zero?) — calibration skipped.");
    }
  }
  else if (ch == 'v') {
    uint8_t rb[4] = {0};
    ads_rregs(0x00, rb, 4);
    Serial.printf("Reg0=%02X Reg1=%02X Reg2=%02X Reg3=%02X\n", rb[0], rb[1], rb[2], rb[3]);
    Serial.printf("RefMode=%s, Vref=%.3f V, PGA=%d\n",
                  (REF_MODE==RefMode::INTERNAL?"INTERNAL":"EXTERNAL_RATIOMETRIC"),
                  current_vref(), PGA_GAIN);
    Serial.printf("tare=%ld, slope=%.9g units/code, offset=%.6f units\n",
                  (long)tare_code, slope_units_per_code, offset_units);
  }
  else if (ch == 'r') {
    int32_t code = 0;
    if (!ads_read24(code)) { Serial.println("Read: DRDY timeout."); return; }
    float volts = code_to_volts(code - tare_code);
    float units = (slope_units_per_code != 0.0f)
                  ? (slope_units_per_code * (code - tare_code) - offset_units)
                  : NAN;
    Serial.printf("Single: code=%ld, Vin=%.9f V, units=%s\n",
                  (long)code, volts,
                  (slope_units_per_code != 0.0f) ? String(units, 6).c_str() : "NA");
  }
  else if (ch == 'O') {
    Serial.println("Enter offset in CURRENT UNITS (positive to subtract). Press Enter to just read:");
    delay(10);
    unsigned long t0 = millis();
    while (!Serial.available() && millis() - t0 < 1500) {}
    if (Serial.available()) {
      float off = Serial.parseFloat();
      if (!isnan(off)) {
        offset_units = off;
        Serial.printf("Offset set to %.6f units\n", offset_units);
      }
    }
    Serial.printf("Offset is %.6f units\n", offset_units);
  }
  else if (ch == 'z') {
    zeroAtCurrent();
  }
}

/* ========================= Arduino ========================= */
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nADS1220 Load-cell Test (ESP32) — rewritten");

  // Wiring reminders:
  // INTERNAL ref:
  //   AVDD=3V3, DVDD=3V3, REFP0/REFN0 open, AIN0=+SIG, AIN1=-SIG.
  // EXTERNAL ratiometric:
  //   AVDD=3V3, DVDD=3V3, REFP0=+Exc, REFN0=-Exc (load-cell excitation).
  //   Set REF_MODE=EXTERNAL_RATIOMETRIC and EXCITATION_V accordingly.

  ads_init();

  // Read back registers
  uint8_t rb[4] = {0};
  ads_rregs(0x00, rb, 4);
  Serial.printf("Reg0=%02X Reg1=%02X Reg2=%02X Reg3=%02X\n", rb[0], rb[1], rb[2], rb[3]);
  Serial.println("Commands: 't' tare, 'c' calibrate, 'v' view, 'r' read, 'O' offset, 'z' zero@current");
}

void loop() {
  static uint32_t lastPrint = 0;

  handle_serial();

  int32_t code = 0;
  if (!ads_read24(code)) return;            // skip this loop on timeout
  int32_t code_z   = code - tare_code;
  int32_t code_avg = avg.add(code_z);

  uint32_t now = millis();
  if (now - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = now;

    float vin   = code_to_volts(code_avg);
    float units = (slope_units_per_code != 0.0f)
                  ? (slope_units_per_code * (float)code_avg - offset_units)
                  : NAN;

    Serial.printf("code_avg=%ld, Vin=%.9f V, units=%s\n",
                  (long)code_avg, vin,
                  (slope_units_per_code != 0.0f) ? String(units, 6).c_str() : "NA");
  }
}
