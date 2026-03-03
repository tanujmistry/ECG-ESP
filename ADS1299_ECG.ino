// ============================================================
//  ADS1299 ECG — ESP32 + NIELIT Board V1.1
//  FIXED: Proper gain, strong filtering, clean ECG output
// ============================================================
//
//  ── WIRING ───────────────────────────────────────────────
//  NIELIT Board      ESP32
//  DVDD         →    3.3V
//  G (GND)      →    GND
//  AVSS         →    GND   (short wire from G pin to AVSS pin!)
//  CLK          →    GPIO 18
//  MISO         →    GPIO 19
//  MOSI         →    GPIO 23
//  SCLK (CS)    →    GPIO 5
//  DRDY         →    GPIO 34
//  RST          →    GPIO 25
//  START        →    GPIO 26
//
//  ── ELECTRODES (top header) ──────────────────────────────
//  RED    → 1P    (Right Wrist, inner side)
//  YELLOW → 2P    (Left Wrist, inner side)
//  BLACK  → BIAS  (Right ankle or lower right belly)
// ============================================================

#include <SPI.h>

// ── PINS ─────────────────────────────────────────────────────
#define CS_PIN    5
#define DRDY_PIN  34
#define RST_PIN   25
#define START_PIN 26

// ── ADS1299 COMMANDS ─────────────────────────────────────────
#define CMD_SDATAC  0x11
#define CMD_RDATAC  0x10
#define CMD_WREG    0x40
#define CMD_RREG    0x20

// ── ADS1299 REGISTERS ────────────────────────────────────────
#define REG_ID         0x00
#define REG_CONFIG1    0x01
#define REG_CONFIG2    0x02
#define REG_CONFIG3    0x03
#define REG_CH1SET     0x05
#define REG_CH2SET     0x06
#define REG_CH3SET     0x07
#define REG_CH4SET     0x08
#define REG_CH5SET     0x09
#define REG_CH6SET     0x0A
#define REG_CH7SET     0x0B
#define REG_CH8SET     0x0C
#define REG_BIAS_SENSP 0x0D
#define REG_BIAS_SENSN 0x0E
#define REG_LOFF_STATP 0x12
#define REG_MISC1      0x15

// ── GAIN SETTING ─────────────────────────────────────────────
// If your signal is STILL too large/distorted, increase GAIN_CODE
// 0x00 = Gain 1   (for very large signals, motion artifact)
// 0x10 = Gain 2
// 0x20 = Gain 4
// 0x40 = Gain 8   ← try this first if still distorted
// 0x50 = Gain 12
// 0x60 = Gain 24  ← standard ECG (tiny ~1mV signal)
// Start with Gain 6 (0x30) as a middle ground:
#define GAIN_CODE 0x30   // Gain 6 — good starting point

// ── VREF & GAIN for µV conversion ────────────────────────────
#define VREF      4.5f
#define GAIN_VAL  6.0f   // Must match GAIN_CODE above!

// ── SPI ──────────────────────────────────────────────────────
SPISettings adsSPI(1000000, MSBFIRST, SPI_MODE1);

// ── FILTER STATES ────────────────────────────────────────────
// 4th-order cascade butterworth-style HP + LP via biquad IIR
// HP 0.5 Hz stage 1
float hp1_x1=0, hp1_x2=0, hp1_y1=0, hp1_y2=0;
// HP 0.5 Hz stage 2
float hp2_x1=0, hp2_x2=0, hp2_y1=0, hp2_y2=0;
// LP 40 Hz stage 1
float lp1_x1=0, lp1_x2=0, lp1_y1=0, lp1_y2=0;
// LP 40 Hz stage 2
float lp2_x1=0, lp2_x2=0, lp2_y1=0, lp2_y2=0;
// Notch 50 Hz
float n_x1=0, n_x2=0, n_y1=0, n_y2=0;
// DC blocker
float dc_avg = 0;

// SPS
const int SPS = 250;

// ============================================================
//  SPI HELPERS
// ============================================================
void adsSendCmd(byte cmd) {
  SPI.beginTransaction(adsSPI);
  digitalWrite(CS_PIN, LOW);  delayMicroseconds(10);
  SPI.transfer(cmd);          delayMicroseconds(10);
  digitalWrite(CS_PIN, HIGH); SPI.endTransaction(); delay(2);
}

void adsWriteReg(byte reg, byte val) {
  SPI.beginTransaction(adsSPI);
  digitalWrite(CS_PIN, LOW);  delayMicroseconds(10);
  SPI.transfer(CMD_WREG | reg);
  SPI.transfer(0x00);
  SPI.transfer(val);          delayMicroseconds(10);
  digitalWrite(CS_PIN, HIGH); SPI.endTransaction(); delay(2);
}

byte adsReadReg(byte reg) {
  byte v;
  SPI.beginTransaction(adsSPI);
  digitalWrite(CS_PIN, LOW);  delayMicroseconds(10);
  SPI.transfer(CMD_RREG | reg);
  SPI.transfer(0x00);
  v = SPI.transfer(0x00);    delayMicroseconds(10);
  digitalWrite(CS_PIN, HIGH); SPI.endTransaction(); delay(2);
  return v;
}

// ============================================================
//  ADS1299 INIT
// ============================================================
bool adsInit() {
  Serial.println("[INIT] Resetting ADS1299...");

  digitalWrite(START_PIN, LOW);
  digitalWrite(CS_PIN, HIGH);
  delay(100);

  // Full hardware reset
  digitalWrite(RST_PIN, LOW);  delay(500);
  digitalWrite(RST_PIN, HIGH); delay(500);

  adsSendCmd(CMD_SDATAC);
  delay(100);

  // Read and verify chip ID
  byte id = adsReadReg(REG_ID);
  Serial.print("[INIT] Chip ID = 0x"); Serial.println(id, HEX);

  if (id == 0xFF || id == 0x00) {
    Serial.println("[ERROR] Bad ID! SPI wiring problem.");
    return false;
  }
  Serial.println("[INIT] ADS1299 found OK");

  // CONFIG1: 250 SPS, high-res
  adsWriteReg(REG_CONFIG1, 0x96);

  // CONFIG2: normal operation, no test signal
  adsWriteReg(REG_CONFIG2, 0xC0);

  // CONFIG3: internal reference ON, BIAS buffer ON
  adsWriteReg(REG_CONFIG3, 0xEC);
  delay(300);  // CRITICAL — Vref must settle!
  Serial.println("[INIT] Vref settled");

  // Channels: GAIN_CODE | 0x00 (normal input)
  for (byte r = REG_CH1SET; r <= REG_CH8SET; r++) {
    adsWriteReg(r, GAIN_CODE);
    delay(2);
  }
  Serial.print("[INIT] All channels set, gain code = 0x");
  Serial.println(GAIN_CODE, HEX);

  // BIAS
  adsWriteReg(REG_BIAS_SENSP, 0xFF);
  adsWriteReg(REG_BIAS_SENSN, 0xFF);

  // MISC1: ECG differential mode (SRB1 off)
  adsWriteReg(REG_MISC1, 0x00);

  Serial.println("[INIT] Done.");
  return true;
}

// ============================================================
//  READ 8 CHANNELS
// ============================================================
void adsReadData(long* ch) {
  byte raw[27];
  SPI.beginTransaction(adsSPI);
  digitalWrite(CS_PIN, LOW);  delayMicroseconds(5);
  for (int i = 0; i < 27; i++) raw[i] = SPI.transfer(0x00);
  delayMicroseconds(5);
  digitalWrite(CS_PIN, HIGH); SPI.endTransaction();

  for (int i = 0; i < 8; i++) {
    int b = 3 + i*3;
    long v = ((long)raw[b]<<16)|((long)raw[b+1]<<8)|raw[b+2];
    if (v & 0x800000) v |= 0xFF000000;
    ch[i] = v;
  }
}

// ============================================================
//  CONVERT TO µV
// ============================================================
float toUV(long raw) {
  return (float)raw * (2.0f * VREF) / (GAIN_VAL * 16777216.0f) * 1000000.0f;
}

// ============================================================
//  FILTERS  (all designed for 250 SPS)
// ============================================================

// ── DC Blocker (removes any constant offset) ─────────────────
float dcBlock(float x) {
  dc_avg = 0.9990f * dc_avg + 0.001f * x;
  return x - dc_avg;
}

// ── Biquad IIR helper ────────────────────────────────────────
float biquad(float x, float b0, float b1, float b2,
             float a1, float a2,
             float &x1, float &x2, float &y1, float &y2) {
  float y = b0*x + b1*x1 + b2*x2 - a1*y1 - a2*y2;
  x2=x1; x1=x; y2=y1; y1=y;
  return y;
}

// ── High-Pass 0.5 Hz Butterworth 2nd order ─────────────────
// Pre-computed coefficients for Fs=250, Fc=0.5 Hz
float highPass(float x) {
  // Stage 1
  float y = biquad(x,
    0.99688f, -1.99376f, 0.99688f,  // b0,b1,b2
   -1.99374f, 0.99378f,             // a1,a2
    hp1_x1, hp1_x2, hp1_y1, hp1_y2);
  // Stage 2 (cascade for steeper roll-off)
  y = biquad(y,
    0.99688f, -1.99376f, 0.99688f,
   -1.99374f, 0.99378f,
    hp2_x1, hp2_x2, hp2_y1, hp2_y2);
  return y;
}

// ── Low-Pass 40 Hz Butterworth 2nd order ────────────────────
// Pre-computed coefficients for Fs=250, Fc=40 Hz
float lowPass(float x) {
  // Stage 1
  float y = biquad(x,
    0.13672f, 0.27344f, 0.13672f,   // b0,b1,b2
   -0.75520f, 0.30208f,             // a1,a2
    lp1_x1, lp1_x2, lp1_y1, lp1_y2);
  // Stage 2
  y = biquad(y,
    0.13672f, 0.27344f, 0.13672f,
   -0.75520f, 0.30208f,
    lp2_x1, lp2_x2, lp2_y1, lp2_y2);
  return y;
}

// ── Notch 50 Hz IIR ─────────────────────────────────────────
float notch50(float x) {
  // Notch at 50Hz, Fs=250, bandwidth ~2Hz, r=0.98
  const float r  = 0.98f;
  const float c2 = cosf(2.0f * 3.14159f * 50.0f / 250.0f); // cos(2π×0.2) = cos(72°)
  return biquad(x,
    1.0f, -2.0f*c2, 1.0f,
   -2.0f*r*c2, r*r,
    n_x1, n_x2, n_y1, n_y2);
}

// ── Full pipeline ────────────────────────────────────────────
float processSignal(float rawUV) {
  float y = dcBlock(rawUV);   // Step 1: remove DC offset
  y = highPass(y);            // Step 2: remove baseline wander
  y = notch50(y);             // Step 3: remove 50Hz power line
  y = lowPass(y);             // Step 4: smooth noise
  return y;
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println("\n============================================");
  Serial.println("  ADS1299 ECG  —  NIELIT Board + ESP32");
  Serial.println("============================================");

  pinMode(CS_PIN,    OUTPUT);
  pinMode(RST_PIN,   OUTPUT);
  pinMode(START_PIN, OUTPUT);
  pinMode(DRDY_PIN,  INPUT);

  digitalWrite(CS_PIN,    HIGH);
  digitalWrite(RST_PIN,   HIGH);
  digitalWrite(START_PIN, LOW);
  delay(200);

  SPI.begin();
  delay(100);

  bool ok = adsInit();
  if (!ok) {
    while (true) {
      Serial.println("[HALT] Fix SPI wiring and reset ESP32");
      delay(3000);
    }
  }

  delay(100);
  digitalWrite(START_PIN, HIGH);
  delay(10);
  adsSendCmd(CMD_RDATAC);
  delay(10);

  Serial.println("[RUN] Streaming. Format: raw,uV,filtered");
  Serial.println("--------------------------------------------");
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  if (digitalRead(DRDY_PIN) == LOW) {
    long rawData[8];
    adsReadData(rawData);

    float rawUV    = toUV(rawData[0]);
    float filtered = processSignal(rawUV);

    // Format: raw_counts , raw_microvolts , filtered_microvolts
    Serial.print(rawData[0]);
    Serial.print(",");
    Serial.print(rawUV, 1);
    Serial.print(",");
    Serial.println(filtered, 1);
  }
}
