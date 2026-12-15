/*
 * ESP32-U4WDH  +  RTL8201F RMII PHY  +  AD5667BRMZ (dual 16-bit I2C DAC)
 *              +  ADS1119 (4-channel 16-bit I2C ADC)
 *
 *   DAC channel A (VOUTA) -> Vprog
 *   DAC channel B (VOUTB) -> Iprog
 *   
 *   ADC AIN0 -> Vmon (voltage monitor)
 *   ADC AIN1 -> Imon (current monitor)
 *
 *   GPIO13            <-  CC  (Constant Current status from the supply)
 *   GPIO4             <-  OT  (OverTemp status from the supply)
 *
 * Interfaces:
 *   - HTTP  : port 80    -> small control panel
 *   - SCPI  : port 5025  -> raw TCP socket (LXI "SCPI-RAW"), one command per line
 *
 * Network: STATIC 192.168.1.215 
 *
 * PlatformIO, board "ESP32 Dev Module".
 *
 * 1.5.1  - ADS1119 on its external 5.000 V reference (AVDD 5.2 V), monitors
 *          wired 1:1; ADC reference calibratable with CAL:AREF
 * 1.5.0  - Vmon / Imon read back through the ADS1119 (non-blocking)
 *        - Delta Elektronika model selection; scaling follows the model
 *        - CC shown as a green LED, OT as a red LED in the web UI
 *        - Ethernet code unchanged from 1.4.0
 *              
 */

#include <Arduino.h>
#include <ETH.h>
#include <Wire.h>
#include <WiFi.h>          // only for WiFiServer/WiFiClient types (radio stays off)
#include <WebServer.h>
#include <Preferences.h>

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #include <esp_eth.h>     // PHY register access - see section 5a
#endif

// ---------------------------------------------------------------------------
// 1. Pin map
// ---------------------------------------------------------------------------
// RMII data pins are FIXED in the ESP32 silicon and match your schematic:
//   TXD0=19  TXD1=22  TX_EN=21  RXD0=25  RXD1=26  CRS_DV=27
// Only MDC/MDIO/clock/reset are free choices.
#define ETH_MDC_PIN     23
#define ETH_MDIO_PIN    18
#define ETH_PHY_ADDR     0          // verified: MDIO reads succeed at address 0
#define ETH_RST_PIN     -1          // PHY nRST hard-wired on this board

// Status inputs from the Delta supply. See NOTE 12 before trusting these.
//   CC = Constant Current: the supply is regulating current, not voltage.
//        Normal operating information, not a fault.
//   OT = OverTemp: thermal protection. A FAULT. Treat it as an alarm.
// Delta status outputs are ACTIVE HIGH (logic 1 = 5 V through 500 ohm), so
// the polarity flags below are correct for a direct or divided connection.
#define PIN_CC           13         // also MTCK; no boot strapping function
#define PIN_OT            4         // no boot strapping function
#define CC_ACTIVE_LOW     0
#define OT_ACTIVE_LOW     0

#define STATUS_DEBOUNCE_MS  25      // both signals are slow; 25 ms is generous

// ---------------------------------------------------------------------------
// 1a. RMII 50 MHz reference clock  
// ---------------------------------------------------------------------------
// the ESP32 generates the 50 MHz RMII reference on GPIO0 and it is
// wired to PHY pin 32 (CKXTAL2), NOT pin 15 (TXC) !!!!!
// 
#define ETH_CLK_MODE    ETH_CLOCK_GPIO0_OUT

// ---------------------------------------------------------------------------
// 1b. RMII RX timing fix  --  REQUIRED, see NOTE 1
// ---------------------------------------------------------------------------
#define RMSR_PAGE          7
#define RMSR_REG          16
#define RMSR_VALUE    0x0F2A       // rx_offset = 2 (default 15 receives nothing)
#define RMSR_SETTLE_MS   200       // REQUIRED

// Static network configuration
#define NET_IP          192,168,1,215
#define NET_GATEWAY     192,168,1,1
#define NET_MASK        255,255,255,0
#define NET_DNS         192,168,1,1

// I2C: package pin 12 = 32K_XP = GPIO32 = SDA, pin 13 = 32K_XN = GPIO33 = SCL
#define I2C_SDA_PIN     32
#define I2C_SCL_PIN     33
#define I2C_FREQ_HZ     100000UL
#define I2C_TIMEOUT_MS  50

// ---------------------------------------------------------------------------
// 2. AD5667 definitions
// ---------------------------------------------------------------------------
// 7-bit address = 00011 A1 A0 (datasheet Table 7):
//   ADDR -> VDD = 0x0C, open = 0x0E, GND = 0x0F
#define AD5667_I2C_ADDR   0x0F

#define AD5667_CMD_WRITE_UPDATE   (0x03 << 3)
#define AD5667_CMD_POWER          (0x04 << 3)
#define AD5667_CMD_RESET          (0x05 << 3)
#define AD5667_CMD_LDAC           (0x06 << 3)
#define AD5667_CH_A               0x00
#define AD5667_CH_B               0x01
#define AD5667_CH_ALL             0x07

#define CH_VPROG   AD5667_CH_A
#define CH_IPROG   AD5667_CH_B

// ---------------------------------------------------------------------------
// 2a. ADS1119 definitions (TI datasheet, "Command Definitions" / registers)
// ---------------------------------------------------------------------------
#define ADS1119_I2C_ADDR  0x40

#define ADS1119_CMD_RESET       0x06
#define ADS1119_CMD_START       0x08      // START/SYNC
#define ADS1119_CMD_RDATA       0x10
#define ADS1119_CMD_RREG_STATUS 0x24      // RREG, register 1
#define ADS1119_CMD_WREG        0x40      // only the config register is writable
#define ADS1119_STATUS_DRDY     0x80

// Config register: MUX[7:5] GAIN[4] DR[3:2] CM[1] VREF[0]
#define ADS1119_MUX_AIN0_AGND   0x3       // 011 -> Vmon
#define ADS1119_MUX_AIN1_AGND   0x4       // 100 -> Imon
#define ADS1119_DR_20SPS        0x0       // 20 SPS: rejects 50 Hz and 60 Hz

// How the 0..5 V monitors reach the ADC - see NOTE 13.
// This board: AVDD = 5.2 V, external 5.000 V reference on REFP (REFN = AGND),
// Vmon / Imon connected 1:1. Full scale is therefore 0..5.000 V.
#define ADS1119_VREF_EXTERNAL   1         // 0 = internal 2.048 V, 1 = REFP/REFN
#define ADS1119_EXT_VREF_V      5.000f    // default for CAL:AREF
#define MON_DIVIDER_DEFAULT     1.0f      // monitor volts per ADC-pin volt (CAL:MDIV)

#define ADS_CONV_MS        55     // single-shot at 20 SPS: 50 ms plus margin
#define ADS_POLL_MS         5     // DRDY poll spacing while waiting
#define ADS_TIMEOUT_MS    250     // no DRDY by then = fault
#define ADS_RETRY_MS     1000     // retry interval after a fault
#define MON_STALE_MS     1000     // older readings are not shown

// ---------------------------------------------------------------------------
// 3. Power supply models and scaling
// ---------------------------------------------------------------------------
// Delta Elektronika analog interface. SM800, SM1500, ES150 and ES300 have it
// built in; SM3300, SM6K and SM15K need the INT MOD ANA module. All levels are
// standardized on 5 V:
//   Vprog, Iprog : 0..5 V -> 0..rated V, 0..rated A
//   Vmon         : 0..5 V -> 0..rated V
//   Imon         : 0..5 V -> 0..rated A     (CP models: -5..+5 V, NOTE 14)
// Ratings: single-unit models in the product selector on deltaelektronika.com
// (checked September 2026). Series/parallel combinations: use CUSTOM.
#define PROG_FS_V   5.0f      // programming input for 100 %
#define MON_FS_V    5.0f      // monitor output at 100 %

#define PSU_AR   0x01         // autoranging
#define PSU_CP   0x02         // bidirectional, constant power
#define PSU_ANA  0x04         // needs INT MOD ANA, set to the 0-5 V range

struct PsuModel {
  const char *id;       // as Delta writes it; stored in NVS by this name
  const char *series;
  float       vNom;     // V at 5 V programming
  float       iNom;     // A at 5 V programming
  uint16_t    pNom;     // W, for information
  uint8_t     flags;
};

static const PsuModel PSU_MODELS[] = {
  // id               series      V        A       W      flags
  { "ES015-10",      "ES150",    15.0f,  10.0f,    150, 0                },
  { "ES030-5",       "ES150",    30.0f,   5.0f,    150, 0                },
  { "ES075-2",       "ES150",    75.0f,   2.0f,    150, 0                },
  { "ES0300-0.45",   "ES150",   300.0f,  0.45f,    150, 0                },
  { "ES030-10",      "ES300",    30.0f,  10.0f,    300, 0                },
  { "SM7.5-80",      "SM800",     7.5f,  80.0f,    600, 0                },
  { "SM18-50",       "SM800",    18.0f,  50.0f,    900, 0                },
  { "SM70-AR-24",    "SM800",    70.0f,  24.0f,    840, PSU_AR           },
  { "SM400-AR-4",    "SM800",   400.0f,   4.0f,    800, PSU_AR           },
  { "SM15-100",      "SM1500",   15.0f, 100.0f,   1500, 0                },
  { "SM35-45",       "SM1500",   35.0f,  45.0f,   1575, 0                },
  { "SM52-30",       "SM1500",   52.0f,  30.0f,   1560, 0                },
  { "SM52-AR-60",    "SM1500",   52.0f,  60.0f,   1560, PSU_AR           },
  { "SM70-22",       "SM1500",   70.0f,  22.0f,   1540, 0                },
  { "SM120-13",      "SM1500",  120.0f,  13.0f,   1560, 0                },
  { "SM300-5",       "SM1500",  300.0f,   5.0f,   1500, 0                },
  { "SM400-AR-8",    "SM1500",  400.0f,   8.0f,   1600, PSU_AR           },
  { "SM18-220",      "SM3300",   18.0f, 220.0f,   3300, PSU_ANA          },
  { "SM66-AR-110",   "SM3300",   66.0f, 110.0f,   3300, PSU_ANA | PSU_AR },
  { "SM100-AR-75",   "SM3300",  100.0f,  75.0f,   3300, PSU_ANA | PSU_AR },
  { "SM330-AR-22",   "SM3300",  330.0f,  22.0f,   3300, PSU_ANA | PSU_AR },
  { "SM660-AR-11",   "SM3300",  660.0f,  11.0f,   3300, PSU_ANA | PSU_AR },
  { "SM40-CP-450",   "SM6K",     40.0f, 450.0f,   6000, PSU_ANA | PSU_CP },
  { "SM75-CP-250",   "SM6K",     75.0f, 250.0f,   6000, PSU_ANA | PSU_CP },
  { "SM330-CP-55",   "SM6K",    330.0f,  55.0f,   6000, PSU_ANA | PSU_CP },
  { "SM1000-CP-18",  "SM6K",   1000.0f,  18.0f,   6000, PSU_ANA | PSU_CP },
  { "SM70-CP-450",   "SM15K",    70.0f, 450.0f,  15000, PSU_ANA | PSU_CP },
  { "SM210-CP-150",  "SM15K",   210.0f, 150.0f,  15000, PSU_ANA | PSU_CP },
  { "SM500-CP-90",   "SM15K",   500.0f,  90.0f,  15000, PSU_ANA | PSU_CP },
  { "SM1000-CP-45",  "SM15K",  1000.0f,  45.0f,  15000, PSU_ANA | PSU_CP },
  { "SM1500-CP-30",  "SM15K",  1500.0f,  30.0f,  15000, PSU_ANA | PSU_CP },
};
static const int PSU_COUNT = (int)(sizeof(PSU_MODELS) / sizeof(PSU_MODELS[0]));
#define PSU_CUSTOM  -1

// Compiled-in ceilings for the editable values.
#define MAX_CUSTOM_V  1500.0f
#define MAX_CUSTOM_I  2000.0f
#define MAX_VREF         5.5f
#define MIN_AREF         0.75f    // ADS1119 minimum differential reference
#define MAX_AREF         5.5f     // and it may not exceed AVDD (5.2 V here)
#define MAX_MON_DIV     20.0f

struct Cal {
  float vref;      // external reference voltage on the AD5667 VREF pin
  float aref;      // external reference voltage on the ADS1119 REFP pin
  float monDiv;    // monitor-output volts per ADC-pin volt (front-end divider)
  float customV;   // rated V of the CUSTOM entry
  float customI;   // rated A of the CUSTOM entry
};
Cal cal = { 5.000f, ADS1119_EXT_VREF_V, MON_DIVIDER_DEFAULT, 60.0f, 10.0f };
int psuIndex = PSU_CUSTOM;

Preferences prefs;

const char *psuId()     { return psuIndex == PSU_CUSTOM ? "CUSTOM" : PSU_MODELS[psuIndex].id; }
const char *psuSeries() { return psuIndex == PSU_CUSTOM ? "Custom" : PSU_MODELS[psuIndex].series; }
float    psuNomV()      { return psuIndex == PSU_CUSTOM ? cal.customV : PSU_MODELS[psuIndex].vNom; }
float    psuNomI()      { return psuIndex == PSU_CUSTOM ? cal.customI : PSU_MODELS[psuIndex].iNom; }
uint16_t psuNomP()      { return psuIndex == PSU_CUSTOM ? 0 : PSU_MODELS[psuIndex].pNom; }
uint8_t  psuFlags()     { return psuIndex == PSU_CUSTOM ? 0 : PSU_MODELS[psuIndex].flags; }

// DAC output at code 65535 (AD5667 transfer function: VREF * D / 65536).
float dacTopVolts() { return cal.vref * 65535.0f / 65536.0f; }

// Setpoint that DAC code 65535 produces on the selected model.
float psuFullV() { return psuNomV() * dacTopVolts() / PROG_FS_V; }
float psuFullI() { return psuNomI() * dacTopVolts() / PROG_FS_V; }

// Highest setpoint accepted: the rating, or less when VREF cannot reach 5 V.
// The 0.05 % window absorbs the 65535/65536 step at VREF = 5.000 V.
static float limitOf(float nom, float full) { return (full >= nom * 0.9995f) ? nom : full; }
float psuLimitV() { return limitOf(psuNomV(), psuFullV()); }
float psuLimitI() { return limitOf(psuNomI(), psuFullI()); }

// ---------------------------------------------------------------------------
// 4. State
// ---------------------------------------------------------------------------
uint16_t codeV = 0, codeI = 0;
bool     outputEnabled  = false;
bool     dacOk          = false;

// Status inputs, debounced in loop().
bool     ccActive = false, otActive = false;
uint32_t otTrippedAtMs = 0;     // 0 = never seen since boot
uint32_t otTripCount   = 0;

// Monitor read-back, updated by adsPoll().
struct MonReading {
  int16_t  raw;       // ADS1119 output code
  float    pinV;      // volts at the ADC pin
  float    monVolts;  // volts at the supply's monitor output
  bool     clipped;   // ADC at full scale: the real value is higher
  uint32_t atMs;      // 0 = never read
};
MonReading rbV = {}, rbI = {};
bool       adsOk     = false;
uint32_t   adsErrors = 0;

volatile bool     ethLinkUp      = false;
volatile uint32_t ethLinkChanges = 0;
volatile uint32_t ethLastChangeMs = 0;
volatile bool     ethNeedIpConfig = true;
volatile bool     ethNeedRmsr     = false;
uint32_t          rmsrApplyCount  = 0;
uint32_t          rmsrLastReadback = 0xFFFFFFFFUL;

WebServer  http(80);
WiFiServer scpiServer(5025);
WiFiClient scpiClient;
String     scpiLine;

#define ERRQ_LEN 8
String errQ[ERRQ_LEN];
uint8_t errHead = 0, errCount = 0;

void pushError(int code, const char *msg) {
  if (errCount == ERRQ_LEN) return;
  errQ[(errHead + errCount) % ERRQ_LEN] = String(code) + ",\"" + msg + "\"";
  errCount++;
}
String popError() {
  if (errCount == 0) return "0,\"No error\"";
  String s = errQ[errHead];
  errHead = (errHead + 1) % ERRQ_LEN;
  errCount--;
  return s;
}

// ---------------------------------------------------------------------------
// 4a. Status inputs
// ---------------------------------------------------------------------------
// Read raw and apply the configured polarity. "true" always means the
// condition is ASSERTED, whatever the electrical level is.
static bool readStatusPin(uint8_t pin, bool activeLow) {
  int lvl = digitalRead(pin);
  return activeLow ? (lvl == LOW) : (lvl == HIGH);
}

void pollStatusInputs() {
  static uint32_t ccChangedAt = 0, otChangedAt = 0;
  static bool     ccRaw = false, otRaw = false;
  static bool     init = false;

  bool cc = readStatusPin(PIN_CC, CC_ACTIVE_LOW);
  bool ot = readStatusPin(PIN_OT, OT_ACTIVE_LOW);
  uint32_t now = millis();

  if (!init) {                       // adopt the level at boot without a delay
    ccRaw = ccActive = cc;
    otRaw = otActive = ot;
    ccChangedAt = otChangedAt = now;
    init = true;
    if (otActive) { otTrippedAtMs = now; otTripCount = 1; }
    return;
  }

  if (cc != ccRaw) { ccRaw = cc; ccChangedAt = now; }
  else if (cc != ccActive && (now - ccChangedAt) >= STATUS_DEBOUNCE_MS) {
    ccActive = cc;
    Serial.printf("[stat] CC %s\n", ccActive ? "ACTIVE" : "clear");
  }

  if (ot != otRaw) { otRaw = ot; otChangedAt = now; }
  else if (ot != otActive && (now - otChangedAt) >= STATUS_DEBOUNCE_MS) {
    otActive = ot;
    if (otActive) {
      otTrippedAtMs = now;
      otTripCount++;
      Serial.printf("[stat] *** OVERTEMP ASSERTED *** (trip #%u)\n",
                    (unsigned)otTripCount);
      pushError(-203, "OverTemp asserted by the supply");
    } else {
      Serial.println("[stat] overtemp cleared");
    }
  }
}

// ---------------------------------------------------------------------------
// 5. DAC access
// ---------------------------------------------------------------------------
bool dacCmd(uint8_t cmdByte, uint8_t msb, uint8_t lsb, const char *what) {
  Wire.beginTransmission(AD5667_I2C_ADDR);
  Wire.write(cmdByte);
  Wire.write(msb);
  Wire.write(lsb);
  bool ok = (Wire.endTransmission() == 0);
  dacOk = ok;
  if (!ok) pushError(-240, what);
  return ok;
}

bool dacWriteRaw(uint8_t channel, uint16_t code) {
  return dacCmd(AD5667_CMD_WRITE_UPDATE | channel,
                (uint8_t)(code >> 8), (uint8_t)(code & 0xFF),
                "Hardware error: AD5667 NACK on write");
}

// DB0 = 1 -> full power-on-reset equivalent. ~5 us settling required.
bool dacReset() {
  bool ok = dacCmd(AD5667_CMD_RESET, 0x00, 0x01,
                   "Hardware error: AD5667 NACK on reset");
  delayMicroseconds(20);
  return ok;
}

// LDAC register DB1:DB0 = 1 for both channels. LDAC is tied high on this board.
bool dacLdacAlwaysUpdate() {
  return dacCmd(AD5667_CMD_LDAC, 0x00, 0x03,
                "Hardware error: AD5667 NACK on LDAC setup");
}

bool dacPower(bool on) {
  uint8_t lsb = on ? 0x03 : (0x01 << 4) | 0x03;
  return dacCmd(AD5667_CMD_POWER, 0x00, lsb,
                "Hardware error: AD5667 NACK on power command");
}

uint16_t valueToCode(float value, float fullScale) {
  if (fullScale <= 0) return 0;
  float f = value / fullScale;
  if (f < 0)   f = 0;
  if (f > 1.0) f = 1.0;
  return (uint16_t)lroundf(f * 65535.0f);
}
float codeToValue(uint16_t code, float fullScale) {
  return (float)code * fullScale / 65535.0f;
}
// Deliberate 65536 here against 65535 above: the AD5667 transfer function is
// VREF * D / 65536, while psuFullV() is DEFINED as the setpoint at code 65535.
float codeToVolts(uint16_t code) {
  return cal.vref * (float)code / 65536.0f;
}

void setVprog(float v) { codeV = valueToCode(v, psuFullV()); dacWriteRaw(CH_VPROG, codeV); }
void setIprog(float i) { codeI = valueToCode(i, psuFullI()); dacWriteRaw(CH_IPROG, codeI); }

// Largest raw code allowed: the one that programs 100 %. Keeps RAW writes from
// driving the supply past its rating when VREF is above 5 V.
uint16_t maxCodeV() { return valueToCode(psuNomV(), psuFullV()); }
uint16_t maxCodeI() { return valueToCode(psuNomI(), psuFullI()); }

// Output OFF and both setpoints 0. Power-down first, so the outputs are pulled
// to GND through 1k even if the zero write that follows is lost.
bool outputSafeZero() {
  outputEnabled = false;
  bool ok = dacPower(false);
  codeV = codeI = 0;
  ok = dacWriteRaw(AD5667_CH_ALL, 0) && ok;
  dacOk = ok;
  return ok;
}

// ---------------------------------------------------------------------------
// 5a. PHY register access
// ---------------------------------------------------------------------------
// Page select and access happen in ONE call with no gap: the ESP-IDF link timer
// polls every ~2 s and the RTL8201 driver resets page select to 0 after its own
// accesses, so separate operations silently hit page 0 instead.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static bool phyRawWrite(esp_eth_handle_t h, uint32_t reg, uint32_t val) {
  esp_eth_phy_reg_rw_data_t d;
  d.reg_addr = reg; d.reg_value_p = &val;
  return esp_eth_ioctl(h, ETH_CMD_WRITE_PHY_REG, &d) == ESP_OK;
}
static bool phyRawRead(esp_eth_handle_t h, uint32_t reg, uint32_t *val) {
  esp_eth_phy_reg_rw_data_t d;
  d.reg_addr = reg; d.reg_value_p = val;
  return esp_eth_ioctl(h, ETH_CMD_READ_PHY_REG, &d) == ESP_OK;
}
#endif

uint32_t phyReadRmsr() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_eth_handle_t h = ETH.handle();
  if (!h) return 0xFFFFFFFFUL;
  uint32_t val = 0xFFFFFFFFUL;
  phyRawWrite(h, 31, RMSR_PAGE);
  phyRawRead (h, RMSR_REG, &val);
  phyRawWrite(h, 31, 0);
  return val;
#else
  return 0xFFFFFFFFUL;
#endif
}

// THE ETHERNET FIX. Caller must wait RMSR_SETTLE_MS afterwards - see NOTE 1.
uint32_t phyApplyRmsr() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_eth_handle_t h = ETH.handle();
  if (!h) return 0xFFFFFFFFUL;
  uint32_t back = 0xFFFFFFFFUL;
  phyRawWrite(h, 31, RMSR_PAGE);
  phyRawWrite(h, RMSR_REG, RMSR_VALUE);
  phyRawRead (h, RMSR_REG, &back);
  phyRawWrite(h, 31, 0);
  rmsrApplyCount++;
  rmsrLastReadback = back;
  return back;
#else
  return 0xFFFFFFFFUL;
#endif
}

void phyReportRmsr(uint32_t v, const char *tag) {
  if (v == 0xFFFFFFFFUL) {
    Serial.printf("[phy] %s: RMSR unavailable (core 2.x, or no PHY handle)\n", tag);
    return;
  }
  Serial.printf("[phy] %s: RMSR = 0x%04X  clkdir=%s  tx_off=%u  rx_off=%u\n",
                tag, (unsigned)(v & 0xFFFF),
                (v & (1u << 12)) ? "INPUT" : "OUTPUT",
                (unsigned)((v >> 8) & 0x0F), (unsigned)((v >> 4) & 0x0F));
  uint32_t rx = (v >> 4) & 0x0F;
  if (rx != ((RMSR_VALUE >> 4) & 0x0F))
    Serial.printf("[phy] WARNING: rx_off is %u, expected %u. Reception will "
                  "probably not work.\n",
                  (unsigned)rx, (unsigned)((RMSR_VALUE >> 4) & 0x0F));
}

// ---------------------------------------------------------------------------
// 5b. ADC access (ADS1119): non-blocking, single-shot, AIN0 and AIN1 in turn
// ---------------------------------------------------------------------------
// One conversion per call chain, never a delay in loop(). Each channel gets a
// fresh reading about every 120 ms.
enum AdsPhase { ADS_PHASE_IDLE, ADS_PHASE_CONVERTING };
static AdsPhase adsPhase      = ADS_PHASE_IDLE;
static uint8_t  adsChannel    = 0;          // 0 = AIN0 (Vmon), 1 = AIN1 (Imon)
static uint32_t adsPhaseMs    = 0;
static uint32_t adsLastPollMs = 0;

static bool adsWrite(uint8_t cmd) {
  Wire.beginTransmission(ADS1119_I2C_ADDR);
  Wire.write(cmd);
  return Wire.endTransmission() == 0;
}
static bool adsWrite(uint8_t cmd, uint8_t data) {
  Wire.beginTransmission(ADS1119_I2C_ADDR);
  Wire.write(cmd);
  Wire.write(data);
  return Wire.endTransmission() == 0;
}
// Command byte, repeated start, then read n bytes (RREG and RDATA frames).
static bool adsRead(uint8_t cmd, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(ADS1119_I2C_ADDR);
  Wire.write(cmd);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)ADS1119_I2C_ADDR, (int)n) != n) return false;
  for (uint8_t k = 0; k < n; k++) buf[k] = (uint8_t)Wire.read();
  return true;
}

float adsVrefVolts() { return ADS1119_VREF_EXTERNAL ? cal.aref : 2.048f; }

static uint8_t adsConfigFor(uint8_t ch) {
  uint8_t mux = (ch == 0) ? ADS1119_MUX_AIN0_AGND : ADS1119_MUX_AIN1_AGND;
  return (uint8_t)((mux << 5)                     // input
                   | (0 << 4)                     // gain 1
                   | (ADS1119_DR_20SPS << 2)      // data rate
                   | (0 << 1)                     // single-shot
                   | (ADS1119_VREF_EXTERNAL ? 1 : 0));
}

static void adsFail(const char *where) {
  adsErrors++;
  if (adsOk) {                        // report the transition, not every retry
    pushError(-242, "Hardware error: ADS1119 not responding");
    Serial.printf("[adc] ADS1119 lost (%s)\n", where);
  }
  adsOk      = false;
  adsPhase   = ADS_PHASE_IDLE;
  adsPhaseMs = millis();
}

static void adsStart() {
  if (!adsWrite(ADS1119_CMD_WREG, adsConfigFor(adsChannel)) ||
      !adsWrite(ADS1119_CMD_START)) {
    adsFail("start");
    return;
  }
  adsPhase   = ADS_PHASE_CONVERTING;
  adsPhaseMs = millis();
}

void adsBegin() {
  bool ok = adsWrite(ADS1119_CMD_RESET);
  delay(2);
  Serial.printf("[adc] ADS1119 %s at 0x%02X (VREF %s %.3f V, divider %.4f)\n",
                ok ? "responding" : "NOT RESPONDING", ADS1119_I2C_ADDR,
                ADS1119_VREF_EXTERNAL ? "external" : "internal",
                adsVrefVolts(), cal.monDiv);
  if (!ok) { pushError(-242, "Hardware error: ADS1119 not responding"); adsPhaseMs = millis(); return; }
  adsChannel = 0;
  adsStart();
}

void adsPoll() {
  uint32_t now = millis();

  if (adsPhase == ADS_PHASE_IDLE) {
    if (now - adsPhaseMs >= ADS_RETRY_MS) adsStart();
    return;
  }
  if (now - adsPhaseMs < ADS_CONV_MS) return;
  if (now - adsLastPollMs < ADS_POLL_MS) return;
  adsLastPollMs = now;

  uint8_t status;
  if (!adsRead(ADS1119_CMD_RREG_STATUS, &status, 1)) { adsFail("status"); return; }
  if (!(status & ADS1119_STATUS_DRDY)) {
    if (now - adsPhaseMs > ADS_TIMEOUT_MS) adsFail("DRDY timeout");
    return;
  }

  uint8_t b[2];
  if (!adsRead(ADS1119_CMD_RDATA, b, 2)) { adsFail("rdata"); return; }

  int16_t raw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  MonReading &m = (adsChannel == 0) ? rbV : rbI;
  m.raw      = raw;
  m.pinV     = (float)raw * adsVrefVolts() / 32768.0f;   // gain 1: FS = +-VREF
  m.monVolts = m.pinV * cal.monDiv;
  m.clipped  = (raw == 32767 || raw == -32768);   // at or beyond +-VREF
  m.atMs     = now ? now : 1;

  if (!adsOk) { adsOk = true; Serial.println("[adc] ADS1119 reading"); }

  adsChannel ^= 1;
  adsStart();
}

bool rbFresh(const MonReading &m) {
  return adsOk && m.atMs != 0 && (millis() - m.atMs) < MON_STALE_MS;
}
float measV() { return rbV.monVolts / MON_FS_V * psuNomV(); }
float measI() { return rbI.monVolts / MON_FS_V * psuNomI(); }

// ---------------------------------------------------------------------------
// 5c. Model selection
// ---------------------------------------------------------------------------
// The same DAC code means a different output on a different model (12 V on a
// 60 V profile is 120 V on a 600 V supply). So the output goes OFF and both
// setpoints to 0 BEFORE the scaling changes - see NOTE 16.
// customV / customI: NAN = keep the stored CUSTOM ratings.
bool selectPsu(String id, float customV, float customI, String &err) {
  id.trim();
  id.replace("\"", "");
  id.toUpperCase();

  int idx = -2;
  if (id == "CUSTOM") idx = PSU_CUSTOM;
  else for (int k = 0; k < PSU_COUNT; k++)
    if (id == PSU_MODELS[k].id) { idx = k; break; }
  if (idx == -2) { err = "Unknown power supply model: " + id; return false; }

  if (idx == PSU_CUSTOM) {
    if (isnan(customV)) customV = cal.customV;
    if (isnan(customI)) customI = cal.customI;
    if (!(customV > 0 && customV <= MAX_CUSTOM_V) ||
        !(customI > 0 && customI <= MAX_CUSTOM_I)) {
      err = "Custom ratings out of range (V up to " + String(MAX_CUSTOM_V, 0) +
            ", A up to " + String(MAX_CUSTOM_I, 0) + ")";
      return false;
    }
  }

  outputSafeZero();

  psuIndex = idx;
  if (idx == PSU_CUSTOM) {
    cal.customV = customV;
    cal.customI = customI;
    prefs.putFloat("cusv", customV);
    prefs.putFloat("cusi", customI);
  }
  prefs.putString("psu", psuId());
  Serial.printf("[psu] %s selected: %.3f V / %.3f A, output off, setpoints 0\n",
                psuId(), psuNomV(), psuNomI());
  return true;
}

// ---------------------------------------------------------------------------
// 6. Web UI
// ---------------------------------------------------------------------------
static const char PAGE_INDEX[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Prog source</title>
<style>
 :root{--panel:#16181c;--edge:#2b2f36;--ink:#e8e6e1;--dim:#8b9098;
       --amber:#ffb340;--green:#3ee27c;--red:#ff4b3e;--alarm:#ff5a4e;--off:#5a5f66}
 *{box-sizing:border-box}
 body{margin:0;background:#0d0e11;color:var(--ink);
      font:16px/1.4 ui-monospace,"SFMono-Regular",Menlo,Consolas,monospace;
      display:flex;justify-content:center;padding:24px 16px}
 .rack{width:100%;max-width:640px}
 h1{font-size:13px;letter-spacing:.22em;text-transform:uppercase;color:var(--dim);
    font-weight:500;margin:0 0 16px}
 .alarm{display:none;background:#3a1512;border:1px solid var(--alarm);
        border-radius:4px;padding:14px 18px;margin-bottom:14px;color:var(--alarm);
        font-size:14px;letter-spacing:.06em}
 .alarm.show{display:block}
 .alarm b{letter-spacing:.18em;text-transform:uppercase}
 .ch,.psu{background:var(--panel);border:1px solid var(--edge);border-radius:4px;
     padding:18px;margin-bottom:14px}
 .lbl{display:block;font-size:12px;letter-spacing:.18em;text-transform:uppercase;color:var(--dim)}
 select{width:100%;margin-top:10px;background:#0d0e11;border:1px solid var(--edge);
   border-radius:3px;color:var(--ink);font:inherit;padding:10px 12px}
 select:focus{outline:2px solid var(--amber);outline-offset:1px}
 .custom{display:none;gap:8px;margin-top:10px;flex-wrap:wrap}
 .custom.show{display:flex}
 .custom input{flex:1 1 90px}
 .psuinfo{font-size:12px;color:var(--dim);margin-top:10px}
 .psuwarn{font-size:12px;color:var(--amber);margin-top:6px}
 .pair{display:grid;grid-template-columns:1fr 1fr;gap:14px}
 .k{font-size:11px;color:var(--dim);margin-top:10px}
 .read{font-size:clamp(24px,7vw,40px);font-variant-numeric:tabular-nums;letter-spacing:-.02em;
       color:var(--amber);margin:4px 0 2px;white-space:nowrap}
 .read.set{color:var(--ink)}
 .read.off,.read.stale{color:var(--off)}
 .read.clip{color:var(--alarm)}
 .unit{font-size:.5em;color:var(--dim);margin-left:6px}
 .sub{font-size:12px;color:var(--dim);margin-bottom:14px}
 .row{display:flex;gap:8px}
 input[type=number]{flex:1;min-width:0;background:#0d0e11;border:1px solid var(--edge);
   border-radius:3px;color:var(--ink);font:inherit;padding:10px 12px}
 input:focus{outline:2px solid var(--amber);outline-offset:1px}
 input[type=range]{width:100%;margin:14px 0 0;accent-color:var(--amber)}
 button{background:#22262c;border:1px solid var(--edge);border-radius:3px;color:var(--ink);
   font:inherit;padding:10px 18px;cursor:pointer}
 button:hover{border-color:var(--amber);color:var(--amber)}
 button:focus-visible{outline:2px solid var(--amber);outline-offset:1px}
 .status{display:flex;gap:10px;margin-bottom:14px}
 .ind{flex:1;display:flex;align-items:center;gap:14px;background:var(--panel);
      border:1px solid var(--edge);border-radius:4px;padding:12px 16px}
 .ind b{display:block;font-size:14px;letter-spacing:.16em;font-weight:500;color:var(--dim)}
 .ind small{display:block;font-size:11px;color:var(--dim)}
 .lamp{flex:none;width:22px;height:22px;border-radius:50%;border:1px solid #000;
       box-shadow:inset 0 1px 3px rgba(0,0,0,.7)}
 .lamp.g{background:#10301b}
 .lamp.r{background:#3a1311}
 .lamp.g.on{background:radial-gradient(circle at 35% 30%,#e2ffec 0,#3ee27c 40%,#168a3c 100%);
            box-shadow:0 0 6px var(--green),0 0 20px rgba(62,226,124,.5)}
 .lamp.r.on{background:radial-gradient(circle at 35% 30%,#ffe0dc 0,#ff4b3e 40%,#a3150c 100%);
            box-shadow:0 0 6px var(--red),0 0 20px rgba(255,75,62,.55)}
 .ind.lit-g{border-color:#1f6b3a}
 .ind.lit-g b{color:var(--green)}
 .ind.lit-r{border-color:var(--red);background:#2a1210}
 .ind.lit-r b{color:var(--red)}
 .bar{display:flex;justify-content:space-between;align-items:center;gap:10px;
      background:var(--panel);border:1px solid var(--edge);border-radius:4px;padding:12px 18px;
      font-size:12px;color:var(--dim)}
 .bar button{white-space:nowrap}
 .led{display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--off);
      margin-right:7px;vertical-align:1px}
 .led.on{background:var(--amber);box-shadow:0 0 8px var(--amber)}
 #msg{min-height:18px;font-size:12px;color:var(--amber);margin:10px 2px 0}
 #net{font-size:11px;color:var(--dim);margin:8px 2px 0}
 @media(max-width:420px){.pair{grid-template-columns:1fr;gap:0}}
 @media(prefers-reduced-motion:no-preference){.read{transition:color .15s}}
</style></head><body><div class="rack">
<h1>Programming source &mdash; AD5667</h1>

<div class="alarm" id="otbanner">
  <b>Overtemp</b> &mdash; the supply has asserted OT and shuts its output down
  until it has cooled. <span id="otinfo"></span>
</div>

<div class="psu">
  <label class="lbl" for="psu">Connected power supply</label>
  <select id="psu" onchange="pickPsu()"><option>loading models</option></select>
  <div class="custom" id="custom">
    <input type="number" id="cv" step="0.01" min="0" placeholder="Rated V" aria-label="Rated voltage">
    <input type="number" id="ci" step="0.01" min="0" placeholder="Rated A" aria-label="Rated current">
    <button onclick="applyCustom()">Use these ratings</button>
    <button onclick="cancelCustom()" id="ccancel">Cancel</button>
  </div>
  <div class="psuinfo" id="psuinfo"></div>
  <div class="psuwarn" id="psuwarn"></div>
</div>

<div class="status">
  <div class="ind" id="ccind"><span class="lamp g" id="cclamp"></span>
    <span><b>CC</b><small id="cctxt">constant current</small></span></div>
  <div class="ind" id="otind"><span class="lamp r" id="otlamp"></span>
    <span><b>OT</b><small id="ottxt">overtemp</small></span></div>
</div>

<div class="ch">
  <div class="lbl">Channel A &middot; Voltage</div>
  <div class="pair">
    <div>
      <div class="k">Measured (Vmon)</div>
      <div class="read stale" id="vmeas">----<span class="unit">V</span></div>
      <div class="sub" id="vmsub">waiting for a reading</div>
    </div>
    <div>
      <div class="k">Setpoint (Vprog)</div>
      <div class="read set" id="vread">0.000<span class="unit">V</span></div>
      <div class="sub" id="vsub">code 0 &middot; 0.0000 V at DAC</div>
    </div>
  </div>
  <div class="row">
    <input type="number" id="vin" step="0.001" min="0" value="0" aria-label="Voltage setpoint">
    <button onclick="setV()">Set voltage</button>
  </div>
  <input type="range" id="vsl" min="0" step="0.01" value="0" oninput="live('v')" aria-label="Voltage setpoint">
</div>

<div class="ch">
  <div class="lbl">Channel B &middot; Current</div>
  <div class="pair">
    <div>
      <div class="k">Measured (Imon)</div>
      <div class="read stale" id="imeas">----<span class="unit">A</span></div>
      <div class="sub" id="imsub">waiting for a reading</div>
    </div>
    <div>
      <div class="k">Setpoint (Iprog)</div>
      <div class="read set" id="iread">0.000<span class="unit">A</span></div>
      <div class="sub" id="isub">code 0 &middot; 0.0000 V at DAC</div>
    </div>
  </div>
  <div class="row">
    <input type="number" id="iin" step="0.001" min="0" value="0" aria-label="Current setpoint">
    <button onclick="setI()">Set current</button>
  </div>
  <input type="range" id="isl" min="0" step="0.01" value="0" oninput="live('i')" aria-label="Current setpoint">
</div>

<div class="bar">
  <span><span class="led" id="led"></span><span id="stat">connecting</span></span>
  <button onclick="toggleOut()" id="obtn">Turn output on</button>
</div>
<div id="msg"></div>
<div id="net"></div>
</div><script>
let st={}, busy=false, queued=null, editing=false;
const $=id=>document.getElementById(id);
const U=u=>'<span class="unit">'+u+'</span>';
const fmt=(x,full)=>Number(x).toFixed(full<20?3:(full<200?2:1));

// One request at a time. While one runs, only the NEWEST pending request is
// kept, so the last slider position is always sent (1.4.0 dropped it).
async function send(url,body,okMsg){
  if(busy){ queued=[url,body,okMsg]; return; }
  busy=true;
  try{ const r=await fetch(url,{method:'POST',
        headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body});
       if(!r.ok) throw new Error(await r.text());
       draw(await r.json()); $('msg').textContent=okMsg||'';
  }catch(e){ $('msg').textContent='Not applied: '+e.message; }
  busy=false;
  if(queued){ const q=queued; queued=null; send(q[0],q[1],q[2]); }
}
const post=q=>send('/api/set',q);
const setV=()=>post('v='+encodeURIComponent($('vin').value));
const setI=()=>post('i='+encodeURIComponent($('iin').value));
const live=w=>{ const v=$(w+'sl').value; $(w+'in').value=v; post(w+'='+v); };
const toggleOut=()=>post('out='+(st.out?0:1));

async function loadModels(){
  try{
    const list=await(await fetch('/api/psus')).json();
    const sel=$('psu'); sel.innerHTML='';
    let grp=null;
    for(const m of list){
      if(!grp||grp.label!==m.s){ grp=document.createElement('optgroup'); grp.label=m.s; sel.appendChild(grp); }
      const o=document.createElement('option'); o.value=m.id;
      o.textContent=m.id+'  ('+m.v+' V, '+((m.f&2)?'\u00b1':'')+m.i+' A)';
      grp.appendChild(o);
    }
    grp=document.createElement('optgroup'); grp.label='Other';
    const o=document.createElement('option'); o.value='CUSTOM'; o.textContent='Custom ratings';
    grp.appendChild(o); sel.appendChild(grp);
    if(st.psu) sel.value=st.psu;
  }catch(e){ $('msg').textContent='Could not load the model list. Reload the page.'; }
}
const SWITCH_WARN='\n\nThe output is turned off and both setpoints are set to 0.';
function pickPsu(){
  const id=$('psu').value;
  if(id==='CUSTOM'){
    editing=true; $('cv').value=st.vnom; $('ci').value=st.inom;
    $('custom').classList.add('show'); $('cv').focus(); return;
  }
  editing=false;
  if(id===st.psu) return;
  if(!confirm('Scale for '+id+'?'+SWITCH_WARN)){ $('psu').value=st.psu; drawPsu(st); return; }
  queued=null;
  send('/api/psu','id='+encodeURIComponent(id),'Now scaled for '+id+'. Output is off, setpoints are 0.');
}
function applyCustom(){
  const v=$('cv').value, i=$('ci').value;
  if(!(v>0)||!(i>0)){ $('msg').textContent='Enter the rated voltage and current first.'; return; }
  if(!confirm('Use custom ratings '+v+' V and '+i+' A?'+SWITCH_WARN)) return;
  editing=false; queued=null;
  send('/api/psu','id=CUSTOM&v='+encodeURIComponent(v)+'&i='+encodeURIComponent(i),
       'Now scaled for '+v+' V / '+i+' A. Output is off, setpoints are 0.');
}
function cancelCustom(){ editing=false; $('psu').value=st.psu; drawPsu(st); }

function drawPsu(s){
  const sel=$('psu'), a=document.activeElement;
  if(!editing && a!==sel && s.psu) sel.value=s.psu;
  $('custom').classList.toggle('show', editing||s.psu==='CUSTOM');
  $('ccancel').style.display=editing?'':'none';
  if(s.psu==='CUSTOM' && !editing && a!==$('cv') && a!==$('ci')){ $('cv').value=+s.vnom; $('ci').value=+s.inom; }
  $('psuinfo').textContent = s.psu==='CUSTOM'
    ? 'Custom: 0\u2013'+(+s.vnom)+' V, 0\u2013'+(+s.inom)+' A'
    : s.series+' series: 0\u2013'+(+s.vnom)+' V, '+(s.cp?'\u00b1':'0\u2013')+(+s.inom)+' A, '+s.pnom+' W';
  const w=[];
  if(s.pnom && s.vnom*s.inom>s.pnom*1.05)
    w.push('Full voltage and full current are not available together; the supply limits the output to '+s.pnom+' W.');
  if(s.ana) w.push('Needs the INT MOD ANA module, set to the 0\u20135 V range.');
  if(s.cp)  w.push('Iprog sets the source and sink limit together. Sink current (negative Imon) is not measured.');
  if(s.vlim<s.vnom*0.999||s.ilim<s.inom*0.999)
    w.push('DAC reference is below 5 V, so setpoints stop at '+fmt(s.vlim,s.vnom)+' V and '+fmt(s.ilim,s.inom)+' A.');
  $('psuwarn').textContent=w.join(' ');
}
function meas(id,subId,ok,clip,val,full,u,mon,monV,pin,pinV,adc){
  const el=$(id);
  if(!ok){ el.innerHTML='----'+U(u); el.className='read stale';
    $(subId).textContent=adc?'waiting for a reading':'ADC not responding'; return; }
  el.innerHTML=(clip?'&gt;':'')+fmt(val,full)+U(u);
  el.className='read'+(clip?' clip':'');
  $(subId).textContent=clip ? 'input at or above the ADC reference (NOTE 13)'
    : mon+' '+monV.toFixed(3)+' V \u00b7 '+pin+' '+pinV.toFixed(4)+' V';
}
function lamp(ind,l,txt,on,base,cls){
  $(l).classList.toggle('on',on); $(ind).classList.toggle(cls,on);
  $(txt).textContent=base+(on?', active':'');
}
function draw(s){ st=s;
  meas('vmeas','vmsub',s.vok,s.vclip,s.vmeas,s.vnom,'V','Vmon',s.vmon,'AIN0',s.vpin,s.adc);
  meas('imeas','imsub',s.iok,s.iclip,s.imeas,s.inom,'A','Imon',s.imon,'AIN1',s.ipin,s.adc);
  $('vread').innerHTML=fmt(s.v,s.vnom)+U('V');
  $('iread').innerHTML=fmt(s.i,s.inom)+U('A');
  $('vsub').textContent='code '+s.vcode+' \u00b7 '+s.vdac.toFixed(4)+' V at DAC';
  $('isub').textContent='code '+s.icode+' \u00b7 '+s.idac.toFixed(4)+' V at DAC';
  $('vread').className='read set'+(s.out?'':' off');
  $('iread').className='read set'+(s.out?'':' off');
  $('vsl').max=s.vlim; $('isl').max=s.ilim;
  $('vin').max=s.vlim; $('iin').max=s.ilim;
  if(document.activeElement!==$('vsl')) $('vsl').value=s.v;
  if(document.activeElement!==$('isl')) $('isl').value=s.i;
  lamp('ccind','cclamp','cctxt',!!s.cc,'constant current','lit-g');
  lamp('otind','otlamp','ottxt',!!s.ot,'overtemp','lit-r');
  $('otbanner').classList.toggle('show',!!s.ot);
  $('otinfo').textContent = s.ottrips ? '('+s.ottrips+' trip'
      +(s.ottrips>1?'s':'')+' since boot)' : '';
  drawPsu(s);
  $('led').className='led'+(s.dac&&s.out?' on':'');
  $('stat').textContent=(s.dac?'DAC ready':'DAC not responding')
      +' \u00b7 '+(s.adc?'ADC ready':'ADC not responding')
      +' \u00b7 '+(s.link?'link up':'LINK DOWN')+' \u00b7 '+s.ip;
  $('obtn').textContent=s.out?'Turn output off':'Turn output on';
  $('net').textContent='link changes '+s.flaps+' \u00b7 '+s.linksecs
      +' s in this state \u00b7 RMSR 0x'+s.rmsr+' ('+s.rmsrn+'x)';
}
async function poll(){ if(busy)return;
  try{ draw(await(await fetch('/api/state')).json()); }catch(e){} }
loadModels().then(poll); setInterval(poll,1000);
</script></body></html>)HTML";

uint32_t linkStateSeconds() {
  return (millis() - ethLastChangeMs) / 1000UL;
}

String stateJson() {
  char rmsrHex[8];
  snprintf(rmsrHex, sizeof rmsrHex, "%04X",
           (unsigned)(rmsrLastReadback & 0xFFFF));
  const bool vOk = rbFresh(rbV), iOk = rbFresh(rbI);
  const uint8_t f = psuFlags();
  String s = "{";
  s += "\"v\":"        + String(codeToValue(codeV, psuFullV()), 4);
  s += ",\"i\":"       + String(codeToValue(codeI, psuFullI()), 4);
  s += ",\"vcode\":"   + String(codeV);
  s += ",\"icode\":"   + String(codeI);
  s += ",\"vdac\":"    + String(codeToVolts(codeV), 4);
  s += ",\"idac\":"    + String(codeToVolts(codeI), 4);
  s += ",\"vfull\":"   + String(psuFullV(), 4);
  s += ",\"ifull\":"   + String(psuFullI(), 4);
  s += ",\"vlim\":"    + String(psuLimitV(), 4);
  s += ",\"ilim\":"    + String(psuLimitI(), 4);
  s += ",\"psu\":\""   + String(psuId()) + "\"";
  s += ",\"series\":\""+ String(psuSeries()) + "\"";
  s += ",\"vnom\":"    + String(psuNomV(), 3);
  s += ",\"inom\":"    + String(psuNomI(), 3);
  s += ",\"pnom\":"    + String(psuNomP());
  s += ",\"ar\":"      + String((f & PSU_AR)  ? 1 : 0);
  s += ",\"cp\":"      + String((f & PSU_CP)  ? 1 : 0);
  s += ",\"ana\":"     + String((f & PSU_ANA) ? 1 : 0);
  s += ",\"adc\":"     + String(adsOk ? 1 : 0);
  s += ",\"vok\":"     + String(vOk ? 1 : 0);
  s += ",\"iok\":"     + String(iOk ? 1 : 0);
  s += ",\"vmeas\":"   + String(measV(), 4);
  s += ",\"imeas\":"   + String(measI(), 4);
  s += ",\"vmon\":"    + String(rbV.monVolts, 4);
  s += ",\"imon\":"    + String(rbI.monVolts, 4);
  s += ",\"vpin\":"    + String(rbV.pinV, 5);
  s += ",\"ipin\":"    + String(rbI.pinV, 5);
  s += ",\"vclip\":"   + String(rbV.clipped ? 1 : 0);
  s += ",\"iclip\":"   + String(rbI.clipped ? 1 : 0);
  s += ",\"out\":"     + String(outputEnabled ? 1 : 0);
  s += ",\"dac\":"     + String(dacOk ? 1 : 0);
  s += ",\"cc\":"      + String(ccActive ? 1 : 0);
  s += ",\"ot\":"      + String(otActive ? 1 : 0);
  s += ",\"ottrips\":" + String(otTripCount);
  s += ",\"link\":"    + String(ethLinkUp ? 1 : 0);
  s += ",\"flaps\":"   + String(ethLinkChanges);
  s += ",\"linksecs\":"+ String(linkStateSeconds());
  s += ",\"rmsr\":\""  + String(rmsrHex) + "\"";
  s += ",\"rmsrn\":"   + String(rmsrApplyCount);
  s += ",\"ip\":\""    + ETH.localIP().toString() + "\"";
  s += "}";
  return s;
}

String psuListJson() {
  String s = "[";
  for (int k = 0; k < PSU_COUNT; k++) {
    const PsuModel &m = PSU_MODELS[k];
    if (k) s += ",";
    s += "{\"id\":\"" + String(m.id) + "\",\"s\":\"" + String(m.series) +
         "\",\"v\":" + String(m.vNom, 2) + ",\"i\":" + String(m.iNom, 2) +
         ",\"p\":" + String(m.pNom) + ",\"f\":" + String(m.flags) + "}";
  }
  s += "]";
  return s;
}

void handleSet() {
  bool haveV = http.hasArg("v"), haveI = http.hasArg("i"), haveO = http.hasArg("out");
  if (!haveV && !haveI && !haveO) { http.send(400, "text/plain", "Send v, i or out"); return; }

  float v = 0, i = 0;
  if (haveV) {
    v = http.arg("v").toFloat();
    if (v < 0 || v > psuLimitV()) {
      http.send(400, "text/plain", "Voltage out of range (0 to " + String(psuLimitV(), 3) + " V)");
      return;
    }
  }
  if (haveI) {
    i = http.arg("i").toFloat();
    if (i < 0 || i > psuLimitI()) {
      http.send(400, "text/plain", "Current out of range (0 to " + String(psuLimitI(), 3) + " A)");
      return;
    }
  }

  if (haveV) setVprog(v);
  if (haveI) setIprog(i);
  if (haveO) { outputEnabled = http.arg("out").toInt() != 0; dacPower(outputEnabled); }

  if (!dacOk) { http.send(502, "text/plain", "DAC did not acknowledge on I2C"); return; }
  http.send(200, "application/json", stateJson());
}

void handlePsu() {
  if (!http.hasArg("id")) { http.send(400, "text/plain", "Send id"); return; }
  float v = http.hasArg("v") ? http.arg("v").toFloat() : NAN;
  float i = http.hasArg("i") ? http.arg("i").toFloat() : NAN;
  String err;
  if (!selectPsu(http.arg("id"), v, i, err)) { http.send(400, "text/plain", err); return; }
  if (!dacOk) {
    http.send(502, "text/plain", "Model changed, but the DAC did not acknowledge the output-off command");
    return;
  }
  http.send(200, "application/json", stateJson());
}

void setupHttp() {
  http.on("/", HTTP_GET, [] { http.send_P(200, "text/html", PAGE_INDEX); });
  http.on("/api/state", HTTP_GET, [] { http.send(200, "application/json", stateJson()); });
  http.on("/api/psus", HTTP_GET, [] { http.send(200, "application/json", psuListJson()); });
  http.on("/api/set", HTTP_POST, handleSet);
  http.on("/api/psu", HTTP_POST, handlePsu);
  http.onNotFound([] { http.send(404, "text/plain", "Not found"); });
  http.begin();
}

// ---------------------------------------------------------------------------
// 7. SCPI
// ---------------------------------------------------------------------------
static bool nodeIs(const String &tok, const char *shortF, const char *longF) {
  return tok == shortF || tok == longF;
}

String scpiExecute(String cmd) {
  cmd.trim();
  if (cmd.isEmpty()) return "";

  String header = cmd, param;
  int sp = cmd.indexOf(' ');
  if (sp > 0) { header = cmd.substring(0, sp); param = cmd.substring(sp + 1); param.trim(); }
  header.toUpperCase();

  bool query = header.endsWith("?");
  if (query) header.remove(header.length() - 1);
  if (header.startsWith(":")) header.remove(0, 1);

  if (header == "*IDN")  return "ESP32,PROG-SOURCE-AD5667,0,1.5.1";
  if (header == "*OPC")  return query ? "1" : "";
  if (header == "*CLS")  { errCount = 0; return ""; }
  if (header == "*RST") {
    // SCPI convention for a source: *RST leaves the output OFF.
    dacReset();
    dacLdacAlwaysUpdate();
    codeV = codeI = 0;
    dacWriteRaw(AD5667_CH_ALL, 0);
    outputEnabled = false;
    dacPower(false);
    errCount = 0;
    return "";
  }
  // *TST? -> 0 = all good, bit 0 = DAC fault, bit 1 = ADC fault
  if (header == "*TST")  return String((dacOk ? 0 : 1) | (adsOk ? 0 : 2));

  String n[5]; int nn = 0;
  { int start = 0;
    while (nn < 4) {
      int c = header.indexOf(':', start);
      n[nn++] = (c < 0) ? header.substring(start) : header.substring(start, c);
      if (c < 0) break;
      start = c + 1;
    } }

  int k = 0;
  if (nodeIs(n[0], "SOUR", "SOURCE")) k = 1;

  // STATus:CC?  /  STATus:OTEMP?  /  STATus:ALL?
  // 1 = asserted. Polarity is set by CC_ACTIVE_LOW / OT_ACTIVE_LOW - NOTE 12.
  if (nodeIs(n[0], "STAT", "STATUS")) {
    if (nodeIs(n[1], "CC", "CC"))            return String(ccActive ? 1 : 0);
    if (nodeIs(n[1], "OT", "OTEMP"))         return String(otActive ? 1 : 0);
    if (nodeIs(n[1], "TRIP", "TRIPS"))       return String(otTripCount);
    if (nodeIs(n[1], "ALL", "ALL"))
      return String(ccActive ? 1 : 0) + "," + String(otActive ? 1 : 0) + "," +
             String(otTripCount);
    pushError(-113, "Undefined header"); return "";
  }

  // MEASure:VOLTage?  /  MEASure:CURRent?  /  MEASure:ALL?   (Vmon / Imon)
  // 9.91E37 (SCPI NaN) + error -230 when there is no fresh reading.
  if (nodeIs(n[0], "MEAS", "MEASURE")) {
    if (!query) { pushError(-113, "Undefined header"); return ""; }
    bool wantV = nodeIs(n[1], "VOLT", "VOLTAGE");
    bool wantI = nodeIs(n[1], "CURR", "CURRENT");
    bool wantA = nodeIs(n[1], "ALL", "ALL");
    if (!wantV && !wantI && !wantA) { pushError(-113, "Undefined header"); return ""; }
    String out;
    if (wantV || wantA) {
      if (!rbFresh(rbV)) { pushError(-230, "Data corrupt or stale"); out += "9.91E37"; }
      else { if (rbV.clipped) pushError(-231, "Data questionable"); out += String(measV(), 4); }
    }
    if (wantA) out += ",";
    if (wantI || wantA) {
      if (!rbFresh(rbI)) { pushError(-230, "Data corrupt or stale"); out += "9.91E37"; }
      else { if (rbI.clipped) pushError(-231, "Data questionable"); out += String(measI(), 4); }
    }
    return out;
  }

  if (nodeIs(n[0], "SYST", "SYSTEM")) {
    if (nodeIs(n[1], "ERR", "ERROR")) return query ? popError() : "";
    // SYST:PSU <id>  /  SYST:PSU?  -> id,Vrated,Arated  /  SYST:PSU:LIST?
    if (n[1] == "PSU") {
      if (n[2] == "LIST") {
        String s;
        for (int m = 0; m < PSU_COUNT; m++) { s += PSU_MODELS[m].id; s += ","; }
        return s + "CUSTOM";
      }
      if (query) return String(psuId()) + "," + String(psuNomV(), 3) + "," + String(psuNomI(), 3);
      String err;
      if (!selectPsu(param, NAN, NAN, err)) pushError(-224, "Illegal parameter value");
      return "";
    }
    if (nodeIs(n[1], "COMM", "COMMUNICATE") || n[1] == "IP") return ETH.localIP().toString();
    if (n[1] == "MAC") return ETH.macAddress();
    // SYST:LINK? -> up,speed_Mbps,duplex,flaps,seconds_in_this_state
    if (nodeIs(n[1], "LINK", "LINK")) {
      return String(ethLinkUp ? 1 : 0) + "," + String(ETH.linkSpeed()) + "," +
             String(ETH.fullDuplex() ? "FD" : "HD") + "," +
             String(ethLinkChanges) + "," + String(linkStateSeconds());
    }
    pushError(-113, "Undefined header"); return "";
  }

  // DIAGnostic:PHY:RMSR?  /  DIAGnostic:PHY:APPLy
  if (nodeIs(n[0], "DIAG", "DIAGNOSTIC")) {
    if (nodeIs(n[1], "PHY", "PHY") && n[2] == "RMSR" && query) {
      uint32_t v = phyReadRmsr();
      if (v == 0xFFFFFFFFUL) { pushError(-241, "Hardware missing: no PHY handle"); return ""; }
      char buf[64];
      snprintf(buf, sizeof buf, "0x%04X,clkdir=%s,tx=%u,rx=%u,applied=%u",
               (unsigned)(v & 0xFFFF),
               (v & (1u << 12)) ? "in" : "out",
               (unsigned)((v >> 8) & 0x0F), (unsigned)((v >> 4) & 0x0F),
               (unsigned)rmsrApplyCount);
      return String(buf);
    }
    if (nodeIs(n[1], "PHY", "PHY") && nodeIs(n[2], "APPL", "APPLY")) {
      uint32_t back = phyApplyRmsr();
      if (back == 0xFFFFFFFFUL) { pushError(-241, "Hardware missing: no PHY handle"); return ""; }
      char buf[24];
      snprintf(buf, sizeof buf, "0x%04X", (unsigned)(back & 0xFFFF));
      return String(buf);
    }
    // DIAG:PINS?  raw levels, ignoring the polarity flags. Use this to work out
    // what the active level actually is.
    if (nodeIs(n[1], "PINS", "PINS") && query) {
      return String("CC=") + String(digitalRead(PIN_CC)) +
             ",OT=" + String(digitalRead(PIN_OT));
    }
    // DIAG:ADC? -> ok,raw_AIN0,volts_AIN0,raw_AIN1,volts_AIN1,error_count
    // Compare the pin volts with a multimeter to verify the divider (NOTE 13).
    if (n[1] == "ADC" && query) {
      char buf[96];
      snprintf(buf, sizeof buf, "%d,%d,%.5f,%d,%.5f,%u",
               adsOk ? 1 : 0, (int)rbV.raw, rbV.pinV, (int)rbI.raw, rbI.pinV,
               (unsigned)adsErrors);
      return String(buf);
    }
    pushError(-113, "Undefined header"); return "";
  }

  if (nodeIs(n[0], "OUTP", "OUTPUT")) {
    if (query) return outputEnabled ? "1" : "0";
    param.toUpperCase();
    outputEnabled = (param == "1" || param == "ON");
    dacPower(outputEnabled);
    return "";
  }

  if (nodeIs(n[0], "CAL", "CALIBRATION")) {
    // CAL:VOLT / CAL:CURR are the RATINGS (value at 5 V programming). Setting
    // one switches to CUSTOM, which turns the output off - NOTE 16.
    bool isCv = nodeIs(n[1], "VOLT", "VOLTAGE");
    bool isCi = nodeIs(n[1], "CURR", "CURRENT");
    if (isCv || isCi) {
      if (query) return String(isCv ? psuNomV() : psuNomI(), 6);
      float f = param.toFloat();
      String err;
      if (!selectPsu("CUSTOM", isCv ? f : psuNomV(), isCi ? f : psuNomI(), err))
        pushError(-222, "Data out of range");
      return "";
    }
    float      *target = nullptr;
    float       lower  = 0, limit = 0;
    const char *key    = nullptr;
    if (n[1] == "VREF")      { target = &cal.vref;   limit = MAX_VREF;    key = "vref"; }
    else if (n[1] == "AREF") { target = &cal.aref;   limit = MAX_AREF;    key = "aref"; lower = MIN_AREF; }
    else if (n[1] == "MDIV") { target = &cal.monDiv; limit = MAX_MON_DIV; key = "mdiv"; }
    if (!target) { pushError(-113, "Undefined header"); return ""; }
    if (query) return String(*target, 6);
    float f = param.toFloat();
    if (f <= 0 || f < lower || f > limit) { pushError(-222, "Data out of range"); return ""; }
    *target = f;
    prefs.putFloat(key, f);
    return "";
  }

  bool isV = nodeIs(n[k], "VOLT", "VOLTAGE");
  bool isI = nodeIs(n[k], "CURR", "CURRENT");
  if (isV || isI) {
    bool raw = (n[k + 1] == "RAW");
    uint16_t &code   = isV ? codeV : codeI;
    float    full    = isV ? psuFullV()  : psuFullI();
    float    limit   = isV ? psuLimitV() : psuLimitI();
    uint16_t maxCode = isV ? maxCodeV()  : maxCodeI();
    uint8_t  channel = isV ? CH_VPROG : CH_IPROG;

    if (query) return raw ? String(code) : String(codeToValue(code, full), 4);

    if (raw) {
      long c = param.toInt();
      if (c < 0 || c > (long)maxCode) { pushError(-222, "Data out of range"); return ""; }
      code = (uint16_t)c;
      dacWriteRaw(channel, code);
    } else {
      float f = param.toFloat();
      if (f < 0 || f > limit) { pushError(-222, "Data out of range"); return ""; }
      code = valueToCode(f, full);
      dacWriteRaw(channel, code);
    }
    return "";
  }

  pushError(-113, "Undefined header");
  return "";
}

void scpiHandleLine(const String &line) {
  int start = 0;
  String out;
  while (start <= line.length()) {
    int semi = line.indexOf(';', start);
    String piece = (semi < 0) ? line.substring(start) : line.substring(start, semi);
    String r = scpiExecute(piece);
    if (r.length()) { if (out.length()) out += ";"; out += r; }
    if (semi < 0) break;
    start = semi + 1;
  }
  if (out.length() && scpiClient && scpiClient.connected()) {
    scpiClient.print(out); scpiClient.print("\n");
  }
}

void scpiPoll() {
  if (!scpiClient || !scpiClient.connected()) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    WiFiClient c = scpiServer.accept();       // renamed from available() in 3.x
#else
    WiFiClient c = scpiServer.available();
#endif
    if (c) { if (scpiClient) scpiClient.stop(); scpiClient = c; scpiLine = ""; }
  }
  while (scpiClient && scpiClient.available()) {   // client method: byte count
    char ch = scpiClient.read();
    if (ch == '\n' || ch == '\r') {
      if (scpiLine.length()) { scpiHandleLine(scpiLine); scpiLine = ""; }
    } else if (scpiLine.length() < 200) {
      scpiLine += ch;
    } else {
      scpiLine = ""; pushError(-363, "Input buffer overrun");
    }
  }
}

// ---------------------------------------------------------------------------
// 8. Ethernet events
// ---------------------------------------------------------------------------
// Flags only. No MDIO from this task; loop() does the register work.
void onNetEvent(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_ETH_START:
      ETH.setHostname("prog-source");
      break;

    case ARDUINO_EVENT_ETH_CONNECTED:
      ethLinkUp = true;
      ethLinkChanges = ethLinkChanges + 1;   // ++ on volatile is deprecated
      ethLastChangeMs = millis();
      ethNeedIpConfig = true;
      ethNeedRmsr     = true;                // RW/EFUS field - NOTE 3
      Serial.printf("[eth] link up  (change #%u)\n", (unsigned)ethLinkChanges);
      break;

    case ARDUINO_EVENT_ETH_GOT_IP:
      Serial.printf("[eth] %s  %u Mbps %s\n", ETH.localIP().toString().c_str(),
                    ETH.linkSpeed(), ETH.fullDuplex() ? "FD" : "HD");
      break;

    case ARDUINO_EVENT_ETH_DISCONNECTED:
    case ARDUINO_EVENT_ETH_STOP:
      ethLinkUp = false;
      ethLinkChanges = ethLinkChanges + 1;
      ethLastChangeMs = millis();
      Serial.printf("[eth] link down  (change #%u)\n", (unsigned)ethLinkChanges);
      break;

    default: break;
  }
}

// ---------------------------------------------------------------------------
// 9. Setup / loop
// ---------------------------------------------------------------------------
void i2cScan() {
  Serial.println("[i2c] scanning...");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      const char *who = "UNIDENTIFIED - not expected on this board";
      if (a == AD5667_I2C_ADDR)  who = "AD5667 DAC";
      if (a == ADS1119_I2C_ADDR) who = "ADS1119 ADC";
      Serial.printf("[i2c] 0x%02X  %s\n", a, who);
    }
  }
}

// Apply the static address and VERIFY it by reading it back. In core 3.x the
// netif is only started once ETH_START has been handled, so a config() call
// right after begin() can be accepted and then not stick.
bool applyStaticIp() {
  bool ok = ETH.config(IPAddress(NET_IP), IPAddress(NET_GATEWAY),
                       IPAddress(NET_MASK), IPAddress(NET_DNS));
  IPAddress want(NET_IP);
  IPAddress got = ETH.localIP();
  if (!ok)          Serial.println("[eth] ETH.config() returned false");
  if (got == want) { ethNeedIpConfig = false; return true; }
  Serial.printf("[eth] static address not applied yet (localIP = %s)\n",
                got.toString().c_str());
  return false;
}

// NVS keys: vref, aref, mdiv, psu (model id), cusv / cusi (CUSTOM ratings).
// 1.4.0 stored vfull / ifull (setpoint at code 65535); on the first 1.5.0 boot
// those are converted to CUSTOM ratings so the scaling is exactly unchanged.
void loadSettings() {
  cal.vref   = prefs.getFloat("vref", cal.vref);
  cal.aref   = prefs.getFloat("aref", cal.aref);
  cal.monDiv = prefs.getFloat("mdiv", cal.monDiv);
  if (!(cal.vref   > 0 && cal.vref   <= MAX_VREF))    cal.vref   = 5.000f;
  if (!(cal.aref >= MIN_AREF && cal.aref <= MAX_AREF)) cal.aref  = ADS1119_EXT_VREF_V;
  if (!(cal.monDiv > 0 && cal.monDiv <= MAX_MON_DIV)) cal.monDiv = MON_DIVIDER_DEFAULT;

  if (prefs.isKey("psu")) {
    cal.customV = prefs.getFloat("cusv", cal.customV);
    cal.customI = prefs.getFloat("cusi", cal.customI);
    String id = prefs.getString("psu", "CUSTOM");
    psuIndex = PSU_CUSTOM;
    for (int k = 0; k < PSU_COUNT; k++)
      if (id == PSU_MODELS[k].id) { psuIndex = k; break; }
    if (psuIndex == PSU_CUSTOM && id != "CUSTOM") {
      Serial.printf("[psu] WARNING: stored model '%s' is unknown, using CUSTOM\n", id.c_str());
      pushError(-310, "System error: stored PSU model unknown, using CUSTOM");
    }
  } else {
    float oldV = prefs.getFloat("vfull", 60.0f);
    float oldI = prefs.getFloat("ifull", 10.0f);
    cal.customV = roundf(oldV * PROG_FS_V / dacTopVolts() * 1000.0f) / 1000.0f;
    cal.customI = roundf(oldI * PROG_FS_V / dacTopVolts() * 1000.0f) / 1000.0f;
    psuIndex = PSU_CUSTOM;
    prefs.putFloat("cusv", cal.customV);
    prefs.putFloat("cusi", cal.customI);
    prefs.putString("psu", "CUSTOM");
    Serial.printf("[psu] migrated 1.4.0 scaling to CUSTOM %.3f V / %.3f A\n",
                  cal.customV, cal.customI);
  }
  if (!(cal.customV > 0 && cal.customV <= MAX_CUSTOM_V)) cal.customV = 60.0f;
  if (!(cal.customI > 0 && cal.customI <= MAX_CUSTOM_I)) cal.customI = 10.0f;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nprog-source 1.5.1 booting");
  Serial.println("[eth] RMII clock: ESP32 -> GPIO0 -> PHY pin 32 (CKXTAL2)");

  pinMode(PIN_CC, INPUT_PULLUP);
  pinMode(PIN_OT, INPUT_PULLUP);
  pollStatusInputs();                 // adopt the boot level immediately
  Serial.printf("[stat] raw CC=%d OT=%d  ->  CC %s, OT %s\n",
                digitalRead(PIN_CC), digitalRead(PIN_OT),
                ccActive ? "ACTIVE" : "clear", otActive ? "ACTIVE" : "clear");

  prefs.begin("prog", false);
  loadSettings();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  i2cScan();

  // Bring the DAC up with both channels at zero and the outputs DISABLED.
  dacReset();
  dacLdacAlwaysUpdate();
  dacPower(true);                     // powered so we can drive a hard 0 V
  dacWriteRaw(AD5667_CH_ALL, 0);
  dacPower(false);                    // then disable; outputs 1k to GND
  outputEnabled = false;
  Serial.printf("[dac] %s at 0x%02X, outputs disabled\n",
                dacOk ? "responding" : "NOT RESPONDING", AD5667_I2C_ADDR);

  adsBegin();
  Serial.printf("[psu] %s (%s): %.3f V / %.3f A, VREF %.4f V\n",
                psuId(), psuSeries(), psuNomV(), psuNomI(), cal.vref);

  WiFi.onEvent(onNetEvent);
  ethLastChangeMs = millis();

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ETH.begin(ETH_PHY_RTL8201, ETH_PHY_ADDR, ETH_MDC_PIN, ETH_MDIO_PIN,
                 ETH_RST_PIN, ETH_CLK_MODE)) {
    Serial.println("[eth] ETH.begin() FAILED");
  }
#else
  if (!ETH.begin(ETH_PHY_ADDR, ETH_RST_PIN, ETH_MDC_PIN, ETH_MDIO_PIN,
                 ETH_PHY_RTL8201, ETH_CLK_MODE)) {
    Serial.println("[eth] ETH.begin() FAILED");
  }
#endif

  // --- THE ETHERNET FIX. Without this the board receives nothing. ----------
  phyReportRmsr(phyReadRmsr(), "before");
  uint32_t back = phyApplyRmsr();
  delay(RMSR_SETTLE_MS);              // REQUIRED - see NOTE 1
  phyReportRmsr(back, "after ");
  ethNeedRmsr = false;
  // -------------------------------------------------------------------------

  applyStaticIp();

  setupHttp();
  scpiServer.begin();
  scpiServer.setNoDelay(true);
  Serial.printf("[eth] ip after setup = %s%s\n", ETH.localIP().toString().c_str(),
                ethNeedIpConfig ? "  (not applied yet, retrying in loop)" : "");
  Serial.println("[srv] http :80   scpi :5025");
}

void loop() {
  pollStatusInputs();
  adsPoll();

  // Re-apply the RX timing fix after every link-up: the field is RW/EFUS and
  // reverts on a PHY software reset, after which reception dies silently.
  if (ethNeedRmsr) {
    ethNeedRmsr = false;
    uint32_t back = phyApplyRmsr();
    phyReportRmsr(back, "relink");
  }

  if (ethNeedIpConfig) {
    static uint32_t lastTry = 0;
    if (millis() - lastTry > 1000) { lastTry = millis(); applyStaticIp(); }
  }

  http.handleClient();
  scpiPoll();
}

/* ---------------------------------------------------------------------------
 * NOTES / THINGS TO CHECK
 *
 *
 * 1. RMII RX TIMING -- THE ETHERNET FAULT, FIXED IN SOFTWARE.
 *    RMSR = 0x0F2A (rx_offset = 2) 
 *   
 *    CONFIRMED: the 200 ms settle is required. 
 *    
 *    CONFIRMED: the working window is two steps wide -
 *      rx_off 1 dead / 2 works / 3 works / 4 dead / 15 (default) dead
 *    At 2 ns per step that is ~4 ns margin on a 20 ns bit period.
 *    OPEN: only board 1 of 5 tested. If board 2 disagrees, replace the fixed
 *    RMSR_VALUE with a boot-time search over the offsets.
 * 
 * 2. RMSR IS RE-APPLIED ON EVERY LINK-UP 
 *    Datasheet section 7: RW/LI and RW/EFUS fields return to defaults after a
 *    PHY software reset. NOT YET TESTED whether a link bounce triggers one.
 *    Test: unplug the cable for a few seconds, plug it in, ping, and check the
 *    "[phy] relink:" line reports rx_off=2.
 *
 * 3. PHY address is 0. 
 * 
 * 4. I2C BUS -- devices answer the boot scan:
 *      0x0F  AD5667 DAC (ADDR to GND)
 *      0x40  ADS1119 ADC. 
 *    
 *    CORRECTION (1.5.1): the ADS1119 does NOT stretch the clock - TI's datasheet
 *    says it never pulls SCL low. Earlier versions of this note were wrong.
 *    The I2C LEVELS need checking instead: ADS1119 logic-high threshold is
 *    0.7 x DVDD. With DVDD = 3.3 V that is fine; with DVDD = 5.2 V it is
 *    3.64 V, which a 3.3 V ESP32 cannot reach (and 5.2 V pull-ups would
 *    overdrive the ESP32 pins).
 *
 *
 * 5. LDAC and CLR must not float. Tie CLR high (active low). LDAC is tied high
 *    here, so dacLdacAlwaysUpdate() sets the LDAC register at boot.
 *
 *
 * 7. OUTPUT DEFAULTS TO OFF at boot and after *RST. Disabled means the
 *    AD5667 power-down mode with 1k to GND on both VOUT pins. On Delta
 *    supplies 0 V on Vprog and Iprog means 0 V / 0 A, so this default is safe.
 *
 * 8. SCALING follows the selected model: Vprog = 5 V gives the rated voltage,
 *    Iprog = 5 V the rated current, Vmon/Imon = 5 V mean 100 %. The setpoint
 *    at DAC code 65535 is rating * VREF * 65535/65536 / 5 V.
 *      SYST:PSU SM70-22     SYST:PSU?     SYST:PSU:LIST?
 *      CAL:VOLT 60   CAL:CURR 10   -> CUSTOM ratings (selects CUSTOM)
 *      CAL:VREF 5    -> DAC reference (measured value of the AD5667 VREF pin)
 *      CAL:AREF 5    -> ADC reference (measured value of the ADS1119 REFP pin)
 *      CAL:MDIV 1    -> monitor divider (1 = direct connection)
 *    All stored in NVS. MAX_CUSTOM_V / MAX_CUSTOM_I / MAX_VREF / MAX_MON_DIV
 *    are compiled-in ceilings. Check the model on the rear label: the web
 *    selector lists ES0300-0.45 with a 0.5 A range, the model name says 0.45 A.
 *
 * 9. NO AUTHENTICATION on either port, and no CSRF protection on the HTTP
 *    endpoints. Anyone on the LAN can command this supply, and any web page a
 *    browser on the LAN visits can POST to /api/set or /api/psu. Keep it on a
 *    trusted, isolated segment. 
 *
 *
 * 11. If ETH.begin() fails there is no network at all: no HTTP, no SCPI, only
 *    the serial console. The DAC is at zero with outputs disabled by then, so
 *    that state is safe, but it is not remotely recoverable.
 *
 * 12. STATUS INPUT LEVELS. Delta CC/OT outputs are 5 V through 500 ohm, active
 *    high. ESP32 GPIOs are NOT 5 V tolerant. If CC/OT go straight to GPIO13/4,
 *    the pin's ESD diode carries ~2-3 mA. Add a divider, e.g. 1k series and
 *    2k2 to GND (gives ~3.0 V high). With INPUT_PULLUP and no divider, an
 *    unplugged cable reads as CC ACTIVE and OT ASSERTED.
 *
 * 13. ADC FRONT END. AVDD 5.2 V, external VREF 5.000 V, gain 1: full scale
 *    0..5.000 V, 1 LSB = 152.6 uV (single-ended uses codes 0..32767).
 *    a) NO HEADROOM. The output clips at 7FFFh from VREF - 1 LSB, i.e. at
 *       4.99985 V. A Delta monitor at exactly 100 % is 5.000 V +- its
 *       tolerance, so the top ~0.2 % of the range can read as clipped (red
 *       ">" in the UI, error -231 on MEAS). If that matters: a divider such as
 *       1k series + 20k to AGND (CAL:MDIV 1.05) gives 5 % headroom.
 *    b) SERIES RESISTORS. The Delta monitors are ~1-2 ohm sources. Absolute
 *       max on AIN is AVDD + 0.3 V and 10 mA. When the 5.2 V rail is off but
 *       the supply is on, 5 V lands on an unpowered ADS1119 and back-feeds
 *       its AVDD through the ESD diodes. 1k in series on AIN0/AIN1 (plus
 *       100 nF to AGND, TI's own example filter) limits that to a few mA and
 *       costs nothing in accuracy (input current is nA).
 *    c) SHARED REFERENCE? If the DAC and ADC use the same 5.000 V reference,
 *       a reference error scales setpoint AND reading together, so they will
 *       agree even when both are off. Check absolute accuracy with a
 *       multimeter on the supply output, then trim with CAL:VREF / CAL:AREF.
 *    Verify the chain: DIAG:ADC? pin volts against a multimeter on AIN0/AIN1.
 *
 * 14. CP MODELS (SM6K, SM15K). Imon is -5..+5 V; negative while sinking.
 *    A single-ended ADS1119 input cannot measure that, and below AGND-0.3 V the
 *    ESD diode conducts: protect AIN1 (series R + Schottky to AGND) or shift
 *    the level. The one Iprog input sets the source AND sink limit together.
 *
 * 15. GROUNDING. On SM800 / SM1500 / ES the analog common is tied to the
 *    MINUS output terminal, so this board's ground is the supply's minus.
 *    Earth loops (a USB cable to a PC, a grounded load) push current through
 *    the thin programming wires and cause offsets or trip the 650 mA PTC.
 *    With a floating minus above 60 V the whole board is at that potential;
 *    Delta's advice: ground the minus terminal or use an isolated interface.
 *    INT MOD ANA (SM3300 / SM6K / SM15K) is isolated.
 *
 * 16. MODEL CHANGE turns the output OFF and sets both setpoints to 0 before
 *    the scaling changes, from the web UI and from SCPI. The id is stored in
 *    NVS; an unknown stored id falls back to CUSTOM with error -310.
 *
 *
 * SCPI examples (port 5025, newline terminated):
 *      *IDN?
 *      SYST:PSU SM70-22    select model (output off, setpoints 0)
 *      SYST:PSU?           -> SM70-22,70.000,22.000
 *      SOUR:VOLT 12.5
 *      VOLT?
 *      SOUR:CURR:RAW 32768
 *      OUTP ON
 *      MEAS:VOLT?          -> 12.4987           (from Vmon)
 *      MEAS:ALL?           -> 12.4987,3.2010    (V, A)
 *      SYST:ERR?
 *      SYST:LINK?          -> 1,100,FD,0,3412   (up, Mbps, duplex, flaps, secs)
 *      STAT:CC?            -> 0                 (1 = constant current mode)
 *      STAT:OTEMP?         -> 0                 (1 = overtemp asserted)
 *      STAT:ALL?           -> 0,0,0             (cc, ot, ot trip count)
 *      DIAG:PINS?          -> CC=1,OT=1         (RAW levels, polarity ignored)
 *      DIAG:ADC?           -> 1,16384,2.50000,0,0.00000,0
 *      DIAG:PHY:RMSR?      -> 0x0F2A,clkdir=out,tx=15,rx=2,applied=1
 *      DIAG:PHY:APPL       -> 0x0F2A            (re-apply the ethernet fix)
 * --------------------------------------------------------------------------- */
