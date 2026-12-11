#include <Arduino.h>
#include <Wire.h>

#include "TImpulsePlusBoard.h"
#include <InternalFileSystem.h>

#if defined(WATCH_USB_CLI) && ENV_INCLUDE_GPS == 1
void watchGpsInfo(Print& out);   // target.cpp
#endif

#ifndef WATCH_WDT_SECONDS
  #define WATCH_WDT_SECONDS 15
#endif
#ifndef FIRMWARE_VERSION
  #define FIRMWARE_VERSION "v1.19.0"
#endif
#ifndef FIRMWARE_BUILD_DATE
  #define FIRMWARE_BUILD_DATE __DATE__
#endif
#ifndef WATCH_GIT_REV
  #define WATCH_GIT_REV "dev"
#endif

// RESETREAS is sticky (accumulates until written 1 to clear), so grab it before anything else
// runs and clear it, so the next boot sees only its own cause. SoftDevice is not enabled yet.
static uint32_t s_resetreas = 0;
static void __attribute__((constructor(101))) timpulse_reset_capture() {
  s_resetreas = NRF_POWER->RESETREAS;
  NRF_POWER->RESETREAS = 0xFFFFFFFF;
}

void TImpulsePlusBoard::begin() {
  wdtFeed();   // a soft reset (reboot, DFU exit) leaves a running watchdog running: keep setup() alive
#if defined(WATCH_DIAG_NO_DCDC) || defined(WATCH_DIAG_NO_DCDC1)
  NRF52Board::begin();       // diagnostic: stay on the LDOs (what LilyGO's own examples do)
#else
  NRF52BoardDCDC::begin();   // REG1 DC/DC (DCC has its 10 uH inductor on this board)
#endif

  // REG0 DC/DC: only does anything in high-voltage mode (VDDH supplied); the DCCH inductor
  // (L5, 10 uH) is fitted on the V1.x schematic, so enable it when the chip reports HV mode.
  _hv_mode = (NRF_POWER->MAINREGSTATUS & POWER_MAINREGSTATUS_MAINREGSTATUS_Msk) != 0;
#if defined(WATCH_DIAG_NO_DCDC) || defined(WATCH_DIAG_NO_DCDC0)
  if (false) {
#else
  if (_hv_mode) {
#endif
    uint8_t sd_enabled = 0;
    sd_softdevice_is_enabled(&sd_enabled);
    if (sd_enabled) sd_power_dcdc0_mode_set(NRF_POWER_DCDC_ENABLE);
    else NRF_POWER->DCDCEN0 = 1;
  }

  // turn on 3.3v
  pinMode(RT9080_EN, OUTPUT);
  digitalWrite(RT9080_EN, HIGH);
  delay(100);

  // init gps pins
  pinMode(GPS_EN, OUTPUT);
  digitalWrite(GPS_EN, HIGH); // gps off by default

  // configure battery measurement
  pinMode(BATTERY_ADC_DATA, INPUT);
  pinMode(BATTERY_MEASUREMENT_CONTROL, OUTPUT);
  digitalWrite(BATTERY_MEASUREMENT_CONTROL, LOW); // turn off battery voltage measurement

  // set the analog reference to 3.0V (default = 3.6V)
  analogReference(AR_INTERNAL_3_0);
  
  // set the resolution to 12-bit (0..4095)
  analogReadResolution(12); // Can be 8, 10, 12 or 14

  // configure user button
  // TTP223 output is push-pull, active LOW (idle HIGH): no pull resistor, or it
  // wastes current through a pull-down while idle
  pinMode(TTP223_KEY, INPUT);

  // Use the screen pins directly: variant.h #defines PIN_WIRE_SDA/SCL as 26/27, which
  // silently overrides the -D PIN_WIRE_SDA=SCREEN_SDA from platformio.ini, so the OLED
  // was never reachable (display.begin() failed and no screen was ever shown).
  Wire.setPins(SCREEN_SDA, SCREEN_SCL);

  Wire.begin();

  delay(10); // give sx1262 some time to power up

  chargerBegin();
#ifdef WATCH_HAS_ICM20948
  imuBegin();
#endif
}

// ---- SGM41562 charger (own I2C bus: the OLED is on P0.20/P0.15, the charger on P1.08/P0.11) ----
#define SGM_ADDR   0x03
#define SGM_REG00  0x00   // input voltage / current limit (0x9F = 4.6 V, 500 mA = power-on default)
#define SGM_REG01  0x01   // CEB (bit3) = 1 -> charge disabled (power-on default!)
#define SGM_REG05  0x05   // WATCHDOG[1:0] (bits 6:5), power-on default 160 s
#define SGM_REG08  0x08   // CHG_STAT (4:3), PG_STAT (1)
#define SGM_REG0B  0x0B   // chip id

static bool sgmWrite(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(SGM_ADDR);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

static bool sgmRead(uint8_t reg, uint8_t& val) {
  Wire1.beginTransmission(SGM_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)SGM_ADDR, (uint8_t)1) != 1) return false;
  val = Wire1.read();
  return true;
}

void TImpulsePlusBoard::chargerBegin() {
  Wire1.setPins(IIC_SDA_1, IIC_SCL_1);
  Wire1.begin();
  Wire1.setClock(100000);
  chargerService(true);
}

void TImpulsePlusBoard::chargerService(bool force) {
#ifdef WATCH_DIAG_NO_CHG
  return;   // diagnostic: never touch the charger (it stays in its power-on default, charging disabled)
#endif
  if (!force && (long)(millis() - _chg_next) < 0) return;
  _chg_next = millis() + 10000;

  uint8_t r;
  if (!sgmRead(SGM_REG08, r)) {   // no ACK: not present on this board revision, or bus fault
    _chg_ok = false;
    _chg_state = 0;
    _chg_pg = false;
    return;
  }
  _chg_ok = true;
  _chg_pg = (r & 0x02) != 0;
  _chg_state = 1 + ((r >> 3) & 0x03);

  // LilyGO's driver (Llgok/cpp_bus_driver, sgm41562xx.cpp Init + sgm41562.cpp) resets the
  // registers to their power-on values, then writes REG05=0x1A (watchdog off), REG00=0x9F
  // (500 mA in, 4.6 V), REG08=0x00 and REG01=0xA4 (charging on). We do the same, but only
  // rewrite a register that differs, so a charge in progress is never interrupted.
  if (_chg_id == 0xFF) {
    uint8_t id;
    if (sgmRead(SGM_REG0B, id)) _chg_id = id;
  }
  uint8_t v;
  if (sgmRead(SGM_REG05, v) && (v & 0x60)) sgmWrite(SGM_REG05, 0x1A);   // watchdog off (all models)
  if (_chg_id == 0x04) {   // plain SGM41562 (the S/A/B variants use other register layouts)
    if (sgmRead(SGM_REG00, v) && v != 0x9F) sgmWrite(SGM_REG00, 0x9F);   // 500 mA input, VIN_MIN 4.6 V
    if (sgmRead(SGM_REG08, v) && (v & 0x60)) sgmWrite(SGM_REG08, 0x00);  // no limit release / +200 mA
    // power-on defaults LilyGO relies on (its init resets to them):
    if (sgmRead(0x02, v) && (v & 0x3F) != 0x0F) sgmWrite(0x02, 0x0F);    // ICC 128 mA (0.64C)
    if (sgmRead(0x03, v) && v != 0x91) sgmWrite(0x03, 0x91);             // ITERM 3 mA, 2 A discharge limit
    if (sgmRead(0x04, v) && v != 0xA3) sgmWrite(0x04, 0xA3);             // 4.20 V, pre-charge to 3.0 V, recharge -200 mV
  }
  if (_chg_id == 0x09) {   // SGM41562S (what this board has): ICC = 8 + 8*n mA (bits 6:0),
    // VREG = 3.50 V + 10 mV*n (bits 7:1). LilyGO leaves both at power-on values; hold them at or
    // below 128 mA (0.64C for the 200 mAh cell) and 4.20 V whatever the chip came up with.
    if (sgmRead(0x02, v) && (v & 0x7F) > 0x0F) sgmWrite(0x02, 0x0F);
    if (sgmRead(0x04, v) && ((v >> 1) & 0x7F) > 70) sgmWrite(0x04, (uint8_t)((70 << 1) | (v & 0x01)));
  }
  if (sgmRead(SGM_REG01, v) && (v & 0x08)) sgmWrite(SGM_REG01, 0xA4);   // charging on (all models)
  sgmRead(0x02, _chg_regs[0]); sgmRead(0x03, _chg_regs[1]); sgmRead(0x04, _chg_regs[2]);
  sgmRead(0x0C, _chg_regs[3]);
}

// ---- ICM20948 wake-on-motion (V1.0 boards; V1.1 has a QMI8658A and fails the WHO_AM_I check) ----
// Address 0x69, bus P1.08/P0.11 (shared with the charger, Wire1), INT = P0.07 (active high, latched).
// Register sequence follows LilyGO's ICM20948_WE library (wake-on-motion example) and the datasheet:
// gyro off, accelerometer in duty-cycled low-power mode at ~17.6 Hz, WOM compares each sample with
// the previous one against a threshold of 16 LSB (64 mg), WOM interrupt on INT1.
#define ICM_BANK_SEL        0x7F
#define ICM_B0_WHO_AM_I     0x00
#define ICM_B0_LP_CONFIG    0x05
#define ICM_B0_PWR_MGMT_1   0x06
#define ICM_B0_PWR_MGMT_2   0x07
#define ICM_B0_INT_PIN_CFG  0x0F
#define ICM_B0_INT_ENABLE   0x10
#define ICM_B0_INT_STATUS   0x19
#define ICM_B2_ODR_ALIGN    0x09
#define ICM_B2_SMPLRT_DIV1  0x10
#define ICM_B2_SMPLRT_DIV2  0x11
#define ICM_B2_INTEL_CTRL   0x12
#define ICM_B2_WOM_THR      0x13
#define ICM_B2_ACCEL_CFG    0x14
#ifndef WATCH_IMU_WOM_THR
  #define WATCH_IMU_WOM_THR 16        // 4 mg per LSB
#endif

static bool icmWrite(uint8_t bank, uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(ICM20948_ADDRESS);
  Wire1.write(ICM_BANK_SEL); Wire1.write(bank << 4);
  if (Wire1.endTransmission() != 0) return false;
  Wire1.beginTransmission(ICM20948_ADDRESS);
  Wire1.write(reg); Wire1.write(val);
  bool ok = Wire1.endTransmission() == 0;
  if (bank != 0) {   // always leave bank 0 selected
    Wire1.beginTransmission(ICM20948_ADDRESS);
    Wire1.write(ICM_BANK_SEL); Wire1.write(0);
    Wire1.endTransmission();
  }
  return ok;
}

static bool icmRead0(uint8_t reg, uint8_t& val) {   // bank 0 only (it is always the selected bank)
  Wire1.beginTransmission(ICM20948_ADDRESS);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)ICM20948_ADDRESS, (uint8_t)1) != 1) return false;
  val = Wire1.read();
  return true;
}

void TImpulsePlusBoard::imuBegin() {
  _imu_ok = false;
  uint8_t id = 0;
  icmWrite(0, ICM_B0_PWR_MGMT_1, 0x80);                    // device reset
  delay(15);
  icmWrite(0, ICM_B0_PWR_MGMT_1, 0x01);                    // wake, auto clock
  delay(10);
  if (!icmRead0(ICM_B0_WHO_AM_I, id) || id != 0xEA) return;   // not an ICM20948 (V1.1 board or bus fault)

  bool ok = true;
  ok &= icmWrite(0, ICM_B0_PWR_MGMT_2, 0x07);              // gyro off, accelerometer on
  ok &= icmWrite(2, ICM_B2_ODR_ALIGN, 0x01);
  ok &= icmWrite(2, ICM_B2_SMPLRT_DIV1, 0x00);             // ODR = 1125 / (1 + 63) = 17.6 Hz
  ok &= icmWrite(2, ICM_B2_SMPLRT_DIV2, 63);
  ok &= icmWrite(2, ICM_B2_ACCEL_CFG, 0x39);               // +-2 g, DLPF on, DLPFCFG = 7 (needed in cycle mode)
  ok &= icmWrite(2, ICM_B2_WOM_THR, WATCH_IMU_WOM_THR);
  ok &= icmWrite(2, ICM_B2_INTEL_CTRL, 0x03);              // WOM enabled, compare with previous sample
  ok &= icmWrite(0, ICM_B0_INT_PIN_CFG, 0x22);             // INT1 active high, push-pull, latched; I2C bypass on (AK09916 on the bus)
  ok &= icmWrite(0, ICM_B0_INT_ENABLE, 0x08);              // WOM interrupt
  ok &= icmWrite(0, ICM_B0_LP_CONFIG, 0x20);               // accelerometer duty-cycled
  ok &= icmWrite(0, ICM_B0_PWR_MGMT_1, 0x21);              // low-power mode on, auto clock
  if (!ok) return;

  pinMode(ICM20948_INT, INPUT);
  _imu_quiet_until = millis() + 1500;                      // ignore the settling samples
  _imu_next = 0;
  _imu_ok = true;
  magBegin();
}

bool TImpulsePlusBoard::imuPoll() {
  if (!_imu_ok) return false;
  unsigned long now = millis();
  const bool pin = digitalRead(ICM20948_INT) == HIGH;
  // INT pin high: read (and clear) the status at most every 50 ms. Pin low: still read it once a
  // second as a safety net in case the INT line does not reach the MCU.
  if ((long)(now - _imu_next) < 0) return false;
  _imu_next = now + (pin ? 50 : 1000);
  uint8_t st = 0;
  if (!icmRead0(ICM_B0_INT_STATUS, st)) return false;
  if ((long)(now - _imu_quiet_until) < 0) return false;
  if (st & 0x08) { _imu_events++; return true; }
  return false;
}

void TImpulsePlusBoard::gpsQuiet(bool gps_on) {
#if defined(WATCH_DIAG_NO_DCDC) || defined(WATCH_DIAG_NO_DCDC1)
  return;   // diagnostic builds manage the regulators themselves
#endif
  static int8_t state = -1;
  if (state == (gps_on ? 1 : 0)) return;
  state = gps_on ? 1 : 0;
  const bool en = !gps_on;
  uint8_t sd_enabled = 0;
  sd_softdevice_is_enabled(&sd_enabled);
  if (sd_enabled) {
    sd_power_dcdc_mode_set(en ? NRF_POWER_DCDC_ENABLE : NRF_POWER_DCDC_DISABLE);
#if !defined(WATCH_DIAG_NO_DCDC0)
    if (_hv_mode) sd_power_dcdc0_mode_set(en ? NRF_POWER_DCDC_ENABLE : NRF_POWER_DCDC_DISABLE);
#endif
  } else {
    NRF_POWER->DCDCEN = en ? 1 : 0;
    if (_hv_mode) NRF_POWER->DCDCEN0 = en ? 1 : 0;
  }
}

// ---- AK09916 magnetometer (inside the ICM20948), through the ICM I2C bypass ----
#define AK_ADDR      0x0C
#define AK_WIA2      0x01
#define AK_ST1       0x10
#define AK_HXL       0x11
#define AK_CNTL2     0x31
#define AK_CNTL3     0x32

static bool akWrite(uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(AK_ADDR);
  Wire1.write(reg); Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

static bool akRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire1.beginTransmission(AK_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)AK_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire1.read();
  return true;
}

void TImpulsePlusBoard::magBegin() {
  _mag_ok = false;
  uint8_t id = 0;
  if (!akRead(AK_WIA2, &id, 1) || id != 0x09) return;      // no magnetometer: the compass is stubbed out
  akWrite(AK_CNTL3, 0x01);                                 // soft reset
  delay(2);
  _mag_ok = akWrite(AK_CNTL2, 0x00);                       // power-down; measured on demand (single mode)
}

bool TImpulsePlusBoard::magRead(int16_t m[3]) {
  if (!_mag_ok) return false;
  if (!akWrite(AK_CNTL2, 0x01)) return false;              // single measurement
  uint8_t st = 0;
  for (int i = 0; i < 12; i++) {                           // ~8 ms typical
    delay(1);
    if (akRead(AK_ST1, &st, 1) && (st & 0x01)) break;
  }
  if (!(st & 0x01)) return false;
  uint8_t b[8];                                            // HXL..HZH, TMPS, ST2 (reading ST2 ends the measurement)
  if (!akRead(AK_HXL, b, 8)) return false;
  if (b[7] & 0x08) return false;                           // magnetic overflow
  m[0] = (int16_t)(b[0] | (b[1] << 8));
  m[1] = (int16_t)(b[2] | (b[3] << 8));
  m[2] = (int16_t)(b[4] | (b[5] << 8));
  return true;
}

bool TImpulsePlusBoard::accelRead(int16_t a[3]) {
  if (!_imu_ok) return false;
  Wire1.beginTransmission(ICM20948_ADDRESS);
  Wire1.write(0x2D);                                       // ACCEL_XOUT_H (bank 0)
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)ICM20948_ADDRESS, (uint8_t)6) != 6) return false;
  uint8_t b[6];
  for (int i = 0; i < 6; i++) b[i] = Wire1.read();
  a[0] = (int16_t)((b[0] << 8) | b[1]);
  a[1] = (int16_t)((b[2] << 8) | b[3]);
  a[2] = (int16_t)((b[4] << 8) | b[5]);
  return true;
}

// ---- hardware watchdog + boot info ----
bool TImpulsePlusBoard::wdtRunning() const { return (NRF_WDT->RUNSTATUS & 1) != 0; }

void TImpulsePlusBoard::wdtFeed() {
  if (wdtRunning()) NRF_WDT->RR[0] = WDT_RR_RR_Reload;
}

void TImpulsePlusBoard::loop() {
  if (!_wdt_on) {
    _wdt_on = true;
#if WATCH_WDT_SECONDS > 0
    if (!wdtRunning()) {   // after a soft reset it is still running with this same config
      NRF_WDT->CONFIG = (WDT_CONFIG_SLEEP_Run << WDT_CONFIG_SLEEP_Pos) | (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos);
      NRF_WDT->CRV = (uint32_t)WATCH_WDT_SECONDS * 32768UL - 1;
      NRF_WDT->RREN = WDT_RREN_RR0_Msk;
      NRF_WDT->TASKS_START = 1;
    }
#endif
    bootCountSave();
  }
  wdtFeed();
}

void TImpulsePlusBoard::bootCountSave() {
  using namespace Adafruit_LittleFS_Namespace;
  struct { uint32_t magic, count, last_reas; } bc = { 0x42435431, 0, 0 };
  InternalFS.begin();
  File f = InternalFS.open("/bootcnt", FILE_O_READ);
  if (f) {
    if (f.read((uint8_t*)&bc, sizeof(bc)) != sizeof(bc) || bc.magic != 0x42435431) { bc.magic = 0x42435431; bc.count = 0; }
    f.close();
  }
  bc.count++;
  bc.last_reas = s_resetreas;
  _boot_count = bc.count;
  InternalFS.remove("/bootcnt");
  f = InternalFS.open("/bootcnt", FILE_O_WRITE);
  if (f) { f.write((const uint8_t*)&bc, sizeof(bc)); f.close(); }
}

uint32_t TImpulsePlusBoard::resetReasRaw() const { return s_resetreas; }

uint8_t TImpulsePlusBoard::resetCode() const {
  const uint32_t r = s_resetreas;
  if (r & POWER_RESETREAS_DOG_Msk) return 3;
  if (r & POWER_RESETREAS_LOCKUP_Msk) return 5;
  if (r & POWER_RESETREAS_RESETPIN_Msk) return 2;
  if (r & POWER_RESETREAS_SREQ_Msk) return 4;
  if (r & (POWER_RESETREAS_OFF_Msk | POWER_RESETREAS_LPCOMP_Msk | POWER_RESETREAS_VBUS_Msk | POWER_RESETREAS_NFC_Msk)) return 6;
  if (r & POWER_RESETREAS_DIF_Msk) return 7;
  return 1;   // nothing set: power-on / brownout reset
}

const char* TImpulsePlusBoard::resetName() const {
  static const char* const n[] = { "?", "POWER-ON/BROWNOUT", "PIN", "WATCHDOG", "SOFT", "LOCKUP", "WAKE", "DEBUG" };
  return n[resetCode() & 7];
}

bool TImpulsePlusBoard::handleUsbLine(const char* line, Print& out) {
  char b[160];
  if (strcmp(line, "bootinfo") == 0) {
    snprintf(b, sizeof(b), "BOOTINFO reason=%s resetreas=0x%08lX boots=%lu uptime=%lus wdt=%s(%ds)\r\n",
             resetName(), (unsigned long)s_resetreas, (unsigned long)_boot_count, (unsigned long)(millis() / 1000UL),
             wdtRunning() ? "on" : "off", (int)WATCH_WDT_SECONDS);
    out.print(b);
    const uint32_t v = NRF_FICR->INFO.VARIANT;
    const uint32_t ro = NRF_UICR->REGOUT0 & UICR_REGOUT0_VOUT_Msk;
    static const char* const rov[] = { "1.8", "2.1", "2.4", "2.7", "3.0", "3.3", "?", "1.8(default)" };
    snprintf(b, sizeof(b), "HW part=%lx variant=%c%c%c%c hv=%d regout0=%sV dcdc1=%lu dcdc0=%lu pofcon=0x%lX usb=%d batt=%umV\r\n",
             (unsigned long)NRF_FICR->INFO.PART, (char)(v >> 24), (char)(v >> 16), (char)(v >> 8), (char)v,
             (int)_hv_mode, rov[ro & 7], (unsigned long)NRF_POWER->DCDCEN, (unsigned long)NRF_POWER->DCDCEN0,
             (unsigned long)NRF_POWER->POFCON, (int)isExternalPowered(), (unsigned)getBattMilliVolts());
    out.print(b);
    snprintf(b, sizeof(b), "CHG chip=%02X state=%u (0 none,1 idle,2 precharge,3 charging,4 done) vbus_good=%d\r\n",
             (unsigned)getChargerId(), (unsigned)getChargeState(), (int)isChargerInputGood());
    out.print(b);
    return true;
  }
  if (strcmp(line, "ver") == 0) {
    snprintf(b, sizeof(b), "VER %s %s rev=%s wdt=%ds\r\n", FIRMWARE_VERSION, FIRMWARE_BUILD_DATE, WATCH_GIT_REV, (int)WATCH_WDT_SECONDS);
    out.print(b);
    return true;
  }
#if defined(WATCH_USB_CLI) && ENV_INCLUDE_GPS == 1
  if (strcmp(line, "gpsinfo") == 0) {   // read-only: satellite counts only (no position)
    watchGpsInfo(out);
    return true;
  }
#endif
  if (strcmp(line, "uptime") == 0) {
    snprintf(b, sizeof(b), "UPTIME %lus\r\n", (unsigned long)(millis() / 1000UL));
    out.print(b);
    return true;
  }
  if (strcmp(line, "wdt test") == 0) {   // deliberately wedge the chip: the watchdog must reset it
    out.print(wdtRunning() ? "WDT test: hanging with interrupts off, expect a reset\r\n" : "WDT test: watchdog not running, refusing\r\n");
    if (!wdtRunning()) return true;
    Serial.flush();
    delay(100);
    __disable_irq();
    while (true) { }
  }
  return false;
}

void TImpulsePlusBoard::pollUsbCli() {
  static char buf[40];
  static uint8_t n = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (n > 0) { buf[n] = 0; n = 0; handleUsbLine(buf, Serial); }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;   // overlong line: discard
    }
  }
}
