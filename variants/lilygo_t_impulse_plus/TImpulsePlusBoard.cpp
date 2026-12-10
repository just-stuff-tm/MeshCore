#include <Arduino.h>
#include <Wire.h>

#include "TImpulsePlusBoard.h"

void TImpulsePlusBoard::begin() {
  NRF52BoardDCDC::begin();   // REG1 DC/DC (DCC has its 10 uH inductor on this board)

  // REG0 DC/DC: only does anything in high-voltage mode (VDDH supplied); the DCCH inductor
  // (L5, 10 uH) is fitted on the V1.x schematic, so enable it when the chip reports HV mode.
  _hv_mode = (NRF_POWER->MAINREGSTATUS & POWER_MAINREGSTATUS_MAINREGSTATUS_Msk) != 0;
  if (_hv_mode) {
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
