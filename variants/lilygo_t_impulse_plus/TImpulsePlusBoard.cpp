#include <Arduino.h>
#include <Wire.h>

#include "TImpulsePlusBoard.h"

void TImpulsePlusBoard::begin() {
  NRF52BoardDCDC::begin();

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

  // Same values LilyGO's own driver writes at init (REG05 0x1A, REG01 0xA4), but only when needed:
  // watchdog off (any write also restarts it, and a plug-in event re-arms it to 40 s), charging on.
  uint8_t v;
  // REG00: input current limit 500 mA (LilyGO: "USB charge 5V 500mA"), input voltage limit 4.6 V.
  // That is the power-on value, so this only repairs a charger left in another state. The battery
  // charge current (REG02) stays at its 128 mA default: 0.64C for the 200 mAh cell, and the
  // 500 mA input limit has to feed the system as well.
  if (sgmRead(SGM_REG00, v) && v != 0x9F) sgmWrite(SGM_REG00, 0x9F);
  if (sgmRead(SGM_REG05, v) && (v & 0x60)) sgmWrite(SGM_REG05, 0x1A);
  if (sgmRead(SGM_REG01, v) && (v & 0x08)) sgmWrite(SGM_REG01, 0xA4);
}
