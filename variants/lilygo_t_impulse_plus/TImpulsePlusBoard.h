#pragma once

#include <MeshCore.h>
#include <Arduino.h>
#include <helpers/NRF52Board.h>

class TImpulsePlusBoard : public NRF52BoardDCDC {
protected:
  uint8_t btn_prev_state;
  uint16_t _batt_mv = 0;
  unsigned long _batt_ms = 0;
  bool _chg_ok = false;
  bool _chg_pg = false;
  uint8_t _chg_state = 0;
  uint8_t _chg_id = 0xFF;
  bool _hv_mode = false;
  uint8_t _chg_regs[4] = {0, 0, 0, 0};   // REG02, REG03, REG04, REG0C (for the debug log)
  unsigned long _chg_next = 0;
  // ICM20948 wake-on-motion (accelerometer only, duty-cycled low-power mode)
  bool _imu_ok = false;
  unsigned long _imu_next = 0;
  unsigned long _imu_quiet_until = 0;
  uint32_t _imu_events = 0;
  bool _mag_ok = false;
  void magBegin();
  // nRF52840 hardware watchdog + reset bookkeeping (see TImpulsePlusBoard.cpp)
  bool _wdt_on = false;
  uint32_t _boot_count = 0;
  void bootCountSave();

public:
  TImpulsePlusBoard() : NRF52Board("T-Impulse-Plus_OTA") {}
  void begin();
  // Hardware watchdog (WATCH_WDT_SECONDS, runs in sleep, pauses on the debugger). Started on the
  // first loop() after setup() and fed every loop; long loops (USB dumps) call wdtFeed() themselves.
  void loop() override;
  void wdtFeed();
  bool wdtRunning() const;
  uint32_t resetReasRaw() const;             // RESETREAS captured at boot (then cleared)
  uint8_t resetCode() const;                 // 1 power-on, 2 pin, 3 watchdog, 4 soft, 5 lockup, 6 wake, 7 debug
  const char* resetName() const;
  uint32_t bootCount() const { return _boot_count; }
  bool handleUsbLine(const char* line, Print& out);   // bootinfo / ver / uptime / wdt test
  void pollUsbCli();                                  // line reader on USB serial for handleUsbLine

#if defined(P_LORA_TX_LED)
  void onBeforeTransmit() override {
    digitalWrite(P_LORA_TX_LED, HIGH);   // turn TX LED on
  }
  void onAfterTransmit() override {
    digitalWrite(P_LORA_TX_LED, LOW);   // turn TX LED off
  }
#endif

  // Battery: P0.05 (AIN3) behind a 1:1 divider (100K/100K, 10nF) that is switched
  // from VBAT by Q4 via P0.25 (HIGH = measure). 3.0V reference, 12 bit.
  // Cached for 2 s: the old 110 ms of delay() on every call stalled the main loop
  // (the UI asks for the battery on every redraw), long enough to overflow the GPS UART buffer.
  uint16_t getBattMilliVolts() override {
    chargerService();
    if (_batt_ms != 0 && (uint32_t)(millis() - _batt_ms) < 2000) return _batt_mv;

    digitalWrite(BATTERY_MEASUREMENT_CONTROL, HIGH);  // divider on
    analogReadResolution(12);
    analogReference(AR_INTERNAL_3_0);                 // 3.0V full scale
    delay(10);                                        // divider/10nF settle (RC = 0.5 ms)
    (void)analogRead(BATTERY_ADC_DATA);               // discard first sample
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += analogRead(BATTERY_ADC_DATA);
    digitalWrite(BATTERY_MEASUREMENT_CONTROL, LOW);   // divider off (no drain)

    _batt_mv = (uint16_t)((sum / 8.0f) * (3000.0f / 4096.0f) * 2.0f + 0.5f);
    _batt_ms = millis() ? millis() : 1;
    return _batt_mv;
  }

  // SGM41562 charger, I2C 0x03 on P1.08 (SDA) / P0.11 (SCL). Out of power-on reset it sits
  // in "default mode" with charging DISABLED (REG01 CEB=1) and a watchdog that resets
  // it back to that state, so the firmware must enable charging and stop the watchdog.
  void chargerBegin();
  void imuBegin();                           // ICM20948 on the charger bus (Wire1), wake-on-motion armed
  bool imuPoll();                            // true once per motion event (cheap: reads the INT pin)
  bool imuPresent() const { return _imu_ok; }
  uint32_t imuEvents() const { return _imu_events; }
  // AK09916 magnetometer inside the ICM20948, reached through the ICM's I2C bypass at 0x0C
  bool magPresent() const { return _mag_ok; }
  bool magRead(int16_t m[3]);              // single measurement (~8 ms), raw 0.15 uT/LSB, AK09916 axes
  bool accelRead(int16_t a[3]);            // raw accelerometer (+-2 g, 16384 LSB/g), ICM axes
  // nRF52840 DC/DC converters (REG1, and REG0 in high-voltage mode) radiate into the GPS L1 band on
  // this board: with them on the MIA-M10Q hears 0-1 satellites, with them off 12 in seconds. So they
  // run only while the GPS receiver is off.
  void gpsQuiet(bool gps_on);
  void chargerService(bool force = false);   // call often; rate-limits itself to every 10 s
  // 0 = charger not answering, 1 = not charging, 2 = pre-charge, 3 = charging, 4 = charge done
  uint8_t getChargeState() const { return _chg_state; }
  bool isChargerInputGood() const { return _chg_pg; }   // charger sees valid VBUS
  bool isHighVoltageMode() const { return _hv_mode; }   // nRF52840 REG0 in use (VDDH supplied)
  uint8_t getChargerReg(int i) const { return _chg_regs[i & 3]; }
  uint8_t getChargerId() const { return _chg_id; }   // REG0B: 0x04 = SGM41562, 0xFF = unknown

  const char* getManufacturerName() const override {
    return "LilyGo T-Impulse-Plus";
  }

  void shutdownPeripherals() override {
    // power off system
    NRF52Board::shutdownPeripherals();

    // turn off 3.3v
    digitalWrite(RT9080_EN, LOW);
  }
};
