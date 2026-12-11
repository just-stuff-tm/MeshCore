#include <Arduino.h>
#include "target.h"
#include <helpers/ArduinoHelpers.h>
#include <helpers/sensors/MicroNMEALocationProvider.h>

TImpulsePlusBoard board;

RADIO_CLASS radio = new Module(P_LORA_NSS, P_LORA_DIO_1, P_LORA_RESET, P_LORA_BUSY, SPI);

WRAPPER_CLASS radio_driver(radio, board);

VolatileRTCClock fallback_clock;
AutoDiscoverRTCClock rtc_clock(fallback_clock);

#ifdef ENV_INCLUDE_GPS
NmeaGpsDriver gps_driver(Serial1);
MicroNMEALocationProvider nmea(gps_driver, &rtc_clock);
EnvironmentSensorManager sensors = EnvironmentSensorManager(nmea);
#else
EnvironmentSensorManager sensors = EnvironmentSensorManager();
#endif

#ifdef DISPLAY_CLASS
  DISPLAY_CLASS display;
  MomentaryButton user_btn(PIN_USER_BTN, 1000, true);
  UITask ui_task(&board, &display);
#endif

bool radio_init() {
  rtc_clock.begin(Wire);

  return radio.std_init(&SPI);
}

mesh::LocalIdentity radio_new_identity() {
  RadioNoiseListener rng(radio);
  return mesh::LocalIdentity(&rng);  // create new random identity
}

#if defined(WATCH_USB_CLI) && defined(ENV_INCLUDE_GPS)
// USB 'gpsinfo': receiver state and satellite counts (read-only, no coordinates)
void watchGpsInfo(Print& out) {
  LocationProvider* l = sensors.getLocationProvider();
  if (l == NULL) { out.print("GPSINFO none\r\n"); return; }
  LocationProvider::SkyView sv;
  l->getSkyView(sv);
  char b[120];
  snprintf(b, sizeof(b), "GPSINFO on=%d active=%d valid=%d used=%u in_view=%u tracked=%u strong=%u best=%udBHz\r\n",
           (int)l->isGpsOn(), (int)l->isActive(), (int)l->isValid(), sv.used, sv.inView, sv.tracked, sv.strong, sv.bestSnr);
  out.print(b);
}
#endif
