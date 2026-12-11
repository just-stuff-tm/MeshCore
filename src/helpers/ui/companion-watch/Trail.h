#pragma once
// T-Impulse Plus breadcrumb trails, backtrack navigation (arrow + haptic retrace) and AK09916 compass.
//
// Storage (QSPI flash, separate from gpslog): one file per trail (/t<id>, 20-byte points) plus an
// index (/tidx). A crumb is logged every 30 s or after ~46 m (50 yd), only with a valid fix, while
// recording. Limits: 20 trails, 32768 points in total (640 KB), 8192 points per trail, 4 pinned
// ("fav") trails. When a limit is hit the oldest unpinned, not-recording trail is deleted.
// Settings (recording, backtrack, buzz, target, selection, compass calibration) live in
// /watch_trail on the internal flash.
// No LoRa transmit anywhere in here (the phase 2 private-channel tracker is not compiled in).
#include <Arduino.h>
#include <stdint.h>

class LocationProvider;

#define TRAIL_MAX          20
#define TRAIL_MAX_PINS     4
#define TRAIL_BUDGET       32768UL
#define TRAIL_MAX_POINTS   8192UL
#define TRAIL_NAME_LEN     10      // short name: one 64 px row of the 6 px font

// trail flags
#define TRF_PINNED    0x01
#define TRF_SYNCED    0x02      // the app has pulled it (cleared again when new points are added)
#define TRF_UPLOADED  0x04      // came from the app
#define TRF_OPEN      0x08      // being recorded
#define TRF_PARTIAL   0x10      // upload in progress (deleted at boot if left over)

struct TrailPt {            // 20 bytes, also the BLE wire format (first 18 bytes)
  uint32_t epoch;           // RTC time
  int32_t  lat, lon;        // micro-degrees
  int16_t  alt_m;           // metres
  uint16_t spd_cms;         // cm/s
  uint16_t crs_cdeg;        // centi-degrees, 0xFFFF = unknown
  uint8_t  rsv;
  uint8_t  csum;            // XOR of bytes 0..18 ^ 0xA5
};

struct TrailMeta {          // 16 bytes (also the BLE list entry)
  uint16_t id;              // 1..65535, never reused until it wraps
  uint8_t  flags;
  uint8_t  rsv;
  uint32_t start_epoch;
  uint32_t end_epoch;
  uint32_t points;
};

struct TrailNav {
  bool fix = false;         // current fix
  bool trail = false;       // the selected trail has at least one point
  bool target = false;      // distance/bearing below are valid
  float dist_m = 0;
  float bearing = 0;        // true bearing to the target, degrees
  bool heading_ok = false;
  float heading = 0;        // true heading of the fob's "up", degrees
  char src = '-';           // 'G' = GPS course, 'M' = magnetometer, '-' = none
  bool done = false;        // arrived at the start
  uint32_t left = 0;        // retrace: points left to the start
  uint16_t id = 0;          // trail being followed
};

namespace trail {
  void begin(void (*buzz)(uint8_t), void (*gpsOn)());
  void loop(LocationProvider* loc, bool back_active, bool compass_wanted);
  void flush();

  bool recording();
  bool setRecording(bool on);     // on = new trail; off discards a trail < 2 points or < 10 m
  bool resume(uint16_t id);       // continue recording into an existing trail
  bool lastStopDiscarded();
  uint16_t activeId();            // trail being recorded (0 = none)
  uint32_t activePoints();
  int  count();
  const TrailMeta* metaAt(int i); // 0 = oldest
  const TrailMeta* find(uint16_t id);
  int  pins();
  bool clearAll();
  bool remove(uint16_t id);
  int  setPinned(uint16_t id, bool on);   // 0 ok, <0 error (-3 = pins full, -2 = not found)
  bool setSynced(uint16_t id, bool on);

  uint16_t selectedId();          // backtrack trail (0 = the newest)
  uint16_t followId();            // the trail backtrack actually uses
  void select(uint16_t id);
  void selectNext();              // cycles newest -> older -> ... -> newest

  bool backtrack();               // backtrack mode: navigation + haptic cues run (screen on or off, any page)
  void setBacktrack(bool on);
  bool buzzOn();
  void setBuzz(bool on);
  uint8_t target();               // 0 = retrace (point by point), 1 = straight to the start
  void setTarget(uint8_t t);
  const TrailNav& nav();

  bool motion(LocationProvider* loc, float& mph, float& course);   // false: no fix / not reported
  bool compassOk();
  bool compassCalibrated();
  bool compassHeading(float& deg);   // true heading (declination applied)
  void compassCalStart();
  int  compassCalLeft();             // seconds left, -1 = not calibrating
  int8_t compassCalResult();         // last result: 1 ok, 0 failed, -1 none
  const char* cardinal(float deg);

  const char* name(uint16_t id);  // short name, "" when unnamed
  bool setName(uint16_t id, const char* s, int len);
  bool clock12();                 // clock screen: true = 12-hour (default), false = 24-hour
  void setClock12(bool on);
  bool handleLine(const char* line, Print& out);                   // USB CLI
  int  getVars(char* out, int room);                               // companion custom vars
  bool setVar(const char* name, const char* value);
  // companion binary command (CMD_WATCH_TRAIL): >0 = reply frame length in out, 0 = OK, <0 = -error code
  int  handleBle(const uint8_t* in, int len, uint8_t* out, int room);
}
