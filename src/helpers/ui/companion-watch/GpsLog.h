#pragma once
// Always-on compact GPS stats log in the QSPI flash (ring of 8 files x 1024 x 32-byte records).
// UITask adds one record every 30 s while the GPS setting is on; records are batched in RAM and
// written 8 at a time. USB serial commands (non-rescue mode and CLI rescue): "gpslog" dumps CSV,
// "gpslog flush" writes the RAM batch, "gpslog clear" erases the log.
#include <Arduino.h>
#include <stdint.h>

struct GpsLogRec {          // 32 bytes
  uint32_t seq;             // 0   monotonically increasing, survives reboots
  uint32_t up_s;            // 4   seconds since boot
  uint32_t epoch;           // 8   RTC time (0 / small = clock not set yet)
  int32_t  lat;             // 12  micro-degrees (last fix when stale)
  int32_t  lon;             // 16
  uint16_t batt_mv;         // 20
  uint16_t imu_events;      // 22  motion events since boot (low 16 bits)
  uint8_t  in_view;         // 24
  uint8_t  used;            // 25
  uint8_t  best_snr;        // 26  dB-Hz
  uint8_t  strong;          // 27  satellites >= 30 dB-Hz
  uint8_t  fix_type;        // 28  0 none, 1 valid/unknown mode, 2 = 2D, 3 = 3D
  uint8_t  flags;           // 29  b0 gps setting on, b1 receiver on, b2 motion sleep, b3 fix valid,
                            //     b4 screen on, b5 IMU present, b6 position is last (stale) fix, b7 external power
  uint8_t  tracked;         // 30  satellites with any C/N0
  uint8_t  csum;            // 31  XOR of bytes 0..30
};

void gpsLogAdd(GpsLogRec& r);                                 // fills seq + csum, buffers, flushes when 8 are pending
void gpsLogFlush();
void gpsLogDump(Print& out);
bool gpsLogClear();
bool gpsLogHandleLine(const char* line, Print& out);          // true if it was a gpslog command
void gpsLogPoll();                                            // reads USB serial lines (use when nothing else reads Serial)
