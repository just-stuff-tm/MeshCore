#include "GpsLog.h"
#include <string.h>
#include "Trail.h"
#include "target.h"

#if defined(WATCH_GPSLOG) && defined(QSPIFLASH)
#include <CustomLFS_QSPIFlash.h>

#define GL_FILES        8
#define GL_REC_SIZE     32
#define GL_PER_FILE     1024            // 32 KB per file, 256 KB ring = 8192 records (68 h at 30 s)
#define GL_BATCH        8

static GpsLogRec g_pending[GL_BATCH];
static uint8_t   g_npending = 0;
static bool      g_init = false;
static bool      g_ok = false;
static uint8_t   g_cur = 0;             // file being appended to
static uint16_t  g_cur_count = 0;       // records in it
static uint32_t  g_seq = 0;             // last used sequence number

static uint8_t csumOf(const GpsLogRec& r) {
  const uint8_t* p = (const uint8_t*)&r;
  uint8_t x = 0;
  for (int i = 0; i < GL_REC_SIZE - 1; i++) x ^= p[i];
  return x;
}

static void fname(char* out, uint8_t i) { out[0] = '/'; out[1] = 'g'; out[2] = 'l'; out[3] = '0' + i; out[4] = 0; }

static void gpsLogInit() {
  if (g_init) return;
  g_init = true;
#ifdef TIMPULSE_BOOTLOG
  Serial.printf("[gl] init qspi=%d\r\n", (int)QSPIFlash._qspi_initialized);
#endif
  if (!QSPIFlash._qspi_initialized) return;
  g_ok = true;
  uint32_t best_seq = 0; int best_file = -1; uint16_t best_count = 0; bool best_torn = false;
  for (uint8_t i = 0; i < GL_FILES; i++) {
    char fn[8]; fname(fn, i);
    if (!QSPIFlash.exists(fn)) continue;
    Adafruit_LittleFS_Namespace::File f = QSPIFlash.open(fn, Adafruit_LittleFS_Namespace::FILE_O_READ);
    if (!f) continue;
    uint32_t sz = f.size();
    uint16_t n = sz / GL_REC_SIZE;
    if (n > 0) {
      GpsLogRec r;
      f.seek((n - 1) * GL_REC_SIZE);
      if (f.read((uint8_t*)&r, GL_REC_SIZE) == GL_REC_SIZE && csumOf(r) == r.csum &&
          (best_file < 0 || r.seq > best_seq)) {
        best_seq = r.seq; best_file = i; best_count = n; best_torn = (sz % GL_REC_SIZE) != 0;
      }
    }
    f.close();
  }
  if (best_file >= 0) {
    g_seq = best_seq; g_cur = best_file;
    g_cur_count = best_torn ? GL_PER_FILE : best_count;   // a torn tail: start the next file
  }
}

static void writeBatch(const GpsLogRec* recs, uint8_t n) {
  uint8_t done = 0;
  while (done < n) {
    if (g_cur_count >= GL_PER_FILE) {                     // ring: move on and erase the oldest file
      g_cur = (g_cur + 1) % GL_FILES;
      char fn[8]; fname(fn, g_cur);
      QSPIFlash.remove(fn);
      g_cur_count = 0;
    }
    uint16_t room = GL_PER_FILE - g_cur_count;
    uint16_t take = (n - done) < room ? (n - done) : room;
    char fn[8]; fname(fn, g_cur);
#ifdef TIMPULSE_BOOTLOG
    Serial.printf("[gl] open %s\r\n", fn);
#endif
    Adafruit_LittleFS_Namespace::File f = QSPIFlash.open(fn, Adafruit_LittleFS_Namespace::FILE_O_WRITE);
    if (!f) return;                                       // drop the batch rather than block
#ifdef TIMPULSE_BOOTLOG
    Serial.printf("[gl] write %u\r\n", take);
#endif
    f.write((const uint8_t*)&recs[done], (size_t)take * GL_REC_SIZE);
#ifdef TIMPULSE_BOOTLOG
    Serial.printf("[gl] close\r\n");
#endif
    f.close();
    g_cur_count += take;
    done += take;
  }
}

void gpsLogFlush() {
  gpsLogInit();
  if (!g_ok || g_npending == 0) { g_npending = 0; return; }
#ifdef TIMPULSE_BOOTLOG
  Serial.printf("[gl] flush %u recs cur=%u cnt=%u\r\n", g_npending, g_cur, g_cur_count);
  unsigned long t0 = millis();
#endif
  writeBatch(g_pending, g_npending);
#ifdef TIMPULSE_BOOTLOG
  Serial.printf("[gl] flushed in %lu ms\r\n", millis() - t0);
#endif
  g_npending = 0;
}

void gpsLogAdd(GpsLogRec& r) {
  gpsLogInit();
  if (!g_ok) return;
  r.seq = ++g_seq;
  r.csum = csumOf(r);
  g_pending[g_npending++] = r;
  if (g_npending >= GL_BATCH) gpsLogFlush();
}

static void printRec(Print& out, const GpsLogRec& r) {
  char line[120];
  snprintf(line, sizeof(line), "%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%.6f,%.6f,%u,%u\r\n",
    (unsigned long)r.seq, (unsigned long)r.up_s, (unsigned long)r.epoch, r.in_view, r.used, r.best_snr,
    r.strong, r.tracked, r.fix_type, r.flags, r.lat / 1000000.0, r.lon / 1000000.0, r.batt_mv, r.imu_events);
  out.print(line);
}

void gpsLogDump(Print& out) {
  gpsLogInit();
  out.print("GPSLOG BEGIN\r\n");
  out.print("seq,up_s,epoch,view,used,best_snr,ge30,tracked,fix,flags,lat,lon,batt_mv,imu_ev\r\n");
  uint32_t bad = 0, total = 0;
  if (g_ok) {
    for (uint8_t k = 1; k <= GL_FILES; k++) {             // oldest file first: the one after the current
      uint8_t i = (g_cur + k) % GL_FILES;
      char fn[8]; fname(fn, i);
      if (!QSPIFlash.exists(fn)) continue;
      Adafruit_LittleFS_Namespace::File f = QSPIFlash.open(fn, Adafruit_LittleFS_Namespace::FILE_O_READ);
      if (!f) continue;
      GpsLogRec r;
      while (f.read((uint8_t*)&r, GL_REC_SIZE) == GL_REC_SIZE) {
        if (csumOf(r) != r.csum) { bad++; continue; }
        printRec(out, r); total++;
        if ((total & 63) == 0) board.wdtFeed();
      }
      f.close();
    }
  }
  for (uint8_t i = 0; i < g_npending; i++) { printRec(out, g_pending[i]); total++; }
  char tail[64];
  snprintf(tail, sizeof(tail), "GPSLOG END records=%lu bad=%lu\r\n", (unsigned long)total, (unsigned long)bad);
  out.print(tail);
}

bool gpsLogClear() {
  gpsLogInit();
  g_npending = 0;
  if (!g_ok) return false;
  for (uint8_t i = 0; i < GL_FILES; i++) { char fn[8]; fname(fn, i); QSPIFlash.remove(fn); }
  g_cur = 0; g_cur_count = 0;      // sequence numbers keep counting
  return true;
}

bool gpsLogHandleLine(const char* line, Print& out) {
  if (board.handleUsbLine(line, out)) return true;   // bootinfo / ver / uptime / wdt test
  if (strncmp(line, "gpslog", 6) != 0) return trail::handleLine(line, out);   // trail / compass commands
#ifdef TIMPULSE_BOOTLOG
  Serial.printf("[gl] cmd '%s'\r\n", line);
#endif
  const char* a = line + 6;
  while (*a == ' ') a++;
  if (*a == 0) gpsLogDump(out);
  else if (strcmp(a, "clear") == 0) out.print(gpsLogClear() ? "GPSLOG cleared\r\n" : "GPSLOG no flash\r\n");
  else if (strcmp(a, "flush") == 0) { gpsLogFlush(); out.print("GPSLOG flushed\r\n"); }
  else out.print("GPSLOG usage: gpslog | gpslog flush | gpslog clear\r\n");
  return true;
}

void gpsLogPoll() {
  static char buf[40]; static uint8_t n = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (n > 0) { buf[n] = 0; n = 0; gpsLogHandleLine(buf, Serial); }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;                                              // overlong line: discard
    }
  }
}

#else   // no QSPI flash log in this build
void gpsLogAdd(GpsLogRec&) {}
void gpsLogFlush() {}
void gpsLogDump(Print& out) { out.print("GPSLOG BEGIN\r\nGPSLOG END records=0 bad=0\r\n"); }
bool gpsLogClear() { return false; }
bool gpsLogHandleLine(const char*, Print&) { return false; }
void gpsLogPoll() {}
#endif
