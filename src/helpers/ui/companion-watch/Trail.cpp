#include "Trail.h"
#include <string.h>
#include <math.h>

#if defined(WATCH_TRAIL) && defined(QSPIFLASH)
#include "target.h"
#include <helpers/sensors/LocationProvider.h>
#include <CustomLFS_QSPIFlash.h>
#include <InternalFileSystem.h>

using namespace Adafruit_LittleFS_Namespace;

#define TR_REC         20
#define TR_BATCH       4
#define TR_PERIOD_MS   30000UL
#define TR_MOVE_M      46.0           // 50 yd
#define TR_ARRIVE_M    15.0
#define TR_CUE_DEG     30.0f
#define TR_CUE_CLEAR   20.0f
#define TR_CUE_GAP_MS  8000UL
#define TR_MOVING_MPH  1.0f
#define TR_CAL_MS      20000UL
#define TR_CFG_FILE    "/watch_trail"
#define TR_CFG_MAGIC   0x544C5232UL   // 'TLR2'
#define TR_IDX_FILE    "/tidx"
#define TR_IDX_MAGIC   0x54494458UL   // 'TIDX'
#ifndef WATCH_MAG_DECL_DEG
  #define WATCH_MAG_DECL_DEG (-10.5f) // central PA, degrees (west negative)
#endif

struct TrailCfg {
  uint32_t magic;
  uint8_t rec, back, buzz, target;
  uint16_t sel_id;
  int16_t rot;                        // fob "up" vs ICM +X, degrees
  int16_t decl10;                     // declination x10
  uint8_t mag_cal, clock24;           // clock24: 0 = 12-hour clock (default), 1 = 24-hour
  float off[3], scl[3];
};
struct IdxHdr { uint32_t magic; uint16_t next_id; uint16_t n; };
struct TrailName { uint16_t id; char s[TRAIL_NAME_LEN + 1]; uint8_t pad; };   // stored after the metas in /tidx

static TrailCfg cfg;
static void (*g_buzz)(uint8_t) = NULL;
static void (*g_gpsOn)() = NULL;
static bool g_store_init = false;
static bool g_fs_ok = false;
static TrailMeta g_meta[TRAIL_MAX];
static int g_n = 0;
static TrailName g_names[TRAIL_MAX];
static int g_nn = 0;
static uint16_t g_next_id = 1;
static bool g_idx_dirty = false;
static TrailPt g_pend[TR_BATCH];
static uint8_t g_npend = 0;
static uint16_t g_up_id = 0;          // upload in progress
static unsigned long g_last_log = 0;
static bool g_have_last = false;
static int32_t g_last_lat = 0, g_last_lon = 0;
static unsigned long g_next_tick = 0;
static TrailNav g_nav;
static bool g_back_was = false;
static uint32_t g_nav_i = UINT32_MAX; // retrace target point
static uint32_t g_back_end = 0;       // points logged after backtrack started are not targets
static uint16_t g_nav_id = 0;
static bool g_off_course = false;
static unsigned long g_last_cue = 0;
// compass
static unsigned long g_next_mag = 0;
static bool g_head_ok = false;
static float g_hs = 0, g_hc = 1;      // smoothed heading vector (sin, cos)
static unsigned long g_head_ms = 0;
static unsigned long g_cal_end = 0;
static int16_t g_cmin[3], g_cmax[3];
static int8_t g_cal_result = -1;
static int16_t g_raw_m[3], g_raw_a[3];

static uint8_t csumOf(const TrailPt& p) {
  const uint8_t* b = (const uint8_t*)&p; uint8_t x = 0xA5;
  for (int i = 0; i < TR_REC - 1; i++) x ^= b[i];
  return x;
}
static bool readPt(uint16_t id, uint32_t i, TrailPt& p);
static bool deleteAt(int i);
static bool g_discarded = false;      // the last stop threw the trail away (too short)
// a closed trail too short to keep: < 2 points or < 10 m (about 30 ft) of track
static bool isStub(int k) {
  const TrailMeta& m = g_meta[k];
  if (m.flags & (TRF_OPEN | TRF_UPLOADED | TRF_PARTIAL)) return false;
  if (m.points < 2) return true;
  if (m.points > 200) return false;
  TrailPt a, b;
  if (!readPt(m.id, 0, a)) return false;
  float d = 0;
  for (uint32_t i = 1; i < m.points && d < 10.0f; i++) {
    if (!readPt(m.id, i, b)) return false;
    float dy = (b.lat - a.lat) * 0.1113f;                                   // m per micro-degree
    float dx = (b.lon - a.lon) * 0.1113f * cosf(a.lat * 1e-6f * (float)M_PI / 180.0f);
    d += sqrtf(dx * dx + dy * dy);
    a = b;
  }
  return d < 10.0f;
}
static void fname(char* o, uint16_t id) { snprintf(o, 10, "/t%u", (unsigned)id); }

static void saveCfg() {
  InternalFS.remove(TR_CFG_FILE);
  File f = InternalFS.open(TR_CFG_FILE, FILE_O_WRITE);
  if (f) { f.write((const uint8_t*)&cfg, sizeof(cfg)); f.close(); }
}
static void defaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = TR_CFG_MAGIC; cfg.buzz = 1;
  cfg.decl10 = (int16_t)lroundf(WATCH_MAG_DECL_DEG * 10.0f);
  for (int i = 0; i < 3; i++) cfg.scl[i] = 1.0f;
}
static void saveIdx() {
  g_idx_dirty = false;
  if (!g_fs_ok) return;
  QSPIFlash.remove(TR_IDX_FILE);
  File f = QSPIFlash.open(TR_IDX_FILE, FILE_O_WRITE);
  if (!f) return;
  IdxHdr h = { TR_IDX_MAGIC, g_next_id, (uint16_t)g_n };
  f.write((const uint8_t*)&h, sizeof(h));
  f.write((const uint8_t*)g_meta, sizeof(TrailMeta) * g_n);
  for (int k = 0; k < g_nn; ) {     // names of deleted trails go with them
    bool live = false;
    for (int i = 0; i < g_n; i++) if (g_meta[i].id == g_names[k].id) { live = true; break; }
    if (live) k++; else { g_names[k] = g_names[g_nn - 1]; g_nn--; }
  }
  uint16_t nn = (uint16_t)g_nn;
  f.write((const uint8_t*)&nn, sizeof(nn));
  f.write((const uint8_t*)g_names, sizeof(TrailName) * g_nn);
  f.close();
}
static int idxOf(uint16_t id) { for (int i = 0; i < g_n; i++) if (g_meta[i].id == id) return i; return -1; }
static int openIdx() { for (int i = 0; i < g_n; i++) if (g_meta[i].flags & TRF_OPEN) return i; return -1; }
static uint32_t totalPoints() { uint32_t t = 0; for (int i = 0; i < g_n; i++) t += g_meta[i].points; return t; }

static void storeInit() {
  if (g_store_init) return;
  g_store_init = true;
  g_fs_ok = QSPIFlash._qspi_initialized;
  if (!g_fs_ok) return;
  File f = QSPIFlash.open(TR_IDX_FILE, FILE_O_READ);
  if (f) {
    IdxHdr h;
    if (f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) && h.magic == TR_IDX_MAGIC && h.n <= TRAIL_MAX &&
        f.read((uint8_t*)g_meta, sizeof(TrailMeta) * h.n) == (int)(sizeof(TrailMeta) * h.n)) {
      g_n = h.n; g_next_id = h.next_id ? h.next_id : 1;
      uint16_t nn = 0;              // older index files have no names
      if (f.read((uint8_t*)&nn, sizeof(nn)) == sizeof(nn) && nn <= TRAIL_MAX &&
          f.read((uint8_t*)g_names, sizeof(TrailName) * nn) == (int)(sizeof(TrailName) * nn)) {
        g_nn = nn;
        for (int k = 0; k < g_nn; k++) g_names[k].s[TRAIL_NAME_LEN] = 0;
      }
    }
    f.close();
  }
  bool changed = false;
  for (int i = 0; i < g_n; ) {      // points from the file sizes (a lost RAM batch / torn write is dropped)
    char fn[10]; fname(fn, g_meta[i].id);
    bool keep = !(g_meta[i].flags & TRF_PARTIAL);
    uint32_t pts = 0;
    if (keep) {
      File t = QSPIFlash.open(fn, FILE_O_READ);
      if (t) { pts = t.size() / TR_REC; t.close(); }
    }
    if (!keep) {
      QSPIFlash.remove(fn);
      memmove(&g_meta[i], &g_meta[i + 1], sizeof(TrailMeta) * (g_n - i - 1)); g_n--; changed = true;
      continue;
    }
    if (pts != g_meta[i].points) { g_meta[i].points = pts; changed = true; }
    if ((g_meta[i].flags & TRF_OPEN) && !cfg.rec) { g_meta[i].flags &= ~TRF_OPEN; changed = true; }
    i++;
  }
  if (cfg.rec && openIdx() < 0) { cfg.rec = 0; saveCfg(); }
  for (int i = g_n - 1; i >= 0; i--) if (isStub(i)) { deleteAt(i); changed = true; }   // empty leftovers
  if (changed) saveIdx();
}

void trail::flush() {
  if (g_npend > 0) {
    int a = openIdx();
    if (g_fs_ok && a >= 0) {
      char fn[10]; fname(fn, g_meta[a].id);
      File f = QSPIFlash.open(fn, FILE_O_WRITE);     // opens at the end (append)
      if (f) { f.write((const uint8_t*)g_pend, (size_t)g_npend * TR_REC); f.close(); }
    }
    g_npend = 0;
  }
  if (g_idx_dirty) saveIdx();
}

static bool deleteAt(int i) {
  if (i < 0 || i >= g_n) return false;
  char fn[10]; fname(fn, g_meta[i].id);
  QSPIFlash.remove(fn);
  if (cfg.sel_id == g_meta[i].id) { cfg.sel_id = 0; saveCfg(); }
  memmove(&g_meta[i], &g_meta[i + 1], sizeof(TrailMeta) * (g_n - i - 1));
  g_n--;
  g_idx_dirty = true;
  return true;
}
// free room: at most max_trails trails and budget points, deleting the oldest unpinned closed trails
static bool makeRoom(int max_trails, uint32_t budget) {
  while (g_n > max_trails || totalPoints() > budget) {
    int victim = -1;
    for (int i = 0; i < g_n; i++) if (!(g_meta[i].flags & (TRF_PINNED | TRF_OPEN | TRF_PARTIAL))) { victim = i; break; }
    if (victim < 0) return false;
    deleteAt(victim);
  }
  return true;
}
static uint16_t newId() {
  for (int k = 0; k < 70000; k++) {
    uint16_t id = g_next_id++;
    if (g_next_id == 0) g_next_id = 1;
    if (id != 0 && idxOf(id) < 0) return id;
  }
  return 0;
}
static int addMeta(uint8_t flags, uint32_t start) {
  if (!makeRoom(TRAIL_MAX - 1, TRAIL_BUDGET)) return -1;
  uint16_t id = newId();
  if (id == 0) return -1;
  TrailMeta& m = g_meta[g_n++];
  memset(&m, 0, sizeof(m));
  m.id = id; m.flags = flags; m.start_epoch = start; m.end_epoch = start;
  char fn[10]; fname(fn, id); QSPIFlash.remove(fn);
  saveIdx();
  return g_n - 1;
}

bool trail::recording() { return cfg.rec != 0; }
uint16_t trail::activeId() { int a = openIdx(); return a >= 0 ? g_meta[a].id : 0; }
uint32_t trail::activePoints() { int a = openIdx(); return a >= 0 ? g_meta[a].points : 0; }
bool trail::setRecording(bool on) {
  storeInit();
  if (on == (cfg.rec != 0)) return true;
  if (on) {
    if (!g_fs_ok) return false;
    flush();
    if (addMeta(TRF_OPEN, rtc_clock.getCurrentTime()) < 0) return false;
    g_have_last = false;
    if (g_gpsOn) g_gpsOn();
  } else {
    flush();
    int a = openIdx();
    g_discarded = false;
    if (a >= 0) {
      g_meta[a].flags &= ~TRF_OPEN;
      if (isStub(a)) { deleteAt(a); g_discarded = true; }
      saveIdx();
    }
  }
  cfg.rec = on ? 1 : 0;
  saveCfg();
  return true;
}
bool trail::lastStopDiscarded() { return g_discarded; }
// keep recording into an existing trail (points are appended to its file)
bool trail::resume(uint16_t id) {
  storeInit();
  if (!g_fs_ok) return false;
  if (cfg.rec && activeId() == id) return true;
  int k = idxOf(id);
  if (k < 0 || (g_meta[k].flags & (TRF_PARTIAL | TRF_UPLOADED)) || g_meta[k].points >= TRAIL_MAX_POINTS) return false;
  if (cfg.rec) setRecording(false);
  k = idxOf(id);
  if (k < 0) return false;
  flush();
  g_meta[k].flags = (g_meta[k].flags | TRF_OPEN) & ~TRF_SYNCED;
  saveIdx();
  g_have_last = false;
  if (g_gpsOn) g_gpsOn();
  cfg.rec = 1;
  saveCfg();
  return true;
}
int trail::count() { storeInit(); return g_n; }
const TrailMeta* trail::metaAt(int i) { return (i >= 0 && i < g_n) ? &g_meta[i] : NULL; }
const TrailMeta* trail::find(uint16_t id) { int i = idxOf(id); return i >= 0 ? &g_meta[i] : NULL; }
int trail::pins() { int p = 0; for (int i = 0; i < g_n; i++) if (g_meta[i].flags & TRF_PINNED) p++; return p; }
bool trail::clearAll() {
  storeInit();
  if (cfg.rec) setRecording(false);
  g_npend = 0; g_up_id = 0;
  while (g_n > 0) deleteAt(g_n - 1);
  saveIdx();
  return g_fs_ok;
}
bool trail::remove(uint16_t id) {
  storeInit();
  int i = idxOf(id);
  if (i < 0) return false;
  if (g_meta[i].flags & TRF_OPEN) setRecording(false);
  if (id == g_up_id) g_up_id = 0;
  i = idxOf(id);
  bool ok = deleteAt(i);
  saveIdx();
  return ok;
}
int trail::setPinned(uint16_t id, bool on) {
  storeInit();
  int i = idxOf(id);
  if (i < 0) return -2;
  if (on && !(g_meta[i].flags & TRF_PINNED) && pins() >= TRAIL_MAX_PINS) return -3;
  if (on) g_meta[i].flags |= TRF_PINNED; else g_meta[i].flags &= ~TRF_PINNED;
  saveIdx();
  return 0;
}
bool trail::setSynced(uint16_t id, bool on) {
  storeInit();
  int i = idxOf(id);
  if (i < 0) return false;
  if (on) g_meta[i].flags |= TRF_SYNCED; else g_meta[i].flags &= ~TRF_SYNCED;
  saveIdx();
  return true;
}
uint16_t trail::selectedId() { return cfg.sel_id; }
uint16_t trail::followId() {
  if (cfg.sel_id && idxOf(cfg.sel_id) >= 0) return cfg.sel_id;
  return g_n > 0 ? g_meta[g_n - 1].id : 0;
}
void trail::select(uint16_t id) { cfg.sel_id = id; g_nav_i = UINT32_MAX; g_nav.done = false; saveCfg(); }
void trail::selectNext() {
  int i = cfg.sel_id ? idxOf(cfg.sel_id) : g_n - 1;
  uint16_t nid = (i > 0) ? g_meta[i - 1].id : 0;      // older; past the oldest wraps to "newest"
  select(nid);
}
bool trail::backtrack() { return cfg.back != 0; }
void trail::setBacktrack(bool on) {
  if (on == (cfg.back != 0)) return;
  cfg.back = on ? 1 : 0;
  if (on && g_gpsOn) g_gpsOn();
  saveCfg();
}
bool trail::buzzOn() { return cfg.buzz != 0; }
void trail::setBuzz(bool on) { cfg.buzz = on ? 1 : 0; saveCfg(); }
uint8_t trail::target() { return cfg.target; }
void trail::setTarget(uint8_t t) { cfg.target = t ? 1 : 0; g_nav_i = UINT32_MAX; g_nav.done = false; saveCfg(); }
const TrailNav& trail::nav() { return g_nav; }

static bool readPt(uint16_t id, uint32_t i, TrailPt& p) {
  int k = idxOf(id);
  if (k < 0 || i >= g_meta[k].points) return false;
  if ((g_meta[k].flags & TRF_OPEN) && i >= g_meta[k].points - g_npend) { p = g_pend[i - (g_meta[k].points - g_npend)]; return true; }
  char fn[10]; fname(fn, id);
  File f = QSPIFlash.open(fn, FILE_O_READ);
  if (!f) return false;
  bool ok = f.seek(i * TR_REC) && f.read((uint8_t*)&p, TR_REC) == TR_REC;
  f.close();
  return ok && csumOf(p) == p.csum;
}

const char* trail::cardinal(float d) {
  static const char* C[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
  int i = (int)floorf(fmodf(d + 22.5f + 360.0f, 360.0f) / 45.0f);
  return C[i & 7];
}

static double distM(int32_t la1, int32_t lo1, int32_t la2, int32_t lo2) {
  const double k = M_PI / 180e6;
  double p1 = la1 * k, p2 = la2 * k, dp = p2 - p1, dl = (lo2 - lo1) * k;
  double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 6371000.0 * 2 * atan2(sqrt(a), sqrt(1 - a));
}
static float bearingDeg(int32_t la1, int32_t lo1, int32_t la2, int32_t lo2) {
  const double k = M_PI / 180e6;
  double p1 = la1 * k, p2 = la2 * k, dl = (lo2 - lo1) * k;
  double y = sin(dl) * cos(p2), x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl);
  double b = atan2(y, x) * 180.0 / M_PI;
  return (float)fmod(b + 360.0, 360.0);
}
static float wrap180(float a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

bool trail::motion(LocationProvider* loc, float& mph, float& course) {
  long s, c;
  if (loc == NULL || !loc->isValid() || !loc->getMotion(s, c)) return false;
  mph = s / 1000.0f * 1.150779f;
  course = c < 0 ? -1 : c / 1000.0f;
  return true;
}

// ---------------- compass ----------------
bool trail::compassOk() { return board.magPresent(); }
bool trail::compassCalibrated() { return cfg.mag_cal != 0; }
void trail::compassCalStart() {
  if (!board.magPresent()) { g_cal_result = 0; return; }
  for (int i = 0; i < 3; i++) { g_cmin[i] = 32767; g_cmax[i] = -32768; }
  g_cal_end = millis() + TR_CAL_MS; if (g_cal_end == 0) g_cal_end = 1;
  g_cal_result = -1;
}
int trail::compassCalLeft() {
  if (g_cal_end == 0) return -1;
  long l = (long)(g_cal_end - millis());
  return l < 0 ? 0 : (int)((l + 999) / 1000);
}
int8_t trail::compassCalResult() { return g_cal_result; }

static void calFinish() {
  g_cal_end = 0;
  float r[3]; bool ok = true;
  for (int i = 0; i < 3; i++) { r[i] = (float)g_cmax[i] - g_cmin[i]; if (r[i] < 300) ok = false; }   // < 45 uT swing: not turned enough
  if (ok) {
    float avg = (r[0] + r[1] + r[2]) / 3.0f;
    for (int i = 0; i < 3; i++) { cfg.off[i] = (g_cmax[i] + g_cmin[i]) / 2.0f; cfg.scl[i] = avg / r[i]; }
    cfg.mag_cal = 1;
    saveCfg();
  }
  g_cal_result = ok ? 1 : 0;
  if (g_buzz) g_buzz(ok ? 1 : 2);
}

static bool computeHeading(float& out) {
  if (!board.accelRead(g_raw_a)) return false;
  // magnetometer in the ICM frame: AK09916 Y and Z point the other way
  float m[3] = { (g_raw_m[0] - cfg.off[0]) * cfg.scl[0], -(g_raw_m[1] - cfg.off[1]) * cfg.scl[1],
                 -(g_raw_m[2] - cfg.off[2]) * cfg.scl[2] };
  float d[3] = { -(float)g_raw_a[0], -(float)g_raw_a[1], -(float)g_raw_a[2] };   // down
  float dn = sqrtf(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
  if (dn < 8000) return false;                       // free fall / bad read
  for (int i = 0; i < 3; i++) d[i] /= dn;
  float E[3] = { d[1] * m[2] - d[2] * m[1], d[2] * m[0] - d[0] * m[2], d[0] * m[1] - d[1] * m[0] };
  float N[3] = { E[1] * d[2] - E[2] * d[1], E[2] * d[0] - E[0] * d[2], E[0] * d[1] - E[1] * d[0] };
  float r = cfg.rot * (float)M_PI / 180.0f;
  float f[3] = { cosf(r), sinf(r), 0 };
  float fe = f[0] * E[0] + f[1] * E[1] + f[2] * E[2];
  float fn = f[0] * N[0] + f[1] * N[1] + f[2] * N[2];
  if (fabsf(fe) + fabsf(fn) < 1e-3f) return false;   // fob "up" points straight up/down
  float h = atan2f(fe, fn) * 180.0f / (float)M_PI + cfg.decl10 / 10.0f;
  out = fmodf(h + 720.0f, 360.0f);
  return true;
}

static void compassLoop(bool wanted) {
  const bool cal = g_cal_end != 0;
  if (!(wanted || cal) || !board.magPresent()) { if (!wanted) g_head_ok = false; return; }
  const unsigned long now = millis();
  if ((long)(now - g_next_mag) < 0) return;
  g_next_mag = now + (cal ? 50 : 200);
  if (!board.magRead(g_raw_m)) return;
  if (cal) {
    for (int i = 0; i < 3; i++) { if (g_raw_m[i] < g_cmin[i]) g_cmin[i] = g_raw_m[i]; if (g_raw_m[i] > g_cmax[i]) g_cmax[i] = g_raw_m[i]; }
    if ((long)(now - g_cal_end) >= 0) calFinish();
    return;
  }
  float h;
  if (!computeHeading(h)) return;
  float s = sinf(h * (float)M_PI / 180.0f), c = cosf(h * (float)M_PI / 180.0f);
  if (!g_head_ok || (unsigned long)(now - g_head_ms) > 2000) { g_hs = s; g_hc = c; }
  else { g_hs += 0.35f * (s - g_hs); g_hc += 0.35f * (c - g_hc); }
  g_head_ok = true; g_head_ms = now;
}

bool trail::compassHeading(float& deg) {
  if (!g_head_ok || (unsigned long)(millis() - g_head_ms) > 2000) return false;
  deg = fmodf(atan2f(g_hs, g_hc) * 180.0f / (float)M_PI + 360.0f, 360.0f);
  return true;
}

// ---------------- logging + navigation ----------------
static void logCrumb(LocationProvider* loc, int32_t lat, int32_t lon) {
  int a = openIdx();
  if (a < 0) return;
  TrailPt p; memset(&p, 0, sizeof(p));
  p.epoch = rtc_clock.getCurrentTime();
  p.lat = lat; p.lon = lon;
  p.alt_m = (int16_t)(loc->getAltitude() / 1000);
  long s, c;
  if (loc->getMotion(s, c)) {
    float cms = s / 1000.0f * 51.4444f;
    p.spd_cms = cms > 65535 ? 65535 : (uint16_t)cms;
    p.crs_cdeg = c < 0 ? 0xFFFF : (uint16_t)(c / 10);
  } else {
    p.crs_cdeg = 0xFFFF;
  }
  p.csum = csumOf(p);
  g_pend[g_npend++] = p;
  TrailMeta& m = g_meta[a];
  m.points++; m.end_epoch = p.epoch;
  if (m.flags & TRF_SYNCED) { m.flags &= ~TRF_SYNCED; g_idx_dirty = true; }
  if (m.points == 1) g_idx_dirty = true;
  if (g_npend >= TR_BATCH) trail::flush();
  g_last_log = millis(); g_have_last = true; g_last_lat = lat; g_last_lon = lon;
  if (totalPoints() > TRAIL_BUDGET) { trail::flush(); makeRoom(TRAIL_MAX, TRAIL_BUDGET); saveIdx(); }
  a = openIdx();
  if (a >= 0 && g_meta[a].points >= TRAIL_MAX_POINTS) trail::setRecording(false);   // full trail: stop
  // phase 2 (private-channel tracker) would hook here; no LoRa transmit in this build
}

static void navTick(LocationProvider* loc, bool fix, int32_t lat, int32_t lon, unsigned long now) {
  TrailNav& n = g_nav;
  n.fix = fix;
  const uint16_t id = trail::followId();
  if (id != g_nav_id) { g_nav_id = id; g_nav_i = UINT32_MAX; n.done = false; g_back_end = 0; }
  n.id = id;
  const TrailMeta* m = trail::find(id);
  n.trail = m != NULL && m->points > 0;
  n.target = false;
  float mph, crs, h;
  n.heading_ok = false; n.src = '-';
  if (trail::motion(loc, mph, crs) && mph >= TR_MOVING_MPH && crs >= 0) { n.heading = crs; n.heading_ok = true; n.src = 'G'; }
  else if (trail::compassHeading(h)) { n.heading = h; n.heading_ok = true; n.src = 'M'; }
  if (!fix || !n.trail) return;

  TrailPt t;
  if (cfg.target == 1) {
    if (!readPt(id, 0, t)) return;
  } else {
    uint32_t end = m->points;
    if ((m->flags & TRF_OPEN) && g_back_end > 0 && g_back_end <= end) end = g_back_end;
    if (g_nav_i >= end) g_nav_i = end - 1;
    if (!readPt(id, g_nav_i, t)) { g_nav_i = 0; if (!readPt(id, 0, t)) return; }
    for (int k = 0; k < 32 && g_nav_i > 0 && distM(lat, lon, t.lat, t.lon) < TR_ARRIVE_M; k++) {
      TrailPt q;
      if (!readPt(id, g_nav_i - 1, q)) break;
      g_nav_i--; t = q;
    }
  }
  n.dist_m = (float)distM(lat, lon, t.lat, t.lon);
  n.bearing = bearingDeg(lat, lon, t.lat, t.lon);
  n.target = true;
  n.left = cfg.target == 1 ? 0 : g_nav_i;
  const bool at_start = cfg.target == 1 || g_nav_i == 0;
  if (at_start && n.dist_m < TR_ARRIVE_M) {
    if (!n.done) { n.done = true; if (cfg.buzz && g_buzz) g_buzz(3); }
    return;
  }
  if (n.done && n.dist_m > 2 * TR_ARRIVE_M) n.done = false;
  if (!cfg.buzz || !n.heading_ok || n.done) return;
  const float err = wrap180(n.bearing - n.heading);
  const float ae = fabsf(err);
  if (ae < TR_CUE_CLEAR) g_off_course = false;
  else if (ae > TR_CUE_DEG) g_off_course = true;
  if (g_off_course && (g_last_cue == 0 || (unsigned long)(now - g_last_cue) >= TR_CUE_GAP_MS)) {
    if (g_buzz) g_buzz(err < 0 ? 2 : 1);   // 2 = turn left, 1 = turn right
    g_last_cue = now ? now : 1;
  }
}

void trail::loop(LocationProvider* loc, bool back_active, bool compass_wanted) {
  if (!g_store_init && millis() > 5000) storeInit();
  compassLoop(compass_wanted || back_active);
  if (back_active && !g_back_was) {
    g_back_end = activePoints(); g_nav_i = UINT32_MAX; g_nav.done = false; g_off_course = false; g_last_cue = 0;
  }
  g_back_was = back_active;
  const unsigned long now = millis();
  if ((long)(now - g_next_tick) < 0) return;
  g_next_tick = now + 1000;
  const bool fix = loc != NULL && loc->isActive() && loc->isValid();
  int32_t lat = 0, lon = 0;
  if (fix) { lat = loc->getLatitude(); lon = loc->getLongitude(); }
  if (fix && cfg.rec && g_store_init && (lat != 0 || lon != 0)) {
    if (!g_have_last || (unsigned long)(now - g_last_log) >= TR_PERIOD_MS ||
        distM(lat, lon, g_last_lat, g_last_lon) >= TR_MOVE_M) logCrumb(loc, lat, lon);
  }
  if (back_active) navTick(loc, fix, lat, lon, now);
}

// ---------------- upload from the app ----------------
static int upBegin(uint32_t points, uint32_t start) {
  storeInit();
  if (!g_fs_ok) return -5;
  if (g_up_id) { int k = idxOf(g_up_id); if (k >= 0) deleteAt(k); g_up_id = 0; }   // abandon an unfinished upload
  if (points == 0 || points > TRAIL_MAX_POINTS) return -6;
  if (trail::pins() >= TRAIL_MAX_PINS) return -3;
  if (!makeRoom(TRAIL_MAX - 1, TRAIL_BUDGET - points)) return -3;
  int i = addMeta(TRF_PARTIAL | TRF_UPLOADED, start);
  if (i < 0) return -3;
  g_up_id = g_meta[i].id;
  return g_up_id;
}
static int upData(uint16_t id, uint32_t off, uint8_t n, const uint8_t* src) {
  int k = idxOf(id);
  if (id == 0 || id != g_up_id || k < 0) return -4;
  if (off != g_meta[k].points || g_meta[k].points + n > TRAIL_MAX_POINTS) return -6;
  char fn[10]; fname(fn, id);
  File f = QSPIFlash.open(fn, FILE_O_WRITE);
  if (!f) return -5;
  for (uint8_t j = 0; j < n; j++) {
    TrailPt p; memset(&p, 0, sizeof(p));
    memcpy(&p, src + j * 18, 18);
    p.csum = csumOf(p);
    f.write((const uint8_t*)&p, TR_REC);
    if (p.epoch) g_meta[k].end_epoch = p.epoch;
  }
  f.close();
  g_meta[k].points += n;
  return 0;
}
static int upEnd(uint16_t id) {
  int k = idxOf(id);
  if (id == 0 || id != g_up_id || k < 0) return -4;
  if (g_meta[k].points == 0) { deleteAt(k); g_up_id = 0; saveIdx(); return -6; }
  g_meta[k].flags = TRF_UPLOADED | TRF_PINNED | TRF_SYNCED;
  g_up_id = 0;
  saveIdx();
  return 0;
}

// ---------------- companion binary command ----------------
static void put16(uint8_t* p, uint16_t v) { memcpy(p, &v, 2); }
static void put32(uint8_t* p, uint32_t v) { memcpy(p, &v, 4); }
static uint16_t get16(const uint8_t* p) { uint16_t v; memcpy(&v, p, 2); return v; }
static uint32_t get32(const uint8_t* p) { uint32_t v; memcpy(&v, p, 4); return v; }

int trail::handleBle(const uint8_t* in, int len, uint8_t* out, int room) {
  storeInit();
  if (len < 2) return -6;
  const uint8_t sub = in[1];
  out[0] = in[0]; out[1] = sub;
  switch (sub) {
    case 0x01: {   // status
      if (room < 22) return -6;
      out[2] = cfg.rec; out[3] = cfg.back; out[4] = cfg.buzz; out[5] = cfg.target;
      put16(out + 6, activeId()); put16(out + 8, followId());
      out[10] = (uint8_t)g_n; out[11] = (uint8_t)pins();
      put32(out + 12, totalPoints()); put32(out + 16, TRAIL_BUDGET);
      out[20] = TRAIL_MAX; out[21] = TRAIL_MAX_PINS;
      return 22;
    }
    case 0x02: {   // list [start]
      int start = len >= 3 ? in[2] : 0;
      out[2] = (uint8_t)g_n; out[3] = (uint8_t)start;
      int n = 0;
      while (start + n < g_n && 5 + (n + 1) * (int)sizeof(TrailMeta) <= room && n < 10) {
        memcpy(out + 5 + n * sizeof(TrailMeta), &g_meta[start + n], sizeof(TrailMeta)); n++;
      }
      out[4] = (uint8_t)n;
      return 5 + n * sizeof(TrailMeta);
    }
    case 0x03: {   // read [id u16][offset u32][max u8]
      if (len < 9) return -6;
      uint16_t id = get16(in + 2); uint32_t off = get32(in + 4); uint8_t mx = len >= 9 ? in[8] : 8;
      const TrailMeta* m = find(id);
      if (!m) return -2;
      if (id == activeId()) flush();
      put16(out + 2, id); put32(out + 4, off); put32(out + 8, m->points);
      int n = 0;
      while (n < mx && off + n < m->points && 13 + (n + 1) * 18 <= room) {
        TrailPt p;
        if (!readPt(id, off + n, p)) break;
        memcpy(out + 13 + n * 18, &p, 18); n++;
      }
      out[12] = (uint8_t)n;
      return 13 + n * 18;
    }
    case 0x04: return (len >= 4 && remove(get16(in + 2))) ? 0 : -2;                         // delete [id]
    case 0x05: return (len >= 5 && setSynced(get16(in + 2), in[4] != 0)) ? 0 : -2;          // synced [id][0|1]
    case 0x06: return len >= 5 ? setPinned(get16(in + 2), in[4] != 0) : -6;                // fav [id][0|1]
    case 0x07: {   // control [what][value...]
      if (len < 4) return -6;
      switch (in[2]) {
        case 1: return setRecording(in[3] != 0) ? 0 : -3;
        case 2: setBacktrack(in[3] != 0); return 0;
        case 3: setBuzz(in[3] != 0); return 0;
        case 4: setTarget(in[3]); return 0;
        case 5: if (len < 5) return -6; select(get16(in + 3)); return 0;
        case 6: if (len < 5) return -6; return resume(get16(in + 3)) ? 0 : -4;     // continue recording [id]
        default: return -6;
      }
    }
    case 0x08: {   // upload begin [points u32][start_epoch u32] -> [id u16]
      if (len < 10) return -6;
      int r = upBegin(get32(in + 2), get32(in + 6));
      if (r < 0) return r;
      put16(out + 2, (uint16_t)r);
      return 4;
    }
    case 0x09: {   // upload data [id u16][offset u32][n u8][n x 18]
      if (len < 9) return -6;
      uint8_t n = in[8];
      if (len < 9 + n * 18) return -6;
      return upData(get16(in + 2), get32(in + 4), n, in + 9);
    }
    case 0x0A: return len >= 4 ? upEnd(get16(in + 2)) : -6;                                // upload end [id]
    case 0x0B: return clearAll() ? 0 : -5;
    case 0x0C: return (len >= 4 && setName(get16(in + 2), (const char*)in + 4, len - 4)) ? 0 : -2;          // rename [id][short name, ASCII, <= 10]
    case 0x0D: {   // name [id] -> [id u16][len u8][name]
      if (len < 4 || room < 5 + TRAIL_NAME_LEN) return -6;
      uint16_t id = get16(in + 2);
      if (idxOf(id) < 0) return -2;
      const char* nm = name(id);
      int n = (int)strlen(nm);
      put16(out + 2, id); out[4] = (uint8_t)n; memcpy(out + 5, nm, n);
      return 5 + n;
    }                                                  // delete all
  }
  return -1;
}

// ---------------- USB CLI ----------------
static void dumpOne(Print& out, const TrailMeta& m) {
  char line[112];
  snprintf(line, sizeof(line), "#T %u,%u,%lu,%lu,%lu\r\n", m.id, m.flags, (unsigned long)m.start_epoch,
           (unsigned long)m.end_epoch, (unsigned long)m.points);
  out.print(line);
  char fn[10]; fname(fn, m.id);
  File f = QSPIFlash.open(fn, FILE_O_READ);
  if (!f) return;
  TrailPt p;
  while (f.read((uint8_t*)&p, TR_REC) == TR_REC) {
    if (csumOf(p) != p.csum) continue;
    int n = snprintf(line, sizeof(line), "%u,%lu,%.6f,%.6f,%d,%.1f,", m.id, (unsigned long)p.epoch,
                     p.lat / 1e6, p.lon / 1e6, p.alt_m, p.spd_cms / 44.704f);
    if (p.crs_cdeg != 0xFFFF && n > 0 && n < (int)sizeof(line)) snprintf(line + n, sizeof(line) - n, "%.1f", p.crs_cdeg / 100.0f);
    out.print(line); out.print("\r\n");
    board.wdtFeed();
  }
  f.close();
}
static void dump(Print& out, uint16_t only) {
  trail::flush();
  out.print("TRAIL BEGIN\r\ntrail,epoch,lat,lon,alt_m,speed_mph,course_deg\r\n");
  int n = 0;
  for (int i = 0; i < g_n; i++) if (!only || g_meta[i].id == only) { dumpOne(out, g_meta[i]); n++; }
  char line[48]; snprintf(line, sizeof(line), "TRAIL END trails=%d\r\n", n); out.print(line);
}
static void status(Print& out) {
  char b[180];
  snprintf(b, sizeof(b), "TRAIL rec=%u active=%u back=%u follow=%u buzz=%s target=%s trails=%d pins=%d points=%lu/%lu flash=%u\r\n",
           cfg.rec, trail::activeId(), cfg.back, trail::followId(), cfg.buzz ? "on" : "off", cfg.target ? "start" : "retrace",
           g_n, trail::pins(), (unsigned long)totalPoints(), (unsigned long)TRAIL_BUDGET, g_fs_ok ? 1 : 0);
  out.print(b);
}
static void list(Print& out) {
  char b[100];
  for (int i = 0; i < g_n; i++) {
    const TrailMeta& m = g_meta[i];
    snprintf(b, sizeof(b), "  #%u %s pts=%lu start=%lu end=%lu%s%s%s%s\r\n", m.id, trail::name(m.id), (unsigned long)m.points, (unsigned long)m.start_epoch,
             (unsigned long)m.end_epoch, (m.flags & TRF_PINNED) ? " fav" : "", (m.flags & TRF_SYNCED) ? " synced" : "",
             (m.flags & TRF_UPLOADED) ? " uploaded" : "", (m.flags & TRF_OPEN) ? " REC" : "");
    out.print(b);
  }
}
static void compassStatus(Print& out) {
  char b[220]; float h = -1;
  bool hk = trail::compassHeading(h);
  snprintf(b, sizeof(b), "COMPASS present=%u cal=%u calleft=%d calres=%d rot=%d decl=%.1f heading=%s%.0f raw_m=%d,%d,%d raw_a=%d,%d,%d off=%.0f,%.0f,%.0f scl=%.2f,%.2f,%.2f\r\n",
           board.magPresent() ? 1 : 0, cfg.mag_cal, trail::compassCalLeft(), trail::compassCalResult(), cfg.rot, cfg.decl10 / 10.0f,
           hk ? "" : "(stale)", h, g_raw_m[0], g_raw_m[1], g_raw_m[2], g_raw_a[0], g_raw_a[1], g_raw_a[2],
           cfg.off[0], cfg.off[1], cfg.off[2], cfg.scl[0], cfg.scl[1], cfg.scl[2]);
  out.print(b);
}

bool trail::handleLine(const char* line, Print& out) {
  if (strncmp(line, "trail", 5) == 0) {
    storeInit();
    const char* a = line + 5; while (*a == ' ') a++;
    if (*a == 0) status(out);
    else if (strcmp(a, "start") == 0) { out.print(setRecording(true) ? "" : "TRAIL start failed (full of favs?)\r\n"); status(out); }
    else if (strcmp(a, "stop") == 0) { setRecording(false); if (g_discarded) out.print("TRAIL too short, discarded\r\n"); status(out); }
    else if (strncmp(a, "cont ", 5) == 0) { out.print(resume((uint16_t)atoi(a + 5)) ? "" : "TRAIL cannot continue that trail\r\n"); status(out); }
    else if (strcmp(a, "list") == 0) { status(out); list(out); }
    else if (strcmp(a, "clear") == 0) { out.print(clearAll() ? "TRAIL all deleted\r\n" : "TRAIL no flash\r\n"); }
    else if (strcmp(a, "dump") == 0) dump(out, 0);
    else if (strncmp(a, "dump ", 5) == 0) dump(out, (uint16_t)atoi(a + 5));
    else if (strncmp(a, "del ", 4) == 0) out.print(remove((uint16_t)atoi(a + 4)) ? "TRAIL deleted\r\n" : "TRAIL not found\r\n");
    else if (strncmp(a, "fav ", 4) == 0) { int r = setPinned((uint16_t)atoi(a + 4), true); out.print(r == 0 ? "TRAIL fav on\r\n" : (r == -3 ? "TRAIL favs full\r\n" : "TRAIL not found\r\n")); }
    else if (strncmp(a, "unfav ", 6) == 0) { int r = setPinned((uint16_t)atoi(a + 6), false); out.print(r == 0 ? "TRAIL fav off\r\n" : "TRAIL not found\r\n"); }
    else if (strncmp(a, "sel ", 4) == 0) { select((uint16_t)atoi(a + 4)); status(out); }
    else if (strncmp(a, "name ", 5) == 0) {
      const char* p = a + 5; uint16_t id = (uint16_t)atoi(p);
      while (*p && *p != ' ') p++; while (*p == ' ') p++;
      out.print(setName(id, p, (int)strlen(p)) ? "TRAIL named\r\n" : "TRAIL not found\r\n");
    }
    else if (strcmp(a, "back on") == 0) { setBacktrack(true); status(out); }
    else if (strcmp(a, "back off") == 0) { setBacktrack(false); status(out); }
    else if (strcmp(a, "buzz on") == 0) { setBuzz(true); status(out); }
    else if (strcmp(a, "buzz off") == 0) { setBuzz(false); status(out); }
    else if (strcmp(a, "target start") == 0) { setTarget(1); status(out); }
    else if (strcmp(a, "target retrace") == 0) { setTarget(0); status(out); }
    else out.print("TRAIL usage: trail | start | stop | cont <id> | list | dump [id] | del <id> | clear | fav <id> | unfav <id> | sel <id> (0=newest) | name <id> <short name> | back on|off | buzz on|off | target start|retrace\r\n");
    return true;
  }
  if (strncmp(line, "clock", 5) == 0 && (line[5] == 0 || line[5] == ' ')) {
    const char* a = line + 5; while (*a == ' ') a++;
    if (strcmp(a, "12h") == 0 || strcmp(a, "12") == 0) setClock12(true);
    else if (strcmp(a, "24h") == 0 || strcmp(a, "24") == 0) setClock12(false);
    else if (*a != 0) { out.print("CLOCK usage: clock | clock 12h | clock 24h\r\n"); return true; }
    out.print(clock12() ? "CLOCK 12h\r\n" : "CLOCK 24h\r\n");
    return true;
  }
  if (strncmp(line, "compass", 7) == 0) {
    const char* a = line + 7; while (*a == ' ') a++;
    if (*a == 0) { g_next_mag = 0; compassLoop(true); compassStatus(out); }
    else if (strcmp(a, "cal") == 0) { compassCalStart(); out.print(board.magPresent() ? "COMPASS cal: turn the fob in figure-8s for 20 s\r\n" : "COMPASS not present\r\n"); }
    else if (strncmp(a, "rot ", 4) == 0) { cfg.rot = (int16_t)(atoi(a + 4) % 360); saveCfg(); compassStatus(out); }
    else if (strncmp(a, "decl ", 5) == 0) { cfg.decl10 = (int16_t)lroundf(atof(a + 5) * 10.0f); saveCfg(); compassStatus(out); }
    else if (strcmp(a, "reset") == 0) { for (int i = 0; i < 3; i++) { cfg.off[i] = 0; cfg.scl[i] = 1; } cfg.mag_cal = 0; saveCfg(); compassStatus(out); }
    else out.print("COMPASS usage: compass | compass cal | compass rot <deg> | compass decl <deg> | compass reset\r\n");
    return true;
  }
  return false;
}

const char* trail::name(uint16_t id) {
  for (int k = 0; k < g_nn; k++) if (g_names[k].id == id) return g_names[k].s;
  return "";
}
bool trail::setName(uint16_t id, const char* s, int len) {
  storeInit();
  if (idxOf(id) < 0) return false;
  if (len > TRAIL_NAME_LEN) len = TRAIL_NAME_LEN;
  int k = 0;
  while (k < g_nn && g_names[k].id != id) k++;
  if (len <= 0) {                   // empty name clears it
    if (k < g_nn) { g_names[k] = g_names[g_nn - 1]; g_nn--; }
  } else {
    if (k == g_nn) { if (g_nn >= TRAIL_MAX) return false; g_nn++; }
    g_names[k].id = id;
    memset(g_names[k].s, 0, sizeof(g_names[k].s));
    for (int i = 0; i < len; i++) g_names[k].s[i] = (s[i] >= 0x20 && s[i] < 0x7F) ? s[i] : '?';   // OLED font is ASCII
  }
  saveIdx();
  return true;
}
bool trail::clock12() { return cfg.clock24 == 0; }
void trail::setClock12(bool on) {
  if (on == (cfg.clock24 == 0)) return;
  cfg.clock24 = on ? 0 : 1;
  saveCfg();
}

int trail::getVars(char* out, int room) {
  return snprintf(out, room, "trail:%u,backtrack:%u,trail_buzz:%u,trail_target:%s,trail_follow:%u,clock_12h:%u",
                  cfg.rec, cfg.back, cfg.buzz, cfg.target ? "start" : "retrace", followId(), clock12() ? 1 : 0);
}
bool trail::setVar(const char* name, const char* v) {
  const bool on = v[0] == '1' || strcmp(v, "on") == 0;
  if (strcmp(name, "trail") == 0) { setRecording(on); return true; }
  if (strcmp(name, "backtrack") == 0) { setBacktrack(on); return true; }
  if (strcmp(name, "trail_buzz") == 0) { setBuzz(on); return true; }
  if (strcmp(name, "trail_target") == 0) { setTarget(strcmp(v, "start") == 0 || v[0] == '1' ? 1 : 0); return true; }
  if (strcmp(name, "trail_follow") == 0) { select((uint16_t)atoi(v)); return true; }
  if (strcmp(name, "clock_12h") == 0) { setClock12(on); return true; }
  return false;
}

void trail::begin(void (*buzz)(uint8_t), void (*gpsOn)()) {
  g_buzz = buzz; g_gpsOn = gpsOn;
  defaults();
  File f = InternalFS.open(TR_CFG_FILE, FILE_O_READ);
  if (f) {
    TrailCfg c;
    if (f.read((uint8_t*)&c, sizeof(c)) == sizeof(c) && c.magic == TR_CFG_MAGIC) cfg = c;
    f.close();
  }
}

#else   // no trail in this build
void trail::begin(void (*)(uint8_t), void (*)()) {}
void trail::loop(LocationProvider*, bool, bool) {}
void trail::flush() {}
bool trail::recording() { return false; }
bool trail::setRecording(bool) { return false; }
bool trail::resume(uint16_t) { return false; }
bool trail::lastStopDiscarded() { return false; }
uint16_t trail::activeId() { return 0; }
uint32_t trail::activePoints() { return 0; }
int trail::count() { return 0; }
const TrailMeta* trail::metaAt(int) { return NULL; }
const TrailMeta* trail::find(uint16_t) { return NULL; }
int trail::pins() { return 0; }
bool trail::clearAll() { return false; }
bool trail::remove(uint16_t) { return false; }
int trail::setPinned(uint16_t, bool) { return -2; }
bool trail::setSynced(uint16_t, bool) { return false; }
uint16_t trail::selectedId() { return 0; }
uint16_t trail::followId() { return 0; }
void trail::select(uint16_t) {}
void trail::selectNext() {}
bool trail::backtrack() { return false; }
void trail::setBacktrack(bool) {}
bool trail::buzzOn() { return false; }
void trail::setBuzz(bool) {}
uint8_t trail::target() { return 0; }
void trail::setTarget(uint8_t) {}
const TrailNav& trail::nav() { static TrailNav n; return n; }
bool trail::motion(LocationProvider*, float&, float&) { return false; }
bool trail::compassOk() { return false; }
bool trail::compassCalibrated() { return false; }
bool trail::compassHeading(float&) { return false; }
void trail::compassCalStart() {}
int trail::compassCalLeft() { return -1; }
int8_t trail::compassCalResult() { return -1; }
const char* trail::cardinal(float) { return "-"; }
const char* trail::name(uint16_t) { return ""; }
bool trail::setName(uint16_t, const char*, int) { return false; }
bool trail::clock12() { return true; }
void trail::setClock12(bool) {}
bool trail::handleLine(const char*, Print&) { return false; }
int trail::getVars(char* out, int room) { if (room > 0) out[0] = 0; return 0; }
bool trail::setVar(const char*, const char*) { return false; }
int trail::handleBle(const uint8_t*, int, uint8_t*, int) { return -1; }
#endif
