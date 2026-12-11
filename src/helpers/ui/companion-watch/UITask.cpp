#include "UITask.h"
#include <helpers/TxtDataHelpers.h>
#include "target.h"
#ifdef WATCH_B_BTN_PIN
static MomentaryButton b_btn(WATCH_B_BTN_PIN, 1000, true, true);   // active LOW, internal pull-up
#endif
#include <time.h>
#include <RTClib.h>
#ifdef NRF52_PLATFORM
  #include <InternalFileSystem.h>
#endif
#ifdef ENABLE_WIFI_INTERFACE
  #include <WiFi.h>
#endif

#ifndef AUTO_OFF_MILLIS
  #define AUTO_OFF_MILLIS     15000   // 15 seconds
#endif
#define BOOT_SCREEN_MILLIS   3000   // 3 seconds

#ifdef PIN_STATUS_LED
#define LED_ON_MILLIS     20
#define LED_ON_MSG_MILLIS 200
#define LED_CYCLE_MILLIS  4000
#endif

#define LONG_PRESS_MILLIS   1200

// Used both for recent adverts and discovered nodes
#ifndef UI_RECENT_LIST_SIZE
  #define UI_RECENT_LIST_SIZE 4
#endif

#if UI_HAS_JOYSTICK || UI_HAS_ROTARY_INPUT
  #define PRESS_LABEL "press Enter"
#else
  #define PRESS_LABEL "long press"
#endif

// Copied from simple_repeater
#define CTL_TYPE_NODE_DISCOVER_REQ      0x80
#define CTL_TYPE_NODE_DISCOVER_RESP     0x90

#include "icons.h"
#include "GpsLog.h"
#include "Trail.h"
#if ENV_INCLUDE_GPS == 1 && defined(WATCH_TRAIL)
  #define WATCH_TRAIL_PAGES 1
#endif

// ---------------- T-Impulse Plus watch helpers ----------------
#ifndef WATCH_TZ_STD_HOURS
  #define WATCH_TZ_STD_HOURS  (-5)   // America/New_York standard time (EST)
#endif
#ifndef WATCH_TZ_US_DST
  #define WATCH_TZ_US_DST     1      // apply US DST rules (2nd Sun Mar .. 1st Sun Nov)
#endif
#ifndef WATCH_GPS_STILL_SLEEP_MS
  #define WATCH_GPS_STILL_SLEEP_MS 300000UL      // still this long -> GPS receiver off (5 min)
#endif
#ifndef WATCH_GPS_SLEEP_BOOT_GRACE_MS
  #define WATCH_GPS_SLEEP_BOOT_GRACE_MS 600000UL // never GPS-sleep in the first 10 min after boot
#endif
#ifndef WATCH_MOTION_WAKE_HOLDOFF_MS
  #define WATCH_MOTION_WAKE_HOLDOFF_MS 3000UL    // screen must have been off this long before motion wakes it
#endif
#ifndef WATCH_GPS_DEFAULT_PERIOD
  #define WATCH_GPS_DEFAULT_PERIOD 1800   // s, GPS duty-cycle when turned on from the watch
#endif

static uint8_t watchFirstSunday(int year, int month) {
  DateTime d(year, month, 1, 0, 0, 0);
  return 1 + (7 - d.dayOfTheWeek()) % 7;
}

// true when US daylight saving is in effect at this UTC instant
static bool watchIsUsDst(uint32_t utc) {
  DateTime u(utc);
  int y = u.year();
  // DST starts 2:00 local standard time = (2 - std) UTC on 2nd Sunday of March
  DateTime start(y, 3, watchFirstSunday(y, 3) + 7, 2 - WATCH_TZ_STD_HOURS, 0, 0);
  // DST ends 2:00 local daylight time = (1 - std) UTC on 1st Sunday of November
  DateTime end(y, 11, watchFirstSunday(y, 11), 1 - WATCH_TZ_STD_HOURS, 0, 0);
  return utc >= start.unixtime() && utc < end.unixtime();
}

// local time: a non-zero tz_offset pref (set from the app/CLI) overrides the built-in zone
static uint32_t watchLocalTime(uint32_t utc, float tz_offset) {
  if (tz_offset != 0.0f) return (uint32_t)((int64_t)utc + (int64_t)(tz_offset * 3600.0f));
  int32_t off = WATCH_TZ_STD_HOURS * 3600;
#if WATCH_TZ_US_DST
  if (watchIsUsDst(utc)) off += 3600;
#endif
  return (uint32_t)((int64_t)utc + off);
}

// "HH:MM" on the 24-hour clock, "h:MM" on the 12-hour clock (the default; set with `clock 12h|24h`)
static void watchFmtTime(char* out, size_t n, const DateTime& dt) {
  if (trail::clock12()) {
    int h = dt.hour() % 12;
    snprintf(out, n, "%d:%02d", h == 0 ? 12 : h, dt.minute());
  } else {
    snprintf(out, n, "%02d:%02d", dt.hour(), dt.minute());
  }
}
static const char* watchAmPm(const DateTime& dt) { return dt.hour() < 12 ? "AM" : "PM"; }
// a trail's short name (set from the app), or "#id" when it has none
static void watchTrailLabel(char* out, size_t n, const TrailMeta* m) {
  const char* nm = trail::name(m->id);
  if (nm[0]) snprintf(out, n, "%s", nm); else snprintf(out, n, "#%u", m->id);
}

// Single-cell LiPo open-circuit curve (mV -> %), linear between points. A straight 3.0-4.2 V
// line reads about 15% too low in the middle of the range (3.77 V is roughly 30%, not 64%).
static int watchBattPercent(uint16_t mv) {
  static const uint16_t pts[][2] = {
    {3300, 0}, {3500, 5}, {3600, 10}, {3700, 20}, {3750, 30}, {3800, 40}, {3850, 55},
    {3900, 65}, {3950, 75}, {4000, 82}, {4100, 92}, {4200, 100},
  };
  const int n = sizeof(pts) / sizeof(pts[0]);
  if (mv <= pts[0][0]) return 0;
  if (mv >= pts[n - 1][0]) return 100;
  for (int i = 1; i < n; i++) {
    if (mv <= pts[i][0]) {
      return pts[i - 1][1] + ((int)mv - pts[i - 1][0]) * (pts[i][1] - pts[i - 1][1]) / (pts[i][0] - pts[i - 1][0]);
    }
  }
  return 100;
}

// 0 = on battery, 1 = charging, 2 = charge done, 3 = USB present but the charger is not charging
static int watchChargeState() {
#ifdef WATCH_HAS_SGM41562
  uint8_t st = board.getChargeState();
  if (st == 3 || st == 2) return 1;
  if (st == 4) return 2;
  if (st == 1) return board.isChargerInputGood() ? 3 : 0;
#endif
  return board.isExternalPowered() ? 1 : 0;
}

static void watchFormatAge(char* buf, size_t sz, int secs) {
  if (secs < 0) secs = 0;
  if (secs < 60) snprintf(buf, sz, "%ds", secs);
  else if (secs < 3600) snprintf(buf, sz, "%dm", secs / 60);
  else if (secs < 86400) snprintf(buf, sz, "%dh", secs / 3600);
  else snprintf(buf, sz, "%dd", secs / 86400);
}

// 6-char Maidenhead locator from micro-degrees
static void watchMaidenhead(char* out, long lat_e6, long lon_e6) {
  double lon = lon_e6 / 1000000.0 + 180.0;
  double lat = lat_e6 / 1000000.0 + 90.0;
  if (lon < 0) lon = 0; if (lon >= 360) lon = 359.9999;
  if (lat < 0) lat = 0; if (lat >= 180) lat = 179.9999;
  out[0] = 'A' + (int)(lon / 20);
  out[1] = 'A' + (int)(lat / 10);
  out[2] = '0' + (int)(fmod(lon, 20) / 2);
  out[3] = '0' + (int)(fmod(lat, 10));
  out[4] = 'a' + (int)(fmod(lon, 2) * 12);
  out[5] = 'a' + (int)(fmod(lat, 1) * 24);
  out[6] = 0;
}

static const char* const WATCH_DOW[7] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };
static const char* const WATCH_MON[12] = { "Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec" };

#if defined(BLE_PIN_CODE) && defined(NRF52_PLATFORM)
  extern volatile uint32_t ble_pairing_request_ms;   // set by SerialBLEInterface passkey callback
#endif

// Number of phones bonded to us (Bluefruit keeps one file per bond in /adafruit/bond_prph),
// re-counted at most every 10 s.
static int watchBondCount() {
#if defined(BLE_PIN_CODE) && defined(NRF52_PLATFORM)
  static int count = -1;
  static unsigned long next = 0;
  if (count < 0 || (long)(millis() - next) >= 0) {
    next = millis() + 10000;
    int n = 0;
    Adafruit_LittleFS_Namespace::File dir = InternalFS.open("/adafruit/bond_prph");
    if (dir && dir.isDirectory()) {
      Adafruit_LittleFS_Namespace::File f = dir.openNextFile();
      while (f) { if (!f.isDirectory()) n++; f.close(); f = dir.openNextFile(); }
    }
    if (dir) dir.close();
    count = n;
  }
  return count;
#else
  return 0;
#endif
}
// ---------------------------------------------------------------

// 64x32 window: 10 columns x 4 rows of 6x8 text
static inline bool watchSmall(DisplayDriver& d) { return d.height() < 40; }
static void watchRow(DisplayDriver& d, int row, const char* t) { d.drawTextLeftAlign(0, row * 8, t); }
// one 10-char row of a message, chunked so the whole text scrolls by "pages" every 2.5 s
static void watchMsgRows(DisplayDriver& d, const char* msg, int first_row, int rows) {
  char filt[128];
  d.translateUTF8ToBlocks(filt, msg, sizeof(filt));
  int len = strlen(filt), per = rows * 10;
  int chunks = (len + per - 1) / per; if (chunks < 1) chunks = 1;
  int off = ((millis() / 2500) % chunks) * per;
  for (int r = 0; r < rows; r++) {
    char line[11]; int n = len - off - r * 10; if (n < 0) n = 0; if (n > 10) n = 10;
    memcpy(line, filt + off + r * 10, n); line[n] = 0;
    d.drawTextLeftAlign(0, (first_row + r) * 8, line);
  }
}

class SplashScreen : public UIScreen {
  UITask* _task;
  unsigned long dismiss_after;
  char _version_info[12];
  const char* _build_date;

public:
  SplashScreen(UITask* task, const char* ver, const char* build_date) : _task(task) {
    // strip off dash and commit hash by changing dash to null terminator
    // e.g: v1.2.3-abcdef -> v1.2.3
    const char *dash = strchr(ver, '-');

    int len = dash ? dash - ver : strlen(ver);
    if (len >= sizeof(_version_info)) len = sizeof(_version_info) - 1;
    memcpy(_version_info, ver, len);
    _version_info[len] = 0;

    _build_date = build_date;

    dismiss_after = millis() + BOOT_SCREEN_MILLIS;
  }

  int render(DisplayDriver& display) override {
    if (watchSmall(display)) {
      display.setTextSize(1);
      display.setColor(UIColor::primary_txt);
      display.drawRect(0, 0, display.width(), display.height());   // shows the visible window edge
      display.drawTextCentered(display.width() / 2, 3, "MeshCore");
      display.drawTextCentered(display.width() / 2, 12, _version_info);
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(display.width() / 2, 21, "T-Impulse+");
      return 1000;
    }
    // meshcore logo
    display.setColor(UIColor::corp_blue);
    int logoWidth = 128;
    display.drawXbm((display.width() - logoWidth) / 2, 3, meshcore_logo, logoWidth, 13);

    // meshcore website
    const char* website = "https://meshcore.io";
    display.setColor(UIColor::primary_txt);
    display.setTextSize(1);
    uint16_t websiteWidth = display.getTextWidth(website);
    display.setCursor((display.width() - websiteWidth) / 2, 22);
    display.print(website);

    // version info
    display.setColor(UIColor::primary_txt);
    display.setTextSize(1);
    display.drawTextCentered(display.width()/2, 35, _version_info);

    display.setColor(UIColor::secondary_txt);
    display.setTextSize(1);
    display.drawTextCentered(display.width()/2, 48, _build_date);

    return 1000;
  }

  void poll() override {
    if (millis() >= dismiss_after) {
      _task->gotoHomeScreen();
    }
  }
};

#if ENV_INCLUDE_GPS == 1
// exact period with the largest unit that divides it: "30s", "5m", "2h"
static void formatGpsPeriod(char* buf, size_t size, uint32_t seconds) {
  if (seconds % 3600 == 0) {
    snprintf(buf, size, "%luh", (unsigned long)(seconds / 3600));
  } else if (seconds % 60 == 0) {
    snprintf(buf, size, "%lum", (unsigned long)(seconds / 60));
  } else {
    snprintf(buf, size, "%lus", (unsigned long)seconds);
  }
}

// age of the last fix, rounded down to a single unit: "45s", "12m", "3h"
static void formatFixAge(char* buf, size_t size, uint32_t seconds) {
  if (seconds < 60) {
    snprintf(buf, size, "%lus", (unsigned long)seconds);
  } else if (seconds < 3600) {
    snprintf(buf, size, "%lum", (unsigned long)(seconds / 60));
  } else {
    snprintf(buf, size, "%luh", (unsigned long)(seconds / 3600));
  }
}
#endif

#ifdef WATCH_TRAIL_PAGES
static void watchLine(DisplayDriver& d, int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1, dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1, err = dx + dy;
  for (int i = 0; i < 64; i++) {
    d.fillRect(x0, y0, 1, 1);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}
// arrow in the 32x32 box at the left of the window, pointing "deg" clockwise from screen-up
static void watchArrow(DisplayDriver& d, float deg) {
  const float r = deg * (float)M_PI / 180.0f;
  const float cx = 15.5f, cy = 15.5f;
  const float ux = sinf(r), uy = -cosf(r);
  int tx = (int)lroundf(cx + 14 * ux), ty = (int)lroundf(cy + 14 * uy);
  int bx = (int)lroundf(cx - 10 * ux), by = (int)lroundf(cy - 10 * uy);
  watchLine(d, bx, by, tx, ty);
  watchLine(d, bx + (fabsf(ux) < 0.7f ? 1 : 0), by + (fabsf(ux) < 0.7f ? 0 : 1), tx + (fabsf(ux) < 0.7f ? 1 : 0), ty + (fabsf(ux) < 0.7f ? 0 : 1));
  for (int s = -1; s <= 1; s += 2) {
    const float h = r + s * 2.55f;   // +-146 degrees
    int hx = (int)lroundf(tx + 8 * sinf(h)), hy = (int)lroundf(ty - 8 * cosf(h));
    watchLine(d, tx, ty, hx, hy);
  }
}
static void watchDist(char* out, size_t n, float m) {
  float ft = m * 3.28084f;
  if (ft < 1000) snprintf(out, n, "%dft", (int)lroundf(ft));
  else if (ft < 52800) snprintf(out, n, "%.1fmi", ft / 5280.0f);
  else snprintf(out, n, "%dmi", (int)lroundf(ft / 5280.0f));
}
#endif

struct AdvertPath {
  char    name[32];
  uint32_t recv_timestamp;
};

class HomeScreen : public UIScreen {
  enum HomePage {
    FIRST,
    MESSAGES,
    STATUS,
#if ENV_INCLUDE_GPS == 1
    GPS,
#endif
#ifdef WATCH_TRAIL_PAGES
    MOVE,       // speed / course / altitude, hold = trail start/stop
    BACK,       // backtrack arrow + distance, hold = backtrack on/off
    TRAILS,     // trail to backtrack, hold = next (older) trail
    FAV,        // pin that trail, hold = fav on/off
    DELTRAIL,   // delete that trail, hold twice (within 4 s) = delete
    BACKOPT,    // retrace/start x buzz on/off, hold = next combination
    COMPASS,    // heading, hold = figure-8 calibration
#endif
    RECENT,
    RADIO,
#ifdef BLE_PIN_CODE
    BLUETOOTH,
#endif
    ADVERT,
#if UI_SENSORS_PAGE == 1
    SENSORS,
#endif
#if UI_DISCOVER_SCREEN
    DISCOVERY,
#endif
#ifndef UI_NO_HIBERNATE
    SHUTDOWN,
#endif
    Count    // keep as last
  };

  UITask* _task;
  mesh::RTCClock* _rtc;
  SensorManager* _sensors;
  NodePrefs* _node_prefs;
  uint8_t _page;
  bool _shutdown_init;
  uint16_t _del_armed_id = 0;
  uint8_t _trail_menu = 0;            // TRAILS hold menu: 0 closed, 1 Older, 2 Continue, 3 New, 4 Stop/Cancel
  unsigned long _trail_menu_until = 0;
  unsigned long _del_armed_until = 0;
  int recent_next_idx;
  AdvertPath recent[UI_RECENT_LIST_SIZE];
#if UI_DISCOVER_SCREEN
  DiscoveredNode discovered[DISCOVERED_NODES_TABLE_SIZE]; // not circular, latest discovered nodes are not kept
  uint32_t disc_node_req_tag = 0;
  uint32_t disc_nodes_count = 0;
  uint32_t discovery_req_time = 0;
#endif

  void renderBatteryIndicator(DisplayDriver& display, uint16_t batteryMilliVolts) {
    // Convert millivolts to percentage
#ifndef BATT_MIN_MILLIVOLTS
  #define BATT_MIN_MILLIVOLTS 3000
#endif
#ifndef BATT_MAX_MILLIVOLTS
  #define BATT_MAX_MILLIVOLTS 4200
#endif
    const int minMilliVolts = BATT_MIN_MILLIVOLTS;
    const int maxMilliVolts = BATT_MAX_MILLIVOLTS;
    (void)minMilliVolts; (void)maxMilliVolts;
    int batteryPercentage = watchBattPercent(batteryMilliVolts);

    // battery icon
    int iconWidth = 24;
    int iconHeight = 10;
    int iconX = display.width() - iconWidth - 5; // Position the icon near the top-right corner
    int iconY = 0;
    display.setColor(UIColor::title_txt);

    // battery outline
    display.drawRect(iconX, iconY, iconWidth, iconHeight);

    // battery "cap"
    display.fillRect(iconX + iconWidth, iconY + (iconHeight / 4), 3, iconHeight / 2);

    // fill the battery based on the percentage
    int fillWidth = (batteryPercentage * (iconWidth - 4)) / 100;
    display.fillRect(iconX + 2, iconY + 2, fillWidth, iconHeight - 4);

    // while charging, show a bolt (or a plug once full) just left of the battery,
    // keeping the fill bar itself clean and uninterrupted
    int chg = watchChargeState();
    bool charging = chg != 0;
    if (charging) {
      const uint8_t* symbol = (chg == 2 || (chg == 1 && batteryPercentage >= 100)) ? plug_icon : charging_icon;
      display.setColor(UIColor::title_txt);
      display.drawXbm(iconX - 9, iconY + 1, symbol, 8, 8);
    }

    // show muted icon if buzzer is muted (shifted further left when the charging
    // icon already occupies the slot immediately left of the battery)
#ifdef PIN_BUZZER
    if (_task->isBuzzerQuiet()) {
      display.setColor(UIColor::warning_txt);
      display.drawXbm(iconX - (charging ? 18 : 9), iconY + 1, muted_icon, 8, 8);
    }
#endif

#if UI_HAS_JOYSTICK
    // show lock icon left of the other icons when buttons are locked
    if (_task->isLocked()) {
      int x = iconX - (charging ? 18 : 9);
  #ifdef PIN_BUZZER
      if (_task->isBuzzerQuiet()) x -= 9;
  #endif
      display.setColor(UIColor::title_txt);
      display.drawXbm(x, iconY + 1, lock_icon, 8, 8);
    }
#endif
  }

  CayenneLPP sensors_lpp;
  int sensors_nb = 0;
  bool sensors_scroll = false;
  int sensors_scroll_offset = 0;
  int next_sensors_refresh = 0;

  void refresh_sensors() {
    if (millis() > next_sensors_refresh) {
      sensors_lpp.reset();
      sensors_nb = 0;
      sensors_lpp.addVoltage(TELEM_CHANNEL_SELF, (float)board.getBattMilliVolts() / 1000.0f);
      sensors.querySensors(0xFF, sensors_lpp);
      LPPReader reader (sensors_lpp.getBuffer(), sensors_lpp.getSize());
      uint8_t channel, type;
      while(reader.readHeader(channel, type)) {
        reader.skipData(type);
        sensors_nb ++;
      }
      sensors_scroll = sensors_nb > UI_RECENT_LIST_SIZE;
      if (display.isEink()) // preserve eink displays
        next_sensors_refresh = millis() + 60000; // refresh sensor values every 1 min
      else
        next_sensors_refresh = millis() + 5000; // refresh sensor values every 5 sec
    }
  }

public:
  HomeScreen(UITask* task, mesh::RTCClock* rtc, SensorManager* sensors, NodePrefs* node_prefs)
     : _task(task), _rtc(rtc), _sensors(sensors), _node_prefs(node_prefs), _page(0),
       _shutdown_init(false), sensors_lpp(200)
  {
    memset(recent, 0, sizeof(recent));
    recent_next_idx = 0;
  }

  void addToRecents(ContactInfo &contact) {
    auto p = &recent[recent_next_idx];
    recent_next_idx = (recent_next_idx + 1) % UI_RECENT_LIST_SIZE;

    StrHelper::strncpy(p->name, contact.name, sizeof(p->name));
    p->recv_timestamp = _rtc->getCurrentTime();
  }

#if UI_DISCOVER_SCREEN
  bool sendDiscoverRequest() {
    uint8_t cmd_bytes[6];
    cmd_bytes[0] = CTL_TYPE_NODE_DISCOVER_REQ | 1; // DISCOVER_REQ | prefix only
    cmd_bytes[1] = 0xFF;     // Repeaters
    _task->getMesh()->getRNG()->random((uint8_t *) &disc_node_req_tag, 4);  // generate random tag
    memcpy(&cmd_bytes[2], &disc_node_req_tag, 4);
    disc_nodes_count = 0;
    mesh::Packet* req = _task->getMesh()->createControlData(cmd_bytes, sizeof(cmd_bytes));
    if (req) {
      _task->getMesh()->sendZeroHop(req);
      discovery_req_time = millis();
      return true;
    }
    return false;
  }

  void handleDiscoverResponse(const mesh::Packet* packet) {
    if (disc_nodes_count < DISCOVERED_NODES_TABLE_SIZE && memcmp(&packet->payload[2], &disc_node_req_tag, 4) == 0) {
      auto d = &discovered[disc_nodes_count++];
      memcpy(d->pubkey_prefix, &packet->payload[6], 8);
      d->type = packet->payload[0] & 0xF;
      d->snr_out = ((int8_t)packet->payload[1]) / 4.0;
      d->snr_in = radio_driver.getLastSNR();
      ContactInfo* c = _task->getMesh()->lookupContactByPubKey(&packet->payload[6], 8);
      if (c != NULL) {
        strncpy(d->name, c->name, 32);
      } else {
        d->name[0] = 0;
      }
    }
  }
#endif

  void poll() override {
    if (_shutdown_init && !_task->isButtonPressed()) {  // must wait for USR button to be released
      _task->shutdown();
    }
  }

  // ---------- 64x32 OLED layouts (one function per page) ----------
  int renderSmall(DisplayDriver& display) {
    char tmp[40];
    display.setTextSize(1);
    display.setColor(UIColor::primary_txt);
    uint32_t raw_now = _rtc->getCurrentTime();
    bool rtc_ok = raw_now >= 1735689600UL;
    if (_page == HomePage::FIRST) {
      char time_str[8] = "--:--", date_str[16] = "no time sync";
      if (rtc_ok) {
        DateTime dt(watchLocalTime(raw_now, _node_prefs->tz_offset));
        watchFmtTime(time_str, sizeof(time_str), dt);
        if (trail::clock12())   // 10 chars max on the 64 px row: "Thu 10 PM"
          snprintf(date_str, sizeof(date_str), "%s %d %s", WATCH_DOW[dt.dayOfTheWeek() % 7], dt.day(), watchAmPm(dt));
        else
          snprintf(date_str, sizeof(date_str), "%s %s %d", WATCH_DOW[dt.dayOfTheWeek() % 7],
                   WATCH_MON[(dt.month() + 11) % 12], dt.day());
      }
      display.setTextSize(2);
      display.drawTextCentered(display.width() / 2, 0, time_str);   // 5 chars x 12 px = 60 px
      display.setTextSize(1);
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(display.width() / 2, 17, date_str);
      display.setColor(UIColor::primary_txt);
      int unread = _task->getUnreadCount();
      snprintf(tmp, sizeof(tmp), "M%d", unread);
      display.drawTextLeftAlign(0, 25, tmp);
      if (_task->hasConnection()) strcpy(tmp, "BLE ok");
      else if (!_task->isBluetoothEnabled()) strcpy(tmp, "BLE off");
      else if (_task->showBLEPin()) snprintf(tmp, sizeof(tmp), "%06lu", (unsigned long)_task->getBLEPin());
      else strcpy(tmp, "BLE --");
      display.drawTextRightAlign(display.width() - 1, 25, tmp);
      return 5000;
    }
    if (_page == HomePage::MESSAGES) {
      if (_task->_last_msg_ts == 0) {
        snprintf(tmp, sizeof(tmp), "Unread %d", _task->getUnreadCount());
        watchRow(display, 0, tmp);
        display.setColor(UIColor::secondary_txt);
        watchRow(display, 1, "no messages");
        return 5000;
      }
      char age[12];
      watchFormatAge(age, sizeof(age), (int)(_rtc->getCurrentTime() - _task->_last_msg_ts));
      char nm[sizeof(_task->_last_msg_from)];
      display.translateUTF8ToBlocks(nm, _task->_last_msg_from, sizeof(nm));
      snprintf(tmp, sizeof(tmp), "%d|%s", _task->getUnreadCount(), age);
      int aw = display.getTextWidth(tmp);
      display.setColor(UIColor::warning_txt);
      display.drawTextEllipsized(0, 0, display.width() - aw - 3, nm);
      display.setColor(UIColor::secondary_txt);
      display.drawTextRightAlign(display.width() - 1, 0, tmp);
      display.setColor(UIColor::primary_txt);
      watchMsgRows(display, _task->_last_msg_text, 1, 3);
      return 2500;
    }
    if (_page == HomePage::STATUS) {
      uint16_t mv = _task->getBattMilliVolts();
      int chg = watchChargeState();   // + charging, = full, ! USB but not charging
      int pct = watchBattPercent(mv);
      snprintf(tmp, sizeof(tmp), "%d%%%s %d.%02dV", pct, chg == 1 ? "+" : chg == 2 ? "=" : chg == 3 ? "!" : "", mv / 1000, (mv % 1000) / 10);
      watchRow(display, 0, tmp);
      if (_task->hasConnection()) strcpy(tmp, "Ph: BLE ok");
      else if (!_task->isBluetoothEnabled()) strcpy(tmp, "Ph: BLE off");
      else if (_task->showBLEPin()) snprintf(tmp, sizeof(tmp), "Ph:%06lu", (unsigned long)_task->getBLEPin());
      else strcpy(tmp, "Ph: --");
      watchRow(display, 1, tmp);
      if (_task->_heard_ts == 0) {
        display.setColor(UIColor::secondary_txt);
        watchRow(display, 2, "Heard: none");
      } else {
        char age[12], nm[sizeof(_task->_heard_name)];
        watchFormatAge(age, sizeof(age), (int)(_rtc->getCurrentTime() - _task->_heard_ts));
        display.translateUTF8ToBlocks(nm, _task->_heard_name, sizeof(nm));
        int aw = display.getTextWidth(age);
        display.drawTextEllipsized(0, 16, display.width() - aw - 3, nm);
        display.drawTextRightAlign(display.width() - 1, 16, age);
        display.setColor(UIColor::secondary_txt);
        snprintf(tmp, sizeof(tmp), "S%.1f R%d", _task->_heard_snr, (int)_task->_heard_rssi);
        watchRow(display, 3, tmp);
      }
      return 5000;
    }
#if ENV_INCLUDE_GPS == 1
    if (_page == HomePage::GPS) {
      // 10 x 4 rows: fix state (+grid) / in view + used / best C/N0 + count >= 30 dB-Hz (or lat) /
      // bytes heard (or lon)
      LocationProvider* nmea = sensors.getLocationProvider();
      bool gps_state = _task->getGPSState();
      uint32_t period = nmea != NULL ? nmea->getGpsPeriod() : 0;
      if (nmea == NULL) { watchRow(display, 0, "GPS"); watchRow(display, 1, "no GPS"); return 5000; }
      LocationProvider::SkyView sky;
      nmea->getSkyView(sky);
      const bool motionSleep = gps_state && nmea->isMotionSleeping();
      const bool sleeping = gps_state && !motionSleep && period != 0 && !nmea->isActive();
      const bool hasFix = gps_state && !motionSleep && nmea->isValid();
      // Plain layout: satellites, then position (or "No fix"). The diagnostics go to the flash log.
      if (!gps_state) {
        watchRow(display, 0, "GPS off");
        display.setColor(UIColor::secondary_txt);
        watchRow(display, 3, "hold=on");
        return 5000;
      }
      if (motionSleep || sleeping) {   // receiver off: say so, show the last position if there is one
        watchRow(display, 0, motionSleep ? "GPS sleep" : "GPS zzz");
        const LocationProvider::LastFix lf = nmea->getLastFix();
        if (lf.valid) {
          snprintf(tmp, sizeof(tmp), "%.4f", lf.latitude / 1000000.);
          watchRow(display, 1, tmp);
          snprintf(tmp, sizeof(tmp), "%.4f", lf.longitude / 1000000.);
          watchRow(display, 2, tmp);
        } else {
          watchRow(display, 1, "No fix");
        }
        return 5000;
      }
      snprintf(tmp, sizeof(tmp), "Sats %u/%u", (unsigned)sky.used, (unsigned)(sky.inView < sky.used ? sky.used : sky.inView));
      watchRow(display, 0, tmp);
      if (hasFix) {
        snprintf(tmp, sizeof(tmp), "%.4f", nmea->getLatitude() / 1000000.);
        watchRow(display, 1, tmp);
        snprintf(tmp, sizeof(tmp), "%.4f", nmea->getLongitude() / 1000000.);
        watchRow(display, 2, tmp);
      } else {
        watchRow(display, 1, "No fix");
      }
      return 5000;
    }
#endif
#ifdef WATCH_TRAIL_PAGES
    if (_page == HomePage::MOVE) {
      LocationProvider* l = sensors.getLocationProvider();
      float mph = 0, crs = -1;
      const bool m = trail::motion(l, mph, crs);
      const bool moving = m && mph >= 1.0f;
      if (moving) snprintf(tmp, sizeof(tmp), "%.1f mph", mph); else strcpy(tmp, "-- mph");
      watchRow(display, 0, tmp);
      if (moving && crs >= 0) snprintf(tmp, sizeof(tmp), "Crs %03d %s", ((int)lroundf(crs)) % 360, trail::cardinal(crs));
      else strcpy(tmp, "Crs --");
      watchRow(display, 1, tmp);
      if (l != NULL && l->isActive() && l->isValid()) snprintf(tmp, sizeof(tmp), "Alt %ldft", (long)lroundf(l->getAltitude() / 1000.0f * 3.28084f));
      else strcpy(tmp, (l != NULL && l->isActive()) ? "No fix" : "GPS idle");
      watchRow(display, 2, tmp);
      if (trail::recording()) { snprintf(tmp, sizeof(tmp), "REC %lupt", (unsigned long)trail::activePoints()); watchRow(display, 3, tmp); }
      else { display.setColor(UIColor::secondary_txt); watchRow(display, 3, "hold=rec"); }
      return 1000;
    }
    if (_page == HomePage::BACK) {
      const TrailNav& n = trail::nav();
      if (!trail::backtrack()) {
        watchRow(display, 0, "Backtrack");
        watchRow(display, 1, "off");
        { const TrailMeta* fm = trail::find(trail::followId());
          if (fm) watchTrailLabel(tmp, sizeof(tmp), fm); else strcpy(tmp, "no trail");
          watchRow(display, 2, tmp); }
        display.setColor(UIColor::secondary_txt);
        watchRow(display, 3, "hold=go");
        return 2000;
      }
      if (!n.trail || !n.fix || !n.target) {
        watchRow(display, 0, "Back ON");
        watchRow(display, 1, !n.trail ? "no trail" : (!n.fix ? "No fix" : "..."));
        display.setColor(UIColor::secondary_txt);
        watchRow(display, 3, "hold=stop");
        return 1000;
      }
      if (n.done) {
        watchRow(display, 0, "At start!");
        watchDist(tmp, sizeof(tmp), n.dist_m); watchRow(display, 1, tmp);
        return 1000;
      }
      if (n.heading_ok) {
        watchArrow(display, n.bearing - n.heading);
      } else {          // no heading: true bearing as text
        snprintf(tmp, sizeof(tmp), "%03d", ((int)lroundf(n.bearing)) % 360); display.drawTextLeftAlign(0, 4, tmp);
        display.drawTextLeftAlign(0, 14, trail::cardinal(n.bearing));
        display.drawTextLeftAlign(0, 24, "brg");
      }
      watchDist(tmp, sizeof(tmp), n.dist_m); display.drawTextLeftAlign(33, 0, tmp);
      display.drawTextLeftAlign(33, 8, n.src == 'G' ? "GPS" : (n.src == 'M' ? "Mag" : "no hd"));
      if (trail::target() == 1) strcpy(tmp, "Start"); else snprintf(tmp, sizeof(tmp), "R%lu", (unsigned long)n.left);
      display.drawTextLeftAlign(33, 16, tmp);
      display.drawTextLeftAlign(33, 24, trail::buzzOn() ? "Bz on" : "Bz --");
      return 500;
    }
    if (_page == HomePage::DELTRAIL) {
      const TrailMeta* fm = trail::find(trail::followId());
      watchRow(display, 0, "Delete");
      if (fm == NULL) { watchRow(display, 1, "no trail"); return 5000; }
      watchTrailLabel(tmp, sizeof(tmp), fm); watchRow(display, 1, tmp);
      if (fm->flags & TRF_OPEN) watchRow(display, 2, "recording");
      else if (_del_armed_id == fm->id && millis() < _del_armed_until) watchRow(display, 2, "hold=YES");
      display.setColor(UIColor::secondary_txt);
      watchRow(display, 3, (_del_armed_id == fm->id && millis() < _del_armed_until) ? "click=no" : "hold x2");
      return 500;
    }
    if (_page == HomePage::TRAILS && _trail_menu && millis() < _trail_menu_until) {
      const TrailMeta* fm = trail::find(trail::followId());
      if (fm) watchTrailLabel(tmp, sizeof(tmp), fm); else strcpy(tmp, "Trails");
      watchRow(display, 0, tmp);
      static const char* const opts[] = { "", "> Older", "> Continue", "> New", "> Cancel" };
      watchRow(display, 1, (_trail_menu == 4 && trail::recording()) ? "> Stop" : opts[_trail_menu]);
      display.setColor(UIColor::secondary_txt);
      watchRow(display, 2, "click=next");
      watchRow(display, 3, "hold=ok");
      return 300;
    }
    if (_page == HomePage::TRAILS || _page == HomePage::FAV) {
      const TrailMeta* fm = trail::find(trail::followId());
      if (fm == NULL) { watchRow(display, 0, "Trails"); watchRow(display, 1, "none yet"); return 5000; }
      watchTrailLabel(tmp, sizeof(tmp), fm);
      watchRow(display, 0, tmp);
      if (_page == HomePage::TRAILS) {
        snprintf(tmp, sizeof(tmp), "%lupt%s%s", (unsigned long)fm->points, (fm->flags & TRF_PINNED) ? " fav" : "", (fm->flags & TRF_OPEN) ? " R" : "");
        watchRow(display, 1, tmp);
        if (fm->start_epoch >= 1735689600UL) {
          DateTime dt(watchLocalTime(fm->start_epoch, _node_prefs->tz_offset));
          char hm[8];
          watchFmtTime(hm, sizeof(hm), dt);
          snprintf(tmp, sizeof(tmp), "%d/%d %s%s", dt.month(), dt.day(), hm,
                   trail::clock12() ? (dt.hour() < 12 ? "a" : "p") : "");
        } else strcpy(tmp, trail::selectedId() == 0 ? "(newest)" : "");
        watchRow(display, 2, tmp);
        display.setColor(UIColor::secondary_txt);
        watchRow(display, 3, "hold=older");
      } else {
        watchRow(display, 1, (fm->flags & TRF_PINNED) ? "pinned" : "not fav");
        snprintf(tmp, sizeof(tmp), "%d/%d favs", trail::pins(), TRAIL_MAX_PINS); watchRow(display, 2, tmp);
        display.setColor(UIColor::secondary_txt);
        watchRow(display, 3, "hold=flip");
      }
      return 5000;
    }
    if (_page == HomePage::BACKOPT) {
      watchRow(display, 0, "Back opts");
      watchRow(display, 1, trail::target() == 1 ? "To start" : "Retrace");
      watchRow(display, 2, trail::buzzOn() ? "Buzz on" : "Buzz off");
      display.setColor(UIColor::secondary_txt);
      watchRow(display, 3, "hold=next");
      return 5000;
    }
    if (_page == HomePage::COMPASS) {
      if (!trail::compassOk()) { watchRow(display, 0, "Compass"); watchRow(display, 1, "not found"); return 5000; }
      int left = trail::compassCalLeft();
      if (left >= 0) {
        snprintf(tmp, sizeof(tmp), "Cal %ds", left); watchRow(display, 0, tmp);
        watchRow(display, 1, "figure-8s");
        watchRow(display, 2, "all ways");
        return 500;
      }
      float h;
      if (trail::compassHeading(h)) snprintf(tmp, sizeof(tmp), "Hdg %03d %s", ((int)lroundf(h)) % 360, trail::cardinal(h));
      else strcpy(tmp, "Hdg --");
      watchRow(display, 0, tmp);
      int8_t res = trail::compassCalResult();
      watchRow(display, 1, res == 0 ? "cal FAILED" : (trail::compassCalibrated() ? "cal ok" : "not cal"));
      display.setColor(UIColor::secondary_txt);
      watchRow(display, 3, "hold=cal");
      return 500;
    }
#endif
    if (_page == HomePage::RECENT) {
      int row = 0;
      for (int i = 0, k = recent_next_idx; i < UI_RECENT_LIST_SIZE && row < 4; i++, k = (k + 1) % UI_RECENT_LIST_SIZE) {
        auto a = &recent[k];
        if (a->name[0] == 0) continue;
        char age[12], nm[sizeof(a->name)];
        watchFormatAge(age, sizeof(age), (int)(_rtc->getCurrentTime() - a->recv_timestamp));
        display.translateUTF8ToBlocks(nm, a->name, sizeof(nm));
        int aw = display.getTextWidth(age);
        display.drawTextEllipsized(0, row * 8, display.width() - aw - 3, nm);
        display.drawTextRightAlign(display.width() - 1, row * 8, age);
        row++;
      }
      if (row == 0) watchRow(display, 1, "no adverts");
      return 5000;
    }
    if (_page == HomePage::RADIO) {
      snprintf(tmp, sizeof(tmp), "%06.2f", _node_prefs->freq); watchRow(display, 0, tmp);
      snprintf(tmp, sizeof(tmp), "SF%d CR%d", _node_prefs->sf, _node_prefs->cr); watchRow(display, 1, tmp);
      snprintf(tmp, sizeof(tmp), "BW%.1f", _node_prefs->bw); watchRow(display, 2, tmp);
      snprintf(tmp, sizeof(tmp), "%ddBm N%d", _node_prefs->tx_power_dbm, radio_driver.getNoiseFloor()); watchRow(display, 3, tmp);
      return 5000;
    }
#ifdef BLE_PIN_CODE
    if (_page == HomePage::BLUETOOTH) {
      watchRow(display, 0, "Bluetooth");
      watchRow(display, 1, _task->isBluetoothEnabled() ? "ON" : "OFF");
      if (_task->hasConnection()) strcpy(tmp, "connected");
      else if (_task->showBLEPin()) snprintf(tmp, sizeof(tmp), "PIN %06lu", (unsigned long)_task->getBLEPin());
      else strcpy(tmp, "paired");
      display.setColor(UIColor::secondary_txt);
      watchRow(display, 2, tmp);
      watchRow(display, 3, "hold=flip");
      return 5000;
    }
#endif
    if (_page == HomePage::ADVERT) {
      watchRow(display, 0, "Advert");
      display.setColor(UIColor::secondary_txt);
      watchRow(display, 1, "sends a LoRa");
      watchRow(display, 2, "packet");
      watchRow(display, 3, "hold=send");
      return 5000;
    }
#ifndef UI_NO_HIBERNATE
    if (_page == HomePage::SHUTDOWN) {
      if (_shutdown_init) { display.setColor(UIColor::warning_txt); watchRow(display, 1, "hibernating"); }
      else { watchRow(display, 0, "Power off"); display.setColor(UIColor::secondary_txt); watchRow(display, 2, "hold=off"); }
      return 5000;
    }
#endif
    return 5000;
  }

  int render(DisplayDriver& display) override {
    if (watchSmall(display)) return renderSmall(display);
    display.setColor(UIColor::title_bkg);
    display.fillRect(0, 0, display.width(), 12);
    char tmp[80];
    // node name
    display.setTextSize(1);
    display.setColor(UIColor::title_txt);
    char filtered_name[sizeof(_node_prefs->node_name)];
    display.translateUTF8ToBlocks(filtered_name, _node_prefs->node_name, sizeof(filtered_name));
    display.setCursor(0, 2);
    display.print(filtered_name);

    // battery voltage
    renderBatteryIndicator(display, _task->getBattMilliVolts());

    // curr page indicator
    if (UIColor::title_bkg == UIColor::window_bkg) {
      display.setColor(UIColor::title_txt);
    } else {
      display.setColor(UIColor::title_bkg);
    }
    int y = 14;
    int x = display.width() / 2 - 5 * (HomePage::Count-1);
    for (uint8_t i = 0; i < HomePage::Count; i++, x += 10) {
      if (i == _page) {
        display.fillRect(x-1, y-1, 4, 4);
      } else {
        display.fillRect(x, y, 2, 2);
      }
    }

    if (_page == HomePage::FIRST) {
      static constexpr uint32_t MIN_VALID_EPOCH = 1735689600UL; // 2025-01-01
      uint32_t raw_now = _rtc->getCurrentTime();
      char time_str[8] = "--:--";
      char date_str[20] = "not synced";
      if (raw_now >= MIN_VALID_EPOCH) {
        DateTime dt(watchLocalTime(raw_now, _node_prefs->tz_offset));
        watchFmtTime(time_str, sizeof(time_str), dt);
        if (trail::clock12())
          snprintf(date_str, sizeof(date_str), "%s %s %d %s", WATCH_DOW[dt.dayOfTheWeek() % 7],
                   WATCH_MON[(dt.month() + 11) % 12], dt.day(), watchAmPm(dt));
        else
          snprintf(date_str, sizeof(date_str), "%s %s %d %d", WATCH_DOW[dt.dayOfTheWeek() % 7],
                   WATCH_MON[(dt.month() + 11) % 12], dt.day(), dt.year());
      }
      display.setColor(UIColor::primary_txt);
      display.setTextSize(3);
      display.drawTextCentered(display.width() / 2, 19, time_str);
      display.setTextSize(1);
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(display.width() / 2, 44, date_str);

      // bottom line: unread count (left) + phone link / BLE PIN (right)
      display.setColor(UIColor::primary_txt);
      int unread = _task->getUnreadCount();
      if (unread > 0) snprintf(tmp, sizeof(tmp), "MSG %d", unread);
      else snprintf(tmp, sizeof(tmp), "MSG -");
      display.drawTextLeftAlign(0, 55, tmp);
      display.setColor(UIColor::warning_txt);
      if (_task->hasConnection()) {
        display.drawTextRightAlign(display.width() - 1, 55, "BLE ok");
      } else if (!_task->isBluetoothEnabled()) {
        display.drawTextRightAlign(display.width() - 1, 55, "BLE off");
      } else if (_task->showBLEPin()) {
        snprintf(tmp, sizeof(tmp), "PIN %06lu", (unsigned long)_task->getBLEPin());
        display.drawTextRightAlign(display.width() - 1, 55, tmp);
      }
      return 5000;
    } else if (_page == HomePage::MESSAGES) {
      display.setTextSize(1);
      display.setColor(UIColor::primary_txt);
      snprintf(tmp, sizeof(tmp), "Unread %d", _task->getUnreadCount());
      display.drawTextLeftAlign(0, 19, tmp);
      if (_task->_last_msg_ts == 0) {
        display.setColor(UIColor::secondary_txt);
        display.drawTextCentered(display.width() / 2, 36, "No messages yet");
        return 5000;
      }
      char age[12];
      watchFormatAge(age, sizeof(age), (int)(_rtc->getCurrentTime() - _task->_last_msg_ts));
      display.drawTextRightAlign(display.width() - 1, 19, age);
      char filt[sizeof(_task->_last_msg_from)];
      display.translateUTF8ToBlocks(filt, _task->_last_msg_from, sizeof(filt));
      display.setColor(UIColor::warning_txt);
      display.drawTextEllipsized(0, 30, display.width(), filt);
      char ftxt[sizeof(_task->_last_msg_text)];
      display.translateUTF8ToBlocks(ftxt, _task->_last_msg_text, sizeof(ftxt));
      if (strlen(ftxt) > 42) { ftxt[39] = '.'; ftxt[40] = '.'; ftxt[41] = '.'; ftxt[42] = 0; }
      display.setColor(UIColor::primary_txt);
      display.setCursor(0, 41);
      display.printWordWrap(ftxt, display.width());
      return 5000;
    } else if (_page == HomePage::STATUS) {
      display.setTextSize(1);
      display.setColor(UIColor::primary_txt);
      uint16_t mv = _task->getBattMilliVolts();
      int chg = watchChargeState();
      int pct = watchBattPercent(mv);
      snprintf(tmp, sizeof(tmp), "Bat %d%% %d.%02dV %s", pct, mv / 1000, (mv % 1000) / 10,
               chg == 1 ? "chg" : chg == 2 ? "full" : chg == 3 ? "NO CHG" : "");
      display.drawTextLeftAlign(0, 19, tmp);
      if (_task->hasConnection()) strcpy(tmp, "Phone: connected");
      else if (!_task->isBluetoothEnabled()) strcpy(tmp, "Phone: BLE off");
      else if (_task->showBLEPin()) snprintf(tmp, sizeof(tmp), "Phone: -- PIN %06lu", (unsigned long)_task->getBLEPin());
      else strcpy(tmp, "Phone: --");
      display.drawTextLeftAlign(0, 30, tmp);
      if (_task->_heard_ts == 0) {
        display.setColor(UIColor::secondary_txt);
        display.drawTextLeftAlign(0, 41, "Heard: nothing yet");
      } else {
        char filt[sizeof(_task->_heard_name)];
        display.translateUTF8ToBlocks(filt, _task->_heard_name, sizeof(filt));
        char age[12];
        watchFormatAge(age, sizeof(age), (int)(_rtc->getCurrentTime() - _task->_heard_ts));
        int aw = display.getTextWidth(age);
        display.drawTextEllipsized(0, 41, display.width() - aw - 3, filt);
        display.drawTextRightAlign(display.width() - 1, 41, age);
        display.setColor(UIColor::secondary_txt);
        snprintf(tmp, sizeof(tmp), "SNR %.1f  RSSI %d", _task->_heard_snr, (int)_task->_heard_rssi);
        display.drawTextLeftAlign(0, 52, tmp);
      }
      return 5000;
    } else if (false) {
      static constexpr uint32_t MIN_VALID_RTC_EPOCH = 1735689600UL; // 2025-01-01 00:00:00 UTC
      uint32_t raw_now = _rtc->getCurrentTime();
      bool rtc_valid = (raw_now >= MIN_VALID_RTC_EPOCH);
      const bool compact_screen = (display.height() < 120);

      char time_str[8] = "--:--";
      char date_str[12] = "";
      if (_node_prefs->ui_show_clock) {
        if (rtc_valid) {
          uint32_t local_now = (uint32_t)((int64_t)raw_now + (int64_t)(_node_prefs->tz_offset * 3600.0f));
          DateTime dt (local_now);
          snprintf(time_str, sizeof(time_str), "%02d:%02d", dt.hour(), dt.minute());
          if (compact_screen) {
            snprintf(date_str, sizeof(date_str), "%02d/%02d/%02d", dt.day(), dt.month(), dt.year() % 100);
          } else {
            snprintf(date_str, sizeof(date_str), "%02d/%02d/%d", dt.day(), dt.month(), dt.year());
          }
        } else {
          strcpy(date_str, compact_screen ? "--/--/--" : "--/--/----");
        }
      }

      if (_node_prefs->ui_show_clock && compact_screen) {
        display.setColor(UIColor::primary_txt);
        display.setTextSize(1);
        snprintf(tmp, sizeof(tmp), "MSG:%d", _task->getMsgCount());
        display.drawTextLeftAlign(0, 19, tmp);
        display.setColor(UIColor::secondary_txt);
        display.drawTextRightAlign(display.width() - 1, 19, date_str);

        display.setColor(UIColor::primary_txt);
        #ifdef ENABLE_WIFI_INTERFACE
        display.setTextSize(1);
        display.drawTextCentered(display.width() / 2, 29, time_str);
        IPAddress ip = WiFi.localIP();
        snprintf(tmp, sizeof(tmp), "IP: %d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
        display.drawTextCentered(display.width() / 2, 40, tmp);
        #else
        display.setTextSize(2);
        display.drawTextCentered(display.width() / 2, 30, time_str);
        #endif

        if (_task->hasConnection()) {
          display.setColor(UIColor::warning_txt);
          display.setTextSize(1);
          display.drawTextCentered(display.width() / 2, 51, "< Connected >");
        } else if (_task->showBLEPin()) { // BT pin
          display.setColor(UIColor::warning_txt);
          display.setTextSize(1);
          snprintf(tmp, sizeof(tmp), "Pin:%lu", (unsigned long)_task->getBLEPin());
          display.drawTextCentered(display.width() / 2, 51, tmp);
        }
      } else {
        display.setColor(UIColor::primary_txt);
        #ifdef ENABLE_WIFI_INTERFACE
        // smaller unread message ui for wifi variants
        display.setTextSize(1);
        sprintf(tmp, "Unread Msg: %d", _task->getMsgCount());
        display.drawTextCentered(display.width() / 2, 22, tmp);
        #else
        // larger unread message ui for non wifi variants
        display.setTextSize(2);
        sprintf(tmp, "MSG: %d", _task->getMsgCount());
        display.drawTextCentered(display.width() / 2, 22, tmp);
        #endif
        if (_node_prefs->ui_show_clock) {
          display.setTextSize(3);
          display.drawTextCentered(display.width() / 2, 60, time_str);
          display.setTextSize(1);
          display.drawTextCentered(display.width() / 2, 80, date_str);
        }
        #ifdef ENABLE_WIFI_INTERFACE
          IPAddress ip = WiFi.localIP();
          snprintf(tmp, sizeof(tmp), "IP: %d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
          display.setTextSize(1);
          display.drawTextCentered(display.width() / 2, 32, tmp);
        #endif
        if (_task->hasConnection()) {
          display.setColor(UIColor::warning_txt);
          display.setTextSize(1);
          if (_node_prefs->ui_show_clock)
            display.drawTextCentered(display.width() / 2, 110, "< Connected >");
          else
            display.drawTextCentered(display.width() / 2, 43, "< Connected >");
        } else if (_task->showBLEPin()) { // BT pin
          display.setColor(UIColor::warning_txt);
          sprintf(tmp, "Pin:%lu", (unsigned long)_task->getBLEPin());
          if (_node_prefs->ui_show_clock) {
            display.setTextSize(1);
            display.drawTextCentered(display.width() / 2, 110, tmp);
          } else {
            display.setTextSize(2);
            display.drawTextCentered(display.width() / 2, 43, tmp);
          }
        }
      }
    } else if (_page == HomePage::RECENT) {
      display.setColor(UIColor::primary_txt);
      int y = 20;
      for (int i = 0, k = recent_next_idx; i < UI_RECENT_LIST_SIZE; i++, k = (k + 1) % UI_RECENT_LIST_SIZE) {
        auto a = &recent[k];
        if (a->name[0] == 0) continue;  // empty slot
        int secs = _rtc->getCurrentTime() - a->recv_timestamp;
        if (secs < 60) {
          sprintf(tmp, "%ds", secs);
        } else if (secs < 60*60) {
          sprintf(tmp, "%dm", secs / 60);
        } else {
          sprintf(tmp, "%dh", secs / (60*60));
        }

        int timestamp_width = display.getTextWidth(tmp);
        int max_name_width = display.width() - timestamp_width - 1;

        char filtered_recent_name[sizeof(a->name)];
        display.translateUTF8ToBlocks(filtered_recent_name, a->name, sizeof(filtered_recent_name));
        display.drawTextEllipsized(0, y, max_name_width, filtered_recent_name);
        display.setCursor(display.width() - timestamp_width - 1, y);
        display.print(tmp);
        y += 11;
      }
      if (y == 20) {
        display.drawTextCentered(display.width() / 2, 32, "No recent adverts");
      }
    } else if (_page == HomePage::RADIO) {
      display.setColor(UIColor::primary_txt);
      display.setTextSize(1);
      // freq / sf
      display.setCursor(0, 20);
      sprintf(tmp, "FQ: %06.3f   SF: %d", _node_prefs->freq, _node_prefs->sf);
      display.print(tmp);

      display.setCursor(0, 31);
      sprintf(tmp, "BW: %03.2f     CR: %d", _node_prefs->bw, _node_prefs->cr);
      display.print(tmp);

      // tx power,  noise floor
      display.setCursor(0, 42);
      sprintf(tmp, "TX: %ddBm", _node_prefs->tx_power_dbm);
      display.print(tmp);
      display.setCursor(0, 53);
      sprintf(tmp, "Noise floor: %d", radio_driver.getNoiseFloor());
      display.print(tmp);
#ifdef BLE_PIN_CODE
    } else if (_page == HomePage::BLUETOOTH) {
      display.setColor(UIColor::corp_blue);
      display.drawXbm((display.width() - 32) / 2, 18,
          _task->isBluetoothEnabled() ? bluetooth_on : bluetooth_off,
          32, 32);
      display.setColor(UIColor::secondary_txt);
      display.setTextSize(1);
      display.drawTextCentered(display.width() / 2, 64 - 11, "toggle: " PRESS_LABEL);
#endif
    } else if (_page == HomePage::ADVERT) {
      display.setColor(UIColor::corp_blue);
      display.drawXbm((display.width() - 32) / 2, 18, advert_icon, 32, 32);
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(display.width() / 2, 64 - 11, "advert: " PRESS_LABEL);
#if ENV_INCLUDE_GPS == 1
    } else if (_page == HomePage::GPS) {
      LocationProvider* nmea = sensors.getLocationProvider();
      char buf[50];
      int y = 18;
      bool gps_state = _task->getGPSState();
      bool hw_gps_state = nmea != NULL && nmea->isHardwareEnabled();
      uint32_t period = nmea != NULL ? nmea->getGpsPeriod() : 0;
      char fix_buf[12] = "";
      bool hasFix = false;
      if (nmea != NULL) {
        uint32_t fix_age = nmea->getLastFixAge();
        if (fix_age == UINT32_MAX) {
          strcpy(fix_buf, "no fix");
        } else {
          formatFixAge(fix_buf, sizeof(fix_buf), fix_age);
          hasFix = true;
        }
      }
      if (nmea != NULL && nmea->hasHardwareEnableState() && gps_state != hw_gps_state) {
        strcpy(buf, gps_state ? "gps off(hw)" : "gps off(sw)");
      } else if (!gps_state) {
        strcpy(buf, "gps off");
      } else if (nmea != NULL && nmea->isMotionSleeping()) {
        strcpy(buf, "gps sleep (still)");
      } else if (period == 0) {
        strcpy(buf, "gps on");
      } else {
        char per[12];
        formatGpsPeriod(per, sizeof(per), period);
        snprintf(buf, sizeof(buf), "%s (%s)", nmea != NULL && nmea->isActive() ? "active" : "sleep", per);
      }
      display.setColor(UIColor::primary_txt);
      display.drawTextLeftAlign(0, y, buf);
      if (nmea == NULL) {
        y = y + 12;
        display.setColor(UIColor::secondary_txt);
        display.drawTextLeftAlign(0, y, "Can't access GPS");
      } else {
        display.setColor(UIColor::primary_txt);
        display.drawTextRightAlign(display.width()-1, y, fix_buf);
        y = y + 12;
        display.setColor(UIColor::secondary_txt);
        display.drawTextLeftAlign(0, y, "sat");
        display.setColor(UIColor::primary_txt);
        sprintf(buf, "%d", nmea->satellitesCount());
        display.drawTextRightAlign(display.width()-1, y, buf);
        if (!hasFix) return 5000;
        y = y + 12;
        display.setColor(UIColor::secondary_txt);
        display.drawTextLeftAlign(0, y, "pos");
        display.setColor(UIColor::primary_txt);
        sprintf(buf, "%.4f %.4f",
          nmea->getLatitude()/1000000., nmea->getLongitude()/1000000.);
        display.drawTextRightAlign(display.width()-1, y, buf);
        y = y + 12;
        char grid[8];
        watchMaidenhead(grid, nmea->getLatitude(), nmea->getLongitude());
        display.setColor(UIColor::secondary_txt);
        display.drawTextLeftAlign(0, y, "grid");
        display.setColor(UIColor::primary_txt);
        sprintf(buf, "%s  %ldm", grid, nmea->getAltitude()/1000);
        display.drawTextRightAlign(display.width()-1, y, buf);
        y = y + 12;
      }
#endif
#if UI_SENSORS_PAGE == 1
    } else if (_page == HomePage::SENSORS) {
      int y = 18;
      refresh_sensors();
      if (sensors_nb == 0) {
        display.setColor(UIColor::primary_txt);
        display.drawTextCentered(display.width() / 2, 32, "No sensor readings");
        return 5000;
      }
      char buf[30];
      char name[30];
      LPPReader r(sensors_lpp.getBuffer(), sensors_lpp.getSize());

      for (int i = 0; i < sensors_scroll_offset; i++) {
        uint8_t channel, type;
        r.readHeader(channel, type);
        r.skipData(type);
      }

      for (int i = 0; i < (sensors_scroll?UI_RECENT_LIST_SIZE:sensors_nb); i++) {
        uint8_t channel, type;
        if (!r.readHeader(channel, type)) { // reached end, reset
          r.reset();
          r.readHeader(channel, type);
        }

        display.setCursor(0, y);
        float v;
        switch (type) {
          case LPP_GPS: // GPS
            float lat, lon, alt;
            r.readGPS(lat, lon, alt);
            strcpy(name, "gps"); sprintf(buf, "%.4f %.4f", lat, lon);
            break;
          case LPP_VOLTAGE:
            r.readVoltage(v);
            strcpy(name, "voltage"); sprintf(buf, "%6.2f", v);
            break;
          case LPP_CURRENT:
            r.readCurrent(v);
            strcpy(name, "current"); sprintf(buf, "%.3f", v);
            break;
          case LPP_TEMPERATURE:
            r.readTemperature(v);
            strcpy(name, "temperature"); sprintf(buf, "%.2f", v);
            break;
          case LPP_RELATIVE_HUMIDITY:
            r.readRelativeHumidity(v);
            strcpy(name, "humidity"); sprintf(buf, "%.2f", v);
            break;
          case LPP_BAROMETRIC_PRESSURE:
            r.readPressure(v);
            strcpy(name, "pressure"); sprintf(buf, "%.2f", v);
            break;
          case LPP_ALTITUDE:
            r.readAltitude(v);
            strcpy(name, "altitude"); sprintf(buf, "%.0f", v);
            break;
          case LPP_POWER:
            r.readPower(v);
            strcpy(name, "power"); sprintf(buf, "%6.2f", v);
            break;
          default:
            r.skipData(type);
            strcpy(name, "unk"); sprintf(buf, "");
        }
        display.setCursor(0, y);
        display.setColor(UIColor::secondary_txt);
        display.print(name);
        display.setColor(UIColor::primary_txt);
        display.setCursor(
          display.width()-display.getTextWidth(buf)-1, y
        );
        display.print(buf);
        y = y + 12;
      }
      if (sensors_scroll) sensors_scroll_offset = (sensors_scroll_offset+1)%sensors_nb;
      else sensors_scroll_offset = 0;
#endif
#if UI_DISCOVER_SCREEN
    } else if (_page == HomePage::DISCOVERY) {
      int count = disc_nodes_count;
      display.setColor(UIColor::primary_txt);
      int y = 20;
      for (int i = 0; i < count; i++, y += 11) {
        char name[32];
        auto a = &discovered[i];
        if ((a->name[0] == 0) || !_node_prefs->ui_nd_name) {
          mesh::Utils::toHex(name, a->pubkey_prefix, 4);
        } else {
          strncpy(name, a->name, 32);
        }
        char filtered_name[sizeof(name)];
        char snr_s[12];
        if (strlen(name) <= 8) { // display snr_o
          sprintf(snr_s, "%02.1f>%02.1f", a->snr_out, a->snr_in);
        } else {
          sprintf(snr_s, "%02.1f", a->snr_in);
        }
        int snr_width = display.getTextWidth(snr_s);
        int max_name_width = display.width() - snr_width - 1;
        display.translateUTF8ToBlocks(filtered_name, name, sizeof(filtered_name));
        display.drawTextEllipsized(0, y, max_name_width, filtered_name);
        display.setCursor(display.width() - snr_width - 1, y);
        display.print(snr_s);
      }
      if (millis() < discovery_req_time + 5000) {
        return 1000; // more frequent updates just after req
      } else if (count < DISCOVERED_NODES_TABLE_SIZE -1) { // show only 5 sec after last disc
        y = 10 + 11 * DISCOVERED_NODES_TABLE_SIZE;
        display.drawTextCentered(display.width() / 2, y, "discover: " PRESS_LABEL);
      }
#endif
#ifndef UI_NO_HIBERNATE
    } else if (_page == HomePage::SHUTDOWN) {
      display.setColor(UIColor::corp_blue);
      display.setTextSize(1);
      if (_shutdown_init) {
        display.setColor(UIColor::warning_txt);
        display.drawTextCentered(display.width() / 2, 34, "hibernating...");
      } else {
        display.setColor(UIColor::secondary_txt);
        display.drawXbm((display.width() - 32) / 2, 18, power_icon, 32, 32);
        display.drawTextCentered(display.width() / 2, 64 - 11, "hibernate:" PRESS_LABEL);
      }
#endif
    }
    return 5000;   // next render after 5000 ms
  }

  void syncTrailFlags() {
#ifdef WATCH_TRAIL_PAGES
    _task->_trail_page = _page == HomePage::BACK;
    _task->_trail_compass = _page == HomePage::COMPASS;
#endif
  }

  bool handleInput(char c) override {
#ifdef WATCH_TRAIL_PAGES
    if (_trail_menu && (_page != HomePage::TRAILS || millis() >= _trail_menu_until)) _trail_menu = 0;
    if (_trail_menu && (c == KEY_NEXT || c == KEY_RIGHT)) {   // click steps through the menu
      _trail_menu = _trail_menu % 4 + 1; _trail_menu_until = millis() + 8000;
      return true;
    }
    if (_trail_menu && (c == KEY_LEFT || c == KEY_PREV)) { _trail_menu = 0; return true; }
    if (c == KEY_NEXT || c == KEY_RIGHT || c == KEY_LEFT || c == KEY_PREV) _del_armed_id = 0;
#endif
    if (c == KEY_LEFT || c == KEY_PREV) {
      _page = (_page + HomePage::Count - 1) % HomePage::Count;
      syncTrailFlags();
      return true;
    }
    if (c == KEY_ENTER && (_page == HomePage::MESSAGES || _page == HomePage::FIRST)) {
      _task->clearUnread();
      _task->showAlert("Cleared", 800);
      return true;
    }
    if (c == KEY_NEXT || c == KEY_RIGHT) {
      _page = (_page + 1) % HomePage::Count;
      syncTrailFlags();
      if (_page == HomePage::RECENT) {
        _task->showAlert("Recent", 800);
      }
#if UI_DISCOVER_SCREEN
      if (_page == HomePage::DISCOVERY) {
        _task->showAlert("Repeater disc", 800);
      }
#endif
      return true;
    }
#ifdef BLE_PIN_CODE
    if (c == KEY_ENTER && _page == HomePage::BLUETOOTH) {
      if (_task->isBluetoothEnabled()) {  // toggle Bluetooth on/off
        _task->disableBluetooth();
      } else {
        _task->enableBluetooth();
      }
      return true;
    }
#endif
    if (c == KEY_ENTER && _page == HomePage::ADVERT) {
      _task->notify(UIEventType::ack);

      mesh::Packet* pkt;
      if (_node_prefs->advert_loc_policy == ADVERT_LOC_NONE) {
        pkt = _task->getMesh()->createSelfAdvert(_node_prefs->node_name);
      } else {
        pkt = _task->getMesh()->createSelfAdvert(_node_prefs->node_name, sensors.node_lat, sensors.node_lon);
      }
      if (pkt) {
        _task->getMesh()->sendZeroHop(pkt);
        _task->showAlert("Sent!", 1000);
      } else {
        _task->showAlert("Failed", 1000);
      }
      return true;
    }
#if ENV_INCLUDE_GPS == 1
    if (c == KEY_ENTER && _page == HomePage::GPS) {
      if (_node_prefs->ui_gps_action == 1) _task->triggerGPS(); else _task->toggleGPS();
      return true;
    }
#endif
#ifdef WATCH_TRAIL_PAGES
    if (c == KEY_ENTER && _page == HomePage::MOVE) {
      bool ok = trail::setRecording(!trail::recording());
      _task->showAlert(!ok ? "Trail fail" : (trail::recording() ? "Trail ON" : (trail::lastStopDiscarded() ? "Too short" : "Trail off")), 900);
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::BACK) {
      trail::setBacktrack(!trail::backtrack());
      _task->showAlert(trail::backtrack() ? "Back ON" : "Back off", 900);
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::TRAILS) {
      if (!_trail_menu || millis() >= _trail_menu_until) {   // hold opens the menu
        _trail_menu = 1; _trail_menu_until = millis() + 8000;
        return true;
      }
      const uint8_t opt = _trail_menu;
      _trail_menu = 0;
      if (opt == 1) {
        trail::selectNext();
        _task->showAlert(trail::selectedId() == 0 ? "Newest" : "Older", 700);
      } else if (opt == 2) {
        const TrailMeta* fm = trail::find(trail::followId());
        bool ok = fm != NULL && trail::resume(fm->id);
        _task->showAlert(ok ? "Continuing" : "Can't cont", 900);
      } else if (opt == 3) {
        if (trail::recording()) trail::setRecording(false);
        bool ok = trail::setRecording(true);
        _task->showAlert(ok ? "New trail" : "Trail fail", 900);
      } else if (opt == 4 && trail::recording()) {
        trail::setRecording(false);
        _task->showAlert(trail::lastStopDiscarded() ? "Too short" : "Trail off", 900);
      }
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::FAV) {
      const TrailMeta* fm = trail::find(trail::followId());
      if (fm == NULL) { _task->showAlert("No trail", 900); return true; }
      int rr = trail::setPinned(fm->id, !(fm->flags & TRF_PINNED));
      fm = trail::find(trail::followId());
      _task->showAlert(rr == -3 ? "Favs full" : ((fm && (fm->flags & TRF_PINNED)) ? "Fav ON" : "Fav off"), 900);
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::DELTRAIL) {
      const TrailMeta* fm = trail::find(trail::followId());
      if (fm == NULL) { _task->showAlert("No trail", 900); return true; }
      if (fm->flags & TRF_OPEN) { _task->showAlert("Stop rec", 900); return true; }
      if (_del_armed_id != fm->id || millis() >= _del_armed_until) {
        _del_armed_id = fm->id; _del_armed_until = millis() + 4000;
        _task->showAlert("Hold again", 900);
        return true;
      }
      _del_armed_id = 0;
      _task->showAlert(trail::remove(fm->id) ? "Deleted" : "Del fail", 900);
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::BACKOPT) {   // retrace+buzz -> retrace -> start+buzz -> start
      const int st = (trail::target() << 1) | (trail::buzzOn() ? 0 : 1);
      const int nx = (st + 1) & 3;
      trail::setTarget(nx >> 1);
      trail::setBuzz((nx & 1) == 0);
      if ((nx & 1) == 0) _task->haptic(1);
      _task->showAlert(nx == 0 ? "Retr+buzz" : nx == 1 ? "Retrace" : nx == 2 ? "Start+buzz" : "Start", 900);
      return true;
    }
    if (c == KEY_ENTER && _page == HomePage::COMPASS) {
      if (trail::compassOk()) { trail::compassCalStart(); _task->showAlert("Fig-8 20s", 1200); }
      else _task->showAlert("No compass", 900);
      return true;
    }
#endif
#if UI_SENSORS_PAGE == 1
    if (c == KEY_ENTER && _page == HomePage::SENSORS) {
      _task->toggleGPS();
      next_sensors_refresh=0;
      return true;
    }
#endif
#if UI_DISCOVER_SCREEN
    if (c == KEY_ENTER && _page == HomePage::DISCOVERY) {
      if (millis() > discovery_req_time + 5000) { // rate limiter
        sendDiscoverRequest();
      }
      return true;
    }
    if (c == KEY_SELECT && _page == HomePage::DISCOVERY) {
      _node_prefs->ui_nd_name = !_node_prefs->ui_nd_name;
      return true;
    }
#endif
#ifndef UI_NO_HIBERNATE
    if (c == KEY_ENTER && _page == HomePage::SHUTDOWN) {
      _shutdown_init = true;  // need to wait for button to be released
      return true;
    }
#endif
    return false;
  }
};

#ifndef UI_MSG_PREVIEW_SIZE
  #define UI_MSG_PREVIEW_SIZE 78
#endif

class MsgPreviewScreen : public UIScreen {
  UITask* _task;
  mesh::RTCClock* _rtc;

  struct MsgEntry {
    uint32_t timestamp;
    char origin[62];
    char msg[UI_MSG_PREVIEW_SIZE];
  };
  #define MAX_UNREAD_MSGS   32
  int num_unread;
  int head = MAX_UNREAD_MSGS - 1; // index of latest unread message
  MsgEntry unread[MAX_UNREAD_MSGS];

public:
  MsgPreviewScreen(UITask* task, mesh::RTCClock* rtc) : _task(task), _rtc(rtc) { num_unread = 0; }
  int getUnread() const { return num_unread; }
  void clearUnread() { num_unread = 0; }

  void addPreview(uint8_t path_count, const char* from_name, const char* msg) {
    head = (head + 1) % MAX_UNREAD_MSGS;
    if (num_unread < MAX_UNREAD_MSGS) num_unread++;

    auto p = &unread[head];
    p->timestamp = _rtc->getCurrentTime();
    if (path_count == 0xFF) {
      snprintf(p->origin, sizeof(p->origin), "(D) %s:", from_name);
    } else {
      snprintf(p->origin, sizeof(p->origin), "(%d) %s:", (uint32_t) path_count, from_name);
    }
    StrHelper::strncpy(p->msg, msg, sizeof(p->msg));
  }

  int render(DisplayDriver& display) override {
    if (watchSmall(display)) {
      auto q = &unread[head];
      display.setTextSize(1);
      char age[12], tmp[16];
      watchFormatAge(age, sizeof(age), (int)(_rtc->getCurrentTime() - q->timestamp));
      snprintf(tmp, sizeof(tmp), "%d|%s", num_unread, age);
      int aw = display.getTextWidth(tmp);
      char fo[sizeof(q->origin)];
      display.translateUTF8ToBlocks(fo, q->origin, sizeof(fo));
      display.setColor(UIColor::warning_txt);
      display.drawTextEllipsized(0, 0, display.width() - aw - 3, fo);
      display.setColor(UIColor::secondary_txt);
      display.drawTextRightAlign(display.width() - 1, 0, tmp);
      display.setColor(UIColor::primary_txt);
      watchMsgRows(display, q->msg, 1, 3);
      return 2500;
    }
    char tmp[16];
    display.setCursor(0, 0);
    display.setTextSize(1);
    display.setColor(UIColor::corp_blue);
    sprintf(tmp, "Unread: %d", num_unread);
    display.print(tmp);

    auto p = &unread[head];

    int secs = _rtc->getCurrentTime() - p->timestamp;
    if (secs < 60) {
      sprintf(tmp, "%ds", secs);
    } else if (secs < 60*60) {
      sprintf(tmp, "%dm", secs / 60);
    } else {
      sprintf(tmp, "%dh", secs / (60*60));
    }
    display.setCursor(display.width() - display.getTextWidth(tmp) - 2, 0);
    display.print(tmp);

    display.drawRect(0, 11, display.width(), 1);  // horiz line

    display.setCursor(0, 14);
    display.setColor(UIColor::secondary_txt);
    char filtered_origin[sizeof(p->origin)];
    display.translateUTF8ToBlocks(filtered_origin, p->origin, sizeof(filtered_origin));
    display.print(filtered_origin);

    display.setCursor(0, 25);
    display.setColor(UIColor::primary_txt);
    char filtered_msg[sizeof(p->msg)];
    display.translateUTF8ToBlocks(filtered_msg, p->msg, sizeof(filtered_msg));
    display.printWordWrap(filtered_msg, display.width());

    return display.isEink() ? 10000 : 1000; // 10 s for eink
  }

  bool handleInput(char c) override {
    if (c == KEY_NEXT || c == KEY_RIGHT) {
      head = (head + MAX_UNREAD_MSGS - 1) % MAX_UNREAD_MSGS;
      num_unread--;
      if (num_unread == 0) {
        _task->gotoHomeScreen();
      }
      return true;
    }
    if (c == KEY_ENTER) {
      num_unread = 0;  // clear unread queue
      _task->gotoHomeScreen();
      return true;
    }
    return false;
  }
};

bool UITask::showBLEPin() {
  if (_ble_pin == 0 || !isBluetoothEnabled() || hasConnection()) return false;
#if defined(BLE_PIN_CODE) && defined(NRF52_PLATFORM)
  if (ble_pairing_request_ms != 0 && (millis() - ble_pairing_request_ms) < 30000) return true;
#endif
  return watchBondCount() == 0;   // nothing bonded yet: show it so the first phone can pair
}

#ifdef WATCH_TRAIL
static void trailHaptic(uint8_t n) { ui_task.haptic(n); }
static void trailGpsOn() { if (!ui_task.getGPSState()) ui_task.toggleGPS(); }
#endif

void UITask::begin(DisplayDriver* display, SensorManager* sensors, NodePrefs* node_prefs, MultiSerialInterface* serial,
                   BaseChatMesh* mesh, uint32_t ble_pin, const char* ver, const char* build_date)
{
  _display = display;
  _sensors = sensors;
  _interfaceManager = serial;
  the_mesh = mesh;
  _ble_pin = ble_pin;

#if defined(PIN_USER_BTN)
  user_btn.begin();
#endif
#ifdef WATCH_B_BTN_PIN
  b_btn.begin();
#endif
#if defined(PIN_USER_BTN_ANA)
  analog_btn.begin();
#endif
#if defined(BACKLIGHT_BTN)
  backlight_btn.begin();
#endif

  _node_prefs = node_prefs;
  _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;
  _backlight_off = millis() + _node_prefs->ui_backlight_delay * 1000;

  if (_display != NULL) {
    _display->turnOn(_node_prefs->ui_max_partial);
  }

#ifdef PIN_BUZZER
  buzzer.begin();
  buzzer.quiet(_node_prefs->buzzer_quiet);
  buzzer.startup();
#endif

#ifdef PIN_VIBRATION
  vibration.begin();
#endif
#ifdef WATCH_MOTOR_PIN
  pinMode(WATCH_MOTOR_PIN, OUTPUT);
  digitalWrite(WATCH_MOTOR_PIN, LOW);
#endif

  ui_started_at = millis();
  _alert_expiry = 0;

#if ENV_INCLUDE_GPS == 1 && defined(NRF52_PLATFORM)
  // Stock firmware leaves GPS off until the phone app turns it on, so a watch that was never
  // told to would never look for a fix. Switch it on (duty-cycled) once, the first time this
  // firmware runs; after that the saved setting rules, so turning it off sticks.
  {
    static const char* GPS_INIT_MARK = "/watch_gps_init";
    if (!InternalFS.exists(GPS_INIT_MARK)) {
      if (!_node_prefs->getGpsPrefs()->isGpsEnabled()) {
        _node_prefs->getGpsPrefs()->setGpsEnabled(*_sensors, true);
        if (_node_prefs->getGpsPrefs()->getGpsPeriod() == 0) {
          _node_prefs->getGpsPrefs()->setGpsPeriod(*_sensors, WATCH_GPS_DEFAULT_PERIOD);
        }
        the_mesh->savePrefs();
      }
      Adafruit_LittleFS_Namespace::File f(InternalFS);
      if (f.open(GPS_INIT_MARK, Adafruit_LittleFS_Namespace::FILE_O_WRITE)) { f.write((uint8_t)1); f.close(); }
    }
  }
#endif
#ifdef WATCH_TRAIL
  trail::begin(trailHaptic, trailGpsOn);
#endif

  splash = new SplashScreen(this, ver, build_date);
  home = new HomeScreen(this, &rtc_clock, sensors, node_prefs);
  msg_preview = new MsgPreviewScreen(this, &rtc_clock);
  setCurrScreen(splash);
}

void UITask::showAlert(const char* text, int duration_millis) {
  strcpy(_alert, text);
  _alert_expiry = millis() + duration_millis;
}

void UITask::notify(UIEventType t) {
#if defined(PIN_BUZZER)
switch(t){
  case UIEventType::contactMessage:
    // gemini's pick
    buzzer.play("MsgRcv3:d=4,o=6,b=200:32e,32g,32b,16c7");
    break;
  case UIEventType::channelMessage:
    buzzer.play("kerplop:d=16,o=6,b=120:32g#,32c#");
    break;
  case UIEventType::ack:
    buzzer.play("ack:d=32,o=8,b=120:c");
    break;
  case UIEventType::roomMessage:
  case UIEventType::newContactMessage:
  case UIEventType::none:
  default:
    break;
}
#endif

#ifdef PIN_VIBRATION
  // Trigger vibration for all UI events except none
  if (t != UIEventType::none) {
    vibration.trigger();
  }
#endif
#ifdef WATCH_MOTOR_PIN
  if (t == UIEventType::contactMessage || t == UIEventType::roomMessage) buzz(2);
  else if (t == UIEventType::channelMessage) buzz(1);
#endif
}

void UITask::onMessageRecv(mesh::Packet *pkt, const ContactInfo &from, uint8_t txt_type, uint32_t sender_timestamp, const char* text) {
  // we only want to show text messages on display, not cli data
  if (!(txt_type == TXT_TYPE_PLAIN || txt_type == TXT_TYPE_SIGNED_PLAIN)) return;

  uint8_t path_count = pkt->isRouteFlood() ? pkt->getPathHashCount() : 0xFF;
  ((MsgPreviewScreen *) msg_preview)->addPreview(path_count, from.name, text);
  setCurrScreen(msg_preview);
  recordMessage(from.name, text, false);

  if (_display != NULL) {
    if (!_display->isOn()) {   // watch: always wake for a new message
      _display->turnOn(_node_prefs->ui_max_partial);
    }
    if (_display->isOn()) {
      _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;  // extend the auto-off timer
      _next_refresh = 100;  // trigger refresh
      if (_node_prefs->ui_backlight_on_msgs) {
        _backlight_off = millis() + _node_prefs->ui_backlight_delay * 1000;
      }
    }
  }

  notify(UIEventType::contactMessage);   // watch: buzz even when the phone is connected
}

void UITask::onChannelMessageRecv(mesh::Packet *pkt, ChannelDetails& channel_details, const char* text) {
  uint8_t path_count = pkt->isRouteFlood() ? pkt->getPathHashCount() : 0xFF;
  ((MsgPreviewScreen *) msg_preview)->addPreview(path_count, channel_details.name, text);
  setCurrScreen(msg_preview);
  recordMessage(channel_details.name, text, true);

  if (_display != NULL) {
    if (!_display->isOn()) {   // watch: always wake for a new message
      _display->turnOn(_node_prefs->ui_max_partial);
    }
    if (_display->isOn()) {
    _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;  // extend the auto-off timer
    _next_refresh = 100;  // trigger refresh
    }
  }

  notify(UIEventType::channelMessage);
}

void UITask::onQueueSizeChanged(int msgcount) {
  _msgcount = msgcount;
  if (msgcount == 0) {
    gotoHomeScreen();
  }
}

void UITask::onDiscoveredContact(ContactInfo &contact, bool is_new, uint8_t path_len, const uint8_t* path) {
  if (!hasConnection()) {
    notify(UIEventType::newContactMessage);
  }

  ((HomeScreen *) home)->addToRecents(contact);
  StrHelper::strncpy(_heard_name, contact.name, sizeof(_heard_name));
  _heard_snr = radio_driver.getLastSNR();
  _heard_rssi = radio_driver.getLastRSSI();
  _heard_ts = rtc_clock.getCurrentTime();
}

void UITask::recordMessage(const char* from, const char* text, bool channel) {
  snprintf(_last_msg_from, sizeof(_last_msg_from), channel ? "%s" : "DM %s", from);
  StrHelper::strncpy(_last_msg_text, text, sizeof(_last_msg_text));
  _last_msg_ts = rtc_clock.getCurrentTime();
}

int UITask::getUnreadCount() const {
  return msg_preview ? ((MsgPreviewScreen *) msg_preview)->getUnread() : 0;
}

void UITask::clearUnread() {
  if (msg_preview) ((MsgPreviewScreen *) msg_preview)->clearUnread();
  if (curr == msg_preview) gotoHomeScreen();
  _next_refresh = 0;
}

void UITask::motorLoop() {
#ifdef WATCH_MOTOR_PIN
  if (_motor_steps == 0) return;
  if ((long)(millis() - _motor_next) < 0) return;
  _motor_steps--;
  bool on = (_motor_steps % 2) == 1;   // odd remaining step = on phase
  digitalWrite(WATCH_MOTOR_PIN, on ? HIGH : LOW);
  _motor_next = millis() + (on ? WATCH_MOTOR_ON_MS : WATCH_MOTOR_OFF_MS);
#endif
}

void UITask::buzz(uint8_t pulses) {
#ifdef WATCH_MOTOR_PIN
  if (_node_prefs != NULL && _node_prefs->buzzer_quiet) return;   // quiet mode
  _motor_steps = pulses * 2;
  _motor_next = millis();
  motorLoop();
#endif
}

void UITask::haptic(uint8_t pulses) {   // backtrack cues: separate on/off setting, ignores message quiet mode
#ifdef WATCH_MOTOR_PIN
  _motor_steps = pulses * 2;
  _motor_next = millis();
  motorLoop();
#endif
}

void UITask::onControlDataRecv(const mesh::Packet* packet) {
#if UI_DISCOVER_SCREEN
  if (packet->payload_len >= 14 && (packet->payload[0] & 0xF0) == CTL_TYPE_NODE_DISCOVER_RESP) {
    ((HomeScreen *) home)->handleDiscoverResponse(packet);
  }
#endif
}

void UITask::userLedHandler() {
#ifdef PIN_STATUS_LED
  int cur_time = millis();
  if (cur_time > next_led_change) {
    if (led_state == 0) {
      led_state = 1;
      if (_msgcount > 0) {
        last_led_increment = LED_ON_MSG_MILLIS;
      } else {
        last_led_increment = LED_ON_MILLIS;
      }
      next_led_change = cur_time + last_led_increment;
    } else {
      led_state = 0;
      next_led_change = cur_time + LED_CYCLE_MILLIS - last_led_increment;
    }
    digitalWrite(PIN_STATUS_LED, led_state == LED_STATE_ON);
  }
#endif
}

void UITask::setCurrScreen(UIScreen* c) {
  curr = c;
  _next_refresh = 100;
}

/*
  hardware-agnostic pre-shutdown activity should be done here
*/
void UITask::shutdown(bool restart){
#ifdef WATCH_GPSLOG
  gpsLogFlush();
#endif
  trail::flush();

  #ifdef PIN_BUZZER
  /* note: we have a choice here -
     we can do a blocking buzzer.loop() with non-deterministic consequences
     or we can set a flag and delay the shutdown for a couple of seconds
     while a non-blocking buzzer.loop() plays out in UITask::loop()
  */
  buzzer.shutdown();
  uint32_t buzzer_timer = millis(); // fail-safe shutdown
  while (buzzer.isPlaying() && (millis() - 2500) < buzzer_timer)
    buzzer.loop();

  #endif // PIN_BUZZER

  if (restart) {
    _board->reboot();
  } else {
    if (_display->isEink()) {
      _display->turnOff(true);
    }
    // Power off board including radio, display, GPS and components
    _board->powerOff();
  }
}

bool UITask::isButtonPressed() const {
#ifdef PIN_USER_BTN
  return user_btn.isPressed();
#else
  return false;
#endif
}

void UITask::loop() {
  char c = 0;
#ifdef WATCH_DIAG_NO_OLED
  if (_display != NULL && _display->isOn()) _display->turnOff(true);   // diagnostic: OLED always off
#endif
#ifdef TIMPULSE_BOOTLOG
  {  // diagnostic build only: USB log for the first 5 minutes (would disturb the USB companion protocol)
    static unsigned long next_log = 0; static int last_lvl = -1; static uint32_t edges = 0;
    int lvl = digitalRead(PIN_USER_BTN);
    if (last_lvl >= 0 && lvl != last_lvl) edges++;
    last_lvl = lvl;
#ifdef GPS_RAW_ECHO
    const unsigned long log_window = 1800000UL;   // raw-GPS build: 30 min
    static unsigned long next_ubx = 20000;
    if (millis() < log_window && millis() >= next_ubx) {   // poll UBX-MON-VER and UBX-MON-RF
      next_ubx = millis() + 30000;
      static const uint8_t mon_ver[] = { 0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34 };
      static const uint8_t mon_rf[]  = { 0xB5, 0x62, 0x0A, 0x38, 0x00, 0x00, 0x42, 0xD0 };
      Serial1.write(mon_ver, sizeof(mon_ver));
      Serial1.write(mon_rf, sizeof(mon_rf));
    }
#else
    const unsigned long log_window = 300000UL;
#endif
    if (millis() < log_window && millis() >= next_log) {
      next_log = millis() + 3000;
      Serial.printf("[tip] up=%lus on=%d touch=%d edges=%lu batt=%umV usb=%d chg=%d pg=%d id=%02X r2=%02X r3=%02X r4=%02X rC=%02X hv=%d ble=%d msgs=%d\r\n",
        (unsigned long)(millis() / 1000), _display ? (int)_display->isOn() : -1, lvl,
        (unsigned long)edges, (unsigned)getBattMilliVolts(), (int)board.isExternalPowered(),
        (int)board.getChargeState(), (int)board.isChargerInputGood(), (unsigned)board.getChargerId(), (unsigned)board.getChargerReg(0), (unsigned)board.getChargerReg(1), (unsigned)board.getChargerReg(2), (unsigned)board.getChargerReg(3), (int)board.isHighVoltageMode(), (int)hasConnection(), getUnreadCount());
#ifdef WATCH_HAS_ICM20948
      Serial.printf("[imu] present=%d events=%lu still=%lus gpsleep=%d\r\n", (int)board.imuPresent(),
        (unsigned long)board.imuEvents(), (unsigned long)((millis() - _still_since) / 1000UL),
        (sensors.getLocationProvider() && sensors.getLocationProvider()->isMotionSleeping()) ? 1 : 0);
#endif
#if ENV_INCLUDE_GPS == 1
      { char dg[160]; dg[0] = 0; LocationProvider* l = sensors.getLocationProvider();
        if (l) l->formatDiagnostics(dg, sizeof(dg));
        LocationProvider::SkyView sv; if (l) l->getSkyView(sv);
        Serial.printf("[gps] on=%d view=%u used=%u best=%u ge30=%u trk=%u %s\r\n", getGPSState() ? 1 : 0,
          (unsigned)sv.inView, (unsigned)sv.used, (unsigned)sv.bestSnr, (unsigned)sv.strong, (unsigned)sv.tracked, dg); }
#endif
    }
  }
#endif
#if UI_HAS_JOYSTICK
  int ev = user_btn.check();
  if (_locked) ev = handleLocked(ev, KEY_ENTER);
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_ENTER);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_ENTER);  // REVISIT: could be mapped to different key code
  }
  ev = joystick_left.check();
  if (_locked) ev = handleLocked(ev, KEY_LEFT);
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_LEFT);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_LEFT);
  }
  ev = joystick_right.check();
  if (_locked) ev = handleLocked(ev, KEY_RIGHT);
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_RIGHT);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_RIGHT);
  }
  ev = back_btn.check();
  if (_locked && ev != BUTTON_EVENT_NONE
      && ev != BUTTON_EVENT_TRIPLE_CLICK) {   // buzzer toggle still works while locked
    checkDisplayOn(0);
    if (ev == BUTTON_EVENT_DOUBLE_CLICK) {   // unlock needs a joystick press within 3 sec
      _unlock_until = millis() + 3000;
      showAlert("Now press joystick", 3000);
    } else {
      showAlert("Locked: Menu x2", 1200);
    }
  } else if (ev == BUTTON_EVENT_DOUBLE_CLICK) {
    lockButtons(true);
  } else if (ev == BUTTON_EVENT_TRIPLE_CLICK) {
    c = handleTripleClick(KEY_SELECT);
  }
#elif defined(PIN_USER_BTN)
  int ev = user_btn.check();
#ifdef WATCH_B_BTN_PIN
  {  // back "B" contact (P0.24, LilyGo's nRF52840_BOOT): active LOW, acts like the touch key
    int bev = b_btn.check();
    if (ev == BUTTON_EVENT_NONE) ev = bev;
  }
#endif
  #ifdef UI_HAS_NAV_INPUT
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_ENTER);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    display.turnOff(true);
  } else if (ev == BUTTON_EVENT_DOUBLE_CLICK) {
    c = handleDoubleClick(KEY_SELECT);
  } else if (ev == BUTTON_EVENT_TRIPLE_CLICK) {
    c = handleTripleClick(KEY_SELECT);
  }
  #else
  if (ev == BUTTON_EVENT_CLICK) {
    c = checkDisplayOn(KEY_NEXT);
  } else if (ev == BUTTON_EVENT_LONG_PRESS) {
    c = handleLongPress(KEY_ENTER);
  } else if (ev == BUTTON_EVENT_DOUBLE_CLICK) {
    c = handleDoubleClick(KEY_PREV);
  } else if (ev == BUTTON_EVENT_TRIPLE_CLICK) {
    c = handleTripleClick(KEY_SELECT);
  }
  #endif  
#endif
#if defined(UI_HAS_ROTARY_INPUT)
  RotaryInputEvent rotaryEv = rotary_input.poll();
  if (c == 0 && _display != NULL) {
    if (rotaryEv == RotaryInputEvent::Next) {
      c = checkDisplayOn(KEY_NEXT);
    } else if (rotaryEv == RotaryInputEvent::Prev) {
      c = checkDisplayOn(KEY_PREV);
    }
  }
#endif
#if defined(PIN_USER_BTN_ANA)
  if (abs(millis() - _analogue_pin_read_millis) > 10) {
    int ev = analog_btn.check();
    if (ev == BUTTON_EVENT_CLICK) {
      c = checkDisplayOn(KEY_NEXT);
    } else if (ev == BUTTON_EVENT_LONG_PRESS) {
      c = handleLongPress(KEY_ENTER);
    } else if (ev == BUTTON_EVENT_DOUBLE_CLICK) {
      c = handleDoubleClick(KEY_PREV);
    } else if (ev == BUTTON_EVENT_TRIPLE_CLICK) {
      c = handleTripleClick(KEY_SELECT);
    }
    _analogue_pin_read_millis = millis();
  }
#endif
#if defined(DISP_BACKLIGHT) || defined(EXP_PIN_BACKLIGHT)
#if defined(BACKLIGHT_BTN)
  if (millis() > next_backlight_btn_check) {
    if (backlight_btn.isPressed()) {
      if (!_display->isOn()) {
        _display->turnOn(_node_prefs->ui_max_partial);
        _next_refresh = 0;
      }
      _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;   // extend auto-off timer
      _backlight_off = millis() + _node_prefs->ui_backlight_delay * 1000; // extend auto_off for backlight
    }
    next_backlight_btn_check = millis() + 100;
  }
  int bev = backlight_btn.check();
  if (bev == BUTTON_EVENT_DOUBLE_CLICK) {
    _display->forceFullRefresh();
  } else if (bev == BUTTON_EVENT_TRIPLE_CLICK) {
    _display->turnOff(true);
    _backlight_off = 0;
  }
#endif

  bool backlight_state;
  if (_node_prefs->ui_backlight_delay == -1) {
    backlight_state = true;
  } else if (_node_prefs->ui_backlight_delay < -1) {
    backlight_state = false;
  } else if (_node_prefs->ui_backlight_delay == 0) {
    backlight_state = false;
    #ifdef BACKLIGHT_BTN
      backlight_state = backlight_btn.isPressed();
    #endif
  } else {
    backlight_state = (millis() < _backlight_off);
  }

#if defined(DISP_BACKLIGHT)
  digitalWrite(DISP_BACKLIGHT, backlight_state);
#elif defined(EXP_PIN_BACKLIGHT)
  expander.digitalWrite(EXP_PIN_BACKLIGHT, backlight_state);
#endif
#endif

  if (c != 0 && curr) {
    curr->handleInput(c);
    _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;   // extend auto-off timer
    _next_refresh = 100;  // trigger refresh
  }

  userLedHandler();

#ifdef PIN_BUZZER
  if (buzzer.isQuiet() != (bool)_node_prefs->buzzer_quiet) buzzer.quiet(_node_prefs->buzzer_quiet);
  if (buzzer.isPlaying())  buzzer.loop();
#endif

  if (curr) curr->poll();
  motorLoop();

#if defined(BLE_PIN_CODE) && defined(NRF52_PLATFORM)
  // pairing in progress: wake the screen and show the PIN full-size
  bool pairing = ble_pairing_request_ms != 0 && !hasConnection()
                 && (millis() - ble_pairing_request_ms) < 30000;
  if (ble_pairing_request_ms != 0 && !pairing) ble_pairing_request_ms = 0;
  if (pairing && _display != NULL) {
    if (!_display->isOn()) _display->turnOn(_node_prefs->ui_max_partial);
    _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;
    if (!_pairing_shown || millis() >= _next_refresh) {
      char pin[12];
      snprintf(pin, sizeof(pin), "%06lu", (unsigned long)_ble_pin);
      _display->startFrame();
      _display->setTextSize(1);
      _display->setColor(UIColor::primary_txt);
      if (watchSmall(*_display)) {
        // PIN as two 3-digit rows at size 2 (36 px wide each), labels to the right
        char a[4] = { pin[0], pin[1], pin[2], 0 }, b[4] = { pin[3], pin[4], pin[5], 0 };
        _display->setColor(UIColor::warning_txt);
        _display->setTextSize(2);
        _display->setCursor(2, 0);  _display->print(a);
        _display->setCursor(2, 16); _display->print(b);
        _display->setTextSize(1);
        _display->setColor(UIColor::primary_txt);
        _display->setCursor(42, 4);  _display->print("PIN");
        _display->setCursor(42, 20); _display->print("pair");
      } else {
      _display->drawTextCentered(_display->width() / 2, 4, "Bluetooth pairing");
      _display->drawTextCentered(_display->width() / 2, 16, "enter PIN on phone:");
      _display->setTextSize(2);
      _display->setColor(UIColor::warning_txt);
      _display->drawTextCentered(_display->width() / 2, 34, pin);
      }
      _display->endFrame();
      _pairing_shown = true;
      _next_refresh = millis() + 1000;
    }
    return;
  } else if (_pairing_shown) {
    _pairing_shown = false;
    _next_refresh = 0;
  }
#endif

  if (_display != NULL && _display->isOn()) {
    if (millis() >= _next_refresh && curr) {
      _display->startFrame();
      int delay_millis = curr->render(*_display);
      if (millis() < _alert_expiry) {  // render alert popup
        _display->setTextSize(1);
        bool small = watchSmall(*_display);
        int y = small ? 9 : _display->height() / 3;
        int p = small ? 0 : _display->height() / 32;
        int bh = small ? 14 : y;
        _display->setColor(UIColor::popup_bkg);
        _display->fillRect(p, y, _display->width() - p*2, bh);
        _display->setColor(UIColor::popup_txt);  // draw box border
        _display->drawRect(p, y, _display->width() - p*2, bh);
        _display->drawTextCentered(_display->width() / 2, small ? y + 3 : y + p*3, _alert);
        _next_refresh = _alert_expiry;   // will need refresh when alert is dismissed
      } else {
        _next_refresh = millis() + delay_millis;
      }
      _display->endFrame();
    }
    if (_node_prefs->ui_auto_off_delay > 0) {
#ifdef KEEP_DISPLAY_ON_USB
      // Opt-in: refresh the auto-off deadline while externally powered, so the
      // timer counts from the moment external power is removed. Off by default
      // because OLED panels burn in quickly; only enable for LCD targets or
      // where the display is replaceable.
      if (board.isExternalPowered()) {
        _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;
      }
#endif
      if (millis() > _auto_off) {
        if (_node_prefs->ui_auto_off_blank &&
              !(_node_prefs->ui_auto_off_keep_msgs 
                          && curr == msg_preview)) { 
            // don't blank if messages are waiting
            _display->turnOff(true);
        } else {
          _display->turnOff();
        }
      }
    }
  }

#ifdef PIN_VIBRATION
  vibration.loop();
#endif
#ifdef WATCH_HAS_ICM20948
  motionLoop();
#endif
#if ENV_INCLUDE_GPS == 1
  {  // nRF DC/DC converters off while the GPS receiver listens (they blind the GPS), back on when it is off
    LocationProvider* gl = sensors.getLocationProvider();
    if (gl != NULL) board.gpsQuiet(gl->isActive());
  }
#endif
#ifdef WATCH_TRAIL
  {
    LocationProvider* l = sensors.getLocationProvider();
    const bool back = trail::backtrack();
    if (l != NULL) l->setHoldOn(getGPSState() && (trail::recording() || back));   // continuous fixes
    trail::loop(l, back, _trail_compass || (back && _trail_page));
  }
#endif
#ifdef WATCH_GPSLOG
  {  // GPS stats log: one compact record every 30 s while the GPS setting is on (ring in QSPI flash)
    static unsigned long next_rec = 30000;
    if ((long)(millis() - next_rec) >= 0) {
      next_rec = millis() + 30000;
      LocationProvider* l = sensors.getLocationProvider();
      if (l != NULL && getGPSState()) {
        GpsLogRec r; memset(&r, 0, sizeof(r));
        LocationProvider::SkyView sv; l->getSkyView(sv);
        const bool valid = l->isValid();
        r.up_s = millis() / 1000UL;
        r.epoch = rtc_clock.getCurrentTime();
        r.batt_mv = getBattMilliVolts();
        r.in_view = sv.inView; r.used = sv.used; r.best_snr = sv.bestSnr; r.strong = sv.strong; r.tracked = sv.tracked;
        r.fix_type = !valid ? 0 : (sv.fixMode >= 2 ? sv.fixMode : 1);
        if (valid) { r.lat = l->getLatitude(); r.lon = l->getLongitude(); }
        else { const LocationProvider::LastFix lf = l->getLastFix(); if (lf.valid) { r.lat = lf.latitude; r.lon = lf.longitude; r.flags |= 0x40; } }
        r.flags |= 0x01;
        if (l->isActive()) r.flags |= 0x02;
        if (l->isMotionSleeping()) r.flags |= 0x04;
        if (valid) r.flags |= 0x08;
        if (_display != NULL && _display->isOn()) r.flags |= 0x10;
#ifdef WATCH_HAS_ICM20948
        if (board.imuPresent()) r.flags |= 0x20;
        r.imu_events = (uint16_t)board.imuEvents();
#endif
        if (board.isExternalPowered()) r.flags |= 0x80;
        static bool first_rec = true;   // first record after boot: reset cause in the high nibble of fix
        if (first_rec) { first_rec = false; r.fix_type |= (uint8_t)(board.resetCode() << 4); }
        gpsLogAdd(r);
      }
    }
  }
#endif
#ifdef WATCH_HAS_SGM41562
  board.chargerService();   // keeps charging enabled and the charger watchdog off (rate-limited)
#endif

#ifdef AUTO_SHUTDOWN_MILLIVOLTS
  if (millis() > next_batt_chck) {
    uint16_t milliVolts = getBattMilliVolts();
    if (milliVolts > 0 && milliVolts < AUTO_SHUTDOWN_MILLIVOLTS) {
      if(!board.isExternalPowered()) {
        if (_display != NULL) {
          _display->startFrame();
          _display->setTextSize(watchSmall(*_display) ? 1 : 2);
          _display->setColor(UIColor::warning_txt);
          _display->drawTextCentered(_display->width() / 2, watchSmall(*_display) ? 6 : 20, "Low battery");
          _display->drawTextCentered(_display->width() / 2, watchSmall(*_display) ? 18 : 40, "Shutdown");
          _display->endFrame();
          if (_display->isEink() == false) { delay(3000); }
        }
        shutdown();
      }
    }
    next_batt_chck = millis() + 8000;
  }
#endif
}

char UITask::checkDisplayOn(char c) {
  if (_display != NULL) {
    if (!_display->isOn()) {
      _display->turnOn(_node_prefs->ui_max_partial);   // turn display on and consume event
      c = 0;
    }
    _auto_off = millis() + _node_prefs->ui_auto_off_delay * 1000;   // extend auto-off timer
    if (_node_prefs->ui_backlight_on_keys) {
      _backlight_off = millis() + _node_prefs->ui_backlight_delay * 1000;
    }
    _next_refresh = 0;  // trigger refresh
  }
  return c;
}

char UITask::handleLongPress(char c) {
  if (millis() - ui_started_at < 8000) {   // long press in first 8 seconds since startup -> CLI/rescue
    the_mesh->enterCLIRescue();
    c = 0;   // consume event
  }
  return c;
}

char UITask::handleDoubleClick(char c) {
  MESH_DEBUG_PRINTLN("UITask: double-click triggered");
  checkDisplayOn(c);
  return c;
}

char UITask::handleTripleClick(char c) {
  MESH_DEBUG_PRINTLN("UITask: triple click triggered");
  checkDisplayOn(c);
  toggleBuzzer();
  c = 0;
  return c;
}

#if UI_HAS_JOYSTICK
// buttons locked: ignore the joystick, except a press just after Menu double-click (unlock)
int UITask::handleLocked(int ev, char key) {
  if (ev == BUTTON_EVENT_NONE) return ev;
  if (ev == BUTTON_EVENT_LONG_PRESS && millis() - ui_started_at < 8000) return ev;  // keep CLI/rescue

  if (_display != NULL && _display->isOn()) {   // if screen is off, leave it off
    if (key == KEY_ENTER && ev == BUTTON_EVENT_CLICK && millis() < _unlock_until) {
      lockButtons(false);
    } else {
      checkDisplayOn(0);
      showAlert("Locked: Menu x2", 1200);
    }
  }
  return BUTTON_EVENT_NONE;
}

void UITask::lockButtons(bool lock) {
  _locked = lock;
  _unlock_until = 0;
  checkDisplayOn(0);
  showAlert(lock ? "Keys locked" : "Unlocked", 800);
}
#endif

#ifdef WATCH_HAS_ICM20948
void UITask::motionLoop() {
  const unsigned long now = millis();
#if ENV_INCLUDE_GPS == 1
  if (_sensors != NULL && _sensors->getLocationProvider() != NULL) {
    board.gpsQuiet(_sensors->getLocationProvider()->isActive());   // DC/DC off while the GPS listens
  }
#endif
  const bool moved = board.imuPoll();
  if (!board.imuPresent()) return;   // no IMU (other board revision): no motion features

  // remember when the screen went dark, so a motion shortly after the auto-off does not re-wake it
  const bool on = _display != NULL && _display->isOn();
  if (_screen_was_on && !on) _screen_off_at = now;
  _screen_was_on = on;

  LocationProvider* loc =
#if ENV_INCLUDE_GPS == 1
    _sensors != NULL ? _sensors->getLocationProvider() : NULL;
#else
    NULL;
#endif

  if (moved) {
    _still_since = now;
    if (loc != NULL && loc->isMotionSleeping()) {   // moving again: GPS back on (new acquisition)
      loc->setMotionSleep(false);
      _next_refresh = 0;
    }
    if (_display != NULL && !on && (unsigned long)(now - _screen_off_at) >= WATCH_MOTION_WAKE_HOLDOFF_MS) {
      checkDisplayOn(0);   // same wake as the touch key: screen on, auto-off timer restarted
    }
    return;
  }

  // GPS sleep: conservative. Only after >= 10 min of uptime, >= 5 min of stillness, a first fix
  // already obtained (so ephemeris is in), and not in the middle of an acquisition that has
  // no valid fix yet.
#ifdef WATCH_DIAG_GPS_STAY
  loc = NULL;   // diagnostic: never GPS-sleep
#endif
  if (loc != NULL && !loc->isMotionSleeping() && now >= WATCH_GPS_SLEEP_BOOT_GRACE_MS &&
      (unsigned long)(now - _still_since) >= WATCH_GPS_STILL_SLEEP_MS &&
      getGPSState() && loc->hasValidFix() && (!loc->isActive() || loc->isValid())) {
    loc->setMotionSleep(true);
    _next_refresh = 0;
  }
}
#endif

bool UITask::getGPSState() {
  if (_sensors != NULL) {
    int num = _sensors->getNumSettings();
    for (int i = 0; i < num; i++) {
      if (strcmp(_sensors->getSettingName(i), "gps") == 0) {
        return !strcmp(_sensors->getSettingValue(i), "1");
      }
    }
  }
  return false;
}

void UITask::toggleGPS() {
    if (_sensors != NULL) {
    // toggle GPS on/off
    int num = _sensors->getNumSettings();
    for (int i = 0; i < num; i++) {
      if (strcmp(_sensors->getSettingName(i), "gps") == 0) {
        if (strcmp(_sensors->getSettingValue(i), "1") == 0) {
          _node_prefs->getGpsPrefs()->setGpsEnabled(*_sensors, false);
          notify(UIEventType::ack);
        } else {
          _node_prefs->getGpsPrefs()->setGpsEnabled(*_sensors, true);
          // watch: power-manage the GPS (periodic fixes) unless a period is already set
          if (_node_prefs->getGpsPrefs()->getGpsPeriod() == 0) {
            _node_prefs->getGpsPrefs()->setGpsPeriod(*_sensors, WATCH_GPS_DEFAULT_PERIOD);
          }
          notify(UIEventType::ack);
        }
        the_mesh->savePrefs();
        showAlert(_node_prefs->getGpsPrefs()->isGpsEnabled() ? "GPS on" : "GPS off", 800);
        _next_refresh = 0;
        break;
      }
    }
  }
}

void UITask::triggerGPS() {
  LocationProvider* location = _sensors != NULL ? _sensors->getLocationProvider() : NULL;
  if (location != NULL && !(location->hasHardwareEnableState() && !location->isHardwareEnabled())
      && location->startOnce()) {
    notify(UIEventType::ack);
  }
  _next_refresh = 0;
}

void UITask::toggleBuzzer() {
    // Toggle buzzer quiet mode
  #ifdef PIN_BUZZER
    if (buzzer.isQuiet()) {
      buzzer.quiet(false);
      notify(UIEventType::ack);
    } else {
      buzzer.quiet(true);
    }
    _node_prefs->buzzer_quiet = buzzer.isQuiet();
    the_mesh->savePrefs();
    showAlert(buzzer.isQuiet() ? "Buzz off" : "Buzz on", 800);
    _next_refresh = 0;  // trigger refresh
  #elif defined(WATCH_MOTOR_PIN)
    _node_prefs->buzzer_quiet = !_node_prefs->buzzer_quiet;
    the_mesh->savePrefs();
    showAlert(_node_prefs->buzzer_quiet ? "Vib off" : "Vib on", 1000);
    if (!_node_prefs->buzzer_quiet) buzz(1);
    _next_refresh = 0;
  #endif
}
