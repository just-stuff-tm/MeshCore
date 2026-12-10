// T-Impulse Plus board-revision diagnostic (read-only: no radio, no BLE, no flash writes).
// Enables the 3V3 rail candidates, scans the OLED I2C bus on the V1 and V2 pin sets and
// prints the result on the USB CDC port every 3 s.
#include <Arduino.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define PN(port, pin) ((port) * 32 + (pin))
// V1: RT9080_EN P0.14, screen SDA P0.20 / SCL P0.15, touch P1.04
// V2: RT9080_EN P0.19, screen SDA P1.06 / SCL P1.04, touch P0.15
static const int V1_EN = PN(0,14), V1_SDA = PN(0,20), V1_SCL = PN(0,15);
static const int V2_EN = PN(0,19), V2_SDA = PN(1,6),  V2_SCL = PN(1,4);

// bit-banged, open-drain, bounded I2C probe (cannot hang, drives lines LOW only)
static int g_sda, g_scl;
static inline void sdaLow()  { pinMode(g_sda, OUTPUT); digitalWrite(g_sda, LOW); }
static inline void sdaRel()  { pinMode(g_sda, INPUT_PULLUP); }
static inline void sclLow()  { pinMode(g_scl, OUTPUT); digitalWrite(g_scl, LOW); }
static inline void sclRel()  { pinMode(g_scl, INPUT_PULLUP); }
#define BIT_US 10
static bool wrByte(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if (b & (1 << i)) sdaRel(); else sdaLow();
    delayMicroseconds(BIT_US); sclRel(); delayMicroseconds(BIT_US); sclLow();
  }
  sdaRel(); delayMicroseconds(BIT_US); sclRel(); delayMicroseconds(BIT_US);
  bool ack = digitalRead(g_sda) == LOW;
  sclLow(); return ack;
}
static int scanBus(int sda, int scl, uint8_t* found, int maxn) {
  g_sda = sda; g_scl = scl;
  int n = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    sdaRel(); sclRel(); delayMicroseconds(BIT_US);
    sdaLow(); delayMicroseconds(BIT_US); sclLow();          // START
    bool ack = wrByte((a << 1) | 0);
    sdaLow(); delayMicroseconds(BIT_US); sclRel(); delayMicroseconds(BIT_US); sdaRel(); // STOP
    if (ack && n < maxn) found[n++] = a;
  }
  pinMode(sda, INPUT); pinMode(scl, INPUT);
  return n;
}

static bool lines(const char* tag, int sda, int scl) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, INPUT_PULLUP);
  delay(5);
  Serial.printf("[%s] lines with pullups: SDA=%d SCL=%d\r\n", tag, digitalRead(sda), digitalRead(scl));
  bool idle = digitalRead(sda) && digitalRead(scl);
  pinMode(sda, INPUT);
  pinMode(scl, INPUT);
  return idle;
}

// bit-banged SX1262 ReadRegister(0x0740) = LoRa sync word MSB (reset default 0x14)
static int sxRead(int nss, int sck, int mosi, int miso, int busy, int rst) {
  pinMode(nss, OUTPUT); digitalWrite(nss, HIGH);
  pinMode(sck, OUTPUT); digitalWrite(sck, LOW);
  pinMode(mosi, OUTPUT); digitalWrite(mosi, LOW);
  pinMode(miso, INPUT);
  pinMode(busy, INPUT);
  pinMode(rst, OUTPUT); digitalWrite(rst, LOW); delay(5); digitalWrite(rst, HIGH); delay(20);
  uint32_t t = millis();
  while (digitalRead(busy) && millis() - t < 200) {}
  if (digitalRead(busy)) return -2;  // BUSY stuck high: no radio on these pins
  uint8_t tx[5] = {0x1D, 0x07, 0x40, 0x00, 0x00}, rx[5] = {0};
  digitalWrite(nss, LOW); delayMicroseconds(5);
  for (int i = 0; i < 5; i++) {
    for (int b = 7; b >= 0; b--) {
      digitalWrite(mosi, (tx[i] >> b) & 1); delayMicroseconds(2);
      digitalWrite(sck, HIGH); delayMicroseconds(2);
      rx[i] = (rx[i] << 1) | digitalRead(miso);
      digitalWrite(sck, LOW); delayMicroseconds(2);
    }
  }
  digitalWrite(nss, HIGH);
  pinMode(nss, INPUT); pinMode(sck, INPUT); pinMode(mosi, INPUT); pinMode(rst, INPUT);
  return rx[4];
}

static void scanBoth(const char* tag) {
  uint8_t f[16];
  delay(200);
  int n2 = scanBus(V2_SDA, V2_SCL, f, 16);
  Serial.printf("[%s] V2 screen bus (P1.06/P1.04): %d dev", tag, n2);
  for (int i = 0; i < n2; i++) Serial.printf(" 0x%02X", f[i]);
  int n1 = scanBus(V1_SDA, V1_SCL, f, 16);
  Serial.printf(" | V1 screen bus (P0.20/P0.15): %d dev", n1);
  for (int i = 0; i < n1; i++) Serial.printf(" 0x%02X", f[i]);
  Serial.println();
}

static void report() {
  Serial.println("---- timpulse_diag v3 ----");
  pinMode(V1_EN, INPUT); pinMode(V2_EN, INPUT); delay(600);
  scanBoth("both rail pins floating");
  pinMode(V1_EN, OUTPUT); digitalWrite(V1_EN, HIGH); delay(200);
  scanBoth("only P0.14 high (V1 rail)");
  pinMode(V1_EN, OUTPUT); digitalWrite(V1_EN, LOW); delay(600);
  pinMode(V1_EN, INPUT);
  pinMode(V2_EN, OUTPUT); digitalWrite(V2_EN, HIGH); delay(200);
  scanBoth("only P0.19 high (V2 rail)");
  pinMode(V1_EN, OUTPUT); digitalWrite(V1_EN, HIGH); delay(200);
  scanBoth("both high");
  Serial.flush();
  // radio probe on the V1 pin map (the map stock MeshCore uses)
  int r1 = sxRead(PN(1,14), PN(0,3), PN(0,28), PN(0,30), PN(0,31), PN(0,2));
  Serial.printf("[radio V1 map NSS P1.14 SCK P0.03 RST P0.02 BUSY P0.31] sync-word reg = %d (0x14=20 expected)\r\n", r1);
  Serial.flush();
  Serial.printf("[touch candidates] P0.15=%d P1.04=%d\r\n", digitalRead(PN(0,15)), digitalRead(PN(1,4)));
  Serial.println("---- end ----");
  Serial.flush();
}

static Adafruit_SSD1306 oled(128, 64, &Wire, -1);

static void oledTest(uint32_t hz, const char* label) {
  Serial.printf("[oled %s] Wire pins P0.20/P0.15 clock %lu ...\r\n", label, (unsigned long)hz); Serial.flush();
  Wire.setPins(V1_SDA, V1_SCL);
  Wire.begin();
  Wire.setClock(hz);
  Wire.beginTransmission(0x3C);
  int err = Wire.endTransmission();
  Serial.printf("[oled %s] Wire probe 0x3C err=%d\r\n", label, err); Serial.flush();
  bool ok = oled.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, false);
  Serial.printf("[oled %s] Adafruit_SSD1306.begin()=%d\r\n", label, ok); Serial.flush();
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(2);
  oled.setCursor(0, 8); oled.print("DIAG OK");
  oled.setCursor(0, 32); oled.print(label);
  oled.display();
  Serial.printf("[oled %s] frame sent\r\n", label); Serial.flush();
}

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  delay(300);
  pinMode(V1_EN, OUTPUT); digitalWrite(V1_EN, HIGH); delay(150);
  oledTest(100000, "100kHz");
}

void loop() {
  static int n = 0;
  delay(6000);
  if (n++ == 0) { Wire.setClock(400000); oled.clearDisplay(); oled.setCursor(0, 8); oled.setTextSize(2); oled.print("400kHz OK"); oled.display(); Serial.println("[oled] 400k frame sent"); }
  (void)report;
}
