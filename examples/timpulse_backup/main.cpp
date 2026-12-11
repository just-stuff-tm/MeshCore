// T-Impulse Plus READ-ONLY flash backup tool. Never writes or erases anything.
// On 'D' from the host it streams: internal flash 0xD4000..0xF4000 (ExtraFS + InternalFS regions)
// and the whole 4 MB QSPI flash (MeshCore's LittleFS: identity, prefs, contacts, channels), each as
//   "BKP <name> <addr> <len>\n" + raw bytes + "\nBKP-END <name> crc32=<hex>\n"
// The QSPI is read with plain FASTREAD through nrfx_qspi (no chip configuration, no filesystem mount).
#include <Arduino.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>   // only so the library finder links the same core pieces as the diag env
#include <nrfx_qspi.h>
#include "variant.h"

static uint32_t crc_update(uint32_t crc, const uint8_t* p, size_t n) {
  crc = ~crc;
  while (n--) { crc ^= *p++; for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (-(int32_t)(crc & 1))); }
  return ~crc;
}

static void sendRaw(const uint8_t* p, size_t n) {
  while (n) {
    size_t w = Serial.write(p, n > 512 ? 512 : n);
    p += w; n -= w;
    if (w == 0) delay(1);
  }
}

static bool g_qspi_ok = false;
static bool qspiBegin() {
  nrfx_qspi_config_t c;
  memset(&c, 0, sizeof(c));
  c.pins.sck_pin = g_ADigitalPinMap[PIN_QSPI_SCK];
  c.pins.csn_pin = g_ADigitalPinMap[PIN_QSPI_CS];
  c.pins.io0_pin = g_ADigitalPinMap[PIN_QSPI_IO0];
  c.pins.io1_pin = g_ADigitalPinMap[PIN_QSPI_IO1];
  c.pins.io2_pin = g_ADigitalPinMap[PIN_QSPI_IO2];
  c.pins.io3_pin = g_ADigitalPinMap[PIN_QSPI_IO3];
  c.prot_if.readoc = NRF_QSPI_READOC_FASTREAD;
  c.prot_if.writeoc = NRF_QSPI_WRITEOC_PP;
  c.prot_if.addrmode = NRF_QSPI_ADDRMODE_24BIT;
  c.prot_if.dpmconfig = false;
  c.phy_if.sck_freq = NRF_QSPI_FREQ_32MDIV2;
  c.phy_if.spi_mode = NRF_QSPI_MODE_0;
  c.phy_if.dpmen = false;
  if (nrfx_qspi_init(&c, NULL, NULL) != NRFX_SUCCESS) return false;
  NRF_QSPI->TASKS_ACTIVATE = 1;
  uint32_t t = millis();
  while (!NRF_QSPI->EVENTS_READY && millis() - t < 1000) {}
  return true;
}

static void dumpInternal(uint32_t addr, uint32_t len) {
  Serial.printf("BKP internal %lu %lu\n", (unsigned long)addr, (unsigned long)len);
  uint32_t crc = 0;
  const uint8_t* p = (const uint8_t*)addr;
  for (uint32_t o = 0; o < len; o += 4096) { sendRaw(p + o, 4096); crc = crc_update(crc, p + o, 4096); }
  Serial.printf("\nBKP-END internal crc32=%08lx\n", (unsigned long)crc);
}

static uint8_t qbuf[4096] __attribute__((aligned(4)));
static void dumpQspi(uint32_t len) {
  Serial.printf("BKP qspi 0 %lu\n", (unsigned long)len);
  uint32_t crc = 0;
  for (uint32_t o = 0; o < len; o += sizeof(qbuf)) {
    if (nrfx_qspi_read(qbuf, sizeof(qbuf), o) != NRFX_SUCCESS) memset(qbuf, 0xEE, sizeof(qbuf));
    sendRaw(qbuf, sizeof(qbuf)); crc = crc_update(crc, qbuf, sizeof(qbuf));
  }
  Serial.printf("\nBKP-END qspi crc32=%08lx\n", (unsigned long)crc);
}

void setup() {
  Serial.begin(115200);
  pinMode(RT9080_EN, OUTPUT); digitalWrite(RT9080_EN, HIGH);   // 3V3 rail (flash power)
  delay(200);
  g_qspi_ok = qspiBegin();
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last > 2000) { last = millis(); Serial.printf("BKP-READY qspi=%d\n", (int)g_qspi_ok); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'D') {
      dumpInternal(0xD4000, 0x20000);          // 0xD4000..0xF4000
      if (g_qspi_ok) dumpQspi(0x400000);
      Serial.print("BKP-DONE\n");
    }
  }
}
