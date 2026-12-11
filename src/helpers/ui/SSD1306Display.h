#pragma once

#include "DisplayDriver.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#define SSD1306_NO_SPLASH
#include <Adafruit_SSD1306.h>
#include <helpers/RefCountedDigitalPin.h>

#ifndef PIN_OLED_RESET
  #define PIN_OLED_RESET        21 // Reset pin # (or -1 if sharing Arduino reset pin)
#endif

#ifndef DISPLAY_ADDRESS
  #define DISPLAY_ADDRESS   0x3C
#endif

#if defined(PIN_OLED_CS) != defined(PIN_OLED_DC)
  #error "SPI OLED requires both PIN_OLED_CS and PIN_OLED_DC"
#endif

// Panels smaller than the 128x64 controller RAM (e.g. the 0.49" 64x32 window of the
// LilyGo T-Impulse Plus sits at column 32, row 32): define DISPLAY_WIN_W/H/X/Y and all
// drawing is clipped/translated to that window; width()/height() report the window size.
#ifndef DISPLAY_WIN_W
  #define DISPLAY_WIN_W 128
  #define DISPLAY_WIN_H 64
  #define DISPLAY_WIN_X 0
  #define DISPLAY_WIN_Y 0
#endif

class SSD1306Display : public DisplayDriver {
  Adafruit_SSD1306 display;
  bool _isOn;
  uint8_t _color;
  RefCountedDigitalPin* _peripher_power;

  bool i2c_probe(TwoWire& wire, uint8_t addr);
public:
  SSD1306Display(RefCountedDigitalPin* peripher_power=NULL) : DisplayDriver(DISPLAY_WIN_W, DISPLAY_WIN_H), 
#if defined(PIN_OLED_CS) && defined(PIN_OLED_DC)
      display(128, 64, &SPI, PIN_OLED_DC, PIN_OLED_RESET, PIN_OLED_CS),
#else
      display(128, 64, &Wire, PIN_OLED_RESET),
#endif
      _peripher_power(peripher_power)
  {
    _isOn = false; 
  }
  bool begin();

  bool isOn() override { return _isOn; }
  void turnOn() override;
  void turnOff() override;
  void clear() override;
  void startFrame(ColorVal bkg = UIColor::window_bkg) override;
  void setTextSize(int sz) override;
  void setColor(ColorVal c) override;
  void setCursor(int x, int y) override;
  void print(const char* str) override;
  void fillRect(int x, int y, int w, int h) override;
  void drawRect(int x, int y, int w, int h) override;
  void drawXbm(int x, int y, const uint8_t* bits, int w, int h) override;
  uint16_t getTextWidth(const char* str) override;
  void endFrame() override;
};
