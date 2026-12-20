// ScopeOLED.h - the SSD1306 as the SCOPE wires it and nothing more: 128x64 on
// SPI (hardware SPI on v2.5, bit-banged on v2), rotation 0 or 2.
//
// Replaces Adafruit_SSD1306; text, lines and shapes still come from
// Adafruit_GFX, so the drawing code is unchanged. The init and refresh bytes
// are the ones Adafruit_SSD1306 2.5.x sends to a 128x64 panel with
// SSD1306_SWITCHCAPVCC. That library also carries I2C code (never used here,
// it pulled the Wire library into the LGT8F build) and general-purpose
// drawing code; leaving it out frees the flash the spectrum mode needs.
//
// Both wirings sit on PORTB (Nano D8..D13 = PB0..PB5, the LGT8F boards too):
//   v2   soft SPI: MOSI D9 PB1, CLK D10 PB2, DC D11 PB3, CS D12 PB4, RST D13 PB5
//   v2.5 HW SPI:   RST D8 PB0, DC D9 PB1, CS D10 PB2, MOSI D11 PB3, SCK D13 PB5
#pragma once
#include <Adafruit_GFX.h>
#include <SPI.h>

#define WHITE 1
#define BLACK 0

class ScopeOLED : public Adafruit_GFX {
 public:
  explicit ScopeOLED(bool hwSpi) : Adafruit_GFX(128, 64), hw(hwSpi) {}
  bool begin();
  void display();
  uint8_t *getBuffer() { return buf; }
  void clearDisplay() { memset(buf, 0, 1024); }
  void drawPixel(int16_t x, int16_t y, uint16_t color) override;
  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) override;

 private:
  uint8_t *buf = nullptr;
  bool hw;
  uint8_t dcBit() const { return hw ? _BV(1) : _BV(3); }
  uint8_t csBit() const { return hw ? _BV(2) : _BV(4); }
  void out(uint8_t b);
  void commands(const uint8_t *list, uint8_t n);   // selects, sends, leaves selected
  void deselect();
};

// Adafruit_SSD1306::begin() for 128x64, SWITCHCAPVCC
static const uint8_t oledInitCmds[] PROGMEM = {
  0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00, 0xA1,
  0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E, 0xAF
};
// Adafruit_SSD1306::display(): pages 0.., columns 0..127
static const uint8_t oledHomeCmds[] PROGMEM = { 0x22, 0x00, 0xFF, 0x21, 0x00, 0x7F };

void ScopeOLED::out(uint8_t b) {
  if (hw) { SPI.transfer(b); return; }
  for (uint8_t bit = 0x80; bit; bit >>= 1) {     // mode 0, MSB first
    if (b & bit) PORTB |= _BV(1); else PORTB &= ~_BV(1);
    PORTB |= _BV(2);
    __asm__ __volatile__("nop");                   // >= 20 ns high at 32 MHz
    PORTB &= ~_BV(2);
  }
}

void ScopeOLED::commands(const uint8_t *list, uint8_t n) {
  if (hw) SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
  PORTB &= ~(csBit() | dcBit());                   // select, command mode
  while (n--) out(pgm_read_byte(list++));
}

void ScopeOLED::deselect() {
  PORTB |= csBit();
  if (hw) SPI.endTransaction();
}

bool ScopeOLED::begin() {
  if (!buf && !(buf = (uint8_t *)malloc(1024))) return false;
  clearDisplay();
  uint8_t rst = hw ? _BV(0) : _BV(5);
  DDRB |= rst | dcBit() | csBit() | (hw ? 0 : _BV(1) | _BV(2));
  PORTB |= csBit();                                // deselected
  if (hw) SPI.begin(); else PORTB &= ~_BV(2);      // soft SPI clock idles low
  PORTB |= rst;  delay(1);                         // reset pulse as Adafruit does it
  PORTB &= ~rst; delay(10);
  PORTB |= rst;
  commands(oledInitCmds, sizeof(oledInitCmds));
  deselect();
  return true;
}

void ScopeOLED::display() {
  commands(oledHomeCmds, sizeof(oledHomeCmds));
  PORTB |= dcBit();                                // data mode
  const uint8_t *p = buf;
  uint16_t n = 1024;
  do out(*p++); while (--n);
  deselect();
}

void ScopeOLED::drawPixel(int16_t x, int16_t y, uint16_t color) {
  if ((uint16_t)x >= 128 || (uint16_t)y >= 64) return;
  if (rotation == 2) { x = 127 - x; y = 63 - y; }
  uint8_t *p = buf + x + (y >> 3) * 128, m = 1 << (y & 7);
  if (color) *p |= m; else *p &= ~m;
}

// Clipped column, a byte pointer and a bit mask walking down the pages:
// the spectrum bars and every fillRect() come through here
void ScopeOLED::drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
  if ((uint16_t)x >= 128) return;
  if (y < 0) { h += y; y = 0; }
  if (y + h > 64) h = 64 - y;
  if (h <= 0) return;
  if (rotation == 2) { x = 127 - x; y = 64 - y - h; }
  uint8_t *p = buf + x + (y >> 3) * 128, m = 1 << (y & 7);
  do {
    if (color) *p |= m; else *p &= ~m;
    if (!(m <<= 1)) { m = 1; p += 128; }
  } while (--h);
}
