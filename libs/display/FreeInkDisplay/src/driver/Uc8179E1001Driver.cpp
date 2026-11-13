#include "Uc8179E1001Driver.h"

#include <BoardConfig.h>
#include <esp_heap_caps.h>

#include <cstring>

// reTerminal E1001 (GDEW075T7) driver after Seeed_GFX. See Uc8179E1001Driver.h.

namespace freeink {
namespace {

constexpr unsigned long BUSY_TIMEOUT_MS = 5000;
constexpr unsigned long REFRESH_TIMEOUT_MS = 30000;

// GxEPD2's balanced-charge partial waveform for this panel (GxEPD2_750_T7
// lut_2x_*_partial, T1 30 / T2 5 / T3 30 / T4 5 frames), one 6-byte group per LUT,
// zero-padded to 42 bytes when uploaded. KW (black -> white) is 0x5A, "more white":
// it drives old ink back to white, which Seeed's OTP partial left behind.
constexpr uint8_t T1 = 30, T2 = 5, T3 = 30, T4 = 5;
constexpr uint8_t PARTIAL_LUTS[6][6] = {
    {0x00, T1, T2, T3, T4, 1},  // 0x20 LUTC (VCOM)
    {0x00, T1, T2, T3, T4, 1},  // 0x21 LUTWW
    {0x5A, T1, T2, T3, T4, 1},  // 0x22 LUTKW
    {0x84, T1, T2, T3, T4, 1},  // 0x23 LUTWK
    {0x00, T1, T2, T3, T4, 1},  // 0x24 LUTKK
    {0x00, T1, T2, T3, T4, 1},  // 0x25 LUTBD (border)
};
constexpr uint8_t LUT_LENGTH = 42;

// The partial waveform is short: enough for text and highlights, too weak to erase
// a large solid image or to lay one down (the boot logo stayed under the menu; the
// sleep logo came out grey over the menu). So a fast refresh that changes more than
// this many pixels, either way, runs the full waveform instead, and so does every
// FULL_EVERY'th one, before ghosting builds up.
constexpr uint32_t MAX_PARTIAL_CHANGED_PIXELS = 800u * 480u / 25;  // 4% of the panel
constexpr uint8_t FULL_EVERY = 10;

uint32_t changedPixels(const uint8_t* oldPlane, const uint8_t* newPlane, const uint32_t size) {
  uint32_t count = 0;
  for (uint32_t i = 0; i < size; i++) {
    count += static_cast<uint32_t>(__builtin_popcount(static_cast<uint8_t>(oldPlane[i] ^ newPlane[i])));
  }
  return count;
}

}  // namespace

uint32_t Uc8179E1001Driver::spiHz() const {
  return BoardConfig::ACTIVE.displaySpiHz != 0 ? BoardConfig::ACTIVE.displaySpiHz : 10000000;
}

int8_t Uc8179E1001Driver::spiMiso() const { return BoardConfig::ACTIVE.sd.miso; }
int8_t Uc8179E1001Driver::coCs() const { return BoardConfig::ACTIVE.sd.cs; }

void Uc8179E1001Driver::waitBusy(EpdBus& bus, const unsigned long timeoutMs) {
  // BUSY is low while the controller works. Seeed's CHECK_BUSY polls every 10 ms
  // until it reads high; it does not insist on seeing it go low first.
  const int8_t busyPin = bus.pins().busy;
  const unsigned long start = millis();
  do {
    delay(10);
  } while (digitalRead(busyPin) == LOW && millis() - start < timeoutMs);
}

// EPD_INIT_FULL, preceded by EPD_WAKEUP's reset.
void Uc8179E1001Driver::initFull(EpdBus& bus) {
  bus.reset(10);
  waitBusy(bus, BUSY_TIMEOUT_MS);
  _asleep = false;

  bus.beginTxn();
  bus.rawCmd(0x01);  // PWR: VGH/VGL 20 V, VDH/VDL 15 V
  bus.rawData(0x07);
  bus.rawData(0x07);
  bus.rawData(0x3F);
  bus.rawData(0x3F);
  bus.rawCmd(0x06);  // BTST
  bus.rawData(0x17);
  bus.rawData(0x17);
  bus.rawData(0x28);
  bus.rawData(0x17);
  bus.rawCmd(0x04);  // PON
  bus.endTxn();
  delay(100);
  waitBusy(bus, BUSY_TIMEOUT_MS);
  _poweredOn = true;

  bus.beginTxn();
  bus.rawCmd(0x00);  // PSR: KW mode, OTP LUT
  bus.rawData(0x1F);
  bus.rawCmd(0x61);  // TRES
  bus.rawData(WIDTH >> 8);
  bus.rawData(WIDTH & 0xFF);
  bus.rawData(HEIGHT >> 8);
  bus.rawData(HEIGHT & 0xFF);
  bus.rawCmd(0x15);  // DUSPI: single SPI
  bus.rawData(0x00);
  bus.rawCmd(0x50);  // CDI: DDX=01, the partial path's data polarity (with 00 the glass shows a negative)
  bus.rawData(0x11);
  bus.rawData(0x07);
  bus.rawCmd(0x60);  // TCON
  bus.rawData(0x22);
  bus.endTxn();
}

void Uc8179E1001Driver::writePlane(EpdBus& bus, const uint8_t cmd, const uint8_t* src) {
  uint8_t white[WIDTH_BYTES];
  if (src == nullptr) memset(white, 0xFF, sizeof(white));
  bus.beginTxn();
  bus.rawCmd(cmd);
  for (uint16_t y = 0; y < HEIGHT; y++) {
    bus.rawWriteBytes(src != nullptr ? src + static_cast<uint32_t>(y) * WIDTH_BYTES : white, WIDTH_BYTES);
  }
  bus.endTxn();
}

void Uc8179E1001Driver::powerOff(EpdBus& bus) {
  if (!_poweredOn) return;
  bus.beginTxn();
  bus.rawCmd(0x02);  // POF
  bus.endTxn();
  waitBusy(bus, BUSY_TIMEOUT_MS);
  _poweredOn = false;
}

void Uc8179E1001Driver::begin(EpdBus& bus) {
  if (_prevFrame == nullptr) {
    _prevFrame = static_cast<uint8_t*>(heap_caps_malloc(BUFFER_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  _prevValid = false;
  _poweredOn = false;
  _asleep = false;
  initFull(bus);
  powerOff(bus);
}

void Uc8179E1001Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, const RefreshMode mode,
                                const bool turnOff) {
  if (!fb) return;
  const uint8_t* old = _prevValid ? _prevFrame : prev;
  // A partial needs a true OLD plane; without one, fall back to the full waveform.
  const bool partial = mode == RefreshMode::Fast && old != nullptr && _fastSinceFull + 1 < FULL_EVERY &&
                       changedPixels(old, fb, BUFFER_SIZE) <= MAX_PARTIAL_CHANGED_PIXELS;
  _fastSinceFull = partial ? static_cast<uint8_t>(_fastSinceFull + 1) : 0;

  initFull(bus);
  if (partial) {
    // GxEPD2_750_T7::_Init_Part(): the waveform from registers, then a partial
    // window over the whole panel.
    bus.beginTxn();
    bus.rawCmd(0x00);  // PSR: KW mode, LUT from registers
    bus.rawData(0x3F);
    bus.rawCmd(0x82);  // VDCS: -2.0 V
    bus.rawData(0x26);
    bus.rawCmd(0x50);  // CDI: LUTBD border, copy new to old
    bus.rawData(0x39);
    bus.rawData(0x07);
    for (uint8_t t = 0; t < 6; t++) {
      bus.rawCmd(static_cast<uint8_t>(0x20 + t));
      for (uint8_t i = 0; i < LUT_LENGTH; i++) bus.rawData(i < 6 ? PARTIAL_LUTS[t][i] : 0x00);
    }
    bus.rawCmd(0x91);  // PTIN
    bus.rawCmd(0x90);  // PTL: x 0..799, y 0..479, scan inside the window only
    bus.rawData(0x00);
    bus.rawData(0x00);
    bus.rawData((WIDTH - 1) >> 8);
    bus.rawData((WIDTH - 1) & 0xFF);
    bus.rawData(0x00);
    bus.rawData(0x00);
    bus.rawData((HEIGHT - 1) >> 8);
    bus.rawData((HEIGHT - 1) & 0xFF);
    bus.rawData(0x01);
    bus.endTxn();
  }

  writePlane(bus, 0x10, old);  // OLD: what the panel shows now (white when unknown)
  writePlane(bus, 0x13, fb);   // NEW

  bus.beginTxn();
  bus.rawCmd(0x12);  // DRF
  bus.endTxn();
  delay(1);
  waitBusy(bus, REFRESH_TIMEOUT_MS);

  if (partial) {
    bus.beginTxn();
    bus.rawCmd(0x92);  // PTOUT
    bus.endTxn();
  }
  powerOff(bus);

  if (_prevFrame != nullptr) {
    memcpy(_prevFrame, fb, BUFFER_SIZE);
    _prevValid = true;
  }
  if (turnOff) deepSleep(bus);
}

// EPD_SLEEP: border floating, power off, deep sleep (left by the next reset).
void Uc8179E1001Driver::deepSleep(EpdBus& bus) {
  if (_asleep) return;
  bus.beginTxn();
  bus.rawCmd(0x50);
  bus.rawData(0xF7);
  bus.endTxn();
  powerOff(bus);
  bus.beginTxn();
  bus.rawCmd(0x07);  // DSLP
  bus.rawData(0xA5);
  bus.endTxn();
  _asleep = true;
}

PanelDriver& uc8179E1001Driver() {
  static Uc8179E1001Driver instance;
  return instance;
}

}  // namespace freeink
