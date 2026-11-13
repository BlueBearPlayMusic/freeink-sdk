#include "Ed2208E1002Driver.h"

#include <BoardConfig.h>
#include <esp_heap_caps.h>

#include <algorithm>
#include <cstring>

// Native reTerminal E1002 (EL073TF1 / ED2208) driver. See Ed2208E1002Driver.h.

namespace freeink {
namespace {

// Interrupted-refresh cutoff after the drive starts. The PaperColor's tuned
// value; the 7.3" glass has its own waveform, so this is a starting point to
// sweep on hardware with setFastRefreshCutoffMs().
constexpr uint16_t REFRESH_CUTOFF_MS = 340;
constexpr uint16_t BUSY_SETTLE_MS = 20;
constexpr unsigned long BUSY_TIMEOUT_MS = 5000;
constexpr unsigned long REFRESH_TIMEOUT_MS = 60000;  // Zephyr allows 40 s; be generous

// CDI (0x50): the vendor value for complete waveforms, and the PaperColor's
// fast-path value for interrupted ones.
constexpr uint8_t CDI_COMPLETE = 0x3F;
constexpr uint8_t CDI_FAST = 0x0F;

// Controller pixel codes (4 bits each, two pixels per byte).
constexpr uint8_t EPD_BLACK = 0x0;
constexpr uint8_t EPD_WHITE = 0x1;

}  // namespace

uint32_t Ed2208E1002Driver::spiHz() const {
  return BoardConfig::ACTIVE.displaySpiHz != 0 ? BoardConfig::ACTIVE.displaySpiHz : 4000000;
}

int8_t Ed2208E1002Driver::spiMiso() const { return BoardConfig::ACTIVE.sd.miso; }
int8_t Ed2208E1002Driver::coCs() const { return BoardConfig::ACTIVE.sd.cs; }

void Ed2208E1002Driver::waitBusy(EpdBus& bus, const unsigned long timeoutMs) {
  // BUSY is active-low. A command may take a moment to assert it, so give it a
  // short window to go low before concluding the controller is already idle.
  const int8_t busyPin = bus.pins().busy;
  const unsigned long start = millis();
  bool busy = digitalRead(busyPin) == LOW;
  while (!busy && millis() - start < 100) {
    delay(1);
    busy = digitalRead(busyPin) == LOW;
  }
  if (!busy) return;
  while (digitalRead(busyPin) == LOW && millis() - start < timeoutMs) {
    delay(10);
  }
  delay(BUSY_SETTLE_MS);
}

void Ed2208E1002Driver::initController(EpdBus& bus) {
  // EL073TF1 init: Zephyr display_ed2208_gca.c ed2208_gca_hw_init() and
  // Seeed_GFX TFT_Drivers/ED2208_Init.h agree on every byte. Power-on (0x04)
  // is left to powerOn() so it pairs with power-off around each refresh.
  static constexpr uint8_t initCommands[] = {
      0xAA, 6, 0x49, 0x55, 0x20, 0x08, 0x09, 0x18,  // CMDH
      0x01, 6, 0x3F, 0x00, 0x32, 0x2A, 0x0E, 0x2A,  // PWRR
      0x00, 2, 0x5F, 0x69,                          // PSR
      0x03, 4, 0x00, 0x54, 0x00, 0x44,              // POFS
      0x05, 4, 0x40, 0x1F, 0x1F, 0x2C,              // BTST1
      0x06, 4, 0x6F, 0x1F, 0x16, 0x25,              // BTST2
      0x08, 4, 0x6F, 0x1F, 0x1F, 0x22,              // BTST3
      0x13, 2, 0x00, 0x04,                          // IPC
      0x30, 1, 0x02,                                // PLL
      0x41, 1, 0x00,                                // TSE
      0x50, 1, CDI_COMPLETE,                        // CDI
      0x60, 2, 0x02, 0x00,                          // TCON
      0x61, 4, WIDTH >> 8, WIDTH & 0xFF, HEIGHT >> 8, HEIGHT & 0xFF,  // TRES
      0x82, 1, 0x1E,                                // VDCS
      0x84, 1, 0x01,                                // T_VDCS
      0x86, 1, 0x00,                                // AGID
      0xE3, 1, 0x2F,                                // PWS
      0xE0, 1, 0x00,                                // CCSET
      0xE6, 1, 0x00,                                // TSSET
  };

  bus.beginTxn();
  for (size_t i = 0; i < sizeof(initCommands);) {
    const uint8_t command = initCommands[i++];
    const uint8_t length = initCommands[i++];
    bus.rawCmd(command);
    for (uint8_t j = 0; j < length; ++j) {
      bus.rawData(initCommands[i++]);
    }
  }
  bus.endTxn();
}

void Ed2208E1002Driver::begin(EpdBus& bus) {
  if (_prevFrame == nullptr) {
    _prevFrame = static_cast<uint8_t*>(heap_caps_malloc(BUFFER_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  bus.reset();
  initController(bus);
  _panelPowerOn = false;
  _lastFrameValid = false;
  _completeNextRefresh = false;
}

void Ed2208E1002Driver::writeFrame(EpdBus& bus, const uint8_t* fb, const bool complete) {
  // Accent recoloring rides complete waveforms only (see header). Compact the
  // active slots so the per-pixel loop only touches real planes.
  const uint8_t* accents[MAX_ACCENT_PLANES];
  uint8_t accentCodes[MAX_ACCENT_PLANES];
  uint8_t accentCount = 0;
  if (complete) {
    for (uint8_t s = 0; s < MAX_ACCENT_PLANES; ++s) {
      if (_accentPlanes[s] == nullptr) continue;
      accents[accentCount] = _accentPlanes[s];
      accentCodes[accentCount] = _accentColors[s];
      ++accentCount;
    }
  }

  uint8_t packedRow[WIDTH / 2];  // 400 B: two 4-bit pixels per byte
  bus.beginTxn();
  bus.rawCmd(0x10);  // DTM
  for (uint16_t y = 0; y < HEIGHT; ++y) {
    const uint32_t rowOffset = static_cast<uint32_t>(y) * WIDTH_BYTES;
    for (uint16_t xb = 0; xb < WIDTH_BYTES; ++xb) {
      const uint32_t offset = rowOffset + xb;
      const uint8_t bits = fb[offset];  // 1 = white, MSB = leftmost pixel
      uint8_t codes[8];
      for (uint8_t bit = 0; bit < 8; ++bit) {
        const uint8_t mask = static_cast<uint8_t>(0x80 >> bit);
        uint8_t code = (bits & mask) ? EPD_WHITE : EPD_BLACK;
        if (code == EPD_BLACK) {
          for (uint8_t s = 0; s < accentCount; ++s) {
            if (accents[s][offset] & mask) {
              code = accentCodes[s];
              break;
            }
          }
        }
        codes[bit] = code;
      }
      uint8_t* out = &packedRow[xb * 4];
      out[0] = static_cast<uint8_t>((codes[0] << 4) | codes[1]);
      out[1] = static_cast<uint8_t>((codes[2] << 4) | codes[3]);
      out[2] = static_cast<uint8_t>((codes[4] << 4) | codes[5]);
      out[3] = static_cast<uint8_t>((codes[6] << 4) | codes[7]);
    }
    bus.rawWriteBytes(packedRow, sizeof(packedRow));
  }
  bus.endTxn();
}

void Ed2208E1002Driver::powerOn(EpdBus& bus) {
  if (_panelPowerOn) return;
  bus.beginTxn();
  bus.rawCmd(0x04);  // PON
  bus.endTxn();
  waitBusy(bus, BUSY_TIMEOUT_MS);
  _panelPowerOn = true;
}

void Ed2208E1002Driver::powerOff(EpdBus& bus) {
  if (!_panelPowerOn) return;
  bus.beginTxn();
  bus.rawCmd(0x02);  // POF
  bus.rawData(0x00);
  bus.endTxn();
  waitBusy(bus, BUSY_TIMEOUT_MS);
  _panelPowerOn = false;
}

void Ed2208E1002Driver::setFastRefreshCutoffMs(const uint16_t ms) {
  _cutoffMs = ms < 100 ? 100 : (ms > 2000 ? 2000 : ms);
}

uint16_t Ed2208E1002Driver::fastRefreshCutoffMs() const { return _cutoffMs ? _cutoffMs : REFRESH_CUTOFF_MS; }

void Ed2208E1002Driver::refresh(EpdBus& bus, const bool complete, const uint16_t* window) {
  powerOn(bus);

  bus.beginTxn();
  if (window != nullptr) {
    // PTL: x start/end, y start/end (inclusive), then 0x01 to scan only inside it.
    const uint16_t xEnd = window[0] + window[2] - 1;
    const uint16_t yEnd = window[1] + window[3] - 1;
    const uint8_t bytes[9] = {static_cast<uint8_t>(window[0] >> 8), static_cast<uint8_t>(window[0] & 0xFF),
                              static_cast<uint8_t>(xEnd >> 8),      static_cast<uint8_t>(xEnd & 0xFF),
                              static_cast<uint8_t>(window[1] >> 8), static_cast<uint8_t>(window[1] & 0xFF),
                              static_cast<uint8_t>(yEnd >> 8),      static_cast<uint8_t>(yEnd & 0xFF),
                              0x01};
    bus.rawCmd(0x83);
    for (const uint8_t b : bytes) bus.rawData(b);
  }
  bus.rawCmd(0x50);  // CDI
  bus.rawData(complete ? CDI_COMPLETE : CDI_FAST);
  bus.rawCmd(0x12);  // DRF
  bus.rawData(0x00);
  bus.endTxn();

  const int8_t busyPin = bus.pins().busy;
  const unsigned long start = millis();
  // Wait for the drive to actually start (BUSY falls): the controller first
  // ramps power and reads its temperature sensor for a variable time. Both
  // paths anchor on this edge — see Ed2208M5Driver::interruptRefresh().
  while (digitalRead(busyPin) == HIGH && millis() - start < 2000) {
    delay(1);
  }

  if (complete) {
    while (digitalRead(busyPin) == LOW && millis() - start < REFRESH_TIMEOUT_MS) {
      delay(10);
    }
    delay(BUSY_SETTLE_MS);
    powerOff(bus);
    if (window != nullptr) {
      // A reset is the reliable way to drop the window before the next whole-panel refresh.
      bus.reset();
      initController(bus);
    }
    return;
  }

  // Interrupted refresh: cut the waveform before white settles, then bring the
  // controller back to a known state for the next frame.
  delay(fastRefreshCutoffMs());
  bus.reset();
  initController(bus);
  _panelPowerOn = false;
}

void Ed2208E1002Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, const RefreshMode mode,
                                const bool turnOff) {
  if (!fb) return;

  if (_fullCompletes && mode == RefreshMode::Full) _completeNextRefresh = true;
  const bool requested = _completeNextRefresh;
  _completeNextRefresh = false;
  // Every refresh runs the complete waveform: on this glass a waveform cut at any point
  // (0.3-13 s tried) leaves no readable image.
  const bool complete = true;

  // Identical frame on a fast path: nothing to do. Full refreshes always run,
  // since they are how ghosting and DC bias get cleared.
  if (mode != RefreshMode::Full && !requested && _lastFrameValid) {
    const uint8_t* last = _prevFrame != nullptr ? _prevFrame : prev;
    if (last != nullptr && memcmp(last, fb, BUFFER_SIZE) == 0) {
      if (turnOff) deepSleep(bus);
      return;
    }
  }

  // ED2208 refreshes always cover the whole panel: windowed interrupted
  // refreshes leave hard color bands as pigments keep settling.
  writeFrame(bus, fb, complete);
  refresh(bus, complete);

  if (_prevFrame != nullptr) memcpy(_prevFrame, fb, BUFFER_SIZE);
  _lastFrameValid = _prevFrame != nullptr || prev != nullptr;
  if (turnOff) deepSleep(bus);
}

void Ed2208E1002Driver::displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, const uint16_t x,
                                      const uint16_t y, const uint16_t w, const uint16_t h, const bool turnOff) {
  if (!fb) return;
  // Complete waveforms only, as in display().
  const bool complete = true;
  _completeNextRefresh = false;
  if (x >= WIDTH || y >= HEIGHT || w == 0 || h == 0) return;
  // The controller addresses columns in bytes: widen the window to whole bytes.
  const uint16_t left = x & ~7u;
  const uint16_t right = std::min<uint16_t>(WIDTH, (x + w + 7) & ~7u);
  const uint16_t window[4] = {left, y, static_cast<uint16_t>(right - left), std::min<uint16_t>(h, HEIGHT - y)};
  // The whole frame goes to RAM (outside the window it matches what the panel shows); only
  // the window is driven.
  writeFrame(bus, fb, complete);
  refresh(bus, complete, window);
  if (_prevFrame != nullptr) memcpy(_prevFrame, fb, BUFFER_SIZE);
  _lastFrameValid = _prevFrame != nullptr || prev != nullptr;
  if (turnOff) deepSleep(bus);
}

void Ed2208E1002Driver::deepSleep(EpdBus& bus) { powerOff(bus); }

PanelDriver& ed2208E1002Driver() {
  static Ed2208E1002Driver instance;
  return instance;
}

}  // namespace freeink
