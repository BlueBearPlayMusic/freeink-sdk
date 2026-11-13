#pragma once

// ED2208 panel driver — Seeed reTerminal E1002 (7.3" EL073TF1 Spectra 6,
// 800x480, ESP32-S3).
//
// Same controller as the M5 PaperColor (Ed2208M5Driver), different glass and
// board: the panel scans natively in landscape (no transpose), the analog init
// is the EL073TF1 one from Zephyr's ed2208-gca driver / Seeed_GFX (identical
// byte for byte), and the panel is always powered (no PMIC rail to raise).
//
// Refresh model, as on the PaperColor: a complete OTP waveform is the only
// charge-neutral, true-color refresh (~20 s on this glass), so Full refreshes
// run it when setFullRefreshCompletesWaveform() / requestCompleteWaveform...()
// ask for it. The PaperColor's Half/Fast refreshes cut the waveform short for a
// fast monochrome image; on this glass no cut point leaves a readable image, so
// every refresh here runs the complete waveform and the interrupted path is
// unused. Consumers must schedule a complete waveform now and then to keep
// the panel DC-balanced (see Ed2208M5Driver.h).
//
// Selection: only linked when FREEINK_DRIVER_ED2208_E1002 (FREEINK_DEVICE_E1002).

#include "PanelDriver.h"

namespace freeink {

class Ed2208E1002Driver : public PanelDriver {
 public:
  uint32_t spiHz() const override;
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  PanelGeometry geometry() const override { return {WIDTH, HEIGHT, WIDTH_BYTES, BUFFER_SIZE}; }
  int8_t spiMiso() const override;  // shared with the microSD slot
  int8_t coCs() const override;     // SD CS held high during panel transactions

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  // Drives only the window: with the complete waveform when one was requested (the window
  // shows its colours; ~20 s, but the rest of the panel stays still), or on the interrupted
  // path when setWindowedFastRefresh() is on. Otherwise a whole-panel fast refresh.
  void displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y, uint16_t w,
                     uint16_t h, bool turnOff) override;
  // No grayscale (grayscaleCapabilities() reports none): PanelDriver's fallback
  // would display the framebuffer, which during a gray pass holds a gray mask,
  // not the page. Leave the B/W page on the panel instead.
  void displayGray(EpdBus&, const uint8_t*, bool, const unsigned char*, bool) override {}
  void displayGrayCalibration(EpdBus&, const uint8_t*, uint16_t, uint16_t, uint16_t, uint16_t) override {}

  void requestCompleteWaveformNextRefresh() override { _completeNextRefresh = true; }
  void setFullRefreshCompletesWaveform(bool enabled) override { _fullCompletes = enabled; }
  void setWindowedFastRefresh(bool enabled) override { _windowedFast = enabled; }

  void setAccentPlaneSlot(uint8_t slot, const uint8_t* plane, uint8_t colorCode) override {
    if (slot >= MAX_ACCENT_PLANES) return;
    _accentPlanes[slot] = plane;
    _accentColors[slot] = colorCode & 0x0F;
  }

  void setFastRefreshCutoffMs(uint16_t ms) override;
  uint16_t fastRefreshCutoffMs() const override;

 private:
  void initController(EpdBus& bus);
  void waitBusy(EpdBus& bus, unsigned long timeoutMs);
  void writeFrame(EpdBus& bus, const uint8_t* fb, bool complete);
  void powerOn(EpdBus& bus);
  void powerOff(EpdBus& bus);
  // [window] (x, y, w, h in panel pixels) limits the drive to that area; nullptr = whole panel.
  void refresh(EpdBus& bus, bool complete, const uint16_t* window = nullptr);

  static constexpr uint16_t WIDTH = 800;
  static constexpr uint16_t HEIGHT = 480;
  static constexpr uint16_t WIDTH_BYTES = WIDTH / 8;                                       // 100
  static constexpr uint32_t BUFFER_SIZE = static_cast<uint32_t>(WIDTH_BYTES) * HEIGHT;  // 48000

  bool _panelPowerOn = false;
  bool _completeNextRefresh = false;
  bool _fullCompletes = false;
  bool _windowedFast = false;
  static constexpr uint8_t MAX_ACCENT_PLANES = 4;
  const uint8_t* _accentPlanes[MAX_ACCENT_PLANES] = {nullptr, nullptr, nullptr, nullptr};
  uint8_t _accentColors[MAX_ACCENT_PLANES] = {0x3, 0x3, 0x3, 0x3};
  uint16_t _cutoffMs = 0;  // 0 -> REFRESH_CUTOFF_MS default (set in .cpp)
  // Last frame sent, to skip identical fast refreshes. PSRAM (48 KB) rather than
  // .bss: this board has 8 MB of it, and internal DRAM is the scarcer pool.
  uint8_t* _prevFrame = nullptr;
  bool _lastFrameValid = false;
};

PanelDriver& ed2208E1002Driver();

}  // namespace freeink
