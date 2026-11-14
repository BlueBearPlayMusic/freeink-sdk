#pragma once

// UC8179 panel driver — Seeed reTerminal E1001 (GDEW075T7, 7.5" 800x480 B/W).
//
// Same controller as the X4 Pro's newer panels (Uc8179Driver), different glass:
// that driver's OTP tricks (forced TSSET temperatures, an 800x600 gate scan, the
// OEM PSR/CDI values) draw this panel washed out. This one replays the sequences
// in Seeed's own library, the one the E1001's factory firmware is built on
// (Seeed_GFX TFT_Drivers/UC8179_Init.h and UC8179_Defines.h):
//
//   Full / Half: EPD_INIT_FULL (PWR 07 07 3F 3F, BTST 17 17 28 17, PON, PSR 1F,
//                TRES 800x480, DUSPI 00, CDI 10 07, TCON 22), OLD/NEW planes,
//                DRF — the panel's OTP full waveform at its own sensed temperature.
//   Fast:        GxEPD2_750_T7's partial update (PSR 3F, VDCS 26, CDI 39 07 and
//                its balanced-charge LUTs 0x20-0x25) in a whole-panel window,
//                OLD = the previous frame. Seeed's own OTP partial (TSSET 6E)
//                never drives black back to white, so screens piled up. Changes
//                with much solid black (pictures, logos) and every 10th fast
//                refresh run Full: the short waveform can neither erase nor lay
//                down a big solid image. Text pages, however dense, stay partial.
//
// Text antialiasing: the reader's Overlay masks, applied over the B/W page by a short
// register-LUT pass that lightens its antialiased pixels (all black in the page) to light
// or dark gray; no flash. Seeed's own 4-gray mode is an absolute full refresh, a flash
// on every page, so it is not used.
// The controller is reset and re-initialised before every refresh (as Seeed's
// EPD_WAKEUP does) and powered off after it, so no register state is carried.
//
// Selection: only linked when FREEINK_DRIVER_UC8179_E1001 (FREEINK_DEVICE_E1001).

#include "PanelDriver.h"

namespace freeink {

class Uc8179E1001Driver : public PanelDriver {
 public:
  uint32_t spiHz() const override;
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  PanelGeometry geometry() const override { return {WIDTH, HEIGHT, WIDTH_BYTES, BUFFER_SIZE}; }
  int8_t spiMiso() const override;  // shared with the microSD slot
  int8_t coCs() const override;     // SD CS held high during panel transactions

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override;
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;
  void displayGrayCalibration(EpdBus&, const uint8_t*, uint16_t, uint16_t, uint16_t, uint16_t) override {}

 private:
  void waitBusy(EpdBus& bus, unsigned long timeoutMs);
  void initFull(EpdBus& bus);
  void writePlane(EpdBus& bus, uint8_t cmd, const uint8_t* src);  // nullptr = all white
  void powerOff(EpdBus& bus);
  void startRegisterLuts(EpdBus& bus, const uint8_t (&luts)[6][6]);
  void refreshAndPowerOff(EpdBus& bus, bool partial);

  static constexpr uint16_t WIDTH = 800;
  static constexpr uint16_t HEIGHT = 480;
  static constexpr uint16_t WIDTH_BYTES = WIDTH / 8;                                    // 100
  static constexpr uint32_t BUFFER_SIZE = static_cast<uint32_t>(WIDTH_BYTES) * HEIGHT;  // 48000

  bool _poweredOn = false;
  bool _asleep = false;
  // The last frame shown: the OLD plane of the next refresh. PSRAM (48 KB), which
  // this board has 8 MB of, rather than internal DRAM.
  uint8_t* _prevFrame = nullptr;
  bool _prevValid = false;
  uint8_t _fastSinceFull = 0;  // partial refreshes since the last full one
  // The reader's gray masks (PSRAM), held until the gray pass writes them.
  uint8_t* _grayLsb = nullptr;
  uint8_t* _grayMsb = nullptr;
  bool _redriveAfterGray = false;  // grays are on the panel: the next partial re-drives black
};

PanelDriver& uc8179E1001Driver();

}  // namespace freeink
