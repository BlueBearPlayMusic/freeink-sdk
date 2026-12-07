#pragma once

// Raw-parallel ED047TC1 on the LilyGo T5 4.7" S3 (H752), driven row by row
// through epd47/Epd47Bus (LilyGo-EPD47's bus code).
//
// The glass has no controller and no memory, so the driver keeps what it last put
// there (a 1-bpp copy plus a mask of pixels a grayscale pass left part-way) and
// every refresh is computed against it:
//   - Fast: only the pixels that change are driven, black ones dark and white
//     ones light, for a fixed number of frames. No flash.
//   - Half / Full: the whole panel is flashed dark and light (one or several
//     cycles) to clear ghosting, then the frame is driven in from white.
//   - Grayscale: after the B/W base, the LSB/MSB planes nudge their pixels part
//     of the way from black or white to a dark or light gray.
//
// The frame counts and row times are in Epd47Timing so they can be tuned on a
// unit without rebuilding (the firmware exposes them over serial).

#include "PanelDriver.h"

namespace freeink {

struct Epd47Timing {
  // Fast (differential) refresh: frames for white->black and black->white, and
  // the gate-on time per row in 0.1 us ticks.
  uint8_t darkFrames = 8;
  uint8_t lightFrames = 8;
  uint16_t diffTicks = 150;
  // Clearing flash: cycles of flashFrames dark then flashFrames light.
  uint8_t flashCyclesFull = 3;
  uint8_t flashCyclesHalf = 1;
  uint8_t flashFrames = 4;
  uint16_t flashTicks = 500;
  // Grayscale overlay: frames toward the far gray and the near gray.
  uint8_t grayFarFrames = 2;  // chosen by eye on Malayalam and English text (3 was heavier)
  uint8_t grayNearFrames = 1;
  uint16_t grayTicks = 150;
  // Test chart: non-zero splits the panel's long side into five bands whose grayscale
  // pass uses kEpd47TestBands' frame counts in turn (the first has no gray at all),
  // to compare text smoothing settings side by side on one page.
  uint8_t testBands = 0;
  // Measured: how long the last B/W refresh and the last grayscale pass took.
  uint32_t lastRefreshMs = 0;
  uint32_t lastGrayMs = 0;
  uint32_t lastComputeUs = 0;  // building rows, across the whole last refresh
  uint32_t lastBusUs = 0;      // sending them
};

Epd47Timing& epd47Timing();

class Epd47Driver : public PanelDriver {
 public:
  uint32_t spiHz() const override { return 0; }
  BusyPolarity busyPolarity() const override { return BusyPolarity::ActiveLow; }
  bool usesExternalBus() const override { return true; }
  PanelGeometry geometry() const override;

  void begin(EpdBus& bus) override;
  void deepSleep(EpdBus& bus) override;
  void display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) override;
  // Drives only the window's rows (differential, no flash): a band of the long side refreshes in
  // a fraction of the whole panel's time.
  void displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y, uint16_t w,
                     uint16_t h, bool turnOff) override;

  GrayscaleCapabilities grayscaleCapabilities(GrayscaleMode mode = GrayscaleMode::Overlay) const override {
    if (mode != GrayscaleMode::Overlay) return {};
    return {GrayscaleEncoding::OverlayMasks, GrayscaleBase::Separate, true, false, false};
  }
  void copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) override;
  void copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) override;
  void writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                uint16_t numRows) override;
  void displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut, bool factoryMode) override;

  // Drive strength: 5 / 8 / 11 frames for a changed pixel. Gray strength: the far/near frames of
  // the smoothing pass (Light 2/1 .. Strongest 5/3). Both live in Epd47Timing (the serial
  // command may still set the frames directly).
  bool supportsDriveStrength() const override { return true; }
  bool setDriveStrength(uint8_t level) override;
  uint8_t driveStrength() const override;
  bool supportsGrayStrength() const override { return true; }
  bool setGrayStrength(uint8_t level) override;
  uint8_t grayStrength() const override;
  PanelStats lastStats() const override;
  bool overlayCloseInPlace() const override { return true; }
};

PanelDriver& epd47Driver();

}  // namespace freeink
