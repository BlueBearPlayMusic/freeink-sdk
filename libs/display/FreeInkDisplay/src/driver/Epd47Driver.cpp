#include "Epd47Driver.h"

#include <BoardConfig.h>

#include <cstring>

#if FREEINK_DRIVER_EPD47
#include <esp_cpu.h>
#include <esp_heap_caps.h>

#include "epd47/Epd47Bus.h"
#endif

namespace freeink {

Epd47Timing& epd47Timing() {
  static Epd47Timing timing;
  return timing;
}

#if FREEINK_DRIVER_EPD47
namespace {

constexpr uint16_t kW = EPD47_WIDTH;
constexpr uint16_t kH = EPD47_HEIGHT;
constexpr uint16_t kWb = kW / 8;
constexpr uint32_t kPlaneBytes = static_cast<uint32_t>(kWb) * kH;

// What the glass shows (1 = white, as the facade's framebuffer) and which of its
// pixels a grayscale pass left part-way between black and white.
uint8_t* g_glass = nullptr;
uint8_t* g_grayMask = nullptr;
uint8_t* g_lsb = nullptr;
uint8_t* g_msb = nullptr;
bool g_glassKnown = false;  // false until the first refresh: the panel holds whatever it held at power-off

// Row of 2-bit codes, and an all-zero one to latch out the last row of a frame.
DRAM_ATTR uint8_t g_row[EPD47_ROW_BYTES];
DRAM_ATTR const uint8_t g_zeroRow[EPD47_ROW_BYTES] = {};

// spread[b]: the eight pixels of a facade byte (MSB = leftmost) as eight 2-bit
// "drive dark" codes in the vendor's row packing, where the leftmost pixel is the
// least significant pair (LilyGo-EPD47 lut_1bpp after a bit reversal). Shifted
// left by one, the same pattern is "drive light".
uint16_t g_spread[256];

void buildSpread() {
  for (uint16_t b = 0; b < 256; ++b) {
    uint16_t v = 0;
    for (uint8_t px = 0; px < 8; ++px) {
      if (b & (0x80 >> px)) v |= static_cast<uint16_t>(1u << (2 * px));
    }
    g_spread[b] = v;
  }
}

inline uint16_t codes(uint8_t dark, uint8_t light) {
  return static_cast<uint16_t>(g_spread[dark] | (g_spread[light] << 1));
}

// Pack one row: pixels in memory order, four per byte, the leftmost in the low
// pair -- the order the vendor's 4bpp path (calc_epd_input_4bpp) writes on the S3
// LCD bus. Its 1bpp path swaps 16-bit halves, which is right only for the classic
// ESP32's I2S bus (USER_I2S_REG) and scrambles 8-pixel blocks here.
inline void packRow(const uint8_t* dark, const uint8_t* light) {
  auto* out = reinterpret_cast<uint16_t*>(g_row);
  for (uint16_t b = 0; b < kWb; ++b) out[b] = codes(dark[b], light[b]);
}

uint8_t* allocPlane() {
  auto* p = static_cast<uint8_t*>(heap_caps_malloc(kPlaneBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!p) p = static_cast<uint8_t*>(heap_caps_malloc(kPlaneBytes, MALLOC_CAP_8BIT));
  return p;
}

// One frame: rowMasks(y, dark, light) fills the 120-byte dark/light masks of row y.
template <typename RowMasks>
void runFrame(uint16_t ticks, RowMasks rowMasks) {
  uint8_t dark[kWb];
  uint8_t light[kWb];
  Epd47Timing& t = epd47Timing();
  epd47_start_frame();
  for (uint16_t y = 0; y < kH; ++y) {
    const uint32_t c0 = esp_cpu_get_cycle_count();
    rowMasks(y, dark, light);
    packRow(dark, light);
    const uint32_t c1 = esp_cpu_get_cycle_count();
    epd47_output_row(g_row, ticks);
    const uint32_t c2 = esp_cpu_get_cycle_count();
    t.lastComputeUs += (c1 - c0) / 240;
    t.lastBusUs += (c2 - c1) / 240;
  }
  epd47_output_row(g_zeroRow, ticks);
  epd47_end_frame();
}

void flash(uint8_t cycles) {
  const Epd47Timing& t = epd47Timing();
  for (uint8_t c = 0; c < cycles; ++c) {
    for (uint8_t f = 0; f < t.flashFrames; ++f) {
      runFrame(t.flashTicks, [](uint16_t, uint8_t* d, uint8_t* l) {
        memset(d, 0xFF, kWb);
        memset(l, 0x00, kWb);
      });
    }
    for (uint8_t f = 0; f < t.flashFrames; ++f) {
      runFrame(t.flashTicks, [](uint16_t, uint8_t* d, uint8_t* l) {
        memset(d, 0x00, kWb);
        memset(l, 0xFF, kWb);
      });
    }
  }
  memset(g_glass, 0xFF, kPlaneBytes);
  memset(g_grayMask, 0x00, kPlaneBytes);
}

// Drive the glass to `fb`: pixels turning black (or leaving a gray) get dark
// frames, pixels turning white get light frames, the rest are left alone.
void drawDifferential(const uint8_t* fb) {
  const Epd47Timing& t = epd47Timing();
  const uint8_t frames = t.darkFrames > t.lightFrames ? t.darkFrames : t.lightFrames;
  for (uint8_t f = 0; f < frames; ++f) {
    const bool darkOn = f < t.darkFrames;
    const bool lightOn = f < t.lightFrames;
    runFrame(t.diffTicks, [fb, darkOn, lightOn](uint16_t y, uint8_t* d, uint8_t* l) {
      const uint32_t off = static_cast<uint32_t>(y) * kWb;
      const uint8_t* n = fb + off;
      const uint8_t* g = g_glass + off;
      const uint8_t* m = g_grayMask + off;
      for (uint16_t b = 0; b < kWb; ++b) {
        d[b] = darkOn ? static_cast<uint8_t>(~n[b] & (g[b] | m[b])) : 0;
        l[b] = lightOn ? static_cast<uint8_t>(n[b] & (~g[b] | m[b])) : 0;
      }
    });
  }
  memcpy(g_glass, fb, kPlaneBytes);
  memset(g_grayMask, 0x00, kPlaneBytes);
}

// The same for rows [y0, y1) only: the other rows are clocked past without data, which
// costs a few microseconds each against a row time of well over a hundred. A row's data is
// latched by the call after the one that sends it, so two blank rows follow the window (one
// to drive its last row, one to clear the latch) and a blank row opens the frame, and the
// rows clocked past see no data at all.
void drawDifferentialRows(const uint8_t* fb, const uint16_t y0, const uint16_t y1) {
  const Epd47Timing& t = epd47Timing();
  const uint8_t frames = t.darkFrames > t.lightFrames ? t.darkFrames : t.lightFrames;
  uint8_t dark[kWb];
  uint8_t light[kWb];
  for (uint8_t f = 0; f < frames; ++f) {
    const bool darkOn = f < t.darkFrames;
    const bool lightOn = f < t.lightFrames;
    epd47_start_frame();
    for (uint16_t y = 0; y < kH; ++y) {
      if (y >= y0 && y < y1) {
        const uint32_t off = static_cast<uint32_t>(y) * kWb;
        const uint8_t* n = fb + off;
        const uint8_t* g = g_glass + off;
        const uint8_t* m = g_grayMask + off;
        for (uint16_t b = 0; b < kWb; ++b) {
          dark[b] = darkOn ? static_cast<uint8_t>(~n[b] & (g[b] | m[b])) : 0;
          light[b] = lightOn ? static_cast<uint8_t>(n[b] & (~g[b] | m[b])) : 0;
        }
        packRow(dark, light);
        epd47_output_row(g_row, t.diffTicks);
      } else if (y == 0 || y == y1 || y == y1 + 1) {
        epd47_output_row(g_zeroRow, t.diffTicks);
      } else {
        epd47_skip_row();
      }
    }
    epd47_output_row(g_zeroRow, t.diffTicks);
    epd47_end_frame();
  }
  const uint32_t off = static_cast<uint32_t>(y0) * kWb;
  const uint32_t len = static_cast<uint32_t>(y1 - y0) * kWb;
  memcpy(g_glass + off, fb + off, len);
  memset(g_grayMask + off, 0x00, len);
}

// Overlay the buffered planes on the B/W base already on the glass. A selected
// pixel goes to dark gray when its LSB bit is set and to light gray when only its
// MSB bit is (the same reading as LgfxEpdDriver). From white that is "far" or
// "near" dark frames; from black, "near" or "far" light frames.
// Far and near frame counts of the test chart's bands (Epd47Timing::testBands).
constexpr uint8_t kTestBands = 5;
constexpr uint8_t kTestBandFrames[kTestBands][2] = {{0, 0}, {2, 1}, {3, 1}, {4, 2}, {5, 3}};

void drawGray() {
  const Epd47Timing& t = epd47Timing();
  const bool bands = t.testBands != 0;
  const uint8_t frames = bands ? 5 : (t.grayFarFrames > t.grayNearFrames ? t.grayFarFrames : t.grayNearFrames);
  for (uint8_t f = 0; f < frames; ++f) {
    const bool farAll = f < t.grayFarFrames;
    const bool nearAll = f < t.grayNearFrames;
    runFrame(t.grayTicks, [farAll, nearAll, bands, f](uint16_t y, uint8_t* d, uint8_t* l) {
      const uint32_t off = static_cast<uint32_t>(y) * kWb;
      const uint8_t* lsb = g_lsb + off;
      const uint8_t* msb = g_msb + off;
      const uint8_t* g = g_glass + off;
      for (uint16_t b = 0; b < kWb; ++b) {
        const uint8_t* band = kTestBandFrames[b / (kWb / kTestBands)];
        const bool farOn = bands ? f < band[0] : farAll;
        const bool nearOn = bands ? f < band[1] : nearAll;
        const uint8_t darkGray = lsb[b];
        const uint8_t lightGray = static_cast<uint8_t>(msb[b] & ~lsb[b]);
        // Which pixels this frame still moves, by target and starting color.
        const uint8_t darkSel = static_cast<uint8_t>((farOn ? darkGray : 0) | (nearOn ? lightGray : 0));
        const uint8_t lightSel = static_cast<uint8_t>((nearOn ? darkGray : 0) | (farOn ? lightGray : 0));
        d[b] = static_cast<uint8_t>(darkSel & g[b]);
        l[b] = static_cast<uint8_t>(lightSel & ~g[b]);
      }
    });
  }
  for (uint32_t i = 0; i < kPlaneBytes; ++i) g_grayMask[i] |= static_cast<uint8_t>(g_lsb[i] | g_msb[i]);
}

}  // namespace
#endif  // FREEINK_DRIVER_EPD47

PanelGeometry Epd47Driver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

void Epd47Driver::begin(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_EPD47
  buildSpread();
  if (!g_glass) g_glass = allocPlane();
  if (!g_grayMask) g_grayMask = allocPlane();
  if (!g_lsb) g_lsb = allocPlane();
  if (!g_msb) g_msb = allocPlane();
  if (g_glass) memset(g_glass, 0xFF, kPlaneBytes);
  if (g_grayMask) memset(g_grayMask, 0x00, kPlaneBytes);
  if (g_lsb) memset(g_lsb, 0x00, kPlaneBytes);
  if (g_msb) memset(g_msb, 0x00, kPlaneBytes);
  g_glassKnown = false;
  epd47_bus_init();
#endif
}

void Epd47Driver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;  // the driver's own copy of the glass is the baseline
  (void)turnOff;  // the rails go down after every refresh
#if FREEINK_DRIVER_EPD47
  if (!fb || !g_glass || !g_grayMask) return;
  // Nothing is known about the glass before the first refresh, so that one cleans.
  if (!g_glassKnown) mode = RefreshMode::Full;
  const uint32_t started = millis();
  epd47_power_on();
  Epd47Timing& t = epd47Timing();
  t.lastComputeUs = 0;
  t.lastBusUs = 0;
  if (mode == RefreshMode::Full) flash(t.flashCyclesFull);
  if (mode == RefreshMode::Half) flash(t.flashCyclesHalf);
  drawDifferential(fb);
  epd47_power_off();
  g_glassKnown = true;
  t.lastRefreshMs = millis() - started;
#else
  (void)fb;
  (void)mode;
#endif
}

void Epd47Driver::displayWindow(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, uint16_t x, uint16_t y,
                                uint16_t w, uint16_t h, bool turnOff) {
  (void)x;  // whole rows: a row costs the same however much of it changes
  (void)w;
#if FREEINK_DRIVER_EPD47
  if (!fb || !g_glass || !g_grayMask) return;
  if (!g_glassKnown || h == 0 || y >= kH) {
    display(bus, fb, prev, RefreshMode::Fast, turnOff);
    return;
  }
  const uint32_t started = millis();
  const uint16_t y1 = static_cast<uint16_t>(y + h > kH ? kH : y + h);
  epd47_power_on();
  drawDifferentialRows(fb, y, y1);
  epd47_power_off();
  epd47Timing().lastRefreshMs = millis() - started;
#else
  display(bus, fb, prev, RefreshMode::Fast, turnOff);
#endif
}

void Epd47Driver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
#if FREEINK_DRIVER_EPD47
  if (g_lsb && lsb) memcpy(g_lsb, lsb, kPlaneBytes);
#else
  (void)lsb;
#endif
}

void Epd47Driver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
#if FREEINK_DRIVER_EPD47
  if (g_msb && msb) memcpy(g_msb, msb, kPlaneBytes);
#else
  (void)msb;
#endif
}

void Epd47Driver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                           uint16_t numRows) {
  (void)bus;
#if FREEINK_DRIVER_EPD47
  uint8_t* dst = plane == GrayPlane::Lsb ? g_lsb : g_msb;
  if (!dst || !rows || yStart >= kH) return;
  if (yStart + numRows > kH) numRows = static_cast<uint16_t>(kH - yStart);
  memcpy(dst + static_cast<uint32_t>(yStart) * kWb, rows, static_cast<size_t>(numRows) * kWb);
#else
  (void)plane;
  (void)rows;
  (void)yStart;
  (void)numRows;
#endif
}

void Epd47Driver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                              bool factoryMode) {
  (void)bus;
  (void)fb;  // holds the last plane, not the page (see LgfxEpdDriver::overlayCanvasGray)
  (void)turnOff;
  (void)lut;
  (void)factoryMode;
#if FREEINK_DRIVER_EPD47
  if (!g_glassKnown || !g_lsb || !g_msb) return;
  const uint32_t started = millis();
  epd47_power_on();
  drawGray();
  epd47_power_off();
  epd47Timing().lastGrayMs = millis() - started;
#endif
}

void Epd47Driver::deepSleep(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_EPD47
  epd47_bus_sleep();
#endif
}

PanelDriver& epd47Driver() {
  static Epd47Driver instance;
  return instance;
}

}  // namespace freeink
