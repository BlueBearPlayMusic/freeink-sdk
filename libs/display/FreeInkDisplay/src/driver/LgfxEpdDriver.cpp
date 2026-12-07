#include "LgfxEpdDriver.h"

#include <Arduino.h>
#include <BoardConfig.h>

#include <cstring>

#if FREEINK_DRIVER_LGFX_EPD
#include <M5GFX.h>  // pulls LovyanGFX; added to lib_deps only on the LilyGo env
#include <esp_heap_caps.h>
#include <lgfx/v1/platforms/esp32/Bus_EPD.h>
#include <lgfx/v1/platforms/esp32/Panel_EPD.hpp>
#endif

// Timings of the last refresh, for tuning (read by a host's diagnostics): the whole display()
// call, the part of it spent expanding the frame, how long the rails took to come up, and counts.
extern "C" {
uint32_t freeink_epd_last_ms = 0;
uint32_t freeink_epd_fill_ms = 0;
uint32_t freeink_epd_power_ms = 0;
uint32_t freeink_epd_push_ms = 0;   // handing the frame to the panel task
uint32_t freeink_epd_drive_ms = 0;  // waiting for the panel task to finish driving it
uint32_t freeink_epd_last_mode = 0;
uint32_t freeink_epd_refreshes = 0;
uint32_t freeink_epd_power_ups = 0;
uint32_t freeink_epd_cpu_mhz = 0;   // the chip's clock while the last refresh was prepared
uint32_t freeink_epd_done_at = 0;   // millis() when the last refresh was handed to the panel
bool freeink_epd_settle = false;    // measuring: every refresh waits for the ink, so drive_ms is filled in
uint32_t freeink_epd_rows = 0;      // rows the last refresh handed over (all of them, or what changed)
}

namespace freeink {

#if FREEINK_DRIVER_LGFX_EPD
namespace {

// The ink of the last push: when it was handed to the panel task, and when that task finished
// driving it (it powers the rails down then: FreeInkBusEPD::powerControl(false), on its core).
// A fast refresh returns before then; this is what says the ink is still moving.
volatile bool g_inkPending = false;
volatile uint32_t g_inkStartAt = 0;
volatile uint32_t g_inkDoneAt = 0;
bool g_inkIsGray = false;          // the last push was a grayscale overlay
bool g_inkAccounted = true;        // its time is in g_baseInkMs / g_grayInkMs
uint32_t g_baseInkMs = 0;          // the last B/W push, from hand-over to the rails going down (0 = moving)
uint32_t g_grayInkMs = 0;          // the same for the last grayscale overlay
uint32_t g_grayRows = 0;           // rows the last overlay had gray pixels in
bool g_lastDisplayPushed = false;  // the last display() handed anything over (a fast one may not)
bool g_begun = false;              // begin() has set the panel up

// Files the finished push's time under the base or the overlay, once the panel task is done.
void accountInk() {
  if (g_inkPending || g_inkAccounted) return;
  const uint32_t ms = g_inkDoneAt - g_inkStartAt;
  if (g_inkIsGray) {
    g_grayInkMs = ms;
  } else {
    g_baseInkMs = ms;
  }
  g_inkAccounted = true;
}

// Set from the active config in begin(), read by the bus subclass below. The
// driver is a singleton (one panel), so a file-scope pointer is fine and mirrors
// how M5GFX/LovyanGFX use global device objects.
const LgfxEpdPowerHooks* g_hooks = nullptr;

// Bus subclass that defers the board's power topology to injected hooks. Matches
// the two override points LovyanGFX exposes: init() (pin setup) and
// powerControl() (rail up/down), guarding the _pwr_on state itself. A board
// whose rails are plain GPIOs (pinOe/pinPwr/pinSpv, e.g. M5Stack PaperS3) leaves
// the corresponding hook null and gets Bus_EPD's stock power sequence instead;
// a board with external power silicon (LilyGo's TPS65185 + PCA9535) hooks it.
class FreeInkBusEPD : public lgfx::Bus_EPD {
 public:
  bool init() override {
    if (g_hooks && g_hooks->prepare && !g_hooks->prepare()) return false;
    return lgfx::Bus_EPD::init();
  }

  bool powerControl(const bool powerOn) override {
    if (!powerOn && g_inkPending) {
      g_inkDoneAt = millis();
      g_inkPending = false;
    }
    if (_pwr_on == powerOn) return true;
    const bool hooked = g_hooks && (powerOn ? g_hooks->powerOn != nullptr : g_hooks->powerOff != nullptr);
    if (!hooked) return lgfx::Bus_EPD::powerControl(powerOn);
    wait();
    if (powerOn) {
      const uint32_t from = millis();
      if (!g_hooks->powerOn()) return false;
      freeink_epd_power_ms = millis() - from;
      freeink_epd_power_ups++;
      _pwr_on = true;
      return true;
    }
    g_hooks->powerOff();
    _pwr_on = false;
    return true;
  }
};

class FreeInkLgfxEpd : public lgfx::LGFX_Device {
 public:
  void setup(const LgfxEpdConfig& c, uint16_t w, uint16_t h) {
    auto bc = _bus.config();
    bc.bus_speed = c.busHz;
    for (int i = 0; i < 8; ++i) bc.pin_data[i] = c.dataPins[i];
    bc.pin_pwr = c.pinPwr;
    bc.pin_sph = c.pinSph;
    bc.pin_spv = c.pinSpv;
    bc.pin_oe = c.pinOe;
    bc.pin_le = c.pinLe;
    bc.pin_cl = c.pinCl;
    bc.pin_ckv = c.pinCkv;
    bc.bus_width = 8;
    _bus.config(bc);

    _panel.setBus(&_bus);

    auto dc = _panel.config_detail();
    dc.line_padding = c.linePadding;
    if (c.lutQuality && c.lutQualityStep) {
      dc.lut_quality = c.lutQuality;
      dc.lut_quality_step = c.lutQualityStep;
    }
    if (c.lutText && c.lutTextStep) {
      dc.lut_text = c.lutText;
      dc.lut_text_step = c.lutTextStep;
    }
    if (c.lutFast && c.lutFastStep) {
      dc.lut_fast = c.lutFast;
      dc.lut_fast_step = c.lutFastStep;
    }
    if (c.lutFastest && c.lutFastestStep) {
      dc.lut_fastest = c.lutFastest;
      dc.lut_fastest_step = c.lutFastestStep;
    }
    _panel.config_detail(dc);

    auto pc = _panel.config();
    pc.memory_width = pc.panel_width = w;
    pc.memory_height = pc.panel_height = h;
    pc.offset_rotation = 0;
    pc.offset_x = 0;
    pc.offset_y = 0;
    pc.bus_shared = false;
    _panel.config(pc);

    setPanel(&_panel);
  }

  lgfx::Panel_EPD& panel() { return _panel; }

 private:
  FreeInkBusEPD _bus;
  lgfx::Panel_EPD _panel;
};

FreeInkLgfxEpd g_dev;

// Panel_EPD builds its waveform table once (init) and keeps it, with the bank offsets, private.
// An explicit template instantiation may name a private member ([temp.spec] p6 of C++17), which
// is how the two pointers-to-member below are taken without changing the library.
struct LutTableMember {
  using type = uint8_t* lgfx::Panel_EPD::*;
  static inline type ptr = nullptr;
};
struct LutOffsetMember {
  using type = uint8_t (lgfx::Panel_EPD::*)[6];
  static inline type ptr = nullptr;
};
template <typename Member, typename Member::type M>
struct TakeMember {
  static inline const bool taken = (Member::ptr = M, true);
};
template struct TakeMember<LutTableMember, &lgfx::Panel_EPD::_lut_2pixel>;
template struct TakeMember<LutOffsetMember, &lgfx::Panel_EPD::_lut_offset_table>;

// Rewrite bank `mode` of the built table from `lut` (`steps` words), as Panel_EPD::init_intenal()
// builds it: each 256-byte step maps a pair of 4-bit levels to their two 2-bit drives. Only the
// words up to the waveform's 0u end are ever read, so a shorter waveform in a bank built for a
// longer one is complete. The panel must be idle (the caller waits for it).
bool rewriteBank(const lgfx::epd_mode::epd_mode_t mode, const uint32_t* lut, const size_t steps) {
  if (!LutTableMember::ptr || !LutOffsetMember::ptr || !lut) return false;
  lgfx::Panel_EPD& panel = g_dev.panel();
  uint8_t* table = panel.*LutTableMember::ptr;
  if (!table) return false;
  uint8_t* dst = table + (static_cast<size_t>((panel.*LutOffsetMember::ptr)[mode]) << 8);
  for (size_t step = 0; step < steps; ++step) {
    const uint32_t lu = lut[step];
    for (int lv = 0; lv < 256; ++lv) {
      *dst++ = static_cast<uint8_t>((((lu >> ((lv >> 4) << 1)) & 3) << 2) + ((lu >> ((lv & 15) << 1)) & 3));
    }
  }
  return true;
}

// Set from the active config in begin(); see
// LgfxEpdConfig::cleanBankNeedsFreshBackground for the panel property it names.
bool g_cleanBankNeedsFreshBackground = false;

// Whether the fastest slot holds a bank that drives nothing: a single 0u word.
//
// Derived from the config rather than declared by the board, because it IS the
// config -- a board that parks a real waveform there simply does not qualify and
// pays for the fallback in normalizeForCleanBank(). Set in begin().
bool g_noDriveBankAvailable = false;

// Whether the refresh this driver queued last went out through the clean bank.
// g_lastBaseEpdMode is that history already, so this reads it rather than keeping
// a second flag that could disagree with it.
bool lastPushUsedCleanBank();

// Whether the board put a Half waveform in the quality slot (LgfxEpdConfig::lutQuality). Set in
// begin().
bool g_halfBank = false;

// Which LovyanGFX bank each of our three refresh modes goes out under.
//
// Full takes the clean bank and is never downgraded: it is the mode whose purpose
// is to scrub, and a host spends it on exactly the transitions where a
// differential refresh is the wrong answer. Where the panel needs the background
// made fresh first, normalizeForCleanBank() does that without changing which bank
// the refresh itself uses.
//
// Half takes the quality bank when the board fills it (a lighter scrub: after a
// fast refresh it re-drives every pixel through the eraser and its waveform, as
// Full does, but without Full's idle tail and without waiting for the ink; after
// another Half or Full only the pixels that change), and the clean bank otherwise.
lgfx::epd_mode::epd_mode_t epdModeFor(RefreshMode m) {
  switch (m) {
    case RefreshMode::Full:
      return lgfx::epd_mode::epd_text;
    case RefreshMode::Half:
      return g_halfBank ? lgfx::epd_mode::epd_quality : lgfx::epd_mode::epd_text;
    default:
      return lgfx::epd_mode::epd_fast;
  }
}

// 8-bit gray canvas (PSRAM) the panel pushes from, plus the two 1-bpp planes the
// facade streams for grayscale. Allocated once in begin().
lgfx::LGFX_Sprite* g_canvas = nullptr;
uint8_t* g_lsb = nullptr;
uint8_t* g_msb = nullptr;
uint16_t g_w = 0, g_h = 0, g_wb = 0;

// One byte of a 1-bpp frame (bit set = white) as the eight gray pixels it stands for, in memory
// order. Built once in allocCanvas().
uint64_t g_expand[256];

// The 1-bpp frame last handed to the panel (PSRAM), so that a fast refresh can find what changed
// and hand over only that. Not valid until a whole frame has gone out.
uint8_t* g_shown = nullptr;
bool g_shownValid = false;
// A gray overlay has gone to the panel since: the canvas and the panel then hold pixels the 1-bpp
// frame does not describe, and the next refresh sends the whole frame.
bool g_grayPushed = false;
uint32_t g_pushedAt = 0;

constexpr uint8_t kGrayBlack = 0x00, kGrayDark = 0x55, kGrayLight = 0xAA, kGrayWhite = 0xFF;

void allocCanvas(uint16_t w, uint16_t h) {
  g_w = w;
  g_h = h;
  g_wb = w / 8;
  if (!g_canvas) {
    g_canvas = new lgfx::LGFX_Sprite(&g_dev);
    g_canvas->setPsram(true);
    g_canvas->setColorDepth(lgfx::color_depth_t::grayscale_8bit);
    g_canvas->createSprite(w, h);
  }
  const size_t planeBytes = static_cast<size_t>(g_wb) * h;
  for (int v = 0; v < 256; ++v) {
    uint8_t px[8];
    for (int bit = 0; bit < 8; ++bit) px[bit] = (v & (0x80 >> bit)) ? kGrayWhite : kGrayBlack;
    memcpy(&g_expand[v], px, 8);
  }
  if (!g_shown) g_shown = static_cast<uint8_t*>(heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM));
  if (!g_lsb) g_lsb = static_cast<uint8_t*>(heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM));
  if (!g_msb) g_msb = static_cast<uint8_t*>(heap_caps_malloc(planeBytes, MALLOC_CAP_SPIRAM));
}

// Expand rows [y0, y1] of a 1-bpp B/W frame into the 8-bit gray canvas, eight pixels at a time.
void fillCanvasRows(const uint8_t* fb, uint16_t y0, uint16_t y1) {
  if (!g_canvas) return;
  auto* dst = static_cast<uint8_t*>(g_canvas->getBuffer());
  if (!dst) return;
  for (uint16_t y = y0; y <= y1; ++y) {
    const uint8_t* src = fb + static_cast<uint32_t>(y) * g_wb;
    uint8_t* drow = dst + static_cast<uint32_t>(y) * g_w;
    for (uint16_t bx = 0; bx < g_wb; ++bx) memcpy(drow + bx * 8, &g_expand[src[bx]], 8);
  }
}

void fillCanvasBW(const uint8_t* fb) {
  if (g_h) fillCanvasRows(fb, 0, g_h - 1);
}

// Overlay the buffered LSB/MSB planes onto the B/W canvas the base push left
// behind, darkening only the pixels a plane actually selects.
//
// This used to take the base frame as an argument and rebuild every pixel from
// it. That looked reasonable but could not work: displayGray() is handed
// FreeInkDisplay::frameBuffer, and the host's plane dance (clear to 0x00, render
// text-only, copy the plane out, call displayGray) leaves the LAST PLANE there,
// not the page. Ssd1677Driver::displayGray() opens with `(void)fb` -- its planes
// are already in controller RAM and the panel retains the B/W image -- so nothing
// ever noticed that the buffer held a plane. Here it painted the whole background
// black and left only the anti-aliased marks standing.
//
// The canvas already holds the B/W frame from the base push and is not cleared by
// pushSprite(), so it IS the base. Reading it instead of a caller-supplied pointer
// removes the ambiguity rather than relying on the caller to resolve it.
void overlayCanvasGray() {
  g_grayRows = 0;
  if (!g_canvas || !g_lsb || !g_msb) return;
  auto* dst = static_cast<uint8_t*>(g_canvas->getBuffer());
  if (!dst) return;
  for (uint16_t y = 0; y < g_h; ++y) {
    bool grayRow = false;
    const uint8_t* lrow = g_lsb + static_cast<uint32_t>(y) * g_wb;
    const uint8_t* mrow = g_msb + static_cast<uint32_t>(y) * g_wb;
    uint8_t* drow = dst + static_cast<uint32_t>(y) * g_w;
    for (uint16_t bx = 0; bx < g_wb; ++bx) {
      const uint8_t l = lrow[bx], m = mrow[bx];
      if ((l | m) == 0) continue;  // no selector bits in this byte — leave the B/W run alone
      grayRow = true;
      for (uint8_t bit = 0; bit < 8; ++bit) {
        const uint8_t mask = 0x80 >> bit;
        const bool lb = (l & mask) != 0, mb = (m & mask) != 0;
        if (!lb && !mb) continue;
        drow[bx * 8 + bit] = mb && !lb ? kGrayLight : kGrayDark;
      }
    }
    if (grayRow) ++g_grayRows;
  }
}

// The epd_mode of the last base push. Panel_EPD's per-pixel diff keys on the
// epd_mode LUT offset, so the grayscale overlay must be pushed with the SAME mode
// the base used or every pixel is re-driven (a full-screen flash). displayGray()
// used to hardcode epd_fast while display() maps HALF/FULL to epd_text, so any
// page refreshed with those modes flashed when its AA pass ran.
lgfx::epd_mode::epd_mode_t g_lastBaseEpdMode = lgfx::epd_mode::epd_fast;

bool lastPushUsedCleanBank() { return g_lastBaseEpdMode == lgfx::epd_mode::epd_text; }

// [settle]: wait until the panel has finished driving. The scrubbing modes do; a fast refresh
// returns as soon as the panel task has the frame (it keeps its own copy), so the host goes on to
// the next touch and the next frame while the ink is still moving. Whatever touches the panel
// next waits for it first.
void pushCanvas(lgfx::epd_mode::epd_mode_t epdMode, bool settle, bool gray = false) {
  if (!g_canvas) return;
  g_dev.waitDisplay();
  accountInk();
  if (gray) {
    g_grayInkMs = 0;
  } else {
    g_baseInkMs = 0;
  }
  g_inkIsGray = gray;
  g_inkAccounted = false;
  g_inkStartAt = millis();
  g_inkPending = true;
  g_dev.setEpdMode(epdMode);
  const uint32_t from = millis();
  g_canvas->pushSprite(0, 0);  // commits to the panel; Panel_EPD runs the refresh
  freeink_epd_push_ms = millis() - from;
  g_pushedAt = millis();
  if (!settle && !freeink_epd_settle) return;
  g_dev.waitDisplay();
  freeink_epd_drive_ms = millis() - from - freeink_epd_push_ms;
}

// Re-tag every pixel so the clean-bank refresh that follows scrubs the whole
// screen rather than only the ink.
//
// Panel_EPD's epd_text branch skips a pixel that is already requested white under
// that same bank, and `white` embeds the bank's LUT offset -- so the condition is
// cleared for every pixel at once by one full-screen write through ANY OTHER
// bank. Nothing has to reach the glass; only the offset stored in the reserved
// half of _step_framebuf has to change.
//
// That is what makes a no-drive bank the right instrument. blit_dmabuf treats a
// zero LUT entry as "this pixel is finished" -- it loads the reserved request and
// marks the pixel idle instead of driving it -- so a bank that is a single 0u
// word is a complete refresh that takes ONE frame and never touches the ink,
// while still leaving its own offset behind. Measured at 187 ms on an ED047TC2
// against 1239 ms for a full differential refresh, and invisible on the glass.
//
// It has to be epd_fastest rather than epd_quality, even though both slots tend
// to be spare. The fast modes take the flg_fast branch, which writes
// d[0] = s0 - 0x8000 and goes straight to the bank; the others prepend
// lut_eraser, so the pixel would run the eraser's two-frame nudge and then stop
// with nothing driving it home -- a half-inverted screen that never resolves.
//
// A board with no such slot drives the white rail through the differential bank
// instead: a real refresh, so a real cost, but known-good (it is the drive every
// page turn makes) and on the glass it reads as the white flash a scrub is
// expected to open with.
//
// Either way this writes the panel's own buffer and not the canvas, so the frame
// the caller is about to push survives untouched.
void normalizeForCleanBank() {
  if (!g_cleanBankNeedsFreshBackground || !lastPushUsedCleanBank()) return;
  const auto bank = g_noDriveBankAvailable ? lgfx::epd_mode::epd_fastest : lgfx::epd_mode::epd_fast;
  g_dev.waitDisplay();
  g_dev.setEpdMode(bank);
  g_dev.setAutoDisplay(false);
  g_dev.fillScreen(g_dev.color888(255, 255, 255));
  g_dev.setAutoDisplay(true);
  g_dev.display();  // covers the rect fillScreen accumulated
  g_dev.waitDisplay();
  g_lastBaseEpdMode = bank;
}

}  // namespace
#endif  // FREEINK_DRIVER_LGFX_EPD

}  // namespace freeink

// True while a refresh that returned early may still be driving the panel: a host must not put
// the chip to sleep under it. Until the panel task powers the rails down after its last frame
// (with a 5 s bound, should that never be seen).
extern "C" bool freeink_epd_busy() {
#if FREEINK_DRIVER_LGFX_EPD
  return freeink::g_inkPending && millis() - freeink::g_inkStartAt < 5000;
#else
  return false;
#endif
}

namespace freeink {

LgfxEpdDriver::LgfxEpdDriver(const LgfxEpdConfig& cfg) : _cfg(cfg), _driveLevel(cfg.driveStrength) {}

bool LgfxEpdDriver::inkBusy() const { return freeink_epd_busy(); }

bool LgfxEpdDriver::setDriveStrength(const uint8_t level) {
  if (!_cfg.rebuildFastLut || level >= kDriveStrengthLevels) return false;
#if FREEINK_DRIVER_LGFX_EPD
  if (g_begun) g_dev.waitDisplay();  // the panel task reads the table while it drives
  const size_t steps = _cfg.rebuildFastLut(level);
  if (steps > _cfg.lutFastStep) return false;  // longer than the bank: cannot happen with a correct config
  if (g_begun) {
    if (!rewriteBank(lgfx::epd_mode::epd_fast, _cfg.lutFast, steps)) return false;
    if (_cfg.lutFastest == _cfg.lutFast) rewriteBank(lgfx::epd_mode::epd_fastest, _cfg.lutFastest, steps);
  }
#endif
  _driveLevel = level;
  return true;
}

PanelStats LgfxEpdDriver::lastStats() const {
  PanelStats s;
#if FREEINK_DRIVER_LGFX_EPD
  accountInk();
  s.count = freeink_epd_refreshes;
  if (s.count == 0) return s;
  s.mode = static_cast<PanelStatsMode>(freeink_epd_last_mode);
  s.blockedMs = freeink_epd_last_ms;
  s.inkMs = g_lastDisplayPushed ? g_baseInkMs : 0;  // 0 while it is still moving
  s.rowsDriven = freeink_epd_rows;
  s.rowsTotal = g_h;
  s.grayMs = g_grayInkMs;
  s.grayRows = g_grayRows;
#endif
  return s;
}

PanelGeometry LgfxEpdDriver::geometry() const {
  const uint16_t w = BoardConfig::ACTIVE.displayWidth;
  const uint16_t h = BoardConfig::ACTIVE.displayHeight;
  const uint16_t wb = w / 8;
  return {w, h, wb, static_cast<uint32_t>(wb) * h};
}

void LgfxEpdDriver::begin(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  g_hooks = &_cfg.power;
  g_dev.setup(_cfg, BoardConfig::ACTIVE.displayWidth, BoardConfig::ACTIVE.displayHeight);
  g_dev.init();
  g_dev.setRotation(_cfg.rotation);
  g_dev.setEpdMode(lgfx::epd_mode::epd_fast);
  g_cleanBankNeedsFreshBackground = _cfg.cleanBankNeedsFreshBackground;
  g_noDriveBankAvailable = _cfg.lutFastest != nullptr && _cfg.lutFastestStep == 1 && _cfg.lutFastest[0] == 0u;
  g_halfBank = _cfg.lutQuality != nullptr && _cfg.lutQualityStep > 0;
  allocCanvas(BoardConfig::ACTIVE.displayWidth, BoardConfig::ACTIVE.displayHeight);
  g_begun = true;
#endif
}

void LgfxEpdDriver::display(EpdBus& bus, const uint8_t* fb, const uint8_t* prev, RefreshMode mode, bool turnOff) {
  (void)bus;
  (void)prev;
#if FREEINK_DRIVER_LGFX_EPD
  const uint32_t from = millis();
  const auto epdMode = epdModeFor(mode);
  const size_t frameBytes = static_cast<size_t>(g_wb) * g_h;
  // A fast refresh over a frame the panel already has, in the same bank: only what changed.
  const bool differential = epdMode == lgfx::epd_mode::epd_fast && g_lastBaseEpdMode == epdMode && g_shown &&
                            g_shownValid && !g_grayPushed && _cfg.rotation == 0;
  if (differential) {
    int y0 = -1, y1 = -1;
    uint16_t x0 = g_wb, x1 = 0;  // in bytes
    for (uint16_t y = 0; y < g_h; ++y) {
      const uint8_t* now = fb + static_cast<uint32_t>(y) * g_wb;
      const uint8_t* was = g_shown + static_cast<uint32_t>(y) * g_wb;
      if (memcmp(now, was, g_wb) == 0) continue;
      if (y0 < 0) y0 = y;
      y1 = y;
      uint16_t a = 0, b = g_wb - 1;
      while (now[a] == was[a]) ++a;
      while (now[b] == was[b]) --b;
      if (a < x0) x0 = a;
      if (b > x1) x1 = b;
    }
    if (y0 >= 0) {
      fillCanvasRows(fb, static_cast<uint16_t>(y0), static_cast<uint16_t>(y1));
      memcpy(g_shown + static_cast<uint32_t>(y0) * g_wb, fb + static_cast<uint32_t>(y0) * g_wb,
             static_cast<size_t>(y1 - y0 + 1) * g_wb);
      freeink_epd_fill_ms = millis() - from;
      g_dev.waitDisplay();
      g_dev.setClipRect(x0 * 8, y0, (x1 - x0 + 1) * 8, y1 - y0 + 1);
      pushCanvas(epdMode, false);
      g_dev.clearClipRect();
    }
    g_lastDisplayPushed = y0 >= 0;
    freeink_epd_rows = y0 < 0 ? 0 : static_cast<uint32_t>(y1 - y0 + 1);
  } else {
    fillCanvasBW(fb);  // expand the 1-bpp frame into the gray canvas
    if (g_shown) {
      memcpy(g_shown, fb, frameBytes);
      g_shownValid = true;
    }
    g_grayPushed = false;
    freeink_epd_fill_ms = millis() - from;
    if (epdMode == lgfx::epd_mode::epd_text) normalizeForCleanBank();
    g_lastBaseEpdMode = epdMode;
    pushCanvas(g_lastBaseEpdMode, epdMode == lgfx::epd_mode::epd_text);
    g_lastDisplayPushed = true;
    freeink_epd_rows = g_h;
  }
  if (turnOff) {
    g_dev.waitDisplay();
    g_dev.sleep();
  }
  freeink_epd_last_ms = millis() - from;
  freeink_epd_done_at = millis();
  freeink_epd_cpu_mhz = getCpuFrequencyMhz();
  freeink_epd_last_mode = static_cast<uint32_t>(mode);
  freeink_epd_refreshes++;
#else
  (void)fb;
  (void)mode;
  (void)turnOff;
#endif
}

void LgfxEpdDriver::copyGrayscaleLsb(EpdBus& bus, const uint8_t* lsb) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  if (g_lsb && lsb) memcpy(g_lsb, lsb, static_cast<size_t>(g_wb) * g_h);
#else
  (void)lsb;
#endif
}

void LgfxEpdDriver::copyGrayscaleMsb(EpdBus& bus, const uint8_t* msb) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  if (g_msb && msb) memcpy(g_msb, msb, static_cast<size_t>(g_wb) * g_h);
#else
  (void)msb;
#endif
}

void LgfxEpdDriver::writeGrayscalePlaneStrip(EpdBus& bus, GrayPlane plane, const uint8_t* rows, uint16_t yStart,
                                             uint16_t numRows) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  uint8_t* dstPlane = (plane == GrayPlane::Lsb) ? g_lsb : g_msb;
  if (!dstPlane || !rows) return;
  const uint32_t offset = static_cast<uint32_t>(yStart) * g_wb;
  memcpy(dstPlane + offset, rows, static_cast<size_t>(numRows) * g_wb);
#else
  (void)plane;
  (void)rows;
  (void)yStart;
  (void)numRows;
#endif
}

void LgfxEpdDriver::displayGray(EpdBus& bus, const uint8_t* fb, bool turnOff, const unsigned char* lut,
                                bool factoryMode) {
  (void)bus;
  (void)lut;
  (void)factoryMode;
#if FREEINK_DRIVER_LGFX_EPD
  (void)fb;             // the canvas from the base push IS the base; see overlayCanvasGray()
  overlayCanvasGray();  // darken only the pixels the planes select
  // Same mode as the B/W base push, and now actually the same: Panel_EPD's
  // per-pixel diff keys on the epd_mode LUT offset, so switching modes here
  // re-drives every pixel (full-screen flash). This was hardcoded to epd_fast
  // while display() maps HALF/FULL to epd_text, so a page refreshed with either
  // of those flashed when its AA pass ran.
  g_grayPushed = true;
  pushCanvas(g_lastBaseEpdMode, g_lastBaseEpdMode == lgfx::epd_mode::epd_text, true);
  if (turnOff) {
    g_dev.waitDisplay();
    g_dev.sleep();
  }
#else
  (void)fb;
  (void)turnOff;
#endif
}

void LgfxEpdDriver::cleanupGrayscaleBuffers(EpdBus& bus, const uint8_t* bw) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  if (!bw) return;
  fillCanvasBW(bw);
  g_grayPushed = true;  // the panel still shows the overlay this just took off the canvas
#else
  (void)bw;
#endif
}

void LgfxEpdDriver::deepSleep(EpdBus& bus) {
  (void)bus;
#if FREEINK_DRIVER_LGFX_EPD
  g_dev.waitDisplay();
  g_dev.sleep();
  g_shownValid = false;
#endif
}

// Per-board config injection. This driver has NO universal default — the bus pins
// and power hooks are entirely board-specific — so a LilyGo-class board defines
// `const LgfxEpdConfig& yourConfig();` in namespace freeink and builds with
// -DFREEINK_LGFX_EPD_CONFIG=yourConfig. The SDK's board-support libraries provide
// the default configs for FREEINK_DEVICE_LILYGO (BoardT5S3) and
// FREEINK_DEVICE_PAPERS3 (BoardPaperS3) builds.
#if FREEINK_DEVICE_LILYGO
const LgfxEpdConfig& lilygoT5S3LgfxConfig();
PanelDriver& lgfxEpdDriver() {
  static LgfxEpdDriver instance(lilygoT5S3LgfxConfig());
  return instance;
}
#elif FREEINK_DEVICE_PAPERS3 && !defined(FREEINK_LGFX_EPD_CONFIG)
const LgfxEpdConfig& m5PaperS3LgfxConfig();
PanelDriver& lgfxEpdDriver() {
  static LgfxEpdDriver instance(m5PaperS3LgfxConfig());
  return instance;
}
#elif defined(FREEINK_LGFX_EPD_CONFIG)
const LgfxEpdConfig& FREEINK_LGFX_EPD_CONFIG();
PanelDriver& lgfxEpdDriver() {
  static LgfxEpdDriver instance(FREEINK_LGFX_EPD_CONFIG());
  return instance;
}
#elif FREEINK_DRIVER_LGFX_EPD
#error "FREEINK_DRIVER_LGFX_EPD requires a board config: define `const LgfxEpdConfig& yourConfig();` in namespace freeink and build with -DFREEINK_LGFX_EPD_CONFIG=yourConfig"
#else
// Driver not selected in this build: provide a stub so the accessor still links if
// referenced. Never called (the facade only selects it under FREEINK_DRIVER_LGFX_EPD).
PanelDriver& lgfxEpdDriver() {
  static const LgfxEpdConfig kNone = {};
  static LgfxEpdDriver instance(kNone);
  return instance;
}
#endif

}  // namespace freeink
