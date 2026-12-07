#pragma once

// FreeInk SDK — panel tuning and refresh statistics.
//
// Optional per-driver knobs a host can offer as settings, and figures about the
// last refresh it can print to measure them. Drivers that have neither keep the
// PanelDriver defaults (unsupported, empty stats).
//
// Hosts that also build against an SDK without this header test the macro.

#include <stdint.h>

#define FREEINK_DISPLAY_TUNING 1

namespace freeink {

// How hard an ordinary (fast) refresh drives a changed pixel.
enum class DriveStrength : uint8_t { Quick = 0, Normal = 1, Deep = 2 };
constexpr uint8_t kDriveStrengthLevels = 3;
// How far a grayscale (text smoothing) pass moves its pixels: Light .. Strongest.
constexpr uint8_t kGrayStrengthLevels = 4;

// What the last refresh was.
enum class PanelStatsMode : uint8_t { Full = 0, Half = 1, Fast = 2, Window = 3, None = 0xFF };

struct PanelStats {
  uint32_t count = 0;  // B/W refreshes the driver has done since boot
  PanelStatsMode mode = PanelStatsMode::None;
  uint32_t blockedMs = 0;   // how long the last refresh held the caller
  uint32_t inkMs = 0;       // how long its ink moved (= blockedMs on blocking panels; 0 while still moving)
  uint32_t rowsDriven = 0;  // rows it drove (0 when not known)
  uint32_t rowsTotal = 0;   // rows the panel has
  uint32_t grayMs = 0;      // the last grayscale pass
  uint32_t grayRows = 0;    // rows it drove
};

}  // namespace freeink
