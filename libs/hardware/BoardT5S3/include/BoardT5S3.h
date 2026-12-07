#pragma once

#include <Arduino.h>

#include "BoardT5S3Pins.h"

namespace BoardT5S3 {

class ScopedI2CLock {
 public:
  ScopedI2CLock();
  ~ScopedI2CLock();

  ScopedI2CLock(const ScopedI2CLock&) = delete;
  ScopedI2CLock& operator=(const ScopedI2CLock&) = delete;

 private:
  bool locked_ = false;
};

void begin();
void beginI2C();
void prepareSdBus();
void disableGpsLora();
bool pca9535Present();
bool readPca9535Pin(uint8_t pin, bool* high);
bool writePca9535Pin(uint8_t pin, bool high);
bool setPca9535PinMode(uint8_t pin, uint8_t mode);
bool readButton();

// How long the panel drives a changed pixel on an ordinary (fast) refresh: 0 = quick (5 frames,
// lighter blacks), 1 = normal (8), 2 = deep (11, the blackest and slowest). Kept in the board's
// flash, which is the level the panel starts with; HalDisplay::setDriveStrength changes it at
// run time (LgfxEpdDriver::setDriveStrength, which saves it here too).
uint8_t inkStrength();
void setInkStrength(uint8_t strength);

}  // namespace BoardT5S3
