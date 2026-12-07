#include <BoardT5S3.h>
#include <LgfxEpdConfig.h>
#include <Preferences.h>
#include <Wire.h>

namespace {

constexpr int kDefaultVcomMv = -1600;
constexpr uint8_t kTpsRegEnable = 0x01;
constexpr uint8_t kTpsRegVcom = 0x03;
constexpr uint8_t kTpsRegPowerGood = 0x0F;
constexpr uint8_t kTpsEnableOutputs = 0x3F;

#define LUT_MAKE(d0, d1, d2, d3, d4, d5, d6, d7, d8, d9, da, db, dc, dd, de, df) \
  (uint32_t)((d0 << 0) | (d1 << 2) | (d2 << 4) | (d3 << 6) | (d4 << 8) | (d5 << 10) | (d6 << 12) | \
             (d7 << 14) | (d8 << 16) | (d9 << 18) | (da << 20) | (db << 22) | (dc << 24) | \
             (dd << 26) | (de << 28) | (df << 30))

// Single waveform for BOTH the B/W base push and the AA gray overlay push.
// Panel_EPD's per-pixel diff embeds the epd_mode LUT offset in the stored
// value, so alternating modes between the two pushes of a page turn defeats
// the diff and re-drives the whole screen — the LovyanGFX default lut_fast
// then flashes every white pixel black for two frames (the full-screen black
// "swipe"). Using one LUT under one mode keeps unchanged pixels skipped.
// Columns 0/15 carry the default lut_fast drive (changed B/W text pixels);
// columns 1-6 / 9-14 carry the AA nudge for the gray levels AA produces.
constexpr uint32_t kFastLut[] = {
    LUT_MAKE(2, 1, 1, 1, 1, 1, 1, 3, 3, 2, 2, 2, 2, 2, 2, 1),
    LUT_MAKE(2, 3, 1, 1, 1, 1, 3, 3, 3, 3, 2, 2, 2, 2, 3, 1),
    LUT_MAKE(1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2),
    LUT_MAKE(1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2),
    LUT_MAKE(1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2),
    LUT_MAKE(1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2),
    LUT_MAKE(1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2),
    LUT_MAKE(1, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2),
    ~0u,
    0u,
};

// Half refresh (the quality slot; LgfxEpdDriver::epdModeFor): LovyanGFX's own clean waveform
// (lut_text, which Full uses) without its sixteen closing frames that drive nothing. The pixels
// it drives get the same pulses as under Full; Half just ends sooner and does not wait for them.
constexpr uint32_t kHalfLut[] = {
    LUT_MAKE(2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1),
    LUT_MAKE(2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1),
    LUT_MAKE(2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1),
    LUT_MAKE(2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 2, 2, 2, 1),
    LUT_MAKE(2, 2, 2, 2, 1, 2, 2, 2, 2, 2, 2, 1, 2, 2, 2, 1),
    LUT_MAKE(1, 2, 2, 1, 1, 1, 1, 1, 3, 3, 1, 1, 3, 3, 1, 2),
    LUT_MAKE(1, 3, 3, 1, 1, 1, 1, 3, 3, 1, 1, 1, 1, 3, 1, 2),
    LUT_MAKE(1, 3, 3, 1, 2, 2, 1, 1, 1, 1, 2, 1, 1, 1, 1, 2),
    LUT_MAKE(3, 1, 3, 2, 2, 2, 1, 1, 1, 2, 2, 1, 1, 1, 2, 3),
    LUT_MAKE(1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2),
    LUT_MAKE(1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2),
    LUT_MAKE(1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 3, 3, 3, 3, 2),
    ~0u,
    0u,
};

#undef LUT_MAKE

// The waveform for a chosen ink strength, built from kFastLut: its first two frames (which
// carry the gray nudges) and then as many plain drive frames as the strength asks for. Quick also
// turns the second frame of a black or white pixel from the opposing pre-pulse into drive, as
// LovyanGFX's own fastest waveform has it, so that five frames still reach the rail.
//
// The panel builds its banks once, sized by the config's step count, so that count is the longest
// waveform's (Deep) and a shorter one is padded with 0u; LgfxEpdDriver::setDriveStrength rewrites
// the bank from g_lut when the level changes (rebuildLut).
constexpr uint8_t kDriveFrames[] = {3, 6, 9};
constexpr size_t kMaxLutSteps = 2 + 9 + 2;
uint32_t g_lut[16];
static_assert(kMaxLutSteps <= sizeof(g_lut) / sizeof(g_lut[0]), "g_lut holds the Deep waveform");

size_t buildLut(const uint8_t strength) {
  for (uint32_t& word : g_lut) word = 0u;
  size_t n = 0;
  g_lut[n++] = kFastLut[0];
  uint32_t second = kFastLut[1];
  if (strength == 0) second = (second & ~(0x3u | (0x3u << 30))) | 1u | (2u << 30);
  g_lut[n++] = second;
  for (uint8_t i = 0; i < kDriveFrames[strength]; ++i) g_lut[n++] = kFastLut[2];
  g_lut[n++] = ~0u;
  g_lut[n++] = 0u;
  return n;
}

// LgfxEpdConfig::rebuildFastLut: the waveform for `strength`, kept in the board's store too, which
// is what the panel starts with after a restart.
size_t rebuildLut(uint8_t strength) {
  if (strength > 2) strength = 1;
  const size_t n = buildLut(strength);
  if (BoardT5S3::inkStrength() != strength) BoardT5S3::setInkStrength(strength);
  return n;
}

bool writeTpsRegister(uint8_t reg, const uint8_t* data, size_t len) {
  BoardT5S3::ScopedI2CLock lock;
  Wire.beginTransmission(T5S3_TPS65185_ADDR);
  Wire.write(reg);
  if (data && len) Wire.write(data, len);
  return Wire.endTransmission() == 0;
}

bool writeTpsRegister8(uint8_t reg, uint8_t value) { return writeTpsRegister(reg, &value, 1); }

bool readTpsRegister(uint8_t reg, uint8_t* data, size_t len) {
  if (!data || !len) return false;
  BoardT5S3::ScopedI2CLock lock;
  Wire.beginTransmission(T5S3_TPS65185_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  const uint8_t want = static_cast<uint8_t>(len);
  if (Wire.requestFrom(static_cast<uint8_t>(T5S3_TPS65185_ADDR), want) != want) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < len; ++i) data[i] = Wire.read();
  return true;
}

bool waitForPcaPinHigh(uint8_t pin, uint32_t timeoutMs) {
  const uint32_t start = millis();
  bool high = false;
  while (millis() - start < timeoutMs) {
    if (BoardT5S3::readPca9535Pin(pin, &high) && high) return true;
    delay(1);
  }
  return false;
}

bool waitForTpsReady(uint32_t timeoutMs) {
  const uint32_t start = millis();
  uint8_t powerGood = 0;
  while (millis() - start < timeoutMs) {
    if (readTpsRegister(kTpsRegPowerGood, &powerGood, 1) && (powerGood & 0xFA) == 0xFA) return true;
    delay(1);
  }
  return false;
}

bool prepareEpdPower() {
  // Deselect the SX1262 before the EPD bus is built, and do it here rather than
  // anywhere else, because this hook is the last thing that runs before
  // Bus_EPD::init() (LgfxEpdDriver.cpp, FreeInkBusEPD::init()).
  //
  // pinPwr below is T5S3_LORA_CS (GPIO46) and has to stay a real GPIO: it is
  // handed to the i80 driver as dc_gpio_num, and the IDF rejects a negative one
  // (esp_lcd_panel_io_i80.c, lcd_i80_bus_configure_gpio). GPIO46 is also the
  // LoRa radio's NSS, on the same SPI bus as the SD card. Bus_EPD::init() then
  // makes it an output with lgfx::pinMode(), which does NOT write a level
  // (common.cpp, the gpio_hi() there is guarded to non-output modes), so the pin
  // keeps whatever the output register held -- 0 out of reset. That asserts the
  // radio's chip select for the whole run, and measured on hardware 2026-09-03
  // the SD card is unreadable whenever the radio is selected while its supply
  // rail is off.
  //
  // Writing the level here survives, for the same reason the bug exists: nothing
  // downstream sets it. Between the i80 bus setup and the pinMode that hands the
  // pad back to plain GPIO out, the peripheral drives DC on it for a few
  // microseconds, and that is the one window this does not cover.
  pinMode(T5S3_LORA_CS, OUTPUT);
  digitalWrite(T5S3_LORA_CS, HIGH);

  pinMode(EP_STV, OUTPUT);
  digitalWrite(EP_STV, LOW);

  bool ok = true;
  ok &= BoardT5S3::setPca9535PinMode(PCA9535_IO10_EP_OE, OUTPUT);
  ok &= BoardT5S3::setPca9535PinMode(PCA9535_IO11_EP_MODE, OUTPUT);
  ok &= BoardT5S3::setPca9535PinMode(PCA9535_IO13_TPS_PWRUP, OUTPUT);
  ok &= BoardT5S3::setPca9535PinMode(PCA9535_IO14_VCOM_CTRL, OUTPUT);
  ok &= BoardT5S3::setPca9535PinMode(PCA9535_IO15_TPS_WAKEUP, OUTPUT);
  ok &= BoardT5S3::setPca9535PinMode(PCA9535_IO16_TPS_PWR_GOOD, INPUT);
  ok &= BoardT5S3::setPca9535PinMode(PCA9535_IO17_TPS_INT, INPUT);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO10_EP_OE, false);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO11_EP_MODE, false);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO13_TPS_PWRUP, false);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO14_VCOM_CTRL, false);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO15_TPS_WAKEUP, false);
  return ok;
}

void epdPowerOff() {
  BoardT5S3::writePca9535Pin(PCA9535_IO10_EP_OE, false);
  BoardT5S3::writePca9535Pin(PCA9535_IO11_EP_MODE, false);
  BoardT5S3::writePca9535Pin(PCA9535_IO13_TPS_PWRUP, false);
  BoardT5S3::writePca9535Pin(PCA9535_IO14_VCOM_CTRL, false);
  delay(1);
  BoardT5S3::writePca9535Pin(PCA9535_IO15_TPS_WAKEUP, false);
  digitalWrite(EP_STV, LOW);
}

bool epdPowerOn() {
  digitalWrite(EP_STV, HIGH);

  bool ok = true;
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO10_EP_OE, true);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO11_EP_MODE, true);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO15_TPS_WAKEUP, true);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO13_TPS_PWRUP, true);
  ok &= BoardT5S3::writePca9535Pin(PCA9535_IO14_VCOM_CTRL, true);
  if (!ok) {
    epdPowerOff();
    return false;
  }

  delay(1);
  if (!waitForPcaPinHigh(PCA9535_IO16_TPS_PWR_GOOD, 400)) {
    epdPowerOff();
    return false;
  }
  if (!writeTpsRegister8(kTpsRegEnable, kTpsEnableOutputs)) {
    epdPowerOff();
    return false;
  }

  const uint16_t vcom = static_cast<uint16_t>(-kDefaultVcomMv / 10);
  const uint8_t vcomBytes[2] = {static_cast<uint8_t>(vcom & 0xFF), static_cast<uint8_t>(vcom >> 8)};
  if (!writeTpsRegister(kTpsRegVcom, vcomBytes, sizeof(vcomBytes))) {
    epdPowerOff();
    return false;
  }
  if (!waitForTpsReady(400)) {
    epdPowerOff();
    return false;
  }
  return true;
}

}  // namespace

namespace freeink {

const LgfxEpdConfig& lilygoT5S3LgfxConfig() {
  static const uint8_t bootStrength = BoardT5S3::inkStrength();
  static const size_t lutSteps = buildLut(bootStrength);
  (void)lutSteps;
  static const LgfxEpdConfig cfg = {
      {EP_D0, EP_D1, EP_D2, EP_D3, EP_D4, EP_D5, EP_D6, EP_D7},
      EP_STH,
      EP_STV,
      // pinOe: -1, not a dummy pin. This panel's real output-enable is
      // PCA9535_IO10_EP_OE, driven by the hooks above, so LovyanGFX needs no OE
      // of its own. It used to carry T5S3_LORA_CS as a placeholder, which put
      // the LoRa radio's chip select on an EPD pin. lgfx tolerates -1: pinMode()
      // returns early for a pin past GPIO_NUM_MAX and gpio_hi/gpio_lo are
      // guarded on pin >= 0.
      -1,
      EP_LEH,
      EP_CKH,
      EP_CKV,
      // pinPwr: still T5S3_LORA_CS and it has to be, because this one reaches
      // the i80 driver as dc_gpio_num and a negative value is rejected. There is
      // no free GPIO on this board to give it instead. prepareEpdPower() above
      // deselects it before the bus is built, which is what makes it harmless.
      T5S3_LORA_CS,
      16000000,
      8,
      0,
      {&prepareEpdPower, &epdPowerOn, &epdPowerOff},
      kHalfLut,
      sizeof(kHalfLut) / sizeof(kHalfLut[0]),
      nullptr,
      0,
      g_lut,
      kMaxLutSteps,
      g_lut,
      kMaxLutSteps,
      false,
      &rebuildLut,
      bootStrength,
  };
  return cfg;
}

}  // namespace freeink

namespace BoardT5S3 {

uint8_t inkStrength() {
  Preferences store;
  store.begin("t5s3", true);
  const uint8_t value = store.getUChar("ink", 1);
  store.end();
  return value > 2 ? 1 : value;
}

void setInkStrength(const uint8_t strength) {
  Preferences store;
  store.begin("t5s3", false);
  store.putUChar("ink", strength > 2 ? 1 : strength);
  store.end();
}

}  // namespace BoardT5S3
