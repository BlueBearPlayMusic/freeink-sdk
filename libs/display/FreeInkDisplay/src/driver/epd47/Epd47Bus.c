// Row-level ED047TC1 bus for the LilyGo T5 4.7" S3; see Epd47Bus.h.
#include <sdkconfig.h>

#if defined(FREEINK_DEVICE_T547) && FREEINK_DEVICE_T547 && defined(CONFIG_IDF_TARGET_ESP32S3)

#include "Epd47Bus.h"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_err.h>
#include <esp_lcd_panel_io.h>
#include <freertos/FreeRTOS.h>
#include <soc/gpio_struct.h>
#include <string.h>
#include <xtensa/core-macros.h>

// --- pins (LilyGo-EPD47 src/ed047tc1.h, CONFIG_IDF_TARGET_ESP32S3) ------------
#define CFG_DATA GPIO_NUM_13
#define CFG_CLK GPIO_NUM_12
#define CFG_STR GPIO_NUM_0
#define CKV GPIO_NUM_38
#define STH GPIO_NUM_40
#define CKH GPIO_NUM_41
#define D0 GPIO_NUM_8
#define D1 GPIO_NUM_1
#define D2 GPIO_NUM_2
#define D3 GPIO_NUM_3
#define D4 GPIO_NUM_4
#define D5 GPIO_NUM_5
#define D6 GPIO_NUM_6
#define D7 GPIO_NUM_7

// The vendor pads every row with 32 dummy pixels (8 bytes) of timing headroom.
#define ROW_TX_BYTES (EPD47_ROW_BYTES + 8)

typedef struct {
  bool ep_latch_enable : 1;
  bool power_disable : 1;
  bool pos_power_enable : 1;
  bool neg_power_enable : 1;
  bool ep_stv : 1;
  bool ep_scan_direction : 1;
  bool ep_mode : 1;
  bool ep_output_enable : 1;
} config_register_t;

static config_register_t s_cfg;
static esp_lcd_panel_io_handle_t s_io = NULL;
static volatile bool s_txDone = true;
static bool s_busUp = false;

// DMA source for the row being sent. Internal RAM (DMA-capable), written only
// while the bus is idle.
static DRAM_ATTR uint8_t s_txRow[ROW_TX_BYTES];

static inline void IRAM_ATTR gpioHi(gpio_num_t g) { GPIO.out_w1ts = (1UL << g); }
static inline void IRAM_ATTR gpioLo(gpio_num_t g) { GPIO.out_w1tc = (1UL << g); }

// CFG_STR is GPIO0, the BOOT key. It is driven only between epd47_power_on() and
// epd47_power_off(); the rest of the time it is an input with a pull-up, which
// keeps the 4094 strobe high (its outputs follow a shift register that no longer
// clocks) and lets InputManager read the key.
static void strobeDrive(void) {
  gpioHi(CFG_STR);
  gpio_set_direction(CFG_STR, GPIO_MODE_OUTPUT);
}

static void strobeRelease(void) {
  gpio_set_direction(CFG_STR, GPIO_MODE_INPUT);
  gpio_set_pull_mode(CFG_STR, GPIO_PULLUP_ONLY);
}

static void IRAM_ATTR pushCfgBit(bool bit) {
  gpioLo(CFG_CLK);
  if (bit)
    gpioHi(CFG_DATA);
  else
    gpioLo(CFG_DATA);
  gpioHi(CFG_CLK);
}

static void IRAM_ATTR pushCfg(const config_register_t* c) {
  gpioLo(CFG_STR);
  // Shifted in reverse order: the first bit out lands on the last 4094 output.
  pushCfgBit(c->ep_output_enable);
  pushCfgBit(c->ep_mode);
  pushCfgBit(c->ep_scan_direction);
  pushCfgBit(c->ep_stv);
  pushCfgBit(c->neg_power_enable);
  pushCfgBit(c->pos_power_enable);
  pushCfgBit(c->power_disable);
  pushCfgBit(c->ep_latch_enable);
  gpioHi(CFG_STR);
}

// Wrap-safe busy wait in CPU cycles (240 MHz).
static void IRAM_ATTR busyDelay(uint32_t cycles) {
  const uint32_t start = XTHAL_GET_CCOUNT();
  while ((uint32_t)(XTHAL_GET_CCOUNT() - start) < cycles) {
  }
}

// CKV (GPIO38) is pulsed by the CPU, timed on the cycle counter, in 0.1 us ticks
// (24 cycles at 240 MHz). The vendor used RMT, but IDF 5's RMT TX driver queues
// pulses four deep at a cost of ~150 us each, so the gate fell behind the row
// latch and a frame took 110 ms; IDF 4's driver waited for each pulse. The pulse
// runs while the LCD DMA shifts the next row in, so a row costs max(tx, pulse).
#define TICK_CYCLES 24
static inline void IRAM_ATTR ckvHi(void) { GPIO.out1_w1ts.val = (1UL << (CKV - 32)); }
static inline void IRAM_ATTR ckvLo(void) { GPIO.out1_w1tc.val = (1UL << (CKV - 32)); }

static void IRAM_ATTR pulseCkvTicks(uint16_t highTicks, uint16_t lowTicks) {
  // The vendor treated a zero high time as "high for the low time, then low".
  const uint32_t high = highTicks > 0 ? highTicks : lowTicks;
  const uint32_t low = highTicks > 0 ? (lowTicks > 0 ? lowTicks : 1) : 1;
  ckvHi();
  busyDelay(high * TICK_CYCLES);
  ckvLo();
  busyDelay(low * TICK_CYCLES);
}

static void pulseCkvUs(uint16_t highUs, uint16_t lowUs) { pulseCkvTicks(10 * highUs, 10 * lowUs); }

static bool IRAM_ATTR onTxDone(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t* ev, void* ctx) {
  (void)io;
  (void)ev;
  (void)ctx;
  s_txDone = true;
  return false;
}

static inline void waitTx(void) {
  while (!s_txDone) {
  }
}

static void initI80(void) {
  esp_lcd_i80_bus_handle_t bus = NULL;
  const esp_lcd_i80_bus_config_t busCfg = {
      .dc_gpio_num = STH,
      .wr_gpio_num = CKH,
      .clk_src = LCD_CLK_SRC_DEFAULT,
      // The vendor's byte-lane order: it pairs with the 2-bit pixel packing.
      .data_gpio_nums = {D6, D7, D4, D5, D2, D3, D0, D1},
      .bus_width = 8,
      .max_transfer_bytes = ROW_TX_BYTES,
  };
  ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&busCfg, &bus));
  const esp_lcd_panel_io_i80_config_t ioCfg = {
      .cs_gpio_num = -1,
      .pclk_hz = 10 * 1000 * 1000,
      .trans_queue_depth = 10,
      .on_color_trans_done = onTxDone,
      .user_ctx = NULL,
      .lcd_cmd_bits = 10,
      .lcd_param_bits = 0,
      .dc_levels =
          {
              .dc_idle_level = 0,
              .dc_cmd_level = 1,
              .dc_dummy_level = 0,
              .dc_data_level = 0,
          },
  };
  ESP_ERROR_CHECK(esp_lcd_new_panel_io_i80(bus, &ioCfg, &s_io));
}

static void initCkv(void) {
  gpio_reset_pin(CKV);
  gpio_set_direction(CKV, GPIO_MODE_OUTPUT);
  ckvLo();
}

void epd47_bus_init(void) {
  s_cfg.ep_latch_enable = false;
  s_cfg.power_disable = true;
  s_cfg.pos_power_enable = false;
  s_cfg.neg_power_enable = false;
  s_cfg.ep_stv = true;
  s_cfg.ep_scan_direction = true;
  s_cfg.ep_mode = false;
  s_cfg.ep_output_enable = false;

  gpio_reset_pin(CFG_DATA);
  gpio_reset_pin(CFG_CLK);
  gpio_reset_pin(CFG_STR);
  gpio_set_direction(CFG_DATA, GPIO_MODE_OUTPUT);
  gpio_set_direction(CFG_CLK, GPIO_MODE_OUTPUT);
  gpio_set_direction(CFG_STR, GPIO_MODE_OUTPUT);
  gpioLo(CFG_STR);
  pushCfg(&s_cfg);
  strobeRelease();

  if (!s_busUp) {
    memset(s_txRow, 0, sizeof(s_txRow));
    initI80();
    initCkv();
    s_busUp = true;
  }
}

void epd47_power_on(void) {
  strobeDrive();
  s_cfg.ep_scan_direction = true;
  s_cfg.power_disable = false;
  pushCfg(&s_cfg);
  busyDelay(100 * 240);
  s_cfg.neg_power_enable = true;
  pushCfg(&s_cfg);
  busyDelay(500 * 240);
  s_cfg.pos_power_enable = true;
  pushCfg(&s_cfg);
  busyDelay(100 * 240);
  s_cfg.ep_stv = true;
  pushCfg(&s_cfg);
}

void epd47_power_off(void) {
  s_cfg.pos_power_enable = false;
  pushCfg(&s_cfg);
  busyDelay(10 * 240);
  s_cfg.neg_power_enable = false;
  pushCfg(&s_cfg);
  busyDelay(100 * 240);
  s_cfg.power_disable = true;
  pushCfg(&s_cfg);
  s_cfg.ep_stv = false;
  pushCfg(&s_cfg);
  strobeRelease();
}

void epd47_bus_sleep(void) {
  strobeDrive();
  memset(&s_cfg, 0, sizeof(s_cfg));
  pushCfg(&s_cfg);
  strobeRelease();
}

void epd47_start_frame(void) {
  waitTx();
  s_cfg.ep_mode = true;
  pushCfg(&s_cfg);
  pulseCkvUs(1, 1);
  // Timing-sensitive (vendor note). The vendor started this 10 us CKV pulse
  // without waiting and raised STV while it was still high, so STV is low at the
  // rising edge only and high again by the falling edge; keep that overlap.
  s_cfg.ep_stv = false;
  pushCfg(&s_cfg);
  busyDelay(240);
  ckvHi();
  busyDelay(3 * 240);
  s_cfg.ep_stv = true;
  pushCfg(&s_cfg);
  busyDelay(7 * 240);
  ckvLo();
  busyDelay(10 * 240);
  pulseCkvUs(0, 10);
  s_cfg.ep_output_enable = true;
  pushCfg(&s_cfg);
  pulseCkvUs(1, 1);
}

static inline void latchRow(void) {
  s_cfg.ep_latch_enable = true;
  pushCfg(&s_cfg);
  s_cfg.ep_latch_enable = false;
  pushCfg(&s_cfg);
}

void IRAM_ATTR epd47_output_row(const uint8_t* row, uint32_t ckvTicks) {
  waitTx();
  memcpy(s_txRow, row, EPD47_ROW_BYTES);
  latchRow();
  s_txDone = false;
  esp_lcd_panel_io_tx_color(s_io, 0, s_txRow, ROW_TX_BYTES);
  pulseCkvTicks((uint16_t)ckvTicks, 50);
}

void IRAM_ATTR epd47_skip_row(void) {
  // OC4 maximum CKV frequency is 200 kHz (vendor note).
  pulseCkvTicks(45, 5);
}

void epd47_end_frame(void) {
  waitTx();
  s_cfg.ep_output_enable = false;
  pushCfg(&s_cfg);
  s_cfg.ep_mode = false;
  pushCfg(&s_cfg);
  pulseCkvUs(1, 1);
  pulseCkvUs(1, 1);
}

void epd47_bench(uint32_t out[4]) {
  static DRAM_ATTR uint8_t zero[EPD47_ROW_BYTES];
  uint32_t wait = 0, queue = 0, pulse = 0;
  const uint32_t frameStart = XTHAL_GET_CCOUNT();
  epd47_start_frame();
  for (int y = 0; y <= EPD47_HEIGHT; ++y) {
    uint32_t t0 = XTHAL_GET_CCOUNT();
    waitTx();
    uint32_t t1 = XTHAL_GET_CCOUNT();
    memcpy(s_txRow, zero, EPD47_ROW_BYTES);
    latchRow();
    s_txDone = false;
    esp_lcd_panel_io_tx_color(s_io, 0, s_txRow, ROW_TX_BYTES);
    uint32_t t2 = XTHAL_GET_CCOUNT();
    pulseCkvTicks(150, 50);
    uint32_t t3 = XTHAL_GET_CCOUNT();
    wait += t1 - t0;
    queue += t2 - t1;
    pulse += t3 - t2;
  }
  epd47_end_frame();
  out[0] = wait / 240;
  out[1] = queue / 240;
  out[2] = pulse / 240;
  out[3] = (XTHAL_GET_CCOUNT() - frameStart) / 240;
}

#endif  // FREEINK_DEVICE_T547 && ESP32-S3
