#pragma once

// Row-level bus for the ED047TC1 on the LilyGo T5 4.7" S3 (H752).
//
// Taken from LilyGo-EPD47 (src/ed047tc1.c, i2s_data_bus.c, rmt_pulse.c; GPL-3.0,
// itself derived from vroland/epdiy) and cut down to the S3 + IDF 5 path:
//   - the 8-bit source data goes out over the S3 LCD (i80) peripheral, STH as DC
//     and CKH as WR;
//   - CKV (the gate clock) is a CPU-timed GPIO pulse (the vendor used RMT);
//   - OE / MODE / STV / LE / scan direction and the three rail enables are bits of
//     a 74HCT4094 clocked from CFG_DATA13 / CFG_CLK12 / CFG_STR0.
//
// Changes from the vendor code: CKV is pulsed by the CPU (IDF 5's RMT driver let
// the gate fall rows behind the latch), the cycle-count delay is wrap-safe, and a
// row is copied into the DMA buffer only after the previous row has left it
// (epd47_output_row takes the row instead of exposing the buffer).
//
// A row is EPD47_ROW_BYTES of 2-bit pixel codes (01 = drive dark, 10 = drive
// light, 00 = leave), 960 pixels laid out as the vendor's calc_epd_input_1bpp
// produces them; Epd47Driver builds them.

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EPD47_WIDTH 960
#define EPD47_HEIGHT 540
#define EPD47_ROW_BYTES (EPD47_WIDTH / 4)

// Pins, panel off. Safe to call again after epd47_bus_sleep().
void epd47_bus_init(void);
// Rails up (negative first, as the vendor sequence) / down.
void epd47_power_on(void);
void epd47_power_off(void);
// Every shift-register output low, for deep sleep.
void epd47_bus_sleep(void);

void epd47_start_frame(void);
// Latch the previously sent row, clock the gate for `ckvTicks` (0.1 us units) and
// start sending `row` (EPD47_ROW_BYTES). After the last row, call it once more
// with an all-zero row to latch that last row out.
void epd47_output_row(const uint8_t* row, uint32_t ckvTicks);
// Advance the gate one row without driving it (rows outside the area of interest).
void epd47_skip_row(void);
void epd47_end_frame(void);

// Diagnostics: one frame of zero rows with the rails off, timed by phase (us):
// out[0] waiting for the previous row's DMA, [1] queueing the row, [2] the CKV
// pulse, [3] the whole frame.
void epd47_bench(uint32_t out[4]);

#ifdef __cplusplus
}
#endif
