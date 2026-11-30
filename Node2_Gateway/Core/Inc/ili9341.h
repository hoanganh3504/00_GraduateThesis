/**
 * @file    ili9341.h
 * @brief   Minimal ILI9341 TFT driver over SPI2 for STM32F407
 *
 * Pin assignments (all on GPIOB):
 *   SPI2_SCK  = PB13 (AF5)
 *   SPI2_MOSI = PB15 (AF5)
 *   TFT_CS    = PB12 (GPIO, active LOW)
 *   TFT_DC    = PB0  (GPIO, LOW = command, HIGH = data)
 *   TFT_RST   = PB1  (GPIO, active LOW)
 *   LED       = 3.3 V (backlight always on)
 *   SDO/MISO  = not connected (write-only)
 */
#ifndef ILI9341_H
#define ILI9341_H

#include "main.h"
#include <stdint.h>

/* ── RGB565 colour constants ── */
#define ILI9341_BLACK   0x0000u
#define ILI9341_WHITE   0xFFFFu
#define ILI9341_RED     0xF800u
#define ILI9341_GREEN   0x07E0u
#define ILI9341_BLUE    0x001Fu
#define ILI9341_YELLOW  0xFFE0u
#define ILI9341_CYAN    0x07FFu
#define ILI9341_ORANGE  0xFD20u
#define ILI9341_DGRAY   0x4208u   /* dark gray for separators */

/* ── Screen dimensions (landscape) ── */
#define ILI9341_WIDTH   320u
#define ILI9341_HEIGHT  240u

/* ── Font metrics (built-in 5×7 font) ── */
#define FONT_W  5u
#define FONT_H  7u

/* ── Public API ── */

/** Initialise SPI2, GPIO control pins, and ILI9341 register sequence. */
void ILI9341_Init(void);

/** Fill the entire screen with a solid colour. */
void ILI9341_FillScreen(uint16_t color);

/** Fill a rectangle at (x,y) of size w×h with a solid colour. */
void ILI9341_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      uint16_t color);

/** Draw one character at (x,y) with foreground/background colours and
 *  integer scale (1 = 5×7 px, 2 = 10×14 px, …).
 *  The cell includes a 1 px gap on the right so characters don't touch. */
void ILI9341_DrawChar(uint16_t x, uint16_t y, char ch,
                      uint16_t fg, uint16_t bg, uint8_t scale);

/** Draw a null-terminated string starting at (x,y).
 *  Renders all characters in a single SPI burst for speed. */
void ILI9341_DrawString(uint16_t x, uint16_t y, const char *str,
                        uint16_t fg, uint16_t bg, uint8_t scale);

#endif /* ILI9341_H */
