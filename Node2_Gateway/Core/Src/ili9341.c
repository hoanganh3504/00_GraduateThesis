/**
 * @file    ili9341.c
 * @brief   ILI9341 TFT driver — SPI2 manual init, 5×7 font, drawing API
 *
 * Self-contained: initialises SPI2 peripheral and GPIO without CubeMX.
 * Landscape orientation (320×240), RGB565, write-only (MISO not used).
 *
 * SPI2 on APB1 (42 MHz) with prescaler /4 → 10.5 MHz clock.
 */

#include "ili9341.h"
#include <string.h>

/* ═══════════════════════════════════════════════════════════════════
 *  Pin definitions — all on GPIOB
 * ═══════════════════════════════════════════════════════════════════ */
#define TFT_CS_PORT     GPIOB
#define TFT_CS_PIN      GPIO_PIN_12
#define TFT_DC_PORT     GPIOB
#define TFT_DC_PIN      GPIO_PIN_0
#define TFT_RST_PORT    GPIOB
#define TFT_RST_PIN     GPIO_PIN_1

/* Fast pin macros */
#define CS_LOW()    (TFT_CS_PORT->BSRR  = (uint32_t)TFT_CS_PIN  << 16u)
#define CS_HIGH()   (TFT_CS_PORT->BSRR  = TFT_CS_PIN)
#define DC_CMD()    (TFT_DC_PORT->BSRR  = (uint32_t)TFT_DC_PIN  << 16u)
#define DC_DATA()   (TFT_DC_PORT->BSRR  = TFT_DC_PIN)
#define RST_LOW()   (TFT_RST_PORT->BSRR = (uint32_t)TFT_RST_PIN << 16u)
#define RST_HIGH()  (TFT_RST_PORT->BSRR = TFT_RST_PIN)

/* ═══════════════════════════════════════════════════════════════════
 *  SPI handle (local to this driver)
 * ═══════════════════════════════════════════════════════════════════ */
static SPI_HandleTypeDef hspi2_tft;

/* ═══════════════════════════════════════════════════════════════════
 *  5×7 pixel font for printable ASCII 32..126 (95 glyphs)
 *  Each glyph = 5 bytes; each byte is one vertical column, LSB = top.
 *  Total: 475 bytes in Flash.
 * ═══════════════════════════════════════════════════════════════════ */
static const uint8_t font5x7[95 * 5] = {
    /* 32 ' ' */ 0x00,0x00,0x00,0x00,0x00,
    /* 33 '!' */ 0x00,0x00,0x5F,0x00,0x00,
    /* 34 '"' */ 0x00,0x07,0x00,0x07,0x00,
    /* 35 '#' */ 0x14,0x7F,0x14,0x7F,0x14,
    /* 36 '$' */ 0x24,0x2A,0x7F,0x2A,0x12,
    /* 37 '%' */ 0x23,0x13,0x08,0x64,0x62,
    /* 38 '&' */ 0x36,0x49,0x55,0x22,0x50,
    /* 39 ''' */ 0x00,0x05,0x03,0x00,0x00,
    /* 40 '(' */ 0x00,0x1C,0x22,0x41,0x00,
    /* 41 ')' */ 0x00,0x41,0x22,0x1C,0x00,
    /* 42 '*' */ 0x08,0x2A,0x1C,0x2A,0x08,
    /* 43 '+' */ 0x08,0x08,0x3E,0x08,0x08,
    /* 44 ',' */ 0x00,0x50,0x30,0x00,0x00,
    /* 45 '-' */ 0x08,0x08,0x08,0x08,0x08,
    /* 46 '.' */ 0x00,0x60,0x60,0x00,0x00,
    /* 47 '/' */ 0x20,0x10,0x08,0x04,0x02,
    /* 48 '0' */ 0x3E,0x51,0x49,0x45,0x3E,
    /* 49 '1' */ 0x00,0x42,0x7F,0x40,0x00,
    /* 50 '2' */ 0x42,0x61,0x51,0x49,0x46,
    /* 51 '3' */ 0x21,0x41,0x45,0x4B,0x31,
    /* 52 '4' */ 0x18,0x14,0x12,0x7F,0x10,
    /* 53 '5' */ 0x27,0x45,0x45,0x45,0x39,
    /* 54 '6' */ 0x3C,0x4A,0x49,0x49,0x30,
    /* 55 '7' */ 0x01,0x71,0x09,0x05,0x03,
    /* 56 '8' */ 0x36,0x49,0x49,0x49,0x36,
    /* 57 '9' */ 0x06,0x49,0x49,0x29,0x1E,
    /* 58 ':' */ 0x00,0x36,0x36,0x00,0x00,
    /* 59 ';' */ 0x00,0x56,0x36,0x00,0x00,
    /* 60 '<' */ 0x00,0x08,0x14,0x22,0x41,
    /* 61 '=' */ 0x14,0x14,0x14,0x14,0x14,
    /* 62 '>' */ 0x41,0x22,0x14,0x08,0x00,
    /* 63 '?' */ 0x02,0x01,0x51,0x09,0x06,
    /* 64 '@' */ 0x32,0x49,0x79,0x41,0x3E,
    /* 65 'A' */ 0x7E,0x11,0x11,0x11,0x7E,
    /* 66 'B' */ 0x7F,0x49,0x49,0x49,0x36,
    /* 67 'C' */ 0x3E,0x41,0x41,0x41,0x22,
    /* 68 'D' */ 0x7F,0x41,0x41,0x22,0x1C,
    /* 69 'E' */ 0x7F,0x49,0x49,0x49,0x41,
    /* 70 'F' */ 0x7F,0x09,0x09,0x01,0x01,
    /* 71 'G' */ 0x3E,0x41,0x41,0x51,0x32,
    /* 72 'H' */ 0x7F,0x08,0x08,0x08,0x7F,
    /* 73 'I' */ 0x00,0x41,0x7F,0x41,0x00,
    /* 74 'J' */ 0x20,0x40,0x41,0x3F,0x01,
    /* 75 'K' */ 0x7F,0x08,0x14,0x22,0x41,
    /* 76 'L' */ 0x7F,0x40,0x40,0x40,0x40,
    /* 77 'M' */ 0x7F,0x02,0x04,0x02,0x7F,
    /* 78 'N' */ 0x7F,0x04,0x08,0x10,0x7F,
    /* 79 'O' */ 0x3E,0x41,0x41,0x41,0x3E,
    /* 80 'P' */ 0x7F,0x09,0x09,0x09,0x06,
    /* 81 'Q' */ 0x3E,0x41,0x51,0x21,0x5E,
    /* 82 'R' */ 0x7F,0x09,0x19,0x29,0x46,
    /* 83 'S' */ 0x46,0x49,0x49,0x49,0x31,
    /* 84 'T' */ 0x01,0x01,0x7F,0x01,0x01,
    /* 85 'U' */ 0x3F,0x40,0x40,0x40,0x3F,
    /* 86 'V' */ 0x1F,0x20,0x40,0x20,0x1F,
    /* 87 'W' */ 0x3F,0x40,0x38,0x40,0x3F,
    /* 88 'X' */ 0x63,0x14,0x08,0x14,0x63,
    /* 89 'Y' */ 0x07,0x08,0x70,0x08,0x07,
    /* 90 'Z' */ 0x61,0x51,0x49,0x45,0x43,
    /* 91 '[' */ 0x00,0x7F,0x41,0x41,0x00,
    /* 92 '\' */ 0x02,0x04,0x08,0x10,0x20,
    /* 93 ']' */ 0x00,0x41,0x41,0x7F,0x00,
    /* 94 '^' */ 0x04,0x02,0x01,0x02,0x04,
    /* 95 '_' */ 0x40,0x40,0x40,0x40,0x40,
    /* 96 '`' */ 0x00,0x01,0x02,0x04,0x00,
    /* 97 'a' */ 0x20,0x54,0x54,0x54,0x78,
    /* 98 'b' */ 0x7F,0x48,0x44,0x44,0x38,
    /* 99 'c' */ 0x38,0x44,0x44,0x44,0x20,
    /*100 'd' */ 0x38,0x44,0x44,0x48,0x7F,
    /*101 'e' */ 0x38,0x54,0x54,0x54,0x18,
    /*102 'f' */ 0x08,0x7E,0x09,0x01,0x02,
    /*103 'g' */ 0x08,0x14,0x54,0x54,0x3C,
    /*104 'h' */ 0x7F,0x08,0x04,0x04,0x78,
    /*105 'i' */ 0x00,0x44,0x7D,0x40,0x00,
    /*106 'j' */ 0x20,0x40,0x44,0x3D,0x00,
    /*107 'k' */ 0x00,0x7F,0x10,0x28,0x44,
    /*108 'l' */ 0x00,0x41,0x7F,0x40,0x00,
    /*109 'm' */ 0x7C,0x04,0x18,0x04,0x78,
    /*110 'n' */ 0x7C,0x08,0x04,0x04,0x78,
    /*111 'o' */ 0x38,0x44,0x44,0x44,0x38,
    /*112 'p' */ 0x7C,0x14,0x14,0x14,0x08,
    /*113 'q' */ 0x08,0x14,0x14,0x18,0x7C,
    /*114 'r' */ 0x7C,0x08,0x04,0x04,0x08,
    /*115 's' */ 0x48,0x54,0x54,0x54,0x20,
    /*116 't' */ 0x04,0x3F,0x44,0x40,0x20,
    /*117 'u' */ 0x3C,0x40,0x40,0x20,0x7C,
    /*118 'v' */ 0x1C,0x20,0x40,0x20,0x1C,
    /*119 'w' */ 0x3C,0x40,0x30,0x40,0x3C,
    /*120 'x' */ 0x44,0x28,0x10,0x28,0x44,
    /*121 'y' */ 0x0C,0x50,0x50,0x50,0x3C,
    /*122 'z' */ 0x44,0x64,0x54,0x4C,0x44,
    /*123 '{' */ 0x00,0x08,0x36,0x41,0x00,
    /*124 '|' */ 0x00,0x00,0x7F,0x00,0x00,
    /*125 '}' */ 0x00,0x41,0x36,0x08,0x00,
    /*126 '~' */ 0x08,0x04,0x08,0x10,0x08,
};

/* ═══════════════════════════════════════════════════════════════════
 *  Low-level SPI helpers
 * ═══════════════════════════════════════════════════════════════════ */

/** Send one command byte (DC = LOW). */
static void ili9341_cmd(uint8_t cmd)
{
    DC_CMD();
    CS_LOW();
    HAL_SPI_Transmit(&hspi2_tft, &cmd, 1, 10);
    CS_HIGH();
}

/** Send one data byte (DC = HIGH). */
static void ili9341_data8(uint8_t val)
{
    DC_DATA();
    CS_LOW();
    HAL_SPI_Transmit(&hspi2_tft, &val, 1, 10);
    CS_HIGH();
}

/** Send a data buffer (DC = HIGH). */
static void ili9341_data(const uint8_t *buf, uint16_t len)
{
    DC_DATA();
    CS_LOW();
    HAL_SPI_Transmit(&hspi2_tft, (uint8_t *)buf, len, 100);
    CS_HIGH();
}

/** Set the pixel-write window. */
static void ili9341_set_window(uint16_t x0, uint16_t y0,
                               uint16_t x1, uint16_t y1)
{
    uint8_t buf[4];

    ili9341_cmd(0x2A);                          /* Column Address Set */
    buf[0] = x0 >> 8; buf[1] = x0 & 0xFF;
    buf[2] = x1 >> 8; buf[3] = x1 & 0xFF;
    ili9341_data(buf, 4);

    ili9341_cmd(0x2B);                          /* Page Address Set   */
    buf[0] = y0 >> 8; buf[1] = y0 & 0xFF;
    buf[2] = y1 >> 8; buf[3] = y1 & 0xFF;
    ili9341_data(buf, 4);

    ili9341_cmd(0x2C);                          /* Memory Write       */
}

/* ═══════════════════════════════════════════════════════════════════
 *  ILI9341 register init sequence (Adafruit-style, proven robust)
 * ═══════════════════════════════════════════════════════════════════ */
static void ili9341_init_seq(void)
{
    /* ── Hardware reset ── */
    RST_HIGH(); HAL_Delay(5);
    RST_LOW();  HAL_Delay(20);
    RST_HIGH(); HAL_Delay(150);

    /* ── Software reset ── */
    ili9341_cmd(0x01);
    HAL_Delay(150);

    /* ── Power Control A ── */
    ili9341_cmd(0xCB);
    { uint8_t d[] = {0x39,0x2C,0x00,0x34,0x02}; ili9341_data(d,5); }

    /* ── Power Control B ── */
    ili9341_cmd(0xCF);
    { uint8_t d[] = {0x00,0xC1,0x30}; ili9341_data(d,3); }

    /* ── Driver Timing Control A ── */
    ili9341_cmd(0xE8);
    { uint8_t d[] = {0x85,0x00,0x78}; ili9341_data(d,3); }

    /* ── Driver Timing Control B ── */
    ili9341_cmd(0xEA);
    { uint8_t d[] = {0x00,0x00}; ili9341_data(d,2); }

    /* ── Power-On Sequence Control ── */
    ili9341_cmd(0xED);
    { uint8_t d[] = {0x64,0x03,0x12,0x81}; ili9341_data(d,4); }

    /* ── Pump Ratio Control ── */
    ili9341_cmd(0xF7);
    ili9341_data8(0x20);

    /* ── Power Control 1  (VRH = 4.60 V) ── */
    ili9341_cmd(0xC0);
    ili9341_data8(0x23);

    /* ── Power Control 2 ── */
    ili9341_cmd(0xC1);
    ili9341_data8(0x10);

    /* ── VCOM Control 1 ── */
    ili9341_cmd(0xC5);
    { uint8_t d[] = {0x3E,0x28}; ili9341_data(d,2); }

    /* ── VCOM Control 2 ── */
    ili9341_cmd(0xC7);
    ili9341_data8(0x86);

    /* ── Memory Access Control (MADCTL) ──
     *  0x28 = landscape 320×240, BGR colour order.
     *  Change to 0x48 for portrait 240×320.           */
    ili9341_cmd(0x36);
    ili9341_data8(0x28);

    /* ── Pixel Format: 16-bit RGB565 ── */
    ili9341_cmd(0x3A);
    ili9341_data8(0x55);

    /* ── Frame Rate Control (70 Hz) ── */
    ili9341_cmd(0xB1);
    { uint8_t d[] = {0x00,0x18}; ili9341_data(d,2); }

    /* ── Display Function Control ── */
    ili9341_cmd(0xB6);
    { uint8_t d[] = {0x08,0x82,0x27}; ili9341_data(d,3); }

    /* ── Gamma Function Disable ── */
    ili9341_cmd(0xF2);
    ili9341_data8(0x00);

    /* ── Gamma Set (curve 1) ── */
    ili9341_cmd(0x26);
    ili9341_data8(0x01);

    /* ── Positive Gamma Correction ── */
    ili9341_cmd(0xE0);
    { uint8_t d[] = {0x0F,0x31,0x2B,0x0C,0x0E,0x08,
                     0x4E,0xF1,0x37,0x07,0x10,0x03,
                     0x0E,0x09,0x00};
      ili9341_data(d, 15); }

    /* ── Negative Gamma Correction ── */
    ili9341_cmd(0xE1);
    { uint8_t d[] = {0x00,0x0E,0x14,0x03,0x11,0x07,
                     0x31,0xC1,0x48,0x08,0x0F,0x0C,
                     0x31,0x36,0x0F};
      ili9341_data(d, 15); }

    /* ── Sleep Out ── */
    ili9341_cmd(0x11);
    HAL_Delay(120);

    /* ── Display ON ── */
    ili9341_cmd(0x29);
    HAL_Delay(50);
}

/* ═══════════════════════════════════════════════════════════════════
 *  Public API
 * ═══════════════════════════════════════════════════════════════════ */

/**
 * ILI9341_Init
 * Manually initialises SPI2 + GPIO, then runs the ILI9341 register
 * sequence.  Call once from main() after HAL_Init() / SystemClock_Config().
 */
void ILI9341_Init(void)
{
    /* ── Enable peripheral clocks ── */
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();          /* likely already enabled */

    /* ── SPI2 pins: PB13 = SCK, PB15 = MOSI  (AF5) ── */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin       = GPIO_PIN_13 | GPIO_PIN_15;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* ── Control pins: PB12 = CS, PB0 = DC, PB1 = RST ── */
    gpio.Pin   = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_12;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    CS_HIGH();                              /* CS idle high */
    RST_HIGH();

    /* ── Configure SPI2 peripheral ── */
    hspi2_tft.Instance               = SPI2;
    hspi2_tft.Init.Mode              = SPI_MODE_MASTER;
    hspi2_tft.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi2_tft.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi2_tft.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi2_tft.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi2_tft.Init.NSS               = SPI_NSS_SOFT;
    hspi2_tft.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4; /* 42/4=10.5 MHz */
    hspi2_tft.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi2_tft.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi2_tft.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    HAL_SPI_Init(&hspi2_tft);

    /* ── Run ILI9341 init command sequence ── */
    ili9341_init_seq();
}

/**
 * ILI9341_FillRect
 * Fill a rectangle with a solid colour using a small looped buffer.
 */
void ILI9341_FillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      uint16_t color)
{
    if (w == 0 || h == 0) return;

    ili9341_set_window(x, y, x + w - 1u, y + h - 1u);

    /* Prepare a 64-pixel colour buffer (128 bytes) */
    uint8_t buf[128];
    for (uint16_t i = 0; i < 64; i++) {
        buf[i * 2]     = (uint8_t)(color >> 8);
        buf[i * 2 + 1] = (uint8_t)(color & 0xFF);
    }

    uint32_t total = (uint32_t)w * h;
    DC_DATA();
    CS_LOW();
    while (total >= 64u) {
        HAL_SPI_Transmit(&hspi2_tft, buf, 128, 100);
        total -= 64u;
    }
    if (total > 0u) {
        HAL_SPI_Transmit(&hspi2_tft, buf, (uint16_t)(total * 2u), 100);
    }
    CS_HIGH();
}

/**
 * ILI9341_FillScreen
 * Convenience wrapper — fills the whole display.
 */
void ILI9341_FillScreen(uint16_t color)
{
    ILI9341_FillRect(0, 0, ILI9341_WIDTH, ILI9341_HEIGHT, color);
}

/**
 * ILI9341_DrawChar
 * Draw one ASCII character with foreground/background.
 * Cell size = (FONT_W * scale + 1) × (FONT_H * scale + 1) pixels.
 * The +1 provides a 1-pixel gap so characters don't touch.
 */
void ILI9341_DrawChar(uint16_t x, uint16_t y, char ch,
                      uint16_t fg, uint16_t bg, uint8_t scale)
{
    if (ch < 32 || ch > 126) ch = '?';
    const uint8_t *glyph = &font5x7[(ch - 32) * 5];

    uint16_t cell_w = (uint16_t)(FONT_W * scale + 1u);
    uint16_t cell_h = (uint16_t)(FONT_H * scale + 1u);

    ili9341_set_window(x, y, x + cell_w - 1u, y + cell_h - 1u);

    /* Row buffer: max cell_w at scale 4 = 21 pixels × 2 bytes = 42 */
    uint8_t row_buf[42];

    DC_DATA();
    CS_LOW();
    for (uint16_t py = 0; py < cell_h; py++) {
        uint8_t font_row = (uint8_t)(py / scale);
        uint8_t in_glyph_y = (py < FONT_H * scale) ? 1u : 0u;
        uint16_t idx = 0;

        for (uint16_t px = 0; px < cell_w; px++) {
            uint16_t color_px;
            uint8_t font_col = (uint8_t)(px / scale);
            if (in_glyph_y && px < FONT_W * scale &&
                (glyph[font_col] & (1u << font_row)))
            {
                color_px = fg;
            } else {
                color_px = bg;
            }
            row_buf[idx++] = (uint8_t)(color_px >> 8);
            row_buf[idx++] = (uint8_t)(color_px & 0xFF);
        }
        HAL_SPI_Transmit(&hspi2_tft, row_buf, idx, 50);
    }
    CS_HIGH();
}

/**
 * ILI9341_DrawString
 * Render a whole string in a single SPI burst (one set_window for the
 * full string width).  Much faster than calling DrawChar per character.
 *
 * Max string length limited to 29 characters (full landscape row).
 */
void ILI9341_DrawString(uint16_t x, uint16_t y, const char *str,
                        uint16_t fg, uint16_t bg, uint8_t scale)
{
    uint16_t len = (uint16_t)strlen(str);
    if (len == 0) return;
    if (len > 29) len = 29;                /* clamp to screen width */

    uint16_t cell_w = (uint16_t)(FONT_W * scale + 1u);
    uint16_t cell_h = (uint16_t)(FONT_H * scale + 1u);
    uint16_t total_w = len * cell_w;

    ili9341_set_window(x, y, x + total_w - 1u, y + cell_h - 1u);

    /* Row buffer: 29 chars × 11 px × 2 bytes = 638 bytes max */
    uint8_t row_buf[640];

    DC_DATA();
    CS_LOW();
    for (uint16_t py = 0; py < cell_h; py++) {
        uint8_t font_row = (uint8_t)(py / scale);
        uint8_t in_glyph_y = (py < FONT_H * scale) ? 1u : 0u;
        uint16_t idx = 0;

        for (uint16_t ci = 0; ci < len; ci++) {
            char ch = str[ci];
            if (ch < 32 || ch > 126) ch = '?';
            const uint8_t *glyph = &font5x7[(ch - 32) * 5];

            for (uint16_t px = 0; px < cell_w; px++) {
                uint16_t color_px;
                uint8_t font_col = (uint8_t)(px / scale);
                if (in_glyph_y && px < FONT_W * scale &&
                    (glyph[font_col] & (1u << font_row)))
                {
                    color_px = fg;
                } else {
                    color_px = bg;
                }
                row_buf[idx++] = (uint8_t)(color_px >> 8);
                row_buf[idx++] = (uint8_t)(color_px & 0xFF);
            }
        }
        HAL_SPI_Transmit(&hspi2_tft, row_buf, idx, 100);
    }
    CS_HIGH();
}
