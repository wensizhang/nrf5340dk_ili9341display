#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/rand32.h>
#include <string.h>
#include <zephyr/sys/printk.h>

LOG_MODULE_REGISTER(ili9341_test, LOG_LEVEL_INF);

/* ═══════════════════════════════════════════════════════════════
 * ILI9341 command set
 * ═══════════════════════════════════════════════════════════════ */
#define ILI9341_SWRESET  0x01
#define ILI9341_SLPOUT   0x11
#define ILI9341_INVOFF   0x20
#define ILI9341_DISPON   0x29
#define ILI9341_CASET    0x2A
#define ILI9341_PASET    0x2B
#define ILI9341_RAMWR    0x2C
#define ILI9341_MADCTL   0x36
#define ILI9341_COLMOD   0x3A
#define ILI9341_FRMCTR1  0xB1
#define ILI9341_DFUNCTR  0xB6
#define ILI9341_PWCTR1   0xC0
#define ILI9341_PWCTR2   0xC1
#define ILI9341_VMCTR1   0xC5
#define ILI9341_VMCTR2   0xC7

/* ═══════════════════════════════════════════════════════════════
 * XPT2046 commands (12-bit mode, single-ended, PD=00)
 * ═══════════════════════════════════════════════════════════════ */
#define XPT2046_CMD_X   0xD0   /* measure X (channel Y on chip = display X) */
#define XPT2046_CMD_Y   0x90   /* measure Y */
#define XPT2046_CMD_Z1  0xB0   /* measure pressure Z1 */
#define XPT2046_CMD_Z2  0xC0   /* measure pressure Z2 */

/* Raw ADC range of the XPT2046 for this display size.
 * These values are approximate; calibrate if you need precision. */
#define XPT_X_MIN   200
#define XPT_X_MAX   3800
#define XPT_Y_MIN   200
#define XPT_Y_MAX   3800

/* Touch pressure threshold – lower = more sensitive */
#define TOUCH_Z_THRESHOLD  200   /* lower = more sensitive; raise if spurious */

/* ═══════════════════════════════════════════════════════════════
 * Display geometry & colours
 * ═══════════════════════════════════════════════════════════════ */
#define LCD_W  240
#define LCD_H  320

#define COLOR_BLACK   0x0000
#define COLOR_WHITE   0xFFFF
#define COLOR_RED     0xF800
#define COLOR_GREEN   0x07E0
#define COLOR_BLUE    0x001F
#define COLOR_YELLOW  0xFFE0
#define COLOR_CYAN    0x07FF
#define COLOR_MAGENTA 0xF81F
#define COLOR_ORANGE  0xFC00
#define COLOR_PURPLE  0x8010
#define COLOR_GRAY    0x8410

/* ═══════════════════════════════════════════════════════════════
 * Device-tree handles
 * ═══════════════════════════════════════════════════════════════ */
#define SPI_DISP_NODE  DT_NODELABEL(spi1)
#define SPI_TOUCH_NODE DT_NODELABEL(spi2)
#define ZUSER_NODE     DT_PATH(zephyr_user)

/* Display control GPIOs */
static const struct gpio_dt_spec dc_pin  = GPIO_DT_SPEC_GET(ZUSER_NODE, dc_gpios);
static const struct gpio_dt_spec rst_pin = GPIO_DT_SPEC_GET(ZUSER_NODE, rst_gpios);
static const struct gpio_dt_spec cs_pin  = GPIO_DT_SPEC_GET(ZUSER_NODE, cs_gpios);

/* Touch control GPIOs */
static const struct gpio_dt_spec tcs_pin = GPIO_DT_SPEC_GET(ZUSER_NODE, tcs_gpios);
static const struct gpio_dt_spec irq_pin = GPIO_DT_SPEC_GET(ZUSER_NODE, tirq_gpios);

/* SPI devices */
static const struct device *spi_disp;
static const struct device *spi_touch;

static struct spi_config disp_cfg = {
    .operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER,
    .frequency = MHZ(20),
    .slave     = 0,
};
/* XPT2046 max SPI clock: 2 MHz */
static struct spi_config touch_cfg = {
    .operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER,
    .frequency = KHZ(1500),
    .slave     = 0,
};

/* ═══════════════════════════════════════════════════════════════
 * Display low-level helpers
 * ═══════════════════════════════════════════════════════════════ */
static inline void cs_sel(void)    { gpio_pin_set_dt(&cs_pin,  0); }
static inline void cs_desel(void)  { gpio_pin_set_dt(&cs_pin,  1); }
static inline void dc_cmd(void)    { gpio_pin_set_dt(&dc_pin,  0); }
static inline void dc_data(void)   { gpio_pin_set_dt(&dc_pin,  1); }
static inline void tcs_sel(void)   { gpio_pin_set_dt(&tcs_pin, 0); }
static inline void tcs_desel(void) { gpio_pin_set_dt(&tcs_pin, 1); }

static void disp_write_byte(uint8_t b)
{
    struct spi_buf buf = { .buf = &b, .len = 1 };
    struct spi_buf_set tx = { .buffers = &buf, .count = 1 };
    spi_write(spi_disp, &disp_cfg, &tx);
}

static void write_cmd(uint8_t cmd)
{
    cs_sel(); dc_cmd();
    disp_write_byte(cmd);
    cs_desel();
}

static void write_data(uint8_t d)
{
    cs_sel(); dc_data();
    disp_write_byte(d);
    cs_desel();
}

/* ═══════════════════════════════════════════════════════════════
 * XPT2046 touch driver
 * ═══════════════════════════════════════════════════════════════ */

/* Read one 12-bit sample from the XPT2046.
 * Protocol: send 1-byte command, read 2 bytes back (MSB first, result in
 * bits [14:3] of the 16-bit response, i.e. shift right by 3). */
static uint16_t xpt_read_raw(uint8_t cmd)
{
    uint8_t tx[3] = { cmd, 0x00, 0x00 };
    uint8_t rx[3] = { 0 };

    struct spi_buf tx_buf = { .buf = tx, .len = 3 };
    struct spi_buf rx_buf = { .buf = rx, .len = 3 };
    struct spi_buf_set txs = { .buffers = &tx_buf, .count = 1 };
    struct spi_buf_set rxs = { .buffers = &rx_buf, .count = 1 };

    tcs_sel();
    spi_transceive(spi_touch, &touch_cfg, &txs, &rxs);
    tcs_desel();

    /* Result is in rx[1] (high byte) and rx[2] (low byte), bits [14:3] */
    uint16_t val = ((uint16_t)rx[1] << 8 | rx[2]) >> 3;
    return val & 0x0FFF;
}

/* Average N samples to reduce noise */
#define XPT_SAMPLES 4

static uint16_t xpt_avg(uint8_t cmd)
{
    uint32_t sum = 0;
    for (int i = 0; i < XPT_SAMPLES; i++) {
        sum += xpt_read_raw(cmd);
    }
    return (uint16_t)(sum / XPT_SAMPLES);
}

/* Map raw ADC value to pixel coordinate */
static int16_t xpt_map(uint16_t raw, uint16_t raw_min, uint16_t raw_max,
                        int16_t out_max)
{
    if (raw <= raw_min) return 0;
    if (raw >= raw_max) return out_max;
    return (int16_t)((uint32_t)(raw - raw_min) * out_max /
                     (raw_max - raw_min));
}

typedef struct {
    int16_t  x;       /* pixel X */
    int16_t  y;       /* pixel Y */
    bool     pressed;
} touch_point_t;

/*
 * touch_read() — single non-blocking sample.
 *
 * Axis mapping for a typical ILI9341+XPT2046 combo with MADCTL=0x48
 * (portrait, origin top-left):
 *
 *   XPT2046 channel Y  →  display X   (left=high raw, right=low raw → inverted)
 *   XPT2046 channel X  →  display Y   (top=low  raw, bottom=high raw)
 *
 * If touches still appear mirrored after flashing, try toggling the
 * TOUCH_INVERT_X / TOUCH_INVERT_Y defines below.
 *
 * To find your real calibration values:
 *   1. Touch the top-left corner and note raw_x, raw_y in the log.
 *   2. Touch the bottom-right corner and note raw_x, raw_y.
 *   3. Set XPT_X_MIN/MAX and XPT_Y_MIN/MAX accordingly.
 */
#define TOUCH_INVERT_X  1   /* set to 0 if X axis is mirrored */
#define TOUCH_INVERT_Y  1   /* set to 1 if Y axis is mirrored */

static touch_point_t touch_read(void)
{
    touch_point_t pt = { .x = 0, .y = 0, .pressed = false };

    /*
     * IRQ pre-check: the XPT2046 pulls T_IRQ low while the panel is
     * touched.  gpio_pin_get_dt() returns 1 when the signal is asserted
     * (active-low flag set in the overlay), so "!= 1" means not touched.
     */
    if (gpio_pin_get_dt(&irq_pin) != 1) {
        return pt;
    }

    /*
     * Pressure measurement.
     * The XPT2046 datasheet defines touch pressure as:
     *   Rtouch = Rx_plate * (X/4096) * (Z2/Z1 - 1)
     * For a simple threshold we just check Z1 > minimum and
     * Z2/Z1 ratio. A healthy touch gives Z1 ~ 500-2000.
     */
    uint16_t z1 = xpt_avg(XPT2046_CMD_Z1);
    uint16_t z2 = xpt_avg(XPT2046_CMD_Z2);

    LOG_DBG("XPT raw Z1=%u Z2=%u", z1, z2);

    /* z1 must be non-trivial and z2 must be larger */
    if (z1 < TOUCH_Z_THRESHOLD || z2 <= z1) {
        return pt;
    }

    uint16_t raw_x = xpt_avg(XPT2046_CMD_X);
    uint16_t raw_y = xpt_avg(XPT2046_CMD_Y);

    /* Log raw values — useful for calibration */
    LOG_DBG("XPT raw X=%u Y=%u", raw_x, raw_y);

    /*
     * Axis mapping: on this board the XPT Y channel maps to the display
     * X axis and vice versa.  One axis is also inverted.
     */
    int16_t px = xpt_map(raw_y, XPT_Y_MIN, XPT_Y_MAX, LCD_W - 1);
    int16_t py = xpt_map(raw_x, XPT_X_MIN, XPT_X_MAX, LCD_H - 1);
    int16_t tmp = px;
    px = py;
    py = tmp;

    #if TOUCH_INVERT_X
        px = (LCD_W - 1) - px;
    #endif
    #if TOUCH_INVERT_Y
        py = (LCD_H - 1) - py;
    #endif

    /* Clamp to screen */
    if (px < 0) px = 0;
    if (px > LCD_W - 1) px = LCD_W - 1;
    if (py < 0) py = 0;
    if (py > LCD_H - 1) py = LCD_H - 1;

    pt.x = px;
    pt.y = py;
    pt.pressed = true;

    return pt;
}

/*
 * touch_wait() — block until a valid, stable touch is detected and released.
 *
 * "Stable" means XPT2046 reports pressed on two consecutive polls 10 ms apart.
 * This eliminates the spurious single-sample triggers seen at power-on when
 * the XPT2046 bus capacitance briefly pulls IRQ low.
 */
static touch_point_t touch_wait(void)
{
    touch_point_t pt  = { 0 };
    touch_point_t pt2 = { 0 };

    for (;;) {
        /* First sample */
        pt = touch_read();
        if (!pt.pressed) {
            k_msleep(20);
            continue;
        }

        /* Confirm with a second sample 10 ms later */
        k_msleep(10);
        pt2 = touch_read();
        if (!pt2.pressed) {
            /* Was a glitch — discard and keep waiting */
            k_msleep(20);
            continue;
        }

        /* Two consecutive valid samples: use the average position */
        pt.x = (pt.x + pt2.x) / 2;
        pt.y = (pt.y + pt2.y) / 2;
        break;
    }

    LOG_INF("Touch confirmed at (%d, %d)", pt.x, pt.y);

    /* Wait for finger to lift (IRQ returns to inactive = 0) */
    while (gpio_pin_get_dt(&irq_pin) == 1) {
        k_msleep(20);
    }
    k_msleep(80); /* debounce after release */

    return pt;
}

/* ═══════════════════════════════════════════════════════════════
 * ILI9341 init & drawing
 * ═══════════════════════════════════════════════════════════════ */
static void ili9341_reset(void)
{
    gpio_pin_set_dt(&rst_pin, 0); k_msleep(10);
    gpio_pin_set_dt(&rst_pin, 1); k_msleep(120);
}

static void ili9341_init_seq(void)
{
    write_cmd(ILI9341_SWRESET); k_msleep(150);
    write_cmd(ILI9341_PWCTR1);  write_data(0x23);
    write_cmd(ILI9341_PWCTR2);  write_data(0x10);
    write_cmd(ILI9341_VMCTR1);  write_data(0x3E); write_data(0x28);
    write_cmd(ILI9341_VMCTR2);  write_data(0x86);
    write_cmd(ILI9341_MADCTL);  write_data(0x48);
    write_cmd(ILI9341_COLMOD);  write_data(0x55);
    write_cmd(ILI9341_FRMCTR1); write_data(0x00); write_data(0x18);
    write_cmd(ILI9341_DFUNCTR); write_data(0x08); write_data(0x82); write_data(0x27);
    write_cmd(ILI9341_INVOFF);
    write_cmd(ILI9341_SLPOUT);  k_msleep(120);
    write_cmd(ILI9341_DISPON);  k_msleep(20);
    LOG_INF("ILI9341 init done");
}

static void set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    write_cmd(ILI9341_CASET);
    write_data(x0 >> 8); write_data(x0 & 0xFF);
    write_data(x1 >> 8); write_data(x1 & 0xFF);
    write_cmd(ILI9341_PASET);
    write_data(y0 >> 8); write_data(y0 & 0xFF);
    write_data(y1 >> 8); write_data(y1 & 0xFF);
    write_cmd(ILI9341_RAMWR);
}

/* Fill a rectangle with a solid colour */
static void fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      uint16_t color)
{
    if (w == 0 || h == 0) return;
    set_window(x, y, x + w - 1, y + h - 1);

    uint8_t hi = color >> 8, lo = color & 0xFF;
    /* Use a 64-pixel burst buffer */
    uint8_t buf[128];
    for (int i = 0; i < 64; i++) { buf[i*2] = hi; buf[i*2+1] = lo; }

    struct spi_buf sbuf = { .buf = buf, .len = sizeof(buf) };
    struct spi_buf_set tx = { .buffers = &sbuf, .count = 1 };

    uint32_t total = (uint32_t)w * h;
    cs_sel(); dc_data();
    while (total >= 64) {
        spi_write(spi_disp, &disp_cfg, &tx);
        total -= 64;
    }
    /* Remaining pixels */
    if (total > 0) {
        sbuf.len = total * 2;
        spi_write(spi_disp, &disp_cfg, &tx);
    }
    cs_desel();
}

static void fill_screen(uint16_t color)
{
    fill_rect(0, 0, LCD_W, LCD_H, color);
}

/* ═══════════════════════════════════════════════════════════════
 * Embedded 6×8 bitmap font (ASCII 0x20–0x7E)
 * ═══════════════════════════════════════════════════════════════ */
#define FONT_W     6
#define FONT_H     8
#define FONT_FIRST 0x20
#define FONT_LAST  0x7E

static const uint8_t font6x8[][FONT_W] = {
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* ' ' */
    { 0x00, 0x00, 0x5F, 0x00, 0x00, 0x00 }, /* '!' */
    { 0x00, 0x07, 0x00, 0x07, 0x00, 0x00 }, /* '"' */
    { 0x14, 0x7F, 0x14, 0x7F, 0x14, 0x00 }, /* '#' */
    { 0x24, 0x2A, 0x7F, 0x2A, 0x12, 0x00 }, /* '$' */
    { 0x23, 0x13, 0x08, 0x64, 0x62, 0x00 }, /* '%' */
    { 0x36, 0x49, 0x55, 0x22, 0x50, 0x00 }, /* '&' */
    { 0x00, 0x05, 0x03, 0x00, 0x00, 0x00 }, /* '\'' */
    { 0x00, 0x1C, 0x22, 0x41, 0x00, 0x00 }, /* '(' */
    { 0x00, 0x41, 0x22, 0x1C, 0x00, 0x00 }, /* ')' */
    { 0x08, 0x2A, 0x1C, 0x2A, 0x08, 0x00 }, /* '*' */
    { 0x08, 0x08, 0x3E, 0x08, 0x08, 0x00 }, /* '+' */
    { 0x00, 0x50, 0x30, 0x00, 0x00, 0x00 }, /* ',' */
    { 0x08, 0x08, 0x08, 0x08, 0x08, 0x00 }, /* '-' */
    { 0x00, 0x60, 0x60, 0x00, 0x00, 0x00 }, /* '.' */
    { 0x20, 0x10, 0x08, 0x04, 0x02, 0x00 }, /* '/' */
    { 0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00 }, /* '0' */
    { 0x00, 0x42, 0x7F, 0x40, 0x00, 0x00 }, /* '1' */
    { 0x42, 0x61, 0x51, 0x49, 0x46, 0x00 }, /* '2' */
    { 0x21, 0x41, 0x45, 0x4B, 0x31, 0x00 }, /* '3' */
    { 0x18, 0x14, 0x12, 0x7F, 0x10, 0x00 }, /* '4' */
    { 0x27, 0x45, 0x45, 0x45, 0x39, 0x00 }, /* '5' */
    { 0x3C, 0x4A, 0x49, 0x49, 0x30, 0x00 }, /* '6' */
    { 0x01, 0x71, 0x09, 0x05, 0x03, 0x00 }, /* '7' */
    { 0x36, 0x49, 0x49, 0x49, 0x36, 0x00 }, /* '8' */
    { 0x06, 0x49, 0x49, 0x29, 0x1E, 0x00 }, /* '9' */
    { 0x00, 0x36, 0x36, 0x00, 0x00, 0x00 }, /* ':' */
    { 0x00, 0x56, 0x36, 0x00, 0x00, 0x00 }, /* ';' */
    { 0x00, 0x08, 0x14, 0x22, 0x41, 0x00 }, /* '<' */
    { 0x14, 0x14, 0x14, 0x14, 0x14, 0x00 }, /* '=' */
    { 0x41, 0x22, 0x14, 0x08, 0x00, 0x00 }, /* '>' */
    { 0x02, 0x01, 0x51, 0x09, 0x06, 0x00 }, /* '?' */
    { 0x32, 0x49, 0x79, 0x41, 0x3E, 0x00 }, /* '@' */
    { 0x7E, 0x11, 0x11, 0x11, 0x7E, 0x00 }, /* 'A' */
    { 0x7F, 0x49, 0x49, 0x49, 0x36, 0x00 }, /* 'B' */
    { 0x3E, 0x41, 0x41, 0x41, 0x22, 0x00 }, /* 'C' */
    { 0x7F, 0x41, 0x41, 0x22, 0x1C, 0x00 }, /* 'D' */
    { 0x7F, 0x49, 0x49, 0x49, 0x41, 0x00 }, /* 'E' */
    { 0x7F, 0x09, 0x09, 0x09, 0x01, 0x00 }, /* 'F' */
    { 0x3E, 0x41, 0x49, 0x49, 0x7A, 0x00 }, /* 'G' */
    { 0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00 }, /* 'H' */
    { 0x00, 0x41, 0x7F, 0x41, 0x00, 0x00 }, /* 'I' */
    { 0x20, 0x40, 0x41, 0x3F, 0x01, 0x00 }, /* 'J' */
    { 0x7F, 0x08, 0x14, 0x22, 0x41, 0x00 }, /* 'K' */
    { 0x7F, 0x40, 0x40, 0x40, 0x40, 0x00 }, /* 'L' */
    { 0x7F, 0x02, 0x04, 0x02, 0x7F, 0x00 }, /* 'M' */
    { 0x7F, 0x04, 0x08, 0x10, 0x7F, 0x00 }, /* 'N' */
    { 0x3E, 0x41, 0x41, 0x41, 0x3E, 0x00 }, /* 'O' */
    { 0x7F, 0x09, 0x09, 0x09, 0x06, 0x00 }, /* 'P' */
    { 0x3E, 0x41, 0x51, 0x21, 0x5E, 0x00 }, /* 'Q' */
    { 0x7F, 0x09, 0x19, 0x29, 0x46, 0x00 }, /* 'R' */
    { 0x46, 0x49, 0x49, 0x49, 0x31, 0x00 }, /* 'S' */
    { 0x01, 0x01, 0x7F, 0x01, 0x01, 0x00 }, /* 'T' */
    { 0x3F, 0x40, 0x40, 0x40, 0x3F, 0x00 }, /* 'U' */
    { 0x1F, 0x20, 0x40, 0x20, 0x1F, 0x00 }, /* 'V' */
    { 0x3F, 0x40, 0x38, 0x40, 0x3F, 0x00 }, /* 'W' */
    { 0x63, 0x14, 0x08, 0x14, 0x63, 0x00 }, /* 'X' */
    { 0x07, 0x08, 0x70, 0x08, 0x07, 0x00 }, /* 'Y' */
    { 0x61, 0x51, 0x49, 0x45, 0x43, 0x00 }, /* 'Z' */
    { 0x00, 0x7F, 0x41, 0x41, 0x00, 0x00 }, /* '[' */
    { 0x02, 0x04, 0x08, 0x10, 0x20, 0x00 }, /* '\\' */
    { 0x00, 0x41, 0x41, 0x7F, 0x00, 0x00 }, /* ']' */
    { 0x04, 0x02, 0x01, 0x02, 0x04, 0x00 }, /* '^' */
    { 0x40, 0x40, 0x40, 0x40, 0x40, 0x00 }, /* '_' */
    { 0x00, 0x01, 0x02, 0x04, 0x00, 0x00 }, /* '`' */
    { 0x20, 0x54, 0x54, 0x54, 0x78, 0x00 }, /* 'a' */
    { 0x7F, 0x48, 0x44, 0x44, 0x38, 0x00 }, /* 'b' */
    { 0x38, 0x44, 0x44, 0x44, 0x20, 0x00 }, /* 'c' */
    { 0x38, 0x44, 0x44, 0x48, 0x7F, 0x00 }, /* 'd' */
    { 0x38, 0x54, 0x54, 0x54, 0x18, 0x00 }, /* 'e' */
    { 0x08, 0x7E, 0x09, 0x01, 0x02, 0x00 }, /* 'f' */
    { 0x08, 0x54, 0x54, 0x54, 0x3C, 0x00 }, /* 'g' */
    { 0x7F, 0x08, 0x04, 0x04, 0x78, 0x00 }, /* 'h' */
    { 0x00, 0x44, 0x7D, 0x40, 0x00, 0x00 }, /* 'i' */
    { 0x20, 0x40, 0x44, 0x3D, 0x00, 0x00 }, /* 'j' */
    { 0x7F, 0x10, 0x28, 0x44, 0x00, 0x00 }, /* 'k' */
    { 0x00, 0x41, 0x7F, 0x40, 0x00, 0x00 }, /* 'l' */
    { 0x7C, 0x04, 0x18, 0x04, 0x78, 0x00 }, /* 'm' */
    { 0x7C, 0x08, 0x04, 0x04, 0x78, 0x00 }, /* 'n' */
    { 0x38, 0x44, 0x44, 0x44, 0x38, 0x00 }, /* 'o' */
    { 0x7C, 0x14, 0x14, 0x14, 0x08, 0x00 }, /* 'p' */
    { 0x08, 0x14, 0x14, 0x18, 0x7C, 0x00 }, /* 'q' */
    { 0x7C, 0x08, 0x04, 0x04, 0x08, 0x00 }, /* 'r' */
    { 0x48, 0x54, 0x54, 0x54, 0x20, 0x00 }, /* 's' */
    { 0x04, 0x3F, 0x44, 0x40, 0x20, 0x00 }, /* 't' */
    { 0x3C, 0x40, 0x40, 0x20, 0x7C, 0x00 }, /* 'u' */
    { 0x1C, 0x20, 0x40, 0x20, 0x1C, 0x00 }, /* 'v' */
    { 0x3C, 0x40, 0x30, 0x40, 0x3C, 0x00 }, /* 'w' */
    { 0x44, 0x28, 0x10, 0x28, 0x44, 0x00 }, /* 'x' */
    { 0x0C, 0x50, 0x50, 0x50, 0x3C, 0x00 }, /* 'y' */
    { 0x44, 0x64, 0x54, 0x4C, 0x44, 0x00 }, /* 'z' */
    { 0x00, 0x08, 0x36, 0x41, 0x00, 0x00 }, /* '{' */
    { 0x00, 0x00, 0x7F, 0x00, 0x00, 0x00 }, /* '|' */
    { 0x00, 0x41, 0x36, 0x08, 0x00, 0x00 }, /* '}' */
    { 0x08, 0x08, 0x2A, 0x1C, 0x08, 0x00 }, /* '~' */
};

static void draw_char(uint16_t x, uint16_t y, char c,
                      uint8_t scale, uint16_t fg, uint16_t bg)
{
    if (c < FONT_FIRST || c > FONT_LAST) c = '?';
    const uint8_t *glyph = font6x8[c - FONT_FIRST];
    uint8_t fg_hi = fg >> 8, fg_lo = fg & 0xFF;
    uint8_t bg_hi = bg >> 8, bg_lo = bg & 0xFF;

    set_window(x, y, x + FONT_W * scale - 1, y + FONT_H * scale - 1);
    cs_sel(); dc_data();

    for (int row = 0; row < FONT_H; row++) {
        for (int sr = 0; sr < scale; sr++) {
            for (int col = 0; col < FONT_W; col++) {
                uint8_t lit = (glyph[col] >> row) & 1;
                uint8_t hi  = lit ? fg_hi : bg_hi;
                uint8_t lo  = lit ? fg_lo : bg_lo;
                for (int sc = 0; sc < scale; sc++) {
                    disp_write_byte(hi);
                    disp_write_byte(lo);
                }
            }
        }
    }
    cs_desel();
}

static void draw_string(uint16_t x, uint16_t y, const char *s,
                        uint8_t scale, uint16_t fg, uint16_t bg)
{
    uint16_t cx = x, cy = y;
    uint16_t cw = FONT_W * scale, ch = FONT_H * scale;
    while (*s) {
        if (cx + cw > LCD_W) { cx = x; cy += ch; }
        if (cy + ch > LCD_H) break;
        draw_char(cx, cy, *s++, scale, fg, bg);
        cx += cw;
    }
}

/* Draw a string centred horizontally at row y */
static void draw_string_centred(uint16_t y, const char *s,
                                uint8_t scale, uint16_t fg, uint16_t bg)
{
    uint16_t pw = (uint16_t)(strlen(s) * FONT_W * scale);
    uint16_t x  = (LCD_W > pw) ? (LCD_W - pw) / 2 : 0;
    draw_string(x, y, s, scale, fg, bg);
}

/* ═══════════════════════════════════════════════════════════════
 * Color quiz
 * ═══════════════════════════════════════════════════════════════
 *
 * Layout (portrait 240×320):
 *
 *   ┌──────────────────────────────┐  y=0
 *   │   "What color is this?"      │  prompt area  (h=40)
 *   ├──────────────────────────────┤  y=40
 *   │                              │
 *   │     background colour        │  colour swatch (h=140)
 *   │                              │
 *   ├──────────────────────────────┤  y=180
 *   │   [  LEFT CHOICE  ]          │  button A      (h=60)
 *   ├──────────────────────────────┤  y=240 (+20 gap)
 *   │   [ RIGHT CHOICE  ]          │  button B      (h=60)
 *   └──────────────────────────────┘  y=320
 */

#define BTN_H        60
#define BTN_GAP      10
#define SWATCH_Y     40
#define SWATCH_H     130
#define BTN_A_Y      (SWATCH_Y + SWATCH_H + BTN_GAP)   /* 180 */
#define BTN_B_Y      (BTN_A_Y + BTN_H + BTN_GAP)       /* 250 */
#define BTN_W        (LCD_W - 20)  /* 220 px, 10 px margin each side */
#define BTN_X        10

/* Colour table for the quiz */
typedef struct { uint16_t rgb565; const char *name; } quiz_color_t;

static const quiz_color_t quiz_colors[] = {
    { COLOR_RED,     "RED"     },
    { COLOR_GREEN,   "GREEN"   },
    { COLOR_BLUE,    "BLUE"    },
    { COLOR_YELLOW,  "YELLOW"  },
    { COLOR_CYAN,    "CYAN"    },
    { COLOR_MAGENTA, "MAGENTA" },
    { COLOR_WHITE,   "WHITE"   },
    { COLOR_ORANGE,  "ORANGE"  },
    { COLOR_PURPLE,  "PURPLE"  },
};
#define N_QUIZ_COLORS ARRAY_SIZE(quiz_colors)

/* Draw a rounded-ish button (just a filled rect with a label) */
static void draw_button(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                        const char *label, uint16_t bg, uint16_t fg)
{
    fill_rect(x, y, w, h, bg);
    /* 1-px white border */
    fill_rect(x,         y,         w, 1,  COLOR_WHITE);
    fill_rect(x,         y + h - 1, w, 1,  COLOR_WHITE);
    fill_rect(x,         y,         1, h,  COLOR_WHITE);
    fill_rect(x + w - 1, y,         1, h,  COLOR_WHITE);

    /* Centre label inside button */
    uint8_t  sc  = 2;
    uint16_t tw  = (uint16_t)(strlen(label) * FONT_W * sc);
    uint16_t th  = FONT_H * sc;
    uint16_t tx  = x + (w > tw ? (w - tw) / 2 : 0);
    uint16_t ty  = y + (h > th ? (h - th) / 2 : 0);
    draw_string(tx, ty, label, sc, fg, bg);
}

/* Run one round of the colour quiz.
 * Returns true if the user answered correctly. */
static bool run_quiz_round(uint32_t *seed)
{
    /* Pick a random colour to show */
    *seed = *seed * 1664525u + 1013904223u;    /* LCG */
    uint8_t ci = (uint8_t)((*seed >> 16) % N_QUIZ_COLORS);
    uint16_t bg_color = quiz_colors[ci].rgb565;

    /* Pick a wrong answer (different index) */
    *seed = *seed * 1664525u + 1013904223u;
    uint8_t wrong = (uint8_t)((*seed >> 16) % (N_QUIZ_COLORS - 1));
    if (wrong >= ci) wrong++;                  /* skip correct index */

    /* Randomly place correct answer in button A or B */
    *seed = *seed * 1664525u + 1013904223u;
    bool correct_is_A = (*seed >> 16) & 1;

    const char *label_A = correct_is_A ? quiz_colors[ci].name
                                       : quiz_colors[wrong].name;
    const char *label_B = correct_is_A ? quiz_colors[wrong].name
                                       : quiz_colors[ci].name;

    /* ── Draw screen ── */
    fill_screen(COLOR_BLACK);

    /* Prompt */
    draw_string_centred(10, "What color is this?", 2, COLOR_WHITE, COLOR_BLACK);

    /* Colour swatch */
    fill_rect(10, SWATCH_Y, LCD_W - 20, SWATCH_H, bg_color);
    /* thin white border around swatch */
    fill_rect(10,            SWATCH_Y,              LCD_W-20, 1, COLOR_WHITE);
    fill_rect(10,            SWATCH_Y + SWATCH_H-1, LCD_W-20, 1, COLOR_WHITE);
    fill_rect(10,            SWATCH_Y,              1, SWATCH_H, COLOR_WHITE);
    fill_rect(LCD_W-10-1,    SWATCH_Y,              1, SWATCH_H, COLOR_WHITE);

    /* Buttons */
    draw_button(BTN_X, BTN_A_Y, BTN_W, BTN_H, label_A, COLOR_BLUE,  COLOR_WHITE);
    draw_button(BTN_X, BTN_B_Y, BTN_W, BTN_H, label_B, COLOR_BLUE,  COLOR_WHITE);

    /* ── Wait for touch ── */
    touch_point_t pt = touch_wait();

    /* Determine which button was hit */
    bool hit_A = (pt.x >= BTN_X && pt.x <= BTN_X + BTN_W &&
                  pt.y >= BTN_A_Y && pt.y <= BTN_A_Y + BTN_H);
    bool hit_B = (pt.x >= BTN_X && pt.x <= BTN_X + BTN_W &&
                  pt.y >= BTN_B_Y && pt.y <= BTN_B_Y + BTN_H);

    bool answered_A   = hit_A;
    bool answered_correctly = (answered_A && correct_is_A) ||
                              (!answered_A && !correct_is_A && hit_B);

    /* If touch landed outside both buttons, redraw and try again */
    if (!hit_A && !hit_B) {
        LOG_WRN("Touch outside buttons (%d,%d), ignoring", pt.x, pt.y);
        printk("Buttons are located at x=%d, y=%d and y=%d, with width %d and height %d\n", BTN_X, BTN_A_Y, BTN_B_Y, BTN_W, BTN_H);
        return run_quiz_round(seed);   /* tail-recurse for one retry */
    }

    LOG_INF("User picked %s, correct=%s",
            answered_A ? label_A : label_B,
            answered_correctly ? "YES" : "NO");

    /* ── Show result ── */
    fill_screen(answered_correctly ? COLOR_GREEN : COLOR_RED);

    if (answered_correctly) {
        draw_string_centred(120, "CORRECT!", 3, COLOR_BLACK, COLOR_GREEN);
        draw_string_centred(155, "Well done", 2, COLOR_BLACK, COLOR_GREEN);
    } else {
        draw_string_centred(110, "WRONG!", 3, COLOR_WHITE, COLOR_RED);
        /* Show what the answer was */
        char msg[24];
        snprintf(msg, sizeof(msg), "It was %s", quiz_colors[ci].name);
        draw_string_centred(148, msg, 2, COLOR_WHITE, COLOR_RED);
    }

    k_msleep(2500);
    return answered_correctly;
}

/* ═══════════════════════════════════════════════════════════════
 * Color cycle (original test, kept intact)
 * ═══════════════════════════════════════════════════════════════ */
static void show_complete_screen(void)
{
    fill_screen(COLOR_BLACK);
    const uint8_t  scale    = 3;
    const uint16_t char_h   = FONT_H * scale;
    const uint16_t line_gap = 8;
    uint16_t total_h = 2 * char_h + line_gap;
    uint16_t y0      = (LCD_H - total_h) / 2;

    draw_string_centred(y0,                  "color test", scale,
                        COLOR_WHITE, COLOR_BLACK);
    draw_string_centred(y0 + char_h + line_gap, "complete", scale,
                        COLOR_WHITE, COLOR_BLACK);
}

static void run_color_cycle(void)
{
    static const uint16_t colors[] = {
        COLOR_RED, COLOR_GREEN, COLOR_BLUE, COLOR_YELLOW,
        COLOR_CYAN, COLOR_MAGENTA, COLOR_WHITE, COLOR_BLACK,
    };
    static const char *const names[] = {
        "RED","GREEN","BLUE","YELLOW","CYAN","MAGENTA","WHITE","BLACK",
    };
    const int n = ARRAY_SIZE(colors);

    for (int i = 0; i < n; i++) {
        LOG_INF("Filling: %s", names[i]);
        fill_screen(colors[i]);
        // also write the name of the color in the middle of the screen for visual confirmation
        if (colors[i] != COLOR_WHITE) {
            // for black background, use white text
            draw_string_centred(150, names[i], 4, COLOR_WHITE, colors[i]);
        } else {
            draw_string_centred(150, names[i], 4, COLOR_BLACK, colors[i]);
        }
        k_msleep(1000);
    }
    LOG_INF("Color test complete");
    show_complete_screen();
    k_msleep(3000);
}

/* ═══════════════════════════════════════════════════════════════
 * Entry point
 * ═══════════════════════════════════════════════════════════════ */
int main(void)
{
    LOG_INF("ILI9341 + XPT2046 test starting");

    /* ── Display SPI ── */
    spi_disp = DEVICE_DT_GET(SPI_DISP_NODE);
    if (!device_is_ready(spi_disp)) {
        LOG_ERR("Display SPI not ready"); return -1;
    }

    /* ── Touch SPI ── */
    spi_touch = DEVICE_DT_GET(SPI_TOUCH_NODE);
    if (!device_is_ready(spi_touch)) {
        LOG_ERR("Touch SPI not ready"); return -1;
    }

    /* ── GPIOs ── */
    if (!gpio_is_ready_dt(&dc_pin)  || !gpio_is_ready_dt(&rst_pin) ||
        !gpio_is_ready_dt(&cs_pin)  || !gpio_is_ready_dt(&tcs_pin) ||
        !gpio_is_ready_dt(&irq_pin)) {
        LOG_ERR("GPIO not ready"); return -1;
    }

    gpio_pin_configure_dt(&dc_pin,  GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&rst_pin, GPIO_OUTPUT_ACTIVE);
    gpio_pin_configure_dt(&cs_pin,  GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&tcs_pin, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&irq_pin, GPIO_INPUT);

    cs_desel();
    tcs_desel();

    /* ── Init display ── */
    ili9341_reset();
    ili9341_init_seq();

    /* ── Seed for quiz randomisation ── */
    uint32_t seed = k_cycle_get_32();

    for (;;) {
        /* 1. Original color cycle */
        run_color_cycle();

        /* 2. Touch quiz – 3 rounds */
        LOG_INF("Starting touch quiz");
        int score = 0;
        const int rounds = 3;
        for (int r = 0; r < rounds; r++) {
            if (run_quiz_round(&seed)) score++;
        }

        /* 3. Score summary */
        fill_screen(COLOR_BLACK);
        char score_str[20];
        snprintf(score_str, sizeof(score_str), "Score: %d/%d", score, rounds);
        draw_string_centred(130, score_str, 3, COLOR_YELLOW, COLOR_BLACK);
        draw_string_centred(165, "Touch to replay", 2, COLOR_WHITE, COLOR_BLACK);
        touch_wait();
    }

    return 0;
}