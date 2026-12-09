#include "oled.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"

#define OLED_SDA_GPIO       GPIO_NUM_6   // XIAO D4
#define OLED_SCL_GPIO       GPIO_NUM_7   // XIAO D5
#define OLED_I2C_PORT       I2C_NUM_0
#define OLED_I2C_ADDRESS    0x3C         // Change to 0x3D if required
#define OLED_I2C_HZ         400000       // 400 kHz fast mode (use 100000 if the display glitches)
#define OLED_WIDTH          128
#define OLED_HEIGHT         64
#define OLED_BUF_SIZE       (OLED_WIDTH * OLED_HEIGHT / 8)
#define OLED_TIMEOUT_MS     1000

static const char *TAG = "OLED";
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static uint8_t s_fb[OLED_BUF_SIZE];
static bool s_ready;

static esp_err_t write_cmds(const uint8_t *cmd, size_t len)
{
    uint8_t packet[32];
    if (len > sizeof(packet) - 1) return ESP_ERR_INVALID_SIZE;
    packet[0] = 0x00;                 // SSD1306 command control byte
    memcpy(packet + 1, cmd, len);
    return i2c_master_transmit(s_dev, packet, len + 1, OLED_TIMEOUT_MS);
}

/* Send the whole framebuffer (all 8 pages). Used for init and clear. */
static esp_err_t flush_fb(void)
{
    const uint8_t window[] = {0x21, 0x00, 0x7F, 0x22, 0x00, 0x07};
    esp_err_t err = write_cmds(window, sizeof(window));
    if (err != ESP_OK) return err;

    uint8_t packet[17];
    packet[0] = 0x40;                 // SSD1306 display-data control byte
    for (size_t i = 0; i < OLED_BUF_SIZE; i += 16) {
        memcpy(packet + 1, s_fb + i, 16);
        err = i2c_master_transmit(s_dev, packet, sizeof(packet), OLED_TIMEOUT_MS);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

/* Send only pages first..last (each page = 8 pixel rows, 128 bytes),
   one I2C transaction per page. Much faster than a full flush. */
static esp_err_t flush_pages(uint8_t first, uint8_t last)
{
    const uint8_t window[] = {0x21, 0x00, 0x7F, 0x22, first, last};
    esp_err_t err = write_cmds(window, sizeof(window));
    if (err != ESP_OK) return err;

    uint8_t packet[1 + OLED_WIDTH];
    packet[0] = 0x40;                 // SSD1306 display-data control byte
    for (uint8_t page = first; page <= last; ++page) {
        memcpy(packet + 1, s_fb + (size_t)page * OLED_WIDTH, OLED_WIDTH);
        err = i2c_master_transmit(s_dev, packet, sizeof(packet), OLED_TIMEOUT_MS);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

static void pixel(int x, int y, bool on)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) return;
    size_t i = (size_t)(y / 8) * OLED_WIDTH + (size_t)x;
    uint8_t mask = (uint8_t)(1U << (y & 7));
    if (on) s_fb[i] |= mask;
    else s_fb[i] &= (uint8_t)~mask;
}

/* 5x7 font for uppercase A-Z, digits 0-9, and common punctuation.
   Each byte is one vertical column, with bit 0 at the top. */
static const uint8_t *glyph(char ch)
{
    static const uint8_t blank[5] = {0,0,0,0,0};
    static const uint8_t letters[26][5] = {
        {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36},
        {0x3E,0x41,0x41,0x41,0x22}, {0x7F,0x41,0x41,0x22,0x1C},
        {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01},
        {0x3E,0x41,0x49,0x49,0x7A}, {0x7F,0x08,0x08,0x08,0x7F},
        {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01},
        {0x7F,0x08,0x14,0x22,0x41}, {0x7F,0x40,0x40,0x40,0x40},
        {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F},
        {0x3E,0x41,0x41,0x41,0x3E}, {0x7F,0x09,0x09,0x09,0x06},
        {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46},
        {0x46,0x49,0x49,0x49,0x31}, {0x01,0x01,0x7F,0x01,0x01},
        {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F},
        {0x3F,0x40,0x38,0x40,0x3F}, {0x63,0x14,0x08,0x14,0x63},
        {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}
    };
    static const uint8_t digits[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00},
        {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
        {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39},
        {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
        {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}
    };
    static const uint8_t dash[5]  = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t dot[5]   = {0x00,0x60,0x60,0x00,0x00};
    static const uint8_t colon[5] = {0x00,0x36,0x36,0x00,0x00};
    static const uint8_t slash[5] = {0x20,0x10,0x08,0x04,0x02};

    ch = (char)toupper((unsigned char)ch);
    if (ch >= 'A' && ch <= 'Z') return letters[ch - 'A'];
    if (ch >= '0' && ch <= '9') return digits[ch - '0'];
    switch (ch) {
        case '-': return dash;
        case '.': return dot;
        case ':': return colon;
        case '/': return slash;
        default: return blank;
    }
}

static void draw_char(int x, int y, char ch)
{
    const uint8_t *g = glyph(ch);
    for (int col = 0; col < 5; ++col)
        for (int row = 0; row < 7; ++row)
            pixel(x + col, y + row, (g[col] & (1U << row)) != 0);
}

static void draw_centered(int y, const char *text)
{
    if (!text) return;
    size_t n = strlen(text);
    if (n > 21) n = 21;              // 21 characters fit in 128 pixels
    int width = n ? (int)n * 6 - 1 : 0;
    int x = (OLED_WIDTH - width) / 2;
    for (size_t i = 0; i < n; ++i, x += 6) draw_char(x, y, text[i]);
}

esp_err_t oled_init(void)
{
    if (s_ready) return ESP_OK;

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = OLED_I2C_PORT,
        .sda_io_num = OLED_SDA_GPIO,
        .scl_io_num = OLED_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_I2C_ADDRESS,
        .scl_speed_hz = OLED_I2C_HZ,
    };

    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Adding OLED device failed: %s", esp_err_to_name(err));
        (void)i2c_del_master_bus(s_bus);
        s_bus = NULL;
        return err;
    }

    const uint8_t init_seq[] = {
        0xAE,             // display off
        0xD5, 0x80,       // clock
        0xA8, 0x3F,       // multiplex: 1/64
        0xD3, 0x00,       // display offset
        0x40,             // start line
        0x8D, 0x14,       // charge pump on
        0x20, 0x00,       // horizontal addressing
        0xA1,             // segment remap
        0xC8,             // COM scan direction
        0xDA, 0x12,       // COM pins for 128x64
        0x81, 0x7F,       // contrast
        0xD9, 0xF1,       // pre-charge
        0xDB, 0x40,       // VCOMH
        0xA4, 0xA6,       // RAM display, normal mode
        0x2E,             // stop scrolling
        0xAF              // display on
    };

    err = write_cmds(init_seq, sizeof(init_seq));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SSD1306 init commands failed: %s", esp_err_to_name(err));
        return err;
    }

    s_ready = true;
    memset(s_fb, 0, sizeof(s_fb));
    err = flush_fb();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Initial clear failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "SSD1306 ready: 128x64, address 0x%02X, %d Hz",
             OLED_I2C_ADDRESS, OLED_I2C_HZ);
    return ESP_OK;
}

esp_err_t oled_clear(void)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    memset(s_fb, 0, sizeof(s_fb));
    return flush_fb();
}

esp_err_t oled_show_text(const char *line1, const char *line2)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    memset(s_fb, 0, sizeof(s_fb));
    draw_centered(18, line1);        // rows 18-24 -> pages 2-3
    draw_centered(40, line2);        // rows 40-46 -> page 5
    return flush_pages(2, 5);        // only send the pages that hold text
}