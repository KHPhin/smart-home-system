
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdint.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "dht.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_https_ota.h"
#include "esp_http_client.h"
#include "esp_partition.h"
#include "esp_ota_ops.h"
#include "mbedtls/md5.h"
#include "nvs_flash.h"
#include "esp_rmaker_core.h"
#include "esp_rmaker_system_ctrl.h"
#include "esp_rmaker_ota.h"
#include "esp_rmaker_standard_devices.h"
#include "esp_rmaker_standard_types.h"
#include "app_network.h"
#include "app_insights.h"

// =====================================================
// 1. GPIO CONFIGURATION
// =====================================================

#define PIR_GPIO        GPIO_NUM_4
#define LED_GPIO        GPIO_NUM_5
#define APP_LED_GPIO    GPIO_NUM_20  // XIAO D7; requires USB Serial/JTAG console, not UART0
#define BUZZER_GPIO     GPIO_NUM_3
#define DHT11_GPIO      GPIO_NUM_10
#define WIFI_RESET_BUTTON_GPIO GPIO_NUM_21 // XIAO D6; external button to GND

#define OLED_SDA        GPIO_NUM_6
#define OLED_SCL        GPIO_NUM_7

#define OLED_ADDRESS    0x3C
#define OLED_WIDTH      128
#define OLED_HEIGHT     64

#define PIR_WARMUP_MS   30000
#define PIR_FILTER_SAMPLES 5       // Use an odd number for majority voting
#define PIR_FILTER_INTERVAL_MS 40  // Time between GPIO samples
// Detect continuous movement for 10s only then will trigger alarm.
#define PIR_MOTION_CONFIRMATION_MS 10000
#define DHT11_SAMPLE_PERIOD_MS 5000
#define RMAKER_ENV_REPORT_PERIOD_MS 60000
#define WIFI_RESET_BUTTON_DEBOUNCE_MS 50

static const char *TAG = "SMART_HOME";

// =====================================================
// 2. FREERTOS VARIABLES
// =====================================================

typedef struct {
    bool motion_detected;
} sensor_event_t;

typedef enum {
    OTA_DISPLAY_IDLE = 0,
    OTA_DISPLAY_DOWNLOADING,
    OTA_DISPLAY_SUCCESS,
    OTA_DISPLAY_FAILED
} ota_display_status_t;

typedef struct {
    bool motion_detected;
    bool alarm_active;
    bool environment_valid;
    int16_t temperature_tenths;
    int16_t humidity_tenths;
    ota_display_status_t ota_status;
    int ota_progress;
} display_state_t;

// Binary semaphore
static SemaphoreHandle_t pir_semaphore = NULL;
static SemaphoreHandle_t display_state_mutex = NULL;

// Separate queues for output tasks
static QueueHandle_t led_queue = NULL;
static QueueHandle_t buzzer_queue = NULL;

static TaskHandle_t oled_task_handle = NULL;
static display_state_t current_display_state = {0};

static esp_rmaker_param_t *motion_param = NULL;
static esp_rmaker_param_t *app_led_power_param = NULL;
static esp_rmaker_param_t *temperature_param = NULL;
static esp_rmaker_param_t *humidity_param = NULL;

// =====================================================
// 3. OLED VARIABLES
// =====================================================

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t oled_dev;

static uint8_t oled_buffer[
    OLED_WIDTH * OLED_HEIGHT / 8
];

// =====================================================
// 4. OLED FONT (5x7)
// =====================================================

static const uint8_t *get_glyph(char c)
{
    static const uint8_t blank[5] =
        {0, 0, 0, 0, 0};

    static const uint8_t A[5] =
        {0x7E, 0x11, 0x11, 0x11, 0x7E};

    static const uint8_t C[5] =
        {0x3E, 0x41, 0x41, 0x41, 0x22};

    static const uint8_t D[5] =
        {0x7F, 0x41, 0x41, 0x22, 0x1C};

    static const uint8_t E[5] =
        {0x7F, 0x49, 0x49, 0x49, 0x41};

    // Letter F (required for the text "LED: OFF")
    static const uint8_t F[5] =
        {0x7F, 0x09, 0x09, 0x09, 0x01};

    static const uint8_t H[5] =
        {0x7F, 0x08, 0x08, 0x08, 0x7F};

    static const uint8_t I[5] =
        {0x00, 0x41, 0x7F, 0x41, 0x00};

    static const uint8_t L[5] =
        {0x7F, 0x40, 0x40, 0x40, 0x40};

    static const uint8_t M[5] =
        {0x7F, 0x02, 0x0C, 0x02, 0x7F};

    static const uint8_t N[5] =
        {0x7F, 0x04, 0x08, 0x10, 0x7F};

    static const uint8_t O[5] =
        {0x3E, 0x41, 0x41, 0x41, 0x3E};

    // Letter P (required for "PIR WARMUP")
    static const uint8_t P[5] =
        {0x7F, 0x09, 0x09, 0x09, 0x06};

    static const uint8_t R[5] =
        {0x7F, 0x09, 0x19, 0x29, 0x46};

    static const uint8_t S[5] =
        {0x46, 0x49, 0x49, 0x49, 0x31};

    static const uint8_t T[5] =
        {0x01, 0x01, 0x7F, 0x01, 0x01};

    static const uint8_t U[5] =
        {0x3F, 0x40, 0x40, 0x40, 0x3F};

    // Letter W (required for "PIR WARMUP")
    static const uint8_t W[5] =
        {0x7F, 0x20, 0x18, 0x20, 0x7F};

    static const uint8_t Y[5] =
        {0x03, 0x04, 0x78, 0x04, 0x03};

    static const uint8_t digits[10][5] = {
        {0x3E, 0x51, 0x49, 0x45, 0x3E},
        {0x00, 0x42, 0x7F, 0x40, 0x00},
        {0x42, 0x61, 0x51, 0x49, 0x46},
        {0x21, 0x41, 0x45, 0x4B, 0x31},
        {0x18, 0x14, 0x12, 0x7F, 0x10},
        {0x27, 0x45, 0x45, 0x45, 0x39},
        {0x3C, 0x4A, 0x49, 0x49, 0x30},
        {0x01, 0x71, 0x09, 0x05, 0x03},
        {0x36, 0x49, 0x49, 0x49, 0x36},
        {0x06, 0x49, 0x49, 0x29, 0x1E}
    };

    static const uint8_t COLON[5] =
        {0x00, 0x36, 0x36, 0x00, 0x00};

    static const uint8_t PERCENT[5] =
        {0x63, 0x13, 0x08, 0x64, 0x63};

    if (c >= '0' && c <= '9')
        return digits[c - '0'];

    switch (c)
    {
        case 'A': return A;
        case 'C': return C;
        case 'D': return D;
        case 'E': return E;
        case 'F': return F;
        case 'H': return H;
        case 'I': return I;
        case 'L': return L;
        case 'M': return M;
        case 'N': return N;
        case 'O': return O;
        case 'P': return P;
        case 'R': return R;
        case 'S': return S;
        case 'T': return T;
        case 'U': return U;
        case 'W': return W;
        case 'Y': return Y;
        case ':': return COLON;
        case '%': return PERCENT;
        case ' ': return blank;

        default:
            return blank;
    }
}

// =====================================================
// 5. OLED LOW-LEVEL FUNCTIONS
// =====================================================

static void oled_command(uint8_t command)
{
    uint8_t data[2] = {
        0x00,
        command
    };

    ESP_ERROR_CHECK(
        i2c_master_transmit(
            oled_dev,
            data,
            sizeof(data),
            1000
        )
    );
}

static void oled_update(void)
{
    uint8_t packet[OLED_WIDTH + 1];

    packet[0] = 0x40;

    for (int page = 0; page < 8; page++)
    {
        oled_command(0xB0 + page);
        oled_command(0x00);
        oled_command(0x10);

        memcpy(
            &packet[1],
            &oled_buffer[page * OLED_WIDTH],
            OLED_WIDTH
        );

        ESP_ERROR_CHECK(
            i2c_master_transmit(
                oled_dev,
                packet,
                sizeof(packet),
                1000
            )
        );
    }
}

static void oled_clear(void)
{
    memset(
        oled_buffer,
        0,
        sizeof(oled_buffer)
    );
}

static void oled_draw_text(
    int x,
    int page,
    const char *text
)
{
    if (page < 0 || page >= 8)
        return;

    while (*text && x <= OLED_WIDTH - 6)
    {
        const uint8_t *glyph = get_glyph(*text);

        for (int col = 0; col < 5; col++)
        {
            oled_buffer[
                page * OLED_WIDTH + x + col
            ] = glyph[col];
        }

        x += 6;
        text++;
    }
}

static void oled_draw_pixel(int x, int y)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT)
        return;

    size_t index = (size_t)(y / 8) * OLED_WIDTH + (size_t)x;
    oled_buffer[index] |= (uint8_t)(1U << (y & 7));
}

static void oled_draw_progress_bar(int x, int y, int width, int height, int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;

    /* Outline */
    for (int i = 0; i < width; ++i) {
        oled_draw_pixel(x + i, y);
        oled_draw_pixel(x + i, y + height - 1);
    }
    for (int j = 0; j < height; ++j) {
        oled_draw_pixel(x, y + j);
        oled_draw_pixel(x + width - 1, y + j);
    }

    /* Filled portion */
    int inner_width = width - 2;
    int filled_width = (inner_width * percent) / 100;
    for (int i = 0; i < filled_width; ++i) {
        for (int j = 1; j < height - 1; ++j) {
            oled_draw_pixel(x + 1 + i, y + j);
        }
    }
}

static void oled_draw_home_icon(int x, int y)
{
    static const uint16_t rows[16] = {
        0x0180, 0x03C0, 0x07E0, 0x0FF0,
        0x1FF8, 0x3FFC, 0x7FFE, 0xFFFF,
        0x3FFC, 0x2004, 0x2004, 0x2004,
        0x2184, 0x2184, 0x2184, 0x3FFC
    };

    for (int row = 0; row < 16; ++row)
    {
        for (int col = 0; col < 16; ++col)
        {
            if (rows[row] & (uint16_t)(1U << (15 - col)))
            {
                int pixel_x = x + (col * 2);
                int pixel_y = y + (row * 2);
                oled_draw_pixel(pixel_x, pixel_y);
                oled_draw_pixel(pixel_x + 1, pixel_y);
                oled_draw_pixel(pixel_x, pixel_y + 1);
                oled_draw_pixel(pixel_x + 1, pixel_y + 1);
            }
        }
    }
}

// =====================================================
// 6. OLED INITIALIZATION
// =====================================================

static void oled_init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = OLED_SDA,
        .scl_io_num = OLED_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };

    ESP_ERROR_CHECK(
        i2c_new_master_bus(
            &bus_config,
            &i2c_bus
        )
    );

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_ADDRESS,
        .scl_speed_hz = 100000
    };

    ESP_ERROR_CHECK(
        i2c_master_bus_add_device(
            i2c_bus,
            &device_config,
            &oled_dev
        )
    );

    // SSD1306 initialization

    oled_command(0xAE);
    oled_command(0xD5);
    oled_command(0x80);
    oled_command(0xA8);
    oled_command(0x3F);
    oled_command(0xD3);
    oled_command(0x00);
    oled_command(0x40);
    oled_command(0x8D);
    oled_command(0x14);
    oled_command(0x20);
    oled_command(0x00);
    oled_command(0xA1);
    oled_command(0xC8);
    oled_command(0xDA);
    oled_command(0x12);
    oled_command(0x81);
    oled_command(0x7F);
    oled_command(0xD9);
    oled_command(0xF1);
    oled_command(0xDB);
    oled_command(0x40);
    oled_command(0xA4);
    oled_command(0xA6);
    oled_command(0xAF);

    oled_clear();
    oled_update();

    ESP_LOGI(TAG, "OLED initialized");
}

// =====================================================
// 7. OLED DISPLAY FUNCTIONS
// =====================================================

static void display_status(
    const display_state_t *state
)
{
    char temperature_text[20];
    char humidity_text[20];
    char progress_text[16];

    oled_clear();

    /*
     * OTA takes display priority while an update is active.
     * The normal smart-home screen is restored after OTA ends.
     */
    if (state->ota_status == OTA_DISPLAY_DOWNLOADING)
    {
        snprintf(progress_text, sizeof(progress_text), "%d%%",
                 state->ota_progress);

        oled_draw_text(0, 0, "OTA UPDATE");
        oled_draw_text(0, 2, "DOWNLOAD");
        oled_draw_text(0, 4, progress_text);
        oled_draw_progress_bar(0, 48, 120, 12, state->ota_progress);
        oled_update();
        return;
    }
    else if (state->ota_status == OTA_DISPLAY_SUCCESS)
    {
        oled_draw_text(0, 0, "OTA UPDATE");
        oled_draw_text(0, 3, "OTA DONE");
        oled_draw_text(0, 5, "100%");
        oled_update();
        return;
    }
    else if (state->ota_status == OTA_DISPLAY_FAILED)
    {
        oled_draw_text(0, 0, "OTA UPDATE");
        oled_draw_text(0, 3, "OTA FAILED");
        oled_update();
        return;
    }

    if (state->environment_valid)
    {
        snprintf(
            temperature_text,
            sizeof(temperature_text),
            "TEMP: %d C",
            state->temperature_tenths / 10
        );
        snprintf(
            humidity_text,
            sizeof(humidity_text),
            "HUMIDITY: %d%%",
            state->humidity_tenths / 10
        );
    }
    else
    {
        snprintf(temperature_text, sizeof(temperature_text), "TEMP: WAIT");
        snprintf(humidity_text, sizeof(humidity_text), "HUMIDITY: WAIT");
    }

    oled_draw_text(0, 0, "SMART HOME");
    oled_draw_text(
        0,
        1,
        state->motion_detected ? "MOTION: YES" : "MOTION: NO"
    );
    oled_draw_text(
        0,
        2,
        state->alarm_active ? "ALARM: ON" : "ALARM: OFF"
    );
    oled_draw_text(0, 4, temperature_text);
    oled_draw_text(0, 6, humidity_text);
    oled_draw_home_icon(96, 0);

    oled_update();
}

static void display_warmup(void)
{
    oled_clear();

    oled_draw_text(0, 0, "SMART HOME");
    oled_draw_text(0, 2, "PIR WARMUP");
    oled_draw_text(0, 4, "LED: OFF");
    oled_draw_home_icon(96, 0);

    oled_update();
}

// =====================================================
// 8. GPIO INITIALIZATION
// =====================================================

static void gpio_init(void)
{
    // PIR input

    gpio_config_t pir_config = {
        .pin_bit_mask = (1ULL << PIR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(
        gpio_config(&pir_config)
    );

    // Active-low external Wi-Fi reset button on GPIO21; trigger after release.
    gpio_config_t wifi_reset_button_config = {
        .pin_bit_mask = (1ULL << WIFI_RESET_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&wifi_reset_button_config));

    // LED output

    gpio_config_t led_config = {
        .pin_bit_mask = (1ULL << LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(
        gpio_config(&led_config)
    );

    gpio_set_level(LED_GPIO, 0);

    gpio_config_t app_led_config = {
        .pin_bit_mask = (1ULL << APP_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&app_led_config));
    ESP_ERROR_CHECK(gpio_set_level(APP_LED_GPIO, 0));

    ESP_LOGI(TAG, "GPIO initialized");
}

// =====================================================
// 8A. LOW-LEVEL TRIGGER BUZZER MODULE INITIALIZATION
// =====================================================

static void buzzer_init(void)
{
    // Preload HIGH before enabling output to keep an active-low
    // buzzer module OFF during startup.
    ESP_ERROR_CHECK(gpio_reset_pin(BUZZER_GPIO));
    ESP_ERROR_CHECK(gpio_set_level(BUZZER_GPIO, 1));
    ESP_ERROR_CHECK(gpio_set_direction(BUZZER_GPIO, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(BUZZER_GPIO, 1));

    ESP_LOGI(TAG, "Active-low buzzer module ready: GPIO %d, initial state OFF",
             BUZZER_GPIO);
}

// =====================================================
// 9. PIR GPIO INTERRUPT SERVICE ROUTINE
// =====================================================

static void IRAM_ATTR pir_isr_handler(void *arg)
{
    BaseType_t higher_priority_task_woken =
        pdFALSE;

    xSemaphoreGiveFromISR(
        pir_semaphore,
        &higher_priority_task_woken
    );

    if (higher_priority_task_woken == pdTRUE)
    {
        portYIELD_FROM_ISR();
    }
}

static void report_motion_state(bool motion_detected)
{
    if (motion_param == NULL)
    {
        ESP_LOGE(TAG, "RainMaker motion parameter is not initialized");
        return;
    }

    esp_err_t err = esp_rmaker_param_update_and_report(
        motion_param,
        esp_rmaker_bool(motion_detected)
    );
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Could not report motion state to RainMaker: %s",
                 esp_err_to_name(err));
    }
}

static esp_err_t app_led_write_cb(const esp_rmaker_device_t *device,
                                  const esp_rmaker_param_t *param,
                                  const esp_rmaker_param_val_t val,
                                  void *priv_data,
                                  esp_rmaker_write_ctx_t *ctx)
{
    (void)device;
    (void)priv_data;
    (void)ctx;

    if (param != app_led_power_param ||
        val.type != RMAKER_VAL_TYPE_BOOLEAN)
    {
        ESP_LOGE(TAG, "Invalid RainMaker app LED write request");
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = gpio_set_level(APP_LED_GPIO, val.val.b ? 1 : 0);
    if (err == ESP_OK)
    {
        err = esp_rmaker_param_update_and_report(param, val);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Could not apply/report app LED command: %s",
                 esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "App LED set to %s", val.val.b ? "ON" : "OFF");
    return ESP_OK;
}

static void report_environment(int16_t temperature_tenths,
                               int16_t humidity_tenths)
{
    if (temperature_param == NULL || humidity_param == NULL)
    {
        ESP_LOGE(TAG, "RainMaker environment parameters are not initialized");
        return;
    }

    esp_err_t err = esp_rmaker_param_update_and_report(
        temperature_param,
        esp_rmaker_float((float)temperature_tenths / 10.0f)
    );
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Could not report temperature to RainMaker: %s",
                 esp_err_to_name(err));
    }

    err = esp_rmaker_param_update_and_report(
        humidity_param,
        esp_rmaker_float((float)humidity_tenths / 10.0f)
    );
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Could not report humidity to RainMaker: %s",
                 esp_err_to_name(err));
    }
}

static void update_display_motion(bool motion_detected)
{
    if (xSemaphoreTake(display_state_mutex, portMAX_DELAY) != pdTRUE)
    {
        ESP_LOGE(TAG, "Could not lock display state for motion update");
        return;
    }

    current_display_state.motion_detected = motion_detected;
    xSemaphoreGive(display_state_mutex);
    xTaskNotifyGive(oled_task_handle);
}

static void update_display_alarm(bool alarm_active)
{
    if (xSemaphoreTake(display_state_mutex, portMAX_DELAY) != pdTRUE)
    {
        ESP_LOGE(TAG, "Could not lock display state for alarm update");
        return;
    }

    current_display_state.alarm_active = alarm_active;
    xSemaphoreGive(display_state_mutex);
    xTaskNotifyGive(oled_task_handle);
}

static void update_display_environment(int16_t temperature_tenths,
                                       int16_t humidity_tenths)
{
    if (xSemaphoreTake(display_state_mutex, portMAX_DELAY) != pdTRUE)
    {
        ESP_LOGE(TAG, "Could not lock display state for DHT11 update");
        return;
    }

    current_display_state.environment_valid = true;
    current_display_state.temperature_tenths = temperature_tenths;
    current_display_state.humidity_tenths = humidity_tenths;
    xSemaphoreGive(display_state_mutex);
    if (oled_task_handle != NULL) {
        xTaskNotifyGive(oled_task_handle);
    }
}

static void update_display_ota(ota_display_status_t status, int percent)
{
    if (display_state_mutex == NULL) {
        return;
    }

    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;

    if (xSemaphoreTake(display_state_mutex, portMAX_DELAY) == pdTRUE)
    {
        current_display_state.ota_status = status;
        current_display_state.ota_progress = percent;
        xSemaphoreGive(display_state_mutex);

        if (oled_task_handle != NULL) {
            xTaskNotifyGive(oled_task_handle);
        }
    }
}

// =====================================================
// PIR INPUT FILTER
// Take five samples, 40 ms apart, and accept the majority state.
// This rejects brief electrical glitches; it cannot remove genuine
// false triggers generated by the PIR module or its environment.
// =====================================================

static bool pir_read_filtered(void)
{
    int high_count = 0;

    for (int i = 0; i < PIR_FILTER_SAMPLES; i++)
    {
        if (gpio_get_level(PIR_GPIO) == 1)
        {
            high_count++;
        }

        if (i < PIR_FILTER_SAMPLES - 1)
        {
            vTaskDelay(pdMS_TO_TICKS(PIR_FILTER_INTERVAL_MS));
        }
    }

    return (high_count >= ((PIR_FILTER_SAMPLES / 2) + 1));
}

// =====================================================
// 10. TASK 1: PIR SENSOR MONITORING
// Priority: 5
// Trigger: Binary Semaphore
// =====================================================

static void sensor_monitor_task(void *pvParameters)
{
    sensor_event_t event;

    bool previous_motion = false;

    ESP_LOGI(TAG, "PIR warmup started");

    // PIR stabilization period
    vTaskDelay(
        pdMS_TO_TICKS(PIR_WARMUP_MS)
    );

    ESP_LOGI(TAG, "PIR sensor ready");

    // Install GPIO ISR service
    esp_err_t isr_result =
        gpio_install_isr_service(ESP_INTR_FLAG_IRAM);

    if (isr_result != ESP_OK &&
        isr_result != ESP_ERR_INVALID_STATE)
    {
        ESP_LOGE(TAG, "ISR service installation failed");
        vTaskDelete(NULL);
    }

    // Attach ISR handler
    ESP_ERROR_CHECK(
        gpio_isr_handler_add(
            PIR_GPIO,
            pir_isr_handler,
            NULL
        )
    );

    // Configure both rising and falling edges
    ESP_ERROR_CHECK(
        gpio_set_intr_type(
            PIR_GPIO,
            GPIO_INTR_ANYEDGE
        )
    );

    // Initial sensor reading using majority-vote filtering
    bool current_motion = pir_read_filtered();
    TickType_t motion_start_tick = current_motion ? xTaskGetTickCount() : 0;
    bool motion_actions_triggered = false;

    event.motion_detected = false;

    xQueueOverwrite(
        led_queue,
        &event
    );

    update_display_motion(current_motion);

    xQueueOverwrite(buzzer_queue, &event);
    update_display_alarm(false);

    report_motion_state(current_motion);
    previous_motion = current_motion;

    // Enable PIR interrupt
    ESP_ERROR_CHECK(
        gpio_intr_enable(PIR_GPIO)
    );

    ESP_LOGI(TAG, "PIR interrupt enabled");

    while (1)
    {
        TickType_t wait_ticks = portMAX_DELAY;
        if (previous_motion && !motion_actions_triggered)
        {
            TickType_t elapsed_ticks = xTaskGetTickCount() - motion_start_tick;
            TickType_t confirmation_ticks =
                pdMS_TO_TICKS(PIR_MOTION_CONFIRMATION_MS);
            wait_ticks = elapsed_ticks >= confirmation_ticks
                ? 0
                : confirmation_ticks - elapsed_ticks;
        }

        BaseType_t event_received = xSemaphoreTake(pir_semaphore, wait_ticks);
        if (event_received == pdTRUE ||
            (previous_motion && !motion_actions_triggered))
        {
            current_motion = pir_read_filtered();

            if (current_motion != previous_motion)
            {
                update_display_motion(current_motion);
                report_motion_state(current_motion);

                if (current_motion)
                {
                    motion_start_tick = xTaskGetTickCount();
                    motion_actions_triggered = false;
                    ESP_LOGI(TAG, "Motion detected; waiting %d ms for confirmation",
                             PIR_MOTION_CONFIRMATION_MS);
                }
                else
                {
                    motion_actions_triggered = false;
                    event.motion_detected = false;
                    xQueueOverwrite(led_queue, &event);
                    xQueueOverwrite(buzzer_queue, &event);
                    update_display_alarm(false);
                    ESP_LOGI(
                        TAG,
                        "Motion cleared"
                    );
                }

                previous_motion = current_motion;
            }

            if (previous_motion && !motion_actions_triggered &&
                (xTaskGetTickCount() - motion_start_tick) >=
                    pdMS_TO_TICKS(PIR_MOTION_CONFIRMATION_MS))
            {
                event.motion_detected = true;
                xQueueOverwrite(led_queue, &event);
                xQueueOverwrite(buzzer_queue, &event);
                update_display_alarm(true);
                motion_actions_triggered = true;

                ESP_LOGW(TAG, "Motion confirmed for at least %d ms",
                         PIR_MOTION_CONFIRMATION_MS);

                esp_err_t alert_err =
                    esp_rmaker_raise_alert("Motion detected");
                if (alert_err != ESP_OK)
                {
                    ESP_LOGW(TAG, "Could not send RainMaker motion alert: %s",
                             esp_err_to_name(alert_err));
                }
            }
        }
    }
}

// =====================================================
// 11. TASK 2: LED CONTROL
// Priority: 4
// =====================================================

static void led_control_task(void *pvParameters)
{
    sensor_event_t received_event;

    ESP_LOGI(TAG, "LED task started");

    while (1)
    {
        if (xQueueReceive(
                led_queue,
                &received_event,
                portMAX_DELAY
            ) == pdTRUE)
        {
            if (received_event.motion_detected)
            {
                gpio_set_level(LED_GPIO, 1);

                ESP_LOGI(TAG, "LED ON");
            }
            else
            {
                gpio_set_level(LED_GPIO, 0);

                ESP_LOGI(TAG, "LED OFF");
            }
        }
    }
}

// =====================================================
// 12. TASK 3: ACTIVE-LOW BUZZER MODULE
// Priority: 3
// LOW = ON, HIGH = OFF
// =====================================================

static void buzzer_alarm_task(void *pvParameters)
{
    sensor_event_t received_event;

    ESP_LOGI(TAG, "Buzzer task started");

    while (1)
    {
        if (xQueueReceive(
                buzzer_queue,
                &received_event,
                portMAX_DELAY
            ) == pdTRUE)
        {
            if (received_event.motion_detected)
            {
                // Active-low trigger: LOW turns buzzer ON
                gpio_set_level(BUZZER_GPIO, 0);
                ESP_LOGW(TAG, "BUZZER ALARM ON");
            }
            else
            {
                // Active-low trigger: HIGH turns buzzer OFF
                gpio_set_level(BUZZER_GPIO, 1);
                ESP_LOGI(TAG, "BUZZER ALARM OFF");
            }
        }
    }
}

// =====================================================
// 13. TASK 4: OLED DISPLAY
// Priority: 2
// =====================================================

static void oled_display_task(void *pvParameters)
{
    display_state_t state;

    ESP_LOGI(TAG, "OLED task started");

    while (1)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (xSemaphoreTake(display_state_mutex, portMAX_DELAY) == pdTRUE)
        {
            state = current_display_state;
            xSemaphoreGive(display_state_mutex);
            display_status(&state);
        }
    }
}

// =====================================================
// 14. TASK 5: PERIODIC DHT11 SAMPLING
// Priority: 1
// =====================================================

static void dht11_task(void *pvParameters)
{
    (void)pvParameters;

    int16_t humidity_tenths = 0;
    int16_t temperature_tenths = 0;
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_rmaker_report = 0;

    ESP_LOGI(TAG, "DHT11 task started on GPIO %d", DHT11_GPIO);

    while (1)
    {
        vTaskDelayUntil(
            &last_wake,
            pdMS_TO_TICKS(DHT11_SAMPLE_PERIOD_MS)
        );

        esp_err_t err = dht_read_data(
            DHT_TYPE_DHT11,
            DHT11_GPIO,
            &humidity_tenths,
            &temperature_tenths
        );
        if (err != ESP_OK)
        {
            ESP_LOGW(TAG, "DHT11 read failed: %s", esp_err_to_name(err));
            continue;
        }

        update_display_environment(
            temperature_tenths,
            humidity_tenths
        );
        TickType_t now = xTaskGetTickCount();
        if (last_rmaker_report == 0 ||
            (now - last_rmaker_report) >= pdMS_TO_TICKS(RMAKER_ENV_REPORT_PERIOD_MS))
        {
            report_environment(
                temperature_tenths,
                humidity_tenths
            );
            last_rmaker_report = now;
        }

        ESP_LOGI(TAG, "DHT11: temperature=%d C, humidity=%d%%",
                 temperature_tenths / 10,
                 humidity_tenths / 10);
    }
}

// =====================================================
// 15. RAINMAKER ONBOARDING
// =====================================================

static void rainmaker_network_task(void *pvParameters)
{
    esp_err_t err = app_network_start(POP_TYPE_MAC);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "RainMaker provisioning or Wi-Fi startup failed: %s",
                 esp_err_to_name(err));
    }
    else
    {
        report_motion_state(pir_read_filtered());
    }

    vTaskDelete(NULL);
}

static void wifi_reset_button_task(void *pvParameters)
{
    (void)pvParameters;

    ESP_LOGI(TAG, "External Wi-Fi reset button ready on GPIO %d", WIFI_RESET_BUTTON_GPIO);

    while (1)
    {
        if (gpio_get_level(WIFI_RESET_BUTTON_GPIO) == 0)
        {
            vTaskDelay(pdMS_TO_TICKS(WIFI_RESET_BUTTON_DEBOUNCE_MS));
            if (gpio_get_level(WIFI_RESET_BUTTON_GPIO) == 0)
            {
                ESP_LOGI(TAG, "Wi-Fi reset button pressed; release to reset credentials");

                while (gpio_get_level(WIFI_RESET_BUTTON_GPIO) == 0)
                {
                    vTaskDelay(pdMS_TO_TICKS(20));
                }

                vTaskDelay(pdMS_TO_TICKS(WIFI_RESET_BUTTON_DEBOUNCE_MS));
                if (gpio_get_level(WIFI_RESET_BUTTON_GPIO) == 1)
                {
                    ESP_LOGW(TAG, "Clearing Wi-Fi credentials and rebooting for provisioning");
                    esp_err_t err = esp_rmaker_wifi_reset(0, 0);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Wi-Fi reset failed: %s", esp_err_to_name(err));
                    }
                    else
                    {
                        vTaskDelete(NULL);
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/*
 * Verify the downloaded image against the MD5 supplied by RainMaker, when
 * the cloud provides one. ESP image validation is also performed by
 * esp_https_ota_finish().
 */
static bool verify_ota_partition_md5(const esp_partition_t *partition,
                                     size_t image_size,
                                     const char *expected_md5)
{
    if (expected_md5 == NULL || expected_md5[0] == '\0') {
        return true; /* RainMaker did not provide an MD5. */
    }

    if (partition == NULL || image_size == 0 || strlen(expected_md5) != 32) {
        ESP_LOGE(TAG, "Cannot verify OTA MD5: invalid partition, size or hash");
        return false;
    }

    mbedtls_md5_context md5_ctx;
    unsigned char digest[16];
    unsigned char buffer[1024];
    char digest_hex[33];

    mbedtls_md5_init(&md5_ctx);
    int md5_err = mbedtls_md5_starts(&md5_ctx);
    if (md5_err != 0) {
        mbedtls_md5_free(&md5_ctx);
        ESP_LOGE(TAG, "Could not start MD5 calculation: -0x%x", -md5_err);
        return false;
    }

    size_t offset = 0;
    while (offset < image_size) {
        size_t chunk = image_size - offset;
        if (chunk > sizeof(buffer)) {
            chunk = sizeof(buffer);
        }

        esp_err_t read_err = esp_partition_read(partition, offset, buffer, chunk);
        if (read_err != ESP_OK) {
            mbedtls_md5_free(&md5_ctx);
            ESP_LOGE(TAG, "Could not read OTA partition for MD5: %s",
                     esp_err_to_name(read_err));
            return false;
        }

        md5_err = mbedtls_md5_update(&md5_ctx, buffer, chunk);
        if (md5_err != 0) {
            mbedtls_md5_free(&md5_ctx);
            ESP_LOGE(TAG, "MD5 update failed: -0x%x", -md5_err);
            return false;
        }
        offset += chunk;
    }

    md5_err = mbedtls_md5_finish(&md5_ctx, digest);
    mbedtls_md5_free(&md5_ctx);
    if (md5_err != 0) {
        ESP_LOGE(TAG, "MD5 finish failed: -0x%x", -md5_err);
        return false;
    }

    for (int i = 0; i < 16; ++i) {
        snprintf(&digest_hex[i * 2], 3, "%02x", digest[i]);
    }
    digest_hex[32] = '\0';

    if (strcasecmp(digest_hex, expected_md5) != 0) {
        ESP_LOGE(TAG, "OTA MD5 mismatch. Expected %s, calculated %s",
                 expected_md5, digest_hex);
        return false;
    }

    ESP_LOGI(TAG, "OTA MD5 verification passed");
    return true;
}

/*
 * Custom RainMaker HTTPS OTA callback.
 * This replaces RainMaker's opaque default callback so the application can
 * read bytes-written / image-size and render a real percentage on the OLED.
 */
static esp_err_t smart_home_ota_callback(esp_rmaker_ota_handle_t ota_handle,
                                         esp_rmaker_ota_data_t *ota_data)
{
    if (ota_data == NULL || ota_data->url == NULL) {
        ESP_LOGE(TAG, "OTA callback received invalid OTA data");
        update_display_ota(OTA_DISPLAY_FAILED, 0);
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Starting custom HTTPS OTA: firmware=%s, size=%d",
             ota_data->fw_version ? ota_data->fw_version : "unknown",
             ota_data->filesize);

    update_display_ota(OTA_DISPLAY_DOWNLOADING, 0);

    char status_info[48] = "OTA download started";
    esp_err_t report_err = esp_rmaker_ota_report_status(
        ota_handle, OTA_STATUS_IN_PROGRESS, status_info);
    if (report_err != ESP_OK) {
        ESP_LOGW(TAG, "Could not report OTA start status: %s",
                 esp_err_to_name(report_err));
    }

    int http_tx_buffer_size = 1024;
    size_t ota_url_length = strlen(ota_data->url);
    if (ota_url_length > (size_t)http_tx_buffer_size) {
        http_tx_buffer_size = (int)ota_url_length + 128;
    }

    esp_http_client_config_t http_config = {
        .url = ota_data->url,
        .cert_pem = ota_data->server_cert ?
                    ota_data->server_cert : ESP_RMAKER_OTA_DEFAULT_SERVER_CERT,
        .timeout_ms = 15000,
        .buffer_size = 1024,
        .buffer_size_tx = http_tx_buffer_size,
        .keep_alive_enable = true,
    };

    esp_https_ota_config_t https_ota_config = {
        .http_config = &http_config,
    };

    esp_https_ota_handle_t https_ota_handle = NULL;
    esp_err_t err = esp_https_ota_begin(&https_ota_config, &https_ota_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_https_ota_begin failed: %s", esp_err_to_name(err));
        goto ota_failed;
    }

    int image_size = esp_https_ota_get_image_size(https_ota_handle);
    if (image_size <= 0 && ota_data->filesize > 0) {
        image_size = ota_data->filesize;
    }

    int last_reported_bucket = -1;
    int last_display_percent = -1;

    while (1) {
        err = esp_https_ota_perform(https_ota_handle);

        int bytes_read = esp_https_ota_get_image_len_read(https_ota_handle);
        int percent = -1;

        if (image_size > 0 && bytes_read >= 0) {
            percent = (int)(((int64_t)bytes_read * 100) / image_size);
            if (percent > 99) percent = 99; /* 100% only after validation/finish. */
            if (percent < 0) percent = 0;

            if (percent != last_display_percent) {
                update_display_ota(OTA_DISPLAY_DOWNLOADING, percent);
                last_display_percent = percent;
            }

            int bucket = percent / 10;
            if (bucket != last_reported_bucket) {
                snprintf(status_info, sizeof(status_info), "%d%% downloaded", percent);
                report_err = esp_rmaker_ota_report_status(
                    ota_handle, OTA_STATUS_IN_PROGRESS, status_info);
                if (report_err != ESP_OK) {
                    ESP_LOGW(TAG, "Could not report OTA progress: %s",
                             esp_err_to_name(report_err));
                }
                last_reported_bucket = bucket;
                ESP_LOGI(TAG, "OTA download progress: %d%% (%d/%d bytes)",
                         percent, bytes_read, image_size);
            }
        }

        if (err != ESP_ERR_HTTPS_OTA_IN_PROGRESS) {
            break;
        }

        taskYIELD();
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "OTA download/flash failed: %s", esp_err_to_name(err));
        esp_https_ota_abort(https_ota_handle);
        goto ota_failed;
    }

    if (!esp_https_ota_is_complete_data_received(https_ota_handle)) {
        ESP_LOGE(TAG, "OTA image download was incomplete");
        esp_https_ota_abort(https_ota_handle);
        err = ESP_FAIL;
        goto ota_failed;
    }

    int final_bytes_read = esp_https_ota_get_image_len_read(https_ota_handle);
    err = esp_https_ota_finish(https_ota_handle);
    https_ota_handle = NULL;
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_https_ota_finish failed: %s", esp_err_to_name(err));
        goto ota_failed;
    }

    /*
     * Verify RainMaker's file MD5 if it was supplied. If it fails, restore
     * the old running partition as the boot target.
     */
    if (ota_data->file_md5 != NULL && ota_data->file_md5[0] != '\0') {
        const esp_partition_t *new_partition = esp_ota_get_next_update_partition(NULL);
        size_t verify_size = (image_size > 0) ?
                             (size_t)image_size :
                             (final_bytes_read > 0 ? (size_t)final_bytes_read : 0);

        if (!verify_ota_partition_md5(new_partition, verify_size,
                                      ota_data->file_md5)) {
            const esp_partition_t *running_partition = esp_ota_get_running_partition();
            if (running_partition != NULL) {
                esp_ota_set_boot_partition(running_partition);
            }
            err = ESP_ERR_OTA_VALIDATE_FAILED;
            goto ota_failed;
        }
    }

    update_display_ota(OTA_DISPLAY_SUCCESS, 100);
    snprintf(status_info, sizeof(status_info), "OTA successful");
    report_err = esp_rmaker_ota_report_status(
        ota_handle, OTA_STATUS_SUCCESS, status_info);
    if (report_err != ESP_OK) {
        ESP_LOGW(TAG, "Could not report OTA success: %s", esp_err_to_name(report_err));
    }

    ESP_LOGI(TAG, "OTA completed successfully; rebooting into new firmware");
    vTaskDelay(pdMS_TO_TICKS(2000)); /* Show completion and allow status reporting. */
    esp_restart();
    return ESP_OK;

ota_failed:
    update_display_ota(OTA_DISPLAY_FAILED, 0);
    snprintf(status_info, sizeof(status_info), "OTA failed");
    report_err = esp_rmaker_ota_report_status(
        ota_handle, OTA_STATUS_FAILED, status_info);
    if (report_err != ESP_OK) {
        ESP_LOGW(TAG, "Could not report OTA failure: %s", esp_err_to_name(report_err));
    }
    vTaskDelay(pdMS_TO_TICKS(1200)); /* Keep the failure message visible briefly. */
    update_display_ota(OTA_DISPLAY_IDLE, 0);
    return (err == ESP_OK) ? ESP_FAIL : err;
}

static void rainmaker_init(void)
{
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS requires reinitialization; erasing NVS partition");
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    app_network_init();

    esp_rmaker_config_t rainmaker_config = {
        .enable_time_sync = false,
        .local_only = !app_network_provides_network()
    };
    esp_rmaker_node_t *node = esp_rmaker_node_init(
        &rainmaker_config,
        "ESP32-C3 Smart Home",
        "Smart Home Monitor"
    );
    if (node == NULL)
    {
        ESP_LOGE(TAG, "Could not initialize the RainMaker node");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    esp_rmaker_device_t *motion_device =
        esp_rmaker_device_create("Motion Sensor", NULL, NULL);
    if (motion_device == NULL)
    {
        ESP_LOGE(TAG, "Could not create the RainMaker motion device");
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    motion_param = esp_rmaker_param_create(
        "Motion",
        NULL,
        esp_rmaker_bool(false),
        PROP_FLAG_READ
    );
    if (motion_param == NULL)
    {
        ESP_LOGE(TAG, "Could not create the RainMaker motion parameter");
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_ERROR_CHECK(esp_rmaker_device_add_param(motion_device, motion_param));
    ESP_ERROR_CHECK(esp_rmaker_node_add_device(node, motion_device));

    esp_rmaker_device_t *app_led_device =
        esp_rmaker_switch_device_create("LED 2", NULL, false);
    if (app_led_device == NULL)
    {
        ESP_LOGE(TAG, "Could not create the RainMaker app LED switch");
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    app_led_power_param =
        esp_rmaker_device_get_param_by_name(app_led_device, "Power");
    if (app_led_power_param == NULL)
    {
        ESP_LOGE(TAG, "Could not get the RainMaker app LED power parameter");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    ESP_ERROR_CHECK(
        esp_rmaker_device_add_cb(app_led_device, app_led_write_cb, NULL)
    );
    ESP_ERROR_CHECK(esp_rmaker_node_add_device(node, app_led_device));

    esp_rmaker_device_t *environment_device =
        esp_rmaker_device_create("Environment Sensor", NULL, NULL);
    if (environment_device == NULL)
    {
        ESP_LOGE(TAG, "Could not create the RainMaker environment device");
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    temperature_param = esp_rmaker_param_create(
        "Temperature",
        NULL,
        esp_rmaker_float(0.0f),
        PROP_FLAG_READ
    );
    humidity_param = esp_rmaker_param_create(
        "Humidity",
        NULL,
        esp_rmaker_float(0.0f),
        PROP_FLAG_READ
    );
    if (temperature_param == NULL || humidity_param == NULL)
    {
        ESP_LOGE(TAG, "Could not create RainMaker environment parameters");
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_ERROR_CHECK(
        esp_rmaker_device_add_param(environment_device, temperature_param)
    );
    ESP_ERROR_CHECK(
        esp_rmaker_device_add_param(environment_device, humidity_param)
    );
    ESP_ERROR_CHECK(esp_rmaker_node_add_device(node, environment_device));

    /*
     * Use a custom HTTPS OTA callback so the OLED can display actual bytes
     * downloaded as a percentage. OTA_USING_PARAMS is retained.
     */
    static esp_rmaker_ota_config_t ota_config = {
        .ota_cb = smart_home_ota_callback,
    };
    ota_config.server_cert = ESP_RMAKER_OTA_DEFAULT_SERVER_CERT;
    ESP_ERROR_CHECK(esp_rmaker_ota_enable(&ota_config, OTA_USING_PARAMS));

    ESP_ERROR_CHECK(app_insights_enable());
    ESP_ERROR_CHECK(esp_rmaker_start());
}

// =====================================================
// 16. MAIN APPLICATION
// =====================================================

void app_main(void)
{
    ESP_LOGI(
        TAG,
        "Smart Home System Starting..."
    );

    // Initialize PIR and LED GPIO
    gpio_init();

    // Initialize active-low buzzer module; HIGH keeps it OFF.
    // The buzzer remains OFF until the PIR task reports motion.
    buzzer_init();

    // Initialize OLED
    oled_init();

    // Display startup status
    display_warmup();

    rainmaker_init();

    // Create binary semaphore
    pir_semaphore = xSemaphoreCreateBinary();
    display_state_mutex = xSemaphoreCreateMutex();

    if (pir_semaphore == NULL || display_state_mutex == NULL)
    {
        ESP_LOGE(TAG, "Semaphore or mutex creation failed!");
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    // Create LED queue
    led_queue = xQueueCreate(
        1,
        sizeof(sensor_event_t)
    );

    // Create buzzer queue
    buzzer_queue = xQueueCreate(
        1,
        sizeof(sensor_event_t)
    );

    if (led_queue == NULL ||
        buzzer_queue == NULL)
    {
        ESP_LOGE(TAG, "Queue creation failed!");
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    ESP_LOGI(TAG, "Queues and semaphore created");

    // Task 1: PIR Monitoring
    BaseType_t task1 = xTaskCreate(
        sensor_monitor_task,
        "Sensor_Task",
        4096,
        NULL,
        5,
        NULL
    );

    // Task 2: LED Control
    BaseType_t task2 = xTaskCreate(
        led_control_task,
        "LED_Task",
        3072,
        NULL,
        4,
        NULL
    );

    // Task 3: Active-low Buzzer Alarm
    BaseType_t task3 = xTaskCreate(
        buzzer_alarm_task,
        "Buzzer_Task",
        3072,
        NULL,
        3,
        NULL
    );

    // Task 4: OLED Display
    BaseType_t task4 = xTaskCreate(
        oled_display_task,
        "OLED_Task",
        4096,
        NULL,
        2,
        &oled_task_handle
    );
    // Task 5: DHT11 Reading
    BaseType_t task5 = xTaskCreate(
        dht11_task,
        "DHT11_Task",
        4096,
        NULL,
        1,
        NULL
    );
    // Task 6: Network
    BaseType_t task6 = xTaskCreate(
        rainmaker_network_task,
        "RainMaker_Network",
        6144,
        NULL,
        3,
        NULL
    );
    
    BaseType_t task7 = xTaskCreate(
        wifi_reset_button_task,
        "WiFi_Reset_Button",
        3072,
        NULL,
        4,
        NULL
    );

    // Check task creation
    if (task1 != pdPASS ||
        task2 != pdPASS ||
        task3 != pdPASS ||
        task4 != pdPASS ||
        task5 != pdPASS ||
        task6 != pdPASS ||
        task7 != pdPASS)
    {
        ESP_LOGE(TAG, "Task creation failed!");
        ESP_ERROR_CHECK(ESP_FAIL);
    }

    ESP_LOGI(TAG, "Application tasks and RainMaker onboarding started");
}
