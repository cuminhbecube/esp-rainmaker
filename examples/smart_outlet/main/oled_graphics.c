#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <driver/i2c.h>
#include <esp_log.h>
#include "app_priv.h"

static const char *TAG = "OLED_GRAPHICS";

#define OLED_BUFFER_SIZE        (OLED_WIDTH * OLED_HEIGHT / 8)
#define OLED_PAGE_SIZE          (OLED_WIDTH)

#define HEADER_HEIGHT           10
#define TOP_ICON_RADIUS         4
#define TOP_ICON_SPACING        4
#define TOP_ICON_DIAMETER       (TOP_ICON_RADIUS * 2 + 1)
#define TOP_ICON_CENTER_Y       (HEADER_HEIGHT + TOP_ICON_RADIUS + 1)
#define BOTTOM_ICON_RADIUS      5
#define BOTTOM_ICON_SPACING     12
#define BOTTOM_ICON_DIAMETER    (BOTTOM_ICON_RADIUS * 2 + 1)
#define BOTTOM_ICON_CENTER_Y    (OLED_HEIGHT - BOTTOM_ICON_RADIUS - 2)
#define COUNTER_BOX_WIDTH       18
#define COUNTER_BOX_HEIGHT      8
#define OLED_IDLE_TIMEOUT_MS     10000
#define OLED_IDLE_CHECK_INTERVAL_MS 500

static uint8_t oled_buffer[OLED_BUFFER_SIZE];
static uint8_t oled_last_frame[OLED_BUFFER_SIZE];
static bool oled_initialized = false;
static bool wifi_connected = false;
static bool frame_dirty = true;
static bool oled_sleeping = false;
static TickType_t oled_last_activity = 0;
static TaskHandle_t oled_idle_task_handle = NULL;
static SemaphoreHandle_t oled_mutex = NULL;

static void app_oled_commit_frame(void);
static void app_oled_record_activity(void);
static void app_oled_idle_task(void *arg);
static void app_oled_enter_sleep(void);
static void app_oled_exit_sleep(void);

typedef struct {
    char ch;
    uint8_t rows[5];
} mini_glyph_t;

static const mini_glyph_t mini_font[] = {
    { ' ', {0x00, 0x00, 0x00, 0x00, 0x00} },
    { 'A', {0x06, 0x09, 0x0F, 0x09, 0x09} },
    { 'D', {0x0E, 0x09, 0x09, 0x09, 0x0E} },
    { 'E', {0x0F, 0x08, 0x0E, 0x08, 0x0F} },
    { 'I', {0x0E, 0x04, 0x04, 0x04, 0x0E} },
    { 'L', {0x08, 0x08, 0x08, 0x08, 0x0F} },
    { 'N', {0x09, 0x0D, 0x0B, 0x09, 0x09} },
    { 'O', {0x06, 0x09, 0x09, 0x09, 0x06} },
    { 'P', {0x0F, 0x09, 0x0F, 0x08, 0x08} },
    { 'R', {0x0E, 0x09, 0x0E, 0x0A, 0x09} },
    { 'S', {0x07, 0x08, 0x06, 0x01, 0x0E} },
    { 'T', {0x0F, 0x04, 0x04, 0x04, 0x04} },
    { 'U', {0x09, 0x09, 0x09, 0x09, 0x06} },
    { 'Y', {0x09, 0x09, 0x06, 0x04, 0x04} },
    { '/', {0x01, 0x02, 0x04, 0x08, 0x00} },
};

static const uint8_t number_font[10][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}  // 9
};

static const mini_glyph_t *mini_font_lookup(char c)
{
    size_t count = sizeof(mini_font) / sizeof(mini_font[0]);
    for (size_t i = 0; i < count; i++) {
        if (mini_font[i].ch == c) {
            return &mini_font[i];
        }
    }
    return &mini_font[0];
}

void app_oled_clear_display(void)
{
    memset(oled_buffer, 0x00, sizeof(oled_buffer));
}

static void app_oled_draw_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) {
        return;
    }

    size_t index = x + (y / 8) * OLED_WIDTH;
    uint8_t mask = (1 << (y & 0x07));
    if (on) {
        oled_buffer[index] |= mask;
    } else {
        oled_buffer[index] &= ~mask;
    }
}

static void oled_fill_rectangle(int x, int y, int width, int height, bool on)
{
    for (int dy = 0; dy < height; dy++) {
        for (int dx = 0; dx < width; dx++) {
            app_oled_draw_pixel(x + dx, y + dy, on);
        }
    }
}

static void app_oled_draw_rectangle(int x, int y, int width, int height, bool filled)
{
    if (filled) {
        oled_fill_rectangle(x, y, width, height, true);
        return;
    }

    for (int dx = 0; dx < width; dx++) {
        app_oled_draw_pixel(x + dx, y, true);
        app_oled_draw_pixel(x + dx, y + height - 1, true);
    }
    for (int dy = 0; dy < height; dy++) {
        app_oled_draw_pixel(x, y + dy, true);
        app_oled_draw_pixel(x + width - 1, y + dy, true);
    }
}

static void app_oled_draw_disc(int cx, int cy, int radius, bool filled, bool color)
{
    if (radius <= 0) {
        return;
    }

    int outer2 = radius * radius;
    int inner2 = (radius - 1) * (radius - 1);
    for (int dy = -radius; dy <= radius; dy++) {
        for (int dx = -radius; dx <= radius; dx++) {
            int dist2 = dx * dx + dy * dy;
            if (filled) {
                if (dist2 <= outer2) {
                    app_oled_draw_pixel(cx + dx, cy + dy, color);
                }
            } else if (dist2 <= outer2 && dist2 >= inner2) {
                app_oled_draw_pixel(cx + dx, cy + dy, color);
            }
        }
    }
}

static void app_oled_draw_wifi_arc(int cx, int cy, int radius, bool solid)
{
    if (radius <= 0) {
        return;
    }

    int outer2 = radius * radius;
    int inner2 = (radius - 1) * (radius - 1);
    for (int dy = 0; dy <= radius; dy++) {
        for (int dx = -radius; dx <= radius; dx++) {
            int dist2 = dx * dx + dy * dy;
            if (dist2 <= outer2 && dist2 >= inner2) {
                if (!solid && ((dx + dy) & 0x01)) {
                    continue;
                }
                int x = cx + dx;
                int y = cy - dy;
                if (x >= 0 && x < OLED_WIDTH && y >= 0 && y < OLED_HEIGHT) {
                    app_oled_draw_pixel(x, y, true);
                }
            }
        }
    }
}

static void app_oled_draw_mini_char(int x, int y, char c)
{
    const mini_glyph_t *glyph = mini_font_lookup(c);
    for (int row = 0; row < 5; row++) {
        uint8_t row_bits = glyph->rows[row];
        for (int col = 0; col < 4; col++) {
            if (row_bits & (1 << col)) {
                app_oled_draw_pixel(x + col, y + row, true);
            }
        }
    }
}

static void app_oled_draw_mini_text(int x, int y, const char *text)
{
    int cursor_x = x;
    while (text && *text) {
        app_oled_draw_mini_char(cursor_x, y, *text);
        cursor_x += 5; // 4 pixels glyph + 1 pixel spacing
        text++;
    }
}

static void app_oled_draw_number(int x, int y, int number, bool inverted)
{
    if (number < 0 || number > 9) {
        return;
    }

    for (int col = 0; col < 5; col++) {
        uint8_t col_bits = number_font[number][col];
        for (int row = 0; row < 7; row++) {
            if (col_bits & (1 << row)) {
                app_oled_draw_pixel(x + col, y + row, inverted ? false : true);
            }
        }
    }
}

static int app_oled_count_relays_on(void)
{
    int count = 0;
    for (int i = 0; i < NUM_RELAYS; i++) {
        if (app_driver_get_relay_state(i)) {
            count++;
        }
    }
    return count;
}

static void app_oled_draw_wifi_icon(bool connected)
{
    const int region_width = 14;
    const int region_height = 12;
    oled_fill_rectangle(WIFI_ICON_X, WIFI_ICON_Y, region_width, region_height, false);

    int cx = WIFI_ICON_X + region_width / 2 - 1;
    int cy = WIFI_ICON_Y + region_height - 1;

    if (connected) {
        app_oled_draw_wifi_arc(cx, cy, 6, true);
        app_oled_draw_wifi_arc(cx, cy, 4, true);
        app_oled_draw_wifi_arc(cx, cy, 2, true);
        app_oled_draw_disc(cx, cy, 1, true, true);
    } else {
        app_oled_draw_wifi_arc(cx, cy, 6, false);
        app_oled_draw_wifi_arc(cx, cy, 4, false);
        for (int i = -2; i <= 2; i++) {
            app_oled_draw_pixel(cx - 3 + i, cy - 6 + i, true);
            app_oled_draw_pixel(cx - 3 + i, cy - 6 - i, true);
        }
    }
}

static int app_oled_compute_row_start(int count, int diameter, int spacing)
{
    int total_width = count * diameter + (count - 1) * spacing;
    int start = (OLED_WIDTH - total_width) / 2;
    if (start < 0) {
        start = 0;
    }
    return start;
}

static void app_oled_draw_relay_badge(int cx, int cy, int radius, int relay_index, bool state, bool hidden)
{
    if (hidden) {
        return;
    }

    if (state) {
        app_oled_draw_disc(cx, cy, radius, true, true);
        if (radius > 2) {
            app_oled_draw_pixel(cx - radius + 1, cy - radius + 1, false);
            app_oled_draw_pixel(cx - radius + 2, cy - radius + 1, false);
            app_oled_draw_pixel(cx - radius + 1, cy - radius + 2, false);
        }
    } else {
        app_oled_draw_disc(cx, cy, radius, false, true);
        if (radius > 2) {
            app_oled_draw_disc(cx, cy, radius - 2, false, true);
        }
    }

    int digit = relay_index + 1;
    if (digit < 10) {
        int num_x = cx - 2;
        int num_y = cy - 3;
        app_oled_draw_number(num_x, num_y, digit, state);
        if (!state && radius >= 2) {
            app_oled_draw_pixel(cx, cy, true);
        }
    }
}

static void app_oled_draw_footer(void)
{
    for (int x = 0; x < OLED_WIDTH; x += 2) {
        app_oled_draw_pixel(x, OLED_HEIGHT - 1, true);
    }
    for (int x = 1; x < OLED_WIDTH; x += 4) {
        app_oled_draw_pixel(x, OLED_HEIGHT - 2, true);
    }
}

static void app_oled_draw_header(void)
{
    app_oled_draw_mini_text(2, 0, "RELAYS");

    int on_count = app_oled_count_relays_on();
    int box_x = WIFI_ICON_X - COUNTER_BOX_WIDTH - 4;
    if (box_x < 40) {
        box_x = 40;
    }
    int box_y = 1;
    app_oled_draw_rectangle(box_x, box_y, COUNTER_BOX_WIDTH, COUNTER_BOX_HEIGHT, false);

    int digit_x = box_x + 2;
    int digit_y = box_y + 1;
    app_oled_draw_number(digit_x, digit_y, on_count, false);
    app_oled_draw_pixel(digit_x + 6, digit_y + 1, true);
    app_oled_draw_pixel(digit_x + 7, digit_y + 2, true);
    app_oled_draw_pixel(digit_x + 8, digit_y + 3, true);
    app_oled_draw_number(digit_x + 9, digit_y, NUM_RELAYS, false);

    app_oled_draw_wifi_icon(wifi_connected);

    for (int x = 0; x < OLED_WIDTH; x++) {
        app_oled_draw_pixel(x, HEADER_HEIGHT - 1, true);
    }
}

static void app_oled_render_dashboard(int blink_target, bool blink_visible)
{
    app_oled_clear_display();
    app_oled_draw_header();

    int top_start = app_oled_compute_row_start(RELAY_TOP_ROW, TOP_ICON_DIAMETER, TOP_ICON_SPACING);
    for (int i = 0; i < RELAY_TOP_ROW; i++) {
        int relay_index = i;
        int cx = top_start + i * (TOP_ICON_DIAMETER + TOP_ICON_SPACING) + TOP_ICON_RADIUS;
        bool state = app_driver_get_relay_state(relay_index);
        bool hidden = (relay_index == blink_target) && !blink_visible;
        app_oled_draw_relay_badge(cx, TOP_ICON_CENTER_Y, TOP_ICON_RADIUS, relay_index, state, hidden);
    }

    int bottom_start = app_oled_compute_row_start(RELAY_BOTTOM_ROW, BOTTOM_ICON_DIAMETER, BOTTOM_ICON_SPACING);
    for (int i = 0; i < RELAY_BOTTOM_ROW; i++) {
        int relay_index = RELAY_TOP_ROW + i;
        int cx = bottom_start + i * (BOTTOM_ICON_DIAMETER + BOTTOM_ICON_SPACING) + BOTTOM_ICON_RADIUS;
        bool state = app_driver_get_relay_state(relay_index);
        bool hidden = (relay_index == blink_target) && !blink_visible;
        app_oled_draw_relay_badge(cx, BOTTOM_ICON_CENTER_Y, BOTTOM_ICON_RADIUS, relay_index, state, hidden);
    }

    app_oled_draw_footer();

    frame_dirty = true;
}

void app_oled_draw_relay_grid(void)
{
    app_oled_render_dashboard(-1, true);
}

static esp_err_t oled_write_bytes(uint8_t control, const uint8_t *bytes, size_t length)
{
    if (!bytes || length == 0) {
        return ESP_OK;
    }

    bool lock_acquired = false;
    if (oled_mutex) {
        if (xSemaphoreTake(oled_mutex, portMAX_DELAY) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        lock_acquired = true;
    }

    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    if (!cmd) {
        if (lock_acquired) {
            xSemaphoreGive(oled_mutex);
        }
        return ESP_ERR_NO_MEM;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (OLED_ADDRESS << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, control, true);
    i2c_master_write(cmd, (uint8_t *)bytes, length, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(200));
    i2c_cmd_link_delete(cmd);
    if (lock_acquired) {
        xSemaphoreGive(oled_mutex);
    }
    return ret;
}

static esp_err_t oled_send_commands(const uint8_t *commands, size_t length)
{
    while (length) {
        size_t chunk = (length > 16) ? 16 : length;
        esp_err_t ret = oled_write_bytes(0x00, commands, chunk);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to send commands chunk (len=%d): %s", (int)chunk, esp_err_to_name(ret));
            return ret;
        }
        commands += chunk;
        length -= chunk;
    }
    return ESP_OK;
}

static esp_err_t oled_send_command(uint8_t command)
{
    return oled_send_commands(&command, 1);
}

static esp_err_t oled_send_data(const uint8_t *data, size_t length)
{
    while (length) {
        size_t chunk = (length > 16) ? 16 : length;
        esp_err_t ret = oled_write_bytes(0x40, data, chunk);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to send data chunk (len=%d): %s", (int)chunk, esp_err_to_name(ret));
            return ret;
        }
        data += chunk;
        length -= chunk;
    }
    return ESP_OK;
}

void app_oled_update_display(void)
{
    if (!oled_initialized) {
        return;
    }

    for (int page = 0; page < OLED_PAGES; page++) {
        uint8_t positioning[] = {
            (uint8_t)(0xB0 + page),
            0x00,
            0x10
        };

        esp_err_t ret = oled_send_commands(positioning, sizeof(positioning));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to position cursor for page %d", page);
            continue;
        }

        const uint8_t *page_ptr = &oled_buffer[page * OLED_PAGE_SIZE];
        ret = oled_send_data(page_ptr, OLED_PAGE_SIZE);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to write page %d data: %s", page, esp_err_to_name(ret));
        }
    }
}

void app_oled_display_all_relays(void)
{
    app_oled_render_dashboard(-1, true);
    frame_dirty = true;
    app_oled_commit_frame();
}

void app_oled_set_wifi_status(bool connected)
{
    wifi_connected = connected;
    app_oled_display_all_relays();
}

static void app_oled_record_activity(void)
{
    oled_last_activity = xTaskGetTickCount();
}

static void app_oled_enter_sleep(void)
{
    if (!oled_initialized || oled_sleeping) {
        return;
    }

    esp_err_t ret = oled_send_command(0xAE);
    if (ret == ESP_OK) {
        oled_sleeping = true;
        ESP_LOGD(TAG, "OLED display turned off after inactivity");
    } else {
        ESP_LOGE(TAG, "Failed to turn OLED display off: %s", esp_err_to_name(ret));
    }
}

static void app_oled_exit_sleep(void)
{
    if (!oled_initialized || !oled_sleeping) {
        return;
    }

    esp_err_t ret = oled_send_command(0xAF);
    if (ret == ESP_OK) {
        oled_sleeping = false;
        frame_dirty = true;
        ESP_LOGD(TAG, "OLED display resumed");
    } else {
        ESP_LOGE(TAG, "Failed to wake OLED display: %s", esp_err_to_name(ret));
    }
}

static void app_oled_idle_task(void *arg)
{
    const TickType_t check_interval = pdMS_TO_TICKS(OLED_IDLE_CHECK_INTERVAL_MS);
    const TickType_t timeout_ticks = pdMS_TO_TICKS(OLED_IDLE_TIMEOUT_MS);

    while (1) {
        vTaskDelay(check_interval);

        if (!oled_initialized) {
            continue;
        }

        TickType_t now = xTaskGetTickCount();
        if (!oled_sleeping && (now - oled_last_activity) >= timeout_ticks) {
            app_oled_enter_sleep();
        }
    }
}

static void app_oled_commit_frame(void)
{
    if (!frame_dirty || !oled_initialized) {
        return;
    }

    bool same = (memcmp(oled_last_frame, oled_buffer, sizeof(oled_buffer)) == 0);
    if (same && !oled_sleeping) {
        frame_dirty = false;
        return;
    }

    if (!same) {
        app_oled_exit_sleep();
        memcpy(oled_last_frame, oled_buffer, sizeof(oled_buffer));
        app_oled_update_display();
        frame_dirty = false;
        app_oled_record_activity();
        return;
    }

    /* Frame unchanged but display was asleep, just wake it up */
    app_oled_exit_sleep();
    frame_dirty = false;
    app_oled_record_activity();
}

void app_oled_relay_blink_task(void *param)
{
    relay_blink_info_t *blink_info = (relay_blink_info_t *)param;
    if (!blink_info) {
        vTaskDelete(NULL);
        return;
    }

    if (!oled_initialized) {
        free(blink_info);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Blink animation for relay %d", blink_info->relay_num + 1);

    for (int i = 0; i < blink_info->blink_count; i++) {
        app_oled_render_dashboard(blink_info->relay_num, false);
        app_oled_commit_frame();
        vTaskDelay(pdMS_TO_TICKS(BLINK_DELAY_MS));

        app_oled_render_dashboard(-1, true);
        app_oled_commit_frame();
        vTaskDelay(pdMS_TO_TICKS(BLINK_DELAY_MS));
    }

    app_oled_display_all_relays();

    free(blink_info);
    vTaskDelete(NULL);
}

void app_oled_test_pattern(void)
{
    app_oled_clear_display();

    for (int x = 0; x < OLED_WIDTH; x += 4) {
        app_oled_draw_pixel(x, 0, true);
        app_oled_draw_pixel(OLED_WIDTH - 1 - x, OLED_HEIGHT - 1, true);
    }
    for (int y = 0; y < OLED_HEIGHT; y += 4) {
        app_oled_draw_pixel(0, y, true);
        app_oled_draw_pixel(OLED_WIDTH - 1, OLED_HEIGHT - 1 - y, true);
    }

    app_oled_draw_mini_text(10, 6, "RESET");
    app_oled_draw_mini_text(10, 12, "DISPLAY");

    frame_dirty = true;
    app_oled_commit_frame();
}

void app_oled_init(void)
{
    ESP_LOGI(TAG, "Initializing OLED graphics system");

    if (oled_initialized) {
        ESP_LOGW(TAG, "OLED already initialized");
        return;
    }

    if (!oled_mutex) {
        oled_mutex = xSemaphoreCreateMutex();
        if (!oled_mutex) {
            ESP_LOGE(TAG, "Failed to create OLED mutex");
            return;
        }
    }

    i2c_config_t i2c_config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = OLED_SDA_GPIO,
        .scl_io_num = OLED_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 100000
    };

    esp_err_t ret = i2c_param_config(I2C_MASTER_NUM, &i2c_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C config failed: %s", esp_err_to_name(ret));
        return;
    }

    ret = i2c_driver_install(I2C_MASTER_NUM, I2C_MODE_MASTER, 0, 0, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C driver install failed: %s", esp_err_to_name(ret));
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(200));

    uint8_t test_data[2] = {0x00, 0xAE};
    ret = i2c_master_write_to_device(I2C_MASTER_NUM, OLED_ADDRESS, test_data, 2, pdMS_TO_TICKS(1000));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "OLED not responding at 0x%02X: %s", OLED_ADDRESS, esp_err_to_name(ret));
        return;
    }

    const uint8_t init_sequence[] = {
        0xAE,
        0xD5, 0x80,
        0xA8, 0x1F,
        0xD3, 0x00,
        0x40,
        0x8D, 0x14,
        0x20, 0x02,
        0xA1,
        0xC8,
        0xDA, 0x02,
        0x81, 0x8F,
        0xD9, 0xF1,
        0xDB, 0x40,
        0xA4,
        0xA6,
        0x2E
    };

    ret = oled_send_commands(init_sequence, sizeof(init_sequence));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "OLED init sequence failed");
        return;
    }

    ret = oled_send_command(0xAF);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to turn display ON: %s", esp_err_to_name(ret));
        return;
    }

    oled_initialized = true;
    oled_sleeping = false;
    wifi_connected = false;
    oled_last_activity = xTaskGetTickCount();

    app_oled_display_all_relays();

    if (oled_idle_task_handle == NULL) {
        if (xTaskCreate(app_oled_idle_task, "oled_idle", 2048, NULL, 4, &oled_idle_task_handle) != pdPASS) {
            ESP_LOGE(TAG, "Failed to start OLED idle monitor task");
            oled_idle_task_handle = NULL;
        }
    }

    ESP_LOGI(TAG, "OLED graphics system ready");
}