/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

// 1-bit B/W status screen and image backend for the smart-alarm-clock ESP32
// (classic ESP32, 4 MB flash, no PSRAM, 400x300 GDEY042T81 / SSD1683 e-ink).
//
// Renders status cards into a 1 KB band buffer (20 rows x 50 bytes) to keep
// internal RAM free for TLS and the Noise control session. Image draws stream
// through the same band buffer straight into the panel's RAM (plane 0x24):
// image_fetch delivers rects top-to-bottom (JPEG MCU tiles left-to-right, raw
// full-width bands), so no 15 KB framebuffer is ever allocated. Untouched
// areas stay white. Plane 0x26 is streamed white at draw_done: finish_refresh
// bypasses RED as 0, so the BW plane alone decides the picture, and a stale
// status card left in 0x26 can never show through.

#include "happy_anim.h"
#include "led_status.h"
#include "link_pairing.h"
#include "pixel_font.h"
#include "ssd1683.h"

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "smartclock.epd";

typedef enum {
    CARD_NONE,
    CARD_STARTING,
    CARD_PAIR,
    CARD_CONFIRM,
    CARD_CONNECTING,
    CARD_CONNECTED,
    CARD_RECONNECTING,
    CARD_ERROR,
} status_card_t;

// 1 KB band buffer (MSB leftmost, 1 = white, 0 = black).
static uint8_t s_band[SMART_CLOCK_EPD_BAND_BYTES];
static int s_band_y;
static int s_band_rows;

// An image streaming into panel RAM: s_band holds the rows from s_band_y
// that have not been flushed yet. s_img_failed latches a panel write error;
// the rest of the image is refused, but draw_done still refreshes what
// arrived. Both are only touched under s_lock; s_img_active is atomic so the
// restore task can defer without taking the lock first.
static atomic_bool s_img_active;
static bool s_img_failed;

static SemaphoreHandle_t s_lock;
static TaskHandle_t s_restore_task;

static atomic_int s_card;
static atomic_bool s_ready;
static atomic_bool s_paired;
static atomic_bool s_restore_pending;
static atomic_bool s_picture_visible;
static atomic_bool s_force_restore;
static atomic_bool s_confirm_shown;

static portMUX_TYPE s_title_lock = portMUX_INITIALIZER_UNLOCKED;
static char s_title[32] = "Muse";

static const uint8_t s_bayer4[4][4] = {
    {  8, 136,  40, 168},
    {200,  72, 232, 104},
    { 56, 184,  24, 152},
    {248, 120, 216,  88},
};

static inline void band_clear(bool white) {
    memset(s_band, white ? 0xFF : 0x00, sizeof(s_band));
}

static inline void band_set_pixel(int x, int y, bool white) {
    if (x < 0 || x >= SMART_CLOCK_EPD_WIDTH) return;
    if (y < s_band_y || y >= s_band_y + s_band_rows) return;
    size_t idx = (size_t)(y - s_band_y) * SMART_CLOCK_EPD_ROW_BYTES + (size_t)(x >> 3);
    uint8_t mask = (uint8_t)(0x80U >> (x & 7));
    if (white) {
        s_band[idx] |= mask;
    } else {
        s_band[idx] &= (uint8_t)~mask;
    }
}

static void band_fill_rect(int x, int y, int w, int h, bool white) {
    int y0 = y > s_band_y ? y : s_band_y;
    int y1 = y + h < s_band_y + s_band_rows ? y + h : s_band_y + s_band_rows;
    if (y0 >= y1) return;
    int x0 = x < 0 ? 0 : x;
    int x1 = x + w > SMART_CLOCK_EPD_WIDTH ? SMART_CLOCK_EPD_WIDTH : x + w;
    for (int py = y0; py < y1; py++) {
        for (int px = x0; px < x1; px++) {
            band_set_pixel(px, py, white);
        }
    }
}

static void band_stroke_rect(int x, int y, int w, int h, int thickness, bool white) {
    band_fill_rect(x, y, w, thickness, white);
    band_fill_rect(x, y + h - thickness, w, thickness, white);
    band_fill_rect(x, y, thickness, h, white);
    band_fill_rect(x + w - thickness, y, thickness, h, white);
}

static int text_width(const char *text, int scale) {
    if (!text || !text[0]) return 0;
    return (int)strlen(text) * (PIXEL_FONT_WIDTH + 1) * scale - scale;
}

static void band_draw_char(char c, int x, int y, int scale, bool white) {
    if (y + PIXEL_FONT_HEIGHT * scale <= s_band_y || y >= s_band_y + s_band_rows) return;
    unsigned char uc = (unsigned char)c;
    if (uc < PIXEL_FONT_FIRST || uc > PIXEL_FONT_LAST) uc = '?';
    const uint8_t *glyph = pixel_font[uc - PIXEL_FONT_FIRST];
    for (int col = 0; col < PIXEL_FONT_WIDTH; col++) {
        uint8_t bits = glyph[col];
        for (int row = 0; row < PIXEL_FONT_HEIGHT; row++) {
            if (bits & (1U << row)) {
                band_fill_rect(x + col * scale, y + row * scale, scale, scale, white);
            }
        }
    }
}

static void band_draw_text_centered(const char *text, int y, int scale, bool white) {
    if (!text || !text[0]) return;
    if (y + PIXEL_FONT_HEIGHT * scale <= s_band_y || y >= s_band_y + s_band_rows) return;
    int max_chars = (SMART_CLOCK_EPD_WIDTH - 32) / ((PIXEL_FONT_WIDTH + 1) * scale);
    if (max_chars < 1) max_chars = 1;
    char clipped[64];
    size_t len = strlen(text);
    if ((int)len > max_chars) len = (size_t)max_chars;
    if (len >= sizeof(clipped)) len = sizeof(clipped) - 1;
    memcpy(clipped, text, len);
    clipped[len] = '\0';

    int x = (SMART_CLOCK_EPD_WIDTH - text_width(clipped, scale)) / 2;
    for (size_t i = 0; i < len; i++) {
        band_draw_char(clipped[i], x + (int)i * (PIXEL_FONT_WIDTH + 1) * scale, y, scale, white);
    }
}

static inline uint8_t luma_from_rgb565(uint16_t px) {
    int r = (px >> 11) & 0x1F;
    int g = (px >> 5) & 0x3F;
    int b = px & 0x1F;
    r = (r << 3) | (r >> 2);
    g = (g << 2) | (g >> 4);
    b = (b << 3) | (b >> 2);
    return (uint8_t)((77 * r + 150 * g + 29 * b + 128) >> 8);
}

static void band_draw_mascot(int y0, int scale) {
    int mh = HAPPY_ANIM_HEIGHT * scale;
    if (y0 + mh <= s_band_y || y0 >= s_band_y + s_band_rows) return;
    const int x0 = (SMART_CLOCK_EPD_WIDTH - HAPPY_ANIM_WIDTH * scale) / 2;
    for (int py = s_band_y; py < s_band_y + s_band_rows; py++) {
        if (py < y0 || py >= y0 + mh) continue;
        int sy = (py - y0) / scale;
        const uint8_t *row = happy_anim_frames[0] + sy * HAPPY_ANIM_WIDTH;
        for (int sx = 0; sx < HAPPY_ANIM_WIDTH; sx++) {
            if (!row[sx]) continue;
            uint16_t be = happy_anim_palette[row[sx]];
            uint16_t rgb = (uint16_t)((be >> 8) | (be << 8));
            uint8_t luma = luma_from_rgb565(rgb);
            for (int dx = 0; dx < scale; dx++) {
                int px = x0 + sx * scale + dx;
                band_set_pixel(px, py, luma >= s_bayer4[py & 3][px & 3]);
            }
        }
    }
}

static void render_card_band(const char *title, const char *state, const char *hint) {
    band_clear(true);
    band_stroke_rect(8, 8, SMART_CLOCK_EPD_WIDTH - 16, SMART_CLOCK_EPD_HEIGHT - 16, 2, false);
    band_fill_rect(14, 14, SMART_CLOCK_EPD_WIDTH - 28, 36, false);
    band_draw_text_centered(title, 24, 2, true);
    band_draw_mascot(68, 2);
    band_draw_text_centered(state, 208, 2, false);
    band_fill_rect(28, 240, SMART_CLOCK_EPD_WIDTH - 56, 1, false);
    band_draw_text_centered(hint, 256, 1, false);
}

static esp_err_t stream_card_plane(uint8_t cmd, const char *title, const char *state, const char *hint) {
    esp_err_t err = ssd1683_begin_ram(cmd);
    for (int y = 0; err == ESP_OK && y < SMART_CLOCK_EPD_HEIGHT; y += SMART_CLOCK_EPD_BAND_ROWS) {
        s_band_y = y;
        s_band_rows = SMART_CLOCK_EPD_HEIGHT - y;
        if (s_band_rows > SMART_CLOCK_EPD_BAND_ROWS) s_band_rows = SMART_CLOCK_EPD_BAND_ROWS;
        render_card_band(title, state, hint);
        err = ssd1683_write_ram(s_band, (size_t)s_band_rows * SMART_CLOCK_EPD_ROW_BYTES);
    }
    (void)ssd1683_end_ram();
    return err;
}

static bool prompt_waiting(void) {
    return atomic_load(&s_card) == CARD_CONFIRM || link_pairing_confirmation_armed();
}

static void refresh_starts(void) {
    if (atomic_exchange(&s_confirm_shown, false)) {
        link_pairing_prompt_hidden();
    }
}

static bool draw_status_card(status_card_t card) {
    char title[sizeof(s_title)];
    portENTER_CRITICAL(&s_title_lock);
    memcpy(title, s_title, sizeof(title));
    portEXIT_CRITICAL(&s_title_lock);

    static const char *const labels[] = {
        [CARD_NONE]         = "Starting...",
        [CARD_STARTING]     = "Starting...",
        [CARD_PAIR]         = "Open Muse to pair",
        [CARD_CONFIRM]      = "Press BOOT to confirm",
        [CARD_CONNECTING]   = "Connecting...",
        [CARD_CONNECTED]    = "Connected",
        [CARD_RECONNECTING] = "Reconnecting...",
        [CARD_ERROR]        = "Connection error",
    };
    const char *state = labels[card];
    const char *hint = (card == CARD_CONFIRM)
                           ? "BOOT button (GPIO 0)"
                           : (card == CARD_PAIR)
                                 ? "Look for MuseGadget-Disp"
                                 : "Smart Alarm Clock ESP32";

    esp_err_t err = ssd1683_begin_refresh();
    if (err == ESP_OK) err = stream_card_plane(0x26, title, state, hint);
    if (err == ESP_OK) err = stream_card_plane(0x24, title, state, hint);
    if (err != ESP_OK) return false;

    refresh_starts();
    return ssd1683_finish_refresh() == ESP_OK;
}

#define PROMPT_RETRY_MS 2000

static void restore_task(void *arg) {
    (void)arg;
    for (;;) {
        bool shown = atomic_load(&s_confirm_shown);
        bool held = shown && atomic_load(&s_card) != CARD_CONFIRM;
        bool retry = (prompt_waiting() && !shown) || held;
        if (!ulTaskNotifyTake(pdTRUE, retry ? pdMS_TO_TICKS(PROMPT_RETRY_MS) : portMAX_DELAY) && retry) {
            bool waiting = prompt_waiting();
            if (waiting && shown) continue;
            atomic_store(&s_restore_pending, true);
            atomic_store(&s_force_restore, true);
        }
        vTaskDelay(pdMS_TO_TICKS(900));
        bool presented = false;
        uint32_t epoch = 0;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (atomic_load(&s_img_active)) {
            // An image is streaming into panel RAM: a card refresh now would
            // overwrite it. Keep the restore pending and look again shortly;
            // draw_done also notifies when a prompt is waiting.
            xSemaphoreGive(s_lock);
            xTaskNotifyGive(s_restore_task);
            continue;
        }
        if (atomic_exchange(&s_restore_pending, false)) {
            bool prompt = prompt_waiting();
            bool forced = atomic_exchange(&s_force_restore, false) || prompt;
            if (forced || !atomic_load(&s_picture_visible)) {
                status_card_t card = prompt ? CARD_CONFIRM : atomic_load(&s_card);
                bool ok = draw_status_card(card);
                if (ok) atomic_store(&s_picture_visible, false);
                if (ok) atomic_store(&s_confirm_shown, card == CARD_CONFIRM);
                presented = ok && card == CARD_CONFIRM;
                epoch = link_pairing_prompt_epoch();
            }
        }
        xSemaphoreGive(s_lock);
        if (presented) link_pairing_prompt_presented_at(epoch);
    }
}

bool led_status_init(void) {
    link_pairing_set_late_prompt();
    if (ssd1683_init_bus() != ESP_OK) {
        ESP_LOGE(TAG, "SSD1683 init failed");
        return false;
    }
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return false;
    if (xTaskCreate(restore_task, "sc_epd_status", 4096, NULL, 2, &s_restore_task) != pdPASS) {
        vSemaphoreDelete(s_lock);
        s_lock = NULL;
        return false;
    }
    atomic_store(&s_ready, true);
    ESP_LOGI(TAG, "GDEY042T81 (SSD1683) ready: 400x300, 1 bpp (band mode)");
    return true;
}

void led_status_set_state(led_state_t state) {
    if (!atomic_load(&s_ready)) return;

    status_card_t card;
    switch (state) {
        case LED_STATE_BOOT:
            card = CARD_STARTING;
            break;
        case LED_STATE_BLE_ADVERTISING:
        case LED_STATE_SETUP_IDLE:
        case LED_STATE_UNPAIRED:
            card = CARD_PAIR;
            atomic_store(&s_paired, false);
            atomic_store(&s_picture_visible, false);
            break;
        case LED_STATE_PAIRING_CONFIRM_REQUIRED:
            card = CARD_CONFIRM;
            break;
        case LED_STATE_BLE_CONNECTED:
            card = CARD_PAIR;
            break;
        case LED_STATE_AUTH_OK:
            atomic_store(&s_paired, true);
            card = CARD_CONNECTING;
            break;
        case LED_STATE_WS_CONNECTED:
            atomic_store(&s_paired, true);
            card = CARD_CONNECTED;
            break;
        case LED_STATE_WS_DISCONNECTED:
            card = atomic_load(&s_paired) ? CARD_RECONNECTING : CARD_CONNECTING;
            break;
        case LED_STATE_ERROR:
            card = CARD_ERROR;
            break;
        default:
            card = CARD_CONNECTING;
            break;
    }

    bool changed = atomic_exchange(&s_card, card) != (int)card;
    uint32_t epoch = link_pairing_prompt_epoch();
    if (atomic_load(&s_confirm_shown) && prompt_waiting()) {
        if (card == CARD_CONFIRM) link_pairing_prompt_presented_at(epoch);
        xTaskNotifyGive(s_restore_task);
    } else if (changed && (!atomic_load(&s_picture_visible) || prompt_waiting())) {
        atomic_store(&s_restore_pending, true);
        xTaskNotifyGive(s_restore_task);
    }
}

void led_status_set_title(const char *title) {
    const char *next = (title && title[0]) ? title : "Muse";
    portENTER_CRITICAL(&s_title_lock);
    bool changed = strncmp(s_title, next, sizeof(s_title) - 1) != 0;
    strlcpy(s_title, next, sizeof(s_title));
    portEXIT_CRITICAL(&s_title_lock);
    if (changed && atomic_load(&s_ready) && !atomic_load(&s_picture_visible)) {
        atomic_store(&s_restore_pending, true);
        xTaskNotifyGive(s_restore_task);
    }
}

bool led_status_display_info(int *width, int *height) {
    if (!atomic_load(&s_ready)) return false;
    *width = SMART_CLOCK_EPD_WIDTH;
    *height = SMART_CLOCK_EPD_HEIGHT;
    return true;
}

int led_status_display_bits(void) {
    return atomic_load(&s_ready) ? 1 : 0;
}

bool led_status_display_round(void) {
    return false;
}

// Image bands are 16 rows, anchored at the first rect's top row: a JPEG MCU
// tile is at most 16 rows tall and tiles in a row share its top, so no tile
// is ever split across a flushed band (a 20-row band would split a tile that
// crosses its boundary, and the next tile in that row would start above the
// flushed rows). Raw bands are 4 rows from the same anchor. The band buffer
// itself holds 20 rows for status cards.
#define IMG_BAND_ROWS 16

// Flush the current image band to panel RAM and start the next one white.
// Caller holds s_lock and an image session is active.
static bool img_flush_band(void) {
    esp_err_t err = ssd1683_write_ram(s_band, (size_t)s_band_rows * SMART_CLOCK_EPD_ROW_BYTES);
    s_band_y += s_band_rows;
    s_band_rows = SMART_CLOCK_EPD_HEIGHT - s_band_y;
    if (s_band_rows > IMG_BAND_ROWS) s_band_rows = IMG_BAND_ROWS;
    band_clear(true);
    if (err != ESP_OK) s_img_failed = true;
    return err == ESP_OK;
}

// Open an image session: wake the panel, stream the white rows above the
// image, and start the first band at its top row. The panel keeps showing
// the old picture until draw_done refreshes. Caller holds s_lock.
static bool img_begin(int first_y) {
    if (ssd1683_begin_refresh() != ESP_OK) return false;
    if (ssd1683_begin_ram(0x24) != ESP_OK) return false;
    band_clear(true);
    for (int y = 0; y < first_y; y += SMART_CLOCK_EPD_BAND_ROWS) {
        int rows = first_y - y;
        if (rows > SMART_CLOCK_EPD_BAND_ROWS) rows = SMART_CLOCK_EPD_BAND_ROWS;
        if (ssd1683_write_ram(s_band, (size_t)rows * SMART_CLOCK_EPD_ROW_BYTES) != ESP_OK) {
            return false;
        }
    }
    s_band_y = first_y;
    s_band_rows = SMART_CLOCK_EPD_HEIGHT - first_y;
    if (s_band_rows > IMG_BAND_ROWS) s_band_rows = IMG_BAND_ROWS;
    band_clear(true);
    s_img_failed = false;
    atomic_store(&s_img_active, true);
    return true;
}

bool led_status_draw_rect(int x, int y, int w, int h, const uint16_t *pixels) {
    if (!atomic_load(&s_ready) || !pixels || x < 0 || y < 0 || w <= 0 || h <= 0 ||
        x >= SMART_CLOCK_EPD_WIDTH || y >= SMART_CLOCK_EPD_HEIGHT ||
        w > SMART_CLOCK_EPD_WIDTH - x || h > SMART_CLOCK_EPD_HEIGHT - y) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!atomic_load(&s_img_active) && !img_begin(y)) {
        ESP_LOGE(TAG, "image stream start failed");
        xSemaphoreGive(s_lock);
        return false;
    }
    // Rects arrive top-to-bottom; rows already flushed to panel RAM cannot
    // be redrawn, and a latched panel error refuses the rest of the image.
    if (s_img_failed || y < s_band_y) {
        s_img_failed = true;
        xSemaphoreGive(s_lock);
        return false;
    }
    const uint8_t *src = (const uint8_t *)pixels;
    for (int row = 0; row < h; row++) {
        int py = y + row;
        while (py >= s_band_y + s_band_rows) {
            if (!img_flush_band()) {
                xSemaphoreGive(s_lock);
                return false;
            }
        }
        for (int col = 0; col < w; col++) {
            int px = x + col;
            uint16_t rgb = (uint16_t)((uint16_t)src[0] << 8 | src[1]);
            src += 2;
            uint8_t luma = luma_from_rgb565(rgb);
            band_set_pixel(px, py, luma >= s_bayer4[py & 3][px & 3]);
        }
    }
    xSemaphoreGive(s_lock);
    return true;
}

bool led_status_draw_done(void) {
    if (!atomic_load(&s_ready)) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = false;
    if (atomic_load(&s_img_active)) {
        // Flush the rows that arrived (the rest of the band and every row
        // below it stay white), then stream plane 0x26 white so no stale
        // status card remains in it, and refresh what arrived even if the
        // download or a panel write broke off partway.
        while (s_band_y < SMART_CLOCK_EPD_HEIGHT) {
            if (!img_flush_band()) break;
        }
        ok = !s_img_failed;
        if (ssd1683_end_ram() != ESP_OK) ok = false;
        if (ssd1683_begin_ram(0x26) != ESP_OK) {
            ok = false;
        } else {
            band_clear(true);
            for (int y = 0; y < SMART_CLOCK_EPD_HEIGHT; y += SMART_CLOCK_EPD_BAND_ROWS) {
                int rows = SMART_CLOCK_EPD_HEIGHT - y;
                if (rows > SMART_CLOCK_EPD_BAND_ROWS) rows = SMART_CLOCK_EPD_BAND_ROWS;
                if (ssd1683_write_ram(s_band, (size_t)rows * SMART_CLOCK_EPD_ROW_BYTES) != ESP_OK) {
                    ok = false;
                    break;
                }
            }
            if (ssd1683_end_ram() != ESP_OK) ok = false;
        }
        refresh_starts();
        if (ssd1683_finish_refresh() != ESP_OK) ok = false;
        atomic_store(&s_img_active, false);
        if (ok) atomic_store(&s_picture_visible, true);
    }
    xSemaphoreGive(s_lock);
    if (prompt_waiting() && !atomic_load(&s_confirm_shown)) {
        atomic_store(&s_restore_pending, true);
        xTaskNotifyGive(s_restore_task);
    }
    return ok;
}

void led_status_show_animation(void) {
    if (!atomic_load(&s_ready)) return;
    atomic_store(&s_force_restore, true);
    atomic_store(&s_restore_pending, true);
    xTaskNotifyGive(s_restore_task);
}

void led_status_set_voice(led_voice_t voice) { (void)voice; }
void led_status_set_level(float level) { (void)level; }
void led_status_show_volume(int percent) { (void)percent; }
void led_status_show_wake_word(bool on) { (void)on; }
void led_status_set_wake_listening(bool on) { (void)on; }
void led_status_set_bench(bool on) { (void)on; }
