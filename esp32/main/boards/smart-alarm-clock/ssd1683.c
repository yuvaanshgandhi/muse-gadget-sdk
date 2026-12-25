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

// WeAct / Good Display 4.2" 400x300 B/W e-paper (GDEY042T81, SSD1683) on SPI3.
// Pins match smart-alarm-clock test hardware wiring (src/test_buzzer.cpp):
//   SCK=18, MOSI=23, CS=5, DC=17, RST=16, BUSY=4 (active HIGH).
// Init, full-refresh, power-off and deep-sleep sequence follow GxEPD2's
// GxEPD2_420_GDEY042T81 driver (Good Display demo example for SSD1683).

#include "ssd1683.h"

#include <stdbool.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ssd1683";

#define EPD_HOST            SPI3_HOST
#define EPD_PIN_SCLK        18
#define EPD_PIN_MOSI        23
#define EPD_PIN_CS          5
#define EPD_PIN_DC          17
#define EPD_PIN_RST         16
#define EPD_PIN_BUSY        4
#define EPD_SPI_HZ          (4 * 1000 * 1000)
#define EPD_BUSY_TIMEOUT_MS 10000

static spi_device_handle_t s_spi;
static uint8_t *s_chunk;
static bool s_hibernating = true;

static esp_err_t epd_tx(bool data, const uint8_t *buf, size_t len) {
    gpio_set_level(EPD_PIN_DC, data ? 1 : 0);
    while (len) {
        size_t n = len < SMART_CLOCK_EPD_BAND_BYTES ? len : SMART_CLOCK_EPD_BAND_BYTES;
        memcpy(s_chunk, buf, n);
        spi_transaction_t t = {.length = n * 8, .tx_buffer = s_chunk};
        esp_err_t err = spi_device_polling_transmit(s_spi, &t);
        if (err != ESP_OK) return err;
        buf += n;
        len -= n;
    }
    return ESP_OK;
}

static esp_err_t epd_write(bool data, const uint8_t *buf, size_t len) {
    gpio_set_level(EPD_PIN_CS, 0);
    esp_err_t err = epd_tx(data, buf, len);
    gpio_set_level(EPD_PIN_CS, 1);
    return err;
}

static esp_err_t epd_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    esp_err_t err = epd_write(false, &cmd, 1);
    if (err == ESP_OK && len) err = epd_write(true, data, len);
    return err;
}

static esp_err_t epd_wait_idle(const char *stage) {
    vTaskDelay(pdMS_TO_TICKS(10));  // allow SSD1683 BUSY to assert after command
    int busy_initial = gpio_get_level(EPD_PIN_BUSY);
    int64_t give_up = esp_timer_get_time() + EPD_BUSY_TIMEOUT_MS * 1000LL;
    while (gpio_get_level(EPD_PIN_BUSY) == 1) {
        if (esp_timer_get_time() > give_up) {
            ESP_LOGE(TAG, "BUSY timeout during %s", stage);
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (strcmp(stage, "refresh") == 0 && busy_initial == 0) {
        ESP_LOGW(TAG, "BUSY stayed LOW after refresh start (check panel wiring/power)");
    }
    return ESP_OK;
}

static void epd_reset(void) {
    gpio_set_level(EPD_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(EPD_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(EPD_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
}

static esp_err_t epd_set_full_window(void) {
    uint8_t entry = 0x03;  // x increase, y increase
    esp_err_t err = epd_cmd(0x11, &entry, 1);
    uint8_t x_range[] = {0x00, (SMART_CLOCK_EPD_WIDTH / 8) - 1};
    if (err == ESP_OK) err = epd_cmd(0x44, x_range, sizeof(x_range));
    uint8_t y_range[] = {
        0x00, 0x00,
        (SMART_CLOCK_EPD_HEIGHT - 1) & 0xFF,
        (SMART_CLOCK_EPD_HEIGHT - 1) >> 8,
    };
    if (err == ESP_OK) err = epd_cmd(0x45, y_range, sizeof(y_range));
    uint8_t x_cur = 0x00;
    if (err == ESP_OK) err = epd_cmd(0x4E, &x_cur, 1);
    uint8_t y_cur[] = {0x00, 0x00};
    if (err == ESP_OK) err = epd_cmd(0x4F, y_cur, sizeof(y_cur));
    return err;
}

static void epd_hibernate(void) {
    uint8_t power_off = 0x83;
    if (epd_cmd(0x22, &power_off, 1) == ESP_OK &&
        epd_cmd(0x20, NULL, 0) == ESP_OK) {
        (void)epd_wait_idle("power_off");
    }
    uint8_t sleep_mode = 0x01;
    if (epd_cmd(0x10, &sleep_mode, 1) == ESP_OK) {
        s_hibernating = true;
    }
}

esp_err_t ssd1683_init_bus(void) {
    const gpio_config_t out = {
        .pin_bit_mask = (1ULL << EPD_PIN_CS) | (1ULL << EPD_PIN_DC) | (1ULL << EPD_PIN_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    const gpio_config_t busy = {
        .pin_bit_mask = (1ULL << EPD_PIN_BUSY),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    esp_err_t err = gpio_config(&out);
    if (err == ESP_OK) err = gpio_config(&busy);
    if (err != ESP_OK) return err;

    gpio_set_level(EPD_PIN_CS, 1);
    gpio_set_level(EPD_PIN_DC, 0);
    gpio_set_level(EPD_PIN_RST, 1);

    s_chunk = heap_caps_malloc(SMART_CLOCK_EPD_BAND_BYTES, MALLOC_CAP_DMA);
    if (!s_chunk) return ESP_ERR_NO_MEM;

    const spi_bus_config_t bus = {
        .sclk_io_num = EPD_PIN_SCLK,
        .mosi_io_num = EPD_PIN_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SMART_CLOCK_EPD_BAND_BYTES,
    };
    const spi_device_interface_config_t dev = {
        .mode = 0,
        .clock_speed_hz = EPD_SPI_HZ,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    err = spi_bus_initialize(EPD_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err == ESP_OK) err = spi_bus_add_device(EPD_HOST, &dev, &s_spi);
    if (err != ESP_OK) {
        heap_caps_free(s_chunk);
        s_chunk = NULL;
    }
    return err;
}

esp_err_t ssd1683_begin_refresh(void) {
    if (!s_spi || !s_chunk) return ESP_ERR_INVALID_STATE;
    if (s_hibernating) {
        epd_reset();
        s_hibernating = false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    esp_err_t err = epd_cmd(0x12, NULL, 0);  // SWRESET
    vTaskDelay(pdMS_TO_TICKS(10));
    if (err == ESP_OK) err = epd_wait_idle("swreset");
    uint8_t drv[] = {0x2B, 0x01, 0x00};  // MUX = 300
    if (err == ESP_OK) err = epd_cmd(0x01, drv, sizeof(drv));
    uint8_t border = 0x01;
    if (err == ESP_OK) err = epd_cmd(0x3C, &border, 1);
    uint8_t temp = 0x80;  // internal temperature sensor
    if (err == ESP_OK) err = epd_cmd(0x18, &temp, 1);
    if (err == ESP_OK) err = epd_set_full_window();
    return err;
}

esp_err_t ssd1683_begin_ram(uint8_t cmd) {
    esp_err_t err = epd_set_full_window();
    if (err != ESP_OK) return err;
    gpio_set_level(EPD_PIN_CS, 0);
    err = epd_tx(false, &cmd, 1);
    if (err != ESP_OK) gpio_set_level(EPD_PIN_CS, 1);
    return err;
}

esp_err_t ssd1683_write_ram(const uint8_t *data, size_t len) {
    esp_err_t err = epd_tx(true, data, len);
    if (err != ESP_OK) gpio_set_level(EPD_PIN_CS, 1);
    return err;
}

esp_err_t ssd1683_end_ram(void) {
    gpio_set_level(EPD_PIN_CS, 1);
    return ESP_OK;
}

esp_err_t ssd1683_finish_refresh(void) {
    uint8_t ctrl[] = {0x40, 0x00};  // bypass RED as 0, single chip
    esp_err_t err = epd_cmd(0x21, ctrl, sizeof(ctrl));
    uint8_t seq = 0xF7;  // full refresh
    if (err == ESP_OK) err = epd_cmd(0x22, &seq, 1);

    int64_t start = esp_timer_get_time();
    if (err == ESP_OK) err = epd_cmd(0x20, NULL, 0);
    if (err == ESP_OK) err = epd_wait_idle("refresh");
    int ms = (int)((esp_timer_get_time() - start) / 1000);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "full refresh in %d ms", ms);
    } else {
        ESP_LOGE(TAG, "refresh failed: %s", esp_err_to_name(err));
    }
    epd_hibernate();
    return err;
}

esp_err_t ssd1683_refresh(const uint8_t *frame, size_t len) {
    if (!frame || len != SMART_CLOCK_EPD_FRAME_BYTES) return ESP_ERR_INVALID_ARG;
    esp_err_t err = ssd1683_begin_refresh();
    if (err == ESP_OK) err = ssd1683_begin_ram(0x26);
    if (err == ESP_OK) err = ssd1683_write_ram(frame, len);
    if (err == ESP_OK) err = ssd1683_end_ram();
    if (err == ESP_OK) err = ssd1683_begin_ram(0x24);
    if (err == ESP_OK) err = ssd1683_write_ram(frame, len);
    if (err == ESP_OK) err = ssd1683_end_ram();
    if (err == ESP_OK) err = ssd1683_finish_refresh();
    return err;
}
