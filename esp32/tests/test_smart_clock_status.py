# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import shlex
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "main" / "boards" / "smart-alarm-clock"

FAKES = {
    "happy_anim.h": """
#pragma once
#include <stdint.h>
#define HAPPY_ANIM_WIDTH 2
#define HAPPY_ANIM_HEIGHT 2
static const uint8_t happy_anim_frames[1][4] = {{0, 0, 0, 0}};
static const uint16_t happy_anim_palette[1] = {0};
""",
    "link_pairing.h": """
#pragma once
#include <stdbool.h>
#include <stdint.h>
static inline void link_pairing_set_late_prompt(void) {}
static inline bool link_pairing_confirmation_armed(void) { return false; }
static inline uint32_t link_pairing_prompt_epoch(void) { return 0; }
static inline void link_pairing_prompt_presented_at(uint32_t epoch) { (void)epoch; }
static inline void link_pairing_prompt_hidden(void) {}
""",
    "esp_log.h": """
#pragma once
#define ESP_LOGI(tag, ...) ((void)(tag))
#define ESP_LOGW(tag, ...) ((void)(tag))
#define ESP_LOGE(tag, ...) ((void)(tag))
""",
    "esp_err.h": """
#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL (-1)
""",
    "freertos/FreeRTOS.h": """
#pragma once
#include <stdint.h>
typedef unsigned TickType_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
""",
    "freertos/semphr.h": """
#pragma once
#include "freertos/FreeRTOS.h"
typedef void *SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateMutex(void) {
    static int lock;
    return &lock;
}
static inline void vSemaphoreDelete(SemaphoreHandle_t m) { (void)m; }
static inline int xSemaphoreTake(SemaphoreHandle_t m, TickType_t t) {
    (void)m; (void)t; return pdTRUE;
}
static inline void xSemaphoreGive(SemaphoreHandle_t m) { (void)m; }
""",
    "freertos/task.h": """
#pragma once
#include "freertos/FreeRTOS.h"
typedef void *TaskHandle_t;
static void (*g_restore_fn)(void *);
static inline int xTaskCreate(void (*fn)(void *), const char *name, int stack,
                              void *arg, int prio, TaskHandle_t *task) {
    (void)name; (void)stack; (void)arg; (void)prio;
    g_restore_fn = fn;
    *task = (TaskHandle_t)fn;
    return pdPASS;
}
static inline void xTaskNotifyGive(TaskHandle_t t) { (void)t; }
static inline uint32_t ulTaskNotifyTake(int clear, TickType_t ticks) {
    (void)clear; (void)ticks; return 0;
}
static inline void vTaskDelay(TickType_t t) { (void)t; }
""",
}

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#undef strlcpy
#define strlcpy fake_strlcpy
static size_t strlcpy(char *dst, const char *src, size_t size) {
    size_t len = strlen(src);
    if (size) {
        size_t n = len < size - 1 ? len : size - 1;
        memcpy(dst, src, n);
        dst[n] = '\0';
    }
    return len;
}

#include "pixel_font.h"
const uint8_t pixel_font[PIXEL_FONT_LAST - PIXEL_FONT_FIRST + 1][PIXEL_FONT_WIDTH] = {{0}};

/* The panel, faked: each RAM plane captured whole. */
#include "ssd1683.h"
static uint8_t plane24[SMART_CLOCK_EPD_FRAME_BYTES];
static uint8_t plane26[SMART_CLOCK_EPD_FRAME_BYTES];
static uint8_t *cur_plane;
static size_t cur_pos;
static int begins, finishes, refreshes;
static bool write_fails;

esp_err_t ssd1683_init_bus(void) { return ESP_OK; }
esp_err_t ssd1683_begin_refresh(void) { begins++; return ESP_OK; }
esp_err_t ssd1683_begin_ram(uint8_t cmd) {
    cur_plane = cmd == 0x24 ? plane24 : cmd == 0x26 ? plane26 : NULL;
    assert(cur_plane);
    cur_pos = 0;
    return ESP_OK;
}
esp_err_t ssd1683_write_ram(const uint8_t *data, size_t len) {
    if (write_fails) return ESP_FAIL;
    assert(cur_plane && cur_pos + len <= SMART_CLOCK_EPD_FRAME_BYTES);
    memcpy(cur_plane + cur_pos, data, len);
    cur_pos += len;
    return ESP_OK;
}
esp_err_t ssd1683_end_ram(void) {
    /* A failed write leaves the plane short; expect_rect's sentinel fill
     * catches a short plane on the success paths. */
    cur_plane = NULL;
    return ESP_OK;
}
esp_err_t ssd1683_finish_refresh(void) { finishes++; return ESP_OK; }
esp_err_t ssd1683_refresh(const uint8_t *frame, size_t len) {
    (void)frame; (void)len; refreshes++; return ESP_OK;
}

#include "status.c"

static uint16_t tile[16 * 16];
static uint16_t rows_buf[400 * 20];

static void fill(uint16_t *buf, size_t n, bool white) {
    for (size_t i = 0; i < n; i++) buf[i] = white ? 0xFFFF : 0x0000;
}

static bool pixel(const uint8_t *plane, int x, int y) {
    return plane[(size_t)y * SMART_CLOCK_EPD_ROW_BYTES + (x >> 3)] & (0x80U >> (x & 7));
}

static void expect_rect(const uint8_t *plane, int x, int y, int w, int h, bool white) {
    for (int py = 0; py < SMART_CLOCK_EPD_HEIGHT; py++) {
        for (int px = 0; px < SMART_CLOCK_EPD_WIDTH; px++) {
            bool inside = px >= x && px < x + w && py >= y && py < y + h;
            assert(pixel(plane, px, py) == (inside ? white : true));
        }
    }
}

static void reset_panel(void) {
    memset(plane24, 0xAA, sizeof(plane24));
    memset(plane26, 0xAA, sizeof(plane26));
    begins = finishes = refreshes = 0;
    write_fails = false;
}

int main(void) {
    assert(led_status_init());

    /* No image yet: draw_done refuses and refreshes nothing. */
    reset_panel();
    assert(!led_status_draw_done());
    assert(!begins && !finishes);

    /* A centred 32x32 black JPEG, as 16x16 MCU tiles left-to-right,
     * top-to-bottom: the rest of the panel stays white, plane 0x26 is
     * streamed white, and no framebuffer refresh is used. */
    reset_panel();
    fill(tile, 16 * 16, false);
    for (int ty = 0; ty < 2; ty++) {
        for (int tx = 0; tx < 2; tx++) {
            assert(led_status_draw_rect(184 + tx * 16, 134 + ty * 16, 16, 16, tile));
        }
    }
    assert(led_status_draw_done());
    expect_rect(plane24, 184, 134, 32, 32, false);
    expect_rect(plane26, 0, 0, 0, 0, true);
    assert(begins == 1 && finishes == 1 && !refreshes);

    /* Raw full-width bands crossing a 20-row band boundary, then a partial
     * image: what arrived shows, the rows below stay white. */
    reset_panel();
    fill(rows_buf, 400 * 18, true);
    assert(led_status_draw_rect(0, 0, 400, 18, rows_buf));
    fill(rows_buf, 400 * 4, false);
    assert(led_status_draw_rect(0, 18, 400, 4, rows_buf));
    assert(led_status_draw_done());
    expect_rect(plane24, 0, 18, 400, 4, false);
    assert(finishes == 1);

    /* A rect for rows already flushed is refused; draw_done still shows
     * what arrived but reports the failure. */
    reset_panel();
    fill(tile, 16 * 16, false);
    assert(led_status_draw_rect(0, 100, 16, 16, tile));
    assert(!led_status_draw_rect(0, 0, 16, 16, tile));
    assert(!led_status_draw_done());
    expect_rect(plane24, 0, 100, 16, 16, false);
    assert(finishes == 1);

    /* A panel write error latches: later rects refuse, draw_done reports
     * failure, and the next image starts clean. */
    reset_panel();
    fill(rows_buf, 400 * 4, false);
    assert(led_status_draw_rect(0, 0, 400, 4, rows_buf));
    write_fails = true;
    assert(!led_status_draw_rect(0, 100, 400, 4, rows_buf));
    write_fails = false;
    assert(!led_status_draw_done());
    reset_panel();
    fill(tile, 16 * 16, false);
    assert(led_status_draw_rect(0, 0, 16, 16, tile));
    assert(led_status_draw_done());
    expect_rect(plane24, 0, 0, 16, 16, false);

    puts("smart clock status streaming ok");
    return 0;
}
"""


class SmartClockStatusTest(unittest.TestCase):
    def test_image_streaming(self) -> None:
        cc = shlex.split(os.environ.get("CC", "cc"))
        if not cc or shutil.which(cc[0]) is None:
            raise unittest.SkipTest("C compiler not available")
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            for name, text in FAKES.items():
                path = tmp / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text)
            harness = tmp / "harness.c"
            harness.write_text(HARNESS)
            binary = tmp / "harness"
            compile_proc = subprocess.run(
                [
                    *cc,
                    "-std=c11",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-g",
                    "-O1",
                    "-I",
                    str(tmp),
                    "-I",
                    str(ROOT / "main"),
                    "-I",
                    str(BOARD),
                    str(harness),
                    "-o",
                    str(binary),
                ],
                cwd=ROOT,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            self.assertEqual(
                compile_proc.returncode,
                0,
                msg=compile_proc.stdout + compile_proc.stderr,
            )
            run_proc = subprocess.run(
                [str(binary)],
                cwd=ROOT,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
            )
            self.assertEqual(
                run_proc.returncode,
                0,
                msg=run_proc.stdout + run_proc.stderr,
            )
            self.assertIn("smart clock status streaming ok", run_proc.stdout)


if __name__ == "__main__":
    unittest.main()
