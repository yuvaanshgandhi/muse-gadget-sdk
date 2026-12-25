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

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define SMART_CLOCK_EPD_WIDTH       400
#define SMART_CLOCK_EPD_HEIGHT      300
#define SMART_CLOCK_EPD_ROW_BYTES   (SMART_CLOCK_EPD_WIDTH / 8)
#define SMART_CLOCK_EPD_FRAME_BYTES (SMART_CLOCK_EPD_ROW_BYTES * SMART_CLOCK_EPD_HEIGHT)
#define SMART_CLOCK_EPD_BAND_ROWS   20
#define SMART_CLOCK_EPD_BAND_BYTES  (SMART_CLOCK_EPD_ROW_BYTES * SMART_CLOCK_EPD_BAND_ROWS)

esp_err_t ssd1683_init_bus(void);
esp_err_t ssd1683_begin_refresh(void);
esp_err_t ssd1683_begin_ram(uint8_t cmd);
esp_err_t ssd1683_write_ram(const uint8_t *data, size_t len);
esp_err_t ssd1683_end_ram(void);
esp_err_t ssd1683_finish_refresh(void);
esp_err_t ssd1683_refresh(const uint8_t *frame, size_t len);
