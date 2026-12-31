/*
 * Egis Technology Inc. (aka. LighTuning) EH575 (0575) driver for libfprint
 * Copyright (C) 2026 OverLoardPro <reynardruslan@gmail.com>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#pragma once

#include "drivers_api.h"

/* USB interface & endpoints (1c7a:0575) */
#define EGIS0575_INTF            0
#define EGIS0575_EP_OUT          (0x01 | FPI_USB_ENDPOINT_OUT)
#define EGIS0575_EP_IN           (0x02 | FPI_USB_ENDPOINT_IN)

/* Frame geometry: 103x52 (0x67 x 0x34 = 0x14ec = 5356 bytes), upscaled 2x for NBIS */
#define EGIS0575_IMG_WIDTH       103
#define EGIS0575_IMG_HEIGHT      52
#define EGIS0575_IMG_SIZE        (EGIS0575_IMG_WIDTH * EGIS0575_IMG_HEIGHT)
#define EGIS0575_RESIZE          2

/* Framing constants ("EGIS" requests, "SIGE" control responses) */
#define EGIS0575_RESP_MIN_LEN    7
#define EGIS0575_RESP_MAX_LEN    64
#define EGIS0575_RESP_STATUS_OK  0x01
#define EGIS0575_REG00_READY     0xaa

/* Timing & retry limits */
#define EGIS0575_TIMEOUT_MS         2000
#define EGIS0575_RESET_DELAY_MS     2
#define EGIS0575_RESET_MAX_POLLS    30
#define EGIS0575_POLL_DELAY_MS      45
#define EGIS0575_SETTLE_DELAY_MS    50
#define EGIS0575_SETTLE_MAX_FRAMES  5
#define EGIS0575_RELEASE_DELAY_MS   80
#define EGIS0575_MAX_FRAME_CHUNKS   4

/* Finger detection, background calibration, and coverage quality gating */
#define EGIS0575_BG_MAX_VAR              550
#define EGIS0575_BG_MIN_EMPTY_FRAMES     2
#define EGIS0575_BG_MAX_AVG_FRAMES       4
#define EGIS0575_BAD_PIXEL_THRESH        40
#define EGIS0575_TILE_COLS               4
#define EGIS0575_TILE_ROWS               2
#define EGIS0575_TILE_VAR_MIN            80
#define EGIS0575_VERIFY_TILE_VAR_MIN     45
#define EGIS0575_TOUCH_DIFF_VAR          150
#define EGIS0575_VERIFY_TOUCH_DIFF_VAR   90
#define EGIS0575_RELEASE_DIFF_VAR        80
#define EGIS0575_VERIFY_RELEASE_DIFF_VAR 50
#define EGIS0575_MIN_ACTIVE_TILES        6
#define EGIS0575_VERIFY_MIN_ACTIVE_TILES 4
#define EGIS0575_MIN_CONTRAST            35
#define EGIS0575_VERIFY_MIN_CONTRAST     20
#define EGIS0575_CLEAR_CONSECUTIVE       2

/* Matcher thresholds (SIGFM rigid-similarity verified SIFT inliers) */
#define EGIS0575_BZ3_THRESHOLD   20
#define EGIS0575_SIGFM_THRESHOLD 13
#define EGIS0575_ENROLL_STAGES   30

typedef struct
{
  const guint8 *data;
  gsize         len;
  gsize         resp_len;
  guint         delay_ms;
} Egis0575Cmd;

G_DECLARE_FINAL_TYPE (FpDeviceEgis0575, fpi_device_egis0575, FPI, DEVICE_EGIS0575, FpImageDevice)
