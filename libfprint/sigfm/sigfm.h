/*
 * SIGFM - SIFT-based Geometric Fingerprint Matcher for small-area sensors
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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SIGFM_MAX_KEYPOINTS 512U
#define SIGFM_MIN_KEYPOINTS 8U

typedef struct _SigfmImgInfo SigfmImgInfo;

SigfmImgInfo *sigfm_extract (const uint8_t *pix,
                             int            width,
                             int            height);

void          sigfm_free_info (SigfmImgInfo *info);

SigfmImgInfo *sigfm_copy_info (const SigfmImgInfo *info);

bool          sigfm_info_equal (const SigfmImgInfo *a,
                                const SigfmImgInfo *b);

int           sigfm_keypoints_count (const SigfmImgInfo *info);

uint8_t      *sigfm_serialize_info (const SigfmImgInfo *info,
                                    size_t             *out_len);

void          sigfm_free_bytes (uint8_t *buf);

SigfmImgInfo *sigfm_deserialize_info (const uint8_t *buf,
                                      size_t         len);

int           sigfm_match_score (const SigfmImgInfo *enrolled,
                                 const SigfmImgInfo *probe);

#ifdef __cplusplus
}
#endif
