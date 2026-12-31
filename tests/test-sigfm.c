/*
 * Unit tests for SIGFM matcher extraction, serialization, and FpPrint integration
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

#include <glib.h>
#include <math.h>
#include <string.h>

#include "fpi-image.h"
#include "fpi-print.h"
#include "sigfm.h"

#define TEST_W 206
#define TEST_H 104

/* Generate a synthetic fingerprint-like curved-ridge pattern with rich local features */
static void
make_synthetic_pattern (guint8 *buf, gint w, gint h, gint shift_x, gint shift_y, gdouble freq_scale, gdouble phase_offset)
{
  gint y, x;

  for (y = 0; y < h; y++)
    {
      for (x = 0; x < w; x++)
        {
          gdouble px = (gdouble) (x + shift_x);
          gdouble py = (gdouble) (y + shift_y);
          gdouble cx = px - 95.0;
          gdouble cy = py - 52.0;
          gdouble r = sqrt (cx * cx + cy * cy);
          gdouble theta = atan2 (cy, cx);
          gdouble ridges = sin (r * 0.55 * freq_scale + 2.2 * sin (theta * 3.0 + phase_offset) + phase_offset);
          gdouble texture = 0.45 * sin (px * 0.37 + phase_offset) * cos (py * 0.41 - phase_offset)
                            + 0.35 * cos ((px * 0.29 - py * 0.33) * freq_scale + phase_offset)
                            + 0.30 * sin ((px * 0.61 + py * 0.47) * freq_scale - phase_offset);
          gdouble val = 128.0 + 85.0 * ridges + 55.0 * texture;

          buf[y * w + x] = (guint8) CLAMP ((gint) val, 0, 255);
        }
    }
}

static void
test_sigfm_extract_and_serialize (void)
{
  guint8 pix[TEST_W * TEST_H];
  SigfmImgInfo *info;
  SigfmImgInfo *copy;
  SigfmImgInfo *deserialized;
  uint8_t *blob = NULL;
  size_t blob_len = 0;
  uint8_t bad_magic[16] = { 'B', 'A', 'D', '!', 0, 0, 0, 0 };

  make_synthetic_pattern (pix, TEST_W, TEST_H, 0, 0, 1.0, 0.0);

  info = sigfm_extract (pix, TEST_W, TEST_H);
  g_assert_nonnull (info);
  g_assert_cmpint (sigfm_keypoints_count (info), >=, (gint) SIGFM_MIN_KEYPOINTS);

  copy = sigfm_copy_info (info);
  g_assert_nonnull (copy);
  g_assert_true (sigfm_info_equal (info, copy));

  blob = sigfm_serialize_info (info, &blob_len);
  g_assert_nonnull (blob);
  g_assert_cmpuint (blob_len, >, 8);

  deserialized = sigfm_deserialize_info (blob, blob_len);
  g_assert_nonnull (deserialized);
  g_assert_true (sigfm_info_equal (info, deserialized));

  /* Malformed blobs must be rejected safely */
  g_assert_null (sigfm_deserialize_info (NULL, 0));
  g_assert_null (sigfm_deserialize_info (blob, blob_len - 1));
  g_assert_null (sigfm_deserialize_info (bad_magic, sizeof (bad_magic)));

  sigfm_free_bytes (blob);
  sigfm_free_info (deserialized);
  sigfm_free_info (copy);
  sigfm_free_info (info);
}

static void
test_sigfm_match_genuine_vs_impostor (void)
{
  guint8 pix_a[TEST_W * TEST_H];
  guint8 pix_a_shifted[TEST_W * TEST_H];
  guint8 pix_b[TEST_W * TEST_H];
  SigfmImgInfo *info_a;
  SigfmImgInfo *info_a_shifted;
  SigfmImgInfo *info_b;
  gint genuine_score;
  gint impostor_score;

  make_synthetic_pattern (pix_a, TEST_W, TEST_H, 0, 0, 1.0, 0.0);
  make_synthetic_pattern (pix_a_shifted, TEST_W, TEST_H, 6, -4, 1.0, 0.0);
  make_synthetic_pattern (pix_b, TEST_W, TEST_H, 0, 0, 1.45, 2.3);

  info_a = sigfm_extract (pix_a, TEST_W, TEST_H);
  info_a_shifted = sigfm_extract (pix_a_shifted, TEST_W, TEST_H);
  info_b = sigfm_extract (pix_b, TEST_W, TEST_H);

  g_assert_nonnull (info_a);
  g_assert_nonnull (info_a_shifted);
  g_assert_nonnull (info_b);

  genuine_score = sigfm_match_score (info_a, info_a_shifted);
  impostor_score = sigfm_match_score (info_a, info_b);

  g_test_message ("SIGFM unit test scores: genuine=%d impostor=%d",
                  genuine_score, impostor_score);
  g_assert_cmpint (genuine_score, >=, 12);
  g_assert_cmpint (impostor_score, <, 12);

  sigfm_free_info (info_a);
  sigfm_free_info (info_a_shifted);
  sigfm_free_info (info_b);
}

static void
on_sigfm_detected (GObject *source, GAsyncResult *res, gpointer user_data)
{
  GMainLoop *loop = user_data;
  g_autoptr(GError) error = NULL;
  gboolean ok = fpi_image_detect_sigfm_finish (FP_IMAGE (source), res, &error);

  g_assert_no_error (error);
  g_assert_true (ok);
  g_main_loop_quit (loop);
}

static void
test_sigfm_fp_print_roundtrip (void)
{
  g_autoptr(FpImage) img_enroll = fp_image_new (TEST_W, TEST_H);
  g_autoptr(FpImage) img_probe = fp_image_new (TEST_W, TEST_H);
  g_autoptr(GMainLoop) loop = g_main_loop_new (NULL, FALSE);
  g_autoptr(FpPrint) tmpl = NULL;
  g_autoptr(FpPrint) probe = NULL;
  g_autoptr(FpPrint) restored = NULL;
  g_autoptr(GError) error = NULL;
  g_autofree guchar *data = NULL;
  gsize data_len = 0;

  make_synthetic_pattern (img_enroll->data, TEST_W, TEST_H, 0, 0, 1.0, 0.0);
  make_synthetic_pattern (img_probe->data, TEST_W, TEST_H, 5, 3, 1.0, 0.0);

  fpi_image_detect_sigfm (img_enroll, NULL, on_sigfm_detected, loop);
  g_main_loop_run (loop);

  fpi_image_detect_sigfm (img_probe, NULL, on_sigfm_detected, loop);
  g_main_loop_run (loop);

  tmpl = g_object_new (FP_TYPE_PRINT,
                       "driver", "egis0575",
                       "device-id", "0",
                       NULL);
  g_object_ref_sink (tmpl);
  fpi_print_set_type (tmpl, FPI_PRINT_SIGFM);
  g_assert_true (fpi_print_add_from_image (tmpl, img_enroll, &error));
  g_assert_no_error (error);

  g_assert_true (fp_print_serialize (tmpl, &data, &data_len, &error));
  g_assert_no_error (error);
  g_assert_nonnull (data);

  restored = fp_print_deserialize (data, data_len, &error);
  g_assert_no_error (error);
  g_assert_nonnull (restored);
  g_assert_true (fp_print_equal (tmpl, restored));

  probe = g_object_new (FP_TYPE_PRINT,
                        "driver", "egis0575",
                        "device-id", "0",
                        NULL);
  g_object_ref_sink (probe);
  fpi_print_set_type (probe, FPI_PRINT_SIGFM);
  g_assert_true (fpi_print_add_from_image (probe, img_probe, &error));
  g_assert_no_error (error);

  g_assert_cmpint (fpi_print_sigfm_match (restored, probe, 12, &error),
                   ==, FPI_MATCH_SUCCESS);
  g_assert_no_error (error);
}

int
main (int argc, char *argv[])
{
  g_test_init (&argc, &argv, NULL);

  g_test_add_func ("/sigfm/extract-and-serialize", test_sigfm_extract_and_serialize);
  g_test_add_func ("/sigfm/match-genuine-vs-impostor", test_sigfm_match_genuine_vs_impostor);
  g_test_add_func ("/sigfm/fp-print-roundtrip", test_sigfm_fp_print_roundtrip);

  return g_test_run ();
}
