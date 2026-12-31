/*
 * Egis Technology Inc. (aka. LighTuning) EH575 (0575) driver for libfprint
 * Copyright (C) 2026 OverLoardPro <reynardruslan@gmail.com>
 *
 * Clean-room implementation from docs/PROTOCOL.md (1c7a:0575 wire protocol).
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

#define FP_COMPONENT "egis0575"

#include "egis0575.h"

#include <string.h>

struct _FpDeviceEgis0575
{
  FpImageDevice       parent;

  FpiImageDeviceState img_state;
  gboolean            deactivating;
  FpiSsm             *poll_ssm;

  /* Active command sequence state */
  const Egis0575Cmd  *cur_cmds;
  gsize               cur_cmd_count;
  gsize               cur_cmd_idx;
  guint8              last_reg_val;
  guint               reset_polls;

  /* Frame accumulation buffer (5120 + 236 = 5356 bytes) */
  guint8              frame_buf[EGIS0575_IMG_SIZE];
  gsize               frame_received;
  guint               frame_chunks;

  /* In-memory per-session empty-sensor background calibration */
  guint8              bg_frame[EGIS0575_IMG_SIZE];
  guint32             bg_accum[EGIS0575_IMG_SIZE];
  guint               bg_empty_streak;
  guint               bg_avg_count;
  gboolean            has_bg;

  /* Touch-settle best-frame selection */
  guint8              best_frame[EGIS0575_IMG_SIZE];
  guint               best_active_tiles;
  gint                best_diff_var;
  gint                best_contrast;
  guint               settle_frames;
  gboolean            settling;

  /* Finger-off debounce counter */
  guint               clear_count;
};

G_DEFINE_TYPE (FpDeviceEgis0575, fpi_device_egis0575, FP_TYPE_IMAGE_DEVICE)

/* --------------------------------------------------------------------------
 * Command tables (see docs/PROTOCOL.md Sections 4 and 5)
 * -------------------------------------------------------------------------- */

#define CMD_ENTRY(arr, rlen, dms) \
  { .data = (arr), .len = sizeof (arr), .resp_len = (rlen), .delay_ms = (dms) }

/* Stage A: Pre-reset wake / patch */
static const guint8 cmd_r00_06[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x06 };
static const guint8 cmd_r01_06[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x01, 0x06 };
static const guint8 cmd_r40_06[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x40, 0x06 };
static const guint8 cmd_w0a_f4[]    = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0a, 0xf4 };
static const guint8 cmd_w0c_44[]    = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0c, 0x44 };
static const guint8 cmd_w40_00[]    = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x40, 0x00 };
static const guint8 cmd_r40_00[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x40, 0x00 };
static const guint8 cmd_ext_71_02[] = { 0x45, 0x47, 0x49, 0x53, 0x71, 0x02, 0x02, 0x01, 0x0c };
static const guint8 cmd_w0c_22[]    = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0c, 0x22 };
static const guint8 cmd_w0b_03[]    = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0b, 0x03 };
static const guint8 cmd_w0a_fc[]    = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0a, 0xfc };
static const guint8 cmd_r00_fc[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0xfc };
static const guint8 cmd_r01_fc[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x01, 0xfc };
static const guint8 cmd_r41_fc[]    = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x41, 0xfc };

static const Egis0575Cmd init_stage_a[] = {
  CMD_ENTRY (cmd_r00_06,    7, 0),
  CMD_ENTRY (cmd_r01_06,    7, 0),
  CMD_ENTRY (cmd_r40_06,    7, 0),
  CMD_ENTRY (cmd_w0a_f4,    7, 0),
  CMD_ENTRY (cmd_w0c_44,    7, 0),
  CMD_ENTRY (cmd_w40_00,    7, 0),
  CMD_ENTRY (cmd_r40_00,    7, 0),
  CMD_ENTRY (cmd_ext_71_02, 9, 0),
  CMD_ENTRY (cmd_w0c_22,    7, 0),
  CMD_ENTRY (cmd_w0b_03,    7, 0),
  CMD_ENTRY (cmd_w0a_fc,    7, 0),
  CMD_ENTRY (cmd_r00_fc,    7, 0),
  CMD_ENTRY (cmd_r01_fc,    7, 0),
  CMD_ENTRY (cmd_r41_fc,    7, 0),
};

/* Stage B: Soft reset & readiness poll */
static const guint8 cmd_soft_reset[] = { 0x45, 0x47, 0x49, 0x53, 0x97, 0x00, 0x00 };
static const guint8 cmd_r00_00[]     = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x00 };
static const guint8 cmd_r01_00[]     = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x01, 0x00 };

static const Egis0575Cmd cmd_reset_entry = CMD_ENTRY (cmd_soft_reset, 7, EGIS0575_RESET_DELAY_MS);
static const Egis0575Cmd cmd_poll00_entry = CMD_ENTRY (cmd_r00_00, 7, 0);
static const Egis0575Cmd cmd_read01_entry = CMD_ENTRY (cmd_r01_00, 7, EGIS0575_RESET_DELAY_MS);

/* Stage C: Core analog/clock configuration */
static const guint8 cmd_w0a_fd[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x0a, 0xfd };
static const guint8 cmd_w35_02[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x35, 0x02 };
static const guint8 cmd_w80_00[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x80, 0x00 };
static const guint8 cmd_r80_00[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x80, 0x00 };
static const guint8 cmd_bw_01[]   = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x01, 0x02, 0x0f, 0x03 };
static const guint8 cmd_w09_83[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x09, 0x83 };
static const guint8 cmd_bw_26[]   = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x26, 0x06, 0x06, 0x60, 0x06, 0x05, 0x2f, 0x06 };
static const guint8 cmd_w50_03[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x50, 0x03 };
static const guint8 cmd_r50_03[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x50, 0x03 };

static const Egis0575Cmd init_stage_c[] = {
  CMD_ENTRY (cmd_w0a_fd,  7, 2),
  CMD_ENTRY (cmd_w35_02,  7, 2),
  CMD_ENTRY (cmd_w80_00,  7, 2),
  CMD_ENTRY (cmd_r80_00,  7, 2),
  CMD_ENTRY (cmd_w0a_fc,  7, 2),
  CMD_ENTRY (cmd_bw_01,   9, 2),
  CMD_ENTRY (cmd_w0c_22,  7, 2),
  CMD_ENTRY (cmd_w09_83,  7, 2),
  CMD_ENTRY (cmd_bw_26,  13, 2),
  CMD_ENTRY (cmd_w0a_f4,  7, 2),
  CMD_ENTRY (cmd_w0c_44,  7, 2),
  CMD_ENTRY (cmd_w50_03,  7, 2),
  CMD_ENTRY (cmd_r50_03,  7, 2),
};

/* Stage D: Capture window (103x52: reg 0x21=0x66, reg 0x24=0x33) & gain */
static const guint8 cmd_r40_ec[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x40, 0xec };
static const guint8 cmd_r40_fc[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x40, 0xfc };
static const guint8 cmd_bw_09[]   = {
  0x45, 0x47, 0x49, 0x53, 0x63, 0x09, 0x0b,
  0x83, 0x24, 0x00, 0x44, 0x0f, 0x08, 0x20, 0x20, 0x01, 0x05, 0x12
};
static const guint8 cmd_w23_00[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x23, 0x00 };
static const guint8 cmd_w24_33[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x24, 0x33 };
static const guint8 cmd_w20_00[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x20, 0x00 };
static const guint8 cmd_w21_66[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x21, 0x66 };
static const guint8 cmd_r00_66[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x66 };
static const guint8 cmd_r01_66[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x01, 0x66 };

static const Egis0575Cmd init_stage_d[] = {
  CMD_ENTRY (cmd_r40_ec,  7, 0),
  CMD_ENTRY (cmd_w0c_22,  7, 0),
  CMD_ENTRY (cmd_w0b_03,  7, 0),
  CMD_ENTRY (cmd_w0a_fc,  7, 0),
  CMD_ENTRY (cmd_r40_fc,  7, 0),
  CMD_ENTRY (cmd_bw_09,  18, 0),
  CMD_ENTRY (cmd_bw_26,  13, 0),
  CMD_ENTRY (cmd_w23_00,  7, 0),
  CMD_ENTRY (cmd_w24_33,  7, 0),
  CMD_ENTRY (cmd_w20_00,  7, 0),
  CMD_ENTRY (cmd_w21_66,  7, 0),
  CMD_ENTRY (cmd_r00_66,  7, 0),
  CMD_ENTRY (cmd_r01_66,  7, 0),
};

/* Per-frame re-arm & arm-capture sequence */
static const guint8 cmd_w2d_20[]  = { 0x45, 0x47, 0x49, 0x53, 0x61, 0x2d, 0x20 };
static const guint8 cmd_r00_20[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x20 };
static const guint8 cmd_r01_20[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x01, 0x20 };
static const guint8 cmd_bw_2c57[] = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x2c, 0x02, 0x00, 0x57 };
static const guint8 cmd_r2d_02[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x2d, 0x02 };
static const guint8 cmd_br_67[]   = { 0x45, 0x47, 0x49, 0x53, 0x62, 0x67, 0x03 };
static const guint8 cmd_bw_2c13[] = { 0x45, 0x47, 0x49, 0x53, 0x63, 0x2c, 0x02, 0x00, 0x13 };
static const guint8 cmd_r00_02[]  = { 0x45, 0x47, 0x49, 0x53, 0x60, 0x00, 0x02 };

static const Egis0575Cmd rearm_cmds[] = {
  CMD_ENTRY (cmd_w2d_20,   7, 0),
  CMD_ENTRY (cmd_r00_20,   7, 0),
  CMD_ENTRY (cmd_r01_20,   7, 0),
  CMD_ENTRY (cmd_bw_2c57,  9, 0),
  CMD_ENTRY (cmd_r2d_02,   7, 0),
  CMD_ENTRY (cmd_br_67,   10, 0),
  CMD_ENTRY (cmd_bw_2c13,  9, 0),
  CMD_ENTRY (cmd_r00_02,   7, 0),
};

/* Trigger 0x14ec-byte (5356 B) raw image capture */
static const guint8 cmd_capture_frame[] = { 0x45, 0x47, 0x49, 0x53, 0x64, 0x14, 0xec };

/* --------------------------------------------------------------------------
 * Control command exchange sub-SSM (runs a sequence of Egis0575Cmd entries)
 * -------------------------------------------------------------------------- */

enum cmd_seq_states {
  CMD_SEQ_SEND,
  CMD_SEQ_RECV,
  CMD_SEQ_NEXT,
  CMD_SEQ_NUM_STATES,
};

static void
cmd_recv_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  const Egis0575Cmd *cmd = &self->cur_cmds[self->cur_cmd_idx];

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (transfer->actual_length < (gssize) cmd->resp_len ||
      transfer->actual_length < EGIS0575_RESP_MIN_LEN)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Short control response: got %" G_GSSIZE_FORMAT ", expected %" G_GSIZE_FORMAT,
                                                     transfer->actual_length, cmd->resp_len));
      return;
    }

  if (memcmp (transfer->buffer, "SIGE", 4) != 0)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Invalid response magic: %02x %02x %02x %02x",
                                                     transfer->buffer[0], transfer->buffer[1],
                                                     transfer->buffer[2], transfer->buffer[3]));
      return;
    }

  if (transfer->buffer[6] != EGIS0575_RESP_STATUS_OK)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Command 0x%02x failed with status 0x%02x",
                                                     cmd->data[4], transfer->buffer[6]));
      return;
    }

  self->last_reg_val = transfer->buffer[5];
  fpi_ssm_next_state (transfer->ssm);
}

static void
cmd_seq_run_state (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  const Egis0575Cmd *cmd = &self->cur_cmds[self->cur_cmd_idx];
  FpiUsbTransfer *transfer;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case CMD_SEQ_SEND:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk_full (transfer,
                                       EGIS0575_EP_OUT,
                                       (guint8 *) cmd->data,
                                       cmd->len,
                                       NULL);
      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;
      fpi_usb_transfer_submit (transfer,
                               EGIS0575_TIMEOUT_MS,
                               fpi_device_get_cancellable (dev),
                               fpi_ssm_usb_transfer_cb,
                               NULL);
      break;

    case CMD_SEQ_RECV:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk (transfer, EGIS0575_EP_IN, EGIS0575_RESP_MAX_LEN);
      transfer->ssm = ssm;
      fpi_usb_transfer_submit (transfer,
                               EGIS0575_TIMEOUT_MS,
                               fpi_device_get_cancellable (dev),
                               cmd_recv_cb,
                               NULL);
      break;

    case CMD_SEQ_NEXT:
      self->cur_cmd_idx++;
      if (self->cur_cmd_idx < self->cur_cmd_count)
        {
          if (cmd->delay_ms > 0)
            fpi_ssm_jump_to_state_delayed (ssm, CMD_SEQ_SEND, cmd->delay_ms);
          else
            fpi_ssm_jump_to_state (ssm, CMD_SEQ_SEND);
        }
      else
        {
          if (cmd->delay_ms > 0)
            fpi_ssm_mark_completed_delayed (ssm, cmd->delay_ms);
          else
            fpi_ssm_mark_completed (ssm);
        }
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
run_cmd_sequence (FpiSsm            *parent_ssm,
                  FpDevice          *dev,
                  const Egis0575Cmd *cmds,
                  gsize              count)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  FpiSsm *subsm;

  self->cur_cmds = cmds;
  self->cur_cmd_count = count;
  self->cur_cmd_idx = 0;

  subsm = fpi_ssm_new (dev, cmd_seq_run_state, CMD_SEQ_NUM_STATES);
  fpi_ssm_start_subsm (parent_ssm, subsm);
}

/* --------------------------------------------------------------------------
 * Polling & frame capture SSM
 * -------------------------------------------------------------------------- */

enum poll_states {
  POLL_CHECK_STATE,
  POLL_REARM,
  POLL_TRIGGER_CAPTURE,
  POLL_READ_FRAME,
  POLL_PROCESS_FRAME,
  POLL_NUM_STATES,
};

static void submit_frame_read (FpiSsm *ssm, FpDevice *dev);

static void
frame_read_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  gsize remaining;
  gsize to_copy;

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  remaining = EGIS0575_IMG_SIZE - self->frame_received;
  to_copy = MIN ((gsize) transfer->actual_length, remaining);
  if (to_copy > 0)
    {
      memcpy (self->frame_buf + self->frame_received, transfer->buffer, to_copy);
      self->frame_received += to_copy;
    }
  self->frame_chunks++;

  if (self->frame_received >= EGIS0575_IMG_SIZE)
    {
      fpi_ssm_next_state (transfer->ssm);
      return;
    }

  /* Handle split transfers (e.g. 5120 + 236 bytes on USBPcap/umockdev) */
  if (transfer->actual_length > 0 && self->frame_chunks < EGIS0575_MAX_FRAME_CHUNKS)
    {
      submit_frame_read (transfer->ssm, dev);
      return;
    }

  fpi_ssm_mark_failed (transfer->ssm,
                       fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                 "Incomplete frame: got %" G_GSIZE_FORMAT " of %d bytes",
                                                 self->frame_received, EGIS0575_IMG_SIZE));
}

static void
upscale_bilinear (const guint8 *src,
                  guint         src_w,
                  guint         src_h,
                  guint8       *dst,
                  guint         scale)
{
  const guint dst_w = src_w * scale;
  const guint dst_h = src_h * scale;
  const gint denom = (gint) (2 * scale);
  const guint32 denom2 = (guint32) denom * (guint32) denom;
  const gint max_num_x = (gint) (src_w - 1) * denom;
  const gint max_num_y = (gint) (src_h - 1) * denom;
  guint dy, dx;

  for (dy = 0; dy < dst_h; dy++)
    {
      gint num_y = 2 * (gint) dy + 1 - (gint) scale;
      guint y0, y1;
      gint wy;

      if (num_y <= 0)
        {
          y0 = 0;
          y1 = 0;
          wy = 0;
        }
      else if (num_y >= max_num_y)
        {
          y0 = src_h - 1;
          y1 = y0;
          wy = 0;
        }
      else
        {
          y0 = (guint) (num_y / denom);
          y1 = y0 + 1;
          wy = num_y % denom;
        }

      for (dx = 0; dx < dst_w; dx++)
        {
          gint num_x = 2 * (gint) dx + 1 - (gint) scale;
          guint x0, x1;
          gint wx;
          guint32 w00, w01, w10, w11;
          guint32 sum;

          if (num_x <= 0)
            {
              x0 = 0;
              x1 = 0;
              wx = 0;
            }
          else if (num_x >= max_num_x)
            {
              x0 = src_w - 1;
              x1 = x0;
              wx = 0;
            }
          else
            {
              x0 = (guint) (num_x / denom);
              x1 = x0 + 1;
              wx = num_x % denom;
            }

          w00 = (guint32) (denom - wx) * (guint32) (denom - wy);
          w01 = (guint32) wx * (guint32) (denom - wy);
          w10 = (guint32) (denom - wx) * (guint32) wy;
          w11 = (guint32) wx * (guint32) wy;

          sum = w00 * src[y0 * src_w + x0] +
                w01 * src[y0 * src_w + x1] +
                w10 * src[y1 * src_w + x0] +
                w11 * src[y1 * src_w + x1] +
                (denom2 / 2);

          dst[dy * dst_w + dx] = (guint8) (sum / denom2);
        }
    }
}

static void
filter_bad_pixels (const gint16 *src,
                   gint16       *dst,
                   guint         w,
                   guint         h)
{
  guint y, x;

  for (y = 0; y < h; y++)
    {
      for (x = 0; x < w; x++)
        {
          gint16 win[9];
          gint k = 0;
          gint dy, dx;
          gint16 center = src[y * w + x];
          gint16 med;

          for (dy = -1; dy <= 1; dy++)
            {
              guint ny = (guint) CLAMP ((gint) y + dy, 0, (gint) h - 1);
              for (dx = -1; dx <= 1; dx++)
                {
                  guint nx = (guint) CLAMP ((gint) x + dx, 0, (gint) w - 1);
                  gint16 v = src[ny * w + nx];
                  gint j = k;

                  while (j > 0 && win[j - 1] > v)
                    {
                      win[j] = win[j - 1];
                      j--;
                    }
                  win[j] = v;
                  k++;
                }
            }

          med = win[4];
          if (ABS (center - med) > EGIS0575_BAD_PIXEL_THRESH)
            dst[y * w + x] = med;
          else
            dst[y * w + x] = center;
        }
    }
}

static void
normalize_percentile (const gint16 *src,
                      guint8       *dst,
                      gsize         len,
                      gint         *out_lo,
                      gint         *out_hi)
{
  guint hist[512] = { 0 };
  const guint clip_count = (guint) (len / 100);
  guint acc;
  gint lo = -255;
  gint hi = 255;
  gint idx;
  gsize i;

  for (i = 0; i < len; i++)
    {
      gint v = CLAMP ((gint) src[i], -255, 255);
      hist[v + 255]++;
    }

  acc = 0;
  for (idx = 0; idx <= 510; idx++)
    {
      acc += hist[idx];
      if (acc > clip_count)
        {
          lo = idx - 255;
          break;
        }
    }

  acc = 0;
  for (idx = 510; idx >= 0; idx--)
    {
      acc += hist[idx];
      if (acc > clip_count)
        {
          hi = idx - 255;
          break;
        }
    }

  if (out_lo)
    *out_lo = lo;
  if (out_hi)
    *out_hi = hi;

  if (hi <= lo)
    {
      memset (dst, 0, len);
      return;
    }

  for (i = 0; i < len; i++)
    {
      gint v = CLAMP ((gint) src[i], lo, hi);
      dst[i] = (guint8) (((guint) (v - lo) * 255U) / (guint) (hi - lo));
    }
}

typedef struct
{
  gint  diff_var;
  guint active_tiles;
  gint  contrast;
} Egis0575FrameMetrics;

static gboolean
is_verify_action (FpDevice *dev)
{
  FpiDeviceAction action = fpi_device_get_current_action (dev);

  return action == FPI_DEVICE_ACTION_VERIFY ||
         action == FPI_DEVICE_ACTION_IDENTIFY;
}

static void
analyze_finger_frame (FpDeviceEgis0575     *self,
                      const guint8         *raw_frame,
                      gint64                tile_var_min,
                      Egis0575FrameMetrics *out)
{
  gint16 diff_buf[EGIS0575_IMG_SIZE];
  gint16 clean_buf[EGIS0575_IMG_SIZE];
  guint8 norm_dummy[EGIS0575_IMG_SIZE];
  gint lo = 0;
  gint hi = 0;
  gint64 total_sum = 0;
  gint64 total_sq = 0;
  guint active = 0;
  guint tr, tc;
  gsize i;

  for (i = 0; i < EGIS0575_IMG_SIZE; i++)
    diff_buf[i] = (gint16) raw_frame[i] - (gint16) self->bg_frame[i];

  filter_bad_pixels (diff_buf, clean_buf, EGIS0575_IMG_WIDTH, EGIS0575_IMG_HEIGHT);
  normalize_percentile (clean_buf, norm_dummy, EGIS0575_IMG_SIZE, &lo, &hi);

  for (i = 0; i < EGIS0575_IMG_SIZE; i++)
    {
      gint64 v = clean_buf[i];
      total_sum += v;
      total_sq += v * v;
    }

  out->diff_var = (gint) ((total_sq - (total_sum * total_sum) / (gint64) EGIS0575_IMG_SIZE) /
                          (gint64) EGIS0575_IMG_SIZE);
  out->contrast = hi - lo;

  for (tr = 0; tr < EGIS0575_TILE_ROWS; tr++)
    {
      guint y0 = (tr * EGIS0575_IMG_HEIGHT) / EGIS0575_TILE_ROWS;
      guint y1 = ((tr + 1) * EGIS0575_IMG_HEIGHT) / EGIS0575_TILE_ROWS;

      for (tc = 0; tc < EGIS0575_TILE_COLS; tc++)
        {
          guint x0 = (tc * EGIS0575_IMG_WIDTH) / EGIS0575_TILE_COLS;
          guint x1 = ((tc + 1) * EGIS0575_IMG_WIDTH) / EGIS0575_TILE_COLS;
          gint64 t_sum = 0;
          gint64 t_sq = 0;
          gint64 t_n = 0;
          gint64 t_var;
          guint y, x;

          for (y = y0; y < y1; y++)
            {
              /* Exclude the center quadrant mux seam so a transient readout
               * crosshair cannot inflate variance in otherwise empty tiles. */
              if (y >= (EGIS0575_IMG_HEIGHT / 2 - 2) &&
                  y <= (EGIS0575_IMG_HEIGHT / 2 + 1))
                continue;

              for (x = x0; x < x1; x++)
                {
                  gint64 v;

                  if (x >= (EGIS0575_IMG_WIDTH / 2 - 2) &&
                      x <= (EGIS0575_IMG_WIDTH / 2 + 2))
                    continue;

                  v = clean_buf[y * EGIS0575_IMG_WIDTH + x];
                  t_sum += v;
                  t_sq += v * v;
                  t_n++;
                }
            }

          if (t_n > 0)
            {
              t_var = (t_sq - (t_sum * t_sum) / t_n) / t_n;
              if (t_var >= tile_var_min)
                active++;
            }
        }
    }

  out->active_tiles = active;
}

static gint64
frame_quality_score (const Egis0575FrameMetrics *m)
{
  return (gint64) m->active_tiles * 100000 + (gint64) m->diff_var;
}

static void
update_bg_frame (FpDeviceEgis0575 *self,
                 const guint8     *raw_frame,
                 gint              raw_var)
{
  gsize i;

  self->bg_empty_streak++;
  if (self->bg_empty_streak < EGIS0575_BG_MIN_EMPTY_FRAMES)
    {
      fp_dbg ("Empty frame %u/%u (raw_var=%d), waiting for stable background",
              self->bg_empty_streak, EGIS0575_BG_MIN_EMPTY_FRAMES, raw_var);
      return;
    }

  if (self->bg_avg_count < EGIS0575_BG_MAX_AVG_FRAMES)
    {
      self->bg_avg_count++;
      for (i = 0; i < EGIS0575_IMG_SIZE; i++)
        {
          self->bg_accum[i] += raw_frame[i];
          self->bg_frame[i] = (guint8) ((self->bg_accum[i] + self->bg_avg_count / 2) /
                                        self->bg_avg_count);
        }
      if (!self->has_bg)
        {
          self->has_bg = TRUE;
          fp_dbg ("Calibrated empty-sensor background (raw_var=%d)", raw_var);
        }
      else
        {
          fp_dbg ("Refined background average (%u/%u frames, raw_var=%d)",
                  self->bg_avg_count, EGIS0575_BG_MAX_AVG_FRAMES, raw_var);
        }
    }
}

static FpImage *
build_finger_image (FpDeviceEgis0575 *self,
                    const guint8     *raw_frame,
                    guint             active_tiles,
                    gint              diff_var)
{
  gint16 diff_buf[EGIS0575_IMG_SIZE];
  gint16 clean_buf[EGIS0575_IMG_SIZE];
  guint8 norm_buf[EGIS0575_IMG_SIZE];
  FpImage *scaled_img;
  gint lo = 0;
  gint hi = 0;
  gsize i;

  g_assert (self->has_bg);

  for (i = 0; i < EGIS0575_IMG_SIZE; i++)
    diff_buf[i] = (gint16) raw_frame[i] - (gint16) self->bg_frame[i];

  filter_bad_pixels (diff_buf, clean_buf, EGIS0575_IMG_WIDTH, EGIS0575_IMG_HEIGHT);
  normalize_percentile (clean_buf, norm_buf, EGIS0575_IMG_SIZE, &lo, &hi);

  fp_dbg ("Captured finger frame: bg=yes tiles=%u/%u p1=%d p99=%d diff_var=%d, upscaling %dx (inverted)",
          active_tiles, EGIS0575_TILE_COLS * EGIS0575_TILE_ROWS,
          lo, hi, diff_var, EGIS0575_RESIZE);

  scaled_img = fp_image_new (EGIS0575_IMG_WIDTH * EGIS0575_RESIZE,
                             EGIS0575_IMG_HEIGHT * EGIS0575_RESIZE);
  /* Capacitive ridges read bright on dark empty background; NBIS/SIGFM expects dark ridges. */
  scaled_img->flags = FPI_IMAGE_COLORS_INVERTED;
  upscale_bilinear (norm_buf,
                    EGIS0575_IMG_WIDTH, EGIS0575_IMG_HEIGHT,
                    scaled_img->data,
                    EGIS0575_RESIZE);
  return scaled_img;
}

static void
submit_frame_read (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  FpiUsbTransfer *transfer = fpi_usb_transfer_new (dev);
  gsize remaining = EGIS0575_IMG_SIZE - self->frame_received;

  fpi_usb_transfer_fill_bulk (transfer, EGIS0575_EP_IN, remaining);
  transfer->ssm = ssm;
  transfer->short_is_error = FALSE;

  fpi_usb_transfer_submit (transfer,
                           EGIS0575_TIMEOUT_MS,
                           fpi_device_get_cancellable (dev),
                           frame_read_cb,
                           NULL);
}

static void
poll_run_state (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);
  FpiUsbTransfer *transfer;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case POLL_CHECK_STATE:
      if (self->deactivating)
        {
          fpi_ssm_mark_completed (ssm);
          return;
        }

      if (self->img_state == FPI_IMAGE_DEVICE_STATE_IDLE)
        {
          fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, 20);
          return;
        }

      fpi_ssm_next_state (ssm);
      break;

    case POLL_REARM:
      run_cmd_sequence (ssm, dev, rearm_cmds, G_N_ELEMENTS (rearm_cmds));
      break;

    case POLL_TRIGGER_CAPTURE:
      transfer = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk_full (transfer,
                                       EGIS0575_EP_OUT,
                                       (guint8 *) cmd_capture_frame,
                                       sizeof (cmd_capture_frame),
                                       NULL);
      transfer->ssm = ssm;
      transfer->short_is_error = TRUE;
      fpi_usb_transfer_submit (transfer,
                               EGIS0575_TIMEOUT_MS,
                               fpi_device_get_cancellable (dev),
                               fpi_ssm_usb_transfer_cb,
                               NULL);
      break;

    case POLL_READ_FRAME:
      self->frame_received = 0;
      self->frame_chunks = 0;
      submit_frame_read (ssm, dev);
      break;

    case POLL_PROCESS_FRAME:
      {
        gint raw_var;
        Egis0575FrameMetrics m = { 0 };
        gboolean verify_mode = is_verify_action (dev);
        gint64 tile_var_min = verify_mode ? EGIS0575_VERIFY_TILE_VAR_MIN : EGIS0575_TILE_VAR_MIN;
        gint touch_diff_var = verify_mode ? EGIS0575_VERIFY_TOUCH_DIFF_VAR : EGIS0575_TOUCH_DIFF_VAR;
        gint release_diff_var = verify_mode ? EGIS0575_VERIFY_RELEASE_DIFF_VAR : EGIS0575_RELEASE_DIFF_VAR;
        guint min_active_tiles = verify_mode ? EGIS0575_VERIFY_MIN_ACTIVE_TILES : EGIS0575_MIN_ACTIVE_TILES;
        gint min_contrast = verify_mode ? EGIS0575_VERIFY_MIN_CONTRAST : EGIS0575_MIN_CONTRAST;
        gboolean finger_present;

        if (self->deactivating)
          {
            fpi_ssm_mark_completed (ssm);
            return;
          }

        raw_var = fpi_std_sq_dev (self->frame_buf, EGIS0575_IMG_SIZE);

        /* Mandatory empty-sensor background calibration before accepting any touch.
         * Capturing without background subtraction leaves the sensor's fixed-pattern
         * silicon texture in the image, causing false matches across different fingers. */
        if (!self->has_bg)
          {
            if (raw_var < EGIS0575_BG_MAX_VAR)
              {
                update_bg_frame (self, self->frame_buf, raw_var);
              }
            else
              {
                self->bg_empty_streak = 0;
                fp_dbg ("Waiting for empty sensor to calibrate background (raw_var=%d >= %d)",
                        raw_var, EGIS0575_BG_MAX_VAR);
              }

            fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, EGIS0575_POLL_DELAY_MS);
            return;
          }

        analyze_finger_frame (self, self->frame_buf, tile_var_min, &m);
        finger_present = (m.active_tiles >= 2 && m.diff_var >= touch_diff_var);
        fp_dbg ("Frame raw_var=%d diff_var=%d tiles=%u/%u contrast=%d state=%d mode=%s",
                raw_var, m.diff_var, m.active_tiles,
                EGIS0575_TILE_COLS * EGIS0575_TILE_ROWS, m.contrast, self->img_state,
                verify_mode ? "verify" : "enroll");

        if (self->img_state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
          {
            if (finger_present)
              {
                memcpy (self->best_frame, self->frame_buf, EGIS0575_IMG_SIZE);
                self->best_active_tiles = m.active_tiles;
                self->best_diff_var = m.diff_var;
                self->best_contrast = m.contrast;
                self->settle_frames = 0;
                self->settling = TRUE;
                self->clear_count = 0;

                fpi_image_device_report_finger_status (img_dev, TRUE);

                if (self->deactivating)
                  {
                    fpi_ssm_mark_completed (ssm);
                    return;
                  }

                fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, EGIS0575_SETTLE_DELAY_MS);
              }
            else
              {
                if (raw_var < EGIS0575_BG_MAX_VAR && m.active_tiles == 0)
                  update_bg_frame (self, self->frame_buf, raw_var);

                fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, EGIS0575_POLL_DELAY_MS);
              }
          }
        else if (self->img_state == FPI_IMAGE_DEVICE_STATE_CAPTURE)
          {
            if (self->settling)
              {
                Egis0575FrameMetrics best_m = {
                  .diff_var = self->best_diff_var,
                  .active_tiles = self->best_active_tiles,
                  .contrast = self->best_contrast,
                };
                gboolean done_settling = FALSE;

                self->settle_frames++;

                if (frame_quality_score (&m) > frame_quality_score (&best_m))
                  {
                    memcpy (self->best_frame, self->frame_buf, EGIS0575_IMG_SIZE);
                    self->best_active_tiles = m.active_tiles;
                    self->best_diff_var = m.diff_var;
                    self->best_contrast = m.contrast;
                  }

                if (m.active_tiles == 0)
                  done_settling = TRUE;
                else if (self->best_active_tiles == (EGIS0575_TILE_COLS * EGIS0575_TILE_ROWS) &&
                         self->settle_frames >= 2 &&
                         m.diff_var <= self->best_diff_var)
                  done_settling = TRUE;
                else if (self->settle_frames >= EGIS0575_SETTLE_MAX_FRAMES)
                  done_settling = TRUE;

                if (!done_settling)
                  {
                    fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, EGIS0575_SETTLE_DELAY_MS);
                    return;
                  }

                self->settling = FALSE;

                if (self->best_active_tiles < min_active_tiles ||
                    self->best_contrast < min_contrast)
                  {
                    fp_dbg ("Rejecting partial/low-contrast scan (mode=%s): tiles=%u/%u (min %u) contrast=%d (min %d)",
                            verify_mode ? "verify" : "enroll",
                            self->best_active_tiles,
                            EGIS0575_TILE_COLS * EGIS0575_TILE_ROWS,
                            min_active_tiles,
                            self->best_contrast,
                            min_contrast);
                    fpi_image_device_retry_scan (img_dev, FP_DEVICE_RETRY_CENTER_FINGER);
                    if (self->deactivating)
                      {
                        fpi_ssm_mark_completed (ssm);
                        return;
                      }
                    fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, EGIS0575_RELEASE_DELAY_MS);
                    return;
                  }

                {
                  FpImage *scaled_img = build_finger_image (self,
                                                            self->best_frame,
                                                            self->best_active_tiles,
                                                            self->best_diff_var);
                  fpi_image_device_image_captured (img_dev, scaled_img);
                }

                fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, EGIS0575_RELEASE_DELAY_MS);
              }
            else
              {
                fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, 20);
              }
          }
        else if (self->img_state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_OFF)
          {
            if (m.active_tiles == 0 && m.diff_var < release_diff_var)
              {
                self->clear_count++;
                if (self->clear_count >= EGIS0575_CLEAR_CONSECUTIVE)
                  {
                    self->clear_count = 0;
                    fpi_image_device_report_finger_status (img_dev, FALSE);
                    if (self->deactivating)
                      {
                        fpi_ssm_mark_completed (ssm);
                        return;
                      }
                  }
              }
            else
              {
                self->clear_count = 0;
              }

            fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, EGIS0575_POLL_DELAY_MS);
          }
        else
          {
            fpi_ssm_jump_to_state_delayed (ssm, POLL_CHECK_STATE, 20);
          }
      }
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
poll_ssm_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);

  self->poll_ssm = NULL;

  if (self->deactivating)
    {
      g_clear_error (&error);
      self->deactivating = FALSE;
      fpi_image_device_deactivate_complete (img_dev, NULL);
      return;
    }

  if (error)
    fpi_image_device_session_error (img_dev, error);
}

/* --------------------------------------------------------------------------
 * Sensor initialization SSM (runs on activate)
 * -------------------------------------------------------------------------- */

enum init_states {
  INIT_STAGE_A,
  INIT_SOFT_RESET,
  INIT_POLL_READY,
  INIT_CHECK_READY,
  INIT_READ_REG01,
  INIT_STAGE_C,
  INIT_STAGE_D,
  INIT_NUM_STATES,
};

static void
init_run_state (FpiSsm *ssm, FpDevice *dev)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case INIT_STAGE_A:
      run_cmd_sequence (ssm, dev, init_stage_a, G_N_ELEMENTS (init_stage_a));
      break;

    case INIT_SOFT_RESET:
      self->reset_polls = 0;
      run_cmd_sequence (ssm, dev, &cmd_reset_entry, 1);
      break;

    case INIT_POLL_READY:
      run_cmd_sequence (ssm, dev, &cmd_poll00_entry, 1);
      break;

    case INIT_CHECK_READY:
      if (self->last_reg_val == EGIS0575_REG00_READY)
        {
          fp_dbg ("Sensor ready after %u poll(s)", self->reset_polls + 1);
          fpi_ssm_next_state (ssm);
        }
      else if (++self->reset_polls >= EGIS0575_RESET_MAX_POLLS)
        {
          fpi_ssm_mark_failed (ssm,
                               fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                         "Sensor did not become ready after soft reset (reg 0x00 = 0x%02x)",
                                                         self->last_reg_val));
        }
      else
        {
          fpi_ssm_jump_to_state_delayed (ssm, INIT_POLL_READY, EGIS0575_RESET_DELAY_MS);
        }
      break;

    case INIT_READ_REG01:
      run_cmd_sequence (ssm, dev, &cmd_read01_entry, 1);
      break;

    case INIT_STAGE_C:
      run_cmd_sequence (ssm, dev, init_stage_c, G_N_ELEMENTS (init_stage_c));
      break;

    case INIT_STAGE_D:
      run_cmd_sequence (ssm, dev, init_stage_d, G_N_ELEMENTS (init_stage_d));
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
activate_ssm_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);

  if (error)
    {
      fpi_image_device_activate_complete (img_dev, error);
      return;
    }

  self->deactivating = FALSE;
  self->clear_count = 0;
  self->settling = FALSE;
  self->settle_frames = 0;
  self->best_active_tiles = 0;
  self->best_diff_var = 0;
  self->best_contrast = 0;

  fpi_image_device_activate_complete (img_dev, NULL);

  self->poll_ssm = fpi_ssm_new (dev, poll_run_state, POLL_NUM_STATES);
  fpi_ssm_start (self->poll_ssm, poll_ssm_done);
}

/* --------------------------------------------------------------------------
 * FpImageDevice vfuncs
 * -------------------------------------------------------------------------- */

static void
dev_open (FpImageDevice *dev)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);
  GError *error = NULL;

  self->has_bg = FALSE;
  self->bg_empty_streak = 0;
  self->bg_avg_count = 0;
  memset (self->bg_accum, 0, sizeof (self->bg_accum));
  self->settling = FALSE;
  g_usb_device_claim_interface (fpi_device_get_usb_device (FP_DEVICE (dev)),
                                EGIS0575_INTF, 0, &error);
  fpi_image_device_open_complete (dev, error);
}

static void
dev_close (FpImageDevice *dev)
{
  GError *error = NULL;

  g_usb_device_release_interface (fpi_device_get_usb_device (FP_DEVICE (dev)),
                                  EGIS0575_INTF, 0, &error);
  fpi_image_device_close_complete (dev, error);
}

static void
dev_activate (FpImageDevice *dev)
{
  FpiSsm *ssm = fpi_ssm_new (FP_DEVICE (dev), init_run_state, INIT_NUM_STATES);

  fpi_ssm_start (ssm, activate_ssm_done);
}

static void
dev_change_state (FpImageDevice *dev, FpiImageDeviceState state)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);

  self->img_state = state;
  if (state != FPI_IMAGE_DEVICE_STATE_CAPTURE)
    self->settling = FALSE;
}

static void
dev_deactivate (FpImageDevice *dev)
{
  FpDeviceEgis0575 *self = FPI_DEVICE_EGIS0575 (dev);

  if (self->poll_ssm != NULL)
    self->deactivating = TRUE;
  else
    fpi_image_device_deactivate_complete (dev, NULL);
}

/* --------------------------------------------------------------------------
 * GObject & driver registration
 * -------------------------------------------------------------------------- */

static const FpIdEntry id_table[] = {
  { .vid = 0x1c7a, .pid = 0x0575 },
  { .vid = 0,      .pid = 0 },
};

static void
fpi_device_egis0575_init (FpDeviceEgis0575 *self)
{
  self->img_state = FPI_IMAGE_DEVICE_STATE_INACTIVE;
}

static void
fpi_device_egis0575_class_init (FpDeviceEgis0575Class *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *img_class = FP_IMAGE_DEVICE_CLASS (klass);

  dev_class->id = "egis0575";
  dev_class->full_name = "Egis Technology Inc. (aka. LighTuning) EH575";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = EGIS0575_ENROLL_STAGES;

  img_class->img_open = dev_open;
  img_class->img_close = dev_close;
  img_class->activate = dev_activate;
  img_class->change_state = dev_change_state;
  img_class->deactivate = dev_deactivate;

  img_class->img_width = EGIS0575_IMG_WIDTH * EGIS0575_RESIZE;
  img_class->img_height = EGIS0575_IMG_HEIGHT * EGIS0575_RESIZE;
  img_class->bz3_threshold = EGIS0575_BZ3_THRESHOLD;
  img_class->use_sigfm = TRUE;
  img_class->sigfm_threshold = EGIS0575_SIGFM_THRESHOLD;
}
