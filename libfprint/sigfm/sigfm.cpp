/*
 * SIGFM - SIFT-based Geometric Fingerprint Matcher for small-area sensors
 * Copyright (C) 2026 OverLoardPro <reynardruslan@gmail.com>
 *
 * Uses OpenCV SIFT features with CLAHE preprocessing, deterministic L2
 * ratio-tested matching, and 4-DOF similarity RANSAC (rotation + near-unit
 * scale + translation) with keypoint orientation and scale verification.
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

#include "sigfm.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#if __has_include(<opencv2/features.hpp>)
#include <opencv2/features.hpp>
#else
#include <opencv2/features2d.hpp>
#endif
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

namespace {

constexpr size_t kDescDim = 128;
constexpr size_t kHeaderSize = 8;
constexpr size_t kRecordSize = 4 * sizeof(float) + kDescDim; /* 144 bytes */
constexpr uint8_t kMagic[4] = { 'S', 'G', 'F', '1' };

struct SigfmKeypoint {
  float   x;
  float   y;
  float   angle;
  float   size;
  uint8_t desc[kDescDim];
};

inline void
write_le32 (uint8_t *dst, uint32_t v)
{
  dst[0] = static_cast<uint8_t>(v & 0xffU);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xffU);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xffU);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xffU);
}

inline uint32_t
read_le32 (const uint8_t *src)
{
  return static_cast<uint32_t>(src[0]) |
         (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) |
         (static_cast<uint32_t>(src[3]) << 24);
}

inline void
write_f32 (uint8_t *dst, float v)
{
  uint32_t bits = 0;
  std::memcpy (&bits, &v, sizeof (bits));
  write_le32 (dst, bits);
}

inline float
read_f32 (const uint8_t *src)
{
  uint32_t bits = read_le32 (src);
  float v = 0.0f;
  std::memcpy (&v, &bits, sizeof (v));
  return v;
}

inline double
wrap_angle_180 (double deg)
{
  while (deg > 180.0)
    deg -= 360.0;
  while (deg <= -180.0)
    deg += 360.0;
  return deg;
}

} /* namespace */

struct _SigfmImgInfo {
  std::vector<SigfmKeypoint> keypoints;
};

extern "C" {

SigfmImgInfo *
sigfm_extract (const uint8_t *pix, int width, int height)
{
  if (!pix || width <= 0 || height <= 0 || width > 4096 || height > 4096)
    return nullptr;

  try
    {
      cv::Mat raw (height, width, CV_8UC1, const_cast<uint8_t *>(pix));
      cv::Mat enhanced;

      const int tiles_x = std::max (2, width / 36);
      const int tiles_y = std::max (2, height / 36);
      auto clahe = cv::createCLAHE (2.5, cv::Size (tiles_x, tiles_y));
      clahe->apply (raw, enhanced);

      cv::Mat mask;
      if (width > 24 && height > 24)
        {
          constexpr int kBorder = 3;
          mask = cv::Mat::zeros (height, width, CV_8UC1);
          mask (cv::Rect (kBorder, kBorder, width - 2 * kBorder, height - 2 * kBorder)).setTo (255);

          /* Exclude empty bright background regions (no dark ridge within 6 px)
           * and saturated pure-white sensor seam/crosshair streaks (>= 248 over 3x3). */
          cv::Mat local_min_13;
          cv::Mat local_min_3;
          cv::erode (raw, local_min_13,
                     cv::getStructuringElement (cv::MORPH_RECT, cv::Size (13, 13)));
          cv::erode (raw, local_min_3,
                     cv::getStructuringElement (cv::MORPH_RECT, cv::Size (3, 3)));
          mask.setTo (0, local_min_13 > 165);
          mask.setTo (0, local_min_3 >= 248);
        }

      auto sift = cv::SIFT::create (0, 3, 0.015, 12.0, 1.2);
      std::vector<cv::KeyPoint> kps;
      cv::Mat desc;
      sift->detectAndCompute (enhanced, mask, kps, desc);

      auto *info = new SigfmImgInfo ();
      if (kps.empty () || desc.empty () || desc.cols != static_cast<int>(kDescDim))
        return info;

      std::vector<size_t> order (kps.size ());
      std::iota (order.begin (), order.end (), 0);
      if (order.size () > SIGFM_MAX_KEYPOINTS)
        {
          std::partial_sort (order.begin (),
                             order.begin () + SIGFM_MAX_KEYPOINTS,
                             order.end (),
                             [&kps](size_t a, size_t b) {
                               return kps[a].response > kps[b].response;
                             });
          order.resize (SIGFM_MAX_KEYPOINTS);
        }

      info->keypoints.reserve (order.size ());
      for (size_t idx : order)
        {
          const cv::KeyPoint &kp = kps[idx];
          const float *row = desc.ptr<float>(static_cast<int>(idx));
          SigfmKeypoint out {};

          out.x = kp.pt.x;
          out.y = kp.pt.y;
          out.angle = kp.angle;
          out.size = kp.size;

          for (size_t d = 0; d < kDescDim; d++)
            {
              int v = static_cast<int>(std::lround (row[d]));
              if (v < 0)
                v = 0;
              else if (v > 255)
                v = 255;
              out.desc[d] = static_cast<uint8_t>(v);
            }

          info->keypoints.push_back (out);
        }

      return info;
    }
  catch (...)
    {
      return nullptr;
    }
}

void
sigfm_free_info (SigfmImgInfo *info)
{
  delete info;
}

SigfmImgInfo *
sigfm_copy_info (const SigfmImgInfo *info)
{
  if (!info)
    return nullptr;

  try
    {
      auto *copy = new SigfmImgInfo ();
      copy->keypoints = info->keypoints;
      return copy;
    }
  catch (...)
    {
      return nullptr;
    }
}

bool
sigfm_info_equal (const SigfmImgInfo *a, const SigfmImgInfo *b)
{
  if (a == b)
    return true;
  if (!a || !b)
    return false;
  if (a->keypoints.size () != b->keypoints.size ())
    return false;

  for (size_t i = 0; i < a->keypoints.size (); i++)
    {
      const SigfmKeypoint &ka = a->keypoints[i];
      const SigfmKeypoint &kb = b->keypoints[i];

      if (ka.x != kb.x || ka.y != kb.y || ka.angle != kb.angle || ka.size != kb.size)
        return false;
      if (std::memcmp (ka.desc, kb.desc, kDescDim) != 0)
        return false;
    }

  return true;
}

int
sigfm_keypoints_count (const SigfmImgInfo *info)
{
  if (!info)
    return 0;
  return static_cast<int>(info->keypoints.size ());
}

uint8_t *
sigfm_serialize_info (const SigfmImgInfo *info, size_t *out_len)
{
  if (!info || !out_len)
    return nullptr;

  const size_t count = info->keypoints.size ();
  if (count > SIGFM_MAX_KEYPOINTS)
    return nullptr;

  const size_t total = kHeaderSize + count * kRecordSize;
  auto *buf = static_cast<uint8_t *>(std::malloc (total));
  if (!buf)
    return nullptr;

  std::memcpy (buf, kMagic, 4);
  write_le32 (buf + 4, static_cast<uint32_t>(count));

  uint8_t *p = buf + kHeaderSize;
  for (const auto &kp : info->keypoints)
    {
      write_f32 (p + 0, kp.x);
      write_f32 (p + 4, kp.y);
      write_f32 (p + 8, kp.angle);
      write_f32 (p + 12, kp.size);
      std::memcpy (p + 16, kp.desc, kDescDim);
      p += kRecordSize;
    }

  *out_len = total;
  return buf;
}

void
sigfm_free_bytes (uint8_t *buf)
{
  std::free (buf);
}

SigfmImgInfo *
sigfm_deserialize_info (const uint8_t *buf, size_t len)
{
  if (!buf || len < kHeaderSize)
    return nullptr;
  if (std::memcmp (buf, kMagic, 4) != 0)
    return nullptr;

  const uint32_t count = read_le32 (buf + 4);
  if (count > SIGFM_MAX_KEYPOINTS)
    return nullptr;

  const size_t expected = kHeaderSize + static_cast<size_t>(count) * kRecordSize;
  if (len != expected)
    return nullptr;

  try
    {
      auto *info = new SigfmImgInfo ();
      info->keypoints.reserve (count);

      const uint8_t *p = buf + kHeaderSize;
      for (uint32_t i = 0; i < count; i++)
        {
          SigfmKeypoint kp {};
          kp.x = read_f32 (p + 0);
          kp.y = read_f32 (p + 4);
          kp.angle = read_f32 (p + 8);
          kp.size = read_f32 (p + 12);
          if (!std::isfinite (kp.x) || !std::isfinite (kp.y) ||
              !std::isfinite (kp.angle) || !std::isfinite (kp.size))
            {
              delete info;
              return nullptr;
            }
          std::memcpy (kp.desc, p + 16, kDescDim);
          info->keypoints.push_back (kp);
          p += kRecordSize;
        }

      return info;
    }
  catch (...)
    {
      return nullptr;
    }
}

int
sigfm_match_score (const SigfmImgInfo *enrolled, const SigfmImgInfo *probe)
{
  if (!enrolled || !probe)
    return 0;

  const size_t train_n = enrolled->keypoints.size ();
  const size_t probe_n = probe->keypoints.size ();
  if (train_n < 4 || probe_n < 4)
    return 0;

  try
    {
      cv::Mat probe_desc (static_cast<int>(probe_n), static_cast<int>(kDescDim), CV_32F);
      cv::Mat train_desc (static_cast<int>(train_n), static_cast<int>(kDescDim), CV_32F);

      /* Convert quantized SIFT descriptors to RootSIFT (L1-normalize + element-wise sqrt),
       * which uses the Hellinger kernel under L2 matching and improves ridge discrimination. */
      auto fill_rootsift = [](cv::Mat &dst_mat, const std::vector<SigfmKeypoint> &kps) {
        for (size_t i = 0; i < kps.size (); i++)
          {
            float *dst = dst_mat.ptr<float>(static_cast<int>(i));
            const uint8_t *src = kps[i].desc;
            float l1_sum = 0.0f;
            for (size_t d = 0; d < kDescDim; d++)
              l1_sum += static_cast<float>(src[d]);
            const float inv = 1.0f / (l1_sum + 1e-6f);
            for (size_t d = 0; d < kDescDim; d++)
              dst[d] = std::sqrt (static_cast<float>(src[d]) * inv);
          }
      };

      fill_rootsift (probe_desc, probe->keypoints);
      fill_rootsift (train_desc, enrolled->keypoints);

      cv::BFMatcher matcher (cv::NORM_L2);
      std::vector<std::vector<cv::DMatch>> knn_fwd;
      std::vector<std::vector<cv::DMatch>> knn_rev;
      matcher.knnMatch (probe_desc, train_desc, knn_fwd, 2);
      matcher.knnMatch (train_desc, probe_desc, knn_rev, 2);

      constexpr float kRatioThreshold = 0.82f;
      constexpr float kMaxRootSiftDist = 0.75f;
      std::vector<cv::DMatch> candidates;
      candidates.reserve (knn_fwd.size () + knn_rev.size ());

      for (const auto &pair : knn_fwd)
        {
          if (pair.size () < 2)
            continue;
          const cv::DMatch &m0 = pair[0];
          const cv::DMatch &m1 = pair[1];
          if (m0.queryIdx < 0 || static_cast<size_t>(m0.queryIdx) >= probe_n ||
              m0.trainIdx < 0 || static_cast<size_t>(m0.trainIdx) >= train_n)
            continue;
          if (m0.distance <= kMaxRootSiftDist &&
              m0.distance < kRatioThreshold * m1.distance)
            candidates.push_back (m0);
        }

      for (const auto &pair : knn_rev)
        {
          if (pair.size () < 2)
            continue;
          const cv::DMatch &m0 = pair[0];
          const cv::DMatch &m1 = pair[1];
          if (m0.queryIdx < 0 || static_cast<size_t>(m0.queryIdx) >= train_n ||
              m0.trainIdx < 0 || static_cast<size_t>(m0.trainIdx) >= probe_n)
            continue;
          if (m0.distance <= kMaxRootSiftDist &&
              m0.distance < kRatioThreshold * m1.distance)
            candidates.emplace_back (m0.trainIdx, m0.queryIdx, m0.distance);
        }

      std::sort (candidates.begin (), candidates.end (),
                 [](const cv::DMatch &a, const cv::DMatch &b) {
                   if (a.distance != b.distance)
                     return a.distance < b.distance;
                   if (a.queryIdx != b.queryIdx)
                     return a.queryIdx < b.queryIdx;
                   return a.trainIdx < b.trainIdx;
                 });

      std::vector<uint8_t> used_probe (probe_n, 0);
      std::vector<uint8_t> used_train (train_n, 0);
      std::vector<cv::DMatch> good;
      good.reserve (candidates.size ());

      for (const auto &m : candidates)
        {
          if (used_probe[m.queryIdx] || used_train[m.trainIdx])
            continue;
          used_probe[m.queryIdx] = 1;
          used_train[m.trainIdx] = 1;
          good.push_back (m);
        }

      if (good.size () < 4)
        return 0;

      std::vector<cv::Point2f> src_pts;
      std::vector<cv::Point2f> dst_pts;
      src_pts.reserve (good.size ());
      dst_pts.reserve (good.size ());

      for (const auto &m : good)
        {
          const SigfmKeypoint &kp_p = probe->keypoints[m.queryIdx];
          const SigfmKeypoint &kp_e = enrolled->keypoints[m.trainIdx];
          src_pts.emplace_back (kp_p.x, kp_p.y);
          dst_pts.emplace_back (kp_e.x, kp_e.y);
        }

      cv::Mat inliers;
      cv::Mat M = cv::estimateAffinePartial2D (src_pts,
                                               dst_pts,
                                               inliers,
                                               cv::RANSAC,
                                               3.2,
                                               2000,
                                               0.995,
                                               10);
      if (M.empty () || M.rows != 2 || M.cols != 3 || inliers.empty ())
        return 0;

      const double a = M.at<double>(0, 0);
      const double b = M.at<double>(1, 0);
      const double scale = std::hypot (a, b);
      if (scale < 0.91 || scale > 1.09)
        return 0;

      const double rot_deg = std::atan2 (b, a) * (180.0 / CV_PI);
      if (std::abs (rot_deg) > 75.0)
        return 0;

      constexpr float kMinSpatialDistSq = 9.0f; /* 3.0 px deduplication for co-located SIFT kps */
      std::vector<std::pair<cv::Point2f, cv::Point2f>> accepted;
      accepted.reserve (good.size ());

      for (size_t i = 0; i < good.size (); i++)
        {
          if (inliers.at<uint8_t>(static_cast<int>(i), 0) == 0)
            continue;

          const SigfmKeypoint &kp_p = probe->keypoints[good[i].queryIdx];
          const SigfmKeypoint &kp_e = enrolled->keypoints[good[i].trainIdx];

          double da = wrap_angle_180 ((static_cast<double>(kp_e.angle) -
                                       static_cast<double>(kp_p.angle)) - rot_deg);
          if (std::abs (da) > 22.0)
            continue;

          if (kp_p.size > 0.0f && kp_e.size > 0.0f)
            {
              float sr = kp_e.size / kp_p.size;
              if (sr < 0.68f || sr > 1.47f)
                continue;
            }

          bool duplicate = false;
          for (const auto &prev : accepted)
            {
              float dpx = kp_p.x - prev.first.x;
              float dpy = kp_p.y - prev.first.y;
              float dex = kp_e.x - prev.second.x;
              float dey = kp_e.y - prev.second.y;
              if ((dpx * dpx + dpy * dpy) < kMinSpatialDistSq ||
                  (dex * dex + dey * dey) < kMinSpatialDistSq)
                {
                  duplicate = true;
                  break;
                }
            }
          if (duplicate)
            continue;

          accepted.emplace_back (cv::Point2f (kp_p.x, kp_p.y),
                                 cv::Point2f (kp_e.x, kp_e.y));
        }

      return static_cast<int>(accepted.size ());
    }
  catch (...)
    {
      return 0;
    }
}

} /* extern "C" */
