/*
 * Offline SIGFM accuracy evaluation harness (FRR / FAR threshold sweep)
 * Copyright (C) 2026 OverLoardPro <reynardruslan@gmail.com>
 *
 * Expects a private local directory structured as:
 *   <dataset_dir>/<finger_name>/<scan>.pgm
 *
 * Evaluates both 1-vs-1 pairwise scores and 10-template enrollment verification
 * (matching EGIS0575_ENROLL_STAGES = 10) using the exact libfprint sigfm code.
 */

#include <glib.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sigfm.h"

#define ENROLL_COUNT_10 10
#define ENROLL_COUNT_15 15
#define ENROLL_COUNT_20 20

typedef struct
{
  gchar        *path;
  SigfmImgInfo *info;
  gint          keypoints;
} ScanSample;

typedef struct
{
  gchar     *name;
  GPtrArray *samples; /* element-type ScanSample* */
} FingerGroup;

static void
scan_sample_free (gpointer ptr)
{
  ScanSample *s = ptr;

  if (!s)
    return;
  g_free (s->path);
  sigfm_free_info (s->info);
  g_free (s);
}

static void
finger_group_free (gpointer ptr)
{
  FingerGroup *fg = ptr;

  if (!fg)
    return;
  g_free (fg->name);
  g_ptr_array_unref (fg->samples);
  g_free (fg);
}

static gboolean
load_pgm_p5 (const gchar *path,
             guint8     **out_pix,
             gint        *out_w,
             gint        *out_h)
{
  g_autofree gchar *contents = NULL;
  gsize len = 0;
  const guchar *p;
  const guchar *end;
  gint tokens[3] = { 0, 0, 0 };
  gint tok_idx = 0;
  gsize pixel_bytes;

  if (!g_file_get_contents (path, &contents, &len, NULL))
    return FALSE;

  p = (const guchar *) contents;
  end = p + len;

  if (len < 9 || p[0] != 'P' || p[1] != '5')
    return FALSE;
  p += 2;

  while (tok_idx < 3 && p < end)
    {
      while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n'))
        p++;
      if (p < end && *p == '#')
        {
          while (p < end && *p != '\n')
            p++;
          continue;
        }
      if (p >= end || *p < '0' || *p > '9')
        return FALSE;

      {
        gint val = 0;
        while (p < end && *p >= '0' && *p <= '9')
          {
            val = val * 10 + (*p - '0');
            p++;
          }
        tokens[tok_idx++] = val;
      }
    }

  if (tok_idx != 3 || p >= end)
    return FALSE;

  /* Consume single whitespace byte after maxval */
  if (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
    p++;
  else
    return FALSE;

  if (tokens[0] <= 0 || tokens[1] <= 0 || tokens[2] != 255)
    return FALSE;

  pixel_bytes = (gsize) tokens[0] * (gsize) tokens[1];
  if ((gsize) (end - p) < pixel_bytes)
    return FALSE;

  *out_pix = g_memdup2 (p, pixel_bytes);
  *out_w = tokens[0];
  *out_h = tokens[1];
  return TRUE;
}

typedef struct
{
  const gchar *path_a;
  const gchar *path_b;
  gint         kp_a;
  gint         kp_b;
  gint         score;
} PairRecord;

static gint
cmp_pair_desc (const void *a, const void *b)
{
  const PairRecord *pa = a;
  const PairRecord *pb = b;

  return (pb->score > pa->score) - (pb->score < pa->score);
}

static gint
cmp_int (const void *a, const void *b)
{
  gint va = *(const gint *) a;
  gint vb = *(const gint *) b;

  return (va > vb) - (va < vb);
}

static gint
cmp_str (gconstpointer a, gconstpointer b)
{
  return g_strcmp0 (*(const gchar *const *) a, *(const gchar *const *) b);
}

static GPtrArray *
load_dataset (const gchar *root_dir)
{
  GDir *dir;
  const gchar *entry;
  g_autoptr(GPtrArray) finger_names = g_ptr_array_new_with_free_func (g_free);
  GPtrArray *groups = g_ptr_array_new_with_free_func (finger_group_free);
  guint i;

  dir = g_dir_open (root_dir, 0, NULL);
  if (!dir)
    {
      g_printerr ("Failed to open dataset directory: %s\n", root_dir);
      return groups;
    }

  while ((entry = g_dir_read_name (dir)) != NULL)
    {
      g_autofree gchar *sub = g_build_filename (root_dir, entry, NULL);
      if (g_file_test (sub, G_FILE_TEST_IS_DIR))
        g_ptr_array_add (finger_names, g_strdup (entry));
    }
  g_dir_close (dir);

  g_ptr_array_sort (finger_names, cmp_str);

  for (i = 0; i < finger_names->len; i++)
    {
      const gchar *fname = g_ptr_array_index (finger_names, i);
      g_autofree gchar *fdir = g_build_filename (root_dir, fname, NULL);
      GDir *sdir = g_dir_open (fdir, 0, NULL);
      g_autoptr(GPtrArray) files = g_ptr_array_new_with_free_func (g_free);
      FingerGroup *fg;
      const gchar *fentry;
      guint j;

      if (!sdir)
        continue;

      while ((fentry = g_dir_read_name (sdir)) != NULL)
        {
          if (g_str_has_suffix (fentry, ".pgm"))
            g_ptr_array_add (files, g_strdup (fentry));
        }
      g_dir_close (sdir);
      g_ptr_array_sort (files, cmp_str);

      if (files->len == 0)
        continue;

      fg = g_new0 (FingerGroup, 1);
      fg->name = g_strdup (fname);
      fg->samples = g_ptr_array_new_with_free_func (scan_sample_free);

      for (j = 0; j < files->len; j++)
        {
          g_autofree gchar *path = g_build_filename (fdir, g_ptr_array_index (files, j), NULL);
          g_autofree guint8 *pix = NULL;
          gint w = 0, h = 0;
          SigfmImgInfo *info;
          ScanSample *sample;

          if (!load_pgm_p5 (path, &pix, &w, &h))
            {
              g_printerr ("Warning: failed to load PGM %s\n", path);
              continue;
            }

          info = sigfm_extract (pix, w, h);
          if (!info)
            {
              g_printerr ("Warning: sigfm_extract failed for %s\n", path);
              continue;
            }

          sample = g_new0 (ScanSample, 1);
          sample->path = g_steal_pointer (&path);
          sample->info = info;
          sample->keypoints = sigfm_keypoints_count (info);
          g_ptr_array_add (fg->samples, sample);
        }

      if (fg->samples->len > 0)
        g_ptr_array_add (groups, fg);
      else
        finger_group_free (fg);
    }

  return groups;
}

static void
print_summary (const gchar *label, GArray *gen, GArray *imp)
{
  gint thresh;
  gint best_thresh = -1;
  gdouble best_frr = 101.0;

  if (gen->len == 0)
    {
      g_print ("\n=== %s: insufficient samples ===\n", label);
      return;
    }

  qsort (gen->data, gen->len, sizeof (gint), cmp_int);
  if (imp->len > 0)
    qsort (imp->data, imp->len, sizeof (gint), cmp_int);

  g_print ("\n=== %s ===\n", label);
  g_print ("Genuine  (n=%u): min=%d  p5=%d  median=%d  max=%d\n",
           gen->len,
           g_array_index (gen, gint, 0),
           g_array_index (gen, gint, gen->len * 5 / 100),
           g_array_index (gen, gint, gen->len / 2),
           g_array_index (gen, gint, gen->len - 1));

  if (imp->len > 0)
    {
      g_print ("Impostor (n=%u): min=%d  median=%d  p99=%d  max=%d\n",
               imp->len,
               g_array_index (imp, gint, 0),
               g_array_index (imp, gint, imp->len / 2),
               g_array_index (imp, gint, imp->len * 99 / 100),
               g_array_index (imp, gint, imp->len - 1));
    }

  g_print ("\nThreshold | Genuine Reject (FRR)     | Impostor Accept (FAR)\n");
  g_print ("----------+--------------------------+-------------------------\n");

  for (thresh = 6; thresh <= 24; thresh++)
    {
      guint fr = 0;
      guint fa = 0;
      guint k;
      gdouble frr;
      gdouble far;

      for (k = 0; k < gen->len; k++)
        if (g_array_index (gen, gint, k) < thresh)
          fr++;

      for (k = 0; k < imp->len; k++)
        if (g_array_index (imp, gint, k) >= thresh)
          fa++;

      frr = 100.0 * (gdouble) fr / (gdouble) gen->len;
      far = imp->len > 0 ? (100.0 * (gdouble) fa / (gdouble) imp->len) : 0.0;

      g_print ("   %2d     | %4u / %-4u (%5.2f%%)     | %4u / %-4u (%5.2f%%)%s\n",
               thresh, fr, gen->len, frr, fa, imp->len, far,
               (fa == 0 && frr < 5.0) ? "  <-- PASS" : "");

      if (fa == 0 && frr < best_frr)
        {
          best_frr = frr;
          best_thresh = thresh;
        }
    }

  if (best_thresh > 0)
    g_print ("Recommended threshold (0 false accepts): %d (FRR = %.2f%%)\n",
             best_thresh, best_frr);
  else
    g_print ("WARNING: No threshold in 6..24 achieved 0 false accepts!\n");
}

int
main (int argc, char **argv)
{
  g_autoptr(GPtrArray) groups = NULL;
  g_autoptr(GArray) pair_gen = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) pair_imp = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) enroll10_gen = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) enroll10_imp = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) enroll15_gen = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) enroll15_imp = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) enroll20_gen = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) enroll20_imp = g_array_new (FALSE, FALSE, sizeof (gint));
  g_autoptr(GArray) top_imp = g_array_new (FALSE, FALSE, sizeof (PairRecord));
  guint f1, f2, i, j;

  if (argc != 2)
    {
      g_printerr ("Usage: %s <dataset_dir>\n", argv[0]);
      g_printerr ("Layout: <dataset_dir>/<finger_name>/*.pgm\n");
      return 2;
    }

  groups = load_dataset (argv[1]);
  if (groups->len == 0)
    {
      g_printerr ("No valid finger subdirectories with .pgm files found in %s\n", argv[1]);
      return 1;
    }

  g_print ("Loaded %u finger(s) from %s:\n", groups->len, argv[1]);
  for (f1 = 0; f1 < groups->len; f1++)
    {
      FingerGroup *fg = g_ptr_array_index (groups, f1);
      gint kp_min = G_MAXINT;
      gint kp_max = 0;
      gint kp_sum = 0;

      for (i = 0; i < fg->samples->len; i++)
        {
          ScanSample *s = g_ptr_array_index (fg->samples, i);
          if (s->keypoints < kp_min)
            kp_min = s->keypoints;
          if (s->keypoints > kp_max)
            kp_max = s->keypoints;
          kp_sum += s->keypoints;
        }
      g_print ("  %-20s : %3u scans (keypoints min=%d avg=%d max=%d)\n",
               fg->name, fg->samples->len, kp_min,
               kp_sum / (gint) fg->samples->len, kp_max);
    }

  /* 1. Pairwise 1-vs-1 evaluation */
  for (f1 = 0; f1 < groups->len; f1++)
    {
      FingerGroup *g1 = g_ptr_array_index (groups, f1);

      for (i = 0; i < g1->samples->len; i++)
        {
          ScanSample *s1 = g_ptr_array_index (g1->samples, i);

          for (j = i + 1; j < g1->samples->len; j++)
            {
              ScanSample *s2 = g_ptr_array_index (g1->samples, j);
              gint score = sigfm_match_score (s1->info, s2->info);
              g_array_append_val (pair_gen, score);
            }

          for (f2 = f1 + 1; f2 < groups->len; f2++)
            {
              FingerGroup *g2 = g_ptr_array_index (groups, f2);
              for (j = 0; j < g2->samples->len; j++)
                {
                  ScanSample *s2 = g_ptr_array_index (g2->samples, j);
                  gint score = sigfm_match_score (s1->info, s2->info);
                  g_array_append_val (pair_imp, score);
                  if (score >= 10)
                    {
                      PairRecord rec = {
                        .path_a = s1->path,
                        .path_b = s2->path,
                        .kp_a = s1->keypoints,
                        .kp_b = s2->keypoints,
                        .score = score,
                      };
                      g_array_append_val (top_imp, rec);
                    }
                }
            }
        }
    }

  /* 2. Realistic multi-template enrollment verification (10, 15, and 20 templates) */
  {
    const guint enroll_counts[3] = { ENROLL_COUNT_10, ENROLL_COUNT_15, ENROLL_COUNT_20 };
    GArray *gen_arrs[3] = { enroll10_gen, enroll15_gen, enroll20_gen };
    GArray *imp_arrs[3] = { enroll10_imp, enroll15_imp, enroll20_imp };
    guint cfg;

    for (cfg = 0; cfg < 3; cfg++)
      {
        guint ec = enroll_counts[cfg];

        for (f1 = 0; f1 < groups->len; f1++)
          {
            FingerGroup *g1 = g_ptr_array_index (groups, f1);
            gint fg_min = G_MAXINT;
            gint fg_max = 0;
            guint fg_ge12 = 0;
            guint fg_total = 0;

            if (g1->samples->len <= ec)
              continue;

            for (i = ec; i < g1->samples->len; i++)
              {
                ScanSample *probe = g_ptr_array_index (g1->samples, i);
                gint best = 0;

                for (j = 0; j < ec; j++)
                  {
                    ScanSample *tmpl = g_ptr_array_index (g1->samples, j);
                    gint s = sigfm_match_score (tmpl->info, probe->info);
                    if (s > best)
                      best = s;
                  }
                g_array_append_val (gen_arrs[cfg], best);
                if (best < fg_min)
                  fg_min = best;
                if (best > fg_max)
                  fg_max = best;
                if (best >= 10)
                  fg_ge12++;
                fg_total++;
                if (cfg == 2 && best < 12)
                  g_print ("  [20-tmpl low genuine] score=%2d | %s (kp=%d)\n",
                           best, probe->path, probe->keypoints);
              }

            if (cfg == 2)
              g_print ("  [20-tmpl genuine] %-16s : %u/%u >= 10 (min=%d max=%d)\n",
                       g1->name, fg_ge12, fg_total, fg_min, fg_max);

            for (f2 = 0; f2 < groups->len; f2++)
              {
                FingerGroup *g2 = g_ptr_array_index (groups, f2);
                if (f2 == f1)
                  continue;

                for (i = 0; i < g2->samples->len; i++)
                  {
                    ScanSample *probe = g_ptr_array_index (g2->samples, i);
                    gint best = 0;

                    for (j = 0; j < ec; j++)
                      {
                        ScanSample *tmpl = g_ptr_array_index (g1->samples, j);
                        gint s = sigfm_match_score (tmpl->info, probe->info);
                        if (s > best)
                          best = s;
                      }
                    g_array_append_val (imp_arrs[cfg], best);
                  }
              }
          }
      }
  }

  print_summary ("1-vs-1 Pairwise Matching", pair_gen, pair_imp);
  print_summary ("10-Template Enrollment (max score)", enroll10_gen, enroll10_imp);
  print_summary ("15-Template Enrollment (max score)", enroll15_gen, enroll15_imp);
  print_summary ("20-Template Enrollment (max score)", enroll20_gen, enroll20_imp);

  if (top_imp->len > 0)
    {
      guint show = MIN (top_imp->len, 10U);
      qsort (top_imp->data, top_imp->len, sizeof (PairRecord), cmp_pair_desc);
      g_print ("\n=== Top %u Highest-Scoring Impostor Pairs (out of %u >= 10) ===\n",
               show, top_imp->len);
      for (i = 0; i < show; i++)
        {
          PairRecord *r = &g_array_index (top_imp, PairRecord, i);
          g_print ("  score=%3d | %s (kp=%d)  vs  %s (kp=%d)\n",
                   r->score, r->path_a, r->kp_a, r->path_b, r->kp_b);
        }
    }

  return 0;
}
