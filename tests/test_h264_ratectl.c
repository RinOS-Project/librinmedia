/* SPDX-License-Identifier: MIT */
/* Standalone checks for the H.264 encoder's frame-level rate
 * control (rinmedia_h264_encode.c, target_bitrate != 0). Verifies
 * what the library promises: achieved rate vs target on sequences
 * of known character, the VBV buffer model's invariants asserted
 * per picture from the stats surface, graceful degradation at the
 * QP ceiling / floor (visible in the clamped-bits counter, never
 * silent), determinism, failure atomicity, and decodability of
 * every emitted access unit by the in-house decoder. PSNR is
 * compared against the fixed-QP encode of the same sequence at
 * matched total bytes. External (FFmpeg) bit-exactness of the
 * rate-controlled streams was verified separately during the
 * slice that introduced rate control; the in-house decoder is
 * itself held bit-exact against FFmpeg by test_h264_decode. */
#include "rinmedia_h264_decode.h"
#include "rinmedia_h264_encode.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks = 0;
static int failures = 0;

#define CHECK(cond) do { \
    ++checks; \
    if (!(cond)) { ++failures; \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

#define MAXW 320
#define MAXH 240
#define NFRAMES 90 /* 3 s at 30 fps */

static uint8_t g_y[MAXW * MAXH], g_u[MAXW * MAXH / 4],
    g_v[MAXW * MAXH / 4];
static uint8_t g_au[1 << 22];
static uint8_t g_yuv[MAXW * MAXH * 3 / 2];
static uint8_t* g_enc_scratch;
static uint8_t* g_dec_scratch;

/* Sequence generators (deterministic). 0: low motion (static
 * smooth texture + moving block). 1: continuous pan. 2: hard scene
 * change at frame 45 between two smooth scenes. 3: translating
 * hash noise (trips the scene-cut rule: an all-IDR stream, and
 * the stress case for any causal controller). */
static void gen_frame(int seq, int f, int w, int h)
{
    int x, y;
    for (y = 0; y < h; ++y)
        for (x = 0; x < w; ++x) {
            int val;
            switch (seq) {
            case 0:
                val = (int)(120 + 50 * sin(0.11 * x) +
                            30 * cos(0.07 * y));
                {
                    int bx = (f * 2) % (w - 40), by = h / 3;
                    if (x >= bx && x < bx + 32 && y >= by && y < by + 24)
                        val = (int)(60 + 90 * sin(0.3 * (x - bx)) *
                                          cos(0.3 * (y - by)));
                }
                break;
            case 1: {
                double fx = x - 1.25 * f, fy = y - 0.5 * f;
                val = (int)(128 + 80 * sin(0.09 * fx) +
                            40 * cos(0.13 * fy));
                break;
            }
            case 2:
                if (f < 45) {
                    double fx = x - 1.25 * f, fy = y - 0.5 * f;
                    val = (int)(128 + 80 * sin(0.09 * fx) +
                                40 * cos(0.13 * fy));
                } else {
                    double fx = x + 0.75 * (f - 45),
                           fy = y - 1.0 * (f - 45);
                    val = (int)(110 + 60 * cos(0.21 * fx) +
                                55 * sin(0.17 * fy) +
                                20 * sin(0.05 * (x + y)));
                }
                break;
            default: {
                uint32_t s = (uint32_t)((x + f * 3) * 73 + y * 149 +
                                        (x + f * 3) * y);
                s ^= s >> 7; s *= 2654435761u; s ^= s >> 11;
                val = (int)(s >> 24);
                break;
            }
            }
            g_y[y * w + x] =
                (uint8_t)(val < 0 ? 0 : val > 255 ? 255 : val);
        }
    for (y = 0; y < h / 2; ++y)
        for (x = 0; x < w / 2; ++x) {
            g_u[y * (w / 2) + x] = (uint8_t)(110 + (x * 40) / w);
            g_v[y * (w / 2) + x] = (uint8_t)(140 - (y * 40) / h);
        }
}

typedef struct RunResult {
    long total_bytes;
    long sec_bytes[3];
    double psnr; /* luma, global SSE vs source */
    int qp_min, qp_max;
    uint32_t clamped_end;
    int level_violation; /* stats level outside [0, capacity] */
    int stats_mismatch;  /* last_frame_bytes != emitted bytes */
    int decode_fail;
    uint8_t* stream;     /* malloc'd copy when keep_stream != 0 */
    size_t stream_len;
} RunResult;

static RinMediaH264EncodeConfigV1 make_cfg(int w, int h, uint32_t qp,
                                           uint32_t idr_interval)
{
    RinMediaH264EncodeConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = (uint32_t)w;
    cfg.height = (uint32_t)h;
    cfg.qp = qp;
    cfg.idr_interval = idr_interval;
    return cfg;
}

/* Encode NFRAMES pictures of `seq`. When bitrate != 0 the run is
 * rate-controlled at that target (30 fps); otherwise fixed-QP at
 * `qp`. Every access unit is decoded with the in-house decoder.
 * When fail_at >= 0, that frame is first attempted with a tiny
 * output span (which must fail atomically) and then retried. When
 * keyframe_at >= 0, an IDR is requested just before that frame. */
static RunResult run_seq(int seq, int w, int h, uint32_t bitrate,
                         uint32_t qp, uint32_t max_qp,
                         uint32_t idr_interval, int fail_at,
                         int keyframe_at, int* keyframe_seen,
                         int keep_stream)
{
    RunResult r;
    RinMediaH264EncodeConfigV1 cfg = make_cfg(w, h, qp, idr_interval);
    RinMediaH264EncoderV1 enc;
    RinMediaH264DecodeConfigV1 dcfg;
    RinMediaH264DecoderV1* dec;
    double sse = 0.0;
    int f, rc;
    memset(&r, 0, sizeof r);
    r.qp_min = 99;
    r.qp_max = -1;
    if (bitrate != 0u) {
        cfg.target_bitrate = bitrate;
        cfg.frame_rate = 30;
        cfg.max_qp = max_qp;
    }
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    if (rc != RIN_MEDIA_H264_ENCODE_OK) {
        r.decode_fail = 1;
        return r;
    }
    memset(&dcfg, 0, sizeof dcfg);
    dcfg.struct_size = sizeof dcfg;
    dcfg.abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
    dcfg.max_width = (uint32_t)w;
    dcfg.max_height = (uint32_t)h;
    dec = (RinMediaH264DecoderV1*)malloc(sizeof *dec);
    memset(dec, 0, sizeof *dec);
    if (rin_media_h264_decode_init(
            dec, &dcfg, g_dec_scratch,
            rin_media_h264_decode_scratch_size(&dcfg)) !=
        RIN_MEDIA_H264_DECODE_OK) {
        r.decode_fail = 1;
        free(dec);
        return r;
    }
    if (keep_stream)
        r.stream = (uint8_t*)malloc(1u << 22);
    for (f = 0; f < NFRAMES; ++f) {
        size_t written = 0;
        RinMediaH264EncodeStatsV1 st;
        RinMediaH264DecodedFrameV1 fr;
        long i;
        gen_frame(seq, f, w, h);
        if (f == keyframe_at)
            rin_media_h264_encode_request_keyframe(&enc);
        if (f == fail_at) {
            size_t w2 = 777;
            rc = rin_media_h264_encode_frame(&enc, g_y, w, g_u, w / 2,
                                             g_v, w / 2, g_au, 8, &w2);
            if (rc != RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL || w2 != 0)
                r.stats_mismatch = 1;
        }
        rc = rin_media_h264_encode_frame(&enc, g_y, w, g_u, w / 2, g_v,
                                         w / 2, g_au, sizeof g_au,
                                         &written);
        if (rc != RIN_MEDIA_H264_ENCODE_OK) {
            r.decode_fail = 1;
            break;
        }
        r.total_bytes += (long)written;
        r.sec_bytes[f / 30] += (long)written;
        if (keep_stream && r.stream != NULL) {
            memcpy(r.stream + r.stream_len, g_au, written);
            r.stream_len += written;
        }
        st.struct_size = sizeof st;
        if (rin_media_h264_encode_stats(&enc, &st, sizeof st) !=
            RIN_MEDIA_H264_ENCODE_OK) {
            r.stats_mismatch = 1;
        } else {
            if (st.last_frame_bytes != written) r.stats_mismatch = 1;
            if ((int)st.last_frame_qp < r.qp_min)
                r.qp_min = (int)st.last_frame_qp;
            if ((int)st.last_frame_qp > r.qp_max)
                r.qp_max = (int)st.last_frame_qp;
            if (bitrate != 0u) {
                uint32_t cap = st.rc_buffer_capacity_bits;
                if (st.rc_enabled != 1u ||
                    st.rc_buffer_level_bits < 0 ||
                    (uint32_t)st.rc_buffer_level_bits > cap)
                    r.level_violation = 1;
            }
            r.clamped_end = st.rc_clamped_bits;
            if (keyframe_seen != NULL && f == keyframe_at)
                *keyframe_seen = (int)st.keyframe;
        }
        memset(&fr, 0, sizeof fr);
        rc = rin_media_h264_decode_access_unit(dec, g_au, written, g_yuv,
                                               sizeof g_yuv, &fr,
                                               sizeof fr);
        if (rc != RIN_MEDIA_H264_DECODE_OK || !fr.picture_present) {
            r.decode_fail = 1;
            break;
        }
        for (i = 0; i < (long)w * h; ++i) {
            int d = (int)g_yuv[i] - (int)g_y[i];
            sse += (double)d * d;
        }
    }
    r.psnr = sse > 0 ? 10.0 * log10(255.0 * 255.0 *
                                    (double)((long)w * h * NFRAMES) /
                                    sse)
                     : 99.0;
    free(dec);
    return r;
}

/* Fixed-QP encode whose total bytes are closest to `target_bytes`
 * (sweep qp_lo..qp_hi step 2), for the matched-bitrate PSNR
 * comparison. */
static RunResult matched_fixed(int seq, int w, int h, long target_bytes,
                               uint32_t qp_lo, uint32_t qp_hi)
{
    RunResult best;
    long best_diff = -1;
    uint32_t qp;
    memset(&best, 0, sizeof best);
    for (qp = qp_lo; qp <= qp_hi; qp += 2) {
        RunResult r = run_seq(seq, w, h, 0, qp, 0, 30, -1, -1, NULL, 0);
        long d = labs(r.total_bytes - target_bytes);
        if (best_diff < 0 || d < best_diff) {
            best_diff = d;
            best = r;
        }
    }
    return best;
}

static double rate_err(long total_bytes, uint32_t target)
{
    double achieved = (double)total_bytes * 8.0 / (NFRAMES / 30.0);
    return (achieved - (double)target) / (double)target;
}

int main(void)
{
    static const char* names[4] = {"low-motion", "pan", "scene-change",
                                   "noise"};
    static const uint32_t targets[4] = {100000, 100000, 200000, 800000};
    RunResult rc[4];
    int s;

    g_enc_scratch = (uint8_t*)malloc(1u << 24);
    g_dec_scratch = (uint8_t*)malloc(1u << 24);
    CHECK(g_enc_scratch != NULL && g_dec_scratch != NULL);

    /* --- rate accuracy + buffer invariants, 128x96 --- */
    for (s = 0; s < 4; ++s) {
        double err;
        rc[s] = run_seq(s, 128, 96, targets[s], 28, 0, 30, -1, -1,
                        NULL, 0);
        err = rate_err(rc[s].total_bytes, targets[s]);
        printf("%s @%u: err %+.1f%% qp %d..%d psnr %.2f clamped %u\n",
               names[s], targets[s], err * 100.0, rc[s].qp_min,
               rc[s].qp_max, rc[s].psnr, rc[s].clamped_end);
        CHECK(rc[s].decode_fail == 0);
        CHECK(rc[s].stats_mismatch == 0);
        CHECK(rc[s].level_violation == 0);
        CHECK(err >= -0.10 && err <= 0.10);
        /* Feasible targets: the model is never overrun. */
        CHECK(rc[s].clamped_end == 0);
        CHECK(rc[s].qp_min >= 10 && rc[s].qp_max <= 45);
    }

    /* --- scene change: per-second trace stays on target across
     * the cut (frame 45, mid second 2) --- */
    for (s = 0; s < 3; ++s) {
        double sec_rate = (double)rc[2].sec_bytes[s] * 8.0;
        CHECK(sec_rate >= 200000.0 * 0.85 &&
              sec_rate <= 200000.0 * 1.15);
    }

    /* --- PSNR vs matched fixed-QP --- */
    {
        RunResult m = matched_fixed(1, 128, 96, rc[1].total_bytes, 10,
                                    40);
        printf("pan matched fixed: psnr %.2f (RC %+.2f dB)\n", m.psnr,
               rc[1].psnr - m.psnr);
        CHECK(rc[1].psnr >= m.psnr - 1.0);
    }
    {
        RunResult m = matched_fixed(2, 128, 96, rc[2].total_bytes, 10,
                                    40);
        printf("scene matched fixed: psnr %.2f (RC %+.2f dB)\n", m.psnr,
               rc[2].psnr - m.psnr);
        CHECK(rc[2].psnr >= m.psnr - 1.0);
    }
    {
        /* Noise is the known weak case for a causal controller:
         * per-picture complexity is nearly uncorrelated, so the
         * estimate chases noise. The gap is asserted with its own
         * wider bound and reported, not hidden. */
        RunResult m = matched_fixed(3, 128, 96, rc[3].total_bytes, 36,
                                    48);
        printf("noise matched fixed: psnr %.2f (RC %+.2f dB)\n", m.psnr,
               rc[3].psnr - m.psnr);
        CHECK(rc[3].psnr >= m.psnr - 1.6);
    }

    /* --- determinism: same input, same bytes --- */
    {
        RunResult a = run_seq(1, 128, 96, 100000, 28, 0, 30, -1, -1,
                              NULL, 1);
        RunResult b = run_seq(1, 128, 96, 100000, 28, 0, 30, -1, -1,
                              NULL, 1);
        CHECK(a.stream_len == b.stream_len);
        CHECK(a.stream_len == 0 ||
              memcmp(a.stream, b.stream, a.stream_len) == 0);
        free(a.stream);
        free(b.stream);
    }

    /* --- failure atomicity under RC: a too-small output span
     * leaves the controller untouched; the retried stream is
     * byte-identical to an uninterrupted run --- */
    {
        RunResult a = run_seq(1, 128, 96, 100000, 28, 0, 30, -1, -1,
                              NULL, 1);
        RunResult b = run_seq(1, 128, 96, 100000, 28, 0, 30, 10, -1,
                              NULL, 1);
        CHECK(b.stats_mismatch == 0);
        CHECK(a.stream_len == b.stream_len);
        CHECK(a.stream_len == 0 ||
              memcmp(a.stream, b.stream, a.stream_len) == 0);
        free(a.stream);
        free(b.stream);
    }

    /* --- request_keyframe under RC: the requested picture is an
     * IDR and the run still lands on target --- */
    {
        int seen = 0;
        RunResult r = run_seq(1, 128, 96, 100000, 28, 0, 30, -1, 40,
                              &seen, 0);
        double err = rate_err(r.total_bytes, 100000);
        CHECK(seen == 1);
        CHECK(r.decode_fail == 0);
        CHECK(err >= -0.15 && err <= 0.15);
    }

    /* --- all-IDR rate control (idr_interval 0) --- */
    {
        RunResult r = run_seq(1, 128, 96, 100000, 28, 0, 0, -1, -1,
                              NULL, 0);
        double err = rate_err(r.total_bytes, 100000);
        printf("pan all-IDR @100000: err %+.1f%%\n", err * 100.0);
        CHECK(r.decode_fail == 0);
        CHECK(err >= -0.10 && err <= 0.10);
    }

    /* --- QP ceiling: noise at an infeasible target degrades via
     * the ceiling, visibly (clamped bits > 0), and still lands
     * near the target because QP 51 nearly reaches it --- */
    {
        RunResult r = run_seq(3, 128, 96, 400000, 28, 51, 30, -1, -1,
                              NULL, 0);
        double err = rate_err(r.total_bytes, 400000);
        printf("noise ceiling @400000 max_qp 51: err %+.1f%% "
               "clamped %u qp_max %d\n",
               err * 100.0, r.clamped_end, r.qp_max);
        CHECK(r.decode_fail == 0);
        CHECK(r.qp_max == 51);
        CHECK(r.clamped_end > 0);
        CHECK(err >= 0.0 && err <= 0.25);
    }

    /* --- 320x240: pan scales, low-motion hits the QP floor --- */
    {
        RunResult r = run_seq(1, 320, 240, 625000, 28, 0, 30, -1, -1,
                              NULL, 0);
        double err = rate_err(r.total_bytes, 625000);
        printf("pan 320x240 @625000: err %+.1f%%\n", err * 100.0);
        CHECK(r.decode_fail == 0);
        CHECK(err >= -0.10 && err <= 0.10);
        CHECK(r.clamped_end == 0);
    }
    {
        /* At min_qp 10 this content cannot spend 625 kbit/s: the
         * honest outcome is an undershoot with the overflow side
         * of the clamp counter recording the unspendable bits. */
        RunResult r = run_seq(0, 320, 240, 625000, 28, 0, 30, -1, -1,
                              NULL, 0);
        double err = rate_err(r.total_bytes, 625000);
        printf("low-motion floor 320x240 @625000: err %+.1f%% "
               "clamped %u qp_min %d\n",
               err * 100.0, r.clamped_end, r.qp_min);
        CHECK(r.decode_fail == 0);
        CHECK(err <= -0.20);
        CHECK(r.clamped_end > 0);
        CHECK(r.qp_min == 10);
    }

    printf("checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
