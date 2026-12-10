/* SPDX-License-Identifier: MIT */
/* Standalone checks for the H.264 encoder's rate-control
 * lookahead (rinmedia_h264_encode.c, lookahead_frames > 0).
 * Verifies what the library promises: the config validation
 * surface (lookahead needs an active controller and is
 * bounded), the exact delay/drain semantics of the frame
 * queue (N queued calls, then one emission per call, flush
 * drains the tail in order, nothing lost or duplicated),
 * failure atomicity across the queue (a too-small span at an
 * emitting call queues nothing and emits nothing; the retried
 * stream is byte-identical), determinism, and the measured
 * quality claims of the slice: the causal controller's noise
 * gap narrows, a scene cut visible in the window is funded
 * out of the whole window instead of wrecking the recovery
 * second, VBR keeps its average, CRF gains from pricing each
 * picture at its own measured estimate, and CABAC + AQ
 * compose. Every emitted access unit is decoded with the
 * in-house decoder (itself held bit-exact against FFmpeg by
 * test_h264_decode; FFmpeg byte-exactness of lookahead
 * streams in both entropy modes was verified separately
 * during the slice). */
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

/* Sequence generators: the rcmodes corpus (0 low-motion,
 * 1 pan, 2 scene change at frame 45, 3 noise, 4 mixed,
 * 5 two-scene with a noise burst in the middle second). */
static void gen_frame(int seq, int f, int w, int h)
{
    int x, y;
    if (seq == 5) {
        int inner = (f >= 30 && f < 60) ? 3 : 0;
        gen_frame(inner, inner == 3 ? f - 30 : f, w, h);
        return;
    }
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
            case 4: {
                double fx = x - 1.0 * f;
                if (x < w / 2)
                    val = (int)(110 + 60 * sin(0.05 * fx) +
                                30 * cos(0.04 * y));
                else
                    val = (int)(128 + 70 * sin(0.31 * fx) *
                                          cos(0.23 * y) +
                                40 * sin(0.11 * (fx + y)));
                break;
            }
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
    long frame_bytes[NFRAMES];
    double psnr;
    double sec_psnr[3];
    int emitted;       /* pictures emitted (feed + flush) */
    int zero_feeds;    /* feed calls that only queued */
    int flush_emitted; /* pictures emitted by flush calls */
    uint32_t clamped_end;
    int decode_fail;
    uint8_t* stream;
    size_t stream_len;
} RunResult;

static RinMediaH264EncodeConfigV1 make_cfg(int w, int h)
{
    RinMediaH264EncodeConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = (uint32_t)w;
    cfg.height = (uint32_t)h;
    cfg.qp = 28;
    cfg.idr_interval = 30;
    return cfg;
}

/* mode: 0 fixed, 1 cbr, 2 crf, 3 vbr (as in test_h264_rcmodes).
 * Feeds nframes pictures, then flushes until the queue drains.
 * When fail_feed >= 0, that feed call is first attempted with a
 * tiny output span (which must fail atomically when it would
 * emit, and succeed as a pure queueing call when it would not)
 * and then retried with the full span. */
static RunResult run_seq(int seq, int w, int h, int mode,
                         uint32_t arg1, uint32_t arg2, uint32_t la,
                         uint32_t entropy, uint32_t aq, int nframes,
                         int fail_feed, int keep_stream)
{
    RunResult r;
    RinMediaH264EncodeConfigV1 cfg = make_cfg(w, h);
    RinMediaH264EncoderV1 enc;
    RinMediaH264DecodeConfigV1 dcfg;
    RinMediaH264DecoderV1* dec;
    double sse = 0.0, sec_sse[3] = {0, 0, 0};
    int f, rc, emitted = 0;
    memset(&r, 0, sizeof r);
    if (mode == 0) {
        cfg.qp = arg1;
    } else if (mode == 1) {
        cfg.target_bitrate = arg1;
        cfg.frame_rate = 30;
    } else if (mode == 2) {
        cfg.rc_mode = RIN_MEDIA_H264_RC_CRF;
        cfg.crf = arg1;
        cfg.max_bitrate = arg2;
        if (arg2 != 0u) cfg.frame_rate = 30;
    } else {
        cfg.rc_mode = RIN_MEDIA_H264_RC_VBR;
        cfg.target_bitrate = arg1;
        cfg.max_bitrate = arg2;
        cfg.frame_rate = 30;
    }
    cfg.lookahead_frames = la;
    cfg.entropy_mode = entropy;
    cfg.aq_strength = aq;
    if (!rin_media_h264_encode_config_valid(&cfg)) {
        r.decode_fail = 2;
        return r;
    }
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    if (rc != RIN_MEDIA_H264_ENCODE_OK) {
        r.decode_fail = 3;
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
        r.decode_fail = 4;
        free(dec);
        return r;
    }
    if (keep_stream)
        r.stream = (uint8_t*)malloc(1u << 22);
    for (f = 0; f < nframes; ++f) {
        size_t written = 0;
        int fed = 0;
        gen_frame(seq, f, w, h);
        if (f == fail_feed && f < (int)la) {
            /* A queueing call needs no output span at all: the
             * tiny-span attempt IS the feed (it queues the
             * frame and writes nothing). Feeding the frame a
             * second time would queue it twice. */
            rc = rin_media_h264_encode_frame(&enc, g_y, w, g_u,
                                             w / 2, g_v, w / 2,
                                             g_au, 8, &written);
            if (rc != RIN_MEDIA_H264_ENCODE_OK || written != 0)
                r.decode_fail = 8;
            fed = 1;
        } else if (f == fail_feed) {
            /* An emitting call with a tiny span fails
             * atomically: nothing queued, nothing written; the
             * real feed below then proceeds normally. */
            size_t w2 = 777;
            int rc2 = rin_media_h264_encode_frame(
                &enc, g_y, w, g_u, w / 2, g_v, w / 2, g_au, 8, &w2);
            if (rc2 != RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL ||
                w2 != 0)
                r.decode_fail = 8;
        }
        if (!fed) {
            rc = rin_media_h264_encode_frame(&enc, g_y, w, g_u,
                                             w / 2, g_v, w / 2,
                                             g_au, sizeof g_au,
                                             &written);
            if (rc != RIN_MEDIA_H264_ENCODE_OK) {
                r.decode_fail = 5;
                break;
            }
        }
        if (written == 0) {
            r.zero_feeds++;
            continue;
        }
        /* decode + score this emission against its source:
         * emission k is source frame k (order is preserved) */
        {
            RinMediaH264DecodedFrameV1 fr;
            long i;
            int ef = emitted;
            if (ef >= nframes) {
                r.decode_fail = 6;
                break;
            }
            r.frame_bytes[ef] = (long)written;
            r.total_bytes += (long)written;
            if (keep_stream && r.stream != NULL) {
                memcpy(r.stream + r.stream_len, g_au, written);
                r.stream_len += written;
            }
            {
                RinMediaH264EncodeStatsV1 st;
                st.struct_size = sizeof st;
                if (rin_media_h264_encode_stats(&enc, &st,
                                                sizeof st) ==
                    RIN_MEDIA_H264_ENCODE_OK)
                    r.clamped_end = st.rc_clamped_bits;
            }
            gen_frame(seq, ef, w, h);
            memset(&fr, 0, sizeof fr);
            rc = rin_media_h264_decode_access_unit(
                dec, g_au, written, g_yuv, sizeof g_yuv, &fr,
                sizeof fr);
            if (rc != RIN_MEDIA_H264_DECODE_OK ||
                !fr.picture_present) {
                r.decode_fail = 7;
                break;
            }
            for (i = 0; i < (long)w * h; ++i) {
                int d = (int)g_yuv[i] - (int)g_y[i];
                sse += (double)d * d;
                if (ef < 90) sec_sse[ef / 30] += (double)d * d;
            }
            emitted++;
        }
    }
    /* Drain: exactly the queued tail, one picture per call. */
    for (;;) {
        size_t written = 0;
        RinMediaH264DecodedFrameV1 fr;
        long i;
        int ef = emitted;
        rc = rin_media_h264_encode_flush(&enc, g_au, sizeof g_au,
                                         &written);
        if (rc != RIN_MEDIA_H264_ENCODE_OK) {
            r.decode_fail = 9;
            break;
        }
        if (written == 0) break;
        if (ef >= nframes) {
            r.decode_fail = 10;
            break;
        }
        r.flush_emitted++;
        r.frame_bytes[ef] = (long)written;
        r.total_bytes += (long)written;
        if (keep_stream && r.stream != NULL) {
            memcpy(r.stream + r.stream_len, g_au, written);
            r.stream_len += written;
        }
        gen_frame(seq, ef, w, h);
        memset(&fr, 0, sizeof fr);
        rc = rin_media_h264_decode_access_unit(
            dec, g_au, written, g_yuv, sizeof g_yuv, &fr,
            sizeof fr);
        if (rc != RIN_MEDIA_H264_DECODE_OK || !fr.picture_present) {
            r.decode_fail = 11;
            break;
        }
        for (i = 0; i < (long)w * h; ++i) {
            int d = (int)g_yuv[i] - (int)g_y[i];
            sse += (double)d * d;
            if (ef < 90) sec_sse[ef / 30] += (double)d * d;
        }
        emitted++;
    }
    r.emitted = emitted;
    {
        long npix = (long)w * h;
        int s;
        r.psnr = sse > 0 ? 10.0 * log10(255.0 * 255.0 *
                                        (double)(npix * nframes) /
                                        sse)
                         : 99.0;
        for (s = 0; s < 3; ++s)
            r.sec_psnr[s] =
                sec_sse[s] > 0
                    ? 10.0 * log10(255.0 * 255.0 *
                                   (double)(npix * 30) / sec_sse[s])
                    : 99.0;
    }
    free(dec);
    return r;
}

static double rate_of(long total_bytes)
{
    return (double)total_bytes * 8.0 / (NFRAMES / 30.0);
}

static long max_window_bits(const RunResult* r, int nframes)
{
    long best = 0, cur = 0;
    int f;
    for (f = 0; f < nframes; ++f) {
        cur += r->frame_bytes[f];
        if (f >= 30) cur -= r->frame_bytes[f - 30];
        if (cur > best) best = cur;
    }
    return best * 8;
}

int main(void)
{
    g_enc_scratch = (uint8_t*)malloc(1u << 26);
    g_dec_scratch = (uint8_t*)malloc(1u << 24);
    CHECK(g_enc_scratch != NULL && g_dec_scratch != NULL);

    /* --- config validation --- */
    {
        RinMediaH264EncodeConfigV1 c;
        c = make_cfg(128, 96);
        c.target_bitrate = 100000;
        c.frame_rate = 30;
        c.lookahead_frames = 10;
        CHECK(rin_media_h264_encode_config_valid(&c));
        c.lookahead_frames =
            RIN_MEDIA_H264_ENCODE_MAX_LOOKAHEAD_FRAMES;
        CHECK(rin_media_h264_encode_config_valid(&c));
        c.lookahead_frames =
            RIN_MEDIA_H264_ENCODE_MAX_LOOKAHEAD_FRAMES + 1;
        CHECK(!rin_media_h264_encode_config_valid(&c));
        /* Fixed QP has no controller to plan for. */
        c = make_cfg(128, 96);
        c.lookahead_frames = 10;
        CHECK(!rin_media_h264_encode_config_valid(&c));
        /* CRF and VBR carry controllers: valid. */
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_CRF;
        c.crf = 28000;
        c.lookahead_frames = 10;
        CHECK(rin_media_h264_encode_config_valid(&c));
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_VBR;
        c.target_bitrate = 150000;
        c.frame_rate = 30;
        c.lookahead_frames = 10;
        CHECK(rin_media_h264_encode_config_valid(&c));
        /* Scratch growth is exactly the queue: (la + 2) frames
         * plus (la + 1) records of 17 bytes, plus at most 7
         * alignment pad bytes (128x96 frame = 18432 bytes). */
        c = make_cfg(128, 96);
        c.target_bitrate = 100000;
        c.frame_rate = 30;
        {
            size_t s0 = rin_media_h264_encode_scratch_size(&c);
            size_t exact;
            c.lookahead_frames = 10;
            exact = s0 + 12u * 18432u + 11u * 17u;
            CHECK(rin_media_h264_encode_scratch_size(&c) >=
                  exact);
            CHECK(rin_media_h264_encode_scratch_size(&c) <=
                  exact + 7u);
        }
    }

    /* --- delay / drain semantics (CBR pan, la = 10) --- */
    {
        RunResult r = run_seq(1, 128, 96, 1, 100000, 0, 10, 0, 0,
                              NFRAMES, -1, 0);
        printf("delay: zero_feeds %d flush %d emitted %d psnr "
               "%.2f\n",
               r.zero_feeds, r.flush_emitted, r.emitted, r.psnr);
        CHECK(r.decode_fail == 0);
        CHECK(r.zero_feeds == 10);
        CHECK(r.flush_emitted == 10);
        CHECK(r.emitted == NFRAMES);
        CHECK(r.psnr >= 40.0);
    }
    /* --- a stream shorter than the window drains whole --- */
    {
        RunResult r = run_seq(1, 128, 96, 1, 100000, 0, 10, 0, 0,
                              5, -1, 0);
        printf("short: zero_feeds %d flush %d emitted %d\n",
               r.zero_feeds, r.flush_emitted, r.emitted);
        CHECK(r.decode_fail == 0);
        CHECK(r.zero_feeds == 5);
        CHECK(r.flush_emitted == 5);
        CHECK(r.emitted == 5);
    }
    /* --- flush with no lookahead is a no-op success --- */
    {
        RinMediaH264EncodeConfigV1 cfg = make_cfg(128, 96);
        RinMediaH264EncoderV1 enc;
        size_t written = 999;
        memset(&enc, 0, sizeof enc);
        CHECK(rin_media_h264_encode_init(
                  &enc, &cfg, g_enc_scratch,
                  rin_media_h264_encode_scratch_size(&cfg)) ==
              RIN_MEDIA_H264_ENCODE_OK);
        CHECK(rin_media_h264_encode_flush(&enc, g_au, sizeof g_au,
                                          &written) ==
              RIN_MEDIA_H264_ENCODE_OK);
        CHECK(written == 0);
    }
    /* --- determinism + failure atomicity across the queue --- */
    {
        RunResult a = run_seq(2, 128, 96, 1, 200000, 0, 10, 0, 0,
                              NFRAMES, -1, 1);
        RunResult b = run_seq(2, 128, 96, 1, 200000, 0, 10, 0, 0,
                              NFRAMES, -1, 1);
        /* fail_feed 3 lands in the queueing phase (pure queue,
         * tiny span is fine); fail_feed 40 lands on an emitting
         * call (must fail atomically and retry identically). */
        RunResult f1 = run_seq(2, 128, 96, 1, 200000, 0, 10, 0, 0,
                               NFRAMES, 3, 1);
        RunResult f2 = run_seq(2, 128, 96, 1, 200000, 0, 10, 0, 0,
                               NFRAMES, 40, 1);
        CHECK(a.decode_fail == 0 && b.decode_fail == 0 &&
              f1.decode_fail == 0 && f2.decode_fail == 0);
        CHECK(a.stream_len == b.stream_len);
        CHECK(a.stream_len == 0 ||
              memcmp(a.stream, b.stream, a.stream_len) == 0);
        CHECK(f1.stream_len == a.stream_len);
        CHECK(f1.stream_len == 0 ||
              memcmp(f1.stream, a.stream, a.stream_len) == 0);
        CHECK(f2.stream_len == a.stream_len);
        CHECK(f2.stream_len == 0 ||
              memcmp(f2.stream, a.stream, a.stream_len) == 0);
        free(a.stream);
        free(b.stream);
        free(f1.stream);
        free(f2.stream);
    }

    /* --- noise: the causal gap narrows, rate stays accurate --- */
    {
        RunResult off = run_seq(3, 128, 96, 1, 800000, 0, 0, 0, 0,
                                NFRAMES, -1, 0);
        RunResult la = run_seq(3, 128, 96, 1, 800000, 0, 10, 0, 0,
                               NFRAMES, -1, 0);
        double eoff = (rate_of(off.total_bytes) - 800000.0) / 800000.0;
        double ela = (rate_of(la.total_bytes) - 800000.0) / 800000.0;
        /* Matched fixed-QP for the lookahead run's byte total. */
        RunResult best;
        long bestd = -1;
        uint32_t qp;
        memset(&best, 0, sizeof best);
        for (qp = 36; qp <= 48; qp += 2) {
            RunResult m = run_seq(3, 128, 96, 0, qp, 0, 0, 0, 0,
                                  NFRAMES, -1, 0);
            long d = labs(m.total_bytes - la.total_bytes);
            if (bestd < 0 || d < bestd) {
                bestd = d;
                best = m;
            }
        }
        printf("noise: off psnr %.2f (err %+.1f%%), la10 psnr "
               "%.2f (err %+.1f%%), matched fixed %.2f -> gaps "
               "off %+.2f la %+.2f\n",
               off.psnr, eoff * 100.0, la.psnr, ela * 100.0,
               best.psnr, off.psnr - best.psnr,
               la.psnr - best.psnr);
        CHECK(off.decode_fail == 0 && la.decode_fail == 0);
        CHECK(eoff >= -0.10 && eoff <= 0.10);
        CHECK(ela >= -0.10 && ela <= 0.10);
        /* Slice-32 measurement: causal -1.41 dB, lookahead
         * -0.97 dB against matched fixed-QP. Slice 33 (the
         * startup seed, shared by both controllers) closed
         * most of what remained: causal -0.90 dB, lookahead
         * -0.65 dB. The old assertion that the causal gap
         * EXCEEDS 1.15 dB encoded the defect and is gone; the
         * lookahead margin over causal compressed from +0.44
         * to +0.25 dB because the causal controller had
         * further to climb, so its bound is +0.15. */
        CHECK(la.psnr >= off.psnr + 0.15);
        CHECK(la.psnr >= best.psnr - 0.85);
        CHECK(off.psnr >= best.psnr - 1.05);
    }

    /* --- scene change + two-scene: cut banking --- */
    {
        RunResult o2 = run_seq(2, 128, 96, 1, 200000, 0, 0, 0, 0,
                               NFRAMES, -1, 0);
        RunResult l2 = run_seq(2, 128, 96, 1, 200000, 0, 10, 0, 0,
                               NFRAMES, -1, 0);
        RunResult o5 = run_seq(5, 128, 96, 1, 200000, 0, 0, 0, 0,
                               NFRAMES, -1, 0);
        RunResult l5 = run_seq(5, 128, 96, 1, 200000, 0, 10, 0, 0,
                               NFRAMES, -1, 0);
        printf("scene: off [%.2f %.2f %.2f] la [%.2f %.2f %.2f]; "
               "two-scene off [%.2f %.2f %.2f] la [%.2f %.2f "
               "%.2f]\n",
               o2.sec_psnr[0], o2.sec_psnr[1], o2.sec_psnr[2],
               l2.sec_psnr[0], l2.sec_psnr[1], l2.sec_psnr[2],
               o5.sec_psnr[0], o5.sec_psnr[1], o5.sec_psnr[2],
               l5.sec_psnr[0], l5.sec_psnr[1], l5.sec_psnr[2]);
        CHECK(o2.decode_fail == 0 && l2.decode_fail == 0 &&
              o5.decode_fail == 0 && l5.decode_fail == 0);
        CHECK(l2.psnr >= o2.psnr);
        CHECK(l2.sec_psnr[1] >= o2.sec_psnr[1] - 0.1);
        CHECK(l2.sec_psnr[2] >= o2.sec_psnr[2] - 0.1);
        /* The burst second itself is target-infeasible (noise
         * at 200 kbit/s) and does not move; what the planner
         * fixes is the wrecked recovery second after it and
         * the total overshoot. Measured: +6.5 dB recovery,
         * +59% -> +49% rate. */
        CHECK(l5.sec_psnr[2] >= o5.sec_psnr[2] + 3.0);
        CHECK(l5.total_bytes < o5.total_bytes);
    }

    /* --- VBR: average accuracy improves, peak bound holds --- */
    {
        RunResult v = run_seq(2, 128, 96, 3, 150000, 300000, 10, 0,
                              0, NFRAMES, -1, 0);
        double err = (rate_of(v.total_bytes) - 150000.0) / 150000.0;
        printf("vbr la10 scene: rate %.0f (%+.1f%%) psnr %.2f "
               "maxwin %ld\n",
               rate_of(v.total_bytes), err * 100.0, v.psnr,
               max_window_bits(&v, NFRAMES));
        CHECK(v.decode_fail == 0);
        CHECK(err >= -0.125 && err <= 0.125);
        CHECK(max_window_bits(&v, NFRAMES) <=
              2 * 300000 + 300000 / 10);
    }

    /* --- CRF: pricing each picture at its own estimate --- */
    {
        RunResult op = run_seq(1, 128, 96, 2, 28000, 0, 0, 0, 0,
                               NFRAMES, -1, 0);
        RunResult lp = run_seq(1, 128, 96, 2, 28000, 0, 10, 0, 0,
                               NFRAMES, -1, 0);
        RunResult om = run_seq(4, 128, 96, 2, 28000, 0, 0, 0, 0,
                               NFRAMES, -1, 0);
        RunResult lm = run_seq(4, 128, 96, 2, 28000, 0, 10, 0, 0,
                               NFRAMES, -1, 0);
        printf("crf: pan off %.2f la %.2f; mixed off %.2f la "
               "%.2f\n",
               op.psnr, lp.psnr, om.psnr, lm.psnr);
        CHECK(op.decode_fail == 0 && lp.decode_fail == 0 &&
              om.decode_fail == 0 && lm.decode_fail == 0);
        /* Measured at the slice: pan +0.58 dB, mixed +0.50 dB
         * at comparable rates. */
        CHECK(lp.psnr >= op.psnr + 0.3);
        CHECK(lm.psnr >= om.psnr + 0.25);
    }

    /* --- CABAC + AQ composition under lookahead --- */
    {
        RunResult cb = run_seq(2, 128, 96, 1, 200000, 0, 10, 1, 0,
                               NFRAMES, -1, 0);
        RunResult ca = run_seq(2, 128, 96, 1, 200000, 0, 10, 1,
                               1000, NFRAMES, -1, 0);
        double e1 = (rate_of(cb.total_bytes) - 200000.0) / 200000.0;
        double e2 = (rate_of(ca.total_bytes) - 200000.0) / 200000.0;
        printf("cabac+la: err %+.1f%% psnr %.2f; cabac+la+aq: "
               "err %+.1f%% psnr %.2f\n",
               e1 * 100.0, cb.psnr, e2 * 100.0, ca.psnr);
        CHECK(cb.decode_fail == 0 && ca.decode_fail == 0);
        CHECK(e1 >= -0.10 && e1 <= 0.10);
        CHECK(e2 >= -0.10 && e2 <= 0.10);
        CHECK(cb.emitted == NFRAMES && ca.emitted == NFRAMES);
    }

    printf("checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
