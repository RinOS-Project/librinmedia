/* SPDX-License-Identifier: MIT */
/* Standalone checks for the H.264 encoder's slice-30 rate
 * control modes (rinmedia_h264_encode.c rc_mode): CRF
 * (constant quality) and VBR (average + peak cap), alongside
 * the legacy mode's validation surface. Verifies what the
 * library promises: the config validation matrix (invalid
 * combinations fail at config time, never silently
 * reinterpreted), CRF quality consistency across content with
 * a freely floating bitrate, CRF within-stream stability
 * across a complexity cliff where CBR collapses, VBR average
 * accuracy and peak (leaky-bucket) compliance, VBR's
 * equal-size advantage over CBR, graceful floor behaviour,
 * AQ composition, determinism, failure atomicity, and
 * decodability of every emitted access unit by the in-house
 * decoder. Legacy bit-identity is NOT re-asserted here: the
 * ratectl and encode suites pin it, and this slice's
 * development verified the pre/post stream hashes equal on
 * the whole corpus (see README). FFmpeg byte-exactness of
 * CRF/VBR streams was verified separately during the slice;
 * the in-house decoder is itself held bit-exact against
 * FFmpeg by test_h264_decode. */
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

/* Sequence generators (the ratectl corpus plus two): 0
 * low-motion, 1 pan, 2 scene change at frame 45, 3 noise,
 * 4 mixed gradient/texture pan, 5 two-scene (low-motion,
 * noise burst, low-motion; cuts at 30 and 60). */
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
    int qp_min, qp_max;
    uint32_t clamped_end;
    int stats_mismatch;
    int decode_fail;
    int mode_seen;       /* stats rc_mode of the last picture */
    uint32_t peak_seen;  /* stats rc_peak_bitrate */
    int32_t avg_err_end; /* stats rc_avg_error_bits (VBR) */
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

/* mode: 0 fixed, 1 cbr, 2 crf, 3 vbr. arg1: qp / target /
 * crf milli / average. arg2: max_bitrate (0 = default). */
static RunResult run_seq(int seq, int w, int h, int mode,
                         uint32_t arg1, uint32_t arg2, uint32_t aq,
                         int fail_at, int keep_stream)
{
    RunResult r;
    RinMediaH264EncodeConfigV1 cfg = make_cfg(w, h);
    RinMediaH264EncoderV1 enc;
    RinMediaH264DecodeConfigV1 dcfg;
    RinMediaH264DecoderV1* dec;
    double sse = 0.0, sec_sse[3] = {0, 0, 0};
    int f, rc;
    memset(&r, 0, sizeof r);
    r.qp_min = 99;
    r.qp_max = -1;
    r.mode_seen = -1;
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
    for (f = 0; f < NFRAMES; ++f) {
        size_t written = 0;
        RinMediaH264EncodeStatsV1 st;
        RinMediaH264DecodedFrameV1 fr;
        long i;
        gen_frame(seq, f, w, h);
        if (f == fail_at) {
            size_t w2 = 777;
            rc = rin_media_h264_encode_frame(&enc, g_y, w, g_u, w / 2,
                                             g_v, w / 2, g_au, 8, &w2);
            if (rc != RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL ||
                w2 != 0)
                r.stats_mismatch = 1;
        }
        rc = rin_media_h264_encode_frame(&enc, g_y, w, g_u, w / 2,
                                         g_v, w / 2, g_au,
                                         sizeof g_au, &written);
        if (rc != RIN_MEDIA_H264_ENCODE_OK) {
            r.decode_fail = 5;
            break;
        }
        r.total_bytes += (long)written;
        r.frame_bytes[f] = (long)written;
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
            r.clamped_end = st.rc_clamped_bits;
            r.mode_seen = (int)st.rc_mode;
            r.peak_seen = st.rc_peak_bitrate;
            r.avg_err_end = st.rc_avg_error_bits;
        }
        memset(&fr, 0, sizeof fr);
        rc = rin_media_h264_decode_access_unit(dec, g_au, written,
                                               g_yuv, sizeof g_yuv,
                                               &fr, sizeof fr);
        if (rc != RIN_MEDIA_H264_DECODE_OK || !fr.picture_present) {
            r.decode_fail = 6;
            break;
        }
        for (i = 0; i < (long)w * h; ++i) {
            int d = (int)g_yuv[i] - (int)g_y[i];
            sse += (double)d * d;
            sec_sse[f / 30] += (double)d * d;
        }
    }
    {
        long npix = (long)w * h;
        int s;
        r.psnr = sse > 0 ? 10.0 * log10(255.0 * 255.0 *
                                        (double)(npix * NFRAMES) /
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

/* Largest bits in any sliding one-second (30-frame) window. */
static long max_window_bits(const RunResult* r)
{
    long best = 0, cur = 0;
    int f;
    for (f = 0; f < NFRAMES; ++f) {
        cur += r->frame_bytes[f];
        if (f >= 30) cur -= r->frame_bytes[f - 30];
        if (cur > best) best = cur;
    }
    return best * 8;
}

static double rate_of(long total_bytes)
{
    return (double)total_bytes * 8.0 / (NFRAMES / 30.0);
}

static int cfg_valid(const RinMediaH264EncodeConfigV1* cfg)
{
    return rin_media_h264_encode_config_valid(cfg);
}

int main(void)
{
    static const char* names[6] = {"low-motion", "pan",
                                   "scene-change", "noise", "mixed",
                                   "two-scene"};
    int s;

    g_enc_scratch = (uint8_t*)malloc(1u << 24);
    g_dec_scratch = (uint8_t*)malloc(1u << 24);
    CHECK(g_enc_scratch != NULL && g_dec_scratch != NULL);

    /* --- config validation matrix --- */
    {
        RinMediaH264EncodeConfigV1 c;
        /* legacy: mode fields must stay at their defaults */
        c = make_cfg(128, 96);
        CHECK(cfg_valid(&c));
        c.crf = 28000;
        CHECK(!cfg_valid(&c));
        c = make_cfg(128, 96);
        c.max_bitrate = 100000;
        CHECK(!cfg_valid(&c));
        c = make_cfg(128, 96);
        c.rc_mode = 3;
        CHECK(!cfg_valid(&c));
        /* CRF: happy paths, capped and uncapped */
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_CRF;
        c.crf = 28000;
        CHECK(cfg_valid(&c));
        c.frame_rate = 30; /* uncapped CRF has no time base */
        CHECK(!cfg_valid(&c));
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_CRF;
        c.crf = 28000;
        c.max_bitrate = 200000;
        c.frame_rate = 30;
        CHECK(cfg_valid(&c));
        c.frame_rate = 0; /* capped CRF needs the time base */
        CHECK(!cfg_valid(&c));
        /* CRF: missing / out-of-range quality */
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_CRF;
        CHECK(!cfg_valid(&c)); /* crf 0 = unset */
        c.crf = 999;
        CHECK(!cfg_valid(&c));
        c.crf = 51001;
        CHECK(!cfg_valid(&c));
        c.crf = 1000;
        CHECK(cfg_valid(&c));
        c.crf = 51000;
        CHECK(cfg_valid(&c));
        /* CRF + a bitrate target is a contradiction */
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_CRF;
        c.crf = 28000;
        c.target_bitrate = 100000;
        c.frame_rate = 30;
        CHECK(!cfg_valid(&c));
        /* VBR: happy path + default peak */
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_VBR;
        c.target_bitrate = 150000;
        c.frame_rate = 30;
        CHECK(cfg_valid(&c));
        c.max_bitrate = 300000;
        CHECK(cfg_valid(&c));
        /* VBR: cap below the average is a config error */
        c.max_bitrate = 149999;
        CHECK(!cfg_valid(&c));
        c.max_bitrate = 150000; /* cap == average is legal */
        CHECK(cfg_valid(&c));
        /* VBR: the average is the mode's defining input */
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_VBR;
        c.frame_rate = 30;
        CHECK(!cfg_valid(&c));
        /* VBR: crf does not belong here */
        c.target_bitrate = 150000;
        c.crf = 28000;
        CHECK(!cfg_valid(&c));
        /* scratch size follows validity */
        c = make_cfg(128, 96);
        c.rc_mode = RIN_MEDIA_H264_RC_CRF;
        CHECK(rin_media_h264_encode_scratch_size(&c) == 0);
    }

    /* --- CRF consistency at crf 28 across the corpus --- */
    {
        RunResult crf[6], fx[6];
        double lo = 1e9, hi = -1e9, rlo = 1e9, rhi = -1e9;
        for (s = 0; s < 6; ++s) {
            crf[s] = run_seq(s, 128, 96, 2, 28000, 0, 0, -1, 0);
            fx[s] = run_seq(s, 128, 96, 0, 28, 0, 0, -1, 0);
            printf("crf28 %-12s rate %8.0f psnr %6.2f (fixed28 "
                   "%6.2f) qp %d..%d\n",
                   names[s], rate_of(crf[s].total_bytes), crf[s].psnr,
                   fx[s].psnr, crf[s].qp_min, crf[s].qp_max);
            CHECK(crf[s].decode_fail == 0);
            CHECK(crf[s].stats_mismatch == 0);
            CHECK(crf[s].mode_seen == 1);
            CHECK(crf[s].peak_seen == 0);
            CHECK(crf[s].clamped_end == 0);
            if (s < 5) {
                if (crf[s].psnr < lo) lo = crf[s].psnr;
                if (crf[s].psnr > hi) hi = crf[s].psnr;
                if (rate_of(crf[s].total_bytes) < rlo)
                    rlo = rate_of(crf[s].total_bytes);
                if (rate_of(crf[s].total_bytes) > rhi)
                    rhi = rate_of(crf[s].total_bytes);
                /* The type pricing (+2 inter) is the same trade
                 * the CBR controller makes; on stationary content
                 * CRF sits within 1.0 dB of flat fixed-QP at the
                 * crf value. */
                CHECK(crf[s].psnr >= fx[s].psnr - 1.0);
            }
        }
        printf("crf28 spread %.2f dB, rate ratio %.1fx\n", hi - lo,
               rhi / rlo);
        /* The spread is dominated by noise's intrinsic
         * distortion floor (33.8 dB even at 1.85 Mbit/s); the
         * claim is that it stays in the fixed-QP band while the
         * rate floats freely. */
        CHECK(hi - lo <= 9.0);
        CHECK(rhi / rlo >= 2.0);
        /* Within-stream: the two-scene stream's noise second
         * holds up where fixed QP sags and CBR collapses. */
        {
            RunResult cbr5 = run_seq(5, 128, 96, 1, 200000, 0, 0,
                                     -1, 0);
            printf("two-scene sec psnr: crf [%.2f %.2f %.2f] "
                   "fixed [%.2f %.2f %.2f] cbr [%.2f %.2f %.2f]\n",
                   crf[5].sec_psnr[0], crf[5].sec_psnr[1],
                   crf[5].sec_psnr[2], fx[5].sec_psnr[0],
                   fx[5].sec_psnr[1], fx[5].sec_psnr[2],
                   cbr5.sec_psnr[0], cbr5.sec_psnr[1],
                   cbr5.sec_psnr[2]);
            CHECK(crf[5].sec_psnr[0] >= 40.0);
            CHECK(crf[5].sec_psnr[1] >= 36.0);
            CHECK(crf[5].sec_psnr[2] >= 40.0);
            CHECK(crf[5].sec_psnr[1] >= fx[5].sec_psnr[1] + 2.0);
            CHECK(crf[5].sec_psnr[1] >= cbr5.sec_psnr[1] + 10.0);
            CHECK(crf[5].psnr >= fx[5].psnr + 2.0);
        }
    }

    /* --- CRF quality ordering: lower crf, more quality.
     * Bytes are asserted only between crf 20 and 28: at crf 36
     * the pan stream costs MORE than at 28 in BOTH modes (the
     * degraded reference trips the encoder's scene-cut rule
     * and worsens prediction -- fixed-QP 36 measures 15,810
     * bytes against fixed-28's 10,768), so byte monotonicity
     * across that cliff is not a property of any mode. What
     * must hold is that CRF tracks the fixed-QP encode at the
     * same value on stationary content. --- */
    {
        RunResult a = run_seq(1, 128, 96, 2, 20000, 0, 0, -1, 0);
        RunResult b = run_seq(1, 128, 96, 2, 28000, 0, 0, -1, 0);
        RunResult d = run_seq(1, 128, 96, 2, 36000, 0, 0, -1, 0);
        RunResult f36 = run_seq(1, 128, 96, 0, 36, 0, 0, -1, 0);
        printf("crf ordering pan: 20k %.2f/%ldB 28k %.2f/%ldB "
               "36k %.2f/%ldB (fixed36 %.2f/%ldB)\n",
               a.psnr, a.total_bytes, b.psnr, b.total_bytes, d.psnr,
               d.total_bytes, f36.psnr, f36.total_bytes);
        CHECK(a.decode_fail == 0 && b.decode_fail == 0 &&
              d.decode_fail == 0 && f36.decode_fail == 0);
        CHECK(a.total_bytes > b.total_bytes);
        CHECK(a.psnr > b.psnr && b.psnr > d.psnr);
        CHECK(d.psnr >= f36.psnr - 1.0 && d.psnr <= f36.psnr + 1.0);
        CHECK(d.total_bytes >= f36.total_bytes * 3 / 4 &&
              d.total_bytes <= f36.total_bytes * 5 / 4);
    }

    /* --- CRF peak cap: a non-binding cap is a no-op (byte
     * identical); a binding cap holds the leaky-bucket bound
     * and costs quality --- */
    {
        RunResult un = run_seq(1, 128, 96, 2, 16000, 0, 0, -1, 1);
        RunResult nb = run_seq(1, 128, 96, 2, 16000, 200000, 0, -1,
                               1);
        RunResult bd = run_seq(1, 128, 96, 2, 16000, 60000, 0, -1,
                               0);
        printf("crf cap: uncapped %ldB/%.2f, cap200k %ldB, "
               "cap60k %ldB/%.2f maxwin %ld clamped %u\n",
               un.total_bytes, un.psnr, nb.total_bytes,
               bd.total_bytes, bd.psnr, max_window_bits(&bd),
               bd.clamped_end);
        CHECK(un.decode_fail == 0 && nb.decode_fail == 0 &&
              bd.decode_fail == 0);
        CHECK(nb.stream_len == un.stream_len);
        CHECK(nb.stream_len == 0 ||
              memcmp(nb.stream, un.stream, un.stream_len) == 0);
        CHECK(nb.mode_seen == 1 && nb.peak_seen == 200000);
        /* Leaky-bucket bound: any one-second window <= peak +
         * capacity (capacity defaults to one second of peak). */
        CHECK(max_window_bits(&bd) <= 2 * 60000 + 60000 / 10);
        CHECK(bd.total_bytes < un.total_bytes);
        CHECK(bd.psnr < un.psnr);
        free(un.stream);
        free(nb.stream);
    }

    /* --- CRF determinism + failure atomicity --- */
    {
        RunResult a = run_seq(2, 128, 96, 2, 28000, 0, 0, -1, 1);
        RunResult b = run_seq(2, 128, 96, 2, 28000, 0, 0, -1, 1);
        RunResult f = run_seq(2, 128, 96, 2, 28000, 0, 0, 10, 1);
        CHECK(a.stream_len == b.stream_len);
        CHECK(a.stream_len == 0 ||
              memcmp(a.stream, b.stream, a.stream_len) == 0);
        CHECK(f.stats_mismatch == 0);
        CHECK(f.stream_len == a.stream_len);
        CHECK(f.stream_len == 0 ||
              memcmp(f.stream, a.stream, a.stream_len) == 0);
        free(a.stream);
        free(b.stream);
        free(f.stream);
    }

    /* --- VBR vs CBR at equal total size (scene-change, mixed;
     * average 150 kbit/s, peak 300 kbit/s) --- */
    {
        int seqs[2] = {2, 4};
        int i;
        for (i = 0; i < 2; ++i) {
            RunResult v = run_seq(seqs[i], 128, 96, 3, 150000,
                                  300000, 0, -1, 0);
            double err = (rate_of(v.total_bytes) - 150000.0) /
                         150000.0;
            uint32_t achieved =
                (uint32_t)(rate_of(v.total_bytes) + 0.5);
            RunResult c = run_seq(seqs[i], 128, 96, 1, achieved, 0,
                                  0, -1, 0);
            double vmin = v.sec_psnr[0], cmin = c.sec_psnr[0];
            int k;
            for (k = 1; k < 3; ++k) {
                if (v.sec_psnr[k] < vmin) vmin = v.sec_psnr[k];
                if (c.sec_psnr[k] < cmin) cmin = c.sec_psnr[k];
            }
            printf("vbr %-12s rate %.0f (%+.1f%%) psnr %.2f vs "
                   "cbr-eq %.2f; worst-sec %.2f vs %.2f; maxwin "
                   "%ld peak-seen %u avgerr %d\n",
                   names[seqs[i]], rate_of(v.total_bytes),
                   err * 100.0, v.psnr, c.psnr, vmin, cmin,
                   max_window_bits(&v), v.peak_seen, v.avg_err_end);
            CHECK(v.decode_fail == 0 && c.decode_fail == 0);
            CHECK(v.mode_seen == 2);
            CHECK(v.peak_seen == 300000);
            /* Average accuracy: the shared GOP equilibrium
             * undershoots this corpus (legacy CBR at 200k on
             * mixed lands -24%); VBR's cumulative correction
             * holds it inside +-12.5% here. */
            CHECK(err >= -0.125 && err <= 0.125);
            /* Peak: leaky-bucket bound, peak + capacity. */
            CHECK(max_window_bits(&v) <= 2 * 300000 + 300000 / 10);
            CHECK(v.psnr >= c.psnr + 0.2);
            CHECK(vmin >= cmin - 0.1);
        }
    }

    /* --- VBR floor: mixed at a 200 kbit/s average cannot be
     * spent at min_qp 10 (the whole GOP costs less); the
     * undershoot is reported by the average-error stat, not
     * hidden --- */
    {
        RunResult v = run_seq(4, 128, 96, 3, 200000, 400000, 0, -1,
                              0);
        double err = (rate_of(v.total_bytes) - 200000.0) / 200000.0;
        printf("vbr floor mixed: rate %.0f (%+.1f%%) qp_min %d "
               "avgerr %d\n",
               rate_of(v.total_bytes), err * 100.0, v.qp_min,
               v.avg_err_end);
        CHECK(v.decode_fail == 0);
        CHECK(err <= -0.15);
        CHECK(v.qp_min == 10);
        CHECK(v.avg_err_end < -10000);
    }

    /* --- VBR determinism --- */
    {
        RunResult a = run_seq(2, 128, 96, 3, 150000, 300000, 0, -1,
                              1);
        RunResult b = run_seq(2, 128, 96, 3, 150000, 300000, 0, -1,
                              1);
        CHECK(a.stream_len == b.stream_len);
        CHECK(a.stream_len == 0 ||
              memcmp(a.stream, b.stream, a.stream_len) == 0);
        free(a.stream);
        free(b.stream);
    }

    /* --- AQ composition: AQ on inside each new mode --- */
    {
        RunResult plain = run_seq(1, 128, 96, 2, 28000, 0, 0, -1,
                                  0);
        RunResult aq = run_seq(1, 128, 96, 2, 28000, 0, 1000, -1,
                               0);
        printf("crf+aq pan: %.2f (plain %.2f)\n", aq.psnr,
               plain.psnr);
        CHECK(aq.decode_fail == 0);
        CHECK(aq.psnr >= plain.psnr - 1.0);
    }
    {
        RunResult v = run_seq(2, 128, 96, 3, 150000, 300000, 1000,
                              -1, 0);
        double err = (rate_of(v.total_bytes) - 150000.0) / 150000.0;
        printf("vbr+aq scene: rate %.0f (%+.1f%%) psnr %.2f\n",
               rate_of(v.total_bytes), err * 100.0, v.psnr);
        CHECK(v.decode_fail == 0);
        CHECK(err >= -0.13 && err <= 0.13);
    }

    printf("checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
