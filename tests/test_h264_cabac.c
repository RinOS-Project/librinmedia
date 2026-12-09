/* SPDX-License-Identifier: MIT */
/* Standalone checks for H.264 CABAC entropy coding (slice 31):
 * the encoder's CABAC mode (entropy_mode = 1, Main profile) and
 * the decoder's CABAC path. Verifies what the library promises:
 *  - config discipline: entropy_mode is an appended field under
 *    the struct_size rule; values above 1 are invalid; CAVLC
 *    (mode 0) signalling is unchanged (Baseline SPS), CABAC
 *    signals Main profile + entropy_coding_mode_flag.
 *  - every CABAC access unit decodes with the in-house decoder
 *    and the decoder's output equals the encoder's reconstruction
 *    bit-for-bit on every frame (the strongest in-suite check;
 *    the same streams are additionally written to the optional
 *    output directory for the developer's three-way FFmpeg
 *    comparison, and test_h264_decode holds the decoder
 *    bit-exact against FFmpeg for the CAVLC path).
 *  - composition: fixed QP across the corpus, forced intra modes,
 *    all-intra streams, AQ (incl. a QP-chain stress content), and
 *    the CBR / VBR / CRF rate controllers in CABAC mode.
 *  - gains: CABAC byte counts below CAVLC at matched fixed QP on
 *    every corpus content, with PSNR at matched bits reported.
 *  - the MP4 mux path carries CABAC streams (avcC from the Main
 *    SPS), and the muxed samples decode identically.
 *  - robustness: truncations of a small CABAC stream at every
 *    byte fail typed, and single-bit flips never crash (the
 *    ASan/UBSan build is the memory-safety evidence). */
#include "rinmedia_demux.h"
#include "rinmedia_h264_decode.h"
#include "rinmedia_h264_encode.h"
#include "rinmedia_mp4_mux.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks = 0;
static int failures = 0;

#define CHECK(cond)                                                    \
    do {                                                               \
        ++checks;                                                      \
        if (!(cond)) {                                                 \
            ++failures;                                                \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
        }                                                              \
    } while (0)

#define W 128
#define H 96
#define MAXFRAMES 90

static uint8_t g_y[W * H], g_u[W * H / 4], g_v[W * H / 4];
static uint8_t g_au[1 << 22];
static uint8_t g_yuv[W * H * 3 / 2];
static uint8_t* g_enc_scratch;
static uint8_t* g_dec_scratch;

/* Sequence generators (the rate-control suite's corpus).
 * 0: low motion, 1: pan, 2: scene change at frame 45,
 * 3: translating hash noise. */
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
                s ^= s >> 7;
                s *= 2654435761u;
                s ^= s >> 11;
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

/* QP-chain stress content (the AQ suite's pattern): each
 * macroblock row runs busy pan texture, static fine texture,
 * smooth gradient and constant columns, so consecutive MBs in a
 * P picture alternate coded-at-extreme-offset and skip-inheriting
 * states. Static in time: after the first picture the P pictures
 * are skip/coded mixes at chain QPs driven by the AQ offsets. */
static void gen_chain(int f)
{
    int x, y;
    (void)f;
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x) {
            int val;
            if (x < 32) {
                double fx = x - 1.25 * 3, fy = y - 0.5 * 3;
                val = (int)(128 + 80 * sin(0.09 * fx) +
                            40 * cos(0.13 * fy));
            } else if (x < 64) {
                uint32_t s = (uint32_t)(x * 73 + y * 149 + x * y);
                s ^= s >> 7;
                s *= 2654435761u;
                s ^= s >> 11;
                val = (int)((s >> 24) & 63) + 96;
            } else if (x < 96) {
                val = 100 + x / 2 + y / 4;
            } else {
                val = 128;
            }
            g_y[y * W + x] =
                (uint8_t)(val < 0 ? 0 : val > 255 ? 255 : val);
        }
    memset(g_u, 110, sizeof g_u);
    memset(g_v, 140, sizeof g_v);
}

typedef struct CabRun {
    long total_bytes;
    double psnr; /* luma vs source */
    int decode_fail;
    int recon_mismatch;
    uint32_t clamped_end;
    int level_violation;
    uint8_t* stream;
    size_t stream_len;
    uint8_t* yuv;
    size_t yuv_len;
} CabRun;

static RinMediaH264EncodeConfigV1 make_cfg(uint32_t qp,
                                           uint32_t entropy)
{
    RinMediaH264EncodeConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = W;
    cfg.height = H;
    cfg.qp = qp;
    cfg.idr_interval = 10;
    cfg.entropy_mode = entropy;
    return cfg;
}

/* Encode nframes of `seq` (seq 4 = chain content) under cfg,
 * decoding every access unit with the in-house decoder and
 * checking per-frame reconstruction equality. */
static CabRun run_cab(const RinMediaH264EncodeConfigV1* cfg_in,
                      int seq, int nframes, int keep_stream)
{
    CabRun r;
    RinMediaH264EncodeConfigV1 cfg = *cfg_in;
    RinMediaH264EncoderV1 enc;
    RinMediaH264DecodeConfigV1 dcfg;
    RinMediaH264DecoderV1* dec;
    double sse = 0.0;
    int f, rc;
    memset(&r, 0, sizeof r);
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
    dcfg.max_width = W;
    dcfg.max_height = H;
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
    if (keep_stream) {
        r.stream = (uint8_t*)malloc(1u << 22);
        r.yuv = (uint8_t*)malloc((size_t)W * H * 3 / 2 * MAXFRAMES);
    }
    for (f = 0; f < nframes; ++f) {
        size_t written = 0;
        RinMediaH264EncodeStatsV1 st;
        RinMediaH264DecodedFrameV1 fr;
        long i;
        if (seq == 4)
            gen_chain(f);
        else
            gen_frame(seq, f, W, H);
        rc = rin_media_h264_encode_frame(&enc, g_y, W, g_u, W / 2, g_v,
                                         W / 2, g_au, sizeof g_au,
                                         &written);
        if (rc != RIN_MEDIA_H264_ENCODE_OK) {
            r.decode_fail = 1;
            break;
        }
        r.total_bytes += (long)written;
        if (keep_stream && r.stream != NULL) {
            memcpy(r.stream + r.stream_len, g_au, written);
            r.stream_len += written;
        }
        st.struct_size = sizeof st;
        if (rin_media_h264_encode_stats(&enc, &st, sizeof st) ==
            RIN_MEDIA_H264_ENCODE_OK) {
            if (st.rc_enabled != 0u) {
                if (st.rc_buffer_level_bits < 0 ||
                    (uint32_t)st.rc_buffer_level_bits >
                        st.rc_buffer_capacity_bits)
                    r.level_violation = 1;
                r.clamped_end = st.rc_clamped_bits;
            }
        }
        memset(&fr, 0, sizeof fr);
        rc = rin_media_h264_decode_access_unit(dec, g_au, written,
                                               g_yuv, sizeof g_yuv,
                                               &fr, sizeof fr);
        if (rc != RIN_MEDIA_H264_DECODE_OK || !fr.picture_present) {
            r.decode_fail = 1;
            break;
        }
        if (memcmp(g_yuv, enc.ref_y, W * H) != 0 ||
            memcmp(g_yuv + W * H, enc.ref_u, W * H / 4) != 0 ||
            memcmp(g_yuv + W * H * 5 / 4, enc.ref_v, W * H / 4) != 0)
            r.recon_mismatch = 1;
        if (keep_stream && r.yuv != NULL) {
            memcpy(r.yuv + r.yuv_len, g_yuv, (size_t)W * H * 3 / 2);
            r.yuv_len += (size_t)W * H * 3 / 2;
        }
        for (i = 0; i < (long)W * H; ++i) {
            int dd = (int)g_yuv[i] - (int)g_y[i];
            sse += (double)dd * dd;
        }
    }
    r.psnr = sse > 0 ? 10.0 * log10(255.0 * 255.0 *
                                    (double)((long)W * H * nframes) /
                                    sse)
                     : 99.0;
    free(dec);
    return r;
}

static void check_run(const char* name, const CabRun* r)
{
    if (r->decode_fail || r->recon_mismatch || r->level_violation)
        printf("run %s: decode_fail=%d recon=%d level=%d\n", name,
               r->decode_fail, r->recon_mismatch, r->level_violation);
    CHECK(!r->decode_fail);
    CHECK(!r->recon_mismatch);
    CHECK(!r->level_violation);
}

/* Find the first NAL of `type` in an Annex B buffer; returns its
 * header offset or -1. */
static long find_nal(const uint8_t* s, size_t n, int type)
{
    size_t i;
    for (i = 0; i + 3 < n; ++i) {
        if (s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 1 &&
            (s[i + 3] & 31) == type)
            return (long)i + 3;
        if (i + 4 < n && s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 0 &&
            s[i + 3] == 1 && (s[i + 4] & 31) == type)
            return (long)i + 4;
    }
    return -1;
}

typedef struct BitWalk {
    const uint8_t* buf;
    int pos;
} BitWalk;

static int bw_bit(BitWalk* w)
{
    int b = (w->buf[w->pos >> 3] >> (7 - (w->pos & 7))) & 1;
    w->pos++;
    return b;
}

static uint32_t bw_ue(BitWalk* w)
{
    int zeros = 0, k;
    uint32_t v = 0;
    while (bw_bit(w) == 0) zeros++;
    for (k = 0; k < zeros; ++k) v = (v << 1) | (uint32_t)bw_bit(w);
    return ((1u << zeros) - 1u) + v;
}

/* Minimal Exp-Golomb walk over an RBSP to the PPS entropy flag:
 * ue(pps_id), ue(sps_id), then the flag bit. The input is the PPS
 * NAL payload (header byte included). */
static int pps_entropy_flag(const uint8_t* nal, size_t n)
{
    /* strip emulation prevention */
    uint8_t buf[64];
    size_t m = 0, i;
    int z = 0;
    BitWalk w;
    for (i = 1; i < n && m < sizeof buf; ++i) {
        uint8_t v = nal[i];
        if (z >= 2 && v == 3) {
            z = 0;
            continue;
        }
        buf[m++] = v;
        z = v == 0 ? z + 1 : 0;
    }
    w.buf = buf;
    w.pos = 0;
    (void)bw_ue(&w);
    (void)bw_ue(&w);
    return bw_bit(&w);
}

static void test_config(void)
{
    RinMediaH264EncodeConfigV1 cfg = make_cfg(28, 0);
    CHECK(rin_media_h264_encode_config_valid(&cfg));
    cfg = make_cfg(28, 1);
    CHECK(rin_media_h264_encode_config_valid(&cfg));
    cfg = make_cfg(28, 2);
    CHECK(!rin_media_h264_encode_config_valid(&cfg));
    /* A pre-slice-31 header (struct without entropy_mode) is
     * rejected by the struct_size rule. */
    cfg = make_cfg(28, 1);
    cfg.struct_size = sizeof cfg - sizeof(uint32_t);
    CHECK(!rin_media_h264_encode_config_valid(&cfg));
    /* RC validation is unchanged in CABAC mode. */
    cfg = make_cfg(28, 1);
    cfg.rc_mode = 1;
    cfg.crf = 28000;
    cfg.target_bitrate = 100000; /* CRF + target: invalid */
    CHECK(!rin_media_h264_encode_config_valid(&cfg));
    cfg = make_cfg(28, 1);
    cfg.rc_mode = 2; /* VBR without target/fps: invalid */
    CHECK(!rin_media_h264_encode_config_valid(&cfg));
}

static void test_signalling(void)
{
    int mode;
    for (mode = 0; mode <= 1; ++mode) {
        RinMediaH264EncodeConfigV1 cfg = make_cfg(28, (uint32_t)mode);
        CabRun r = run_cab(&cfg, 1, 1, 1);
        long sps, pps;
        CHECK(!r.decode_fail);
        if (r.stream == NULL) continue;
        sps = find_nal(r.stream, r.stream_len, 7);
        pps = find_nal(r.stream, r.stream_len, 8);
        CHECK(sps >= 0 && pps >= 0);
        if (sps >= 0)
            CHECK(r.stream[sps + 1] == (mode ? 77 : 66));
        if (pps >= 0)
            CHECK(pps_entropy_flag(r.stream + pps,
                                   r.stream_len - (size_t)pps) == mode);
        free(r.stream);
        free(r.yuv);
    }
}

static void test_roundtrips(void)
{
    static const struct {
        int seq;
        uint32_t qp;
    } fixed[] = {{0, 28}, {1, 28}, {2, 28}, {3, 28}, {1, 20},
                     {1, 36}, {1, 44}, {0, 36}, {3, 36}};
    size_t i;
    for (i = 0; i < sizeof fixed / sizeof fixed[0]; ++i) {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(fixed[i].qp, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun r = run_cab(&cfg, fixed[i].seq, 30, 0);
        check_run("fixed", &r);
    }
    /* Forced intra modes and all-intra streams. */
    {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun r;
        cfg.intra_mode = 1;
        r = run_cab(&cfg, 0, 30, 0);
        check_run("force16", &r);
        cfg = make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        cfg.intra_mode = 2;
        r = run_cab(&cfg, 1, 30, 0);
        check_run("force4", &r);
        cfg = make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        cfg.idr_interval = 1;
        r = run_cab(&cfg, 1, 12, 0);
        check_run("all-intra", &r);
    }
    /* AQ, including the chain-stress content at full strength. */
    {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun r;
        cfg.aq_strength = 2000;
        r = run_cab(&cfg, 1, 30, 0);
        check_run("aq-pan", &r);
        cfg = make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        cfg.aq_strength = 2000;
        r = run_cab(&cfg, 4, 16, 0);
        check_run("aq-chain", &r);
        cfg = make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        cfg.aq_strength = 1000;
        r = run_cab(&cfg, 3, 30, 0);
        check_run("aq-noise", &r);
    }
    /* Determinism: same input, same bytes. */
    {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun a = run_cab(&cfg, 1, 30, 1);
        CabRun b = run_cab(&cfg, 1, 30, 1);
        CHECK(a.stream_len == b.stream_len);
        if (a.stream_len == b.stream_len)
            CHECK(memcmp(a.stream, b.stream, a.stream_len) == 0);
        free(a.stream);
        free(a.yuv);
        free(b.stream);
        free(b.yuv);
    }
}

static void test_rate_control(void)
{
    /* CBR in CABAC mode: the controller reads emitted bits, so
     * the slice-21 accuracy carries. Feasible targets asserted
     * within +-10% over 90 frames; the noise target at 200 kbit/s
     * is infeasible at the QP ceiling and must degrade with the
     * clamped-bits counter as evidence, never silently. */
    static const struct {
        int seq;
        uint32_t target;
        int feasible;
    } cbr[] = {{0, 100000, 1}, {1, 100000, 1}, {2, 200000, 1},
               {3, 200000, 0}};
    size_t i;
    for (i = 0; i < sizeof cbr / sizeof cbr[0]; ++i) {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun r;
        double achieved, err;
        cfg.target_bitrate = cbr[i].target;
        cfg.frame_rate = 30;
        r = run_cab(&cfg, cbr[i].seq, 90, 0);
        check_run("cbr-cabac", &r);
        achieved = (double)r.total_bytes * 8.0 * 30.0 / 90.0;
        err = (achieved - (double)cbr[i].target) /
              (double)cbr[i].target;
        printf("cbr seq=%d target=%u achieved=%.0f err=%+.1f%% "
               "clamped=%u\n",
               cbr[i].seq, cbr[i].target, achieved, err * 100.0,
               r.clamped_end);
        if (cbr[i].feasible)
            CHECK(err > -0.10 && err < 0.10);
        else
            CHECK(r.clamped_end > 0);
    }
    /* CRF: rate follows content difficulty; quality holds. */
    {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun easy, hard;
        cfg.rc_mode = 1;
        cfg.crf = 28000;
        easy = run_cab(&cfg, 0, 30, 0);
        check_run("crf-easy", &easy);
        hard = run_cab(&cfg, 3, 30, 0);
        check_run("crf-hard", &hard);
        printf("crf28 bytes low=%ld noise=%ld psnr low=%.2f "
               "noise=%.2f\n",
               easy.total_bytes, hard.total_bytes, easy.psnr,
               hard.psnr);
        CHECK(hard.total_bytes > easy.total_bytes * 4);
    }
    /* VBR: average held near target with a peak cap. */
    {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun r;
        double achieved, err;
        cfg.rc_mode = 2;
        cfg.target_bitrate = 150000;
        cfg.max_bitrate = 300000;
        cfg.frame_rate = 30;
        r = run_cab(&cfg, 2, 90, 0);
        check_run("vbr-cabac", &r);
        achieved = (double)r.total_bytes * 8.0 * 30.0 / 90.0;
        err = (achieved - 150000.0) / 150000.0;
        printf("vbr scene achieved=%.0f err=%+.1f%%\n", achieved,
               err * 100.0);
        CHECK(err > -0.125 && err < 0.125);
    }
    /* RC + AQ together in CABAC mode. */
    {
        RinMediaH264EncodeConfigV1 cfg =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun r;
        cfg.target_bitrate = 120000;
        cfg.frame_rate = 30;
        cfg.aq_strength = 1500;
        r = run_cab(&cfg, 1, 90, 0);
        check_run("cbr-aq-cabac", &r);
    }
}

static void test_gains(void)
{
    static const char* names[] = {"low-motion", "pan", "scene-change",
                                  "noise"};
    static const uint32_t qps[] = {28, 36};
    size_t qi;
    int seq;
    for (qi = 0; qi < sizeof qps / sizeof qps[0]; ++qi) {
        for (seq = 0; seq < 4; ++seq) {
            RinMediaH264EncodeConfigV1 cc =
                make_cfg(qps[qi], RIN_MEDIA_H264_ENTROPY_CAVLC);
            RinMediaH264EncodeConfigV1 cb =
                make_cfg(qps[qi], RIN_MEDIA_H264_ENTROPY_CABAC);
            /* seq 2's cut lands at frame 45: run 60 frames so the
             * scene change is actually in the measured span. */
            int nf = seq == 2 ? 60 : 30;
            CabRun a = run_cab(&cc, seq, nf, 0);
            CabRun b = run_cab(&cb, seq, nf, 0);
            double saved = 100.0 * (double)(a.total_bytes - b.total_bytes) /
                           (double)a.total_bytes;
            printf("gain qp=%u %-12s cavlc=%ld cabac=%ld saved=%.1f%%\n",
                   qps[qi], names[seq], a.total_bytes, b.total_bytes,
                   saved);
            CHECK(!a.decode_fail && !b.decode_fail);
            CHECK(b.total_bytes < a.total_bytes);
        }
        /* All-intra: the largest expected gain. */
        {
            RinMediaH264EncodeConfigV1 cc =
                make_cfg(qps[qi], RIN_MEDIA_H264_ENTROPY_CAVLC);
            RinMediaH264EncodeConfigV1 cb =
                make_cfg(qps[qi], RIN_MEDIA_H264_ENTROPY_CABAC);
            CabRun a, b;
            double saved;
            cc.idr_interval = 1;
            cb.idr_interval = 1;
            a = run_cab(&cc, 1, 12, 0);
            b = run_cab(&cb, 1, 12, 0);
            saved = 100.0 * (double)(a.total_bytes - b.total_bytes) /
                    (double)a.total_bytes;
            printf("gain qp=%u %-12s cavlc=%ld cabac=%ld saved=%.1f%%\n",
                   qps[qi], "all-intra", a.total_bytes, b.total_bytes,
                   saved);
            CHECK(b.total_bytes < a.total_bytes);
        }
    }
    /* PSNR at matched bits (pan, QP 28 CABAC as the anchor): the
     * CAVLC encode whose byte count is closest must not beat the
     * CABAC encode's PSNR by more than the redistribution
     * tolerance. */
    {
        RinMediaH264EncodeConfigV1 cb =
            make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
        CabRun anchor = run_cab(&cb, 1, 30, 0);
        CabRun best;
        long best_diff = -1;
        uint32_t qp;
        memset(&best, 0, sizeof best);
        for (qp = 20; qp <= 44; qp += 2) {
            RinMediaH264EncodeConfigV1 cc =
                make_cfg(qp, RIN_MEDIA_H264_ENTROPY_CAVLC);
            CabRun r = run_cab(&cc, 1, 30, 0);
            long diff = r.total_bytes > anchor.total_bytes
                            ? r.total_bytes - anchor.total_bytes
                            : anchor.total_bytes - r.total_bytes;
            if (best_diff < 0 || diff < best_diff) {
                best_diff = diff;
                best = r;
            }
        }
        printf("matched-bits pan: cabac qp28 %ld B psnr %.2f; cavlc "
               "%ld B psnr %.2f\n",
               anchor.total_bytes, anchor.psnr, best.total_bytes,
               best.psnr);
        CHECK(anchor.psnr >= best.psnr - 0.5);
    }
}

/* Mux a short CABAC stream and decode the samples back through
 * the demuxer + avcC-configured decoder; frames must equal the
 * direct Annex B decode. */
static void test_mp4(void)
{
    enum { FRAMES = 10, TIMESCALE = 90000, FDUR = 3000 };
    static uint8_t file_buf[1 << 20];
    static uint8_t sample_buf[1 << 20];
    static uint8_t mscratch[1 << 20];
    RinMediaH264EncodeConfigV1 cfg =
        make_cfg(28, RIN_MEDIA_H264_ENTROPY_CABAC);
    CabRun r = run_cab(&cfg, 1, FRAMES, 1);
    RinMediaMp4MuxConfigV1 mcfg;
    RinMediaMp4MuxV1 mux;
    size_t file_size = 0;
    int rc, f;
    CHECK(!r.decode_fail && r.stream != NULL);
    if (r.stream == NULL) return;
    memset(&mcfg, 0, sizeof mcfg);
    mcfg.struct_size = sizeof mcfg;
    mcfg.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
    mcfg.time_scale = TIMESCALE;
    mcfg.width = W;
    mcfg.height = H;
    memset(&mux, 0, sizeof mux);
    rc = rin_media_mp4_mux_init(&mux, &mcfg, mscratch,
                                rin_media_mp4_mux_scratch_size(&mcfg));
    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
    {
        /* Feed the kept stream AU by AU, concatenating the
         * converted samples into the blob the finish call takes. */
        static uint8_t blob[1 << 20];
        size_t blob_size = 0, pos = 0;
        for (f = 0; f < FRAMES; ++f) {
            size_t i = pos, au_end = r.stream_len;
            int slices = 0;
            while (i + 3 < r.stream_len) {
                if (r.stream[i] == 0 && r.stream[i + 1] == 0 &&
                    r.stream[i + 2] == 1) {
                    int t = r.stream[i + 3] & 31;
                    if (t == 1 || t == 5) {
                        if (++slices == 2) {
                            au_end = i;
                            break;
                        }
                    }
                    i += 3;
                } else
                    i++;
            }
            {
                size_t ss = 0;
                rc = rin_media_mp4_mux_add_access_unit(
                    &mux, r.stream + pos, au_end - pos, FDUR,
                    f == 0 ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME : 0,
                    sample_buf, sizeof sample_buf, &ss);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                memcpy(blob + blob_size, sample_buf, ss);
                blob_size += ss;
            }
            pos = au_end;
        }
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file_buf,
                                      sizeof file_buf, &file_size);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
    }
    {
        RinMediaDemuxInfoV1 info;
        RinMediaDemuxPacketTableV1 table;
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
        rc = rin_media_container_inspect(file_buf, file_size, &info,
                                         sizeof info);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        CHECK(info.track_count == 1u);
        if (info.track_count == 1u) {
            const uint8_t* avcc = info.tracks[0].extradata;
            CHECK(info.tracks[0].extradata_size > 8u);
            /* avcC: version 1, then the SPS profile byte: Main. */
            CHECK(avcc[0] == 1u);
            CHECK(avcc[1] == 77u);
            /* Decode the muxed samples and compare pictures. */
            memset(&table, 0, sizeof table);
            table.struct_size = sizeof table;
            table.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_index_packets(
                file_buf, file_size, &info, sizeof info, &table,
                sizeof table);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            CHECK(table.packet_count == FRAMES);
            if (table.packet_count == FRAMES) {
                RinMediaH264DecodeConfigV1 dcfg;
                RinMediaH264DecoderV1 dec;
                int nalsz = 0;
                uint32_t k;
                memset(&dcfg, 0, sizeof dcfg);
                dcfg.struct_size = sizeof dcfg;
                dcfg.abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
                dcfg.max_width = W;
                dcfg.max_height = H;
                memset(&dec, 0, sizeof dec);
                CHECK(rin_media_h264_decode_init(
                          &dec, &dcfg, g_dec_scratch,
                          rin_media_h264_decode_scratch_size(&dcfg)) ==
                      RIN_MEDIA_H264_DECODE_OK);
                CHECK(rin_media_h264_decode_configure_avcc(
                          &dec, avcc, info.tracks[0].extradata_size,
                          &nalsz) == RIN_MEDIA_H264_DECODE_OK);
                CHECK(nalsz == 4);
                for (k = 0; k < table.packet_count; ++k) {
                    /* Convert the length-prefixed sample to an
                     * Annex B AU and decode it. */
                    const uint8_t* s =
                        file_buf + table.packets[k].byte_offset;
                    size_t sn = table.packets[k].byte_size, sp = 0;
                    static uint8_t au[1 << 20];
                    size_t an = 0;
                    RinMediaH264DecodedFrameV1 fr;
                    while (sp + 4 <= sn) {
                        uint32_t nl = ((uint32_t)s[sp] << 24) |
                                      ((uint32_t)s[sp + 1] << 16) |
                                      ((uint32_t)s[sp + 2] << 8) |
                                      (uint32_t)s[sp + 3];
                        sp += 4;
                        if (sp + nl > sn) break;
                        au[an++] = 0;
                        au[an++] = 0;
                        au[an++] = 0;
                        au[an++] = 1;
                        memcpy(au + an, s + sp, nl);
                        an += nl;
                        sp += nl;
                    }
                    memset(&fr, 0, sizeof fr);
                    rc = rin_media_h264_decode_access_unit(
                        &dec, au, an, g_yuv, sizeof g_yuv, &fr,
                        sizeof fr);
                    CHECK(rc == RIN_MEDIA_H264_DECODE_OK &&
                          fr.picture_present);
                    if (rc == RIN_MEDIA_H264_DECODE_OK &&
                        r.yuv != NULL)
                        CHECK(memcmp(g_yuv,
                                     r.yuv + (size_t)k * W * H * 3 / 2,
                                     (size_t)W * H * 3 / 2) == 0);
                }
            }
        }
    }
    free(r.stream);
    free(r.yuv);
}

/* Truncations at every byte of a small all-IDR CABAC stream must
 * fail typed (never OK, never crash); single-bit flips must
 * return a defined status. Fresh decoder per case: every AU is
 * an independent IDR. */
static void test_fuzz(void)
{
    enum { FW = 64, FH = 48 };
    RinMediaH264EncodeConfigV1 cfg;
    RinMediaH264EncoderV1 enc;
    static uint8_t stream[1 << 16];
    static uint8_t au[1 << 16];
    size_t stream_len = 0, au_len = 0, cut;
    int rc, f;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = FW;
    cfg.height = FH;
    cfg.qp = 30;
    cfg.idr_interval = 1;
    cfg.entropy_mode = RIN_MEDIA_H264_ENTROPY_CABAC;
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
    for (f = 0; f < 2; ++f) {
        size_t written = 0;
        int x, y;
        for (y = 0; y < FH; ++y)
            for (x = 0; x < FW; ++x)
                g_y[y * FW + x] =
                    (uint8_t)(100 + x + y + f * 7);
        memset(g_u, 100, FW * FH / 4);
        memset(g_v, 150, FW * FH / 4);
        rc = rin_media_h264_encode_frame(&enc, g_y, FW, g_u, FW / 2,
                                         g_v, FW / 2, au, sizeof au,
                                         &written);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        if (f == 0) au_len = written;
        memcpy(stream + stream_len, au, written);
        stream_len += written;
    }
    CHECK(au_len > 40);
    {
        RinMediaH264DecodeConfigV1 dcfg;
        memset(&dcfg, 0, sizeof dcfg);
        dcfg.struct_size = sizeof dcfg;
        dcfg.abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
        dcfg.max_width = FW;
        dcfg.max_height = FH;
        /* Truncations of the first AU (SPS + PPS + IDR slice). */
        for (cut = 1; cut < au_len; ++cut) {
            RinMediaH264DecoderV1 dec;
            RinMediaH264DecodedFrameV1 fr;
            static uint8_t out[FW * FH * 3 / 2];
            memset(&dec, 0, sizeof dec);
            rc = rin_media_h264_decode_init(
                &dec, &dcfg, g_dec_scratch,
                rin_media_h264_decode_scratch_size(&dcfg));
            if (rc != RIN_MEDIA_H264_DECODE_OK) {
                CHECK(0);
                break;
            }
            memset(&fr, 0, sizeof fr);
            rc = rin_media_h264_decode_access_unit(
                &dec, stream, cut, out, sizeof out, &fr, sizeof fr);
            if (rc == RIN_MEDIA_H264_DECODE_OK && fr.picture_present)
                printf("truncation at %zu decoded OK\n", cut);
            CHECK(!(rc == RIN_MEDIA_H264_DECODE_OK &&
                    fr.picture_present));
        }
        /* Bit flips over the slice NAL of the first AU. */
        {
            long slice = find_nal(stream, au_len, 5);
            size_t i;
            int bit, ok_count = 0, total = 0;
            CHECK(slice > 0);
            for (i = (size_t)slice; i < au_len; ++i) {
                for (bit = 0; bit < 8; ++bit) {
                    RinMediaH264DecoderV1 dec;
                    RinMediaH264DecodedFrameV1 fr;
                    static uint8_t mut[1 << 16];
                    static uint8_t out[FW * FH * 3 / 2];
                    memcpy(mut, stream, au_len);
                    mut[i] ^= (uint8_t)(1u << bit);
                    memset(&dec, 0, sizeof dec);
                    rc = rin_media_h264_decode_init(
                        &dec, &dcfg, g_dec_scratch,
                        rin_media_h264_decode_scratch_size(&dcfg));
                    if (rc != RIN_MEDIA_H264_DECODE_OK) {
                        CHECK(0);
                        break;
                    }
                    memset(&fr, 0, sizeof fr);
                    rc = rin_media_h264_decode_access_unit(
                        &dec, mut, au_len, out, sizeof out, &fr,
                        sizeof fr);
                    total++;
                    if (rc == RIN_MEDIA_H264_DECODE_OK)
                        ok_count++;
                    CHECK(rc == RIN_MEDIA_H264_DECODE_OK ||
                          rc == RIN_MEDIA_H264_DECODE_CORRUPT ||
                          rc == RIN_MEDIA_H264_DECODE_UNSUPPORTED ||
                          rc == RIN_MEDIA_H264_DECODE_INVALID ||
                          rc == RIN_MEDIA_H264_DECODE_OUTPUT_TOO_SMALL ||
                          rc == RIN_MEDIA_H264_DECODE_LIMIT);
                }
            }
            printf("bit flips: %d/%d decoded OK (mutations in "
                   "flush/padding or benign coefficient bits)\n",
                   ok_count, total);
        }
    }
}

int main(int argc, char** argv)
{
    g_enc_scratch = (uint8_t*)malloc(64u << 20);
    g_dec_scratch = (uint8_t*)malloc(64u << 20);
    if (g_enc_scratch == NULL || g_dec_scratch == NULL) {
        printf("out of memory\n");
        return 1;
    }
    test_config();
    test_signalling();
    test_roundtrips();
    test_rate_control();
    test_gains();
    test_mp4();
    test_fuzz();
    /* Optional output directory: write representative CABAC
     * streams and their in-house decodes for the developer's
     * three-way FFmpeg comparison. */
    if (argc > 1) {
        static const struct {
            const char* name;
            int seq;
            uint32_t qp, aq, idr;
        } outs[] = {{"cabac_pan28", 1, 28, 0, 10},
                    {"cabac_low28", 0, 28, 0, 10},
                    {"cabac_noise36", 3, 36, 0, 10},
                    {"cabac_scene28", 2, 28, 0, 10},
                    {"cabac_pan_aq", 1, 28, 2000, 10},
                    {"cabac_intra28", 1, 28, 0, 1}};
        size_t i;
        for (i = 0; i < sizeof outs / sizeof outs[0]; ++i) {
            RinMediaH264EncodeConfigV1 cfg =
                make_cfg(outs[i].qp, RIN_MEDIA_H264_ENTROPY_CABAC);
            CabRun r;
            char path[512];
            FILE* fp;
            cfg.aq_strength = outs[i].aq;
            cfg.idr_interval = outs[i].idr;
            r = run_cab(&cfg, outs[i].seq, 30, 1);
            if (r.stream == NULL) continue;
            snprintf(path, sizeof path, "%s/%s.h264", argv[1],
                     outs[i].name);
            fp = fopen(path, "wb");
            if (fp != NULL) {
                fwrite(r.stream, 1, r.stream_len, fp);
                fclose(fp);
            }
            snprintf(path, sizeof path, "%s/%s.yuv", argv[1],
                     outs[i].name);
            fp = fopen(path, "wb");
            if (fp != NULL) {
                fwrite(r.yuv, 1, r.yuv_len, fp);
                fclose(fp);
            }
            free(r.stream);
            free(r.yuv);
        }
    }
    printf("h264_cabac: %d checks, %d failures\n", checks, failures);
    return failures != 0;
}
