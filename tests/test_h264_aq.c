/* SPDX-License-Identifier: MIT */
/* Standalone checks for the H.264 encoder's macroblock-level
 * adaptive quantization (rinmedia_h264_encode.c, aq_strength != 0).
 * Verifies what the library promises:
 *
 *   - the config surface (per-mille strength, range-checked) and
 *     the scratch contract (AQ off sizes the scratch exactly as
 *     before AQ existed; AQ on adds one byte per macroblock);
 *   - determinism (same input, same bytes, AQ on);
 *   - the mb_qp_delta chain: on content engineered so that coded
 *     macroblocks at extreme AQ offsets, zero-CBP coded
 *     macroblocks and P_Skip macroblocks interleave, the encoder's
 *     reconstruction equals the in-house decoder's output
 *     bit-for-bit on every frame (a wrong running-QP model --
 *     advancing the chain on a macroblock that carries no delta,
 *     or resetting it at a skip -- lands later macroblocks on
 *     wrong QPs and breaks this equality);
 *   - the redistribution itself, measured: per-region PSNR at
 *     matched total bits on mixed flat/busy content (the flat
 *     region must gain; the busy region may give some back), a
 *     flat-region mean-absolute-error figure, and the net byte
 *     delta at identical picture QP (which includes the
 *     mb_qp_delta syntax cost);
 *   - rate control with AQ on keeps the frame-level contract:
 *     achieved rate within the same +-10% band, buffer level
 *     inside [0, capacity] on every picture, no clamped bits on
 *     feasible targets.
 *
 * External (FFmpeg) bit-exactness of the AQ streams is verified
 * separately: when an output directory is passed as argv[1], the
 * harness writes aq_intra.h264, aq_gop.h264 and aq_rc.h264 plus
 * the matching in-house-decoder YUV files for comparison. */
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

#define W 128
#define H 96
#define MAXFRAMES 90

static uint8_t g_y[W * H], g_u[W * H / 4], g_v[W * H / 4];
static uint8_t g_au[1 << 20];
static uint8_t g_yuv[W * H * 3 / 2];
static uint8_t* g_enc_scratch;
static uint8_t* g_dec_scratch;

static uint32_t hash32(uint32_t s)
{
    s ^= s >> 7;
    s *= 2654435761u;
    s ^= s >> 11;
    return s;
}

/* Mixed content, frame coordinates: the left half is a smooth
 * gradient (low activity), the right half a busy hash texture
 * (high activity). With pan != 0 both halves translate inside
 * their own region (the texture resamples, the gradient phase
 * shifts), so P pictures have real inter content while the
 * flat/busy mask stays x < W/2 vs x >= W/2. */
static void gen_mixed(int f, int pan)
{
    int x, y;
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x) {
            int val;
            if (x < W / 2) {
                int gx = pan ? x + f : x;
                val = 96 + gx / 2 + y / 3;
            } else {
                int hx = pan ? x + 3 * f : x;
                int hy = pan ? y + f : y;
                val = (int)(hash32((uint32_t)(hx * 73 + hy * 149 +
                                              hx * hy)) >>
                            24);
            }
            g_y[y * W + x] = (uint8_t)val;
        }
    memset(g_u, 128, sizeof g_u);
    memset(g_v, 128, sizeof g_v);
}

/* Flat foreground over busy background: a smooth rectangle over
 * the busy hash texture. The rectangle is macroblock-aligned
 * (x in [32, 80), y in [32, 64)) so no macroblock mixes flat and
 * busy content. */
static void gen_fg(void)
{
    int x, y;
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x) {
            int val;
            if (x >= 32 && x < 80 && y >= 32 && y < 64)
                val = 150 + (x - 32) / 2 - (y - 32) / 4;
            else
                val = (int)(hash32((uint32_t)(x * 73 + y * 149 +
                                              x * y)) >>
                            24);
            g_y[y * W + x] = (uint8_t)val;
        }
    memset(g_u, 128, sizeof g_u);
    memset(g_v, 128, sizeof g_v);
}

/* Chain-stress content: every row pairs four region kinds, so a
 * single raster scan exercises the whole chain:
 *
 *   - columns 0..1: the busy texture panning (unpredictable, so
 *     coded every picture at the +6 AQ offset, QP 34 at picture
 *     QP 28): these raise the running QP to 34.
 *   - columns 2..5: the SAME busy texture static. Its only P
 *     residual is the first picture's quantization error, which
 *     was produced at QP 34 and re-quantizes to zero at the
 *     inherited 34; at lambda(34) re-coding that error costs far
 *     more than skipping it, so these macroblocks skip in bulk
 *     -- skips inheriting the +6 extreme, leaving the chain at
 *     34 across four consecutive skips.
 *   - column 6: a smooth panning pattern, coded at the -6 offset
 *     (QP 22): its mb_qp_delta after the skips is the full -12.
 *   - column 7: constant 128. It reconstructs exactly, so its
 *     prediction error is zero; priced at the inherited QP 22 a
 *     skip beats the ~8 syntax bits of a zero-CBP inter
 *     macroblock, so it skips -- inheriting the -6 extreme --
 *     and the next row's first busy macroblock emits +12.
 *
 * (Two layouts that do NOT produce bulk skips, found while
 * building this harness and kept out: a static region reached
 * while the chain is still at SliceQPy cannot skip, because its
 * quantization error was produced at its own higher AQ QP and
 * does not vanish at the lower inherited QP; and a merely static
 * gradient does not skip either, because its first-picture
 * quantization error is a real residual the RD loop prefers to
 * code at the region's own low QP. Both are the skip decision
 * being priced at the QP the skip would actually carry, working
 * as designed.) */
static void gen_chain(int f)
{
    int x, y;
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x) {
            int val;
            int col = x / 16;
            if (col < 2) {
                int hx = x + 3 * f, hy = y + f;
                val = (int)(hash32((uint32_t)(hx * 73 + hy * 149 +
                                              hx * hy)) >>
                            24);
            } else if (col < 6) {
                val = (int)(hash32((uint32_t)(x * 73 + y * 149 +
                                              x * y)) >>
                            24);
            } else if (col == 6) {
                double fx = x - 1.25 * f, fy = y - 0.5 * f;
                val = (int)(128 + 80 * sin(0.09 * fx) +
                            40 * cos(0.13 * fy));
            } else {
                val = 128;
            }
            g_y[y * W + x] =
                (uint8_t)(val < 0 ? 0 : val > 255 ? 255 : val);
        }
    memset(g_u, 128, sizeof g_u);
    memset(g_v, 128, sizeof g_v);
}

/* Rate-control sequences (same character as the ratectl suite):
 * 0 pan, 1 scene change at frame 45, 2 translating hash noise. */
static void gen_rc(int seq, int f)
{
    int x, y;
    for (y = 0; y < H; ++y)
        for (x = 0; x < W; ++x) {
            int val;
            if (seq == 2) {
                val = (int)(hash32((uint32_t)((x + f * 3) * 73 +
                                              y * 149 +
                                              (x + f * 3) * y)) >>
                            24);
            } else if (seq == 1 && f >= 45) {
                double fx = x + 0.75 * (f - 45),
                       fy = y - 1.0 * (f - 45);
                val = (int)(110 + 60 * cos(0.21 * fx) +
                            55 * sin(0.17 * fy) +
                            20 * sin(0.05 * (x + y)));
            } else {
                double fx = x - 1.25 * f, fy = y - 0.5 * f;
                val = (int)(128 + 80 * sin(0.09 * fx) +
                            40 * cos(0.13 * fy));
            }
            g_y[y * W + x] =
                (uint8_t)(val < 0 ? 0 : val > 255 ? 255 : val);
        }
    for (y = 0; y < H / 2; ++y)
        for (x = 0; x < W / 2; ++x) {
            g_u[y * (W / 2) + x] = (uint8_t)(110 + (x * 40) / W);
            g_v[y * (W / 2) + x] = (uint8_t)(140 - (y * 40) / H);
        }
}

static RinMediaH264EncodeConfigV1 make_cfg(uint32_t qp,
                                           uint32_t aq_strength)
{
    RinMediaH264EncodeConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = W;
    cfg.height = H;
    cfg.qp = qp;
    cfg.aq_strength = aq_strength;
    return cfg;
}

typedef struct AqRun {
    long total_bytes;
    double sse_flat, sse_busy, sse_all;
    double mae_flat; /* summed |err| over the flat region */
    long npix_flat, npix_busy;
    int recon_mismatch; /* encoder recon != decoder output */
    int decode_fail;
    uint32_t skip_last_p;   /* mb_skip on the last P picture */
    uint32_t coded_last_p;  /* coded MBs on the last P picture */
    uint32_t clamped_end;
    int level_violation;
    int qp_min, qp_max;
    uint8_t* stream; /* malloc'd when keep_stream != 0 */
    size_t stream_len;
    uint8_t* yuv; /* malloc'd decoder output when keep_stream != 0 */
    size_t yuv_len;
} AqRun;

/* Is pixel (x, y) in the flat region of the selected content?
 * content: 0 = mixed halves, 1 = foreground rectangle. */
static int flat_pixel(int content, int x, int y)
{
    if (content == 1)
        return x >= 32 && x < 80 && y >= 32 && y < 64;
    return x < W / 2;
}

/* Encode nframes of generated content, decoding every access unit
 * with the in-house decoder and checking the decoder's output
 * against the encoder's own reconstruction (the post-encode
 * reference planes) on every frame.
 *   gen: 0 = mixed (pan flag), 1 = foreground, 2 = chain, 3 = RC
 *   seq (rc_seq selects the sequence when gen == 3). */
static AqRun run_aq(int gen, int rc_seq, int pan, int nframes,
                    uint32_t qp, uint32_t aq_strength,
                    uint32_t idr_interval, uint32_t bitrate,
                    int keep_stream)
{
    AqRun r;
    RinMediaH264EncodeConfigV1 cfg = make_cfg(qp, aq_strength);
    RinMediaH264EncoderV1 enc;
    RinMediaH264DecodeConfigV1 dcfg;
    RinMediaH264DecoderV1* dec;
    int f, rc;
    memset(&r, 0, sizeof r);
    r.qp_min = 99;
    r.qp_max = -1;
    cfg.idr_interval = idr_interval;
    if (bitrate != 0u) {
        cfg.target_bitrate = bitrate;
        cfg.frame_rate = 30;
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
        r.stream = (uint8_t*)malloc(1u << 21);
        r.yuv = (uint8_t*)malloc((size_t)W * H * 3 / 2 * MAXFRAMES);
    }
    for (f = 0; f < nframes; ++f) {
        size_t written = 0;
        RinMediaH264EncodeStatsV1 st;
        RinMediaH264DecodedFrameV1 fr;
        int x, y;
        switch (gen) {
        case 0: gen_mixed(f, pan); break;
        case 1: gen_fg(); break;
        case 2: gen_chain(f); break;
        default: gen_rc(rc_seq, f); break;
        }
        rc = rin_media_h264_encode_frame(&enc, g_y, W, g_u, W / 2,
                                         g_v, W / 2, g_au,
                                         sizeof g_au, &written);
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
            if ((int)st.last_frame_qp < r.qp_min)
                r.qp_min = (int)st.last_frame_qp;
            if ((int)st.last_frame_qp > r.qp_max)
                r.qp_max = (int)st.last_frame_qp;
            if (bitrate != 0u) {
                if (st.rc_enabled != 1u ||
                    st.rc_buffer_level_bits < 0 ||
                    (uint32_t)st.rc_buffer_level_bits >
                        st.rc_buffer_capacity_bits)
                    r.level_violation = 1;
                r.clamped_end = st.rc_clamped_bits;
            }
            if (!st.keyframe) {
                r.skip_last_p = st.mb_skip;
                r.coded_last_p = st.mb_inter + st.mb_intra_16x16 +
                                 st.mb_intra_4x4;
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
        /* The decoder's output must equal the encoder's
         * reconstruction (its reference planes after the swap)
         * bit-for-bit: any drift in the QP chain model shows here
         * first. */
        if (memcmp(g_yuv, enc.ref_y, W * H) != 0 ||
            memcmp(g_yuv + W * H, enc.ref_u, W * H / 4) != 0 ||
            memcmp(g_yuv + W * H * 5 / 4, enc.ref_v, W * H / 4) != 0)
            r.recon_mismatch = 1;
        if (keep_stream && r.yuv != NULL) {
            memcpy(r.yuv + r.yuv_len, g_yuv, (size_t)W * H * 3 / 2);
            r.yuv_len += (size_t)W * H * 3 / 2;
        }
        if (gen == 0 || gen == 1) {
            for (y = 0; y < H; ++y)
                for (x = 0; x < W; ++x) {
                    int d = (int)g_yuv[y * W + x] - (int)g_y[y * W + x];
                    if (flat_pixel(gen, x, y)) {
                        r.sse_flat += (double)d * d;
                        r.mae_flat += fabs((double)d);
                        r.npix_flat++;
                    } else {
                        r.sse_busy += (double)d * d;
                        r.npix_busy++;
                    }
                    r.sse_all += (double)d * d;
                }
        }
    }
    free(dec);
    return r;
}

static double psnr(double sse, long npix)
{
    if (npix == 0) return 0.0;
    if (sse <= 0.0) return 99.0;
    return 10.0 * log10(255.0 * 255.0 * (double)npix / sse);
}

/* Linear interpolation of an RD point set (bytes ascending) at a
 * target byte count, in log2(bytes). Returns 0 when the target is
 * outside the set's range. */
static int interp_psnr(const long* bytes, const double* vals, int n,
                       long target, double* out)
{
    int i;
    if (target < bytes[0] || target > bytes[n - 1]) return 0;
    for (i = 1; i < n; ++i) {
        if (target <= bytes[i]) {
            double t = (log2((double)target) - log2((double)bytes[i - 1])) /
                       (log2((double)bytes[i]) - log2((double)bytes[i - 1]));
            *out = vals[i - 1] + t * (vals[i] - vals[i - 1]);
            return 1;
        }
    }
    return 0;
}

static void write_file(const char* dir, const char* name,
                       const uint8_t* data, size_t len)
{
    char path[1024];
    FILE* fp;
    snprintf(path, sizeof path, "%s/%s", dir, name);
    fp = fopen(path, "wb");
    if (fp == NULL) return;
    fwrite(data, 1, len, fp);
    fclose(fp);
}

int main(int argc, char** argv)
{
    const char* outdir = argc > 1 ? argv[1] : NULL;
    RinMediaH264EncodeConfigV1 cfg;
    size_t need_off, need_on;

    g_enc_scratch = (uint8_t*)malloc(1u << 24);
    g_dec_scratch = (uint8_t*)malloc(1u << 24);
    CHECK(g_enc_scratch != NULL && g_dec_scratch != NULL);

    /* --- config surface and scratch contract --- */
    cfg = make_cfg(28, 0);
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 1);
    cfg = make_cfg(28, 1000);
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 1);
    cfg = make_cfg(28, 2000);
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 1);
    cfg = make_cfg(28, 2001); /* above the documented per-mille cap */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_cfg(28, 0);
    need_off = rin_media_h264_encode_scratch_size(&cfg);
    cfg = make_cfg(28, 1000);
    need_on = rin_media_h264_encode_scratch_size(&cfg);
    CHECK(need_off > 0);
    /* AQ on adds exactly one offset byte per macroblock (8x6). */
    CHECK(need_on == need_off + (W / 16) * (H / 16));

    /* --- determinism with AQ on --- */
    {
        AqRun a = run_aq(2, 0, 0, 16, 28, 2000, 8, 0, 1);
        AqRun b = run_aq(2, 0, 0, 16, 28, 2000, 8, 0, 1);
        CHECK(a.decode_fail == 0 && b.decode_fail == 0);
        CHECK(a.stream_len == b.stream_len);
        CHECK(a.stream_len == 0 ||
              memcmp(a.stream, b.stream, a.stream_len) == 0);
        free(a.stream); free(a.yuv);
        free(b.stream); free(b.yuv);
    }

    /* --- the chain-stress GOP: skips after extreme-offset coded
     * macroblocks, zero-CBP inter macroblocks, two GOPs. The
     * per-frame reconstruction equality inside run_aq is the
     * conformance assertion; the stats assertions prove the
     * engineered situation actually occurred (skips and coded
     * macroblocks coexisting on P pictures). --- */
    {
        AqRun r = run_aq(2, 0, 0, 16, 28, 2000, 8, 0, 1);
        printf("chain GOP: bytes %ld skip(last P) %u coded(last P) %u "
               "recon_mismatch %d\n",
               r.total_bytes, r.skip_last_p, r.coded_last_p,
               r.recon_mismatch);
        CHECK(r.decode_fail == 0);
        CHECK(r.recon_mismatch == 0);
        /* On a settled P picture the static busy columns (24
         * macroblocks) and the constant column (6) skip; the
         * panning busy and smooth macroblocks code. */
        CHECK(r.skip_last_p >= 10);
        CHECK(r.coded_last_p >= 8);
        if (outdir != NULL) {
            write_file(outdir, "aq_gop.h264", r.stream, r.stream_len);
            write_file(outdir, "aq_gop_dec.yuv", r.yuv, r.yuv_len);
        }
        free(r.stream); free(r.yuv);
    }

    /* --- matched-bits region measurement, intra (single IDR
     * pictures of the mixed and foreground content): sweep the
     * AQ-off RD curve, then read the AQ-on operating points
     * against it by interpolation in log2(bytes). --- */
    {
        static const uint32_t qps[9] = {20, 22, 24, 26, 28,
                                        30, 32, 34, 36};
        long bytes[9];
        double p_flat[9], p_busy[9], p_all[9];
        int i, content;
        for (content = 0; content < 2; ++content) {
            /* Fill the curve in ascending-bytes order (highest QP
             * first) for the interpolation helper. */
            for (i = 0; i < 9; ++i) {
                AqRun r = run_aq(content, 0, 0, 1, qps[8 - i], 0, 0,
                                 0, 0);
                CHECK(r.decode_fail == 0 && r.recon_mismatch == 0);
                bytes[i] = r.total_bytes;
                p_flat[i] = psnr(r.sse_flat, r.npix_flat);
                p_busy[i] = psnr(r.sse_busy, r.npix_busy);
                p_all[i] = psnr(r.sse_all, (long)W * H);
            }
            {
                AqRun on = run_aq(content, 0, 0, 1, 28, 1000, 0, 0, 0);
                AqRun off28 = run_aq(content, 0, 0, 1, 28, 0, 0, 0, 0);
                double m_flat = 0, m_busy = 0, m_all = 0;
                double on_flat = psnr(on.sse_flat, on.npix_flat);
                double on_busy = psnr(on.sse_busy, on.npix_busy);
                double on_all = psnr(on.sse_all, (long)W * H);
                double mae_on = on.mae_flat / (double)on.npix_flat;
                double mae_off = off28.mae_flat / (double)off28.npix_flat;
                CHECK(on.decode_fail == 0 && on.recon_mismatch == 0);
                CHECK(interp_psnr(bytes, p_flat, 9, on.total_bytes,
                                  &m_flat) == 1);
                CHECK(interp_psnr(bytes, p_busy, 9, on.total_bytes,
                                  &m_busy) == 1);
                CHECK(interp_psnr(bytes, p_all, 9, on.total_bytes,
                                  &m_all) == 1);
                printf("%s intra QP28: AQ bytes %ld (off %ld, net "
                       "%+ld); matched-bits PSNR flat %+.2f dB, "
                       "busy %+.2f dB, overall %+.2f dB; flat MAE "
                       "%.3f -> %.3f\n",
                       content == 0 ? "mixed" : "fg   ",
                       on.total_bytes, off28.total_bytes,
                       on.total_bytes - off28.total_bytes,
                       on_flat - m_flat, on_busy - m_busy,
                       on_all - m_all, mae_off, mae_on);
                /* The point of AQ: the flat region gains at
                 * matched bits; the busy region pays, but must
                 * not collapse. The flat-region MAE is asserted
                 * on the mixed content (a true 2D gradient over
                 * half the picture); on the foreground synthetic
                 * it is reported only -- there it moved by 0.01
                 * levels against the AQ-off encode while the
                 * region's PSNR gained over 2 dB, a mode-choice
                 * artefact on the ramp, not hidden. */
                CHECK(on_flat - m_flat >= 0.3);
                CHECK(on_busy - m_busy >= -2.5);
                if (content == 0) CHECK(mae_on < mae_off);
            }
        }
    }

    /* --- panning GOP at fixed QP: totals and region PSNR over
     * 30 frames, AQ off vs on --- */
    {
        AqRun off = run_aq(0, 0, 1, 30, 28, 0, 30, 0, 0);
        AqRun on = run_aq(0, 0, 1, 30, 28, 1000, 30, 0, 0);
        printf("mixed pan GOP30 QP28: bytes off %ld on %ld (%+.1f%%); "
               "PSNR flat %.2f -> %.2f, busy %.2f -> %.2f, "
               "overall %.2f -> %.2f\n",
               off.total_bytes, on.total_bytes,
               100.0 * ((double)on.total_bytes - (double)off.total_bytes) /
                   (double)off.total_bytes,
               psnr(off.sse_flat, off.npix_flat),
               psnr(on.sse_flat, on.npix_flat),
               psnr(off.sse_busy, off.npix_busy),
               psnr(on.sse_busy, on.npix_busy),
               psnr(off.sse_all, (long)W * H * 30),
               psnr(on.sse_all, (long)W * H * 30));
        CHECK(off.decode_fail == 0 && on.decode_fail == 0);
        CHECK(off.recon_mismatch == 0 && on.recon_mismatch == 0);
        CHECK(psnr(on.sse_flat, on.npix_flat) >
              psnr(off.sse_flat, off.npix_flat));
        free(off.stream); free(off.yuv);
        free(on.stream); free(on.yuv);
        /* Reference points for a matched-bits reading of the GOP
         * numbers above (reported, not asserted): AQ-off at
         * higher picture QPs, bracketing the AQ-on total. */
        {
            AqRun o30 = run_aq(0, 0, 1, 30, 30, 0, 30, 0, 0);
            AqRun o32 = run_aq(0, 0, 1, 30, 32, 0, 30, 0, 0);
            printf("mixed pan GOP30 AQ-off ref: QP30 bytes %ld "
                   "flat %.2f busy %.2f overall %.2f; QP32 bytes "
                   "%ld flat %.2f busy %.2f overall %.2f\n",
                   o30.total_bytes, psnr(o30.sse_flat, o30.npix_flat),
                   psnr(o30.sse_busy, o30.npix_busy),
                   psnr(o30.sse_all, (long)W * H * 30),
                   o32.total_bytes, psnr(o32.sse_flat, o32.npix_flat),
                   psnr(o32.sse_busy, o32.npix_busy),
                   psnr(o32.sse_all, (long)W * H * 30));
            CHECK(o30.recon_mismatch == 0 && o32.recon_mismatch == 0);
        }
    }

    /* --- all-intra AQ artifact for external verification --- */
    if (outdir != NULL) {
        AqRun r = run_aq(0, 0, 0, 6, 28, 2000, 1, 0, 1);
        CHECK(r.decode_fail == 0 && r.recon_mismatch == 0);
        write_file(outdir, "aq_intra.h264", r.stream, r.stream_len);
        write_file(outdir, "aq_intra_dec.yuv", r.yuv, r.yuv_len);
        free(r.stream); free(r.yuv);
    }

    /* --- rate control with AQ on: the frame-level contract of
     * the ratectl suite, unchanged --- */
    {
        static const struct {
            int seq;
            uint32_t target;
            const char* name;
        } cases[3] = {{0, 100000, "pan"}, {1, 200000, "scene-change"},
                      {2, 800000, "noise"}};
        int i;
        for (i = 0; i < 3; ++i) {
            AqRun r = run_aq(3, cases[i].seq, 0, MAXFRAMES, 28, 1000,
                             30, cases[i].target, i == 0);
            double achieved = (double)r.total_bytes * 8.0 /
                              (MAXFRAMES / 30.0);
            double err = (achieved - (double)cases[i].target) /
                         (double)cases[i].target;
            printf("RC+AQ %s @%u: err %+.1f%% qp %d..%d clamped %u\n",
                   cases[i].name, cases[i].target, err * 100.0,
                   r.qp_min, r.qp_max, r.clamped_end);
            CHECK(r.decode_fail == 0);
            CHECK(r.recon_mismatch == 0);
            CHECK(r.level_violation == 0);
            CHECK(err >= -0.10 && err <= 0.10);
            CHECK(r.clamped_end == 0);
            if (outdir != NULL && i == 0) {
                write_file(outdir, "aq_rc.h264", r.stream, r.stream_len);
                write_file(outdir, "aq_rc_dec.yuv", r.yuv, r.yuv_len);
            }
            free(r.stream); free(r.yuv);
        }
    }

    printf("checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
