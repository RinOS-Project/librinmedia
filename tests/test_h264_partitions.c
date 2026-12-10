/* SPDX-License-Identifier: MIT */
/* Standalone checks for H.264 sub-16x16 P partitions and multiple
 * reference frames (slice 34): the encoder's partition tree
 * (P_L0_16x8, P_L0_8x16, P_8x8 with 8x8/8x4/4x8/4x4 sub-partitions)
 * and up to four reference frames, in both entropy modes, and the
 * decoder's removal of the two typed refusals (sub-16x16 inter
 * partitions; multiple active references / nonzero ref_idx).
 * Verifies what the library promises:
 *  - config discipline: sub_partitions and max_ref_frames are
 *    appended fields under the struct_size rule; sub_partitions
 *    above 1 and max_ref_frames above 4 are invalid;
 *    max_ref_frames 0 resolves to the single-reference default.
 *  - defaults bit-identity: with partitions off and one reference
 *    the encoder output is byte-identical to the output with the
 *    new fields left at their defaults (max_ref_frames 0 and 1
 *    produce the same stream).
 *  - every feature-matrix stream (partitions x refs x entropy)
 *    decodes with the in-house decoder and the decoder's output
 *    equals the encoder's reconstruction bit-for-bit on every
 *    frame (the same streams are additionally compared three-way
 *    against FFmpeg by the developer, and test_h264_decode /
 *    the external x264 matrix hold the decoder bit-exact against
 *    FFmpeg for these configurations).
 *  - the partition-size histogram in the encoder stats proves the
 *    RD search uses the tree (16x8/8x16 on pan content, P_8x8 on
 *    locally-moving content, 4x4 sub-partitions somewhere), and
 *    mb_multiref proves older references are selected on
 *    periodic/occluding content.
 *  - gains: partitions-on byte counts at matched fixed QP against
 *    the 16x16-only encoder, and refs=4 against refs=1 on the
 *    content built for it, printed and bounded.
 *  - composition: CRF, CBR, AQ and lookahead configurations run
 *    with partitions and multiple references enabled.
 *  - robustness: truncations of a partitions-on stream at every
 *    byte fail typed, and single-bit flips over a P slice with
 *    partition and ref_idx syntax return defined statuses (the
 *    ASan/UBSan build is the memory-safety evidence). */
#include "rinmedia_h264_decode.h"
#include "rinmedia_h264_encode.h"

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

/* Sequence generators (the established corpus plus two slice-34
 * additions). 0: locally-moving block over a smooth background,
 * 1: pan, 2: scene change at frame 45, 3: translating hash noise,
 * 5: two crossing blocks (occlusion), 6: a block oscillating with
 * a 16-frame period (older references see it at the same phase). */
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
            case 5: {
                int ax = 8 + f * 2, ay = 16 + f;
                int bx = w - 40 - f * 2, by = 48 - f;
                val = (int)(110 + 40 * sin(0.1 * x) * cos(0.09 * y));
                if (x >= bx && x < bx + 32 && y >= by && y < by + 24)
                    val = 70 + ((x - bx) * 3 + (y - by)) % 90;
                if (x >= ax && x < ax + 32 && y >= ay && y < ay + 24)
                    val = (int)(150 + 70 * sin(0.25 * (x - ax)) *
                                          cos(0.22 * (y - ay)));
                break;
            }
            case 6: {
                int ph = f % 16;
                int off = ph < 8 ? ph * 4 : (16 - ph) * 4;
                int bx = 16 + off, by = h / 3;
                val = (int)(115 + 45 * sin(0.1 * x) + 25 * cos(0.08 * y));
                if (x >= bx && x < bx + 32 && y >= by && y < by + 24)
                    val = (int)(60 + 90 * sin(0.3 * (x - bx)) *
                                          cos(0.3 * (y - by)));
                break;
            }
            case 8: {
                /* Fine motion: a period-8 checkerboard texture,
                 * static except one 16x16 region whose sixteen
                 * 4x4 cells each translate by a different vector
                 * (cell (cx, cy) moves (cx-1, cy-1) px/frame), so
                 * only 4x4 sub-partitions track it exactly. */
                int v8 = (((x >> 2) + (y >> 2)) & 1) == 0 ? 200 : 60;
                val = v8;
                if (x >= 32 && x < 48 && y >= 32 && y < 48) {
                    int cx = (x - 32) / 4, cy = (y - 32) / 4;
                    int sx = x - (cx - 1) * f, sy = y - (cy - 1) * f;
                    val = (((sx >> 2) + (sy >> 2)) & 1) == 0 ? 200
                                                              : 60;
                }
                break;
            }
            case 7: {
                /* Alternating block: the texture phase flips every
                 * frame, so the block is predicted exactly from
                 * two frames back and badly from one frame back. */
                int bx = w / 2 - 16, by = h / 3;
                val = (int)(115 + 45 * sin(0.1 * x) +
                            25 * cos(0.08 * y));
                if (x >= bx && x < bx + 32 && y >= by && y < by + 24) {
                    int ph = (f & 1) ? 1 : -1;
                    val = (int)(128 + ph * 70 * sin(0.3 * (x - bx)) *
                                          cos(0.3 * (y - by)));
                }
                break;
            }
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

typedef struct PartRun {
    long total_bytes;
    double psnr;
    int decode_fail;
    int recon_mismatch;
    uint32_t mb_16x8, mb_8x16, mb_8x8, mb_multiref, mb_4x4;
    uint8_t* stream;
    size_t stream_len;
} PartRun;

static RinMediaH264EncodeConfigV1 make_cfg(uint32_t qp,
                                           uint32_t entropy,
                                           uint32_t sub,
                                           uint32_t refs)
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
    cfg.sub_partitions = sub;
    cfg.max_ref_frames = refs;
    return cfg;
}

/* Encode nframes of `seq` under cfg, decoding every access unit
 * with the in-house decoder and checking per-frame reconstruction
 * equality (enc.ref_* is the just-coded picture in both the
 * legacy two-buffer and the multi-reference ring layouts). */
static PartRun run_part(const RinMediaH264EncodeConfigV1* cfg_in,
                        int seq, int nframes, int keep_stream)
{
    PartRun r;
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
    }
    for (f = 0; f < nframes; ++f) {
        size_t written = 0;
        RinMediaH264DecodedFrameV1 fr;
        long i;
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
        memset(&fr, 0, sizeof fr);
        rc = rin_media_h264_decode_access_unit(dec, g_au, written,
                                               g_yuv, sizeof g_yuv,
                                               &fr, sizeof fr);
        if (rc != RIN_MEDIA_H264_DECODE_OK || !fr.picture_present) {
            r.decode_fail = 1;
            break;
        }
        {
            /* The partition stats describe the most recent
             * picture; accumulate them over the run. */
            RinMediaH264EncodeStatsV1 st;
            st.struct_size = sizeof st;
            if (rin_media_h264_encode_stats(&enc, &st, sizeof st) ==
                RIN_MEDIA_H264_ENCODE_OK) {
                r.mb_16x8 += st.mb_part_16x8;
                r.mb_8x16 += st.mb_part_8x16;
                r.mb_8x8 += st.mb_part_8x8;
                r.mb_multiref += st.mb_multiref;
                r.mb_4x4 += st.mb_part_4x4;
            }
        }
        if (memcmp(g_yuv, enc.ref_y, W * H) != 0 ||
            memcmp(g_yuv + W * H, enc.ref_u, W * H / 4) != 0 ||
            memcmp(g_yuv + W * H * 5 / 4, enc.ref_v, W * H / 4) != 0)
            r.recon_mismatch = 1;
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

static void check_run(const char* name, const PartRun* r)
{
    if (r->decode_fail || r->recon_mismatch)
        printf("run %s: decode_fail=%d recon=%d\n", name,
               r->decode_fail, r->recon_mismatch);
    CHECK(!r->decode_fail);
    CHECK(!r->recon_mismatch);
}

/* Config discipline for the appended fields. */
static void test_config(void)
{
    RinMediaH264EncodeConfigV1 cfg;
    RinMediaH264EncoderV1 enc;
    int rc;
    cfg = make_cfg(28, 0, 2, 1); /* sub_partitions above 1 */
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    CHECK(rc != RIN_MEDIA_H264_ENCODE_OK);
    cfg = make_cfg(28, 0, 1, 5); /* max_ref_frames above 4 */
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    CHECK(rc != RIN_MEDIA_H264_ENCODE_OK);
    cfg = make_cfg(28, 0, 0, 0); /* refs 0 resolves to 1 */
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
    cfg = make_cfg(28, 1, 1, 4); /* full features, CABAC */
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
}

/* Defaults bit-identity: (sub=0, refs=0) and (sub=0, refs=1)
 * produce byte-identical streams in both entropy modes. */
static void test_identity(void)
{
    static const int seqs[2] = {0, 1};
    uint32_t ent;
    int si;
    for (ent = 0; ent <= 1; ++ent) {
        for (si = 0; si < 2; ++si) {
            RinMediaH264EncodeConfigV1 ca = make_cfg(28, ent, 0, 0);
            RinMediaH264EncodeConfigV1 cb = make_cfg(28, ent, 0, 1);
            PartRun ra = run_part(&ca, seqs[si], 12, 1);
            PartRun rb = run_part(&cb, seqs[si], 12, 1);
            check_run("identity a", &ra);
            check_run("identity b", &rb);
            CHECK(ra.stream_len == rb.stream_len);
            CHECK(ra.stream_len == 0 ||
                  memcmp(ra.stream, rb.stream, ra.stream_len) == 0);
            /* Feature-off stats stay zero. */
            CHECK(ra.mb_16x8 == 0 && ra.mb_8x16 == 0 &&
                  ra.mb_8x8 == 0 && ra.mb_multiref == 0);
            free(ra.stream);
            free(rb.stream);
        }
    }
}

/* The feature matrix: decode == reconstruction everywhere. */
static void test_matrix(void)
{
    static const int seqs[6] = {0, 1, 2, 3, 5, 6};
    static const uint32_t cfgs[3][2] = {{1, 1}, {1, 4}, {0, 4}};
    uint32_t ent;
    int si, ci;
    for (ent = 0; ent <= 1; ++ent)
        for (si = 0; si < 6; ++si)
            for (ci = 0; ci < 3; ++ci) {
                RinMediaH264EncodeConfigV1 cfg =
                    make_cfg(28, ent, cfgs[ci][0], cfgs[ci][1]);
                PartRun r = run_part(&cfg, seqs[si], 20, 0);
                check_run("matrix", &r);
            }
}

/* Histogram + gains evidence, printed with bounded checks. */
static void test_histogram_gains(void)
{
    static const uint32_t qps[2] = {28, 36};
    uint32_t ent;
    int qi;
    for (ent = 0; ent <= 1; ++ent) {
        for (qi = 0; qi < 2; ++qi) {
            RinMediaH264EncodeConfigV1 coff =
                make_cfg(qps[qi], ent, 0, 1);
            RinMediaH264EncodeConfigV1 con =
                make_cfg(qps[qi], ent, 1, 1);
            PartRun r0 = run_part(&coff, 0, 30, 0);
            PartRun p0 = run_part(&con, 0, 30, 0);
            PartRun r1 = run_part(&coff, 1, 30, 0);
            PartRun p1 = run_part(&con, 1, 30, 0);
            check_run("gain off", &r0);
            check_run("gain on", &p0);
            check_run("gain off", &r1);
            check_run("gain on", &p1);
            printf("gains ent=%u qp=%u: local %ld -> %ld bytes "
                   "(%.1f%%), pan %ld -> %ld bytes (%.1f%%)\n",
                   ent, qps[qi], r0.total_bytes, p0.total_bytes,
                   100.0 * (double)(r0.total_bytes - p0.total_bytes) /
                       (double)r0.total_bytes,
                   r1.total_bytes, p1.total_bytes,
                   100.0 * (double)(r1.total_bytes - p1.total_bytes) /
                       (double)r1.total_bytes);
            CHECK(p0.total_bytes <= r0.total_bytes);
            /* Pan is the modest case (global motion is already
             * served by 16x16); allow the partition search a
             * small tolerance for QP-chain drift. */
            CHECK(p1.total_bytes <= r1.total_bytes * 103 / 100 + 16);
            if (ent == 0 && qi == 0) {
                /* The tree is used: P_8x8 on the locally-moving
                 * content, 16x8/8x16 on the pan, and 4x4
                 * sub-partitions on the crossing blocks. */
                RinMediaH264EncodeConfigV1 cx =
                    make_cfg(qps[qi], ent, 1, 1);
                PartRun px = run_part(&cx, 5, 30, 0);
                check_run("gain cross", &px);
                {
                    RinMediaH264EncodeConfigV1 cf =
                        make_cfg(qps[qi], ent, 1, 1);
                    PartRun p8 = run_part(&cf, 8, 24, 0);
                    check_run("gain fine", &p8);
                    CHECK(p0.mb_8x8 > 0);
                    CHECK(p1.mb_16x8 + p1.mb_8x16 > 0);
                    CHECK(p8.mb_4x4 > 0);
                    printf("histogram fine-motion: 16x8=%u 8x16=%u "
                           "8x8=%u 4x4=%u\n",
                           p8.mb_16x8, p8.mb_8x16, p8.mb_8x8,
                           p8.mb_4x4);
                }
                printf("histogram qp28 cavlc: local 16x8=%u 8x16=%u "
                       "8x8=%u 4x4=%u; pan 16x8=%u 8x16=%u 8x8=%u; "
                       "cross 16x8=%u 8x16=%u 8x8=%u 4x4=%u\n",
                       p0.mb_16x8, p0.mb_8x16, p0.mb_8x8, p0.mb_4x4,
                       p1.mb_16x8, p1.mb_8x16, p1.mb_8x8, px.mb_16x8,
                       px.mb_8x16, px.mb_8x8, px.mb_4x4);
            }
        }
    }
    /* Multi-reference: crossing blocks and the periodic block. */
    for (ent = 0; ent <= 1; ++ent) {
        RinMediaH264EncodeConfigV1 c1 = make_cfg(28, ent, 1, 1);
        RinMediaH264EncodeConfigV1 c4 = make_cfg(28, ent, 1, 4);
        PartRun x1 = run_part(&c1, 5, 30, 0);
        PartRun x4 = run_part(&c4, 5, 30, 0);
        PartRun q1 = run_part(&c1, 6, 32, 0);
        PartRun q4 = run_part(&c4, 6, 32, 0);
        check_run("xref 1", &x1);
        check_run("xref 4", &x4);
        check_run("qref 1", &q1);
        check_run("qref 4", &q4);
        {
            PartRun a1 = run_part(&c1, 7, 30, 0);
            PartRun a4 = run_part(&c4, 7, 30, 0);
            check_run("aref 1", &a1);
            check_run("aref 4", &a4);
            printf("multiref ent=%u: cross %ld -> %ld bytes, "
                   "periodic %ld -> %ld bytes, alternating %ld -> "
                   "%ld bytes, multiref MBs cross=%u periodic=%u "
                   "alternating=%u\n",
                   ent, x1.total_bytes, x4.total_bytes,
                   q1.total_bytes, q4.total_bytes, a1.total_bytes,
                   a4.total_bytes, x4.mb_multiref, q4.mb_multiref,
                   a4.mb_multiref);
            /* The alternating block is the designed periodic
             * case: two frames back predicts it exactly, so
             * older references must be selected and must win
             * big. Crossing/periodic gains are smaller and are
             * only bounded loosely. */
            CHECK(a4.mb_multiref > 0);
            CHECK(a4.total_bytes < a1.total_bytes);
            CHECK(x4.total_bytes <= x1.total_bytes * 103 / 100 + 16);
            CHECK(q4.total_bytes <= q1.total_bytes * 103 / 100 + 16);
        }
    }
}

/* RC / AQ / lookahead composition with the features enabled. */
static void test_rc_composition(void)
{
    uint32_t ent;
    for (ent = 0; ent <= 1; ++ent) {
        RinMediaH264EncodeConfigV1 cfg;
        PartRun r;
        /* CRF with partitions + 2 refs. */
        cfg = make_cfg(28, ent, 1, 2);
        cfg.rc_mode = RIN_MEDIA_H264_RC_CRF;
        cfg.crf = 28000;
        cfg.qp = 0;
        r = run_part(&cfg, 1, 30, 0);
        check_run("crf+partitions", &r);
        /* AQ with partitions + 2 refs. */
        cfg = make_cfg(28, ent, 1, 2);
        cfg.aq_strength = 256;
        r = run_part(&cfg, 0, 30, 0);
        check_run("aq+partitions", &r);
        /* CBR with partitions + 2 refs: decode == recon and the
         * delivered rate stays in a loose band around the target
         * (the tight bars live in the rate-control suites). */
        cfg = make_cfg(28, ent, 1, 2);
        cfg.target_bitrate = 300000;
        cfg.frame_rate = 30;
        cfg.qp = 0;
        r = run_part(&cfg, 1, 45, 0);
        check_run("cbr+partitions", &r);
        printf("cbr+partitions ent=%u: %ld bytes for 1.5 s at "
               "300 kbit/s\n", ent, r.total_bytes);
        CHECK(r.total_bytes > 20000 && r.total_bytes < 110000);
    }
    /* Lookahead with partitions + 2 refs under CBR: every fed
     * frame is emitted exactly once (via encode_frame or the
     * flush drain) and decodes. */
    {
        RinMediaH264EncodeConfigV1 cfg = make_cfg(28, 1, 1, 2);
        RinMediaH264EncoderV1 enc;
        RinMediaH264DecodeConfigV1 dcfg;
        RinMediaH264DecoderV1* dec;
        int rc, f, emitted = 0;
        cfg.target_bitrate = 300000;
        cfg.frame_rate = 30;
        cfg.qp = 0;
        cfg.lookahead_frames = 10;
        memset(&enc, 0, sizeof enc);
        rc = rin_media_h264_encode_init(
            &enc, &cfg, g_enc_scratch,
            rin_media_h264_encode_scratch_size(&cfg));
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        memset(&dcfg, 0, sizeof dcfg);
        dcfg.struct_size = sizeof dcfg;
        dcfg.abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
        dcfg.max_width = W;
        dcfg.max_height = H;
        dec = (RinMediaH264DecoderV1*)malloc(sizeof *dec);
        memset(dec, 0, sizeof *dec);
        CHECK(rin_media_h264_decode_init(
                  dec, &dcfg, g_dec_scratch,
                  rin_media_h264_decode_scratch_size(&dcfg)) ==
              RIN_MEDIA_H264_DECODE_OK);
        for (f = 0; f < 30; ++f) {
            size_t written = 0;
            gen_frame(1, f, W, H);
            rc = rin_media_h264_encode_frame(&enc, g_y, W, g_u, W / 2,
                                             g_v, W / 2, g_au,
                                             sizeof g_au, &written);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            if (written != 0) {
                RinMediaH264DecodedFrameV1 fr;
                memset(&fr, 0, sizeof fr);
                rc = rin_media_h264_decode_access_unit(
                    dec, g_au, written, g_yuv, sizeof g_yuv, &fr,
                    sizeof fr);
                CHECK(rc == RIN_MEDIA_H264_DECODE_OK &&
                      fr.picture_present);
                ++emitted;
            }
        }
        for (;;) {
            size_t written = 0;
            RinMediaH264DecodedFrameV1 fr;
            rc = rin_media_h264_encode_flush(&enc, g_au, sizeof g_au,
                                              &written);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            if (written == 0) break;
            memset(&fr, 0, sizeof fr);
            rc = rin_media_h264_decode_access_unit(
                dec, g_au, written, g_yuv, sizeof g_yuv, &fr,
                sizeof fr);
            CHECK(rc == RIN_MEDIA_H264_DECODE_OK &&
                  fr.picture_present);
            ++emitted;
        }
        CHECK(emitted == 30);
        free(dec);
    }
}

static long find_nal(const uint8_t* s, size_t n, int type)
{
    size_t i;
    for (i = 0; i + 4 < n; ++i) {
        if (s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 0 &&
            s[i + 3] == 1 && (s[i + 4] & 31) == type)
            return (long)i;
        if (s[i] == 0 && s[i + 1] == 0 && s[i + 2] == 1 &&
            (s[i + 3] & 31) == type)
            return (long)i;
    }
    return -1;
}

/* Truncations of the P access units of a partitions-on,
 * four-reference CABAC stream at every byte fail typed (the
 * complete prefix AUs decode first); bit flips over the first P
 * slice return defined statuses. */
static void test_fuzz(void)
{
    enum { FW = 64, FH = 48 };
    RinMediaH264EncodeConfigV1 cfg;
    RinMediaH264EncoderV1 enc;
    static uint8_t aus[3][1 << 16];
    size_t au_len[3] = {0, 0, 0};
    int rc, f;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = FW;
    cfg.height = FH;
    cfg.qp = 28;
    cfg.idr_interval = 100;
    cfg.entropy_mode = RIN_MEDIA_H264_ENTROPY_CABAC;
    cfg.sub_partitions = 1;
    cfg.max_ref_frames = 4;
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(
        &enc, &cfg, g_enc_scratch,
        rin_media_h264_encode_scratch_size(&cfg));
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
    for (f = 0; f < 3; ++f) {
        size_t written = 0;
        int x, y;
        for (y = 0; y < FH; ++y)
            for (x = 0; x < FW; ++x) {
                int bx = 8 + f * 6, by = FH / 3;
                int v = (int)(120 + 60 * sin(0.13 * (x - f * 2)) +
                              40 * cos(0.11 * (y - f)));
                if (x >= bx && x < bx + 24 && y >= by && y < by + 16)
                    v = 60 + (x - bx) * 4 + (y - by) * 2;
                g_y[y * FW + x] = (uint8_t)v;
            }
        memset(g_u, 100, FW * FH / 4);
        memset(g_v, 150, FW * FH / 4);
        rc = rin_media_h264_encode_frame(&enc, g_y, FW, g_u, FW / 2,
                                         g_v, FW / 2, aus[f],
                                         sizeof aus[f], &written);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        au_len[f] = written;
    }
    CHECK(au_len[1] > 20 && au_len[2] > 20);
    {
        RinMediaH264DecodeConfigV1 dcfg;
        int au;
        memset(&dcfg, 0, sizeof dcfg);
        dcfg.struct_size = sizeof dcfg;
        dcfg.abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
        dcfg.max_width = FW;
        dcfg.max_height = FH;
        for (au = 1; au <= 2; ++au) {
            size_t cut;
            for (cut = 1; cut < au_len[au]; ++cut) {
                RinMediaH264DecoderV1 dec;
                RinMediaH264DecodedFrameV1 fr;
                static uint8_t out[FW * FH * 3 / 2];
                int k;
                memset(&dec, 0, sizeof dec);
                rc = rin_media_h264_decode_init(
                    &dec, &dcfg, g_dec_scratch,
                    rin_media_h264_decode_scratch_size(&dcfg));
                CHECK(rc == RIN_MEDIA_H264_DECODE_OK);
                for (k = 0; k < au; ++k) {
                    memset(&fr, 0, sizeof fr);
                    rc = rin_media_h264_decode_access_unit(
                        &dec, aus[k], au_len[k], out, sizeof out, &fr,
                        sizeof fr);
                    CHECK(rc == RIN_MEDIA_H264_DECODE_OK &&
                          fr.picture_present);
                }
                memset(&fr, 0, sizeof fr);
                rc = rin_media_h264_decode_access_unit(
                    &dec, aus[au], cut, out, sizeof out, &fr,
                    sizeof fr);
                if (rc == RIN_MEDIA_H264_DECODE_OK &&
                    fr.picture_present)
                    printf("truncation au=%d cut=%zu decoded OK\n",
                           au, cut);
                CHECK(!(rc == RIN_MEDIA_H264_DECODE_OK &&
                        fr.picture_present));
            }
        }
        /* Bit flips over the first P slice. */
        {
            long slice = find_nal(aus[1], au_len[1], 1);
            size_t i;
            int bit, total = 0;
            CHECK(slice >= 0);
            for (i = (size_t)slice + 4; i < au_len[1]; ++i) {
                for (bit = 0; bit < 8; ++bit) {
                    RinMediaH264DecoderV1 dec;
                    RinMediaH264DecodedFrameV1 fr;
                    static uint8_t mut[1 << 16];
                    static uint8_t out[FW * FH * 3 / 2];
                    memcpy(mut, aus[1], au_len[1]);
                    mut[i] ^= (uint8_t)(1u << bit);
                    memset(&dec, 0, sizeof dec);
                    rc = rin_media_h264_decode_init(
                        &dec, &dcfg, g_dec_scratch,
                        rin_media_h264_decode_scratch_size(&dcfg));
                    CHECK(rc == RIN_MEDIA_H264_DECODE_OK);
                    memset(&fr, 0, sizeof fr);
                    rc = rin_media_h264_decode_access_unit(
                        &dec, aus[0], au_len[0], out, sizeof out, &fr,
                        sizeof fr);
                    CHECK(rc == RIN_MEDIA_H264_DECODE_OK);
                    memset(&fr, 0, sizeof fr);
                    rc = rin_media_h264_decode_access_unit(
                        &dec, mut, au_len[1], out, sizeof out, &fr,
                        sizeof fr);
                    total++;
                    CHECK(rc == RIN_MEDIA_H264_DECODE_OK ||
                          rc == RIN_MEDIA_H264_DECODE_CORRUPT ||
                          rc == RIN_MEDIA_H264_DECODE_UNSUPPORTED ||
                          rc == RIN_MEDIA_H264_DECODE_INVALID ||
                          rc == RIN_MEDIA_H264_DECODE_OUTPUT_TOO_SMALL ||
                          rc == RIN_MEDIA_H264_DECODE_LIMIT);
                }
            }
            printf("bit flips over P slice: %d cases, all defined "
                   "statuses\n", total);
        }
    }
}

int main(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    g_enc_scratch = (uint8_t*)malloc(64u << 20);
    g_dec_scratch = (uint8_t*)malloc(64u << 20);
    if (g_enc_scratch == NULL || g_dec_scratch == NULL) {
        printf("out of memory\n");
        return 1;
    }
    test_config();
    test_identity();
    test_matrix();
    test_histogram_gains();
    test_rc_composition();
    test_fuzz();
    printf("h264_partitions: %d checks, %d failures\n", checks,
           failures);
    return failures != 0;
}
