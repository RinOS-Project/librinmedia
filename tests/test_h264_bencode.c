/* SPDX-License-Identifier: MIT */
/* Standalone checks for the H.264 encoder's slice-35 B pictures
 * (rinmedia_h264_encode.c max_b_frames): the reorder machine,
 * both entropy modes, and B rate control. Verifies what the
 * library promises: B off is bit-identical to the pre-slice-35
 * encoder (stream hashes recorded before the slice was written
 * are pinned below), the config validation matrix (max_b_frames
 * above 3, an IDR interval below 2, and B combined with
 * lookahead all fail at config time, never silently
 * reinterpreted), reconstruction == in-house decode in
 * presentation order across b = 2/3 x CAVLC/CABAC x partitions
 * on/off x refs 1/3 on pan / mixed / scene-change /
 * local-motion content (this is also the spatial-direct check:
 * the encoder emits B_Direct_16x16, B_Direct_8x8 and B_Skip,
 * and any divergence from the decoder's derivation shows up as
 * a pixel mismatch), the structural delay and flush contract,
 * scene cuts and IDR intervals never straddled by a B picture,
 * a requested keyframe landing on the next anchor, POC LSB
 * wrap over a 140-picture GOP, AQ / CBR / VBR / CRF
 * composition with B as its own complexity class, determinism,
 * and failure atomicity of both the encode and the flush call.
 * FFmpeg byte-exactness of B streams was verified separately
 * during the slice; the in-house decoder is itself held
 * bit-exact against FFmpeg by test_h264_decode and
 * test_h264_bframes. */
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

#define MAXW 128
#define MAXH 96
#define MAXF 160

static uint8_t g_y[MAXW * MAXH], g_u[MAXW * MAXH / 4],
    g_v[MAXW * MAXH / 4];
static uint8_t g_au[1 << 22];
static uint8_t g_yuv[MAXW * MAXH * 3 / 2];

/* Sequence generators. 0: locally-moving block over a smooth
 * background, 1: pan, 2: scene change at frame 20, 3: mixed
 * (panning background, a counter-moving block and a translating
 * hash-noise patch), 4: translating hash noise, 5: static. The
 * bit-identity hashes below were recorded with exactly these
 * generators, so they must not drift. */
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
                if (f < 20) {
                    double fx = x - 1.25 * f, fy = y - 0.5 * f;
                    val = (int)(128 + 80 * sin(0.09 * fx) +
                                40 * cos(0.13 * fy));
                } else {
                    double fx = x + 0.75 * (f - 20),
                           fy = y - 1.0 * (f - 20);
                    val = (int)(110 + 60 * cos(0.21 * fx) +
                                55 * sin(0.17 * fy) +
                                20 * sin(0.05 * (x + y)));
                }
                break;
            case 3: {
                double fx = x - 0.75 * f, fy = y - 0.25 * f;
                int bx = w - 40 - (f * 2) % (w - 48), by = h / 2;
                val = (int)(122 + 65 * sin(0.1 * fx) +
                            35 * cos(0.12 * fy));
                if (x >= bx && x < bx + 32 && y >= by && y < by + 24)
                    val = (int)(70 + 85 * sin(0.28 * (x - bx)) *
                                      cos(0.26 * (y - by)));
                if (x >= 8 && x < 40 && y >= 8 && y < 32) {
                    uint32_t s = (uint32_t)(((x + f) * 73 + y * 149 +
                                             (x + f) * y) & 0xffff);
                    s ^= s >> 7;
                    s *= 2654435761u;
                    s ^= s >> 11;
                    val = (int)(s >> 24);
                }
                break;
            }
            case 5:
                val = (int)(120 + 50 * sin(0.11 * x) +
                            30 * cos(0.07 * y));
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

typedef struct Pic {
    int type, pres, dec, fn, qp, call, keyframe;
    long poc, bytes;
} Pic;

typedef struct Run {
    long total;
    int n; /* pictures emitted */
    Pic pics[MAXF];
    long hist[5]; /* B macroblocks: skip direct l0 l1 bi */
    long b_mbs, b_pics;
    double sse;           /* luma, all pictures */
    double sse_pres[MAXF];
    int decode_fail;      /* 0, or a stage code */
    int mismatch;         /* decoded pictures != reconstruction */
    int decoded;
    int qp_min, qp_max;
    uint32_t clamped_end;
    uint8_t* stream;
    size_t stream_len;
    int zero_calls;       /* encode calls that only queued */
    int atomicity_fail;
    uint8_t* recon; /* presentation order, caller may free */
} Run;

/* Encode nf frames of seq under cfg (already sized w x h),
 * draining with flush, then decode every access unit with the
 * in-house decoder and compare presentation-order output
 * against the encoder reconstruction captured per picture.
 * fail_call >= 0 first attempts that encode call with an
 * 8-byte span (and, when fail_call == nf, the first flush
 * call); force_before >= 0 requests a keyframe before feeding
 * that frame. The stream is kept in r.stream (caller frees). */
static Run run_cfg(RinMediaH264EncodeConfigV1 cfg, int seq, int nf,
                   int fail_call, int force_before)
{
    Run r;
    int w = (int)cfg.width, h = (int)cfg.height;
    size_t fbytes = (size_t)w * h * 3u / 2u;
    RinMediaH264EncoderV1 enc;
    uint8_t* scratch = NULL;
    uint8_t* recon = NULL;
    size_t au_off[MAXF + 1];
    int f, rc;
    memset(&r, 0, sizeof r);
    r.qp_min = 99;
    r.qp_max = -1;
    if (!rin_media_h264_encode_config_valid(&cfg)) {
        r.decode_fail = 2;
        return r;
    }
    scratch = (uint8_t*)malloc(rin_media_h264_encode_scratch_size(&cfg));
    recon = (uint8_t*)calloc((size_t)nf, fbytes);
    r.stream = (uint8_t*)malloc(1u << 22);
    memset(&enc, 0, sizeof enc);
    if (scratch == NULL || recon == NULL || r.stream == NULL ||
        rin_media_h264_encode_init(
            &enc, &cfg, scratch,
            rin_media_h264_encode_scratch_size(&cfg)) !=
            RIN_MEDIA_H264_ENCODE_OK) {
        r.decode_fail = 3;
        free(scratch);
        free(recon);
        return r;
    }
    for (f = 0; f < nf + MAXF; ++f) {
        size_t written = 0;
        RinMediaH264EncodeStatsV1 st;
        if (f < nf) {
            gen_frame(seq, f, w, h);
            if (f == force_before)
                (void)rin_media_h264_encode_request_keyframe(&enc);
            if (f == fail_call) {
                size_t w2 = 777;
                rc = rin_media_h264_encode_frame(
                    &enc, g_y, w, g_u, w / 2, g_v, w / 2, g_au, 8,
                    &w2);
                if (rc == RIN_MEDIA_H264_ENCODE_OK && w2 == 0) {
                    /* A call that only queues needs no output span:
                     * it succeeds, and the frame is in. */
                    ++r.zero_calls;
                    continue;
                }
                if (rc != RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL ||
                    w2 != 0)
                    r.atomicity_fail = 1;
                gen_frame(seq, f, w, h);
            }
            rc = rin_media_h264_encode_frame(&enc, g_y, w, g_u, w / 2,
                                             g_v, w / 2, g_au,
                                             sizeof g_au, &written);
        } else {
            if (f == fail_call) {
                size_t w2 = 777;
                rc = rin_media_h264_encode_flush(&enc, g_au, 8, &w2);
                if (rc != RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL ||
                    w2 != 0)
                    r.atomicity_fail = 1;
            }
            rc = rin_media_h264_encode_flush(&enc, g_au, sizeof g_au,
                                             &written);
        }
        if (rc != RIN_MEDIA_H264_ENCODE_OK) {
            r.decode_fail = 5;
            break;
        }
        if (written == 0) {
            if (f >= nf) break; /* drained */
            ++r.zero_calls;
            continue;
        }
        st.struct_size = sizeof st;
        if (rin_media_h264_encode_stats(&enc, &st, sizeof st) !=
            RIN_MEDIA_H264_ENCODE_OK) {
            r.decode_fail = 6;
            break;
        }
        {
            Pic* p = &r.pics[r.n];
            const uint8_t* ry =
                st.last_picture_type == RIN_MEDIA_H264_PICTURE_B
                    ? enc.recon_y : enc.ref_y;
            const uint8_t* ru =
                st.last_picture_type == RIN_MEDIA_H264_PICTURE_B
                    ? enc.recon_u : enc.ref_u;
            const uint8_t* rv =
                st.last_picture_type == RIN_MEDIA_H264_PICTURE_B
                    ? enc.recon_v : enc.ref_v;
            long i;
            p->type = (int)st.last_picture_type;
            p->pres = (int)st.last_presentation_index;
            p->dec = (int)st.last_decode_index;
            p->fn = (int)st.last_frame_num;
            p->qp = (int)st.last_frame_qp;
            p->poc = (long)st.last_poc;
            p->bytes = (long)written;
            p->call = f;
            p->keyframe =
                rin_media_h264_encode_last_frame_keyframe(&enc);
            if (p->pres < 0 || p->pres >= nf || p->dec != r.n) {
                r.decode_fail = 7;
                break;
            }
            memcpy(recon + (size_t)p->pres * fbytes, ry,
                   (size_t)w * h);
            memcpy(recon + (size_t)p->pres * fbytes + (size_t)w * h,
                   ru, (size_t)w * h / 4u);
            memcpy(recon + (size_t)p->pres * fbytes +
                       (size_t)w * h * 5u / 4u,
                   rv, (size_t)w * h / 4u);
            gen_frame(seq, p->pres, w, h);
            for (i = 0; i < (long)w * h; ++i) {
                int d = (int)ry[i] - (int)g_y[i];
                r.sse += (double)d * d;
                r.sse_pres[p->pres] += (double)d * d;
            }
            if (p->type == RIN_MEDIA_H264_PICTURE_B) {
                r.hist[0] += st.mb_skip;
                r.hist[1] += st.mb_b_direct;
                r.hist[2] += st.mb_b_l0;
                r.hist[3] += st.mb_b_l1;
                r.hist[4] += st.mb_b_bi;
                r.b_mbs += (long)(w / 16) * (h / 16);
                ++r.b_pics;
            }
            if (p->qp < r.qp_min) r.qp_min = p->qp;
            if (p->qp > r.qp_max) r.qp_max = p->qp;
            r.clamped_end = st.rc_clamped_bits;
        }
        au_off[r.n] = r.stream_len;
        memcpy(r.stream + r.stream_len, g_au, written);
        r.stream_len += written;
        r.total += (long)written;
        ++r.n;
    }
    au_off[r.n] = r.stream_len;
    free(scratch);
    if (r.decode_fail != 0 || r.n != nf) {
        if (r.decode_fail == 0) r.decode_fail = 8;
        free(recon);
        return r;
    }
    /* Decode: one access unit per call in decode order, then the
     * decoder flush; output must be the reconstruction in
     * presentation order, byte for byte. */
    {
        RinMediaH264DecodeConfigV1 dcfg;
        RinMediaH264DecoderV1* dec =
            (RinMediaH264DecoderV1*)malloc(sizeof *dec);
        uint8_t* dscratch;
        memset(&dcfg, 0, sizeof dcfg);
        dcfg.struct_size = sizeof dcfg;
        dcfg.abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
        dcfg.max_width = (uint32_t)w;
        dcfg.max_height = (uint32_t)h;
        dscratch =
            (uint8_t*)malloc(rin_media_h264_decode_scratch_size(&dcfg));
        memset(dec, 0, sizeof *dec);
        if (dscratch == NULL ||
            rin_media_h264_decode_init(
                dec, &dcfg, dscratch,
                rin_media_h264_decode_scratch_size(&dcfg)) !=
                RIN_MEDIA_H264_DECODE_OK) {
            r.decode_fail = 9;
            free(dec);
            free(dscratch);
            free(recon);
            return r;
        }
        for (f = 0; f < r.n + MAXF; ++f) {
            RinMediaH264DecodedFrameV1 fr;
            memset(&fr, 0, sizeof fr);
            fr.struct_size = sizeof fr;
            if (f < r.n)
                rc = rin_media_h264_decode_access_unit(
                    dec, r.stream + au_off[f], au_off[f + 1] - au_off[f],
                    g_yuv, sizeof g_yuv, &fr, sizeof fr);
            else
                rc = rin_media_h264_decode_flush(
                    dec, g_yuv, sizeof g_yuv, &fr, sizeof fr);
            if (rc != RIN_MEDIA_H264_DECODE_OK) {
                r.decode_fail = 10;
                break;
            }
            if (!fr.picture_present) {
                if (f >= r.n) break;
                continue;
            }
            if (r.decoded >= nf ||
                memcmp(g_yuv, recon + (size_t)r.decoded * fbytes,
                       fbytes) != 0)
                ++r.mismatch;
            ++r.decoded;
        }
        free(dec);
        free(dscratch);
    }
    r.recon = recon;
    return r;
}

static void run_free(Run* r)
{
    free(r->stream);
    free(r->recon);
    r->stream = NULL;
    r->recon = NULL;
}

static double psnr_of(double sse, long pixels)
{
    if (sse <= 0.0) return 99.0;
    return 10.0 * log10(255.0 * 255.0 / (sse / (double)pixels));
}

/* Type of the picture at a presentation index, or -1. */
static int type_at(const Run* r, int pres)
{
    int i;
    for (i = 0; i < r->n; ++i)
        if (r->pics[i].pres == pres) return r->pics[i].type;
    return -1;
}

static const Pic* pic_at(const Run* r, int pres)
{
    int i;
    for (i = 0; i < r->n; ++i)
        if (r->pics[i].pres == pres) return &r->pics[i];
    return NULL;
}

/* Invariants every B run must hold, whatever the content: every
 * presentation index emitted exactly once, decode indices dense,
 * a B picture's neighbouring anchors in presentation order are
 * both already coded when it is (and the following one is never
 * an IDR, so no B straddles a cut or an interval boundary), POC
 * is 2 * (pres - GOP IDR pres), and frame_num follows clause
 * 7.4.3 (references increment, a B carries the next reference's
 * value). Returns the number of violations. */
static int invariants(const Run* r, int nf)
{
    int bad = 0, i, pres;
    int seen[MAXF];
    memset(seen, 0, sizeof seen);
    for (i = 0; i < r->n; ++i) {
        if (r->pics[i].pres < 0 || r->pics[i].pres >= nf ||
            seen[r->pics[i].pres])
            ++bad;
        else
            seen[r->pics[i].pres] = 1;
        if (r->pics[i].dec != i) ++bad;
        if (r->pics[i].keyframe !=
            (r->pics[i].type == RIN_MEDIA_H264_PICTURE_I))
            ++bad;
    }
    for (pres = 0; pres < nf; ++pres)
        if (!seen[pres]) ++bad;
    for (i = 0; i < r->n; ++i) {
        const Pic* p = &r->pics[i];
        int idr = 0, q;
        for (q = p->pres; q >= 0; --q)
            if (type_at(r, q) == RIN_MEDIA_H264_PICTURE_I) {
                idr = q;
                break;
            }
        if (p->poc != 2L * (p->pres - idr)) ++bad;
        if (p->type == RIN_MEDIA_H264_PICTURE_B) {
            int lo = p->pres - 1, hi = p->pres + 1;
            while (lo >= 0 &&
                   type_at(r, lo) == RIN_MEDIA_H264_PICTURE_B)
                --lo;
            while (hi < nf &&
                   type_at(r, hi) == RIN_MEDIA_H264_PICTURE_B)
                ++hi;
            if (lo < 0 || hi >= nf) {
                ++bad;
                continue;
            }
            if (type_at(r, hi) == RIN_MEDIA_H264_PICTURE_I) ++bad;
            if (pic_at(r, lo)->dec > p->dec ||
                pic_at(r, hi)->dec > p->dec)
                ++bad;
        }
    }
    /* frame_num in decode order. */
    {
        int prev_ref = -1;
        for (i = 0; i < r->n; ++i) {
            const Pic* p = &r->pics[i];
            if (p->type == RIN_MEDIA_H264_PICTURE_I) {
                if (p->fn != 0) ++bad;
                prev_ref = 0;
            } else if (prev_ref >= 0) {
                if (p->fn != ((prev_ref + 1) & 15)) ++bad;
                if (p->type == RIN_MEDIA_H264_PICTURE_P)
                    prev_ref = p->fn;
            }
        }
    }
    return bad;
}

/* --- B-off bit identity: FNV-1a over every access unit, hashes
 * recorded 2026-12-10 against the encoder as it stood before
 * any slice-35 edit (128x96, qp 28, idr_interval 10). --- */
static uint64_t fnv1a(uint64_t h, const uint8_t* p, size_t n)
{
    size_t i;
    for (i = 0; i < n; ++i) {
        h ^= p[i];
        h *= 1099511628211ull;
    }
    return h;
}

static void check_baseline(const char* name,
                           RinMediaH264EncodeConfigV1 cfg, int seq,
                           int nf, long bytes, uint64_t hash)
{
    RinMediaH264EncoderV1 enc;
    uint8_t* scratch =
        (uint8_t*)malloc(rin_media_h264_encode_scratch_size(&cfg));
    uint64_t h = 1469598103934665603ull;
    long tot = 0;
    int f, bad = 0;
    memset(&enc, 0, sizeof enc);
    if (scratch == NULL ||
        rin_media_h264_encode_init(
            &enc, &cfg, scratch,
            rin_media_h264_encode_scratch_size(&cfg)) !=
            RIN_MEDIA_H264_ENCODE_OK)
        bad = 1;
    for (f = 0; !bad && f < nf; ++f) {
        size_t written = 0;
        gen_frame(seq, f, 128, 96);
        if (rin_media_h264_encode_frame(&enc, g_y, 128, g_u, 64, g_v,
                                        64, g_au, sizeof g_au,
                                        &written) !=
            RIN_MEDIA_H264_ENCODE_OK)
            bad = 1;
        h = fnv1a(h, g_au, written);
        tot += (long)written;
    }
    printf("b-off %-11s bytes=%ld fnv=0x%016llx\n", name, tot,
           (unsigned long long)h);
    CHECK(!bad && tot == bytes && h == hash);
    free(scratch);
}

int main(void)
{
    static const char* names[6] = {"local", "pan", "scene",
                                   "mixed", "noise", "static"};
    int i;

    /* --- config validation --- */
    {
        RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
        c.max_b_frames = 3;
        CHECK(rin_media_h264_encode_config_valid(&c));
        c.max_b_frames = 4;
        CHECK(!rin_media_h264_encode_config_valid(&c));
        CHECK(rin_media_h264_encode_scratch_size(&c) == 0);
        c.max_b_frames = 2;
        c.idr_interval = 1;
        CHECK(!rin_media_h264_encode_config_valid(&c));
        c.idr_interval = 0;
        CHECK(!rin_media_h264_encode_config_valid(&c));
        c.idr_interval = 2;
        CHECK(rin_media_h264_encode_config_valid(&c));
        /* Lookahead + B is a typed refusal (see the header: the
         * planner prices a presentation-order I/P window and its
         * inter proxy is a P proxy, not a bi-predictive one). */
        c.idr_interval = 30;
        c.target_bitrate = 100000;
        c.frame_rate = 30;
        c.lookahead_frames = 10;
        CHECK(!rin_media_h264_encode_config_valid(&c));
        c.max_b_frames = 0;
        CHECK(rin_media_h264_encode_config_valid(&c));
        c.max_b_frames = 3;
        c.lookahead_frames = 0;
        CHECK(rin_media_h264_encode_config_valid(&c));
        c.entropy_mode = 1;
        c.sub_partitions = 1;
        c.max_ref_frames = 4;
        c.aq_strength = 1000;
        CHECK(rin_media_h264_encode_config_valid(&c));
    }

    /* --- B off: bit-identical to the pre-slice encoder --- */
    {
        RinMediaH264EncodeConfigV1 c = make_cfg(128, 96);
        c.idr_interval = 10;
        check_baseline("cavlc-fixed", c, 1, 16, 2679,
                       0xbead1cc219a228fdull);
        c = make_cfg(128, 96);
        c.idr_interval = 10;
        c.entropy_mode = 1;
        c.sub_partitions = 1;
        c.max_ref_frames = 3;
        check_baseline("cabac-part3", c, 3, 12, 4027,
                       0x65f817defb2c53e3ull);
        c = make_cfg(128, 96);
        c.idr_interval = 10;
        c.target_bitrate = 200000;
        c.frame_rate = 30;
        check_baseline("cbr", c, 0, 16, 9691, 0xfe44fc75cc4220e7ull);
        c = make_cfg(128, 96);
        c.idr_interval = 10;
        c.rc_mode = RIN_MEDIA_H264_RC_CRF;
        c.crf = 28000;
        c.entropy_mode = 1;
        check_baseline("crf-cabac", c, 1, 12, 1870,
                       0x489092ae305b8799ull);
    }

    /* --- conformance matrix: b 2/3 x CAVLC/CABAC x partitions
     * on/off x refs 1/3, contents rotating so every combination
     * meets real motion and the scene change is crossed by
     * several of them. 96x64 keeps the suite in minutes. --- */
    {
        static const int seqs[4] = {1, 3, 0, 2};
        int b, ent, sub, refs, k = 0;
        long hist[5] = {0, 0, 0, 0, 0}, b_mbs = 0;
        for (b = 2; b <= 3; ++b)
            for (ent = 0; ent <= 1; ++ent)
                for (sub = 0; sub <= 1; ++sub)
                    for (refs = 1; refs <= 3; refs += 2, ++k) {
                        RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
                        int seq = seqs[k % 4];
                        int nf = seq == 2 ? 30 : 14;
                        Run r;
                        c.max_b_frames = (uint32_t)b;
                        c.entropy_mode = (uint32_t)ent;
                        c.sub_partitions = (uint32_t)sub;
                        c.max_ref_frames = (uint32_t)refs;
                        c.idr_interval = 60;
                        r = run_cfg(c, seq, nf, -1, -1);
                        printf("b%d %s sub%d refs%d %-6s %2df %6ldB "
                               "psnr %.2f B-pics %ld skip/dir/l0/l1/"
                               "bi %ld/%ld/%ld/%ld/%ld\n",
                               b, ent ? "cabac" : "cavlc", sub, refs,
                               names[seq], nf, r.total,
                               psnr_of(r.sse, (long)96 * 64 * nf),
                               r.b_pics, r.hist[0], r.hist[1],
                               r.hist[2], r.hist[3], r.hist[4]);
                        CHECK(r.decode_fail == 0);
                        CHECK(r.mismatch == 0 && r.decoded == nf);
                        CHECK(invariants(&r, nf) == 0);
                        CHECK(r.b_pics > 0);
                        for (i = 0; i < 5; ++i) hist[i] += r.hist[i];
                        b_mbs += r.b_mbs;
                        run_free(&r);
                    }
        printf("matrix B histogram: skip %.1f%% direct %.1f%% l0 "
               "%.1f%% l1 %.1f%% bi/mixed %.1f%% of %ld B MBs\n",
               100.0 * hist[0] / b_mbs, 100.0 * hist[1] / b_mbs,
               100.0 * hist[2] / b_mbs, 100.0 * hist[3] / b_mbs,
               100.0 * hist[4] / b_mbs, b_mbs);
        /* Direct and skip are really emitted (and the pixel
         * equality above is what verifies the derivation), and
         * every direction wins somewhere. */
        CHECK(hist[0] > 0 && hist[1] > 0 && hist[2] > 0 &&
              hist[3] > 0 && hist[4] > 0);
    }

    /* --- structural delay and the flush contract. An anchor is
     * coded by the call it arrives in; a B picture emerges
     * max_b_frames + 1 calls after arrival in steady state; the
     * opening segment queues max_b_frames calls; flush makes the
     * last queued frame the final anchor, emits the remaining B
     * pictures one per call, then returns 0 bytes. --- */
    {
        int b;
        for (b = 1; b <= 3; ++b) {
            RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
            Run r;
            int nf = 4 * (b + 1) + 2; /* tail is not a full segment */
            c.max_b_frames = (uint32_t)b;
            c.idr_interval = 60;
            r = run_cfg(c, 1, nf, -1, -1);
            printf("delay b%d: %d frames, %d queueing calls, order",
                   b, nf, r.zero_calls);
            for (i = 0; i < r.n; ++i)
                printf(" %c%d@%d", "IPB"[r.pics[i].type],
                       r.pics[i].pres, r.pics[i].call);
            printf("\n");
            CHECK(r.decode_fail == 0 && r.mismatch == 0);
            CHECK(invariants(&r, nf) == 0);
            CHECK(r.zero_calls == b);
            /* Steady state: anchor b+1 coded on arrival, the B
             * pictures before it one per following call, each
             * max_b + 1 calls after its own arrival. */
            CHECK(pic_at(&r, b + 1)->call == b + 1);
            for (i = 1; i <= b; ++i) {
                CHECK(type_at(&r, i) == RIN_MEDIA_H264_PICTURE_B);
                CHECK(pic_at(&r, i)->call == i + b + 1);
            }
            CHECK(pic_at(&r, 2 * (b + 1))->call == 2 * (b + 1));
            /* Flush: the last frame is the final anchor. */
            CHECK(type_at(&r, nf - 1) == RIN_MEDIA_H264_PICTURE_P);
            run_free(&r);
        }
        /* Degenerate lengths: one frame, two frames. */
        for (i = 1; i <= 2; ++i) {
            RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
            Run r;
            c.max_b_frames = 3;
            r = run_cfg(c, 1, i, -1, -1);
            CHECK(r.decode_fail == 0 && r.mismatch == 0 &&
                  r.decoded == i);
            CHECK(type_at(&r, 0) == RIN_MEDIA_H264_PICTURE_I);
            if (i == 2)
                CHECK(type_at(&r, 1) == RIN_MEDIA_H264_PICTURE_P);
            run_free(&r);
        }
    }

    /* --- scene cut, IDR interval, requested keyframe: no B
     * picture straddles any of them (the invariants checker
     * asserts the following anchor is never an IDR); the cut is
     * detected on source frames and the pictures before it drain
     * as a P chain in presentation order; the interval lands
     * exactly on its presentation index even when that is not on
     * the anchor grid. --- */
    {
        RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
        Run r;
        c.max_b_frames = 3;
        c.entropy_mode = 1;
        c.sub_partitions = 1;
        c.max_ref_frames = 3;
        c.idr_interval = 60;
        r = run_cfg(c, 2, 30, -1, -1);
        printf("cut: order");
        for (i = 0; i < r.n; ++i)
            printf(" %c%d", "IPB"[r.pics[i].type], r.pics[i].pres);
        printf("\n");
        CHECK(r.decode_fail == 0 && r.mismatch == 0);
        CHECK(invariants(&r, 30) == 0);
        CHECK(type_at(&r, 20) == RIN_MEDIA_H264_PICTURE_I);
        CHECK(type_at(&r, 17) == RIN_MEDIA_H264_PICTURE_P &&
              type_at(&r, 18) == RIN_MEDIA_H264_PICTURE_P &&
              type_at(&r, 19) == RIN_MEDIA_H264_PICTURE_P);
        CHECK(pic_at(&r, 17)->dec < pic_at(&r, 18)->dec &&
              pic_at(&r, 18)->dec < pic_at(&r, 19)->dec &&
              pic_at(&r, 19)->dec < pic_at(&r, 20)->dec);
        CHECK(type_at(&r, 21) == RIN_MEDIA_H264_PICTURE_B);
        run_free(&r);

        c = make_cfg(96, 64);
        c.max_b_frames = 3;
        c.sub_partitions = 1;
        c.max_ref_frames = 2;
        c.idr_interval = 10; /* 10 and 20 are off the 4-grid */
        r = run_cfg(c, 1, 26, -1, -1);
        CHECK(r.decode_fail == 0 && r.mismatch == 0);
        CHECK(invariants(&r, 26) == 0);
        CHECK(type_at(&r, 0) == RIN_MEDIA_H264_PICTURE_I &&
              type_at(&r, 10) == RIN_MEDIA_H264_PICTURE_I &&
              type_at(&r, 20) == RIN_MEDIA_H264_PICTURE_I);
        CHECK(type_at(&r, 9) == RIN_MEDIA_H264_PICTURE_P &&
              type_at(&r, 19) == RIN_MEDIA_H264_PICTURE_P);
        run_free(&r);

        /* Requested keyframe before frame 5 with b = 2: the next
         * anchor (6) becomes the IDR and 4, 5 drain as P. */
        c = make_cfg(96, 64);
        c.max_b_frames = 2;
        c.idr_interval = 60;
        r = run_cfg(c, 1, 16, -1, 5);
        printf("force: order");
        for (i = 0; i < r.n; ++i)
            printf(" %c%d", "IPB"[r.pics[i].type], r.pics[i].pres);
        printf("\n");
        CHECK(r.decode_fail == 0 && r.mismatch == 0);
        CHECK(invariants(&r, 16) == 0);
        CHECK(type_at(&r, 6) == RIN_MEDIA_H264_PICTURE_I);
        CHECK(type_at(&r, 4) == RIN_MEDIA_H264_PICTURE_P &&
              type_at(&r, 5) == RIN_MEDIA_H264_PICTURE_P);
        run_free(&r);
    }

    /* --- POC LSB wrap: 140 pictures in one GOP wraps the 8-bit
     * pic_order_cnt_lsb (128 pictures); the decoder's MSB
     * derivation must still order every picture, and frame_num
     * wraps several times on the way. --- */
    {
        RinMediaH264EncodeConfigV1 c = make_cfg(64, 48);
        Run r;
        c.max_b_frames = 2;
        c.idr_interval = 300;
        r = run_cfg(c, 1, 140, -1, -1);
        printf("poc wrap: %d pics, %ldB, last poc %ld\n", r.n,
               r.total, r.n ? pic_at(&r, 139)->poc : -1L);
        CHECK(r.decode_fail == 0 && r.mismatch == 0 &&
              r.decoded == 140);
        CHECK(invariants(&r, 140) == 0);
        CHECK(pic_at(&r, 139)->poc == 278);
        run_free(&r);
    }

    /* --- AQ inside B slices, both entropy modes; static content
     * (skip/direct heavy); noise, where the source-domain cut
     * rule makes every picture an IDR and the machine must still
     * drain exactly. --- */
    {
        int ent;
        for (ent = 0; ent <= 1; ++ent) {
            RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
            Run r;
            c.max_b_frames = 3;
            c.entropy_mode = (uint32_t)ent;
            c.sub_partitions = 1;
            c.max_ref_frames = 3;
            c.aq_strength = 1000;
            c.idr_interval = 60;
            r = run_cfg(c, 3, 14, -1, -1);
            CHECK(r.decode_fail == 0 && r.mismatch == 0);
            CHECK(invariants(&r, 14) == 0);
            run_free(&r);
        }
        {
            RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
            Run r;
            c.max_b_frames = 3;
            c.entropy_mode = 1;
            c.idr_interval = 60;
            r = run_cfg(c, 5, 13, -1, -1);
            printf("static: %ldB, B skip %ld of %ld MBs\n", r.total,
                   r.hist[0], r.b_mbs);
            CHECK(r.decode_fail == 0 && r.mismatch == 0);
            CHECK(r.hist[0] * 2 >= r.b_mbs); /* mostly skip */
            run_free(&r);
            c = make_cfg(96, 64);
            c.max_b_frames = 2;
            c.idr_interval = 60;
            r = run_cfg(c, 4, 8, -1, -1);
            printf("noise: %ldB, %d pics (source cut every frame)\n",
                   r.total, r.n);
            CHECK(r.decode_fail == 0 && r.mismatch == 0 &&
                  r.decoded == 8);
            run_free(&r);
        }
    }

    /* --- determinism and failure atomicity: the same input
     * twice is the same bytes; an 8-byte span on an encode call
     * that would emit and on the first flush call each change
     * nothing, and a call that only queues needs no span at
     * all. --- */
    {
        RinMediaH264EncodeConfigV1 c = make_cfg(96, 64);
        Run a, b, f1, f2, f3;
        c.max_b_frames = 3;
        c.entropy_mode = 1;
        c.sub_partitions = 1;
        c.max_ref_frames = 3;
        c.idr_interval = 60;
        a = run_cfg(c, 3, 14, -1, -1);
        b = run_cfg(c, 3, 14, -1, -1);
        f1 = run_cfg(c, 3, 14, 4, -1);  /* emitting call (anchor) */
        f2 = run_cfg(c, 3, 14, 2, -1);  /* queueing call */
        f3 = run_cfg(c, 3, 14, 14, -1); /* first flush call */
        CHECK(a.decode_fail == 0 && a.mismatch == 0);
        CHECK(b.stream_len == a.stream_len &&
              memcmp(b.stream, a.stream, a.stream_len) == 0);
        CHECK(f1.atomicity_fail == 0 &&
              f1.stream_len == a.stream_len &&
              memcmp(f1.stream, a.stream, a.stream_len) == 0);
        CHECK(f2.atomicity_fail == 0 &&
              f2.stream_len == a.stream_len &&
              memcmp(f2.stream, a.stream, a.stream_len) == 0);
        CHECK(f3.atomicity_fail == 0 &&
              f3.stream_len == a.stream_len &&
              memcmp(f3.stream, a.stream, a.stream_len) == 0);
        run_free(&a);
        run_free(&b);
        run_free(&f1);
        run_free(&f2);
        run_free(&f3);
    }

    /* --- fixed-QP size and quality, b = 0/2/3 at the same
     * configured QP (anchors at that QP, B pictures at QP + 2:
     * they are never referenced, so their distortion does not
     * propagate). Same partition tree and reference count in all
     * three, so the only change is the picture typing. --- */
    {
        static const int seqs[4] = {0, 1, 2, 3};
        int s, b;
        for (s = 0; s < 4; ++s) {
            long base = 0;
            double base_psnr = 0.0;
            for (b = 0; b <= 3; b += (b == 0 ? 2 : 1)) {
                RinMediaH264EncodeConfigV1 c = make_cfg(128, 96);
                Run r;
                double p;
                c.max_b_frames = (uint32_t)b;
                c.sub_partitions = 1;
                c.max_ref_frames = 3;
                c.idr_interval = 60;
                r = run_cfg(c, seqs[s], 24, -1, -1);
                p = psnr_of(r.sse, (long)128 * 96 * 24);
                printf("fixed28 %-6s b%d %6ldB psnr %.2f", names[seqs[s]],
                       b, r.total, p);
                if (b == 0) {
                    base = r.total;
                    base_psnr = p;
                    printf("\n");
                } else {
                    printf("  (%+.1f%% bytes, %+.2f dB) B hist "
                           "skip/dir/l0/l1/bi %ld/%ld/%ld/%ld/%ld\n",
                           100.0 * ((double)r.total / base - 1.0),
                           p - base_psnr, r.hist[0], r.hist[1],
                           r.hist[2], r.hist[3], r.hist[4]);
                    /* Where motion is global (pan, scene) B
                     * pictures are a clear win at the same
                     * configured QP. Where the picture is mostly
                     * static with one fast block (local) or carries
                     * a hash-noise patch whose exact vector the
                     * search only finds at short distance (mixed),
                     * the anchors' longer prediction distance
                     * costs more than the B pictures save at fixed
                     * QP -- measured +4..+10% bytes, no pyramid and
                     * no adaptive B placement being the stated
                     * limits -- so the bar there is that the loss
                     * stays in that class and quality stays close,
                     * not a win this slice does not have. */
                    if (seqs[s] == 1 || seqs[s] == 2)
                        CHECK(r.total < base);
                    else
                        CHECK(r.total <= base * 112 / 100);
                    CHECK(p >= base_psnr - 1.5);
                }
                CHECK(r.decode_fail == 0 && r.mismatch == 0);
                run_free(&r);
            }
        }
        /* CABAC spot check of the same comparison. */
        {
            long base = 0;
            for (b = 0; b <= 3; b += 3) {
                RinMediaH264EncodeConfigV1 c = make_cfg(128, 96);
                Run r;
                c.max_b_frames = (uint32_t)b;
                c.entropy_mode = 1;
                c.sub_partitions = 1;
                c.max_ref_frames = 3;
                c.idr_interval = 60;
                r = run_cfg(c, 1, 24, -1, -1);
                printf("fixed28 pan cabac b%d %6ldB psnr %.2f\n", b,
                       r.total, psnr_of(r.sse, (long)128 * 96 * 24));
                if (b == 0) base = r.total;
                else CHECK(r.total < base);
                CHECK(r.decode_fail == 0 && r.mismatch == 0);
                run_free(&r);
            }
        }
    }

    /* --- rate control with B as its own complexity class (B
     * priced at the inter QP + 2, the GOP average counting every
     * picture). CBR targets are the ratectl suite's; the bar is
     * the same +-10% band P-only holds there. Noise is not a CBR
     * case here: the source-domain cut rule makes it all-IDR, so
     * it would measure the intra class, not B. --- */
    {
        static const int seqs[3] = {0, 1, 2};
        static const uint32_t targets[3] = {100000, 100000, 200000};
        int s;
        for (s = 0; s < 3; ++s) {
            RinMediaH264EncodeConfigV1 c = make_cfg(128, 96);
            Run r;
            double err;
            c.max_b_frames = 3;
            c.target_bitrate = targets[s];
            c.frame_rate = 30;
            c.idr_interval = 30;
            r = run_cfg(c, seqs[s], 90, -1, -1);
            err = ((double)r.total * 8.0 / 3.0 - targets[s]) /
                  targets[s];
            printf("cbr b3 %-6s @%u: err %+.1f%% qp %d..%d psnr "
                   "%.2f clamped %u B-pics %ld\n",
                   names[seqs[s]], targets[s], err * 100.0, r.qp_min,
                   r.qp_max, psnr_of(r.sse, (long)128 * 96 * 90),
                   r.clamped_end, r.b_pics);
            CHECK(r.decode_fail == 0 && r.mismatch == 0);
            CHECK(invariants(&r, 90) == 0);
            CHECK(err >= -0.10 && err <= 0.10);
            run_free(&r);
        }
        /* CBR in CABAC with partitions and AQ, and b = 2. */
        {
            RinMediaH264EncodeConfigV1 c = make_cfg(128, 96);
            Run r;
            double err;
            c.max_b_frames = 2;
            c.entropy_mode = 1;
            c.sub_partitions = 1;
            c.max_ref_frames = 3;
            c.aq_strength = 1000;
            c.target_bitrate = 150000;
            c.frame_rate = 30;
            c.idr_interval = 30;
            r = run_cfg(c, 3, 60, -1, -1);
            err = ((double)r.total * 8.0 / 2.0 - 150000.0) / 150000.0;
            printf("cbr b2 mixed cabac+sub+aq @150000: err %+.1f%% "
                   "qp %d..%d psnr %.2f clamped %u\n",
                   err * 100.0, r.qp_min, r.qp_max,
                   psnr_of(r.sse, (long)128 * 96 * 60),
                   r.clamped_end);
            CHECK(r.decode_fail == 0 && r.mismatch == 0);
            CHECK(err >= -0.10 && err <= 0.10);
            run_free(&r);
        }
        /* VBR average accuracy and CRF across the cut, each
         * against its B-off run at the same settings. */
        {
            RinMediaH264EncodeConfigV1 c;
            Run v, v0, r, r0;
            double err, pre, post, pre0, post0, sse_pre = 0.0,
                sse_post = 0.0, sse_pre0 = 0.0, sse_post0 = 0.0;
            c = make_cfg(128, 96);
            c.rc_mode = RIN_MEDIA_H264_RC_VBR;
            c.target_bitrate = 150000;
            c.max_bitrate = 300000;
            c.frame_rate = 30;
            c.idr_interval = 30;
            c.max_b_frames = 3;
            v = run_cfg(c, 2, 60, -1, -1);
            c.max_b_frames = 0;
            v0 = run_cfg(c, 2, 60, -1, -1);
            err = ((double)v.total * 8.0 / 2.0 - 150000.0) / 150000.0;
            printf("vbr scene @150000/300000: b3 err %+.1f%% psnr "
                   "%.2f, b0 %ldB psnr %.2f\n",
                   err * 100.0, psnr_of(v.sse, (long)128 * 96 * 60),
                   v0.total, psnr_of(v0.sse, (long)128 * 96 * 60));
            CHECK(v.decode_fail == 0 && v.mismatch == 0);
            CHECK(err >= -0.10 && err <= 0.10);
            run_free(&v);
            run_free(&v0);

            c = make_cfg(128, 96);
            c.rc_mode = RIN_MEDIA_H264_RC_CRF;
            c.crf = 28000;
            c.idr_interval = 60;
            c.max_b_frames = 3;
            r = run_cfg(c, 2, 60, -1, -1);
            c.max_b_frames = 0;
            r0 = run_cfg(c, 2, 60, -1, -1);
            for (i = 0; i < 60; ++i) {
                if (i < 20) {
                    sse_pre += r.sse_pres[i];
                    sse_pre0 += r0.sse_pres[i];
                } else {
                    sse_post += r.sse_pres[i];
                    sse_post0 += r0.sse_pres[i];
                }
            }
            pre = psnr_of(sse_pre, (long)128 * 96 * 20);
            post = psnr_of(sse_post, (long)128 * 96 * 40);
            pre0 = psnr_of(sse_pre0, (long)128 * 96 * 20);
            post0 = psnr_of(sse_post0, (long)128 * 96 * 40);
            printf("crf28 scene: b3 %ldB pre %.2f post %.2f spread "
                   "%.2f dB; b0 %ldB pre %.2f post %.2f spread %.2f "
                   "dB\n",
                   r.total, pre, post, fabs(pre - post), r0.total,
                   pre0, post0, fabs(pre0 - post0));
            CHECK(r.decode_fail == 0 && r.mismatch == 0);
            CHECK(invariants(&r, 60) == 0);
            /* CRF holds quality across the cut with B as it does
             * without: the spread stays in the B-off class and
             * the B stream is the smaller one at the same crf. */
            CHECK(fabs(pre - post) <= fabs(pre0 - post0) + 1.0);
            CHECK(r.total < r0.total);
            run_free(&r);
            run_free(&r0);
        }
    }

    printf("h264_bencode: %d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
