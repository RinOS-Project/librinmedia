/* SPDX-License-Identifier: MIT */
/* Standalone checks for the original H.264 Baseline encoder slice
 * (rinmedia_h264_encode.c). Verifies the public contract: config
 * validation, scratch sizing, Annex B output structure, and
 * failure-atomic output. Bitstream-level conformance is validated
 * separately against a reference decoder; this harness intentionally
 * checks only what the library itself promises. */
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

static RinMediaH264EncodeConfigV1 make_config(uint32_t w, uint32_t h,
                                              uint32_t qp)
{
    RinMediaH264EncodeConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = w;
    cfg.height = h;
    cfg.qp = qp;
    return cfg;
}

/* Count Annex B NAL units by type in an encoded access unit. */
static int nal_types(const uint8_t* data, size_t size, int* types,
                     int max_types)
{
    int count = 0;
    size_t i = 0;
    while (i + 3 < size && count < max_types) {
        size_t code_len = 0;
        if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1)
            code_len = 3;
        else if (i + 4 <= size && data[i] == 0 && data[i + 1] == 0 &&
                 data[i + 2] == 0 && data[i + 3] == 1)
            code_len = 4;
        if (code_len != 0 && i + code_len < size) {
            types[count++] = data[i + code_len] & 31;
            i += code_len + 1;
        } else {
            ++i;
        }
    }
    return count;
}

int main(void)
{
    RinMediaH264EncodeConfigV1 cfg;
    RinMediaH264EncoderV1 enc;
    uint8_t* scratch;
    size_t need;
    uint8_t y[64 * 64], u[32 * 32], v[32 * 32];
    static uint8_t out[1 << 16];
    size_t written = 0;
    int types[8];
    int ntypes, i, rc;

    /* --- config validation --- */
    cfg = make_config(64, 64, 28);
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 1);
    CHECK(rin_media_h264_encode_config_valid(NULL) == 0);
    cfg = make_config(0, 64, 28);
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_config(63, 64, 28); /* not a multiple of 16 */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_config(64, 64, 52); /* QP out of range */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_config(1936, 64, 28); /* beyond the subset limit */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_config(64, 64, 28);
    cfg.rc_mode = 3; /* not a rate-control mode (the slot was a
                      * must-be-zero reserved field before
                      * slice 30; the mode matrix itself is
                      * covered by test_h264_rcmodes) */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    /* Rate-control parameters are all-or-nothing: a bitrate
     * without a frame rate is invalid, as are RC parameters with
     * the bitrate off. */
    cfg = make_config(64, 64, 28);
    cfg.target_bitrate = 400000;
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg.frame_rate = 30;
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 1);
    cfg.min_qp = 40;
    cfg.max_qp = 20; /* min above max */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_config(64, 64, 28);
    cfg.frame_rate = 30; /* frame rate with no bitrate */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_config(64, 64, 28);
    cfg.intra_mode = 3; /* only 0 (auto), 1 (force 16x16), 2 (force
                         * 4x4) are defined */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);
    cfg = make_config(64, 64, 28);
    cfg.intra_mode = RIN_MEDIA_H264_INTRA_FORCE_4X4;
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 1);
    cfg = make_config(64, 64, 28);
    cfg.idr_interval = 2; /* GOP of 2: P pictures between IDRs */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 1);

    /* --- scratch sizing and init --- */
    cfg = make_config(64, 64, 28);
    need = rin_media_h264_encode_scratch_size(&cfg);
    CHECK(need > 0);
    cfg = make_config(0, 0, 0);
    CHECK(rin_media_h264_encode_scratch_size(&cfg) == 0);
    cfg = make_config(64, 64, 28);
    scratch = (uint8_t*)malloc(need);
    CHECK(scratch != NULL);
    memset(&enc, 0, sizeof enc);
    rc = rin_media_h264_encode_init(&enc, &cfg, scratch, need - 1);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_LIMIT);
    rc = rin_media_h264_encode_init(&enc, &cfg, scratch, need);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);

    /* --- encode: flat frame, Annex B structure SPS/PPS/IDR --- */
    memset(y, 120, sizeof y);
    memset(u, 90, sizeof u);
    memset(v, 160, sizeof v);
    rc = rin_media_h264_encode_frame(&enc, y, 64, u, 32, v, 32,
                                     out, sizeof out, &written);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
    CHECK(written > 0);
    ntypes = nal_types(out, written, types, 8);
    CHECK(ntypes == 3);
    if (ntypes == 3) {
        CHECK(types[0] == 7); /* SPS */
        CHECK(types[1] == 8); /* PPS */
        CHECK(types[2] == 5); /* IDR slice */
    }

    /* --- encode: gradient frame (exercises AC residual coding) --- */
    for (i = 0; i < 64 * 64; ++i)
        y[i] = (uint8_t)(((i % 64) * 4 + (i / 64) * 2) & 0xff);
    rc = rin_media_h264_encode_frame(&enc, y, 64, u, 32, v, 32,
                                     out, sizeof out, &written);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
    CHECK(written > 0);

    /* --- failure atomicity: undersized output span --- */
    {
        uint32_t idr_before = enc.idr_pic_id;
        size_t w2 = 777;
        rc = rin_media_h264_encode_frame(&enc, y, 64, u, 32, v, 32,
                                         out, 8, &w2);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL);
        CHECK(w2 == 0);
        CHECK(enc.idr_pic_id == idr_before);
    }

    /* --- forced Intra_16x16 is bit-identical to the pre-Intra_4x4
     * encoder (golden hashes over the two frames encoded above,
     * replayed here on a fresh encoder with the same content) --- */
    {
        RinMediaH264EncoderV1 enc16;
        RinMediaH264EncodeStatsV1 st;
        uint64_t h;
        size_t k;
        cfg = make_config(64, 64, 28);
        cfg.intra_mode = RIN_MEDIA_H264_INTRA_FORCE_16X16;
        memset(&enc16, 0, sizeof enc16);
        rc = rin_media_h264_encode_init(&enc16, &cfg, scratch, need);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        memset(y, 120, sizeof y);
        rc = rin_media_h264_encode_frame(&enc16, y, 64, u, 32, v, 32,
                                         out, sizeof out, &written);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        CHECK(written == 49);
        h = 1469598103934665603ULL;
        for (k = 0; k < written; ++k) { h ^= out[k]; h *= 1099511628211ULL; }
        CHECK(h == 0xde070d3ce4766d4dULL);
        for (i = 0; i < 64 * 64; ++i)
            y[i] = (uint8_t)(((i % 64) * 4 + (i / 64) * 2) & 0xff);
        rc = rin_media_h264_encode_frame(&enc16, y, 64, u, 32, v, 32,
                                         out, sizeof out, &written);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        CHECK(written == 416);
        h = 1469598103934665603ULL;
        for (k = 0; k < written; ++k) { h ^= out[k]; h *= 1099511628211ULL; }
        CHECK(h == 0xbede48fb67e2eb12ULL);
        CHECK(rin_media_h264_encode_last_frame_keyframe(&enc16) == 1);
        st.struct_size = sizeof st;
        CHECK(rin_media_h264_encode_stats(&enc16, &st, sizeof st) ==
              RIN_MEDIA_H264_ENCODE_OK);
        CHECK(st.mb_intra_16x16 == 16 && st.mb_intra_4x4 == 0);
    }

    /* --- mixed content: AUTO must use both luma paths; the forced
     * policies must use exactly one --- */
    {
        RinMediaH264EncoderV1 encm;
        RinMediaH264EncodeStatsV1 st;
        static uint8_t my[128 * 96], mu[64 * 48], mv[64 * 48];
        static uint8_t mout[1 << 17];
        size_t mneed;
        uint8_t* mscratch;
        int xx, yy;
        for (yy = 0; yy < 96; ++yy)
            for (xx = 0; xx < 128; ++xx) {
                uint32_t s;
                if (xx < 64) { my[yy * 128 + xx] = 200; continue; }
                s = (uint32_t)(xx * 73 + yy * 149 + xx * yy);
                s ^= s >> 7; s *= 2654435761u; s ^= s >> 11;
                my[yy * 128 + xx] = (uint8_t)(s >> 24);
            }
        memset(mu, 128, sizeof mu);
        memset(mv, 128, sizeof mv);
        cfg = make_config(128, 96, 28);
        mneed = rin_media_h264_encode_scratch_size(&cfg);
        mscratch = (uint8_t*)malloc(mneed);
        CHECK(mscratch != NULL);
        memset(&encm, 0, sizeof encm);
        rc = rin_media_h264_encode_init(&encm, &cfg, mscratch, mneed);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        rc = rin_media_h264_encode_frame(&encm, my, 128, mu, 64, mv, 64,
                                         mout, sizeof mout, &written);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        st.struct_size = sizeof st;
        CHECK(rin_media_h264_encode_stats(&encm, &st, sizeof st) ==
              RIN_MEDIA_H264_ENCODE_OK);
        CHECK(st.mb_intra_16x16 > 0); /* flat half stays 16x16 */
        CHECK(st.mb_intra_4x4 > 0);   /* detailed half picks 4x4 */
        CHECK(st.mb_intra_16x16 + st.mb_intra_4x4 == 48);
        cfg.intra_mode = RIN_MEDIA_H264_INTRA_FORCE_4X4;
        memset(&encm, 0, sizeof encm);
        rc = rin_media_h264_encode_init(&encm, &cfg, mscratch, mneed);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        rc = rin_media_h264_encode_frame(&encm, my, 128, mu, 64, mv, 64,
                                         mout, sizeof mout, &written);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        st.struct_size = sizeof st;
        CHECK(rin_media_h264_encode_stats(&encm, &st, sizeof st) ==
              RIN_MEDIA_H264_ENCODE_OK);
        CHECK(st.mb_intra_4x4 == 48 && st.mb_intra_16x16 == 0);
        free(mscratch);
    }

    /* --- GOP structure: IDR interval, P pictures, skip collapse
     * on static content, inter coding on moving content --- */
    {
        RinMediaH264EncoderV1 encg;
        RinMediaH264EncodeStatsV1 st;
        static uint8_t gy[128 * 96], gu[64 * 48], gv[64 * 48];
        static uint8_t gout[1 << 17];
        size_t gneed;
        uint8_t* gscratch;
        int f, xx, yy;
        cfg = make_config(128, 96, 28);
        cfg.idr_interval = 4;
        gneed = rin_media_h264_encode_scratch_size(&cfg);
        gscratch = (uint8_t*)malloc(gneed);
        CHECK(gscratch != NULL);
        memset(&encg, 0, sizeof encg);
        rc = rin_media_h264_encode_init(&encg, &cfg, gscratch, gneed);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        memset(gu, 128, sizeof gu);
        memset(gv, 128, sizeof gv);
        for (f = 0; f < 8; ++f) {
            /* static texture (identical every frame) */
            for (yy = 0; yy < 96; ++yy)
                for (xx = 0; xx < 128; ++xx) {
                    uint32_t s = (uint32_t)(xx * 73 + yy * 149 + xx * yy);
                    s ^= s >> 7; s *= 2654435761u; s ^= s >> 11;
                    gy[yy * 128 + xx] = (uint8_t)(s >> 24);
                }
            rc = rin_media_h264_encode_frame(&encg, gy, 128, gu, 64, gv,
                                             64, gout, sizeof gout,
                                             &written);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            st.struct_size = sizeof st;
            CHECK(rin_media_h264_encode_stats(&encg, &st, sizeof st) ==
                  RIN_MEDIA_H264_ENCODE_OK);
            if (f % 4 == 0) {
                CHECK(rin_media_h264_encode_last_frame_keyframe(&encg) ==
                      1);
                CHECK(st.keyframe == 1);
                ntypes = nal_types(gout, written, types, 8);
                CHECK(ntypes == 3 && types[2] == 5); /* SPS/PPS/IDR */
            } else {
                CHECK(rin_media_h264_encode_last_frame_keyframe(&encg) ==
                      0);
                CHECK(st.keyframe == 0);
                ntypes = nal_types(gout, written, types, 8);
                CHECK(ntypes == 1 && types[0] == 1); /* P slice only */
                if (f % 4 >= 2) {
                    /* the static picture is fully predicted: nearly
                     * every macroblock skips */
                    CHECK(st.mb_skip >= 40);
                    CHECK(written < 64);
                }
            }
        }
        /* moving content: a smooth pattern translating by
         * (1.25, 0.5) px/frame; inter macroblocks must appear.
         * (A translating noise field would trip the scene-cut
         * rule instead -- its mean absolute difference against the
         * reference is large even though it is the same field.) */
        for (f = 0; f < 3; ++f) {
            for (yy = 0; yy < 96; ++yy)
                for (xx = 0; xx < 128; ++xx) {
                    double fx = xx - 1.25 * (f + 1);
                    double fy = yy - 0.5 * (f + 1);
                    int val = (int)(128 + 80 * sin(0.09 * fx) +
                                    40 * cos(0.13 * fy));
                    gy[yy * 128 + xx] =
                        (uint8_t)(val < 0 ? 0 : val > 255 ? 255 : val);
                }
            rc = rin_media_h264_encode_frame(&encg, gy, 128, gu, 64, gv,
                                             64, gout, sizeof gout,
                                             &written);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            st.struct_size = sizeof st;
            CHECK(rin_media_h264_encode_stats(&encg, &st, sizeof st) ==
                  RIN_MEDIA_H264_ENCODE_OK);
            if (f > 0) CHECK(st.mb_inter > 0);
        }
        free(gscratch);
    }

    /* --- NULL arguments are rejected, not dereferenced --- */
    rc = rin_media_h264_encode_frame(&enc, NULL, 64, u, 32, v, 32,
                                     out, sizeof out, &written);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_INVALID);
    rc = rin_media_h264_encode_frame(NULL, y, 64, u, 32, v, 32,
                                     out, sizeof out, &written);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_INVALID);

    /* --- request_keyframe: the next picture is an IDR regardless
     * of the interval; a failed encode keeps the request pending;
     * with an interval of 0/1 the request is a no-op success. --- */
    {
        RinMediaH264EncodeConfigV1 gcfg = make_config(64, 64, 28);
        RinMediaH264EncoderV1 genc;
        uint8_t* gscratch;
        size_t gneed;
        int f;
        gcfg.idr_interval = 100; /* nothing is an IDR by interval */
        gneed = rin_media_h264_encode_scratch_size(&gcfg);
        gscratch = (uint8_t*)malloc(gneed);
        CHECK(gscratch != NULL);
        rc = rin_media_h264_encode_init(&genc, &gcfg, gscratch, gneed);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        rc = rin_media_h264_encode_request_keyframe(NULL);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_INVALID);
        for (f = 0; f < 6; ++f) {
            if (f == 3) {
                /* A failed (too-small) encode must not consume
                 * the request: the retry is still the IDR. */
                rc = rin_media_h264_encode_request_keyframe(&genc);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
                CHECK(genc.force_keyframe == 1u);
                rc = rin_media_h264_encode_frame(
                    &genc, y, 64, u, 32, v, 32, out, 8u, &written);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL);
                CHECK(genc.force_keyframe == 1u);
            }
            if (f == 5) {
                rc = rin_media_h264_encode_request_keyframe(&genc);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            }
            rc = rin_media_h264_encode_frame(&genc, y, 64, u, 32, v,
                                             32, out, sizeof out,
                                             &written);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK && written > 0);
            if (f == 0 || f == 3 || f == 5) {
                CHECK(rin_media_h264_encode_last_frame_keyframe(
                          &genc) == 1);
                CHECK(genc.force_keyframe == 0u);
            } else {
                CHECK(rin_media_h264_encode_last_frame_keyframe(
                          &genc) == 0);
            }
        }
        free(gscratch);
    }

    free(scratch);
    printf("checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
