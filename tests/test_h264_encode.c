/* SPDX-License-Identifier: MIT */
/* Standalone checks for the original H.264 Baseline encoder slice
 * (rinmedia_h264_encode.c). Verifies the public contract: config
 * validation, scratch sizing, Annex B output structure, and
 * failure-atomic output. Bitstream-level conformance is validated
 * separately against a reference decoder; this harness intentionally
 * checks only what the library itself promises. */
#include "rinmedia_h264_encode.h"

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
    cfg.reserved1[0] = 1; /* reserved fields must be zero */
    CHECK(rin_media_h264_encode_config_valid(&cfg) == 0);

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

    /* --- NULL arguments are rejected, not dereferenced --- */
    rc = rin_media_h264_encode_frame(&enc, NULL, 64, u, 32, v, 32,
                                     out, sizeof out, &written);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_INVALID);
    rc = rin_media_h264_encode_frame(NULL, y, 64, u, 32, v, 32,
                                     out, sizeof out, &written);
    CHECK(rc == RIN_MEDIA_H264_ENCODE_INVALID);

    free(scratch);
    printf("checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
