/* SPDX-License-Identifier: MIT */
/* Standalone checks for the MP4 muxer (rinmedia_mp4_mux.c): Annex B
 * to AVCC conversion, parameter-set handling, failure-atomic add /
 * finish, and a full round-trip through this library's own container
 * inspect + packet index. Bitstream/file-level conformance against a
 * reference tool (ffprobe/ffmpeg) is run separately on the file this
 * test writes (argv[1], default "test_mp4_mux.mp4"). */
#include "rinmedia_demux.h"
#include "rinmedia_h264_encode.h"
#include "rinmedia_mp4_mux.h"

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

#define FRAMES 30
#define WIDTH 64
#define HEIGHT 64
#define TIMESCALE 90000u
#define FRAME_DURATION 3000u /* 30 fps at 90 kHz */

static RinMediaMp4MuxConfigV1 mux_config(void)
{
    RinMediaMp4MuxConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
    cfg.width = WIDTH;
    cfg.height = HEIGHT;
    cfg.time_scale = TIMESCALE;
    return cfg;
}

static RinMediaH264EncodeConfigV1 enc_config(void)
{
    RinMediaH264EncodeConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    cfg.width = WIDTH;
    cfg.height = HEIGHT;
    cfg.qp = 28;
    return cfg;
}

/* One synthetic frame: horizontal gradient plus a bright block that
 * moves with the frame index, flat chroma with a slow drift. */
static void make_frame(int index, uint8_t* y, uint8_t* u, uint8_t* v)
{
    int row, col;
    for (row = 0; row < HEIGHT; ++row) {
        for (col = 0; col < WIDTH; ++col) {
            int value = 16 + (col * 219) / (WIDTH - 1);
            int bx = (index * 2) % (WIDTH - 16);
            if (row >= 16 && row < 32 && col >= bx && col < bx + 16)
                value = 235;
            y[row * WIDTH + col] = (uint8_t)value;
        }
    }
    memset(u, 90 + (index % 5), (WIDTH / 2) * (HEIGHT / 2));
    memset(v, 160 - (index % 5), (WIDTH / 2) * (HEIGHT / 2));
}

int main(int argc, char** argv)
{
    const char* out_path = argc > 1 ? argv[1] : "test_mp4_mux.mp4";
    RinMediaMp4MuxConfigV1 cfg = mux_config();
    RinMediaMp4MuxV1 mux;
    static uint8_t mux_scratch[8192];
    static uint8_t blob[1 << 20];
    static uint8_t sample_buf[1 << 16];
    static uint8_t file_buf[1 << 20];
    size_t blob_size = 0;
    size_t file_size = 0;
    int rc;
    int i;

    /* --- config / init contract --- */
    CHECK(rin_media_mp4_mux_config_valid(&cfg) == 1);
    CHECK(rin_media_mp4_mux_config_valid(NULL) == 0);
    {
        RinMediaMp4MuxConfigV1 bad = cfg;
        bad.time_scale = 0;
        CHECK(rin_media_mp4_mux_config_valid(&bad) == 0);
        CHECK(rin_media_mp4_mux_scratch_size(&bad) == 0u);
        bad = cfg;
        bad.width = 0;
        CHECK(rin_media_mp4_mux_config_valid(&bad) == 0);
    }
    CHECK(rin_media_mp4_mux_scratch_size(&cfg) > 0u);
    CHECK(rin_media_mp4_mux_scratch_size(&cfg) <= sizeof mux_scratch);
    rc = rin_media_mp4_mux_init(&mux, &cfg, mux_scratch, 16u);
    CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID); /* scratch too small */
    rc = rin_media_mp4_mux_init(&mux, &cfg, mux_scratch, sizeof mux_scratch);
    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);

    /* --- encoder producing real access units --- */
    {
        RinMediaH264EncodeConfigV1 ecfg = enc_config();
        RinMediaH264EncoderV1 enc;
        static uint8_t enc_scratch[1 << 20];
        static uint8_t au[1 << 16];
        static uint8_t y[WIDTH * HEIGHT], u[(WIDTH / 2) * (HEIGHT / 2)],
            v[(WIDTH / 2) * (HEIGHT / 2)];
        size_t enc_need = rin_media_h264_encode_scratch_size(&ecfg);
        CHECK(enc_need > 0u && enc_need <= sizeof enc_scratch);
        rc = rin_media_h264_encode_init(&enc, &ecfg, enc_scratch, enc_need);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);

        /* A slice-only first access unit (no SPS/PPS) is rejected. */
        {
            static const uint8_t fake_au[] = {0, 0, 0, 1, 0x65, 0x88, 0x84};
            size_t sample_size = 0;
            RinMediaMp4MuxV1 fresh;
            static uint8_t fresh_scratch[8192];
            CHECK(rin_media_mp4_mux_init(&fresh, &cfg, fresh_scratch,
                                         sizeof fresh_scratch) ==
                  RIN_MEDIA_MP4_MUX_OK);
            rc = rin_media_mp4_mux_add_access_unit(
                &fresh, fake_au, sizeof fake_au, FRAME_DURATION,
                RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
                sizeof sample_buf, &sample_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            /* A non-keyframe first sample is rejected too. */
            rc = rin_media_mp4_mux_add_access_unit(
                &fresh, fake_au, sizeof fake_au, FRAME_DURATION, 0,
                sample_buf, sizeof sample_buf, &sample_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            CHECK(fresh.sample_count == 0u);
        }

        for (i = 0; i < FRAMES; ++i) {
            size_t written = 0;
            size_t sample_size = 0;
            make_frame(i, y, u, v);
            rc = rin_media_h264_encode_frame(&enc, y, WIDTH, u, WIDTH / 2,
                                             v, WIDTH / 2, au, sizeof au,
                                             &written);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK && written > 0u);
            if (i == 0) {
                /* Too-small sample span: size is reported, state kept. */
                rc = rin_media_mp4_mux_add_access_unit(
                    &mux, au, written, FRAME_DURATION,
                    RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf, 8u,
                    &sample_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL);
                CHECK(sample_size > 8u);
                CHECK(mux.sample_count == 0u);
                /* Zero duration is invalid. */
                rc = rin_media_mp4_mux_add_access_unit(
                    &mux, au, written, 0, RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME,
                    sample_buf, sizeof sample_buf, &sample_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            }
            rc = rin_media_mp4_mux_add_access_unit(
                &mux, au, written, FRAME_DURATION,
                RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
                sizeof sample_buf, &sample_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(sample_size > 4u);
            /* AVCC sample leads with a length-prefixed IDR (type 5). */
            CHECK(sample_buf[4] == 0x65u ||
                  (sample_buf[4] & 31u) == 5u);
            memcpy(blob + blob_size, sample_buf, sample_size);
            blob_size += sample_size;

            if (i == 0) {
                /* A differing SPS in a later AU is unsupported. */
                static uint8_t mutated[1 << 16];
                size_t off;
                memcpy(mutated, au, written);
                /* Find the SPS NAL (type 7) and flip a payload byte. */
                for (off = 0; off + 4 < written; ++off) {
                    if (mutated[off] == 0 && mutated[off + 1] == 0 &&
                        mutated[off + 2] == 0 && mutated[off + 3] == 1 &&
                        (mutated[off + 4] & 31u) == 7u) {
                        mutated[off + 8] ^= 0x40u;
                        break;
                    }
                }
                CHECK(off + 4 < written);
                {
                    size_t ss = 0;
                    rc = rin_media_mp4_mux_add_access_unit(
                        &mux, mutated, written, FRAME_DURATION,
                        RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
                        sizeof sample_buf, &ss);
                    CHECK(rc == RIN_MEDIA_MP4_MUX_UNSUPPORTED);
                    CHECK(mux.sample_count == 1u);
                }
            }
        }
        CHECK(mux.sample_count == FRAMES);
        CHECK(mux.keyframe_count == FRAMES);
        CHECK(mux.total_duration_ticks == FRAMES * FRAME_DURATION);
        CHECK(mux.total_sample_bytes == blob_size);
    }

    /* --- sample-count limit --- */
    {
        RinMediaMp4MuxV1 limited;
        static uint8_t limited_scratch[8192];
        static const uint8_t tiny_au[] = {0, 0, 0, 1, 0x67, 0x42, 0x00,
                                          0x1e, 0xda, 0x02, 0x80, 0xb7,
                                          0xfe, 0x5c, 0x85, 0x00, 0x00,
                                          0x03, 0x00, 0x01, 0x00, 0x00,
                                          0x03, 0x00, 0x32, 0x8f, 0x16,
                                          0x27, 0xe0, 0x00, 0x00, 0x00,
                                          0x01, 0x68, 0xce, 0x38, 0x80,
                                          0x00, 0x00, 0x00, 0x01, 0x65,
                                          0x88, 0x84};
        size_t ss = 0;
        int j;
        /* The hand-made SPS is only a table filler for the limit
         * check; the muxer treats parameter sets as opaque bytes. */
        CHECK(rin_media_mp4_mux_init(&limited, &cfg, limited_scratch,
                                     sizeof limited_scratch) ==
              RIN_MEDIA_MP4_MUX_OK);
        for (j = 0; j < (int)RIN_MEDIA_MP4_MUX_MAX_SAMPLES; ++j) {
            rc = rin_media_mp4_mux_add_access_unit(
                &limited, tiny_au, sizeof tiny_au, 1u,
                RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
                sizeof sample_buf, &ss);
            if (rc != RIN_MEDIA_MP4_MUX_OK) break;
        }
        CHECK(j == (int)RIN_MEDIA_MP4_MUX_MAX_SAMPLES);
        rc = rin_media_mp4_mux_add_access_unit(
            &limited, tiny_au, sizeof tiny_au, 1u,
            RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
            sizeof sample_buf, &ss);
        CHECK(rc == RIN_MEDIA_MP4_MUX_LIMIT);
    }

    /* --- finish contract --- */
    file_size = rin_media_mp4_mux_file_size(&mux);
    CHECK(file_size > blob_size);
    CHECK(file_size <= sizeof file_buf);
    {
        size_t written = 12345u;
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size - 1u, file_buf,
                                      sizeof file_buf, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID); /* blob size mismatch */
        CHECK(written == 0u);
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file_buf,
                                      file_size - 1u, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL);
        CHECK(written == 0u);
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file_buf,
                                      sizeof file_buf, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(written == file_size);
        /* Adding after finish is invalid. */
        {
            size_t ss = 0;
            rc = rin_media_mp4_mux_add_access_unit(
                &mux, blob, 16u, FRAME_DURATION,
                RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
                sizeof sample_buf, &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
        }
    }

    /* --- round-trip through the library's own inspect + index --- */
    {
        RinMediaDemuxInfoV1 info;
        RinMediaDemuxPacketTableV1 table;
        uint32_t k;
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
        rc = rin_media_container_inspect(file_buf, file_size, &info,
                                         sizeof info);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        CHECK(info.container_id == RIN_MEDIA_CONTAINER_MP4);
        CHECK(info.track_count == 1u);
        CHECK(info.time_scale == TIMESCALE);
        CHECK(info.duration_ticks == FRAMES * FRAME_DURATION);
        if (info.track_count == 1u) {
            CHECK(info.tracks[0].kind == RIN_MEDIA_DEMUX_TRACK_VIDEO);
            CHECK(strcmp(info.tracks[0].codec_name, "avc1") == 0);
            CHECK(info.tracks[0].time_scale == TIMESCALE);
            CHECK(info.tracks[0].duration_ticks ==
                  FRAMES * FRAME_DURATION);
        }
        memset(&table, 0, sizeof table);
        table.struct_size = sizeof table;
        table.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
        rc = rin_media_container_index_packets(file_buf, file_size, &info,
                                               sizeof info, &table,
                                               sizeof table);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        CHECK(table.packet_count == FRAMES);
        if (table.packet_count == FRAMES) {
            uint64_t expect_offset = 40u; /* ftyp 32 + mdat header 8 */
            for (k = 0; k < table.packet_count; ++k) {
                const RinMediaDemuxPacketV1* p = &table.packets[k];
                CHECK(p->byte_offset == expect_offset);
                CHECK(p->byte_size == mux.sample_sizes[k]);
                CHECK(p->timestamp_ticks == (uint64_t)k * FRAME_DURATION);
                CHECK(p->duration_ticks == FRAME_DURATION);
                CHECK(p->flags == RIN_MEDIA_DEMUX_PACKET_KEYFRAME);
                expect_offset += p->byte_size;
            }
            /* Copy the first packet back out: AVCC IDR slice. */
            {
                static uint8_t packet[1 << 16];
                size_t copied = 0;
                rc = rin_media_container_copy_packet(
                    file_buf, file_size, &table.packets[0],
                    sizeof table.packets[0], packet, sizeof packet, &copied);
                CHECK(rc == RIN_MEDIA_DEMUX_OK);
                CHECK(copied == table.packets[0].byte_size);
                CHECK(copied > 5u && (packet[4] & 31u) == 5u);
            }
        }
    }

    /* Write the file for external (ffprobe/ffmpeg) verification. */
    {
        FILE* f = fopen(out_path, "wb");
        CHECK(f != NULL);
        if (f) {
            CHECK(fwrite(file_buf, 1, file_size, f) == file_size);
            fclose(f);
        }
    }

    printf("test_mp4_mux: checks=%d failures=%d file=%s bytes=%zu\n",
           checks, failures, out_path, file_size);
    return failures == 0 ? 0 : 1;
}
