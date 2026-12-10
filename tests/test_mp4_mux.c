/* SPDX-License-Identifier: MIT */
/* Standalone checks for the MP4 muxer (rinmedia_mp4_mux.c): Annex B
 * to AVCC conversion, parameter-set handling, failure-atomic add /
 * finish, a full round-trip through this library's own container
 * inspect + packet index, and the A/V form (H.264 track + S16LE PCM
 * 'sowt' audio track) with per-packet container-level bit-exact PCM
 * comparison, and the AAC form (H.264 track + 'mp4a'/esds audio
 * track carrying frames from rinmedia_aac_encode). Bitstream/file-
 * level conformance against a reference tool (ffprobe/ffmpeg) is
 * run separately on the files this test writes (argv[1] video-only
 * MP4, argv[2] A/V MP4 plus its source PCM at "<argv[2]>.pcm",
 * argv[3] AAC A/V MP4 plus its source PCM likewise). */
#include "rinmedia_aac_encode.h"
#include "rinmedia_demux.h"
#include "rinmedia_h264_decode.h"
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

    /* --- crossing the old sample-count cap (slice 25) --- */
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
        /* The hand-made SPS is only a table filler; the muxer
         * treats parameter sets as opaque bytes. Until slice 25
         * the (MAX_SAMPLES + 1)-th add failed with LIMIT; the
         * storage now grows past the scratch capacity instead.
         * The remaining SAMPLE_LIMIT ceiling is exercised in
         * test_mp4_long.c by seeding the public counters. */
        CHECK(rin_media_mp4_mux_init(&limited, &cfg, limited_scratch,
                                     sizeof limited_scratch) ==
              RIN_MEDIA_MP4_MUX_OK);
        for (j = 0; j < (int)RIN_MEDIA_MP4_MUX_MAX_SAMPLES + 8; ++j) {
            rc = rin_media_mp4_mux_add_access_unit(
                &limited, tiny_au, sizeof tiny_au, 1u,
                RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
                sizeof sample_buf, &ss);
            if (rc != RIN_MEDIA_MP4_MUX_OK) break;
        }
        CHECK(j == (int)RIN_MEDIA_MP4_MUX_MAX_SAMPLES + 8);
        CHECK(limited.sample_count ==
              RIN_MEDIA_MP4_MUX_MAX_SAMPLES + 8u);
        CHECK(limited.ext_video != NULL);
        rin_media_mp4_mux_dispose(&limited);
        CHECK(limited.ext_video == NULL);
        CHECK(limited.ready == 0u);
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
            /* The visual sample entry surfaces its dimensions and
             * the avcC configuration record. */
            CHECK(info.tracks[0].width == WIDTH);
            CHECK(info.tracks[0].height == HEIGHT);
            CHECK(info.tracks[0].extradata_size > 8u);
            CHECK(info.tracks[0].extradata_size <=
                  RIN_MEDIA_DEMUX_MAX_EXTRADATA_BYTES);
            if (info.tracks[0].extradata_size > 8u) {
                const uint8_t* avcc = info.tracks[0].extradata;
                uint32_t sps_len;
                CHECK(avcc[0] == 1u); /* configurationVersion */
                CHECK((avcc[4] & 3u) == 3u); /* 4-byte NAL lengths */
                CHECK((avcc[5] & 31u) == 1u); /* one SPS */
                sps_len = ((uint32_t)avcc[6] << 8u) | avcc[7];
                CHECK(8u + sps_len < info.tracks[0].extradata_size);
                /* The surfaced record must configure the H.264
                 * decoder. */
                {
                    RinMediaH264DecodeConfigV1 dcfg;
                    RinMediaH264DecoderV1 dec;
                    /* The default decoder config's scratch outgrew
                     * the fixed 64 MiB buffer this harness used to
                     * declare (slice-35 slot-pool expansion), and
                     * passing the computed size over a smaller
                     * buffer is a latent out-of-bounds. Allocate
                     * exactly the computed size instead. */
                    uint8_t* dscratch = NULL;
                    size_t dscratch_size = 0;
                    int nal_size = 0;
                    memset(&dcfg, 0, sizeof dcfg);
                    dcfg.struct_size = sizeof dcfg;
                    dcfg.abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
                    dscratch_size =
                        rin_media_h264_decode_scratch_size(&dcfg);
                    dscratch = (uint8_t*)malloc(dscratch_size);
                    CHECK(dscratch != NULL && dscratch_size > 0u &&
                          rin_media_h264_decode_init(&dec, &dcfg,
                            dscratch, dscratch_size) ==
                          RIN_MEDIA_H264_DECODE_OK);
                    CHECK(rin_media_h264_decode_configure_avcc(
                            &dec, avcc,
                            info.tracks[0].extradata_size,
                            &nal_size) ==
                          RIN_MEDIA_H264_DECODE_OK);
                    free(dscratch);
                    CHECK(nal_size == 4);
                }
            }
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

    /* --- A/V mux: video track + S16LE PCM ('sowt') audio track --- */
    {
        const char* av_path = argc > 2 ? argv[2] : "test_mp4_mux_av.mp4";
        RinMediaMp4MuxAudioConfigV1 acfg;
        RinMediaMp4MuxV1 avmux;
        static uint8_t av_scratch[8192];
        static uint8_t av_blob[1 << 20];
        static uint8_t av_sample[1 << 16];
        static uint8_t av_file[1 << 20];
        static uint8_t audio_blob[1 << 20];
        static uint8_t pcm[48000u * 4u]; /* 1 s, 48 kHz, stereo S16LE */
        size_t av_blob_size = 0;
        size_t audio_blob_size = 0;
        size_t av_file_size = 0;
        uint32_t frame_index;
        int j;

        memset(&acfg, 0, sizeof acfg);
        acfg.struct_size = sizeof acfg;
        acfg.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
        acfg.sample_rate = 48000u;
        acfg.channels = 2u;
        CHECK(rin_media_mp4_mux_audio_config_valid(&acfg) == 1);
        {
            RinMediaMp4MuxAudioConfigV1 bad = acfg;
            bad.channels = 0u;
            CHECK(rin_media_mp4_mux_audio_config_valid(&bad) == 0);
            bad = acfg;
            bad.sample_rate = 0u;
            CHECK(rin_media_mp4_mux_audio_config_valid(&bad) == 0);
        }
        /* add_audio_sample on a video-only muxer is UNSUPPORTED. */
        {
            RinMediaMp4MuxV1 vonly;
            static uint8_t vonly_scratch[8192];
            size_t ss = 0;
            CHECK(rin_media_mp4_mux_init(&vonly, &cfg, vonly_scratch,
                                         sizeof vonly_scratch) ==
                  RIN_MEDIA_MP4_MUX_OK);
            rc = rin_media_mp4_mux_add_audio_sample(
                &vonly, pcm, 4096u, 1024u, av_sample, sizeof av_sample,
                &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_UNSUPPORTED);
        }
        rc = rin_media_mp4_mux_init_audio(&avmux, &cfg, &acfg, av_scratch,
                                          sizeof av_scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(avmux.has_audio == 1u);

        /* Deterministic stereo PCM: 48000 frames = exactly the 1 s
         * the 30 video frames cover at 90000 Hz / 3000-tick frames. */
        for (frame_index = 0u; frame_index < 48000u; ++frame_index) {
            int16_t left = (int16_t)((int)((frame_index * 37u) % 4000u) -
                                     2000);
            int16_t right = (int16_t)(2000 -
                                      (int)((frame_index * 53u) % 4000u));
            memcpy(pcm + frame_index * 4u, &left, 2u);
            memcpy(pcm + frame_index * 4u + 2u, &right, 2u);
        }

        /* Audio timing contract: payload frames must match the
         * declared duration exactly; a ragged payload is invalid.
         * Both failures leave the muxer unchanged. */
        {
            size_t ss = 0;
            rc = rin_media_mp4_mux_add_audio_sample(
                &avmux, pcm, 4096u, 1000u, av_sample, sizeof av_sample,
                &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            rc = rin_media_mp4_mux_add_audio_sample(
                &avmux, pcm, 4095u, 1024u, av_sample, sizeof av_sample,
                &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            CHECK(avmux.audio_sample_count == 0u);
            /* Too-small span reports the size and keeps state. */
            rc = rin_media_mp4_mux_add_audio_sample(
                &avmux, pcm, 4096u, 1024u, av_sample, 16u, &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL);
            CHECK(ss == 4096u);
            CHECK(avmux.audio_sample_count == 0u);
        }

        /* 46 chunks of 1024 frames + one of 896 = 48000 frames. */
        {
            uint32_t done = 0u;
            for (j = 0; j < 47; ++j) {
                uint32_t frames = (j < 46) ? 1024u : 896u;
                size_t ss = 0;
                rc = rin_media_mp4_mux_add_audio_sample(
                    &avmux, pcm + (size_t)done * 4u, (size_t)frames * 4u,
                    frames, av_sample, sizeof av_sample, &ss);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                CHECK(ss == (size_t)frames * 4u);
                memcpy(audio_blob + audio_blob_size, av_sample, ss);
                audio_blob_size += ss;
                done += frames;
            }
            CHECK(done == 48000u);
        }
        CHECK(avmux.audio_sample_count == 47u);
        CHECK(avmux.audio_total_duration_ticks == 48000u);
        CHECK(avmux.audio_total_sample_bytes == sizeof pcm);

        /* Same encoder, same 30 frames as the video-only phase. */
        {
            RinMediaH264EncodeConfigV1 ecfg = enc_config();
            RinMediaH264EncoderV1 enc;
            static uint8_t enc_scratch[1 << 20];
            static uint8_t au[1 << 16];
            static uint8_t y[WIDTH * HEIGHT],
                u[(WIDTH / 2) * (HEIGHT / 2)],
                v[(WIDTH / 2) * (HEIGHT / 2)];
            size_t enc_need = rin_media_h264_encode_scratch_size(&ecfg);
            rc = rin_media_h264_encode_init(&enc, &ecfg, enc_scratch,
                                            enc_need);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            for (j = 0; j < FRAMES; ++j) {
                size_t written = 0;
                size_t sample_size = 0;
                make_frame(j, y, u, v);
                rc = rin_media_h264_encode_frame(
                    &enc, y, WIDTH, u, WIDTH / 2, v, WIDTH / 2, au,
                    sizeof au, &written);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OK && written > 0u);
                rc = rin_media_mp4_mux_add_access_unit(
                    &avmux, au, written, FRAME_DURATION,
                    RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, av_sample,
                    sizeof av_sample, &sample_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                memcpy(av_blob + av_blob_size, av_sample, sample_size);
                av_blob_size += sample_size;
            }
        }

        /* finish() refuses an audio-configured muxer; finish_av
         * validates both blob sizes atomically. */
        av_file_size = rin_media_mp4_mux_file_size(&avmux);
        CHECK(av_file_size > av_blob_size + audio_blob_size);
        {
            size_t written = 777u;
            rc = rin_media_mp4_mux_finish(&avmux, av_blob, av_blob_size,
                                          av_file, sizeof av_file,
                                          &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            CHECK(written == 0u);
            rc = rin_media_mp4_mux_finish_av(
                &avmux, av_blob, av_blob_size, audio_blob,
                audio_blob_size - 4u, av_file, sizeof av_file, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            CHECK(written == 0u);
            rc = rin_media_mp4_mux_finish_av(
                &avmux, av_blob, av_blob_size, audio_blob,
                audio_blob_size, av_file, av_file_size - 1u, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL);
            CHECK(written == 0u);
            rc = rin_media_mp4_mux_finish_av(
                &avmux, av_blob, av_blob_size, audio_blob,
                audio_blob_size, av_file, sizeof av_file, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(written == av_file_size);
        }

        /* Round-trip through the library's own inspect + index. */
        {
            RinMediaDemuxInfoV1 info;
            RinMediaDemuxPacketTableV1 table;
            uint32_t k;
            uint32_t video_packets = 0u;
            uint32_t audio_packets = 0u;
            uint64_t audio_ts = 0u;
            memset(&info, 0, sizeof info);
            info.struct_size = sizeof info;
            info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_inspect(av_file, av_file_size, &info,
                                             sizeof info);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            CHECK(info.track_count == 2u);
            if (info.track_count == 2u) {
                CHECK(info.tracks[0].kind == RIN_MEDIA_DEMUX_TRACK_VIDEO);
                CHECK(strcmp(info.tracks[0].codec_name, "avc1") == 0);
                CHECK(info.tracks[1].kind == RIN_MEDIA_DEMUX_TRACK_AUDIO);
                CHECK(strcmp(info.tracks[1].codec_name, "sowt") == 0);
                CHECK(info.tracks[1].time_scale == 48000u);
                CHECK(info.tracks[1].duration_ticks == 48000u);
                CHECK(info.tracks[1].sample_rate == 48000u);
                CHECK(info.tracks[1].channel_count == 2u);
                /* PCM tracks never carry an edit list. */
                CHECK(info.tracks[1].initial_offset_ticks == 0u);
                /* The video track surfaces dimensions + avcC; a
                 * sowt audio entry carries no configuration box. */
                CHECK(info.tracks[0].width == WIDTH);
                CHECK(info.tracks[0].height == HEIGHT);
                CHECK(info.tracks[0].extradata_size > 8u);
                CHECK(info.tracks[1].width == 0u);
                CHECK(info.tracks[1].extradata_size == 0u);
            }
            memset(&table, 0, sizeof table);
            table.struct_size = sizeof table;
            table.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_index_packets(
                av_file, av_file_size, &info, sizeof info, &table,
                sizeof table);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            CHECK(table.packet_count == FRAMES + 47u);
            for (k = 0; k < table.packet_count; ++k) {
                const RinMediaDemuxPacketV1* p = &table.packets[k];
                if (p->track_id == 1u) {
                    CHECK(p->timestamp_ticks ==
                          (uint64_t)video_packets * FRAME_DURATION);
                    CHECK(p->byte_size ==
                          avmux.sample_sizes[video_packets]);
                    ++video_packets;
                } else if (p->track_id == 2u) {
                    static uint8_t packet[8192];
                    size_t copied = 0;
                    CHECK(p->timestamp_ticks == audio_ts);
                    CHECK(p->duration_ticks ==
                          avmux.audio_sample_durations[audio_packets]);
                    CHECK(p->byte_size ==
                          avmux.audio_sample_sizes[audio_packets]);
                    CHECK(p->byte_offset ==
                          40u + av_blob_size +
                              (size_t)audio_ts * 4u);
                    rc = rin_media_container_copy_packet(
                        av_file, av_file_size, p, sizeof *p, packet,
                        sizeof packet, &copied);
                    CHECK(rc == RIN_MEDIA_DEMUX_OK);
                    CHECK(copied == p->byte_size);
                    /* Container-level bit-exactness of the PCM. */
                    CHECK(memcmp(packet, pcm + (size_t)audio_ts * 4u,
                                 copied) == 0);
                    audio_ts += p->duration_ticks;
                    ++audio_packets;
                } else {
                    CHECK(0);
                }
            }
            CHECK(video_packets == FRAMES);
            CHECK(audio_packets == 47u);
            CHECK(audio_ts == 48000u);
        }

        /* Write the A/V file and the source PCM for external
         * (ffprobe/ffmpeg) verification. */
        {
            char pcm_path[1024];
            FILE* f = fopen(av_path, "wb");
            CHECK(f != NULL);
            if (f) {
                CHECK(fwrite(av_file, 1, av_file_size, f) == av_file_size);
                fclose(f);
            }
            snprintf(pcm_path, sizeof pcm_path, "%s.pcm", av_path);
            f = fopen(pcm_path, "wb");
            CHECK(f != NULL);
            if (f) {
                CHECK(fwrite(pcm, 1, sizeof pcm, f) == sizeof pcm);
                fclose(f);
            }
            printf("test_mp4_mux av: file=%s bytes=%zu pcm=%s\n", av_path,
                   av_file_size, pcm_path);
        }
    }

    /* --- A/V mux: video track + AAC ('mp4a' + esds) audio --- */
    {
        const char* aac_path =
            argc > 3 ? argv[3] : "test_mp4_mux_aac.mp4";
        static uint8_t aac_mux_scratch[1 << 16];
        static uint8_t aac_file[1 << 20];
        static uint8_t aac_vblob[1 << 20];
        static uint8_t aac_ablob[1 << 20];
        static uint8_t aac_sample[1 << 16];
        static int16_t aac_pcm[47 * 1024 * 2];
        RinMediaMp4MuxV1 amux;
        RinMediaMp4MuxAacConfigV1 aacf;
        RinMediaAacEncodeConfigV1 aec;
        RinMediaAacEncoderV1 aenc;
        static uint8_t aenc_scratch[1 << 19];
        size_t aac_vblob_size = 0, aac_ablob_size = 0;
        size_t aac_file_size = 0;
        uint32_t j;
        int i;

        memset(&aec, 0, sizeof aec);
        aec.struct_size = sizeof aec;
        aec.abi_version = RIN_MEDIA_AAC_ENCODE_ABI_V1;
        aec.sample_rate = 48000u;
        aec.channels = 2u;
        aec.bitrate_per_channel = 128000u;
        rc = rin_media_aac_encode_init(
            &aenc, &aec, aenc_scratch,
            rin_media_aac_encode_scratch_size(&aec));
        CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK);

        memset(&aacf, 0, sizeof aacf);
        aacf.struct_size = sizeof aacf;
        aacf.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
        aacf.sample_rate = 48000u;
        aacf.channels = 2u;
        aacf.avg_bitrate = 256000u;
        aacf.asc_size = (uint32_t)rin_media_aac_encode_audio_specific_config(
            &aec, aacf.asc, sizeof aacf.asc);
        CHECK(aacf.asc_size == 2u);
        CHECK(rin_media_mp4_mux_aac_config_valid(&aacf) == 1);
        {
            RinMediaMp4MuxAacConfigV1 bad = aacf;
            bad.avg_bitrate = 0u;
            CHECK(rin_media_mp4_mux_aac_config_valid(&bad) == 0);
            bad = aacf;
            bad.asc_size = 1u;
            CHECK(rin_media_mp4_mux_aac_config_valid(&bad) == 0);
            bad = aacf;
            bad.asc[0] = (uint8_t)(1u << 3); /* object type 1, not LC */
            CHECK(rin_media_mp4_mux_aac_config_valid(&bad) == 0);
            bad = aacf;
            bad.channels = 0u;
            CHECK(rin_media_mp4_mux_aac_config_valid(&bad) == 0);
        }

        rc = rin_media_mp4_mux_init_aac(
            &amux, &cfg, &aacf, aac_mux_scratch,
            rin_media_mp4_mux_scratch_size(&cfg));
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(amux.has_audio == 1u);
        CHECK(amux.audio_codec == RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A);

        /* The PCM entry point refuses an AAC muxer, and the AAC
         * entry point refuses a video-only muxer. */
        {
            size_t ss = 0;
            rc = rin_media_mp4_mux_add_audio_sample(
                &amux, (const uint8_t*)aac_pcm, 4096u, 1024u, aac_sample,
                sizeof aac_sample, &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_UNSUPPORTED);
            {
                RinMediaMp4MuxV1 vmux;
                static uint8_t vscratch[1 << 16];
                rc = rin_media_mp4_mux_init(&vmux, &cfg, vscratch,
                                            sizeof vscratch);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                rc = rin_media_mp4_mux_add_aac_sample(
                    &vmux, aac_sample, 16u, 1024u, aac_sample,
                    sizeof aac_sample, &ss);
                CHECK(rc == RIN_MEDIA_MP4_MUX_UNSUPPORTED);
            }
            rc = rin_media_mp4_mux_add_aac_sample(
                &amux, aac_sample, 16u, 0u, aac_sample,
                sizeof aac_sample, &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            CHECK(amux.audio_sample_count == 0u);
        }

        /* 47 AAC frames of a deterministic stereo tone (a stepped
         * 500 Hz sine from a quarter-wave table; the exact content
         * does not matter, what matters is that the frames are the
         * AAC encoder's real output). */
        for (i = 0; i < 47 * 1024; ++i) {
            static const int16_t qw[4] = {0, 11585, 16384, 11585};
            int16_t v = qw[(i / 12) & 3];
            if (((i / 12) & 4) != 0) v = (int16_t)-v;
            aac_pcm[2 * i] = v;
            aac_pcm[2 * i + 1] = v;
        }
        for (j = 0; j < 47u; ++j) {
            uint8_t raw[8192];
            size_t raw_len = 0, ss = 0;
            rc = rin_media_aac_encode_frame(&aenc, aac_pcm + j * 2048,
                                            raw, sizeof raw, &raw_len);
            CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK && raw_len > 0u);
            rc = rin_media_mp4_mux_add_aac_sample(
                &amux, raw, raw_len, 1024u, aac_sample,
                sizeof aac_sample, &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(ss == raw_len);
            memcpy(aac_ablob + aac_ablob_size, aac_sample, ss);
            aac_ablob_size += ss;
        }
        CHECK(amux.audio_sample_count == 47u);
        CHECK(amux.audio_total_duration_ticks == 47u * 1024u);
        CHECK(amux.audio_total_sample_bytes == aac_ablob_size);

        /* Same 30 video frames as the other phases. */
        {
            RinMediaH264EncodeConfigV1 ecfg = enc_config();
            RinMediaH264EncoderV1 enc;
            static uint8_t enc_scratch[1 << 20];
            static uint8_t au[1 << 16];
            static uint8_t y[WIDTH * HEIGHT],
                u[(WIDTH / 2) * (HEIGHT / 2)],
                v[(WIDTH / 2) * (HEIGHT / 2)];
            size_t enc_need = rin_media_h264_encode_scratch_size(&ecfg);
            rc = rin_media_h264_encode_init(&enc, &ecfg, enc_scratch,
                                            enc_need);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            for (j = 0; j < (uint32_t)FRAMES; ++j) {
                size_t written = 0;
                size_t sample_size = 0;
                make_frame((int)j, y, u, v);
                rc = rin_media_h264_encode_frame(
                    &enc, y, WIDTH, u, WIDTH / 2, v, WIDTH / 2, au,
                    sizeof au, &written);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OK && written > 0u);
                rc = rin_media_mp4_mux_add_access_unit(
                    &amux, au, written, FRAME_DURATION,
                    RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, aac_sample,
                    sizeof aac_sample, &sample_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                memcpy(aac_vblob + aac_vblob_size, aac_sample,
                       sample_size);
                aac_vblob_size += sample_size;
            }
        }

        aac_file_size = rin_media_mp4_mux_file_size(&amux);
        CHECK(aac_file_size > aac_vblob_size + aac_ablob_size);
        {
            size_t written = 777u;
            rc = rin_media_mp4_mux_finish_av(
                &amux, aac_vblob, aac_vblob_size, aac_ablob,
                aac_ablob_size - 1u, aac_file, sizeof aac_file, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
            CHECK(written == 0u);
            rc = rin_media_mp4_mux_finish_av(
                &amux, aac_vblob, aac_vblob_size, aac_ablob,
                aac_ablob_size, aac_file, aac_file_size - 1u, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL);
            CHECK(written == 0u);
            rc = rin_media_mp4_mux_finish_av(
                &amux, aac_vblob, aac_vblob_size, aac_ablob,
                aac_ablob_size, aac_file, sizeof aac_file, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(written == aac_file_size);
        }

        /* Round-trip through the library's own inspect + index. */
        {
            RinMediaDemuxInfoV1 info;
            RinMediaDemuxPacketTableV1 table;
            uint32_t k;
            uint32_t audio_packets = 0u;
            uint64_t audio_ts = 0u;
            size_t audio_off = 0;
            memset(&info, 0, sizeof info);
            info.struct_size = sizeof info;
            info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_inspect(aac_file, aac_file_size,
                                             &info, sizeof info);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            CHECK(info.track_count == 2u);
            if (info.track_count == 2u) {
                CHECK(info.tracks[0].kind == RIN_MEDIA_DEMUX_TRACK_VIDEO);
                CHECK(info.tracks[1].kind == RIN_MEDIA_DEMUX_TRACK_AUDIO);
                CHECK(strcmp(info.tracks[1].codec_name, "mp4a") == 0);
                CHECK(info.tracks[1].time_scale == 48000u);
                CHECK(info.tracks[1].duration_ticks == 47u * 1024u);
                CHECK(info.tracks[1].sample_rate == 48000u);
                CHECK(info.tracks[1].channel_count == 2u);
                /* No priming configured: no edit list. */
                CHECK(info.tracks[1].initial_offset_ticks == 0u);
                /* The mp4a entry surfaces its esds record. */
                CHECK(info.tracks[1].extradata_size > 0u);
                CHECK(info.tracks[1].extradata_size <=
                      RIN_MEDIA_DEMUX_MAX_EXTRADATA_BYTES);
            }
            memset(&table, 0, sizeof table);
            table.struct_size = sizeof table;
            table.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_index_packets(
                aac_file, aac_file_size, &info, sizeof info, &table,
                sizeof table);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            for (k = 0; k < table.packet_count; ++k) {
                const RinMediaDemuxPacketV1* p = &table.packets[k];
                if (p->track_id == 2u) {
                    static uint8_t packet[8192];
                    size_t copied = 0;
                    CHECK(p->timestamp_ticks == audio_ts);
                    CHECK(p->duration_ticks == 1024u);
                    CHECK(p->byte_size ==
                          amux.audio_sample_sizes[audio_packets]);
                    rc = rin_media_container_copy_packet(
                        aac_file, aac_file_size, p, sizeof *p, packet,
                        sizeof packet, &copied);
                    CHECK(rc == RIN_MEDIA_DEMUX_OK);
                    CHECK(copied == p->byte_size);
                    CHECK(memcmp(packet, aac_ablob + audio_off,
                                 copied) == 0);
                    audio_off += copied;
                    audio_ts += p->duration_ticks;
                    ++audio_packets;
                }
            }
            CHECK(audio_packets == 47u);
        }

        /* Write the AAC A/V file and its source PCM for external
         * (ffprobe/ffmpeg) verification. */
        {
            char pcm_path[1024];
            FILE* f = fopen(aac_path, "wb");
            CHECK(f != NULL);
            if (f) {
                CHECK(fwrite(aac_file, 1, aac_file_size, f) ==
                      aac_file_size);
                fclose(f);
            }
            snprintf(pcm_path, sizeof pcm_path, "%s.pcm", aac_path);
            f = fopen(pcm_path, "wb");
            CHECK(f != NULL);
            if (f) {
                CHECK(fwrite(aac_pcm, 2, 47u * 1024u * 2u, f) ==
                      47u * 1024u * 2u);
                fclose(f);
            }
            printf("test_mp4_mux aac: file=%s bytes=%zu pcm=%s\n",
                   aac_path, aac_file_size, pcm_path);
        }
    }

    /* --- A/V mux: AAC with priming (edit list) --- */
    {
        const char* aac_path =
            argc > 3 ? argv[3] : "test_mp4_mux_aac.mp4";
        static uint8_t p_mux_scratch[1 << 16];
        static uint8_t p_file[1 << 20];
        static uint8_t p_vblob[1 << 20];
        static uint8_t p_ablob[1 << 20];
        static uint8_t p_sample[1 << 16];
        static int16_t p_pcm[47 * 1024 * 2];
        static uint8_t p_enc_scratch[1 << 19];
        RinMediaMp4MuxV1 pmux;
        RinMediaMp4MuxAacConfigV1 paacf;
        RinMediaAacEncodeConfigV1 pec;
        RinMediaAacEncoderV1 penc;
        size_t p_vblob_size = 0, p_ablob_size = 0;
        size_t p_file_size = 0;
        uint32_t j;
        int i;

        for (i = 0; i < 47 * 1024; ++i) {
            static const int16_t qw[4] = {0, 11585, 16384, 11585};
            int16_t v = qw[(i / 12) & 3];
            if (((i / 12) & 4) != 0) v = (int16_t)-v;
            p_pcm[2 * i] = v;
            p_pcm[2 * i + 1] = v;
        }
        memset(&pec, 0, sizeof pec);
        pec.struct_size = sizeof pec;
        pec.abi_version = RIN_MEDIA_AAC_ENCODE_ABI_V1;
        pec.sample_rate = 48000u;
        pec.channels = 2u;
        pec.bitrate_per_channel = 128000u;
        rc = rin_media_aac_encode_init(
            &penc, &pec, p_enc_scratch,
            rin_media_aac_encode_scratch_size(&pec));
        CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK);

        memset(&paacf, 0, sizeof paacf);
        paacf.struct_size = sizeof paacf;
        paacf.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
        paacf.sample_rate = 48000u;
        paacf.channels = 2u;
        paacf.avg_bitrate = 256000u;
        paacf.asc_size = (uint32_t)rin_media_aac_encode_audio_specific_config(
            &pec, paacf.asc, sizeof paacf.asc);
        paacf.priming_samples = 1024u;
        CHECK(rin_media_mp4_mux_aac_config_valid(&paacf) == 1);
        {
            RinMediaMp4MuxAacConfigV1 bad = paacf;
            bad.priming_samples = 0x80000000u; /* > INT32_MAX */
            CHECK(rin_media_mp4_mux_aac_config_valid(&bad) == 0);
        }
        rc = rin_media_mp4_mux_init_aac(
            &pmux, &cfg, &paacf, p_mux_scratch,
            rin_media_mp4_mux_scratch_size(&cfg));
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(pmux.audio_priming_samples == 1024u);

        for (j = 0; j < 47u; ++j) {
            uint8_t raw[8192];
            size_t raw_len = 0, ss = 0;
            rc = rin_media_aac_encode_frame(&penc, p_pcm + j * 2048,
                                            raw, sizeof raw, &raw_len);
            CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK && raw_len > 0u);
            rc = rin_media_mp4_mux_add_aac_sample(
                &pmux, raw, raw_len, 1024u, p_sample, sizeof p_sample,
                &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            memcpy(p_ablob + p_ablob_size, p_sample, ss);
            p_ablob_size += ss;
        }
        {
            RinMediaH264EncodeConfigV1 ecfg = enc_config();
            RinMediaH264EncoderV1 enc;
            static uint8_t enc_scratch[1 << 20];
            static uint8_t au[1 << 16];
            static uint8_t y[WIDTH * HEIGHT],
                u[(WIDTH / 2) * (HEIGHT / 2)],
                v[(WIDTH / 2) * (HEIGHT / 2)];
            size_t enc_need = rin_media_h264_encode_scratch_size(&ecfg);
            rc = rin_media_h264_encode_init(&enc, &ecfg, enc_scratch,
                                            enc_need);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
            for (j = 0; j < (uint32_t)FRAMES; ++j) {
                size_t written = 0;
                size_t sample_size = 0;
                make_frame((int)j, y, u, v);
                rc = rin_media_h264_encode_frame(
                    &enc, y, WIDTH, u, WIDTH / 2, v, WIDTH / 2, au,
                    sizeof au, &written);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OK && written > 0u);
                rc = rin_media_mp4_mux_add_access_unit(
                    &pmux, au, written, FRAME_DURATION,
                    RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, p_sample,
                    sizeof p_sample, &sample_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                memcpy(p_vblob + p_vblob_size, p_sample, sample_size);
                p_vblob_size += sample_size;
            }
        }

        p_file_size = rin_media_mp4_mux_file_size(&pmux);
        CHECK(p_file_size > p_vblob_size + p_ablob_size);
        {
            size_t written = 0;
            rc = rin_media_mp4_mux_finish_av(
                &pmux, p_vblob, p_vblob_size, p_ablob, p_ablob_size,
                p_file, sizeof p_file, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(written == p_file_size);
        }

        /* Own inspect: the audio track reports the priming offset,
         * the media duration is unchanged, packets are unchanged. */
        {
            RinMediaDemuxInfoV1 info;
            RinMediaDemuxPacketTableV1 table;
            uint32_t k;
            uint32_t audio_packets = 0u;
            memset(&info, 0, sizeof info);
            info.struct_size = sizeof info;
            info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_inspect(p_file, p_file_size, &info,
                                             sizeof info);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            CHECK(info.track_count == 2u);
            if (info.track_count == 2u) {
                CHECK(info.tracks[0].initial_offset_ticks == 0u);
                CHECK(info.tracks[1].initial_offset_ticks == 1024u);
                CHECK(info.tracks[1].duration_ticks == 47u * 1024u);
            }
            memset(&table, 0, sizeof table);
            table.struct_size = sizeof table;
            table.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_index_packets(
                p_file, p_file_size, &info, sizeof info, &table,
                sizeof table);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            for (k = 0; k < table.packet_count; ++k)
                if (table.packets[k].track_id == 2u) ++audio_packets;
            CHECK(audio_packets == 47u);
        }

        /* Write the primed file for external (ffprobe/ffmpeg)
         * verification next to the unprimed one. */
        {
            char primed_path[1024];
            FILE* f;
            snprintf(primed_path, sizeof primed_path, "%s.primed.mp4",
                     aac_path);
            f = fopen(primed_path, "wb");
            CHECK(f != NULL);
            if (f) {
                CHECK(fwrite(p_file, 1, p_file_size, f) == p_file_size);
                fclose(f);
            }
            printf("test_mp4_mux aac-primed: file=%s bytes=%zu\n",
                   primed_path, p_file_size);
        }

        /* Priming that consumes the whole track is rejected at
         * finish (nothing would be presented). */
        {
            RinMediaMp4MuxV1 qmux;
            static uint8_t q_scratch[1 << 16];
            static uint8_t q_sample[1 << 16];
            uint8_t raw[8192];
            size_t raw_len = 0, ss = 0, written = 0;
            RinMediaAacEncoderV1 qenc;
            rc = rin_media_aac_encode_init(
                &qenc, &pec, p_enc_scratch,
                rin_media_aac_encode_scratch_size(&pec));
            CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK);
            rc = rin_media_mp4_mux_init_aac(
                &qmux, &cfg, &paacf, q_scratch,
                rin_media_mp4_mux_scratch_size(&cfg));
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            rc = rin_media_aac_encode_frame(&qenc, p_pcm, raw,
                                            sizeof raw, &raw_len);
            CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK);
            rc = rin_media_mp4_mux_add_aac_sample(
                &qmux, raw, raw_len, 1024u, q_sample, sizeof q_sample,
                &ss);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            /* One video frame so finish reaches the priming check
             * with a complete video track. */
            {
                RinMediaH264EncodeConfigV1 ecfg = enc_config();
                RinMediaH264EncoderV1 enc;
                static uint8_t enc_scratch[1 << 20];
                static uint8_t au[1 << 16];
                static uint8_t y[WIDTH * HEIGHT],
                    u[(WIDTH / 2) * (HEIGHT / 2)],
                    v[(WIDTH / 2) * (HEIGHT / 2)];
                size_t enc_need =
                    rin_media_h264_encode_scratch_size(&ecfg);
                size_t au_len = 0, sample_size = 0;
                rc = rin_media_h264_encode_init(&enc, &ecfg,
                                                enc_scratch, enc_need);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
                make_frame(0, y, u, v);
                rc = rin_media_h264_encode_frame(
                    &enc, y, WIDTH, u, WIDTH / 2, v, WIDTH / 2, au,
                    sizeof au, &au_len);
                CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
                rc = rin_media_mp4_mux_add_access_unit(
                    &qmux, au, au_len, FRAME_DURATION,
                    RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, q_sample,
                    sizeof q_sample, &sample_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                /* The exact one-frame audio blob: priming (1024) >=
                 * total duration (1024) must be the rejection. */
                {
                    static uint8_t one_frame[8192];
                    size_t one_len = 0;
                    RinMediaMp4MuxV1 rmux;
                    static uint8_t r_scratch[1 << 16];
                    rc = rin_media_mp4_mux_init_aac(
                        &rmux, &cfg, &paacf, r_scratch,
                        rin_media_mp4_mux_scratch_size(&cfg));
                    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                    rc = rin_media_mp4_mux_add_aac_sample(
                        &rmux, raw, raw_len, 1024u, one_frame,
                        sizeof one_frame, &one_len);
                    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                    rc = rin_media_mp4_mux_add_access_unit(
                        &rmux, au, au_len, FRAME_DURATION,
                        RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, q_sample,
                        sizeof q_sample, &sample_size);
                    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                    rc = rin_media_mp4_mux_finish_av(
                        &rmux, q_sample, sample_size, one_frame,
                        one_len, p_file, sizeof p_file, &written);
                    CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
                    CHECK(written == 0u);
                }
            }
        }
    }

    printf("test_mp4_mux: checks=%d failures=%d file=%s bytes=%zu\n",
           checks, failures, out_path, file_size);
    return failures == 0 ? 0 : 1;
}
