/* SPDX-License-Identifier: MIT */
/* Standalone checks for the MP4 muxer (rinmedia_mp4_mux.c): Annex B
 * to AVCC conversion, parameter-set handling, failure-atomic add /
 * finish, a full round-trip through this library's own container
 * inspect + packet index, and the A/V form (H.264 track + S16LE PCM
 * 'sowt' audio track) with per-packet container-level bit-exact PCM
 * comparison. Bitstream/file-level conformance against a reference
 * tool (ffprobe/ffmpeg) is run separately on the files this test
 * writes (argv[1] video-only MP4, argv[2] A/V MP4 plus its source PCM
 * at "<argv[2]>.pcm"). */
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

    printf("test_mp4_mux: checks=%d failures=%d file=%s bytes=%zu\n",
           checks, failures, out_path, file_size);
    return failures == 0 ? 0 : 1;
}
