/* SPDX-License-Identifier: MIT */
/* Slice-25 checks for the MP4 muxer + demuxer past the old
 * 256-packet caps:
 *  A. 1,000 real H.264 frames through the regular muxer, paged
 *     back through rin_media_container_index_packets_from() and
 *     compared packet-for-packet (payload bytes, sizes, durations,
 *     timestamps, keyframe flags) against the mux inputs. The file
 *     is written to argv[1] for external ffprobe/ffmpeg checks.
 *  B. A structural long file: 10,000 video samples (hand-made
 *     access units; the muxer treats parameter sets as opaque) +
 *     20,000 PCM audio samples, round-tripped the same way. The
 *     plain index call must refuse it (total > its 256-entry
 *     table) while the windowed call pages it completely.
 *     Written to argv[2].
 *  C. The co64 chunk-offset decision at the 32-bit boundary.
 *  D. The remaining RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT ceiling,
 *     exercised by seeding the public counters (the fields are
 *     public ABI; adding 2^24 samples to reach it honestly is
 *     not a unit test). */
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

#define WIDTH 64
#define HEIGHT 64
#define TIMESCALE 90000u
#define FRAME_DURATION 3000u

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

typedef struct PacketList {
    RinMediaDemuxPacketV1* items;
    uint32_t count;
    uint32_t capacity;
} PacketList;

static void list_push(PacketList* list, const RinMediaDemuxPacketV1* packet)
{
    if (list->count == list->capacity) {
        list->capacity = list->capacity ? list->capacity * 2u : 1024u;
        list->items = (RinMediaDemuxPacketV1*)realloc(
            list->items, (size_t)list->capacity * sizeof(*list->items));
        if (!list->items) { CHECK(0); return; }
    }
    list->items[list->count++] = *packet;
}

/* Page the whole index of `bytes` into per-track lists (track ids
 * 1 and 2). Returns the reported total, or 0 on failure. */
static uint32_t page_all(const uint8_t* bytes, size_t size,
                         PacketList* track1, PacketList* track2)
{
    RinMediaDemuxInfoV1 info;
    uint32_t total = 0;
    uint32_t first = 0;
    memset(&info, 0, sizeof info);
    if (rin_media_container_inspect(bytes, size, &info, sizeof info) !=
        RIN_MEDIA_DEMUX_OK)
        return 0;
    for (;;) {
        RinMediaDemuxPacketTableV1 table;
        uint32_t window_total = 0;
        int rc;
        memset(&table, 0, sizeof table);
        rc = rin_media_container_index_packets_from(
            bytes, size, &info, sizeof info, first, &table, sizeof table,
            &window_total);
        if (rc != RIN_MEDIA_DEMUX_OK) return 0;
        total = window_total;
        for (uint32_t i = 0; i < table.packet_count; ++i) {
            if (table.packets[i].track_id == 1u)
                list_push(track1, &table.packets[i]);
            else if (table.packets[i].track_id == 2u)
                list_push(track2, &table.packets[i]);
            else
                CHECK(0);
        }
        first += table.packet_count;
        if (table.packet_count == 0u || first >= total) break;
    }
    return total;
}

static void write_file(const char* path, const uint8_t* data, size_t size)
{
    FILE* f = fopen(path, "wb");
    CHECK(f != NULL);
    if (!f) return;
    CHECK(fwrite(data, 1u, size, f) == size);
    fclose(f);
}

int main(int argc, char** argv)
{
    const char* real_path = argc > 1 ? argv[1] : "test_mp4_long_real.mp4";
    const char* big_path = argc > 2 ? argv[2] : "test_mp4_long_big.mp4";
    RinMediaMp4MuxConfigV1 cfg = mux_config();
    static uint8_t mux_scratch[8192];
    static uint8_t sample_buf[1 << 16];
    int rc;

    /* --- C: co64 decision at the boundary --- */
    CHECK(rin_media_mp4_mux_chunk_needs_co64(0u) == 0);
    CHECK(rin_media_mp4_mux_chunk_needs_co64(40u) == 0);
    CHECK(rin_media_mp4_mux_chunk_needs_co64(UINT32_MAX) == 0);
    CHECK(rin_media_mp4_mux_chunk_needs_co64((uint64_t)UINT32_MAX + 1u) == 1);
    CHECK(rin_media_mp4_mux_chunk_needs_co64(UINT64_MAX) == 1);

    /* --- A: 1,000 real H.264 frames --- */
    {
        enum { FRAMES = 1000 };
        RinMediaMp4MuxV1 mux;
        RinMediaH264EncodeConfigV1 ecfg;
        RinMediaH264EncoderV1 enc;
        static uint8_t enc_scratch[1 << 20];
        static uint8_t au[1 << 16];
        static uint8_t y[WIDTH * HEIGHT], u[(WIDTH / 2) * (HEIGHT / 2)],
            v[(WIDTH / 2) * (HEIGHT / 2)];
        uint8_t* blob = (uint8_t*)malloc(16u << 20);
        uint8_t* file = NULL;
        uint32_t* sizes = (uint32_t*)malloc(FRAMES * sizeof(uint32_t));
        size_t blob_size = 0;
        size_t file_size = 0;
        size_t written = 0;
        int i;
        CHECK(blob != NULL && sizes != NULL);
        memset(&ecfg, 0, sizeof ecfg);
        ecfg.struct_size = sizeof ecfg;
        ecfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
        ecfg.width = WIDTH;
        ecfg.height = HEIGHT;
        ecfg.qp = 28;
        rc = rin_media_h264_encode_init(&enc, &ecfg, enc_scratch,
                                        rin_media_h264_encode_scratch_size(
                                            &ecfg));
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
        rc = rin_media_mp4_mux_init(&mux, &cfg, mux_scratch,
                                    sizeof mux_scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0; i < FRAMES; ++i) {
            size_t au_size = 0;
            size_t sample_size = 0;
            make_frame(i, y, u, v);
            rc = rin_media_h264_encode_frame(&enc, y, WIDTH, u, WIDTH / 2,
                                             v, WIDTH / 2, au, sizeof au,
                                             &au_size);
            CHECK(rc == RIN_MEDIA_H264_ENCODE_OK && au_size > 0u);
            rc = rin_media_mp4_mux_add_access_unit(
                &mux, au, au_size, FRAME_DURATION,
                RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
                sizeof sample_buf, &sample_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            sizes[i] = (uint32_t)sample_size;
            memcpy(blob + blob_size, sample_buf, sample_size);
            blob_size += sample_size;
        }
        CHECK(mux.sample_count == (uint32_t)FRAMES);
        CHECK(mux.ext_video != NULL); /* storage grew past scratch */
        file_size = rin_media_mp4_mux_file_size(&mux);
        CHECK(file_size > blob_size);
        file = (uint8_t*)malloc(file_size);
        CHECK(file != NULL);
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file,
                                      file_size, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(written == file_size);
        write_file(real_path, file, file_size);
        rin_media_mp4_mux_dispose(&mux);
        CHECK(mux.ext_video == NULL);

        {
            PacketList video = {0}, audio = {0};
            uint32_t total = page_all(file, file_size, &video, &audio);
            size_t offset = 0;
            uint32_t i;
            CHECK(total == (uint32_t)FRAMES);
            CHECK(video.count == (uint32_t)FRAMES);
            CHECK(audio.count == 0u);
            for (i = 0; i < video.count; ++i) {
                const RinMediaDemuxPacketV1* p = &video.items[i];
                CHECK(p->byte_size == sizes[i]);
                CHECK(p->duration_ticks == FRAME_DURATION);
                CHECK(p->timestamp_ticks ==
                      (uint64_t)i * FRAME_DURATION);
                CHECK((p->flags & RIN_MEDIA_DEMUX_PACKET_KEYFRAME) != 0u);
                CHECK(p->byte_offset == 40u + offset);
                CHECK(memcmp(file + p->byte_offset, blob + offset,
                             p->byte_size) == 0);
                offset += p->byte_size;
            }
            CHECK(offset == blob_size);
            free(video.items);
            free(audio.items);
        }
        free(blob);
        free(sizes);
        free(file);
    }

    /* --- B: 10,000 video + 20,000 PCM audio samples --- */
    {
        enum { VFRAMES = 10000, AFRAMES = 20000 };
        static const uint8_t tiny_au[] = {
            0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1e, 0xda, 0x02, 0x80, 0xb7,
            0xfe, 0x5c, 0x85, 0x00, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00,
            0x03, 0x00, 0x32, 0x8f, 0x16, 0x27, 0xe0, 0x00, 0x00, 0x00,
            0x01, 0x68, 0xce, 0x38, 0x80, 0x00, 0x00, 0x00, 0x01, 0x65,
            0x88, 0x84};
        RinMediaMp4MuxV1 mux;
        RinMediaMp4MuxAudioConfigV1 acfg;
        uint8_t* vblob = (uint8_t*)malloc(2u << 20);
        uint8_t* ablob = (uint8_t*)malloc(8u << 20);
        uint32_t* vsizes = (uint32_t*)malloc(VFRAMES * sizeof(uint32_t));
        uint8_t* file = NULL;
        size_t vsize = 0, asize = 0, file_size = 0, written = 0;
        int i;
        CHECK(vblob != NULL && ablob != NULL && vsizes != NULL);
        memset(&acfg, 0, sizeof acfg);
        acfg.struct_size = sizeof acfg;
        acfg.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
        acfg.sample_rate = 48000;
        acfg.channels = 1;
        rc = rin_media_mp4_mux_init_audio(&mux, &cfg, &acfg, mux_scratch,
                                          sizeof mux_scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0; i < VFRAMES; ++i) {
            size_t sample_size = 0;
            const uint32_t duration = 1000u + (uint32_t)(i % 3);
            const uint32_t flags = (i % 100) == 0
                                       ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                       : 0u;
            rc = rin_media_mp4_mux_add_access_unit(
                &mux, tiny_au, sizeof tiny_au, duration, flags,
                sample_buf, sizeof sample_buf, &sample_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            vsizes[i] = (uint32_t)sample_size;
            memcpy(vblob + vsize, sample_buf, sample_size);
            vsize += sample_size;
        }
        for (i = 0; i < AFRAMES; ++i) {
            /* PCM mono: duration 80 ticks = 160 payload bytes. */
            uint8_t pcm[160];
            size_t sample_size = 0;
            memset(pcm, i & 0xff, sizeof pcm);
            rc = rin_media_mp4_mux_add_audio_sample(
                &mux, pcm, sizeof pcm, 80u, sample_buf,
                sizeof sample_buf, &sample_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(sample_size == sizeof pcm);
            memcpy(ablob + asize, pcm, sizeof pcm);
            asize += sizeof pcm;
        }
        CHECK(mux.sample_count == (uint32_t)VFRAMES);
        CHECK(mux.audio_sample_count == (uint32_t)AFRAMES);
        CHECK(mux.ext_video != NULL && mux.ext_audio != NULL);
        file_size = rin_media_mp4_mux_file_size(&mux);
        CHECK(file_size > vsize + asize);
        file = (uint8_t*)malloc(file_size);
        CHECK(file != NULL);
        rc = rin_media_mp4_mux_finish_av(&mux, vblob, vsize, ablob, asize,
                                         file, file_size, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(written == file_size);
        write_file(big_path, file, file_size);
        rin_media_mp4_mux_dispose(&mux);

        {
            RinMediaDemuxInfoV1 info;
            RinMediaDemuxPacketTableV1 table;
            memset(&info, 0, sizeof info);
            CHECK(rin_media_container_inspect(file, file_size, &info,
                                              sizeof info) ==
                  RIN_MEDIA_DEMUX_OK);
            CHECK(info.track_count == 2u);
            /* The plain call keeps its table contract: a total
             * above 256 entries fails rather than truncating. */
            memset(&table, 0, sizeof table);
            CHECK(rin_media_container_index_packets(
                      file, file_size, &info, sizeof info, &table,
                      sizeof table) == RIN_MEDIA_DEMUX_UNSUPPORTED);
        }
        {
            PacketList video = {0}, audio = {0};
            uint32_t total = page_all(file, file_size, &video, &audio);
            size_t voff = 0, aoff = 0;
            uint64_t vts = 0, ats = 0;
            uint32_t i;
            CHECK(total == (uint32_t)(VFRAMES + AFRAMES));
            CHECK(video.count == (uint32_t)VFRAMES);
            CHECK(audio.count == (uint32_t)AFRAMES);
            for (i = 0; i < video.count; ++i) {
                const RinMediaDemuxPacketV1* p = &video.items[i];
                CHECK(p->byte_size == vsizes[i]);
                CHECK(p->duration_ticks == 1000u + (i % 3u));
                CHECK(p->timestamp_ticks == vts);
                CHECK(((p->flags & RIN_MEDIA_DEMUX_PACKET_KEYFRAME) !=
                       0u) == ((i % 100u) == 0u));
                CHECK(memcmp(file + p->byte_offset, vblob + voff,
                             p->byte_size) == 0);
                voff += p->byte_size;
                vts += p->duration_ticks;
            }
            for (i = 0; i < audio.count; ++i) {
                const RinMediaDemuxPacketV1* p = &audio.items[i];
                CHECK(p->byte_size == 160u);
                CHECK(p->duration_ticks == 80u);
                CHECK(p->timestamp_ticks == ats);
                CHECK(memcmp(file + p->byte_offset, ablob + aoff,
                             p->byte_size) == 0);
                aoff += p->byte_size;
                ats += p->duration_ticks;
            }
            CHECK(voff == vsize && aoff == asize);
            free(video.items);
            free(audio.items);
        }
        free(vblob);
        free(ablob);
        free(vsizes);
        free(file);
    }

    /* --- D: the SAMPLE_LIMIT ceiling, via seeded counters --- */
    {
        RinMediaMp4MuxV1 mux;
        static const uint8_t tiny_au[] = {
            0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1e, 0xda, 0x02, 0x80, 0xb7,
            0xfe, 0x5c, 0x85, 0x00, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00,
            0x03, 0x00, 0x32, 0x8f, 0x16, 0x27, 0xe0, 0x00, 0x00, 0x00,
            0x01, 0x68, 0xce, 0x38, 0x80, 0x00, 0x00, 0x00, 0x01, 0x65,
            0x88, 0x84};
        size_t ss = 0;
        rc = rin_media_mp4_mux_init(&mux, &cfg, mux_scratch,
                                    sizeof mux_scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        /* One below the ceiling: the add succeeds (and grows the
         * storage to hold the seeded range); at the ceiling the
         * next add is LIMIT, not a truncation. */
        mux.sample_count = RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT - 1u;
        rc = rin_media_mp4_mux_add_access_unit(
            &mux, tiny_au, sizeof tiny_au, 1u,
            RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
            sizeof sample_buf, &ss);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(mux.sample_count == RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT);
        rc = rin_media_mp4_mux_add_access_unit(
            &mux, tiny_au, sizeof tiny_au, 1u,
            RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, sample_buf,
            sizeof sample_buf, &ss);
        CHECK(rc == RIN_MEDIA_MP4_MUX_LIMIT);
        rin_media_mp4_mux_dispose(&mux);
    }

    printf("test_mp4_long: checks=%d failures=%d\n", checks, failures);
    return failures != 0;
}
