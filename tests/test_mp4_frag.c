/* SPDX-License-Identifier: MIT */
/* Standalone checks for the fragmented MP4 path: the muxer's
 * fragmented mode (rinmedia_mp4_mux.c init_frag / frag_write_*) and
 * the demuxer's fragmented reader (rinmedia_demux.c). The mux side
 * is verified structurally with an in-test box walker (mfhd
 * sequence numbers, tfdt bases, trun data offsets pointing at the
 * exact payload bytes) and by the keyframe / write-failure rules;
 * the demux side is verified packet-for-packet against the same
 * content muxed as a regular MP4, against FFmpeg-produced
 * fragmented files, and by truncation / mutation passes. The test
 * writes its A/V fragmented file to argv[1] for external ffprobe /
 * ffmpeg verification. */
#include "rinmedia_aac_encode.h"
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
#define AAC_FRAMES 47
#define AAC_FRAME_SAMPLES 1024u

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

/* --- Memory sink for the fragmented writer -------------------------- */

typedef struct Sink {
    uint8_t* data;
    size_t capacity;
    size_t size;
    int calls;
    int fail_on_call; /* 1-based write call to fail; 0 = never */
    int sync_calls;
    int fail_sync;
} Sink;

static int sink_write(void* context, const uint8_t* data, size_t size)
{
    Sink* s = (Sink*)context;
    s->calls += 1;
    if (s->fail_on_call != 0 && s->calls == s->fail_on_call)
        return -1; /* fail before appending: the sink stays clean */
    if (size > s->capacity - s->size) return -1;
    memcpy(s->data + s->size, data, size);
    s->size += size;
    return 0;
}

static int sink_sync(void* context)
{
    Sink* s = (Sink*)context;
    s->sync_calls += 1;
    return s->fail_sync ? -1 : 0;
}

/* --- In-test box walker ---------------------------------------------- */

static uint32_t rd32(const uint8_t* p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static int box_is(const uint8_t* file, size_t offset, const char* type)
{
    return memcmp(file + offset + 4, type, 4) == 0;
}

/* Find a direct child box of the container at [begin, end); returns
 * its offset or SIZE_MAX. */
static size_t find_child(const uint8_t* file, size_t begin, size_t end,
                         const char* type)
{
    size_t off = begin;
    while (off + 8u <= end) {
        uint32_t size = rd32(file + off);
        if (size < 8u || off + size > end) return SIZE_MAX;
        if (box_is(file, off, type)) return off;
        off += size;
    }
    return SIZE_MAX;
}

/* One parsed traf: the facts the fragment contract pins down. */
typedef struct TrafInfo {
    uint32_t track_id;
    uint64_t tfdt;
    uint32_t trun_count;
    uint32_t trun_data_offset;
    uint32_t first_duration;
    uint32_t first_size;
    uint32_t first_flags;
} TrafInfo;

/* Parse the moof at `offset`: mfhd sequence + up to two trafs.
 * Returns the moof size, or 0 on a structural problem. */
static uint32_t parse_moof(const uint8_t* file, size_t offset,
                           uint32_t* sequence, TrafInfo* trafs,
                           int* traf_count)
{
    uint32_t moof_size = rd32(file + offset);
    size_t end = offset + moof_size;
    size_t child = offset + 8u;
    *traf_count = 0;
    if (!box_is(file, offset, "moof") || moof_size < 16u) return 0;
    if (!box_is(file, child, "mfhd")) return 0;
    *sequence = rd32(file + child + 12);
    child += rd32(file + child);
    while (child + 8u <= end) {
        uint32_t traf_size = rd32(file + child);
        size_t t = child + 8u;
        TrafInfo* info;
        if (!box_is(file, child, "traf") || traf_size < 8u ||
            child + traf_size > end || *traf_count >= 2)
            return 0;
        info = &trafs[*traf_count];
        memset(info, 0, sizeof *info);
        /* tfhd */
        if (!box_is(file, t, "tfhd")) return 0;
        info->track_id = rd32(file + t + 12);
        t += rd32(file + t);
        /* tfdt */
        if (!box_is(file, t, "tfdt")) return 0;
        if (file[t + 8] == 1u) {
            info->tfdt = ((uint64_t)rd32(file + t + 12) << 32) |
                         rd32(file + t + 16);
        } else {
            info->tfdt = rd32(file + t + 12);
        }
        t += rd32(file + t);
        /* trun */
        if (!box_is(file, t, "trun")) return 0;
        info->trun_count = rd32(file + t + 12);
        info->trun_data_offset = rd32(file + t + 16);
        if (info->trun_count != 0u) {
            info->first_duration = rd32(file + t + 20);
            info->first_size = rd32(file + t + 24);
            info->first_flags = rd32(file + t + 28);
        }
        *traf_count += 1;
        child += traf_size;
    }
    return child == end ? moof_size : 0u;
}

/* --- Shared encoded content -------------------------------------------
 * 30 H.264 frames (idr_interval 10) and 47 AAC frames, encoded once
 * and fed to both the regular and the fragmented muxer. */

static uint8_t au_store[FRAMES][1 << 15];
static size_t au_sizes[FRAMES];
static int au_keyframe[FRAMES];
static uint8_t aac_store[AAC_FRAMES][8192];
static size_t aac_sizes[AAC_FRAMES];
static int16_t aac_pcm[AAC_FRAMES * 1024 * 2];
static RinMediaMp4MuxAacConfigV1 aac_mux_config;

static void encode_content(void)
{
    RinMediaH264EncodeConfigV1 ecfg;
    RinMediaH264EncoderV1 enc;
    static uint8_t enc_scratch[1 << 20];
    static uint8_t y[WIDTH * HEIGHT], u[(WIDTH / 2) * (HEIGHT / 2)],
        v[(WIDTH / 2) * (HEIGHT / 2)];
    RinMediaAacEncodeConfigV1 aec;
    RinMediaAacEncoderV1 aenc;
    static uint8_t aenc_scratch[1 << 19];
    int rc;
    int i;

    memset(&ecfg, 0, sizeof ecfg);
    ecfg.struct_size = sizeof ecfg;
    ecfg.abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    ecfg.width = WIDTH;
    ecfg.height = HEIGHT;
    ecfg.qp = 28;
    ecfg.idr_interval = 10u;
    rc = rin_media_h264_encode_init(
        &enc, &ecfg, enc_scratch,
        rin_media_h264_encode_scratch_size(&ecfg));
    CHECK(rc == RIN_MEDIA_H264_ENCODE_OK);
    for (i = 0; i < FRAMES; ++i) {
        size_t written = 0;
        make_frame(i, y, u, v);
        rc = rin_media_h264_encode_frame(&enc, y, WIDTH, u, WIDTH / 2,
                                         v, WIDTH / 2, au_store[i],
                                         sizeof au_store[i], &written);
        CHECK(rc == RIN_MEDIA_H264_ENCODE_OK && written > 0u);
        au_sizes[i] = written;
        au_keyframe[i] = rin_media_h264_encode_last_frame_keyframe(&enc);
    }
    CHECK(au_keyframe[0] == 1 && au_keyframe[10] == 1 &&
          au_keyframe[20] == 1);
    CHECK(au_keyframe[1] == 0 && au_keyframe[11] == 0);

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
    for (i = 0; i < AAC_FRAMES * 1024; ++i) {
        static const int16_t qw[4] = {0, 11585, 16384, 11585};
        int16_t s = qw[(i / 12) & 3];
        if (((i / 12) & 4) != 0) s = (int16_t)-s;
        aac_pcm[2 * i] = s;
        aac_pcm[2 * i + 1] = s;
    }
    for (i = 0; i < AAC_FRAMES; ++i) {
        size_t raw_len = 0;
        rc = rin_media_aac_encode_frame(&aenc, aac_pcm + i * 2048,
                                        aac_store[i], sizeof aac_store[i],
                                        &raw_len);
        CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK && raw_len > 0u);
        aac_sizes[i] = raw_len;
    }

    memset(&aac_mux_config, 0, sizeof aac_mux_config);
    aac_mux_config.struct_size = sizeof aac_mux_config;
    aac_mux_config.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
    aac_mux_config.sample_rate = 48000u;
    aac_mux_config.channels = 2u;
    aac_mux_config.avg_bitrate = 256000u;
    aac_mux_config.asc_size =
        (uint32_t)rin_media_aac_encode_audio_specific_config(
            &aec, aac_mux_config.asc, sizeof aac_mux_config.asc);
    aac_mux_config.priming_samples = 1024u;
    CHECK(rin_media_mp4_mux_aac_config_valid(&aac_mux_config) == 1);
}

/* Feed one video frame + a range of AAC frames to a muxer,
 * appending converted samples to the caller's blobs. */
static void feed_range(RinMediaMp4MuxV1* mux, int video_from,
                       int video_to, int aac_from, int aac_to,
                       uint8_t* vblob, size_t* vblob_size, uint8_t* ablob,
                       size_t* ablob_size)
{
    static uint8_t sample[1 << 16];
    int i;
    int rc;
    for (i = video_from; i < video_to; ++i) {
        size_t ss = 0;
        rc = rin_media_mp4_mux_add_access_unit(
            mux, au_store[i], au_sizes[i], FRAME_DURATION,
            au_keyframe[i] ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME : 0u,
            sample, sizeof sample, &ss);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        memcpy(vblob + *vblob_size, sample, ss);
        *vblob_size += ss;
    }
    for (i = aac_from; i < aac_to; ++i) {
        size_t ss = 0;
        rc = rin_media_mp4_mux_add_aac_sample(
            mux, aac_store[i], aac_sizes[i], AAC_FRAME_SAMPLES, sample,
            sizeof sample, &ss);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        memcpy(ablob + *ablob_size, sample, ss);
        *ablob_size += ss;
    }
}

/* The A/V fragmented file, kept for the demux phases. */
static uint8_t frag_file[1 << 20];
static size_t frag_file_size = 0;
/* Fragment byte boundaries: offset just past each fragment's mdat. */
static size_t frag_ends[3];
/* The regular file of the same content. */
static uint8_t reg_file[1 << 20];
static size_t reg_file_size = 0;
/* Converted sample blobs (identical for both muxers). */
static uint8_t video_blob[1 << 20];
static size_t video_blob_size = 0;
static uint32_t video_sample_sizes[FRAMES];
static uint8_t audio_blob[1 << 20];
static size_t audio_blob_size = 0;

static void phase_mux_av(void)
{
    RinMediaMp4MuxConfigV1 cfg = mux_config();
    static uint8_t scratch[1 << 16];
    static uint8_t fvblob[1 << 20], fablob[1 << 20];
    RinMediaMp4MuxV1 mux;
    Sink sink;
    int rc;
    /* Fragment plan: video frames [0,10) [10,20) [20,30); AAC
     * frames [0,16) [16,32) [32,47). */
    static const int vfrom[3] = {0, 10, 20};
    static const int afrom[3] = {0, 16, 32};
    static const int acount[3] = {16, 16, 15};
    int f;

    /* Regular muxer: identical content, one finish. */
    {
        RinMediaMp4MuxV1 rmux;
        size_t written = 0;
        rc = rin_media_mp4_mux_init_aac(
            &rmux, &cfg, &aac_mux_config, scratch,
            rin_media_mp4_mux_scratch_size(&cfg));
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        feed_range(&rmux, 0, FRAMES, 0, AAC_FRAMES, video_blob,
                   &video_blob_size, audio_blob, &audio_blob_size);
        {
            int i;
            for (i = 0; i < FRAMES; ++i)
                video_sample_sizes[i] = rmux.sample_sizes[i];
        }
        rc = rin_media_mp4_mux_finish_av(&rmux, video_blob,
                                         video_blob_size, audio_blob,
                                         audio_blob_size, reg_file,
                                         sizeof reg_file, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        reg_file_size = written;
    }

    /* Fragmented muxer. */
    rc = rin_media_mp4_mux_init_frag_aac(
        &mux, &cfg, &aac_mux_config, scratch,
        rin_media_mp4_mux_scratch_size(&cfg));
    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
    CHECK(mux.fragmented == 1u);
    CHECK(rin_media_mp4_mux_file_size(&mux) == 0u);

    memset(&sink, 0, sizeof sink);
    sink.data = frag_file;
    sink.capacity = sizeof frag_file;

    /* Header before any access unit: invalid (no avcC yet). */
    rc = rin_media_mp4_mux_frag_write_header(&mux, sink_write, &sink);
    CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
    CHECK(sink.size == 0u);

    /* Feed fragment 1's samples, then the header. */
    {
        size_t fvb = 0, fab = 0;
        feed_range(&mux, vfrom[0], vfrom[0] + 10, afrom[0],
                   afrom[0] + acount[0], fvblob, &fvb, fablob, &fab);
        rc = rin_media_mp4_mux_frag_write_header(&mux, sink_write,
                                                 &sink);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(sink.size > 0u);
        CHECK(sink.sync_calls == 0); /* header does not sync */
        /* ftyp brands: isom major, iso6 among the compatibles
         * (brand slots at 16/20/24/28/32). */
        CHECK(box_is(frag_file, 0, "ftyp"));
        CHECK(rd32(frag_file) == 36u);
        CHECK(memcmp(frag_file + 24, "iso6", 4) == 0);
        /* moov carries mvex and an empty video stsz. */
        CHECK(box_is(frag_file, 36, "moov"));
        CHECK(find_child(frag_file, 44, sink.size, "mvex") != SIZE_MAX);
        rc = rin_media_mp4_mux_frag_write_fragment(
            &mux, fvblob, fvb, fablob, fab, sink_write, &sink,
            sink_sync, &sink);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(mux.frag_count == 1u);
        CHECK(mux.sample_count == 0u && mux.audio_sample_count == 0u);
        CHECK(sink.sync_calls == 1);
        frag_ends[0] = sink.size;
    }
    for (f = 1; f < 3; ++f) {
        size_t fvb = 0, fab = 0;
        feed_range(&mux, vfrom[f], vfrom[f] + 10, afrom[f],
                   afrom[f] + acount[f], fvblob, &fvb, fablob, &fab);
        /* The per-fragment blobs equal the matching slices of the
         * whole-stream blobs (same converted samples). */
        {
            size_t voff = 0, aoff = 0;
            int i;
            for (i = 0; i < vfrom[f]; ++i) voff += video_sample_sizes[i];
            for (i = 0; i < afrom[f]; ++i) aoff += aac_sizes[i];
            CHECK(memcmp(fvblob, video_blob + voff, fvb) == 0);
            CHECK(memcmp(fablob, audio_blob + aoff, fab) == 0);
        }
        rc = rin_media_mp4_mux_frag_write_fragment(
            &mux, fvblob, fvb, fablob, fab, sink_write, &sink,
            sink_sync, &sink);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        frag_ends[f] = sink.size;
    }
    CHECK(mux.frag_count == 3u);
    CHECK(sink.sync_calls == 3);
    frag_file_size = sink.size;

    /* Structural verification of the emitted fragments. */
    {
        size_t off = find_child(frag_file, 0, frag_file_size, "moof");
        uint64_t expect_video_tfdt = 0, expect_audio_tfdt = 0;
        CHECK(off != SIZE_MAX);
        for (f = 0; f < 3; ++f) {
            uint32_t sequence = 0;
            TrafInfo trafs[2];
            int traf_count = 0;
            uint32_t moof_size;
            const TrafInfo* vt = NULL;
            const TrafInfo* at = NULL;
            int t;
            CHECK(box_is(frag_file, off, "moof"));
            moof_size = parse_moof(frag_file, off, &sequence, trafs,
                                   &traf_count);
            CHECK(moof_size != 0u);
            CHECK(sequence == (uint32_t)(f + 1));
            CHECK(traf_count == 2);
            for (t = 0; t < traf_count; ++t) {
                if (trafs[t].track_id == 1u) vt = &trafs[t];
                if (trafs[t].track_id == 2u) at = &trafs[t];
            }
            CHECK(vt != NULL && at != NULL);
            if (vt != NULL) {
                size_t payload_at;
                CHECK(vt->tfdt == expect_video_tfdt);
                CHECK(vt->trun_count == 10u);
                CHECK(vt->first_duration == FRAME_DURATION);
                CHECK(vt->first_size ==
                      video_sample_sizes[vfrom[f]]);
                CHECK(vt->first_flags == 0x02000000u);
                /* data_offset lands exactly on the first sample's
                 * bytes (moof-relative). */
                payload_at = off + vt->trun_data_offset;
                CHECK(payload_at + vt->first_size <= frag_file_size);
                {
                    size_t voff = 0;
                    int i;
                    for (i = 0; i < vfrom[f]; ++i)
                        voff += video_sample_sizes[i];
                    CHECK(memcmp(frag_file + payload_at,
                                 video_blob + voff,
                                 vt->first_size) == 0);
                }
                expect_video_tfdt += 10u * FRAME_DURATION;
            }
            if (at != NULL) {
                CHECK(at->tfdt == expect_audio_tfdt);
                CHECK(at->trun_count == (uint32_t)acount[f]);
                CHECK(at->first_duration == AAC_FRAME_SAMPLES);
                CHECK(at->first_size == (uint32_t)aac_sizes[afrom[f]]);
                expect_audio_tfdt +=
                    (uint64_t)acount[f] * AAC_FRAME_SAMPLES;
            }
            off += moof_size;
            CHECK(box_is(frag_file, off, "mdat"));
            off += rd32(frag_file + off);
            CHECK(off == frag_ends[f]);
        }
        CHECK(off == frag_file_size);
    }

    /* finish after the last fragment; a regular finish is refused. */
    {
        static uint8_t scratch_file[1 << 16];
        size_t scratch_written = 0;
        rc = rin_media_mp4_mux_finish_av(&mux, video_blob,
                                         video_blob_size, audio_blob,
                                         audio_blob_size, scratch_file,
                                         sizeof scratch_file,
                                         &scratch_written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
        CHECK(scratch_written == 0u);
    }
    rc = rin_media_mp4_mux_frag_finish(&mux);
    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
}

static void phase_rules(void)
{
    RinMediaMp4MuxConfigV1 cfg = mux_config();
    static uint8_t scratch[1 << 16];
    static uint8_t out[1 << 18];
    static uint8_t vblob[1 << 16], ablob[1 << 16];
    RinMediaMp4MuxV1 mux;
    Sink sink;
    int rc;

    rc = rin_media_mp4_mux_init_frag_aac(
        &mux, &cfg, &aac_mux_config, scratch,
        rin_media_mp4_mux_scratch_size(&cfg));
    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
    memset(&sink, 0, sizeof sink);
    sink.data = out;
    sink.capacity = sizeof out;

    /* Fragment with nothing buffered: invalid. */
    {
        size_t fvb = 0, fab = 0;
        feed_range(&mux, 0, 1, 0, 0, vblob, &fvb, ablob, &fab);
        rc = rin_media_mp4_mux_frag_write_header(&mux, sink_write,
                                                 &sink);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        /* frag_finish with samples still buffered: invalid. */
        rc = rin_media_mp4_mux_frag_finish(&mux);
        CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
        rc = rin_media_mp4_mux_frag_write_fragment(
            &mux, vblob, fvb, ablob, fab, sink_write, &sink, sink_sync,
            &sink);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
    }
    rc = rin_media_mp4_mux_frag_write_fragment(
        &mux, vblob, 0, ablob, 0, sink_write, &sink, sink_sync, &sink);
    CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID); /* nothing buffered */

    /* A fragment may not start with a non-keyframe: the muxer's
     * first-sample rule applies per fragment, so buffering a
     * non-keyframe as the fragment's first video sample is refused
     * at add time and nothing is written or buffered. */
    {
        static uint8_t sample[1 << 16];
        size_t ss = 0;
        size_t size_before = sink.size;
        rc = rin_media_mp4_mux_add_access_unit(
            &mux, au_store[1], au_sizes[1], FRAME_DURATION, 0u, sample,
            sizeof sample, &ss);
        CHECK(rc == RIN_MEDIA_MP4_MUX_INVALID);
        CHECK(mux.sample_count == 0u);
        CHECK(sink.size == size_before);
        CHECK(mux.frag_count == 1u);
        /* A keyframe starts the next fragment normally. */
        {
            size_t fvb = 0, fab = 0;
            feed_range(&mux, 10, 12, 0, 0, vblob, &fvb, ablob, &fab);
            CHECK(mux.sample_count == 2u);
            rc = rin_media_mp4_mux_frag_write_fragment(
                &mux, vblob, fvb, ablob, fab, sink_write, &sink,
                sink_sync, &sink);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(mux.frag_count == 2u);
        }
    }

    /* A write failure mid-fragment: WRITE_FAILED, state unchanged,
     * and the retry with a healthy sink succeeds. */
    {
        RinMediaMp4MuxV1 m2;
        static uint8_t out2[1 << 18];
        static uint8_t vb2[1 << 16], ab2[1 << 16];
        Sink s2;
        size_t fvb = 0, fab = 0;
        rc = rin_media_mp4_mux_init_frag_aac(
            &m2, &cfg, &aac_mux_config, scratch,
            rin_media_mp4_mux_scratch_size(&cfg));
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        memset(&s2, 0, sizeof s2);
        s2.data = out2;
        s2.capacity = sizeof out2;
        feed_range(&m2, 0, 1, 0, 2, vb2, &fvb, ab2, &fab);
        rc = rin_media_mp4_mux_frag_write_header(&m2, sink_write, &s2);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        /* Fail the fragment's second write call (inside the moof). */
        s2.fail_on_call = s2.calls + 2;
        rc = rin_media_mp4_mux_frag_write_fragment(
            &m2, vb2, fvb, ab2, fab, sink_write, &s2, sink_sync, &s2);
        CHECK(rc == RIN_MEDIA_MP4_MUX_WRITE_FAILED);
        CHECK(m2.frag_count == 0u);
        CHECK(m2.sample_count == 1u && m2.audio_sample_count == 2u);
        s2.fail_on_call = 0;
        rc = rin_media_mp4_mux_frag_write_fragment(
            &m2, vb2, fvb, ab2, fab, sink_write, &s2, sink_sync, &s2);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(m2.frag_count == 1u);
        /* A failing sync also surfaces as WRITE_FAILED. */
        fvb = 0;
        fab = 0;
        feed_range(&m2, 10, 11, 2, 3, vb2, &fvb, ab2, &fab);
        s2.fail_sync = 1;
        rc = rin_media_mp4_mux_frag_write_fragment(
            &m2, vb2, fvb, ab2, fab, sink_write, &s2, sink_sync, &s2);
        CHECK(rc == RIN_MEDIA_MP4_MUX_WRITE_FAILED);
        CHECK(m2.frag_count == 1u);
    }
}

static void phase_pcm(void)
{
    RinMediaMp4MuxConfigV1 cfg = mux_config();
    RinMediaMp4MuxAudioConfigV1 pcfg;
    static uint8_t scratch[1 << 16];
    static uint8_t out[1 << 18];
    static uint8_t vblob[1 << 16], ablob[1 << 16];
    static int16_t pcm[2 * 4096];
    RinMediaMp4MuxV1 mux;
    Sink sink;
    int rc;
    int i;

    memset(&pcfg, 0, sizeof pcfg);
    pcfg.struct_size = sizeof pcfg;
    pcfg.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
    pcfg.sample_rate = 48000u;
    pcfg.channels = 2u; /* PCM is interleaved S16LE by contract */
    for (i = 0; i < 2 * 4096; ++i) pcm[i] = (int16_t)(i * 7 - 20000);

    rc = rin_media_mp4_mux_init_frag_audio(
        &mux, &cfg, &pcfg, scratch,
        rin_media_mp4_mux_scratch_size(&cfg));
    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
    memset(&sink, 0, sizeof sink);
    sink.data = out;
    sink.capacity = sizeof out;
    {
        static uint8_t sample[1 << 16];
        size_t fvb = 0, fab = 0, ss = 0;
        feed_range(&mux, 0, 1, 0, 0, vblob, &fvb, ablob, &fab);
        rc = rin_media_mp4_mux_add_audio_sample(
            &mux, (const uint8_t*)pcm, 4096u * 4u, 4096u, sample,
            sizeof sample, &ss);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK && ss == 4096u * 4u);
        memcpy(ablob + fab, sample, ss);
        fab += ss;
        rc = rin_media_mp4_mux_frag_write_header(&mux, sink_write,
                                                 &sink);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        rc = rin_media_mp4_mux_frag_write_fragment(
            &mux, vblob, fvb, ablob, fab, sink_write, &sink, sink_sync,
            &sink);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        /* The PCM payload lands byte-exact in the mdat. */
        {
            size_t moof = find_child(out, 0, sink.size, "moof");
            uint32_t sequence = 0;
            TrafInfo trafs[2];
            int traf_count = 0;
            CHECK(moof != SIZE_MAX);
            CHECK(parse_moof(out, moof, &sequence, trafs,
                             &traf_count) != 0u);
            CHECK(traf_count == 2);
            CHECK(trafs[1].track_id == 2u &&
                  trafs[1].tfdt == 0u &&
                  trafs[1].trun_count == 1u &&
                  trafs[1].first_size == 4096u * 4u);
            CHECK(memcmp(out + moof + trafs[1].trun_data_offset, pcm,
                         4096u * 4u) == 0);
        }
        rc = rin_media_mp4_mux_frag_finish(&mux);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
    }
}

/* --- Demux phases ----------------------------------------------------- */

static RinMediaDemuxInfoV1 g_info;
static RinMediaDemuxPacketTableV1 g_frag_table;
static RinMediaDemuxPacketTableV1 g_reg_table;

static int inspect_ok(const uint8_t* data, size_t size,
                      RinMediaDemuxInfoV1* info)
{
    memset(info, 0, sizeof *info);
    info->struct_size = sizeof *info;
    info->abi_version = RIN_MEDIA_DEMUX_ABI_V1;
    return rin_media_container_inspect(data, size, info, sizeof *info) ==
           RIN_MEDIA_DEMUX_OK;
}

static const RinMediaDemuxTrackV1* find_track(
    const RinMediaDemuxInfoV1* info, uint32_t track_id)
{
    uint32_t i;
    for (i = 0; i < info->track_count; ++i)
        if (info->tracks[i].track_id == track_id) return &info->tracks[i];
    return NULL;
}

/* Compare two packet tables track by track (storage order differs
 * between the regular and fragmented layouts, but each track's own
 * sequence must agree in size, timestamp, duration, flags and
 * payload bytes). */
static void compare_track_sequences(const uint8_t* data_a, size_t size_a,
                                    const RinMediaDemuxPacketV1* pkts_a,
                                    uint32_t count_a,
                                    const uint8_t* data_b, size_t size_b,
                                    const RinMediaDemuxPacketV1* pkts_b,
                                    uint32_t count_b)
{
    static uint8_t bufa[1 << 20], bufb[1 << 20];
    uint32_t track_id;
    for (track_id = 1; track_id <= 2; ++track_id) {
        uint32_t ia = 0, ib = 0;
        for (;;) {
            const RinMediaDemuxPacketV1* pa = NULL;
            const RinMediaDemuxPacketV1* pb = NULL;
            size_t ca = 0, cb = 0;
            int rc;
            while (ia < count_a && pa == NULL) {
                if (pkts_a[ia].track_id == track_id)
                    pa = &pkts_a[ia];
                ++ia;
            }
            while (ib < count_b && pb == NULL) {
                if (pkts_b[ib].track_id == track_id)
                    pb = &pkts_b[ib];
                ++ib;
            }
            CHECK((pa == NULL) == (pb == NULL));
            if (pa == NULL || pb == NULL) break;
            if (pa->byte_size != pb->byte_size ||
                pa->timestamp_ticks != pb->timestamp_ticks ||
                pa->duration_ticks != pb->duration_ticks ||
                pa->flags != pb->flags) {
                printf("packet mismatch track %u: size %u vs %u, "
                       "ts %llu vs %llu, dur %u vs %u, flags %u "
                       "vs %u\n",
                       track_id, pa->byte_size, pb->byte_size,
                       (unsigned long long)pa->timestamp_ticks,
                       (unsigned long long)pb->timestamp_ticks,
                       pa->duration_ticks, pb->duration_ticks,
                       pa->flags, pb->flags);
            }
            CHECK(pa->byte_size == pb->byte_size);
            CHECK(pa->timestamp_ticks == pb->timestamp_ticks);
            CHECK(pa->duration_ticks == pb->duration_ticks);
            CHECK(pa->flags == pb->flags);
            rc = rin_media_container_copy_packet(
                data_a, size_a, pa, sizeof *pa, bufa, sizeof bufa, &ca);
            CHECK(rc == RIN_MEDIA_DEMUX_OK && ca == pa->byte_size);
            rc = rin_media_container_copy_packet(
                data_b, size_b, pb, sizeof *pb, bufb, sizeof bufb, &cb);
            CHECK(rc == RIN_MEDIA_DEMUX_OK && cb == pb->byte_size);
            CHECK(ca == cb && memcmp(bufa, bufb, ca) == 0);
        }
    }
}

static void phase_demux_roundtrip(void)
{
    RinMediaDemuxInfoV1 reg_info;
    const RinMediaDemuxTrackV1* vt;
    const RinMediaDemuxTrackV1* at;
    uint32_t total = 0;
    int rc;

    CHECK(inspect_ok(frag_file, frag_file_size, &g_info));
    CHECK(g_info.track_count == 2u);
    vt = find_track(&g_info, 1u);
    at = find_track(&g_info, 2u);
    CHECK(vt != NULL && at != NULL);
    if (vt != NULL) {
        CHECK(vt->duration_ticks == 30u * FRAME_DURATION);
        CHECK(vt->time_scale == TIMESCALE);
    }
    if (at != NULL) {
        /* Media duration (47 frames) from the fragments, and the
         * priming offset from the edit list, exactly as the
         * regular file reports them. */
        CHECK(at->duration_ticks == 47u * 1024u);
        CHECK(at->initial_offset_ticks == 1024u);
    }
    CHECK(g_info.duration_ticks == 30u * FRAME_DURATION);

    rc = rin_media_container_index_packets_from(
        frag_file, frag_file_size, &g_info, sizeof g_info, 0,
        &g_frag_table, sizeof g_frag_table, &total);
    CHECK(rc == RIN_MEDIA_DEMUX_OK);
    CHECK(total == 77u);
    CHECK(g_frag_table.packet_count == 77u);

    /* The plain bounded call agrees (77 <= 256). */
    {
        static RinMediaDemuxPacketTableV1 plain;
        rc = rin_media_container_index_packets(
            frag_file, frag_file_size, &g_info, sizeof g_info, &plain,
            sizeof plain);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        CHECK(plain.packet_count == 77u);
        CHECK(memcmp(plain.packets, g_frag_table.packets,
                     77u * sizeof(RinMediaDemuxPacketV1)) == 0);
    }

    /* Same content as a regular MP4: per-track sequences identical. */
    CHECK(inspect_ok(reg_file, reg_file_size, &reg_info));
    rc = rin_media_container_index_packets(
        reg_file, reg_file_size, &reg_info, sizeof reg_info,
        &g_reg_table, sizeof g_reg_table);
    CHECK(rc == RIN_MEDIA_DEMUX_OK);
    CHECK(g_reg_table.packet_count == 77u);
    compare_track_sequences(frag_file, frag_file_size,
                            g_frag_table.packets,
                            g_frag_table.packet_count, reg_file,
                            reg_file_size, g_reg_table.packets,
                            g_reg_table.packet_count);
}

static void phase_demux_windows(void)
{
    static RinMediaDemuxPacketTableV1 window;
    static RinMediaDemuxPacketTableV1 joined;
    uint32_t total = 0;
    uint32_t first;
    int rc;
    /* Windows are table-sized (256 packets): paging advances by
     * each window's returned count until the total is covered. */
    joined.packet_count = 0;
    for (first = 0; first < 77u;) {
        uint32_t step;
        rc = rin_media_container_index_packets_from(
            frag_file, frag_file_size, &g_info, sizeof g_info, first,
            &window, sizeof window, &total);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        CHECK(total == 77u);
        step = window.packet_count;
        memcpy(&joined.packets[joined.packet_count], window.packets,
               window.packet_count * sizeof(RinMediaDemuxPacketV1));
        joined.packet_count += window.packet_count;
        if (step == 0u) break;
        first += step;
    }
    CHECK(joined.packet_count == 77u);
    CHECK(memcmp(joined.packets, g_frag_table.packets,
                 77u * sizeof(RinMediaDemuxPacketV1)) == 0);
    /* One past the end is a caller error, reported with the total. */
    rc = rin_media_container_index_packets_from(
        frag_file, frag_file_size, &g_info, sizeof g_info, 78u,
        &window, sizeof window, &total);
    CHECK(rc == RIN_MEDIA_DEMUX_INVALID);
    CHECK(total == 77u);
}

static void phase_demux_truncation(void)
{
    static RinMediaDemuxPacketTableV1 table;
    /* Cut points and the packet totals they must yield: exactly
     * the complete fragments' samples. */
    static const struct {
        size_t cut;
        uint32_t packets;
    } cases[6] = {{0, 26}, {0, 26}, {0, 26}, {0, 52}, {0, 52}, {0, 0}};
    size_t cuts[6];
    size_t header_end = 36u + 1111u; /* ftyp + moov of this file */
    int i;
    cuts[0] = frag_ends[0];
    cuts[1] = frag_ends[0] + 5;        /* inside moof 2's header */
    cuts[2] = frag_ends[1] - 3;        /* inside mdat 2 */
    cuts[3] = frag_ends[1];
    cuts[4] = frag_ends[2] - 1;        /* last byte missing */
    cuts[5] = header_end;              /* header only, no fragments */
    for (i = 0; i < 6; ++i) {
        RinMediaDemuxInfoV1 info;
        uint32_t total = 0;
        int rc;
        CHECK(inspect_ok(frag_file, cuts[i], &info));
        rc = rin_media_container_index_packets_from(
            frag_file, cuts[i], &info, sizeof info, 0, &table,
            sizeof table, &total);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        CHECK(total == cases[i].packets);
        CHECK(table.packet_count == cases[i].packets);
        /* The kept packets are a prefix of the full table. */
        CHECK(memcmp(table.packets, g_frag_table.packets,
                     (size_t)cases[i].packets *
                         sizeof(RinMediaDemuxPacketV1)) == 0);
        if (i == 3) {
            const RinMediaDemuxTrackV1* vt = find_track(&info, 1u);
            const RinMediaDemuxTrackV1* at = find_track(&info, 2u);
            CHECK(vt != NULL && vt->duration_ticks == 60000u);
            CHECK(at != NULL && at->duration_ticks == 32768u);
            CHECK(info.duration_ticks == 60000u);
        }
    }
    /* A cut inside the moov itself leaves nothing recoverable. */
    {
        RinMediaDemuxInfoV1 info;
        CHECK(!inspect_ok(frag_file, 100u, &info));
    }
}

static void phase_demux_mutation(void)
{
    static uint8_t mutated[1 << 20];
    static RinMediaDemuxPacketTableV1 table;
    RinMediaDemuxInfoV1 info;
    size_t moof2 = frag_ends[0];
    uint32_t total = 0;
    int rc;

    /* mfhd sequence gap in fragment 2: structural failure. */
    memcpy(mutated, frag_file, frag_file_size);
    {
        size_t mfhd = moof2 + 8;
        mutated[mfhd + 15] = 7u; /* sequence 2 -> 7 (low byte) */
    }
    CHECK(!inspect_ok(mutated, frag_file_size, &info));
    CHECK(inspect_ok(frag_file, frag_file_size, &info));
    rc = rin_media_container_index_packets_from(
        mutated, frag_file_size, &info, sizeof info, 0, &table,
        sizeof table, &total);
    CHECK(rc == RIN_MEDIA_DEMUX_UNSUPPORTED);

    /* Video trun data offset of fragment 1 redirected into the
     * moof itself: structural failure (containment). */
    memcpy(mutated, frag_file, frag_file_size);
    {
        /* moof 1 at 1147: mfhd 16, traf, tfhd 16, tfdt 16, trun:
         * data_offset is the trun's 4th word. Locate "trun". */
        size_t off;
        int found = 0;
        for (off = 1147; off + 4 < frag_ends[0]; ++off) {
            if (memcmp(mutated + off, "trun", 4) == 0) {
                found = 1;
                break;
            }
        }
        CHECK(found);
        /* `off` is at the "trun" type bytes: version/flags at
         * off+4, sample_count at off+8, data_offset at off+12. */
        mutated[off + 12] = 0;
        mutated[off + 13] = 0;
        mutated[off + 14] = 0;
        mutated[off + 15] = 16; /* data_offset: 16, inside the moof */
    }
    rc = rin_media_container_index_packets_from(
        mutated, frag_file_size, &info, sizeof info, 0, &table,
        sizeof table, &total);
    CHECK(rc == RIN_MEDIA_DEMUX_UNSUPPORTED);

    /* A sample size in fragment 1 inflated past the file end: the
     * fragment reads as truncated (its samples are dropped, the
     * walk stops) — never an out-of-bounds read. */
    memcpy(mutated, frag_file, frag_file_size);
    {
        size_t off;
        int found = 0;
        for (off = 1147; off + 4 < frag_ends[0]; ++off) {
            if (memcmp(mutated + off, "trun", 4) == 0) {
                found = 1;
                break;
            }
        }
        CHECK(found);
        /* First entry's size field: entries start at off+16 with
         * (duration, size, flags) triples, so size is at off+20.
         * Inflate it to just under the 1 MiB packet cap: a claimed
         * size beyond the cap would be structural, but this one
         * merely overruns the file — the truncation case. */
        mutated[off + 20] = 0x00;
        mutated[off + 21] = 0x0f;
        mutated[off + 22] = 0xff;
        mutated[off + 23] = 0xff;
    }
    rc = rin_media_container_index_packets_from(
        mutated, frag_file_size, &info, sizeof info, 0, &table,
        sizeof table, &total);
    CHECK(rc == RIN_MEDIA_DEMUX_OK);
    CHECK(total == 0u);

    /* Deterministic byte-flip sweep over the fragment region: any
     * outcome must be a typed result, never a crash (the ASan
     * build watches the bounds). */
    {
        uint32_t rng = 0x12345678u;
        int iter;
        for (iter = 0; iter < 200; ++iter) {
            size_t at;
            RinMediaDemuxInfoV1 minfo;
            memcpy(mutated, frag_file, frag_file_size);
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            at = 1147u + (rng % (frag_file_size - 1147u));
            mutated[at] ^= 0x40u;
            if (inspect_ok(mutated, frag_file_size, &minfo)) {
                rc = rin_media_container_index_packets_from(
                    mutated, frag_file_size, &minfo, sizeof minfo, 0,
                    &table, sizeof table, &total);
                CHECK(rc == RIN_MEDIA_DEMUX_OK ||
                      rc == RIN_MEDIA_DEMUX_UNSUPPORTED ||
                      rc == RIN_MEDIA_DEMUX_INVALID);
            }
        }
    }
}

/* Collect a file's full packet sequence by paging the windowed
 * index (works past the 256-packet table bound). */
static uint32_t collect_all_packets(const uint8_t* data, size_t size,
                                    const RinMediaDemuxInfoV1* info,
                                    RinMediaDemuxPacketV1* out,
                                    uint32_t capacity)
{
    static RinMediaDemuxPacketTableV1 window;
    uint32_t first = 0, total = 0, seen = 0;
    for (;;) {
        int rc = rin_media_container_index_packets_from(
            data, size, info, sizeof *info, first, &window,
            sizeof window, &total);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        if (window.packet_count == 0u) break;
        CHECK(seen + window.packet_count <= capacity);
        if (seen + window.packet_count > capacity) break;
        memcpy(out + seen, window.packets,
               window.packet_count * sizeof(RinMediaDemuxPacketV1));
        seen += window.packet_count;
        first += window.packet_count;
        if (first >= total) break;
    }
    CHECK(seen == total);
    return seen;
}

static const RinMediaDemuxPacketV1* nth_of_track(
    const RinMediaDemuxPacketV1* packets, uint32_t count,
    uint32_t track_id, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < count; ++i) {
        if (packets[i].track_id == track_id) {
            if (n == 0u) return &packets[i];
            --n;
        }
    }
    return NULL;
}

static uint32_t count_of_track(const RinMediaDemuxPacketV1* packets,
                               uint32_t count, uint32_t track_id)
{
    uint32_t i, n = 0;
    for (i = 0; i < count; ++i)
        if (packets[i].track_id == track_id) ++n;
    return n;
}

/* One FFmpeg-produced fragmented file and the regular MP4 of the
 * same content. Payloads and keyframe flags must agree packet for
 * packet on every track, and video timing must agree exactly.
 * Audio timing is compared within FFmpeg's own container timing
 * model: its fragmented muxer cannot express the source's
 * negative-start edit the way the regular muxer does, so for
 * FFmpeg-encoded sources it folds the start offset into the first
 * audio sample's duration (measured: first duration 1470 instead
 * of 1024, every later timestamp shifted by the same +446). The
 * check therefore allows exactly one constant shift, established
 * by the second packet, applied from the first packet's duration
 * onward; for sources where FFmpeg does not do this (the remux of
 * this library's own file) the shift is 0 and the comparison is
 * exact. Track durations follow the same rule. */
static void phase_demux_ffmpeg_pair(const char* frag_path,
                                    const char* ref_path)
{
    static uint8_t ff_data[4 << 20];
    static uint8_t ref_data[4 << 20];
    static RinMediaDemuxPacketV1 ff_packets[8192];
    static RinMediaDemuxPacketV1 ref_packets[8192];
    static uint8_t bufa[1 << 20], bufb[1 << 20];
    RinMediaDemuxInfoV1 ff_info, ref_info;
    FILE* f;
    size_t ff_size, ref_size;
    uint32_t ff_count, ref_count;
    uint32_t track_id;

    f = fopen(frag_path, "rb");
    CHECK(f != NULL);
    if (f == NULL) return;
    ff_size = fread(ff_data, 1, sizeof ff_data, f);
    fclose(f);
    f = fopen(ref_path, "rb");
    CHECK(f != NULL);
    if (f == NULL) return;
    ref_size = fread(ref_data, 1, sizeof ref_data, f);
    fclose(f);

    CHECK(inspect_ok(ff_data, ff_size, &ff_info));
    CHECK(inspect_ok(ref_data, ref_size, &ref_info));
    CHECK(ff_info.track_count == ref_info.track_count);
    ff_count = collect_all_packets(ff_data, ff_size, &ff_info,
                                   ff_packets, 8192u);
    ref_count = collect_all_packets(ref_data, ref_size, &ref_info,
                                    ref_packets, 8192u);
    CHECK(ff_count == ref_count);
    if (ff_count > RIN_MEDIA_DEMUX_MAX_PACKETS) {
        /* The plain bounded call keeps its contract on a long
         * fragmented stream: it refuses rather than truncating. */
        static RinMediaDemuxPacketTableV1 plain;
        int rc = rin_media_container_index_packets(
            ff_data, ff_size, &ff_info, sizeof ff_info, &plain,
            sizeof plain);
        CHECK(rc == RIN_MEDIA_DEMUX_UNSUPPORTED);
    }

    for (track_id = 1; track_id <= 2; ++track_id) {
        const RinMediaDemuxTrackV1* ft = find_track(&ff_info, track_id);
        const RinMediaDemuxTrackV1* rt = find_track(&ref_info, track_id);
        uint32_t n = count_of_track(ff_packets, ff_count, track_id);
        uint32_t i;
        int64_t shift = 0;
        if (ft != NULL && rt != NULL &&
            (n != count_of_track(ref_packets, ref_count, track_id) ||
             ft->duration_ticks != rt->duration_ticks)) {
            printf("pair track %u (%s): packets %u vs %u, duration "
                   "%llu vs %llu\n",
                   track_id, frag_path, n,
                   count_of_track(ref_packets, ref_count, track_id),
                   (unsigned long long)ft->duration_ticks,
                   (unsigned long long)rt->duration_ticks);
        }
        CHECK(n == count_of_track(ref_packets, ref_count, track_id));
        if (ft == NULL || rt == NULL || n == 0u) continue;
        if (ft->kind == RIN_MEDIA_DEMUX_TRACK_AUDIO && n >= 2u) {
            const RinMediaDemuxPacketV1* f1 =
                nth_of_track(ff_packets, ff_count, track_id, 1u);
            const RinMediaDemuxPacketV1* r1 =
                nth_of_track(ref_packets, ref_count, track_id, 1u);
            CHECK(f1 != NULL && r1 != NULL);
            if (f1 != NULL && r1 != NULL)
                shift = (int64_t)f1->timestamp_ticks -
                        (int64_t)r1->timestamp_ticks;
        }
        for (i = 0; i < n; ++i) {
            const RinMediaDemuxPacketV1* pa =
                nth_of_track(ff_packets, ff_count, track_id, i);
            const RinMediaDemuxPacketV1* pb =
                nth_of_track(ref_packets, ref_count, track_id, i);
            size_t ca = 0, cb = 0;
            int rc;
            CHECK(pa != NULL && pb != NULL);
            if (pa == NULL || pb == NULL) break;
            CHECK(pa->flags == pb->flags);
            CHECK(pa->byte_size == pb->byte_size);
            if (ft->kind == RIN_MEDIA_DEMUX_TRACK_AUDIO) {
                if (i == 0u) {
                    CHECK(pa->timestamp_ticks == pb->timestamp_ticks);
                    CHECK((int64_t)pa->duration_ticks ==
                          (int64_t)pb->duration_ticks + shift);
                } else {
                    CHECK((int64_t)pa->timestamp_ticks ==
                          (int64_t)pb->timestamp_ticks + shift);
                    CHECK(pa->duration_ticks == pb->duration_ticks);
                }
            } else {
                CHECK(pa->timestamp_ticks == pb->timestamp_ticks);
                CHECK(pa->duration_ticks == pb->duration_ticks);
            }
            rc = rin_media_container_copy_packet(
                ff_data, ff_size, pa, sizeof *pa, bufa, sizeof bufa,
                &ca);
            CHECK(rc == RIN_MEDIA_DEMUX_OK && ca == pa->byte_size);
            rc = rin_media_container_copy_packet(
                ref_data, ref_size, pb, sizeof *pb, bufb,
                sizeof bufb, &cb);
            CHECK(rc == RIN_MEDIA_DEMUX_OK && cb == pb->byte_size);
            CHECK(ca == cb && memcmp(bufa, bufb, ca) == 0);
        }
        if (ft->kind == RIN_MEDIA_DEMUX_TRACK_AUDIO) {
            CHECK((int64_t)ft->duration_ticks ==
                  (int64_t)rt->duration_ticks + shift);
        } else {
            CHECK(ft->duration_ticks == rt->duration_ticks);
        }
    }
}

/* The long FFmpeg fragmented file (argv[6]: 5 s of 60 fps libx264
 * + AAC, 517 packets — past the bounded table). Its regular-MP4
 * sibling cannot serve as a packet reference through this API
 * (the sample-table path is whole-file bounded by design), so the
 * expectations are the externally measured facts about the file
 * (ffprobe 8.1.2: 300 video + 217 audio packets; video track
 * 76800 ticks at 15360; audio media 221970 ticks at 44100,
 * including the extra trailing packet FFmpeg's fragmented muxer
 * emits for the encoder flush). The phase proves the windowed
 * walk pages the whole stream with no repeats and that the plain
 * bounded call refuses it. */
static void phase_demux_long(const char* frag_path)
{
    static uint8_t data[4 << 20];
    static RinMediaDemuxPacketV1 packets[8192];
    RinMediaDemuxInfoV1 info;
    FILE* f;
    size_t size;
    uint32_t count, i;

    f = fopen(frag_path, "rb");
    CHECK(f != NULL);
    if (f == NULL) return;
    size = fread(data, 1, sizeof data, f);
    fclose(f);

    CHECK(inspect_ok(data, size, &info));
    {
        const RinMediaDemuxTrackV1* vt = find_track(&info, 1u);
        const RinMediaDemuxTrackV1* at = find_track(&info, 2u);
        CHECK(vt != NULL && vt->duration_ticks == 76800u);
        CHECK(at != NULL && at->duration_ticks == 221970u);
    }
    count = collect_all_packets(data, size, &info, packets, 8192u);
    CHECK(count == 517u);
    CHECK(count_of_track(packets, count, 1u) == 300u);
    CHECK(count_of_track(packets, count, 2u) == 217u);
    /* No repeats across window boundaries: byte offsets strictly
     * increase over the joined sequence. */
    for (i = 1; i < count; ++i)
        CHECK(packets[i].byte_offset > packets[i - 1].byte_offset);
    {
        static RinMediaDemuxPacketTableV1 plain;
        int rc = rin_media_container_index_packets(
            data, size, &info, sizeof info, &plain, sizeof plain);
        CHECK(rc == RIN_MEDIA_DEMUX_UNSUPPORTED);
    }
}

int main(int argc, char** argv)
{
    encode_content();
    phase_mux_av();
    phase_rules();
    phase_pcm();
    phase_demux_roundtrip();
    phase_demux_windows();
    phase_demux_truncation();
    phase_demux_mutation();
    /* Optional FFmpeg cross-checks: argv[2]/argv[3] and
     * argv[4]/argv[5] are (fragmented, regular) pairs of the same
     * content produced by the FFmpeg CLI. Skipped under ctest,
     * which passes only argv[1]. */
    if (argc > 3) phase_demux_ffmpeg_pair(argv[2], argv[3]);
    if (argc > 5) phase_demux_ffmpeg_pair(argv[4], argv[5]);
    if (argc > 6) phase_demux_long(argv[6]);
    if (argc > 1 && frag_file_size != 0u) {
        FILE* f = fopen(argv[1], "wb");
        if (f != NULL) {
            fwrite(frag_file, 1, frag_file_size, f);
            fclose(f);
        }
    }
    printf("test_mp4_frag: checks=%d failures=%d frag_bytes=%zu "
           "reg_bytes=%zu\n",
           checks, failures, frag_file_size, reg_file_size);
    return failures == 0 ? 0 : 1;
}
