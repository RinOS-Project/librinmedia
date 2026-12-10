/* SPDX-License-Identifier: MIT */
/* Slice-35 checks for MP4 composition time (CTS) in the muxer and
 * demuxer: per-sample composition offsets through ctts version 0
 * (regular mode) and trun offset fields (fragmented mode), the
 * video edit list that removes the caller's reorder shift, the
 * typed refusals of the timing contract, byte-identity of the
 * zero-offset path, AAC priming alongside video offsets, hand-built
 * ctts version 1 (signed) and its malformed neighbours, and offset
 * storage past the 256-sample scratch capacity.
 *
 * Samples are structural (hand-made access units, as in
 * test_mp4_long.c: the muxer treats parameter sets as opaque and a
 * trailing marker byte identifies each sample after demux), so this
 * suite depends on no encoder's B-picture support. Bitstream-level
 * conformance — a reference encoder's B stream muxed here and
 * decoded by a reference tool, and a reference muxer's B file
 * demuxed here — is run separately as external evidence. The files
 * this test writes (argv[1] regular, argv[2] fragmented) carry the
 * synthetic pattern for box-level inspection. */
#include "rinmedia_demux.h"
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

#define TIMESCALE 90000u
#define D 3000u /* one frame: 30 fps at 90 kHz */

/* Hand-made access unit (SPS + PPS + one slice NAL), as in
 * test_mp4_long.c, plus room for a marker byte. */
static const uint8_t tiny_au[] = {
    0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1e, 0xda, 0x02, 0x80, 0xb7,
    0xfe, 0x5c, 0x85, 0x00, 0x00, 0x03, 0x00, 0x01, 0x00, 0x00,
    0x03, 0x00, 0x32, 0x8f, 0x16, 0x27, 0xe0, 0x00, 0x00, 0x00,
    0x01, 0x68, 0xce, 0x38, 0x80, 0x00, 0x00, 0x00, 0x01, 0x65,
    0x88, 0x84};

static RinMediaMp4MuxConfigV1 mux_config(void)
{
    RinMediaMp4MuxConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
    cfg.width = 64u;
    cfg.height = 64u;
    cfg.time_scale = TIMESCALE;
    return cfg;
}

/* Add one synthetic sample carrying `marker` (nonzero: a trailing
 * zero byte would be trimmed as Annex B padding) as its last slice
 * byte, appending the converted sample to blob. */
static int add_sample(RinMediaMp4MuxV1* mux, uint8_t marker,
                      uint32_t duration, int32_t offset, int use_cts,
                      uint32_t flags, uint8_t* blob, size_t* blob_size)
{
    uint8_t au[sizeof tiny_au + 1u];
    uint8_t sample[256];
    size_t sample_size = 0;
    int rc;
    memcpy(au, tiny_au, sizeof tiny_au);
    au[sizeof tiny_au] = marker;
    rc = use_cts
             ? rin_media_mp4_mux_add_access_unit_cts(
                   mux, au, sizeof au, duration, offset, flags, sample,
                   sizeof sample, &sample_size)
             : rin_media_mp4_mux_add_access_unit(
                   mux, au, sizeof au, duration, flags, sample,
                   sizeof sample, &sample_size);
    if (rc != RIN_MEDIA_MP4_MUX_OK) return rc;
    memcpy(blob + *blob_size, sample, sample_size);
    *blob_size += sample_size;
    return rc;
}

static uint32_t be32(const uint8_t* p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

/* Offset of the size field of the n-th box with this fourcc, or
 * (size_t)-1. A plain scan is exact here: the synthetic payloads
 * and tables in this suite never contain a box fourcc. */
static size_t find_box(const uint8_t* data, size_t size, const char* fourcc,
                       int nth)
{
    size_t i;
    int seen = 0;
    for (i = 4u; i + 4u <= size; ++i) {
        if (memcmp(data + i, fourcc, 4u) == 0) {
            if (seen == nth) return i - 4u;
            ++seen;
        }
    }
    return (size_t)-1;
}

static int inspect_index(const uint8_t* file, size_t size,
                         RinMediaDemuxInfoV1* info,
                         RinMediaDemuxPacketTableV1* table)
{
    memset(info, 0, sizeof *info);
    memset(table, 0, sizeof *table);
    if (rin_media_container_inspect(file, size, info, sizeof *info) !=
        RIN_MEDIA_DEMUX_OK)
        return 0;
    return rin_media_container_index_packets(file, size, info, sizeof *info,
                                             table, sizeof *table) ==
           RIN_MEDIA_DEMUX_OK;
}

static void write_file(const char* path, const uint8_t* data, size_t size)
{
    FILE* f = fopen(path, "wb");
    CHECK(f != NULL);
    if (!f) return;
    CHECK(fwrite(data, 1u, size, f) == size);
    fclose(f);
}

/* Fragmented-mode sink: append to a caller buffer. */
typedef struct Sink {
    uint8_t* data;
    size_t size;
    size_t capacity;
    int syncs;
} Sink;

static int sink_write(void* context, const uint8_t* data, size_t size)
{
    Sink* sink = (Sink*)context;
    if (size > sink->capacity - sink->size) return -1;
    memcpy(sink->data + sink->size, data, size);
    sink->size += size;
    return RIN_MEDIA_MP4_MUX_OK;
}

static int sink_sync(void* context)
{
    ((Sink*)context)->syncs += 1;
    return RIN_MEDIA_MP4_MUX_OK;
}

int main(int argc, char** argv)
{
    const char* out_path = argc > 1 ? argv[1] : "test_mp4_cts.mp4";
    const char* frag_path = argc > 2 ? argv[2] : "test_mp4_cts_frag.mp4";
    RinMediaMp4MuxConfigV1 cfg = mux_config();
    static uint8_t scratch[1 << 16];
    static uint8_t blob[1 << 16];
    static uint8_t blob2[1 << 16];
    static uint8_t file[1 << 17];
    static uint8_t file2[1 << 17];
    int rc;
    uint32_t i;

    /* --- A: the worked example of the header contract ----------
     * Presentation I0 B1 B2 B3 P4 B5 B6 B7 P8 B9 B10 B11 P12 fed
     * in decode order, constant duration D, shift S = D, so
     * offset = (presentation + 1 - decode) * D. */
    {
        static const int pres[13] = {0, 4, 1, 2, 3, 8, 5,
                                     6, 7, 12, 9, 10, 11};
        static const uint32_t runs[7][2] = {
            {1u, D}, {1u, 4u * D}, {3u, 0u}, {1u, 4u * D},
            {3u, 0u}, {1u, 4u * D}, {3u, 0u}};
        RinMediaMp4MuxV1 mux;
        RinMediaDemuxInfoV1 info;
        RinMediaDemuxPacketTableV1 table;
        size_t blob_size = 0, written = 0, box;
        rc = rin_media_mp4_mux_init(&mux, &cfg, scratch, sizeof scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0u; i < 13u; ++i) {
            const int32_t offset =
                (int32_t)(pres[i] + 1 - (int)i) * (int32_t)D;
            CHECK(offset >= 0);
            rc = add_sample(&mux, (uint8_t)(pres[i] + 1), D, offset, 1,
                            i == 0u ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                    : 0u,
                            blob, &blob_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        }
        CHECK(mux.video_initial_offset_ticks == D);
        CHECK(mux.video_presentation_end_ticks == 14u * (uint64_t)D);
        {
            const size_t expect = rin_media_mp4_mux_file_size(&mux);
            rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file,
                                          sizeof file, &written);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            CHECK(written == expect && written > 0u);
        }
        write_file(out_path, file, written);

        /* ctts: version 0, exactly the run-length table above. */
        box = find_box(file, written, "ctts", 0);
        CHECK(box != (size_t)-1);
        if (box != (size_t)-1) {
            CHECK(be32(file + box) == 16u + 7u * 8u);
            CHECK(file[box + 8u] == 0u); /* version 0 */
            CHECK(be32(file + box + 12u) == 7u);
            for (i = 0u; i < 7u; ++i) {
                CHECK(be32(file + box + 16u + i * 8u) == runs[i][0]);
                CHECK(be32(file + box + 20u + i * 8u) == runs[i][1]);
            }
        }
        /* Video edit list: one version-0 entry, segment = the
         * presented duration (13 frames), media_time = S. */
        box = find_box(file, written, "elst", 0);
        CHECK(box != (size_t)-1);
        if (box != (size_t)-1) {
            CHECK(file[box + 8u] == 0u);
            CHECK(be32(file + box + 12u) == 1u);
            CHECK(be32(file + box + 16u) == 13u * D);
            CHECK(be32(file + box + 20u) == D);
        }
        /* tkhd/mvhd carry the presented duration, mdhd the decode
         * total (the same 13 frames here, but by different rules:
         * the composition span ends a frame past the decode end). */
        box = find_box(file, written, "tkhd", 0);
        CHECK(box != (size_t)-1 && be32(file + box + 28u) == 13u * D);
        box = find_box(file, written, "mvhd", 0);
        CHECK(box != (size_t)-1 && be32(file + box + 24u) == 13u * D);
        box = find_box(file, written, "mdhd", 0);
        CHECK(box != (size_t)-1 && be32(file + box + 24u) == 13u * D);

        CHECK(inspect_index(file, written, &info, &table));
        CHECK(info.track_count == 1u);
        CHECK(info.tracks[0].initial_offset_ticks == D);
        CHECK(info.tracks[0].duration_ticks == 13u * (uint64_t)D);
        CHECK(table.packet_count == 13u);
        if (table.packet_count == 13u) {
            int order[13];
            int a, b;
            for (i = 0u; i < 13u; ++i) {
                const RinMediaDemuxPacketV1* p = &table.packets[i];
                const int64_t offset =
                    (int64_t)(pres[i] + 1 - (int)i) * (int64_t)D;
                /* Byte order is decode order; DTS, offset and CTS
                 * are exact per sample. */
                CHECK(p->timestamp_ticks == (uint64_t)i * D);
                CHECK(p->composition_offset_ticks == offset);
                CHECK((int64_t)p->timestamp_ticks +
                          p->composition_offset_ticks ==
                      (int64_t)(pres[i] + 1) * (int64_t)D);
                CHECK(p->duration_ticks == D);
                CHECK(p->flags ==
                      (i == 0u ? RIN_MEDIA_DEMUX_PACKET_KEYFRAME : 0u));
                CHECK(file[p->byte_offset + p->byte_size - 1u] ==
                      (uint8_t)(pres[i] + 1));
                order[i] = (int)i;
            }
            /* Presentation order is recoverable from CTS alone, and
             * CTS minus the edit origin is the caller's PTS. */
            for (a = 1; a < 13; ++a)
                for (b = a; b > 0; --b) {
                    const RinMediaDemuxPacketV1* x =
                        &table.packets[order[b - 1]];
                    const RinMediaDemuxPacketV1* y =
                        &table.packets[order[b]];
                    if ((int64_t)x->timestamp_ticks +
                            x->composition_offset_ticks <=
                        (int64_t)y->timestamp_ticks +
                            y->composition_offset_ticks)
                        break;
                    order[b - 1] ^= order[b];
                    order[b] ^= order[b - 1];
                    order[b - 1] ^= order[b];
                }
            for (i = 0u; i < 13u; ++i) {
                const RinMediaDemuxPacketV1* p =
                    &table.packets[order[i]];
                CHECK(file[p->byte_offset + p->byte_size - 1u] ==
                      (uint8_t)(i + 1u));
                CHECK((int64_t)p->timestamp_ticks +
                              p->composition_offset_ticks -
                              (int64_t)info.tracks[0].initial_offset_ticks ==
                          (int64_t)i * (int64_t)D);
            }
        }
        rin_media_mp4_mux_dispose(&mux);
    }

    /* --- B: zero offsets are the pre-slice-35 file, byte for byte
     * The plain entry point and the _cts entry point with zero
     * offsets produce identical bytes: no ctts, no video edit
     * list, demux offsets all zero. (Identity against the actual
     * pre-slice muxer build is external evidence.) */
    {
        size_t sizes[2] = {0u, 0u};
        int form;
        for (form = 0; form < 2; ++form) {
            RinMediaMp4MuxV1 mux;
            size_t blob_size = 0;
            uint8_t* out = form ? file2 : file;
            uint8_t* samples = form ? blob2 : blob;
            rc = rin_media_mp4_mux_init(&mux, &cfg, scratch,
                                        sizeof scratch);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            for (i = 0u; i < 9u; ++i) {
                rc = add_sample(&mux, (uint8_t)(i + 1u), D + (i % 3u), 0,
                                form,
                                (i % 4u) == 0u
                                    ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                    : 0u,
                                samples, &blob_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            }
            rc = rin_media_mp4_mux_finish(&mux, samples, blob_size, out,
                                          1u << 17, &sizes[form]);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            rin_media_mp4_mux_dispose(&mux);
        }
        CHECK(sizes[0] == sizes[1] && sizes[0] > 0u);
        CHECK(memcmp(file, file2, sizes[0]) == 0);
        CHECK(find_box(file, sizes[0], "ctts", 0) == (size_t)-1);
        CHECK(find_box(file, sizes[0], "elst", 0) == (size_t)-1);
        {
            RinMediaDemuxInfoV1 info;
            RinMediaDemuxPacketTableV1 table;
            uint64_t dts = 0u;
            CHECK(inspect_index(file, sizes[0], &info, &table));
            CHECK(info.tracks[0].initial_offset_ticks == 0u);
            CHECK(table.packet_count == 9u);
            for (i = 0u; i < table.packet_count && i < 9u; ++i) {
                CHECK(table.packets[i].timestamp_ticks == dts);
                CHECK(table.packets[i].composition_offset_ticks == 0);
                dts += table.packets[i].duration_ticks;
            }
        }
    }

    /* --- C: the typed refusals, muxer unchanged, retry works --- */
    {
        RinMediaMp4MuxV1 mux;
        size_t blob_size = 0, written = 0;
        rc = rin_media_mp4_mux_init(&mux, &cfg, scratch, sizeof scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        /* A negative first offset: refused, nothing recorded, the
         * timing origin not started. */
        rc = add_sample(&mux, 1u, D, -1, 1,
                        RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, blob, &blob_size);
        CHECK(rc == RIN_MEDIA_MP4_MUX_UNSUPPORTED);
        CHECK(mux.sample_count == 0u && !mux.video_timing_started &&
              blob_size == 0u);
        /* First sample at S = 2D (a larger-than-minimum shift is
         * legal), then the naive B offset of zero would present
         * before the origin: refused typed. */
        rc = add_sample(&mux, 1u, D, 2 * (int32_t)D, 1,
                        RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME, blob, &blob_size);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        rc = add_sample(&mux, 2u, D, 0, 1, 0u, blob, &blob_size);
        CHECK(rc == RIN_MEDIA_MP4_MUX_UNSUPPORTED);
        CHECK(mux.sample_count == 1u);
        /* A negative offset mid-stream likewise. */
        rc = add_sample(&mux, 2u, D, -(int32_t)D, 1, 0u, blob, &blob_size);
        CHECK(rc == RIN_MEDIA_MP4_MUX_UNSUPPORTED);
        CHECK(mux.sample_count == 1u);
        /* OUTPUT_TOO_SMALL does not commit timing either: the same
         * sample retried with room lands exactly once. */
        {
            uint8_t au[sizeof tiny_au + 1u];
            uint8_t tiny[4];
            size_t need = 0;
            memcpy(au, tiny_au, sizeof tiny_au);
            au[sizeof tiny_au] = 2u;
            rc = rin_media_mp4_mux_add_access_unit_cts(
                &mux, au, sizeof au, D, 5 * (int32_t)D, 0u, tiny,
                sizeof tiny, &need);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL && need > 4u);
            CHECK(mux.sample_count == 1u);
        }
        rc = add_sample(&mux, 5u, D, 5 * (int32_t)D, 1, 0u, blob,
                        &blob_size);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0u; i < 3u; ++i) {
            rc = add_sample(&mux, (uint8_t)(i + 2u), D, (int32_t)D, 1, 0u,
                            blob, &blob_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        }
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file,
                                      sizeof file, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        {
            RinMediaDemuxInfoV1 info;
            RinMediaDemuxPacketTableV1 table;
            static const int64_t expect[5] = {2 * D, 5 * D, D, D, D};
            CHECK(inspect_index(file, written, &info, &table));
            CHECK(info.tracks[0].initial_offset_ticks == 2u * D);
            CHECK(table.packet_count == 5u);
            for (i = 0u; i < table.packet_count && i < 5u; ++i) {
                CHECK(table.packets[i].timestamp_ticks == (uint64_t)i * D);
                CHECK(table.packets[i].composition_offset_ticks ==
                      expect[i]);
            }
        }
        rin_media_mp4_mux_dispose(&mux);
    }

    /* --- D: variable durations and ctts runs --------------------
     * Repeated offsets collapse into runs even when the durations
     * under them vary; DTS is the duration cumulative. */
    {
        static const uint32_t durations[8] = {3000u, 3000u, 1000u, 3000u,
                                              1000u, 1000u, 4000u, 1000u};
        static const int32_t offsets[8] = {5000, 5000, 0, 0,
                                           0,    7000, 7000, 250};
        static const uint32_t runs[4][2] = {{2u, 5000u}, {3u, 0u},
                                            {2u, 7000u}, {1u, 250u}};
        RinMediaMp4MuxV1 mux;
        RinMediaDemuxInfoV1 info;
        RinMediaDemuxPacketTableV1 table;
        size_t blob_size = 0, written = 0, box;
        uint64_t dts = 0u;
        rc = rin_media_mp4_mux_init(&mux, &cfg, scratch, sizeof scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0u; i < 8u; ++i) {
            rc = add_sample(&mux, (uint8_t)(i + 1u), durations[i],
                            offsets[i], 1,
                            i == 0u ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                    : 0u,
                            blob, &blob_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        }
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file,
                                      sizeof file, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        box = find_box(file, written, "ctts", 0);
        CHECK(box != (size_t)-1);
        if (box != (size_t)-1) {
            CHECK(be32(file + box + 12u) == 4u);
            for (i = 0u; i < 4u; ++i) {
                CHECK(be32(file + box + 16u + i * 8u) == runs[i][0]);
                CHECK(be32(file + box + 20u + i * 8u) == runs[i][1]);
            }
        }
        CHECK(inspect_index(file, written, &info, &table));
        CHECK(info.tracks[0].initial_offset_ticks == 5000u);
        CHECK(table.packet_count == 8u);
        for (i = 0u; i < table.packet_count && i < 8u; ++i) {
            CHECK(table.packets[i].timestamp_ticks == dts);
            CHECK(table.packets[i].duration_ticks == durations[i]);
            CHECK(table.packets[i].composition_offset_ticks == offsets[i]);
            dts += durations[i];
        }
        rin_media_mp4_mux_dispose(&mux);
    }

    /* --- E: video offsets beside AAC priming --------------------
     * Two independent edit lists: the video reorder shift and the
     * AAC encoder delay. Audio timestamps, durations and (absent)
     * offsets are exactly the pre-slice-35 behaviour. The AAC
     * payloads are structural; the ASC is AAC-LC 48 kHz stereo. */
    {
        static const int pres[5] = {0, 4, 1, 2, 3};
        RinMediaMp4MuxV1 mux;
        RinMediaMp4MuxAacConfigV1 aac;
        RinMediaDemuxInfoV1 info;
        RinMediaDemuxPacketTableV1 table;
        size_t blob_size = 0, ablob_size = 0, written = 0;
        memset(&aac, 0, sizeof aac);
        aac.struct_size = sizeof aac;
        aac.abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
        aac.sample_rate = 48000u;
        aac.channels = 2u;
        aac.avg_bitrate = 128000u;
        aac.asc_size = 2u;
        aac.asc[0] = 0x11u;
        aac.asc[1] = 0x90u;
        aac.priming_samples = 1024u;
        rc = rin_media_mp4_mux_init_aac(&mux, &cfg, &aac, scratch,
                                        sizeof scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0u; i < 5u; ++i) {
            rc = add_sample(&mux, (uint8_t)(pres[i] + 1), D,
                            (int32_t)(pres[i] + 1 - (int)i) * (int32_t)D, 1,
                            i == 0u ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                    : 0u,
                            blob, &blob_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        }
        for (i = 0u; i < 8u; ++i) {
            uint8_t frame[40];
            uint8_t sample[64];
            size_t sample_size = 0;
            memset(frame, (int)(0x40u + i), sizeof frame);
            rc = rin_media_mp4_mux_add_aac_sample(&mux, frame, sizeof frame,
                                                  1024u, sample,
                                                  sizeof sample,
                                                  &sample_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
            memcpy(blob2 + ablob_size, sample, sample_size);
            ablob_size += sample_size;
        }
        rc = rin_media_mp4_mux_finish_av(&mux, blob, blob_size, blob2,
                                         ablob_size, file, sizeof file,
                                         &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        CHECK(find_box(file, written, "ctts", 0) != (size_t)-1);
        CHECK(find_box(file, written, "ctts", 1) == (size_t)-1);
        CHECK(find_box(file, written, "elst", 1) != (size_t)-1);
        CHECK(inspect_index(file, written, &info, &table));
        CHECK(info.track_count == 2u);
        CHECK(info.tracks[0].initial_offset_ticks == D);
        CHECK(info.tracks[1].initial_offset_ticks == 1024u);
        CHECK(table.packet_count == 13u);
        if (table.packet_count == 13u) {
            /* One chunk per track, video first: decode order, then
             * the audio frames. */
            for (i = 0u; i < 5u; ++i) {
                CHECK(table.packets[i].track_id == 1u);
                CHECK(table.packets[i].timestamp_ticks == (uint64_t)i * D);
                CHECK(table.packets[i].composition_offset_ticks ==
                      (int64_t)(pres[i] + 1 - (int)i) * (int64_t)D);
            }
            for (i = 0u; i < 8u; ++i) {
                const RinMediaDemuxPacketV1* p = &table.packets[5u + i];
                CHECK(p->track_id == 2u);
                CHECK(p->timestamp_ticks == (uint64_t)i * 1024u);
                CHECK(p->duration_ticks == 1024u);
                CHECK(p->composition_offset_ticks == 0);
            }
        }
        rin_media_mp4_mux_dispose(&mux);
    }

    /* --- F: hand-built ctts version 1 and malformed neighbours --
     * A muxed file whose ctts is patched to version 1 with signed
     * offsets (including negatives a version-0 writer never emits)
     * demuxes exactly; version 2, and a version-1 offset that puts
     * the composition time before zero, are refused typed. */
    {
        static const int32_t written_offsets[4] = {0, 6000, 0, 3000};
        static const int64_t signed_offsets[4] = {0, -1000, 500, -3000};
        RinMediaMp4MuxV1 mux;
        size_t blob_size = 0, written = 0, box;
        rc = rin_media_mp4_mux_init(&mux, &cfg, scratch, sizeof scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0u; i < 4u; ++i) {
            rc = add_sample(&mux, (uint8_t)(i + 1u), D, written_offsets[i],
                            1,
                            i == 0u ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                    : 0u,
                            blob, &blob_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        }
        rc = rin_media_mp4_mux_finish(&mux, blob, blob_size, file,
                                      sizeof file, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        rin_media_mp4_mux_dispose(&mux);
        box = find_box(file, written, "ctts", 0);
        CHECK(box != (size_t)-1);
        if (box != (size_t)-1) {
            RinMediaDemuxInfoV1 info;
            RinMediaDemuxPacketTableV1 table;
            CHECK(be32(file + box + 12u) == 4u); /* one run per sample */
            file[box + 8u] = 1u;                 /* version 1: signed */
            for (i = 0u; i < 4u; ++i) {
                const uint32_t raw = (uint32_t)(int32_t)signed_offsets[i];
                file[box + 20u + i * 8u] = (uint8_t)(raw >> 24);
                file[box + 21u + i * 8u] = (uint8_t)(raw >> 16);
                file[box + 22u + i * 8u] = (uint8_t)(raw >> 8);
                file[box + 23u + i * 8u] = (uint8_t)raw;
            }
            CHECK(inspect_index(file, written, &info, &table));
            CHECK(table.packet_count == 4u);
            for (i = 0u; i < table.packet_count && i < 4u; ++i) {
                CHECK(table.packets[i].timestamp_ticks == (uint64_t)i * D);
                CHECK(table.packets[i].composition_offset_ticks ==
                      signed_offsets[i]);
            }
            /* Composition time before zero: malformed. */
            file[box + 20u + 8u] = 0xffu; /* sample 1: -65536ish */
            file[box + 21u + 8u] = 0xffu;
            file[box + 22u + 8u] = 0x00u;
            file[box + 23u + 8u] = 0x00u;
            memset(&info, 0, sizeof info);
            CHECK(rin_media_container_inspect(file, written, &info,
                                              sizeof info) ==
                  RIN_MEDIA_DEMUX_OK);
            memset(&table, 0, sizeof table);
            CHECK(rin_media_container_index_packets(
                      file, written, &info, sizeof info, &table,
                      sizeof table) == RIN_MEDIA_DEMUX_UNSUPPORTED);
            /* Version 2 does not exist: refused, never guessed. */
            file[box + 8u] = 2u;
            memset(&table, 0, sizeof table);
            CHECK(rin_media_container_index_packets(
                      file, written, &info, sizeof info, &table,
                      sizeof table) == RIN_MEDIA_DEMUX_UNSUPPORTED);
        }
    }

    /* --- G: fragmented mode -------------------------------------
     * Two B fragments (each starting at a keyframe, per the
     * standing fragment rule) plus a zero-offset fragment: the
     * header carries the video edit list with the open-ended
     * segment duration, B truns declare the offset field (0xF01),
     * the zero-offset trun keeps the pre-slice-35 flags (0x701),
     * and the demuxer surfaces continuous DTS plus offsets. */
    {
        /* Decode-order presentation indices per fragment; the
         * stream shift is S = D throughout. Fragment 3 is a plain
         * keyframe + P tail at offset zero — its CTS values are
         * past the origin, so the contract allows it. */
        static const int frag_pres[3][5] = {{0, 4, 1, 2, 3},
                                            {5, 9, 6, 7, 8},
                                            {10, 11, -1, -1, -1}};
        static const uint32_t frag_counts[3] = {5u, 5u, 2u};
        RinMediaMp4MuxV1 mux;
        Sink sink;
        RinMediaDemuxInfoV1 info;
        RinMediaDemuxPacketTableV1 table;
        uint32_t decode = 0u;
        uint32_t f;
        size_t box;
        sink.data = file;
        sink.size = 0u;
        sink.capacity = sizeof file;
        sink.syncs = 0;
        rc = rin_media_mp4_mux_init_frag(&mux, &cfg, scratch,
                                         sizeof scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (f = 0u; f < 3u; ++f) {
            size_t blob_size = 0;
            for (i = 0u; i < frag_counts[f]; ++i, ++decode) {
                const int32_t offset =
                    f < 2u ? (int32_t)(frag_pres[f][i] + 1 - (int)decode) *
                                 (int32_t)D
                           : 0;
                rc = add_sample(&mux, (uint8_t)(frag_pres[f][i] + 1), D,
                                offset, 1,
                                i == 0u
                                    ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                    : 0u,
                                blob, &blob_size);
                CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                if (f == 0u && i == 0u) {
                    rc = rin_media_mp4_mux_frag_write_header(&mux,
                                                             sink_write,
                                                             &sink);
                    CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
                }
            }
            rc = rin_media_mp4_mux_frag_write_fragment(
                &mux, blob, blob_size, NULL, 0u, sink_write, &sink,
                sink_sync, &sink);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        }
        CHECK(rin_media_mp4_mux_frag_finish(&mux) == RIN_MEDIA_MP4_MUX_OK);
        CHECK(sink.syncs == 3);
        write_file(frag_path, file, sink.size);

        box = find_box(file, sink.size, "elst", 0);
        CHECK(box != (size_t)-1);
        if (box != (size_t)-1) {
            CHECK(be32(file + box + 16u) == 0xFFFFFFFFu); /* open */
            CHECK(be32(file + box + 20u) == D);
        }
        CHECK(find_box(file, sink.size, "ctts", 0) == (size_t)-1);
        for (f = 0u; f < 3u; ++f) {
            box = find_box(file, sink.size, "trun", (int)f);
            CHECK(box != (size_t)-1);
            if (box != (size_t)-1) {
                CHECK(file[box + 8u] == 0u); /* trun version 0 */
                CHECK((be32(file + box + 8u) & 0xFFFFFFu) ==
                      (f < 2u ? 0x000F01u : 0x000701u));
            }
        }
        CHECK(inspect_index(file, sink.size, &info, &table));
        CHECK(info.tracks[0].initial_offset_ticks == D);
        CHECK(info.tracks[0].duration_ticks == 12u * (uint64_t)D);
        CHECK(table.packet_count == 12u);
        if (table.packet_count == 12u) {
            uint32_t at = 0u;
            decode = 0u;
            for (f = 0u; f < 3u; ++f)
                for (i = 0u; i < frag_counts[f]; ++i, ++decode, ++at) {
                    const RinMediaDemuxPacketV1* p = &table.packets[at];
                    CHECK(p->timestamp_ticks == (uint64_t)decode * D);
                    CHECK(p->composition_offset_ticks ==
                          (f < 2u ? (int64_t)(frag_pres[f][i] + 1 -
                                              (int)decode) *
                                        (int64_t)D
                                  : 0));
                    CHECK(p->duration_ticks == D);
                    CHECK(file[p->byte_offset + p->byte_size - 1u] ==
                          (uint8_t)(frag_pres[f][i] + 1));
                }
        }
        rin_media_mp4_mux_dispose(&mux);
    }

    /* --- H: offsets past the scratch capacity -------------------
     * 600 samples cross the 256-entry scratch and two grown-block
     * doublings; every offset and DTS pages back exact. */
    {
        enum { SAMPLES = 600 };
        RinMediaMp4MuxV1 mux;
        RinMediaDemuxInfoV1 info;
        uint8_t* samples = (uint8_t*)malloc(1u << 16);
        uint8_t* out = (uint8_t*)malloc(1u << 17);
        size_t blob_size = 0, written = 0;
        uint32_t first = 0u, total = 0u, seen = 0u;
        CHECK(samples != NULL && out != NULL);
        rc = rin_media_mp4_mux_init(&mux, &cfg, scratch, sizeof scratch);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        for (i = 0u; i < (uint32_t)SAMPLES; ++i) {
            /* First offset 1000 (the origin); anchors every fourth
             * sample carry 4000, the rest sit at zero or a small
             * varying offset, so runs and singletons both grow. */
            const int32_t offset = i == 0u    ? 1000
                                   : i % 4u == 1u ? 4000
                                   : i % 4u == 3u ? (int32_t)(i % 97u)
                                                  : 0;
            rc = add_sample(&mux, (uint8_t)((i % 251u) + 1u), 1000u,
                            offset, 1,
                            (i % 100u) == 0u
                                ? RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME
                                : 0u,
                            samples, &blob_size);
            CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        }
        CHECK(mux.ext_video != NULL);
        rc = rin_media_mp4_mux_finish(&mux, samples, blob_size, out,
                                      1u << 17, &written);
        CHECK(rc == RIN_MEDIA_MP4_MUX_OK);
        memset(&info, 0, sizeof info);
        CHECK(rin_media_container_inspect(out, written, &info,
                                          sizeof info) ==
              RIN_MEDIA_DEMUX_OK);
        CHECK(info.tracks[0].initial_offset_ticks == 1000u);
        while (first < (uint32_t)SAMPLES) {
            RinMediaDemuxPacketTableV1 table;
            memset(&table, 0, sizeof table);
            rc = rin_media_container_index_packets_from(
                out, written, &info, sizeof info, first, &table,
                sizeof table, &total);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            if (rc != RIN_MEDIA_DEMUX_OK || table.packet_count == 0u)
                break;
            for (i = 0u; i < table.packet_count; ++i) {
                const uint32_t at = first + i;
                const int64_t offset = at == 0u      ? 1000
                                       : at % 4u == 1u ? 4000
                                       : at % 4u == 3u ? (int64_t)(at % 97u)
                                                       : 0;
                CHECK(table.packets[i].timestamp_ticks ==
                      (uint64_t)at * 1000u);
                CHECK(table.packets[i].composition_offset_ticks == offset);
                ++seen;
            }
            first += table.packet_count;
        }
        CHECK(total == (uint32_t)SAMPLES && seen == (uint32_t)SAMPLES);
        rin_media_mp4_mux_dispose(&mux);
        free(samples);
        free(out);
    }

    printf("test_mp4_cts: checks=%d failures=%d\n", checks, failures);
    return failures ? 1 : 0;
}
