/* SPDX-License-Identifier: MIT */
#ifndef RIN_MEDIA_MP4_MUX_H
#define RIN_MEDIA_MP4_MUX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIN_MEDIA_MP4_MUX_ABI_V1 1u

/* Original ISO-BMFF (MP4) writer for a single H.264 video track.
 *
 * Container choice: MP4, not Matroska. The bounded reader in
 * rinmedia_demux.c is table-driven for MP4 (stsz/stts/stsc/stco/stss
 * sample tables) and reports track codec/timescale from tkhd/mdhd/
 * hdlr/stsd, so a writer that emits exactly those tables round-trips
 * through this library's own inspect/index path with no reader changes.
 * The Matroska reader is block/lacing-oriented, which would make the
 * writer's timestamp and duration bookkeeping harder to verify against
 * the reader. MP4 sample data is AVCC (4-byte length-prefixed NAL
 * units) with the SPS/PPS carried once in the avcC record, so this
 * muxer converts the encoder's Annex B access units: parameter sets
 * are extracted into avcC and stripped from the samples.
 *
 * Scope of this slice: one video track, samples in DTS order with
 * PTS == DTS (the paired H.264 encoder emits only IDR I pictures, so
 * every sample is a keyframe), caller-supplied per-sample durations.
 * Audio tracks, B pictures / composition offsets, and fragmented MP4
 * are explicit unsupported boundaries, not silently approximated.
 *
 * The muxer is allocation-free and failure-atomic, in the same style
 * as the rest of this library: the sample table and parameter sets
 * live in caller-owned scratch, converted samples are appended by the
 * caller to its own media blob in call order, and finish() assembles
 * ftyp + mdat + moov into a caller-owned output span only after every
 * size is known. On any error the output parameters are cleared and
 * the muxer state is unchanged, so the caller may retry. */
#define RIN_MEDIA_MP4_MUX_MAX_SAMPLES 256u
#define RIN_MEDIA_MP4_MUX_MAX_SPS_BYTES 512u
#define RIN_MEDIA_MP4_MUX_MAX_PPS_BYTES 256u

enum {
    RIN_MEDIA_MP4_MUX_OK = 0,
    RIN_MEDIA_MP4_MUX_INVALID = -1,
    RIN_MEDIA_MP4_MUX_UNSUPPORTED = -2,
    RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL = -3,
    RIN_MEDIA_MP4_MUX_LIMIT = -5
};

enum {
    RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME = 1u
};

typedef struct RinMediaMp4MuxConfigV1 {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t width;      /* pixels, > 0 */
    uint32_t height;     /* pixels, > 0 */
    uint32_t time_scale; /* ticks per second, > 0 */
    uint32_t reserved0[3];
} RinMediaMp4MuxConfigV1;

typedef struct RinMediaMp4MuxV1 {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t ready;
    uint32_t finished;
    uint32_t width;
    uint32_t height;
    uint32_t time_scale;
    uint32_t sample_count;
    uint32_t keyframe_count;
    uint64_t total_duration_ticks;
    uint64_t total_sample_bytes;
    uint32_t sps_size;
    uint32_t pps_size;
    uint8_t* scratch;
    size_t scratch_bytes;
    uint32_t* sample_sizes;     /* into scratch */
    uint32_t* sample_durations; /* into scratch */
    uint8_t* sample_keyframes;  /* into scratch */
    uint8_t* sps;               /* into scratch */
    uint8_t* pps;               /* into scratch */
    uint32_t reserved0[4];
} RinMediaMp4MuxV1;

int rin_media_mp4_mux_config_valid(const RinMediaMp4MuxConfigV1* config);

/* Bytes of caller-owned scratch the muxer needs for this config, or 0
 * when the config is invalid. */
size_t rin_media_mp4_mux_scratch_size(const RinMediaMp4MuxConfigV1* config);

int rin_media_mp4_mux_init(RinMediaMp4MuxV1* mux,
                           const RinMediaMp4MuxConfigV1* config,
                           uint8_t* scratch, size_t scratch_bytes);

/* Convert one Annex B H.264 access unit to an AVCC sample (4-byte
 * length-prefixed NAL units, SPS/PPS/AUD removed) in the caller's
 * sample span and record it in the sample table. The caller appends
 * the converted sample to its media blob in call order and passes the
 * whole blob to rin_media_mp4_mux_finish(). The first access unit must
 * carry the SPS and PPS and be flagged keyframe; a later access unit
 * whose parameter sets differ from the stored ones is rejected.
 * duration_ticks must be > 0. When the sample span is too small the
 * call returns OUTPUT_TOO_SMALL, stores the needed size in
 * *sample_size, and leaves the muxer unchanged. */
int rin_media_mp4_mux_add_access_unit(RinMediaMp4MuxV1* mux,
                                      const uint8_t* annexb, size_t size,
                                      uint32_t duration_ticks, uint32_t flags,
                                      uint8_t* sample, size_t sample_capacity,
                                      size_t* sample_size);

/* Exact byte size of the finished file for the samples recorded so
 * far, or 0 when the muxer is not ready / has no samples. */
size_t rin_media_mp4_mux_file_size(const RinMediaMp4MuxV1* mux);

/* Assemble ftyp + mdat + moov. samples_blob must be exactly the
 * concatenation of the converted samples in add order (its size must
 * equal the recorded total). *bytes_written is failure-atomic. */
int rin_media_mp4_mux_finish(RinMediaMp4MuxV1* mux,
                             const uint8_t* samples_blob,
                             size_t samples_blob_size, uint8_t* output,
                             size_t output_capacity, size_t* bytes_written);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_MP4_MUX_H */
