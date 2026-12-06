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
 * Scope: one video track, samples in DTS order with PTS == DTS (the
 * paired H.264 encoder emits only IDR I pictures, so every sample is
 * a keyframe), caller-supplied per-sample durations. B pictures /
 * composition offsets and fragmented MP4 are explicit unsupported
 * boundaries, not silently approximated.
 *
 * Audio (added in the A/V slice): the muxer may additionally carry
 * ONE audio track of interleaved signed 16-bit little-endian PCM,
 * stored as a QuickTime 'sowt' sample entry (version-0 audio sample
 * entry, channel count + 16.16 sample rate). 'sowt' was chosen
 * because it is the PCM-in-MP4 form the reference tools accept and
 * decode losslessly today: ffprobe reports it as pcm_s16le with the
 * exact rate/channels, ffmpeg decodes it bit-exactly, and this
 * library's own reader reports the track (kind, 'sowt' codec, rate,
 * channels, packet index). The audio track timescale is the sample
 * rate, so one duration tick is one sample frame per channel, and
 * rin_media_mp4_mux_add_audio_sample() refuses a payload whose frame
 * count disagrees with the caller's duration instead of approximating
 * timing.
 *
 * AAC audio (added once librinmedia gained its AAC-LC encoder,
 * rinmedia_aac_encode): a muxer created by
 * rin_media_mp4_mux_init_aac() instead carries raw AAC frames in an
 * 'mp4a' sample entry with an 'esds' box whose
 * DecoderSpecificInfo is the caller's AudioSpecificConfig (the
 * two bytes rin_media_aac_encode_audio_specific_config() emits for
 * AAC-LC). One sample is one raw_data_block; duration_ticks is in
 * sample frames per channel (1024 for a full LC frame) and, unlike
 * PCM, the payload size is not tied to the duration -- AAC frames
 * are variable-size by construction. The entry's channel count and
 * the ASC must agree; the muxer stores what the caller configured
 * and does not re-derive one from the other. The mdat layout is one
 * chunk per track (video chunk first, then the audio chunk); A/V
 * sync is carried by the per-track timestamps, both starting at
 * zero.
 *
 * Priming / edit list: an AAC track's config may carry
 * priming_samples -- the encoder delay, in sample frames per
 * channel, that a decoder must skip at the start of the track (the
 * caller's fact: this library's own AAC encoder delays by exactly
 * one frame, 1024, but the muxer does not hardcode that). When
 * priming_samples > 0 the audio trak gains an 'edts'/'elst' box
 * (version 0, one entry: segment_duration = the track's presented
 * duration in the movie timescale, media_time = priming_samples in
 * the track timescale, rate 1.0), and the tkhd/mvhd durations use
 * the presented duration (media duration minus priming), so
 * players present the decoded audio aligned at sample 0 with the
 * intended duration. The mdhd media duration stays the full media
 * length, priming samples included. priming_samples must be
 * smaller than the track's total duration; finish() rejects a
 * priming that is not. PCM tracks have no priming concept in this
 * muxer and never get an edit list. This library's own reader
 * surfaces the offset as the track's initial_offset_ticks.
 *
 * The muxer is allocation-free and failure-atomic, in the same style
 * as the rest of this library: the sample table and parameter sets
 * live in caller-owned scratch, converted samples are appended by the
 * caller to its own media blob in call order, and finish() assembles
 * ftyp + mdat + moov into a caller-owned output span only after every
 * size is known. On any error the output parameters are cleared and
 * the muxer state is unchanged, so the caller may retry. */
#define RIN_MEDIA_MP4_MUX_MAX_SAMPLES 256u
#define RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES 256u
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
    /* Audio track state (appended; has_audio == 0 for a video-only
     * muxer created by rin_media_mp4_mux_init). */
    uint32_t has_audio;
    uint32_t audio_sample_rate;
    uint32_t audio_channels;
    uint32_t audio_sample_count;
    uint64_t audio_total_duration_ticks; /* in audio_sample_rate ticks */
    uint64_t audio_total_sample_bytes;
    uint32_t* audio_sample_sizes;     /* into scratch */
    uint32_t* audio_sample_durations; /* into scratch */
    uint32_t reserved1[4];
    /* AAC state (appended; all zero for PCM / video-only muxers). */
    uint32_t audio_codec; /* RIN_MEDIA_MP4_MUX_AUDIO_CODEC_* */
    uint32_t audio_avg_bitrate; /* bits/s, written into esds */
    uint32_t audio_asc_size;    /* bytes used in audio_asc */
    uint8_t audio_asc[8];       /* AudioSpecificConfig bytes */
    uint32_t audio_priming_samples; /* elst media_time, 0 = no elst */
    uint32_t reserved2[1];
} RinMediaMp4MuxV1;

enum {
    RIN_MEDIA_MP4_MUX_AUDIO_CODEC_PCM_SOWT = 0u,
    RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A = 1u
};

typedef struct RinMediaMp4MuxAudioConfigV1 {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t sample_rate; /* Hz, > 0; also the audio track timescale */
    uint32_t channels;    /* 1..8, interleaved S16LE PCM */
    uint32_t reserved0[2];
} RinMediaMp4MuxAudioConfigV1;

typedef struct RinMediaMp4MuxAacConfigV1 {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t sample_rate; /* Hz, > 0; also the audio track timescale */
    uint32_t channels;    /* 1..8; must agree with the ASC */
    uint32_t avg_bitrate; /* total bits/s for the track, > 0;
                           * written as both max and average bitrate
                           * in the esds DecoderConfigDescriptor */
    uint32_t asc_size;    /* 2..8 bytes in asc[] */
    uint8_t asc[8];       /* AudioSpecificConfig; the first 5 bits
                           * must name AAC-LC (audio object type 2),
                           * the only profile this library encodes */
    uint32_t priming_samples; /* encoder delay in sample frames per
                               * channel; 0 = no edit list. Must be
                               * < the track's total duration at
                               * finish time and <= INT32_MAX (the
                               * version-0 elst media_time is i32). */
    uint32_t reserved0[1];
} RinMediaMp4MuxAacConfigV1;

int rin_media_mp4_mux_config_valid(const RinMediaMp4MuxConfigV1* config);
int rin_media_mp4_mux_audio_config_valid(
    const RinMediaMp4MuxAudioConfigV1* config);
int rin_media_mp4_mux_aac_config_valid(
    const RinMediaMp4MuxAacConfigV1* config);

/* Bytes of caller-owned scratch the muxer needs for this config, or 0
 * when the config is invalid. The scratch covers both the video and
 * the (optional) audio sample tables. */
size_t rin_media_mp4_mux_scratch_size(const RinMediaMp4MuxConfigV1* config);

int rin_media_mp4_mux_init(RinMediaMp4MuxV1* mux,
                           const RinMediaMp4MuxConfigV1* config,
                           uint8_t* scratch, size_t scratch_bytes);

/* Like rin_media_mp4_mux_init, but the finished file also carries
 * one PCM audio track described by `audio`. */
int rin_media_mp4_mux_init_audio(RinMediaMp4MuxV1* mux,
                                 const RinMediaMp4MuxConfigV1* config,
                                 const RinMediaMp4MuxAudioConfigV1* audio,
                                 uint8_t* scratch, size_t scratch_bytes);

/* Like rin_media_mp4_mux_init, but the finished file also carries
 * one AAC ('mp4a' + esds) audio track described by `aac`. */
int rin_media_mp4_mux_init_aac(RinMediaMp4MuxV1* mux,
                               const RinMediaMp4MuxConfigV1* config,
                               const RinMediaMp4MuxAacConfigV1* aac,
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

/* Record one audio sample: `pcm` is interleaved S16LE PCM of
 * duration_ticks sample frames per channel, so size must equal
 * duration_ticks * channels * 2 exactly (a mismatch is INVALID, the
 * muxer never pads or trims timing silently). 'sowt' stores the PCM
 * bytes unchanged, so the converted sample written to *sample is a
 * byte copy; the caller appends it to its own AUDIO blob (kept
 * separate from the video blob) in call order. OUTPUT_TOO_SMALL and
 * failure atomicity behave as in rin_media_mp4_mux_add_access_unit.
 * Returns UNSUPPORTED on a muxer created without audio. */
int rin_media_mp4_mux_add_audio_sample(RinMediaMp4MuxV1* mux,
                                       const uint8_t* pcm, size_t size,
                                       uint32_t duration_ticks,
                                       uint8_t* sample,
                                       size_t sample_capacity,
                                       size_t* sample_size);

/* Record one raw AAC frame (one raw_data_block, no ADTS header) on
 * a muxer created by rin_media_mp4_mux_init_aac. duration_ticks is
 * the frame's duration in sample frames per channel (1024 for a
 * full AAC-LC frame); the payload size is independent of it.
 * The frame bytes are copied unchanged into *sample; the caller
 * appends them to its AUDIO blob in call order, as with PCM.
 * Returns UNSUPPORTED on a muxer not configured for AAC.
 * OUTPUT_TOO_SMALL and failure atomicity behave as in
 * rin_media_mp4_mux_add_access_unit. */
int rin_media_mp4_mux_add_aac_sample(RinMediaMp4MuxV1* mux,
                                     const uint8_t* frame, size_t size,
                                     uint32_t duration_ticks,
                                     uint8_t* sample,
                                     size_t sample_capacity,
                                     size_t* sample_size);

/* Exact byte size of the finished file for the samples recorded so
 * far, or 0 when the muxer is not ready / has no samples. */
size_t rin_media_mp4_mux_file_size(const RinMediaMp4MuxV1* mux);

/* Assemble ftyp + mdat + moov. samples_blob must be exactly the
 * concatenation of the converted samples in add order (its size must
 * equal the recorded total). *bytes_written is failure-atomic. Only
 * valid for a video-only muxer; use rin_media_mp4_mux_finish_av when
 * an audio track was configured. */
int rin_media_mp4_mux_finish(RinMediaMp4MuxV1* mux,
                             const uint8_t* samples_blob,
                             size_t samples_blob_size, uint8_t* output,
                             size_t output_capacity, size_t* bytes_written);

/* Assemble ftyp + mdat + moov for a muxer with an audio track.
 * video_blob / audio_blob are the concatenations of the converted
 * samples of each track in add order; both sizes must equal the
 * recorded totals exactly. A muxer configured with audio requires at
 * least one audio sample at finish. *bytes_written is
 * failure-atomic. */
int rin_media_mp4_mux_finish_av(RinMediaMp4MuxV1* mux,
                                const uint8_t* video_blob,
                                size_t video_blob_size,
                                const uint8_t* audio_blob,
                                size_t audio_blob_size, uint8_t* output,
                                size_t output_capacity,
                                size_t* bytes_written);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_MP4_MUX_H */
