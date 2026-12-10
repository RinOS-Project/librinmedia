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
 * Scope: one video track, samples in decode (DTS) order,
 * caller-supplied per-sample durations. Composition time (slice
 * 35): rin_media_mp4_mux_add_access_unit_cts() additionally takes
 * each sample's composition offset (CTS - DTS), so reordered
 * streams — B pictures — are carried exactly: a ctts version-0
 * table in the regular mode, per-sample trun offsets in the
 * fragmented mode, and a video edit list when the presentation
 * timeline does not start at zero. The plain add function is the
 * zero-offset form and its output is byte-identical to the
 * pre-slice-35 muxer (no ctts, no trun offset field, no video
 * edit list). The exact caller timing contract, with a worked
 * B-picture example, is documented on the _cts entry point below.
 * Fragmented MP4 output is supported through the separate
 * fragmented-mode API at the bottom of this header.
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
 * The muxer is failure-atomic, in the same style as the rest of
 * this library: the parameter sets and the first
 * RIN_MEDIA_MP4_MUX_MAX_SAMPLES (audio: MAX_AUDIO_SAMPLES) sample
 * table entries per track live in caller-owned scratch, converted
 * samples are appended by the caller to its own media blob in call
 * order, and finish() assembles ftyp + mdat + moov into a
 * caller-owned output span only after every size is known. On any
 * error the output parameters are cleared and the muxer state is
 * unchanged, so the caller may retry.
 *
 * Sample storage beyond the scratch capacity (slice 25): the
 * 256-entry scratch tables were the muxer's hard per-track limit
 * until slice 25. Entries past the scratch capacity now live in a
 * muxer-owned heap block that grows by doubling (13 bytes per
 * video sample: size + duration + composition offset + keyframe
 * flag; 8 bytes per audio
 * sample: size + duration). Growth happens only when an add call
 * actually crosses the scratch capacity, is invisible in the
 * output (files at or under the old cap are byte-identical to the
 * pre-slice-25 muxer), and failing to grow leaves the muxer
 * unchanged (RIN_MEDIA_MP4_MUX_NO_MEMORY). The grown blocks are
 * released by rin_media_mp4_mux_dispose() or by re-initialising
 * the muxer. The remaining hard ceiling is
 * RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT samples per track — four orders
 * of magnitude above the old cap, reported as
 * RIN_MEDIA_MP4_MUX_LIMIT, never a silent truncation.
 *
 * Memory honesty: the regular muxer assembles the whole file in
 * memory by design. Expected memory is the caller's payload blobs
 * (the sum of the sample bytes, once) plus the output span (the
 * whole file size, once) plus per-sample metadata (the fixed
 * 6 KiB scratch, plus 13/8 bytes per sample past 256 per track in
 * the grown blocks). Long-form or streaming recordings should use
 * the fragmented mode below, which needs neither the payload blob
 * nor the output span.
 *
 * Chunk offsets: each track's single chunk is described by 'stco'
 * while its file offset fits 32 bits and by 'co64' when it does
 * not (rin_media_mp4_mux_chunk_needs_co64() is the exact rule;
 * with the per-track payload bounds finish() enforces, the co64
 * case is reachable only in a narrow band near 4 GiB of video
 * payload, so it is covered by the decision logic and its unit
 * tests, not by a >4 GiB end-to-end file). */
#define RIN_MEDIA_MP4_MUX_MAX_SAMPLES 256u
#define RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES 256u
/* Hard per-track sample ceiling (slice 25): adds past this count
 * fail with RIN_MEDIA_MP4_MUX_LIMIT. 2^24 samples is ~6.5 days of
 * 30 fps video or ~47 hours of 1024-sample AAC frames per track. */
#define RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT 16777216u
#define RIN_MEDIA_MP4_MUX_MAX_SPS_BYTES 512u
#define RIN_MEDIA_MP4_MUX_MAX_PPS_BYTES 256u

enum {
    RIN_MEDIA_MP4_MUX_OK = 0,
    RIN_MEDIA_MP4_MUX_INVALID = -1,
    RIN_MEDIA_MP4_MUX_UNSUPPORTED = -2,
    RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL = -3,
    RIN_MEDIA_MP4_MUX_WRITE_FAILED = -4,
    RIN_MEDIA_MP4_MUX_LIMIT = -5,
    /* Appended (slice 25): growing the sample storage past the
     * scratch capacity failed; the muxer is unchanged. */
    RIN_MEDIA_MP4_MUX_NO_MEMORY = -6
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
    /* Fragmented-mode state (appended; all zero unless one of the
     * rin_media_mp4_mux_init_frag* functions created the muxer).
     * In fragmented mode the sample tables above describe only the
     * samples buffered for the NEXT fragment: a successful
     * rin_media_mp4_mux_frag_write_fragment() folds their durations
     * into the frag_*_total_ticks accumulators and resets the
     * per-fragment counters (sample_count, total_duration_ticks and
     * their audio twins) to zero. */
    uint32_t fragmented;        /* 1 in fragmented mode */
    uint32_t frag_header_written; /* ftyp + moov emitted */
    uint32_t frag_sequence;     /* mfhd sequence number of the next
                                 * fragment (the first fragment is 1) */
    uint32_t frag_count;        /* fragments written so far */
    uint64_t frag_video_total_ticks; /* durations of all written
                                 * video fragments combined; also the
                                 * tfdt base of the next video traf */
    uint64_t frag_audio_total_ticks; /* same for the audio track */
    uint32_t frag_reserved[4];
    /* Grown sample storage (appended, slice 25; all zero until an
     * add call crosses the scratch capacity of that track). Each
     * block holds, for entries past the scratch capacity: sample
     * sizes (capacity * 4 bytes), then sample durations
     * (capacity * 4 bytes), then — video only, slice 35 —
     * composition offsets (capacity * 4 bytes), then — video only —
     * keyframe flags (capacity bytes). Owned by the muxer; released
     * by rin_media_mp4_mux_dispose() or by re-initialising. */
    uint8_t* ext_video;
    uint32_t ext_video_capacity; /* entries past the scratch cap */
    uint8_t* ext_audio;
    uint32_t ext_audio_capacity; /* entries past the scratch cap */
    uint32_t reserved3[4];
    /* Composition timing state (appended, slice 35; all zero until
     * the first video sample). sample_composition_offsets points
     * into the scratch (the first RIN_MEDIA_MP4_MUX_MAX_SAMPLES
     * offsets, CTS - DTS in track ticks, nonnegative by contract;
     * later entries live in the grown video block).
     * video_initial_offset_ticks is the first video sample's CTS
     * (its DTS is 0, so it is that sample's offset): the
     * presentation origin the video edit list maps to time zero,
     * kept stream-wide so fragmented headers and later fragments
     * agree. video_presentation_end_ticks is the largest
     * CTS + duration seen, so the presented duration is the
     * composition span, not the decode total. */
    uint32_t* sample_composition_offsets; /* into scratch */
    uint32_t video_timing_started;
    uint32_t video_initial_offset_ticks;
    uint64_t video_presentation_end_ticks;
    uint32_t reserved4[2];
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
 * when the config is invalid. The scratch covers the parameter sets
 * and the first RIN_MEDIA_MP4_MUX_MAX_SAMPLES /
 * RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES sample-table entries per
 * track; entries past that grow on the heap (see the header note). */
size_t rin_media_mp4_mux_scratch_size(const RinMediaMp4MuxConfigV1* config);

/* Release the grown sample storage a muxer allocated past its
 * scratch capacity (slice 25) and mark the muxer not ready. Safe
 * on a muxer that never grew (a no-op beyond clearing `ready`) and
 * on a zeroed muxer. Callers that create many muxers should dispose
 * each one when done; re-initialising a muxer also releases the
 * previous grown storage. */
void rin_media_mp4_mux_dispose(RinMediaMp4MuxV1* mux);

/* The muxer's chunk-offset width rule: 1 when a chunk starting at
 * `chunk_offset` needs a 64-bit 'co64' entry, 0 when a 32-bit
 * 'stco' entry suffices. */
int rin_media_mp4_mux_chunk_needs_co64(uint64_t chunk_offset);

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

/* rin_media_mp4_mux_add_access_unit with composition time (slice
 * 35): the same conversion, parameter-set rules, failure atomicity
 * and OUTPUT_TOO_SMALL contract, plus the sample's composition
 * offset, CTS - DTS, in video track ticks. The plain function
 * above is exactly this call with a zero offset. Mixing the two
 * entry points on one muxer is allowed (a plain add means offset
 * zero for that sample), though a reordered stream will use this
 * one throughout.
 *
 * Why a new entry point rather than a struct: the add functions in
 * this header take scalars, durations included, and the offset is
 * one more per-sample scalar; appending it to the config or
 * inventing a per-sample struct would break the established shape
 * for no gain.
 *
 * --- The caller timing contract (exact) -------------------------
 *
 * Samples are fed in DECODE order. The muxer owns the decode
 * timeline: a sample's DTS is the sum of the durations of every
 * video sample fed before it (across fragments too — tfdt bases
 * continue it), starting at 0. The caller owns presentation: it
 * supplies composition_offset_ticks = CTS - DTS for the media
 * timeline it wants stored, under three rules.
 *
 * 1. Offsets must be NONNEGATIVE. ctts version 0 and trun
 *    version 0 carry them unsigned (the forms reference readers
 *    accept everywhere), so a negative offset fails with
 *    RIN_MEDIA_MP4_MUX_UNSUPPORTED and the muxer is unchanged —
 *    never clamped, never approximated with a signed table.
 * 2. No sample may present before the FIRST sample's CTS. That
 *    CTS is the presentation origin: when it is nonzero the video
 *    track gains an edit list (below) mapping it to time zero,
 *    and in fragmented mode that edit list is written in the
 *    header, before later samples exist. A sample presenting
 *    before the origin (an open-GOP leading picture, or a shift
 *    smaller than the reorder deficit) fails with
 *    RIN_MEDIA_MP4_MUX_UNSUPPORTED, muxer unchanged.
 * 3. Everything else is the caller's: the muxer does not require
 *    distinct, gapless or monotonic CTS values, and does not look
 *    inside the bitstream (POC is the encoder's fact, not the
 *    container's).
 *
 * Rule 1 is where the shift comes in. Fed naively — DTS by decode
 * index, CTS by presentation index, both from zero — a B picture
 * decoded after its following anchor needs a negative offset.
 * The standard resolution, and the one this contract requires, is
 * that the CALLER shifts its presentation timeline by a constant
 * S before computing offsets:
 *
 *     offset_i = (PTS_i + S) - DTS_i,
 *     S >= max over the stream of (DTS_i - PTS_i), and S >= 0,
 *
 * where PTS_i is the presentation time the caller wants (first
 * presented sample at 0). S is the reorder deficit: for a
 * constant frame duration D and a non-pyramid B stream (one
 * anchor pulled ahead of its B run, any run length) the minimum
 * is exactly D. A larger S is always correct — the edit list
 * removes it again — so a streaming caller that knows its
 * encoder's reorder depth but not the future can pick S up front;
 * that is also why the muxer does not normalise on the caller's
 * behalf: in fragmented mode the header is emitted before the
 * future deficit exists, so only the caller can know S. If S
 * turns out too small, rule 1 or 2 refuses the offending sample
 * typed, at add time, with nothing written.
 *
 * Worked example. Constant duration D = 3000 ticks (30 fps at
 * 90 kHz), B runs of three, S = D. Presentation I0 B1 B2 B3 P4
 * B5 B6 B7 P8 ... is fed in decode order I0 P4 B1 B2 B3 P8 B5
 * B6 B7 ...:
 *
 *     sample  DTS     PTS     CTS=PTS+S  offset
 *     I0      0       0       3000       3000   (keyframe)
 *     P4      3000    12000   15000      12000
 *     B1      6000    3000    6000       0
 *     B2      9000    6000    9000       0
 *     B3      12000   9000    12000      0
 *     P8      15000   24000   27000      12000
 *     B5      18000   15000   18000      0
 *     ...
 *
 * i.e. offset = (presentation_index + 1 - decode_index) * D for
 * this pattern. The anchors carry the whole reorder in their
 * offsets; the B pictures sit at offset zero. A stream tail that
 * ends on an anchor with a short final B run, or flushes trailing
 * pictures as P, needs no special case: the same formula over the
 * actual decode/presentation indices gives its offsets, and S = D
 * still covers it.
 *
 * --- What the muxer writes --------------------------------------
 *
 * Regular mode: when any video offset is nonzero, one 'ctts'
 * version-0 box (run-length entries in decode order, the stts
 * shape) in the video sample table; all-zero offsets write no
 * ctts at all. When the first sample's CTS is nonzero, the video
 * trak gains 'edts'/'elst' (version 0, one entry: media_time =
 * that CTS, segment_duration = the presented duration, rate 1.0)
 * — the same shape as the AAC priming edit, removing S so players
 * present the first sample at time zero, aligned with the audio
 * track. The tkhd and mvhd durations use the presented duration
 * (largest CTS + duration, minus the first CTS); the mdhd media
 * duration stays the decode total, as reference muxers write it.
 * There is no way to express an initial presentation DELAY (an
 * empty edit): presentation always starts at zero, exactly as
 * before this slice.
 *
 * Fragmented mode: the header carries the same video edit list
 * when the first CTS is nonzero, with segment_duration 0xFFFFFFFF
 * (the presented duration is unknown while the recording is open,
 * as with AAC priming), and each video trun whose fragment holds
 * a nonzero offset declares the per-sample composition offset
 * field (flag 0x000800, version 0 unsigned). A fragment whose
 * offsets are all zero keeps the pre-slice-35 trun byte for byte.
 * Fragment boundaries stay the caller's policy under the standing
 * rule that a video fragment starts with a keyframe: with B
 * pictures that means the caller closes a fragment only where the
 * next decode-order sample is a keyframe, so a B run and the
 * anchor it references can straddle a boundary only if the
 * caller's GOP structure already allows it.
 *
 * Audio is untouched by all of this: no audio offsets exist in
 * this muxer, and the AAC priming edit list behaves exactly as
 * documented at the top of this header, independently of the
 * video edit list. */
int rin_media_mp4_mux_add_access_unit_cts(RinMediaMp4MuxV1* mux,
                                          const uint8_t* annexb, size_t size,
                                          uint32_t duration_ticks,
                                          int32_t composition_offset_ticks,
                                          uint32_t flags, uint8_t* sample,
                                          size_t sample_capacity,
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

/* --- Fragmented MP4 (crash-resilient streaming output) -----------------
 *
 * A muxer created by one of the init_frag functions below writes a
 * fragmented MP4 (ISO 14496-12 movie fragments) incrementally
 * through caller-supplied callbacks instead of assembling the whole
 * file at finish:
 *
 *   ftyp, moov (empty sample tables + mvex/trex defaults), then a
 *   sequence of (moof, mdat) fragment pairs, one per
 *   rin_media_mp4_mux_frag_write_fragment() call.
 *
 * The point of the mode is crash resilience: at any moment, the
 * bytes emitted so far form a valid fragmented MP4 that ends at the
 * last COMPLETE fragment. A reader (including this library's own
 * demuxer) recovers exactly the samples of the complete fragments
 * from a stream cut at an arbitrary byte. The regular finish()
 * functions reject a fragmented muxer and vice versa
 * (rin_media_mp4_mux_file_size() is 0 in fragmented mode: a stream
 * has no final size).
 *
 * Sample flow is unchanged: the caller adds samples with the same
 * add_* functions (the per-fragment sample storage is the shared
 * scratch + grown storage described at the top of this header —
 * the tables describe one fragment, not the whole stream) and appends the converted
 * samples to its per-fragment blobs in call order. The header must
 * be written after the first access unit (it carries the avcC) and
 * before the first fragment.
 *
 * Fragment rules:
 * - A fragment carries the samples buffered since the last fragment
 *   (or since init) for each track that has any; a track with no
 *   buffered samples simply has no traf in the fragment.
 * - A fragment that carries video samples must START with a
 *   keyframe. The muxer's standing first-sample rule applies per
 *   fragment in this mode: rin_media_mp4_mux_add_access_unit()
 *   refuses a non-keyframe as the first video sample buffered for
 *   a fragment (RIN_MEDIA_MP4_MUX_INVALID), and
 *   rin_media_mp4_mux_frag_write_fragment() re-checks the first
 *   buffered sample and fails with RIN_MEDIA_MP4_MUX_UNSUPPORTED
 *   — writing nothing and leaving the muxer unchanged — should
 *   one ever be buffered. Boundaries are the caller's policy (it
 *   can force IDRs from its encoder); the muxer never splits a
 *   fragment silently at a later keyframe.
 * - tfdt bases are continuous: each track's traf carries the sum
 *   of that track's durations over all previously written
 *   fragments, so decode times continue across fragments and the
 *   two tracks stay aligned on their own timescales.
 * - trun entries carry explicit per-sample durations, sizes and
 *   sync flags; tfhd carries default-base-is-moof and each trun's
 *   data offset is relative to its moof, so a fragment is
 *   self-locating wherever it lands in the file.
 *
 * AAC priming: the fragmented moov carries the same edts/elst as
 * the regular mode when priming_samples > 0, with one documented
 * difference — the elst segment_duration is written as 0xFFFFFFFF
 * because the presented duration is not known when the header is
 * written (the recording is still open). Readers that honour the
 * edit's media_time — including this library's demuxer, which
 * reports it as the track's initial_offset_ticks — recover the
 * priming exactly as in the regular mode; the media itself starts
 * at tfdt 0 on both tracks. PCM needs no compensation and is
 * sample-exact as in the regular mode.
 *
 * Write/sync contract: the write callback appends bytes to the
 * caller's sink and returns RIN_MEDIA_MP4_MUX_OK (0) on success;
 * any other value aborts the call with
 * RIN_MEDIA_MP4_MUX_WRITE_FAILED. The optional sync callback is
 * invoked once at the end of each fragment write (never for the
 * header); it is the caller's durability hook (flush a stdio
 * stream, fsync a descriptor, ...). This library performs no I/O
 * and no fsync itself: the durability of a fragment is exactly
 * what the caller's callbacks provide, and nothing stronger is
 * claimed. If a write or sync call fails mid-fragment the output
 * may hold a partial fragment; the muxer state is left unchanged
 * (the call may be retried), but the honest recovery is to treat
 * the session as failed — the output remains a valid fragmented
 * MP4 up to the previous complete fragment. */

/* Append bytes to the fragmented output; 0 (RIN_MEDIA_MP4_MUX_OK)
 * on success, any other value aborts with WRITE_FAILED. */
typedef int (*RinMediaMp4MuxWriteFn)(void* context, const uint8_t* data,
                                     size_t size);
/* Durability hook invoked once per completed fragment; same
 * return contract as the write callback. May be NULL. */
typedef int (*RinMediaMp4MuxSyncFn)(void* context);

/* Fragmented counterparts of the three init functions: same
 * configs, same scratch. The muxer is in fragmented mode for its
 * whole life; the regular finish functions reject it. */
int rin_media_mp4_mux_init_frag(RinMediaMp4MuxV1* mux,
                                const RinMediaMp4MuxConfigV1* config,
                                uint8_t* scratch, size_t scratch_bytes);
int rin_media_mp4_mux_init_frag_audio(
    RinMediaMp4MuxV1* mux, const RinMediaMp4MuxConfigV1* config,
    const RinMediaMp4MuxAudioConfigV1* audio, uint8_t* scratch,
    size_t scratch_bytes);
int rin_media_mp4_mux_init_frag_aac(
    RinMediaMp4MuxV1* mux, const RinMediaMp4MuxConfigV1* config,
    const RinMediaMp4MuxAacConfigV1* aac, uint8_t* scratch,
    size_t scratch_bytes);

/* Emit ftyp + the fragmented moov (empty sample tables, mvex/trex,
 * and the AAC edit list when priming was configured) through the
 * write callback. Requires fragmented mode and at least one access
 * unit already added (the avcC needs its parameter sets); call it
 * once, before the first fragment. The sync callback is not used
 * for the header. On WRITE_FAILED the muxer is unchanged and the
 * call may be retried. */
int rin_media_mp4_mux_frag_write_header(RinMediaMp4MuxV1* mux,
                                        RinMediaMp4MuxWriteFn write_fn,
                                        void* context);

/* Emit one (moof, mdat) fragment holding every sample buffered
 * since the last fragment: video_blob / audio_blob are the
 * concatenations of the converted samples of each track in add
 * order (sizes must equal the buffered totals exactly, as in
 * finish_av; audio_blob is ignored — and must be empty — for a
 * video-only muxer). After the fragment bytes, sync_fn (when
 * non-NULL) is called once. On success the per-fragment counters
 * reset and the fragment accumulators advance; on any error the
 * muxer is unchanged. Fails with UNSUPPORTED when the first
 * buffered video sample is not a keyframe, and with INVALID when
 * nothing is buffered or the header was not written. */
int rin_media_mp4_mux_frag_write_fragment(RinMediaMp4MuxV1* mux,
                                          const uint8_t* video_blob,
                                          size_t video_blob_size,
                                          const uint8_t* audio_blob,
                                          size_t audio_blob_size,
                                          RinMediaMp4MuxWriteFn write_fn,
                                          void* write_context,
                                          RinMediaMp4MuxSyncFn sync_fn,
                                          void* sync_context);

/* End a fragmented session. Requires the header written and no
 * samples buffered (write the final fragment first); no mfra index
 * is emitted — readers walk the fragments sequentially. After a
 * successful finish the muxer rejects further calls, as in the
 * regular mode. */
int rin_media_mp4_mux_frag_finish(RinMediaMp4MuxV1* mux);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_MP4_MUX_H */
