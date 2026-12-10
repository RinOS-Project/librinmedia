/* SPDX-License-Identifier: MIT */
/* Original ISO-BMFF (MP4) muxer for one H.264 video track plus an
 * optional S16LE PCM ('sowt') audio track.
 *
 * Written from the ISO-BMFF box structure that this library's own
 * reader (rinmedia_demux.c) parses: ftyp, one mdat holding one chunk
 * per track (video AVCC samples first, then the audio chunk), and a
 * moov whose per-track sample tables (stts/stss/stsc/stsz/stco)
 * describe those chunks. No third-party muxer code is used. See
 * rinmedia_mp4_mux.h for the container-choice rationale and the
 * supported subset. */
#include "rinmedia_mp4_mux.h"

#include <stdlib.h>
#include <string.h>

#define MP4_FOURCC(a, b, c, d) \
    ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | \
     (uint32_t)(d))

/* Scratch layout: video sample sizes, durations, keyframe flags,
 * SPS, PPS, the audio sample sizes and durations, then (appended,
 * slice 35) the video composition offsets. */
#define MUX_OFF_SIZES 0u
#define MUX_OFF_DURATIONS (RIN_MEDIA_MP4_MUX_MAX_SAMPLES * 4u)
#define MUX_OFF_KEYFRAMES (MUX_OFF_DURATIONS + RIN_MEDIA_MP4_MUX_MAX_SAMPLES * 4u)
#define MUX_OFF_SPS (MUX_OFF_KEYFRAMES + RIN_MEDIA_MP4_MUX_MAX_SAMPLES)
#define MUX_OFF_PPS (MUX_OFF_SPS + RIN_MEDIA_MP4_MUX_MAX_SPS_BYTES)
#define MUX_OFF_AUDIO_SIZES (MUX_OFF_PPS + RIN_MEDIA_MP4_MUX_MAX_PPS_BYTES)
#define MUX_OFF_AUDIO_DURATIONS \
    (MUX_OFF_AUDIO_SIZES + RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES * 4u)
#define MUX_OFF_COMPOSITION_OFFSETS \
    (MUX_OFF_AUDIO_DURATIONS + RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES * 4u)
#define MUX_SCRATCH_BYTES \
    (MUX_OFF_COMPOSITION_OFFSETS + RIN_MEDIA_MP4_MUX_MAX_SAMPLES * 4u)

/* --- Sample storage: scratch first, grown heap blocks past it ----
 *
 * Entries [0, RIN_MEDIA_MP4_MUX_MAX_SAMPLES) of each track live in
 * the caller scratch exactly as before slice 25 (so output at or
 * under the old cap is byte-identical). Entry i at or past the cap
 * lives at slot (i - cap) of the track's grown block: sizes at
 * offset 0, durations at offset capacity * 4, (video only, slice
 * 35) composition offsets at offset capacity * 8, and (video only)
 * keyframe flags after the u32 fields. Growth doubles the grown
 * capacity (starting at the scratch capacity) and is failure-
 * atomic: the new block is filled before the old one is freed, so
 * a failed grow leaves every recorded entry untouched. */
#define MUX_EXT_VIDEO_ENTRY_BYTES 13u /* size+duration+offset+1 flags */
#define MUX_EXT_AUDIO_ENTRY_BYTES 8u /* 4 size + 4 duration */

static uint32_t mux_ext_u32(const uint8_t* block, uint32_t capacity,
                            uint32_t field_offset_entries, uint32_t slot)
{
    uint32_t value;
    memcpy(&value,
           block + (size_t)field_offset_entries * 4u + (size_t)slot * 4u,
           sizeof(value));
    return value;
}

static void mux_ext_set_u32(uint8_t* block, uint32_t capacity,
                            uint32_t field_offset_entries, uint32_t slot,
                            uint32_t value)
{
    (void)capacity;
    memcpy(block + (size_t)field_offset_entries * 4u + (size_t)slot * 4u,
           &value, sizeof(value));
}

static uint32_t mux_video_size(const RinMediaMp4MuxV1* mux, uint32_t i)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_SAMPLES) return mux->sample_sizes[i];
    return mux_ext_u32(mux->ext_video, mux->ext_video_capacity, 0u,
                       i - RIN_MEDIA_MP4_MUX_MAX_SAMPLES);
}

static uint32_t mux_video_duration(const RinMediaMp4MuxV1* mux, uint32_t i)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_SAMPLES) return mux->sample_durations[i];
    return mux_ext_u32(mux->ext_video, mux->ext_video_capacity,
                       mux->ext_video_capacity,
                       i - RIN_MEDIA_MP4_MUX_MAX_SAMPLES);
}

static int mux_video_keyframe(const RinMediaMp4MuxV1* mux, uint32_t i)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_SAMPLES)
        return mux->sample_keyframes[i] != 0u;
    return mux->ext_video[(size_t)mux->ext_video_capacity * 12u +
                          (i - RIN_MEDIA_MP4_MUX_MAX_SAMPLES)] != 0u;
}

/* Composition offset (CTS - DTS) of video sample i; stored u32
 * because the add path refuses negative offsets (see the header
 * timing contract), so the ctts version-0 / trun version-0
 * unsigned fields carry it exactly. */
static uint32_t mux_video_offset(const RinMediaMp4MuxV1* mux, uint32_t i)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_SAMPLES)
        return mux->sample_composition_offsets[i];
    return mux_ext_u32(mux->ext_video, mux->ext_video_capacity,
                       mux->ext_video_capacity * 2u,
                       i - RIN_MEDIA_MP4_MUX_MAX_SAMPLES);
}

static uint32_t mux_audio_size(const RinMediaMp4MuxV1* mux, uint32_t i)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES)
        return mux->audio_sample_sizes[i];
    return mux_ext_u32(mux->ext_audio, mux->ext_audio_capacity, 0u,
                       i - RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES);
}

static uint32_t mux_audio_duration(const RinMediaMp4MuxV1* mux, uint32_t i)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES)
        return mux->audio_sample_durations[i];
    return mux_ext_u32(mux->ext_audio, mux->ext_audio_capacity,
                       mux->ext_audio_capacity,
                       i - RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES);
}

/* Grow one track's block so it can hold `entries` grown entries.
 * Returns OK, or NO_MEMORY with the muxer unchanged. */
static int mux_ext_grow(uint8_t** block, uint32_t* capacity,
                        uint32_t entries, uint32_t entry_bytes,
                        uint32_t u32_fields, int has_flags)
{
    uint32_t new_capacity;
    uint8_t* new_block;
    if (entries <= *capacity) return RIN_MEDIA_MP4_MUX_OK;
    new_capacity = *capacity != 0u ? *capacity : 256u;
    while (new_capacity < entries) {
        if (new_capacity > RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT / 2u)
            return RIN_MEDIA_MP4_MUX_LIMIT;
        new_capacity *= 2u;
    }
    new_block = (uint8_t*)calloc((size_t)new_capacity, entry_bytes);
    if (!new_block) return RIN_MEDIA_MP4_MUX_NO_MEMORY;
    if (*block) {
        const uint32_t old = *capacity;
        uint32_t field;
        /* The u32 fields (sizes, durations, and for video the
         * composition offsets) move as whole fields — their offsets
         * depend on the capacity; flags likewise. */
        for (field = 0u; field < u32_fields; ++field)
            memcpy(new_block + (size_t)field * new_capacity * 4u,
                   *block + (size_t)field * old * 4u, (size_t)old * 4u);
        if (has_flags)
            memcpy(new_block + (size_t)u32_fields * new_capacity * 4u,
                   *block + (size_t)u32_fields * old * 4u, (size_t)old);
        free(*block);
    }
    *block = new_block;
    *capacity = new_capacity;
    return RIN_MEDIA_MP4_MUX_OK;
}

static int mux_ensure_video(RinMediaMp4MuxV1* mux, uint32_t count)
{
    if (count <= RIN_MEDIA_MP4_MUX_MAX_SAMPLES)
        return RIN_MEDIA_MP4_MUX_OK;
    return mux_ext_grow(&mux->ext_video, &mux->ext_video_capacity,
                        count - RIN_MEDIA_MP4_MUX_MAX_SAMPLES,
                        MUX_EXT_VIDEO_ENTRY_BYTES, 3u, 1);
}

static int mux_ensure_audio(RinMediaMp4MuxV1* mux, uint32_t count)
{
    if (count <= RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES)
        return RIN_MEDIA_MP4_MUX_OK;
    return mux_ext_grow(&mux->ext_audio, &mux->ext_audio_capacity,
                        count - RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES,
                        MUX_EXT_AUDIO_ENTRY_BYTES, 2u, 0);
}

static void mux_video_store(RinMediaMp4MuxV1* mux, uint32_t i,
                            uint32_t size, uint32_t duration, uint32_t offset,
                            int keyframe)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_SAMPLES) {
        mux->sample_sizes[i] = size;
        mux->sample_durations[i] = duration;
        mux->sample_composition_offsets[i] = offset;
        mux->sample_keyframes[i] = keyframe ? 1u : 0u;
        return;
    }
    {
        const uint32_t slot = i - RIN_MEDIA_MP4_MUX_MAX_SAMPLES;
        mux_ext_set_u32(mux->ext_video, mux->ext_video_capacity, 0u, slot,
                        size);
        mux_ext_set_u32(mux->ext_video, mux->ext_video_capacity,
                        mux->ext_video_capacity, slot, duration);
        mux_ext_set_u32(mux->ext_video, mux->ext_video_capacity,
                        mux->ext_video_capacity * 2u, slot, offset);
        mux->ext_video[(size_t)mux->ext_video_capacity * 12u + slot] =
            keyframe ? 1u : 0u;
    }
}

static void mux_audio_store(RinMediaMp4MuxV1* mux, uint32_t i,
                            uint32_t size, uint32_t duration)
{
    if (i < RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES) {
        mux->audio_sample_sizes[i] = size;
        mux->audio_sample_durations[i] = duration;
        return;
    }
    {
        const uint32_t slot = i - RIN_MEDIA_MP4_MUX_MAX_AUDIO_SAMPLES;
        mux_ext_set_u32(mux->ext_audio, mux->ext_audio_capacity, 0u, slot,
                        size);
        mux_ext_set_u32(mux->ext_audio, mux->ext_audio_capacity,
                        mux->ext_audio_capacity, slot, duration);
    }
}

int rin_media_mp4_mux_chunk_needs_co64(uint64_t chunk_offset)
{
    return chunk_offset > UINT32_MAX ? 1 : 0;
}

void rin_media_mp4_mux_dispose(RinMediaMp4MuxV1* mux)
{
    if (!mux) return;
    if (mux->struct_size == sizeof(*mux) &&
        mux->abi_version == RIN_MEDIA_MP4_MUX_ABI_V1) {
        free(mux->ext_video);
        free(mux->ext_audio);
        mux->ext_video = NULL;
        mux->ext_audio = NULL;
        mux->ext_video_capacity = 0u;
        mux->ext_audio_capacity = 0u;
    }
    mux->ready = 0u;
}

int rin_media_mp4_mux_config_valid(const RinMediaMp4MuxConfigV1* config)
{
    if (!config || config->struct_size < sizeof(*config) ||
        config->abi_version != RIN_MEDIA_MP4_MUX_ABI_V1)
        return 0;
    if (config->width == 0u || config->height == 0u ||
        config->width > 65535u || config->height > 65535u ||
        config->time_scale == 0u)
        return 0;
    return 1;
}

size_t rin_media_mp4_mux_scratch_size(const RinMediaMp4MuxConfigV1* config)
{
    if (!rin_media_mp4_mux_config_valid(config)) return 0u;
    return MUX_SCRATCH_BYTES;
}

int rin_media_mp4_mux_audio_config_valid(
    const RinMediaMp4MuxAudioConfigV1* config)
{
    if (!config || config->struct_size < sizeof(*config) ||
        config->abi_version != RIN_MEDIA_MP4_MUX_ABI_V1)
        return 0;
    if (config->sample_rate == 0u || config->channels == 0u ||
        config->channels > 8u)
        return 0;
    return 1;
}

int rin_media_mp4_mux_aac_config_valid(
    const RinMediaMp4MuxAacConfigV1* config)
{
    if (!config || config->struct_size < sizeof(*config) ||
        config->abi_version != RIN_MEDIA_MP4_MUX_ABI_V1)
        return 0;
    if (config->sample_rate == 0u || config->channels == 0u ||
        config->channels > 8u || config->avg_bitrate == 0u)
        return 0;
    if (config->asc_size < 2u || config->asc_size > 8u) return 0;
    if (config->priming_samples > 0x7fffffffu) return 0;
    /* Audio object type is the first 5 bits of the ASC; this
     * library's esds carries AAC (0x40) and its encoder emits LC. */
    if ((config->asc[0] >> 3) != 2u) return 0;
    return 1;
}

static int mux_init_impl(RinMediaMp4MuxV1* mux,
                         const RinMediaMp4MuxConfigV1* config,
                         const RinMediaMp4MuxAudioConfigV1* audio,
                         const RinMediaMp4MuxAacConfigV1* aac,
                         uint8_t* scratch, size_t scratch_bytes,
                         int fragmented)
{
    if (!mux || !rin_media_mp4_mux_config_valid(config) || !scratch ||
        scratch_bytes < MUX_SCRATCH_BYTES)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (audio && !rin_media_mp4_mux_audio_config_valid(audio))
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (aac && !rin_media_mp4_mux_aac_config_valid(aac))
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (audio && aac) return RIN_MEDIA_MP4_MUX_INVALID;
    /* Re-initialising a live muxer releases its grown storage. */
    if (mux->struct_size == sizeof(*mux) &&
        mux->abi_version == RIN_MEDIA_MP4_MUX_ABI_V1) {
        free(mux->ext_video);
        free(mux->ext_audio);
    }
    memset(mux, 0, sizeof(*mux));
    mux->struct_size = (uint32_t)sizeof(*mux);
    mux->abi_version = RIN_MEDIA_MP4_MUX_ABI_V1;
    mux->width = config->width;
    mux->height = config->height;
    mux->time_scale = config->time_scale;
    mux->scratch = scratch;
    mux->scratch_bytes = scratch_bytes;
    mux->sample_sizes = (uint32_t*)(void*)(scratch + MUX_OFF_SIZES);
    mux->sample_durations = (uint32_t*)(void*)(scratch + MUX_OFF_DURATIONS);
    mux->sample_keyframes = scratch + MUX_OFF_KEYFRAMES;
    mux->sps = scratch + MUX_OFF_SPS;
    mux->pps = scratch + MUX_OFF_PPS;
    mux->audio_sample_sizes =
        (uint32_t*)(void*)(scratch + MUX_OFF_AUDIO_SIZES);
    mux->audio_sample_durations =
        (uint32_t*)(void*)(scratch + MUX_OFF_AUDIO_DURATIONS);
    mux->sample_composition_offsets =
        (uint32_t*)(void*)(scratch + MUX_OFF_COMPOSITION_OFFSETS);
    if (audio) {
        mux->has_audio = 1u;
        mux->audio_sample_rate = audio->sample_rate;
        mux->audio_channels = audio->channels;
        mux->audio_codec = RIN_MEDIA_MP4_MUX_AUDIO_CODEC_PCM_SOWT;
    }
    if (aac) {
        mux->has_audio = 1u;
        mux->audio_sample_rate = aac->sample_rate;
        mux->audio_channels = aac->channels;
        mux->audio_codec = RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A;
        mux->audio_avg_bitrate = aac->avg_bitrate;
        mux->audio_asc_size = aac->asc_size;
        mux->audio_priming_samples = aac->priming_samples;
        memcpy(mux->audio_asc, aac->asc, aac->asc_size);
    }
    if (fragmented) {
        mux->fragmented = 1u;
        mux->frag_sequence = 1u;
    }
    mux->ready = 1u;
    return RIN_MEDIA_MP4_MUX_OK;
}

int rin_media_mp4_mux_init(RinMediaMp4MuxV1* mux,
                           const RinMediaMp4MuxConfigV1* config,
                           uint8_t* scratch, size_t scratch_bytes)
{
    return mux_init_impl(mux, config, NULL, NULL, scratch, scratch_bytes,
                         0);
}

int rin_media_mp4_mux_init_audio(RinMediaMp4MuxV1* mux,
                                 const RinMediaMp4MuxConfigV1* config,
                                 const RinMediaMp4MuxAudioConfigV1* audio,
                                 uint8_t* scratch, size_t scratch_bytes)
{
    if (!audio) return RIN_MEDIA_MP4_MUX_INVALID;
    return mux_init_impl(mux, config, audio, NULL, scratch, scratch_bytes,
                         0);
}

int rin_media_mp4_mux_init_aac(RinMediaMp4MuxV1* mux,
                               const RinMediaMp4MuxConfigV1* config,
                               const RinMediaMp4MuxAacConfigV1* aac,
                               uint8_t* scratch, size_t scratch_bytes)
{
    if (!aac) return RIN_MEDIA_MP4_MUX_INVALID;
    return mux_init_impl(mux, config, NULL, aac, scratch, scratch_bytes,
                         0);
}

int rin_media_mp4_mux_init_frag(RinMediaMp4MuxV1* mux,
                                const RinMediaMp4MuxConfigV1* config,
                                uint8_t* scratch, size_t scratch_bytes)
{
    return mux_init_impl(mux, config, NULL, NULL, scratch, scratch_bytes,
                         1);
}

int rin_media_mp4_mux_init_frag_audio(
    RinMediaMp4MuxV1* mux, const RinMediaMp4MuxConfigV1* config,
    const RinMediaMp4MuxAudioConfigV1* audio, uint8_t* scratch,
    size_t scratch_bytes)
{
    if (!audio) return RIN_MEDIA_MP4_MUX_INVALID;
    return mux_init_impl(mux, config, audio, NULL, scratch, scratch_bytes,
                         1);
}

int rin_media_mp4_mux_init_frag_aac(
    RinMediaMp4MuxV1* mux, const RinMediaMp4MuxConfigV1* config,
    const RinMediaMp4MuxAacConfigV1* aac, uint8_t* scratch,
    size_t scratch_bytes)
{
    if (!aac) return RIN_MEDIA_MP4_MUX_INVALID;
    return mux_init_impl(mux, config, NULL, aac, scratch, scratch_bytes,
                         1);
}

int rin_media_mp4_mux_add_audio_sample(RinMediaMp4MuxV1* mux,
                                       const uint8_t* pcm, size_t size,
                                       uint32_t duration_ticks,
                                       uint8_t* sample,
                                       size_t sample_capacity,
                                       size_t* sample_size)
{
    uint64_t frame_bytes;
    if (!sample_size) return RIN_MEDIA_MP4_MUX_INVALID;
    *sample_size = 0u;
    if (!mux || !mux->ready || mux->finished)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (!mux->has_audio ||
        mux->audio_codec != RIN_MEDIA_MP4_MUX_AUDIO_CODEC_PCM_SOWT)
        return RIN_MEDIA_MP4_MUX_UNSUPPORTED;
    if (!pcm || size == 0u || duration_ticks == 0u)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (mux->audio_sample_count >= RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT)
        return RIN_MEDIA_MP4_MUX_LIMIT;
    /* One duration tick is one sample frame per channel; the payload
     * must carry exactly that many frames. No silent pad/trim. */
    frame_bytes = (uint64_t)mux->audio_channels * 2u;
    if (size % frame_bytes != 0u ||
        (uint64_t)duration_ticks != size / frame_bytes)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (size > (size_t)UINT32_MAX) return RIN_MEDIA_MP4_MUX_INVALID;
    if (!sample || sample_capacity < size) {
        *sample_size = size;
        return RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL;
    }
    {
        int grow = mux_ensure_audio(mux, mux->audio_sample_count + 1u);
        if (grow != RIN_MEDIA_MP4_MUX_OK) return grow;
    }
    memcpy(sample, pcm, size);
    mux_audio_store(mux, mux->audio_sample_count, (uint32_t)size,
                    duration_ticks);
    mux->audio_sample_count += 1u;
    mux->audio_total_duration_ticks += duration_ticks;
    mux->audio_total_sample_bytes += size;
    *sample_size = size;
    return RIN_MEDIA_MP4_MUX_OK;
}

int rin_media_mp4_mux_add_aac_sample(RinMediaMp4MuxV1* mux,
                                     const uint8_t* frame, size_t size,
                                     uint32_t duration_ticks,
                                     uint8_t* sample,
                                     size_t sample_capacity,
                                     size_t* sample_size)
{
    if (!sample_size) return RIN_MEDIA_MP4_MUX_INVALID;
    *sample_size = 0u;
    if (!mux || !mux->ready || mux->finished)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (!mux->has_audio ||
        mux->audio_codec != RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A)
        return RIN_MEDIA_MP4_MUX_UNSUPPORTED;
    if (!frame || size == 0u || duration_ticks == 0u)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (mux->audio_sample_count >= RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT)
        return RIN_MEDIA_MP4_MUX_LIMIT;
    if (size > (size_t)UINT32_MAX) return RIN_MEDIA_MP4_MUX_INVALID;
    if (!sample || sample_capacity < size) {
        *sample_size = size;
        return RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL;
    }
    {
        int grow = mux_ensure_audio(mux, mux->audio_sample_count + 1u);
        if (grow != RIN_MEDIA_MP4_MUX_OK) return grow;
    }
    memcpy(sample, frame, size);
    mux_audio_store(mux, mux->audio_sample_count, (uint32_t)size,
                    duration_ticks);
    mux->audio_sample_count += 1u;
    mux->audio_total_duration_ticks += duration_ticks;
    mux->audio_total_sample_bytes += size;
    *sample_size = size;
    return RIN_MEDIA_MP4_MUX_OK;
}

/* --- Annex B scanning ------------------------------------------------ */

/* Find the next start code at or after `pos`. Returns the offset of
 * the start code and stores its length (3 or 4) in *code_len, or
 * SIZE_MAX when there is none. */
static size_t annexb_next(const uint8_t* data, size_t size, size_t pos,
                          size_t* code_len)
{
    size_t i;
    for (i = pos; i + 3u <= size; ++i) {
        if (data[i] == 0u && data[i + 1u] == 0u) {
            if (data[i + 2u] == 1u) {
                *code_len = 3u;
                return i;
            }
            if (i + 4u <= size && data[i + 2u] == 0u && data[i + 3u] == 1u) {
                *code_len = 4u;
                return i;
            }
        }
    }
    return (size_t)-1;
}

typedef int (*NalVisit)(void* context, uint32_t type, const uint8_t* nal,
                        size_t nal_size);

/* Visit every NAL unit in an Annex B span. Trailing zero bytes before
 * a start code belong to the previous NAL per Annex B (zero_byte /
 * trailing_zero_8bits); they are trimmed so converted samples and the
 * stored parameter sets carry the exact NAL bytes. */
static int annexb_visit(const uint8_t* data, size_t size, NalVisit visit,
                        void* context)
{
    size_t code_len = 0u;
    size_t begin = annexb_next(data, size, 0u, &code_len);
    if (begin == (size_t)-1) return 0;
    for (;;) {
        size_t payload = begin + code_len;
        size_t next_len = 0u;
        size_t next = annexb_next(data, size, payload, &next_len);
        size_t end = (next == (size_t)-1) ? size : next;
        while (end > payload && data[end - 1u] == 0u) --end;
        if (end <= payload) return 0; /* empty NAL */
        if (!visit(context, (uint32_t)(data[payload] & 31u),
                   data + payload, end - payload))
            return 0;
        if (next == (size_t)-1) return 1;
        begin = next;
        code_len = next_len;
    }
}

typedef struct MuxScan {
    const RinMediaMp4MuxV1* mux;
    size_t converted_size;
    int have_sps;
    int have_pps;
    int sps_differs;
    int pps_differs;
    uint8_t sps[RIN_MEDIA_MP4_MUX_MAX_SPS_BYTES];
    uint32_t sps_size;
    uint8_t pps[RIN_MEDIA_MP4_MUX_MAX_PPS_BYTES];
    uint32_t pps_size;
    int have_slice;
} MuxScan;

static int scan_visit(void* context, uint32_t type, const uint8_t* nal,
                      size_t nal_size)
{
    MuxScan* scan = (MuxScan*)context;
    switch (type) {
    case 7u: /* SPS */
        if (nal_size > RIN_MEDIA_MP4_MUX_MAX_SPS_BYTES) return 0;
        scan->have_sps = 1;
        if (scan->mux->sps_size != 0u &&
            (scan->mux->sps_size != nal_size ||
             memcmp(scan->mux->sps, nal, nal_size) != 0))
            scan->sps_differs = 1;
        memcpy(scan->sps, nal, nal_size);
        scan->sps_size = (uint32_t)nal_size;
        return 1;
    case 8u: /* PPS */
        if (nal_size > RIN_MEDIA_MP4_MUX_MAX_PPS_BYTES) return 0;
        scan->have_pps = 1;
        if (scan->mux->pps_size != 0u &&
            (scan->mux->pps_size != nal_size ||
             memcmp(scan->mux->pps, nal, nal_size) != 0))
            scan->pps_differs = 1;
        memcpy(scan->pps, nal, nal_size);
        scan->pps_size = (uint32_t)nal_size;
        return 1;
    case 9u: /* AUD: not carried into MP4 samples */
        return 1;
    default:
        if (type == 1u || type == 5u) scan->have_slice = 1;
        if (nal_size > (size_t)UINT32_MAX - 4u) return 0;
        scan->converted_size += 4u + nal_size;
        return 1;
    }
}

typedef struct MuxWrite {
    uint8_t* out;
    size_t pos;
} MuxWrite;

static int write_visit(void* context, uint32_t type, const uint8_t* nal,
                       size_t nal_size)
{
    MuxWrite* write = (MuxWrite*)context;
    uint32_t length;
    if (type == 7u || type == 8u || type == 9u) return 1;
    length = (uint32_t)nal_size;
    write->out[write->pos++] = (uint8_t)(length >> 24);
    write->out[write->pos++] = (uint8_t)(length >> 16);
    write->out[write->pos++] = (uint8_t)(length >> 8);
    write->out[write->pos++] = (uint8_t)length;
    memcpy(write->out + write->pos, nal, nal_size);
    write->pos += nal_size;
    return 1;
}

static int mux_add_access_unit_impl(RinMediaMp4MuxV1* mux,
                                    const uint8_t* annexb, size_t size,
                                    uint32_t duration_ticks,
                                    int32_t composition_offset_ticks,
                                    uint32_t flags, uint8_t* sample,
                                    size_t sample_capacity,
                                    size_t* sample_size)
{
    MuxScan scan;
    MuxWrite write;
    uint64_t dts;
    uint64_t cts;
    if (!sample_size) return RIN_MEDIA_MP4_MUX_INVALID;
    *sample_size = 0u;
    if (!mux || !mux->ready || mux->finished || !annexb || size == 0u ||
        duration_ticks == 0u ||
        (flags & ~RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME) != 0u)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (mux->sample_count >= RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT)
        return RIN_MEDIA_MP4_MUX_LIMIT;
    if (mux->sample_count == 0u &&
        (flags & RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME) == 0u)
        return RIN_MEDIA_MP4_MUX_INVALID; /* first sample must be a keyframe */
    /* Composition timing (slice 35; the full caller contract is in
     * the header): offsets are CTS - DTS in the media timeline and
     * must be nonnegative — ctts version 0 and trun version 0 carry
     * them unsigned, and a caller whose presentation would need a
     * negative offset shifts its presentation timeline by the
     * reorder deficit instead (the muxer then removes exactly that
     * shift again with the video edit list). A negative offset is
     * refused, never clamped. */
    if (composition_offset_ticks < 0)
        return RIN_MEDIA_MP4_MUX_UNSUPPORTED;
    dts = (mux->fragmented ? mux->frag_video_total_ticks : 0u) +
          mux->total_duration_ticks;
    if (UINT64_MAX - dts <
        (uint64_t)(uint32_t)composition_offset_ticks + duration_ticks)
        return RIN_MEDIA_MP4_MUX_INVALID;
    cts = dts + (uint32_t)composition_offset_ticks;
    /* The first video sample's CTS is the presentation origin the
     * edit list maps to time zero (in fragmented mode the header,
     * edit list included, is written before later samples exist,
     * so no later sample may present before it). A sample that
     * would present before the origin — an open-GOP leading
     * picture, or a shift smaller than the reorder deficit — is
     * refused rather than silently dropped by players. */
    if (mux->video_timing_started &&
        cts < mux->video_initial_offset_ticks)
        return RIN_MEDIA_MP4_MUX_UNSUPPORTED;

    memset(&scan, 0, sizeof(scan));
    scan.mux = mux;
    if (!annexb_visit(annexb, size, scan_visit, &scan) || !scan.have_slice)
        return RIN_MEDIA_MP4_MUX_INVALID;
    /* The parameter sets are required exactly once per stream:
     * while none has been captured yet. (In regular mode that is
     * the first access unit, as before; in fragmented mode later
     * fragments' units neither need nor re-supply them — a changed
     * set is still caught by sps_differs / pps_differs below.) */
    if (mux->sps_size == 0u && (!scan.have_sps || !scan.have_pps))
        return RIN_MEDIA_MP4_MUX_INVALID; /* avcC needs the parameter sets */
    if (scan.sps_differs || scan.pps_differs)
        return RIN_MEDIA_MP4_MUX_UNSUPPORTED; /* stream config change */
    if (scan.converted_size == 0u ||
        scan.converted_size > (size_t)UINT32_MAX)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (!sample || sample_capacity < scan.converted_size) {
        *sample_size = scan.converted_size;
        return RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL;
    }
    {
        int grow = mux_ensure_video(mux, mux->sample_count + 1u);
        if (grow != RIN_MEDIA_MP4_MUX_OK) return grow;
    }
    write.out = sample;
    write.pos = 0u;
    if (!annexb_visit(annexb, size, write_visit, &write) ||
        write.pos != scan.converted_size)
        return RIN_MEDIA_MP4_MUX_INVALID;

    if (mux->sps_size == 0u && scan.have_sps) {
        memcpy(mux->sps, scan.sps, scan.sps_size);
        mux->sps_size = scan.sps_size;
    }
    if (mux->pps_size == 0u && scan.have_pps) {
        memcpy(mux->pps, scan.pps, scan.pps_size);
        mux->pps_size = scan.pps_size;
    }
    mux_video_store(mux, mux->sample_count,
                    (uint32_t)scan.converted_size, duration_ticks,
                    (uint32_t)composition_offset_ticks,
                    (flags & RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME) != 0u);
    if (!mux->video_timing_started) {
        mux->video_timing_started = 1u;
        mux->video_initial_offset_ticks =
            (uint32_t)composition_offset_ticks; /* first CTS; DTS is 0 */
    }
    if (cts + duration_ticks > mux->video_presentation_end_ticks)
        mux->video_presentation_end_ticks = cts + duration_ticks;
    mux->sample_count += 1u;
    mux->keyframe_count +=
        (flags & RIN_MEDIA_MP4_MUX_SAMPLE_KEYFRAME) != 0u ? 1u : 0u;
    mux->total_duration_ticks += duration_ticks;
    mux->total_sample_bytes += scan.converted_size;
    *sample_size = scan.converted_size;
    return RIN_MEDIA_MP4_MUX_OK;
}

int rin_media_mp4_mux_add_access_unit(RinMediaMp4MuxV1* mux,
                                      const uint8_t* annexb, size_t size,
                                      uint32_t duration_ticks, uint32_t flags,
                                      uint8_t* sample, size_t sample_capacity,
                                      size_t* sample_size)
{
    return mux_add_access_unit_impl(mux, annexb, size, duration_ticks, 0,
                                    flags, sample, sample_capacity,
                                    sample_size);
}

int rin_media_mp4_mux_add_access_unit_cts(RinMediaMp4MuxV1* mux,
                                          const uint8_t* annexb, size_t size,
                                          uint32_t duration_ticks,
                                          int32_t composition_offset_ticks,
                                          uint32_t flags, uint8_t* sample,
                                          size_t sample_capacity,
                                          size_t* sample_size)
{
    return mux_add_access_unit_impl(mux, annexb, size, duration_ticks,
                                    composition_offset_ticks, flags, sample,
                                    sample_capacity, sample_size);
}

/* --- Box assembly ---------------------------------------------------- */

typedef struct BoxWriter {
    uint8_t* out;
    size_t capacity;
    size_t pos;
    int ok;
} BoxWriter;

static void bw_bytes(BoxWriter* w, const void* data, size_t size)
{
    if (!w->ok) return;
    if (size > w->capacity - w->pos) {
        w->ok = 0;
        return;
    }
    memcpy(w->out + w->pos, data, size);
    w->pos += size;
}

static void bw_u8(BoxWriter* w, uint8_t value) { bw_bytes(w, &value, 1u); }

static void bw_u16(BoxWriter* w, uint16_t value)
{
    uint8_t bytes[2];
    bytes[0] = (uint8_t)(value >> 8);
    bytes[1] = (uint8_t)value;
    bw_bytes(w, bytes, sizeof(bytes));
}

static void bw_u32(BoxWriter* w, uint32_t value)
{
    uint8_t bytes[4];
    bytes[0] = (uint8_t)(value >> 24);
    bytes[1] = (uint8_t)(value >> 16);
    bytes[2] = (uint8_t)(value >> 8);
    bytes[3] = (uint8_t)value;
    bw_bytes(w, bytes, sizeof(bytes));
}

static void bw_u64(BoxWriter* w, uint64_t value)
{
    bw_u32(w, (uint32_t)(value >> 32));
    bw_u32(w, (uint32_t)value);
}

static void bw_tag(BoxWriter* w, const char* tag) { bw_bytes(w, tag, 4u); }

static void bw_zeros(BoxWriter* w, size_t count)
{
    static const uint8_t zeros[36] = {0};
    while (count != 0u && w->ok) {
        size_t step = count > sizeof(zeros) ? sizeof(zeros) : count;
        bw_bytes(w, zeros, step);
        count -= step;
    }
}

/* Reserve a box header; finish with bw_end_box(). */
static size_t bw_begin_box(BoxWriter* w, const char* tag)
{
    size_t at = w->pos;
    bw_u32(w, 0u);
    bw_tag(w, tag);
    return at;
}

static void bw_end_box(BoxWriter* w, size_t at)
{
    uint32_t size;
    if (!w->ok) return;
    size = (uint32_t)(w->pos - at);
    w->out[at] = (uint8_t)(size >> 24);
    w->out[at + 1u] = (uint8_t)(size >> 16);
    w->out[at + 2u] = (uint8_t)(size >> 8);
    w->out[at + 3u] = (uint8_t)size;
}

static void bw_full_header(BoxWriter* w, uint8_t version, uint32_t flags)
{
    bw_u8(w, version);
    bw_u8(w, (uint8_t)(flags >> 16));
    bw_u8(w, (uint8_t)(flags >> 8));
    bw_u8(w, (uint8_t)flags);
}

static void bw_matrix(BoxWriter* w)
{
    bw_u32(w, 0x00010000u);
    bw_u32(w, 0u);
    bw_u32(w, 0u);
    bw_u32(w, 0u);
    bw_u32(w, 0x00010000u);
    bw_u32(w, 0u);
    bw_u32(w, 0u);
    bw_u32(w, 0u);
    bw_u32(w, 0x40000000u);
}

static uint32_t mux_stts_runs(const RinMediaMp4MuxV1* mux, int is_audio)
{
    const uint32_t count =
        is_audio ? mux->audio_sample_count : mux->sample_count;
    uint32_t runs = 0u;
    uint32_t i;
    for (i = 0u; i < count; ++i) {
        const uint32_t duration =
            is_audio ? mux_audio_duration(mux, i) : mux_video_duration(mux, i);
        if (i == 0u ||
            duration != (is_audio ? mux_audio_duration(mux, i - 1u)
                                  : mux_video_duration(mux, i - 1u)))
            ++runs;
    }
    return runs;
}

/* Run-length entry count of the video ctts table, or 0 when every
 * buffered video sample has a zero composition offset — in which
 * case no ctts box is written at all and the file is byte-identical
 * to the pre-slice-35 muxer. */
static uint32_t mux_ctts_runs(const RinMediaMp4MuxV1* mux)
{
    uint32_t runs = 0u;
    uint32_t i;
    int any = 0;
    for (i = 0u; i < mux->sample_count; ++i) {
        if (mux_video_offset(mux, i) != 0u) any = 1;
        if (i == 0u ||
            mux_video_offset(mux, i) != mux_video_offset(mux, i - 1u))
            ++runs;
    }
    return any ? runs : 0u;
}

/* 1 when any buffered video sample carries a nonzero composition
 * offset (the fragmented trun then declares the offset field). */
static int mux_video_has_offsets(const RinMediaMp4MuxV1* mux)
{
    uint32_t i;
    for (i = 0u; i < mux->sample_count; ++i)
        if (mux_video_offset(mux, i) != 0u) return 1;
    return 0;
}

static size_t mux_avcc_size(const RinMediaMp4MuxV1* mux)
{
    return 11u + mux->sps_size + mux->pps_size;
}

/* Byte size of one trak for a track with the given stsd entry size,
 * stts run count, keyframe count (stss; 0 for audio) and sample
 * count. media_header_size is 20 for vmhd (video) and 16 for smhd
 * (audio). has_elst adds the edts box (36 bytes: edts header 8 +
 * elst box 28 = header 8 + full header 4 + count 4 + one 12-byte
 * version-0 entry). use_co64 widens the chunk-offset box from 20
 * bytes ('stco', one 32-bit offset) to 24 ('co64', one 64-bit
 * offset). */
static size_t mux_trak_size(size_t entry_size, uint32_t runs,
                            uint32_t ctts_runs, uint32_t keyframes,
                            uint32_t sample_count,
                            size_t media_header_size, int has_elst,
                            int use_co64)
{
    size_t stsd = 8u + 8u + entry_size;
    size_t stts = 8u + 8u + (size_t)runs * 8u;
    /* ctts (slice 35): present only when a composition offset is
     * nonzero, one 8-byte run entry per offset run. */
    size_t ctts = ctts_runs != 0u ? 8u + 8u + (size_t)ctts_runs * 8u : 0u;
    size_t stss = keyframes != 0u ? 8u + 8u + (size_t)keyframes * 4u : 0u;
    size_t stbl = 8u + stsd + stts + ctts + stss + 28u +
                  (8u + 12u + (size_t)sample_count * 4u) +
                  (use_co64 ? 24u : 20u);
    size_t minf = 8u + media_header_size + 36u + stbl;
    size_t mdia = 8u + 32u + 45u + minf;
    return 8u + 92u + (has_elst ? 36u : 0u) + mdia;
}

/* Byte size of the esds box for the configured ASC: box header +
 * full-box header + ES_Descriptor (tag/len + ES_ID/flags +
 * DecoderConfigDescriptor + DecoderSpecificInfo + SLConfig). All
 * descriptor lengths are single-byte (every payload is < 128). */
static size_t mux_esds_size(const RinMediaMp4MuxV1* mux)
{
    return 8u + 4u + (2u + 3u) + (2u + 13u) + (2u + mux->audio_asc_size) +
           (2u + 1u);
}

/* File offset of the video track's single chunk: ftyp (32 bytes)
 * plus the mdat header (8). The audio chunk follows the video
 * payload. */
#define MUX_VIDEO_CHUNK_OFFSET 40u

static size_t mux_moov_size(const RinMediaMp4MuxV1* mux)
{
    /* Video stsd entry: avc1 entry (86) + avcC box + colr box (18). */
    size_t video_entry = 86u + (8u + mux_avcc_size(mux)) + 18u;
    const uint64_t audio_chunk_offset =
        MUX_VIDEO_CHUNK_OFFSET + mux->total_sample_bytes;
    size_t total = 8u + 108u +
                   mux_trak_size(video_entry, mux_stts_runs(mux, 0),
                                 mux_ctts_runs(mux),
                                 mux->keyframe_count, mux->sample_count,
                                 20u, mux->video_initial_offset_ticks != 0u,
                                 rin_media_mp4_mux_chunk_needs_co64(
                                     MUX_VIDEO_CHUNK_OFFSET));
    if (mux->has_audio) {
        /* Audio stsd entry: AudioSampleEntry, 36 bytes ('sowt'), or
         * 36 + the esds box for 'mp4a'. */
        size_t audio_entry = 36u;
        int has_elst = 0;
        if (mux->audio_codec == RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A) {
            audio_entry += mux_esds_size(mux);
            has_elst = mux->audio_priming_samples != 0u;
        }
        total += mux_trak_size(audio_entry, mux_stts_runs(mux, 1),
                               0u, 0u, mux->audio_sample_count, 16u, has_elst,
                               rin_media_mp4_mux_chunk_needs_co64(
                                   audio_chunk_offset));
    }
    return total;
}

/* Track duration in movie-timescale ticks (the movie timescale is
 * the video track's timescale), clamped to u32. */
static uint32_t mux_rescale_u32(uint64_t ticks, uint32_t from_rate,
                                uint32_t to_rate)
{
    uint64_t scaled;
    if (from_rate == 0u || to_rate == 0u) return 0u;
    if (ticks > (UINT64_MAX - from_rate / 2u) / to_rate)
        return UINT32_MAX;
    scaled = (ticks * to_rate + from_rate / 2u) / from_rate;
    return scaled > UINT32_MAX ? UINT32_MAX : (uint32_t)scaled;
}

/* Presented video duration: the composition timeline from the
 * first sample's CTS (the edit-list origin) to the last
 * presentation end. With all-zero offsets this is exactly the
 * decode total, so pre-slice-35 durations are unchanged. */
static uint64_t mux_video_presented_ticks(const RinMediaMp4MuxV1* mux)
{
    if (!mux->video_timing_started) return mux->total_duration_ticks;
    return mux->video_presentation_end_ticks -
           mux->video_initial_offset_ticks;
}

static uint32_t mux_movie_duration(const RinMediaMp4MuxV1* mux)
{
    uint64_t duration = mux_video_presented_ticks(mux);
    if (mux->has_audio) {
        /* Presented audio duration: priming samples are not part of
         * the presentation when an edit list compensates them. */
        uint64_t presented = mux->audio_total_duration_ticks;
        if (mux->audio_priming_samples != 0u &&
            presented > mux->audio_priming_samples)
            presented -= mux->audio_priming_samples;
        uint32_t audio = mux_rescale_u32(presented,
                                         mux->audio_sample_rate,
                                         mux->time_scale);
        if (audio > duration) duration = audio;
    }
    return duration > UINT32_MAX ? UINT32_MAX : (uint32_t)duration;
}

size_t rin_media_mp4_mux_file_size(const RinMediaMp4MuxV1* mux)
{
    /* A fragmented stream has no final size: 0 in fragmented mode. */
    if (!mux || !mux->ready || mux->fragmented ||
        mux->sample_count == 0u ||
        mux->total_sample_bytes > (uint64_t)UINT32_MAX ||
        mux->audio_total_sample_bytes > (uint64_t)UINT32_MAX)
        return 0u;
    return 32u + 8u + (size_t)mux->total_sample_bytes +
           (size_t)mux->audio_total_sample_bytes + mux_moov_size(mux);
}

static void mux_write_avcc(BoxWriter* w, const RinMediaMp4MuxV1* mux)
{
    size_t box = bw_begin_box(w, "avcC");
    bw_u8(w, 1u); /* configurationVersion */
    bw_u8(w, mux->sps_size >= 2u ? mux->sps[1] : 0u); /* AVCProfileIndication */
    bw_u8(w, mux->sps_size >= 3u ? mux->sps[2] : 0u); /* profile_compatibility */
    bw_u8(w, mux->sps_size >= 4u ? mux->sps[3] : 0u); /* AVCLevelIndication */
    bw_u8(w, 0xffu); /* 6 reserved bits + lengthSizeMinusOne = 3 (4 bytes) */
    bw_u8(w, 0xe1u); /* 3 reserved bits + numOfSequenceParameterSets = 1 */
    bw_u16(w, (uint16_t)mux->sps_size);
    bw_bytes(w, mux->sps, mux->sps_size);
    bw_u8(w, 1u); /* numOfPictureParameterSets */
    bw_u16(w, (uint16_t)mux->pps_size);
    bw_bytes(w, mux->pps, mux->pps_size);
    bw_end_box(w, box);
}

/* The stsd box only (sample entries); shared by the regular sample
 * table writer and the fragmented writer, whose tables are empty. */
static void mux_write_stsd(BoxWriter* w, const RinMediaMp4MuxV1* mux,
                           int is_audio)
{
    size_t box;

    box = bw_begin_box(w, "stsd");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 1u); /* entry_count */
    if (!is_audio) {
        size_t entry = bw_begin_box(w, "avc1");
        bw_zeros(w, 6u);      /* reserved */
        bw_u16(w, 1u);        /* data_reference_index */
        bw_u16(w, 0u);        /* pre_defined */
        bw_u16(w, 0u);        /* reserved */
        bw_zeros(w, 12u);     /* pre_defined[3] */
        bw_u16(w, (uint16_t)mux->width);
        bw_u16(w, (uint16_t)mux->height);
        bw_u32(w, 0x00480000u); /* horizresolution 72 dpi */
        bw_u32(w, 0x00480000u); /* vertresolution 72 dpi */
        bw_u32(w, 0u);          /* reserved */
        bw_u16(w, 1u);          /* frame_count */
        bw_zeros(w, 32u);       /* compressorname */
        bw_u16(w, 0x0018u);     /* depth 24 */
        bw_u16(w, 0xffffu);     /* pre_defined */
        mux_write_avcc(w, mux);
        {
            /* Colour information (nclc): BT.709 primaries / transfer /
             * matrix, matching the conversion the paired encoder
             * path uses, so players convert with the right matrix. */
            size_t colr = bw_begin_box(w, "colr");
            bw_tag(w, "nclc");
            bw_u16(w, 1u); /* primaries: BT.709 */
            bw_u16(w, 1u); /* transfer: BT.709 */
            bw_u16(w, 1u); /* matrix: BT.709 */
            bw_end_box(w, colr);
        }
        bw_end_box(w, entry);
    } else if (mux->audio_codec ==
               RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A) {
        /* 'mp4a' AudioSampleEntry (version 0) + esds. */
        size_t entry = bw_begin_box(w, "mp4a");
        size_t esds;
        bw_zeros(w, 6u);      /* reserved */
        bw_u16(w, 1u);        /* data_reference_index */
        bw_u16(w, 0u);        /* version */
        bw_u16(w, 0u);        /* revision_level */
        bw_u32(w, 0u);        /* vendor */
        bw_u16(w, (uint16_t)mux->audio_channels);
        bw_u16(w, 16u);       /* sample_size: 16 bits */
        bw_u16(w, 0u);        /* compression_ID */
        bw_u16(w, 0u);        /* packet_size */
        bw_u32(w, mux->audio_sample_rate << 16); /* 16.16 fixed point */
        esds = bw_begin_box(w, "esds");
        bw_full_header(w, 0u, 0u);
        /* ES_Descriptor (tag 0x03): ES_ID = audio track_ID (2), no
         * stream dependence / URL / OCR flags. */
        bw_u8(w, 0x03u);
        bw_u8(w, (uint8_t)(3u + 15u + (2u + mux->audio_asc_size) + 3u));
        bw_u16(w, 2u);        /* ES_ID */
        bw_u8(w, 0u);         /* flags + stream priority */
        /* DecoderConfigDescriptor (tag 0x04). */
        bw_u8(w, 0x04u);
        bw_u8(w, (uint8_t)(13u + 2u + mux->audio_asc_size));
        bw_u8(w, 0x40u);      /* objectTypeIndication: AAC */
        bw_u8(w, 0x05u);      /* streamType: audio, upstream 0 */
        bw_u8(w, 0u);         /* bufferSizeDB (3 bytes): 0 */
        bw_u16(w, 0u);
        bw_u32(w, mux->audio_avg_bitrate); /* maxBitrate */
        bw_u32(w, mux->audio_avg_bitrate); /* avgBitrate */
        /* DecoderSpecificInfo (tag 0x05): the ASC itself. */
        bw_u8(w, 0x05u);
        bw_u8(w, (uint8_t)mux->audio_asc_size);
        bw_bytes(w, mux->audio_asc, mux->audio_asc_size);
        /* SLConfigDescriptor (tag 0x06): predefined 0x02 (MP4). */
        bw_u8(w, 0x06u);
        bw_u8(w, 1u);
        bw_u8(w, 0x02u);
        bw_end_box(w, esds);
        bw_end_box(w, entry);
    } else {
        /* 'sowt' AudioSampleEntry (version 0): the PCM bytes are
         * stored little-endian exactly as the caller supplied them. */
        size_t entry = bw_begin_box(w, "sowt");
        bw_zeros(w, 6u);      /* reserved */
        bw_u16(w, 1u);        /* data_reference_index */
        bw_u16(w, 0u);        /* version */
        bw_u16(w, 0u);        /* revision_level */
        bw_u32(w, 0u);        /* vendor */
        bw_u16(w, (uint16_t)mux->audio_channels);
        bw_u16(w, 16u);       /* sample_size: 16 bits */
        bw_u16(w, 0u);        /* compression_ID */
        bw_u16(w, 0u);        /* packet_size */
        bw_u32(w, mux->audio_sample_rate << 16); /* 16.16 fixed point */
        bw_end_box(w, entry);
    }
    bw_end_box(w, box);
}

static void mux_write_stbl(BoxWriter* w, const RinMediaMp4MuxV1* mux,
                           int is_audio, uint64_t chunk_offset)
{
    const uint32_t count =
        is_audio ? mux->audio_sample_count : mux->sample_count;
    const int use_co64 =
        rin_media_mp4_mux_chunk_needs_co64(chunk_offset);
    size_t stbl = bw_begin_box(w, "stbl");
    size_t box;
    uint32_t i;

    mux_write_stsd(w, mux, is_audio);

    box = bw_begin_box(w, "stts");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, mux_stts_runs(mux, is_audio));
    for (i = 0u; i < count;) {
        const uint32_t duration =
            is_audio ? mux_audio_duration(mux, i)
                     : mux_video_duration(mux, i);
        uint32_t run = 1u;
        while (i + run < count &&
               (is_audio ? mux_audio_duration(mux, i + run)
                         : mux_video_duration(mux, i + run)) == duration)
            ++run;
        bw_u32(w, run);
        bw_u32(w, duration);
        i += run;
    }
    bw_end_box(w, box);

    if (!is_audio && mux_ctts_runs(mux) != 0u) {
        /* Composition offsets (ISO 14496-12 ctts), version 0:
         * unsigned offsets, run-length entries in decode (sample)
         * order, exactly the stts shape. Version 0 suffices by
         * construction — the add path refuses negative offsets —
         * and is the form reference readers accept everywhere. */
        box = bw_begin_box(w, "ctts");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, mux_ctts_runs(mux));
        for (i = 0u; i < count;) {
            const uint32_t offset = mux_video_offset(mux, i);
            uint32_t run = 1u;
            while (i + run < count &&
                   mux_video_offset(mux, i + run) == offset)
                ++run;
            bw_u32(w, run);
            bw_u32(w, offset);
            i += run;
        }
        bw_end_box(w, box);
    }

    if (!is_audio && mux->keyframe_count != 0u) {
        box = bw_begin_box(w, "stss");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, mux->keyframe_count);
        for (i = 0u; i < mux->sample_count; ++i)
            if (mux_video_keyframe(mux, i)) bw_u32(w, i + 1u);
        bw_end_box(w, box);
    }

    box = bw_begin_box(w, "stsc");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 1u);        /* entry_count */
    bw_u32(w, 1u);        /* first_chunk */
    bw_u32(w, count);     /* samples_per_chunk: the single chunk */
    bw_u32(w, 1u);        /* sample_description_index */
    bw_end_box(w, box);

    box = bw_begin_box(w, "stsz");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 0u); /* sample_size: per-sample table follows */
    bw_u32(w, count);
    for (i = 0u; i < count; ++i)
        bw_u32(w, is_audio ? mux_audio_size(mux, i)
                           : mux_video_size(mux, i));
    bw_end_box(w, box);

    if (use_co64) {
        box = bw_begin_box(w, "co64");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, 1u);
        bw_u64(w, chunk_offset);
        bw_end_box(w, box);
    } else {
        box = bw_begin_box(w, "stco");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, 1u);
        bw_u32(w, (uint32_t)chunk_offset);
        bw_end_box(w, box);
    }

    bw_end_box(w, stbl);
}

/* The fragmented form of the sample table: the same stsd, then
 * empty timing/chunk/size tables — every sample lives in a movie
 * fragment and is described by its trun, so the moov tables carry
 * no entries. */
static void mux_write_stbl_frag(BoxWriter* w, const RinMediaMp4MuxV1* mux,
                                int is_audio)
{
    size_t stbl = bw_begin_box(w, "stbl");
    size_t box;

    mux_write_stsd(w, mux, is_audio);

    box = bw_begin_box(w, "stts");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 0u); /* entry_count */
    bw_end_box(w, box);

    box = bw_begin_box(w, "stsc");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 0u);
    bw_end_box(w, box);

    box = bw_begin_box(w, "stsz");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 0u); /* sample_size */
    bw_u32(w, 0u); /* sample_count */
    bw_end_box(w, box);

    box = bw_begin_box(w, "stco");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 0u);
    bw_end_box(w, box);

    bw_end_box(w, stbl);
}

static void mux_write_trak(BoxWriter* w, const RinMediaMp4MuxV1* mux,
                           int is_audio, uint64_t chunk_offset,
                           int fragmented)
{
    const uint32_t track_timescale =
        is_audio ? mux->audio_sample_rate : mux->time_scale;
    const uint64_t track_ticks = is_audio
                                     ? mux->audio_total_duration_ticks
                                     : mux->total_duration_ticks;
    /* In fragmented mode the stream is still open when the moov is
     * written, so the header durations are 0 (unknown); the true
     * durations live in the fragments' tfdt bases and trun entries. */
    const uint32_t media_duration = fragmented
                                        ? 0u
                                        : track_ticks > UINT32_MAX
                                              ? UINT32_MAX
                                              : (uint32_t)track_ticks;
    /* tkhd durations are expressed in the movie timescale. For an
     * AAC track with priming, the presented duration excludes the
     * priming samples (the edit list below maps the media onto it).
     * For the video track (slice 35) the presented duration is the
     * composition span, and an edit list appears exactly when the
     * first sample's CTS is not zero — the reorder shift the
     * caller applied so every offset is nonnegative — mapping
     * that CTS onto presentation time zero. The mdhd media
     * duration stays the decode total in both cases. */
    const int has_elst =
        is_audio
            ? mux->audio_codec == RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A &&
                  mux->audio_priming_samples != 0u
            : mux->video_initial_offset_ticks != 0u;
    const uint64_t presented_ticks =
        is_audio ? (has_elst ? track_ticks - mux->audio_priming_samples
                             : track_ticks)
                 : mux_video_presented_ticks(mux);
    const uint32_t header_duration =
        fragmented ? 0u
                   : is_audio ? mux_rescale_u32(presented_ticks,
                                                mux->audio_sample_rate,
                                                mux->time_scale)
                              : presented_ticks > UINT32_MAX
                                    ? UINT32_MAX
                                    : (uint32_t)presented_ticks;
    size_t trak = bw_begin_box(w, "trak");
    size_t box;

    box = bw_begin_box(w, "tkhd");
    bw_full_header(w, 0u, 0x000007u); /* enabled | in_movie | in_preview */
    bw_u32(w, 0u);
    bw_u32(w, 0u);
    bw_u32(w, is_audio ? 2u : 1u); /* track_ID */
    bw_u32(w, 0u);                 /* reserved */
    bw_u32(w, header_duration);
    bw_zeros(w, 8u);
    bw_u16(w, 0u); /* layer */
    bw_u16(w, 0u); /* alternate_group */
    bw_u16(w, is_audio ? 0x0100u : 0u); /* volume: 1.0 for audio */
    bw_u16(w, 0u);
    bw_matrix(w);
    bw_u32(w, is_audio ? 0u : mux->width << 16);
    bw_u32(w, is_audio ? 0u : mux->height << 16);
    bw_end_box(w, box);

    if (has_elst) {
        /* Edit list (ISO 14496-12): one normal edit that starts the
         * presentation priming_samples into the media and plays it
         * at rate 1.0 for the track's presented duration. */
        size_t edts = bw_begin_box(w, "edts");
        box = bw_begin_box(w, "elst");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, 1u); /* entry_count */
        /* segment_duration, movie ts. Fragmented mode: the
         * presented duration is unknown at header time, so the
         * edit spans the whole (open) movie: 0xFFFFFFFF. The
         * media_time below still carries the priming exactly. */
        bw_u32(w, fragmented ? 0xFFFFFFFFu : header_duration);
        /* media_time, track ts: AAC priming, or the video track's
         * first CTS (the reorder shift). Both fit the version-0
         * i32 by construction (priming is config-validated, the
         * first offset arrived as a nonnegative int32). */
        bw_u32(w, is_audio ? mux->audio_priming_samples
                           : mux->video_initial_offset_ticks);
        bw_u16(w, 1u); /* media_rate_integer: 1.0 */
        bw_u16(w, 0u); /* media_rate_fraction */
        bw_end_box(w, box);
        bw_end_box(w, edts);
    }

    {
        size_t mdia = bw_begin_box(w, "mdia");
        box = bw_begin_box(w, "mdhd");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, 0u);
        bw_u32(w, 0u);
        bw_u32(w, track_timescale);
        bw_u32(w, media_duration);
        bw_u16(w, 0x55c4u); /* language: und */
        bw_u16(w, 0u);
        bw_end_box(w, box);

        box = bw_begin_box(w, "hdlr");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, 0u); /* pre_defined */
        bw_tag(w, is_audio ? "soun" : "vide");
        bw_zeros(w, 12u);
        bw_bytes(w, is_audio ? "SoundHandler" : "VideoHandler",
                 13u); /* includes the NUL */
        bw_end_box(w, box);

        {
            size_t minf = bw_begin_box(w, "minf");
            if (!is_audio) {
                box = bw_begin_box(w, "vmhd");
                bw_full_header(w, 0u, 1u);
                bw_u16(w, 0u); /* graphicsmode: copy */
                bw_u16(w, 0u);
                bw_u16(w, 0u);
                bw_u16(w, 0u); /* opcolor[3] */
                bw_end_box(w, box);
            } else {
                box = bw_begin_box(w, "smhd");
                bw_full_header(w, 0u, 0u);
                bw_u16(w, 0u); /* balance: centre */
                bw_u16(w, 0u); /* reserved */
                bw_end_box(w, box);
            }

            box = bw_begin_box(w, "dinf");
            {
                size_t dref = bw_begin_box(w, "dref");
                bw_full_header(w, 0u, 0u);
                bw_u32(w, 1u);
                {
                    size_t url = bw_begin_box(w, "url ");
                    bw_full_header(w, 0u, 1u); /* self-contained */
                    bw_end_box(w, url);
                }
                bw_end_box(w, dref);
            }
            bw_end_box(w, box);

            if (fragmented)
                mux_write_stbl_frag(w, mux, is_audio);
            else
                mux_write_stbl(w, mux, is_audio, chunk_offset);
            bw_end_box(w, minf);
        }
        bw_end_box(w, mdia);
    }
    bw_end_box(w, trak);
}

/* mvex/trex for the fragmented moov: one trex per track with all
 * defaults zero — every trun in this muxer's fragments carries
 * explicit durations, sizes and flags, so the defaults are never
 * consulted (they exist because the format requires the box). */
static void mux_write_mvex(BoxWriter* w, const RinMediaMp4MuxV1* mux)
{
    size_t mvex = bw_begin_box(w, "mvex");
    size_t box;
    int track;
    for (track = 0; track < (mux->has_audio ? 2 : 1); ++track) {
        box = bw_begin_box(w, "trex");
        bw_full_header(w, 0u, 0u);
        bw_u32(w, track == 0 ? 1u : 2u); /* track_ID */
        bw_u32(w, 1u); /* default_sample_description_index */
        bw_u32(w, 0u); /* default_sample_duration */
        bw_u32(w, 0u); /* default_sample_size */
        bw_u32(w, 0u); /* default_sample_flags */
        bw_end_box(w, box);
    }
    bw_end_box(w, mvex);
}

static void mux_write_moov(BoxWriter* w, const RinMediaMp4MuxV1* mux,
                           uint64_t video_chunk_offset,
                           uint64_t audio_chunk_offset, int fragmented)
{
    size_t moov = bw_begin_box(w, "moov");
    size_t box;
    uint32_t duration = fragmented ? 0u : mux_movie_duration(mux);

    box = bw_begin_box(w, "mvhd");
    bw_full_header(w, 0u, 0u);
    bw_u32(w, 0u); /* creation_time */
    bw_u32(w, 0u); /* modification_time */
    bw_u32(w, mux->time_scale);
    bw_u32(w, duration);
    bw_u32(w, 0x00010000u); /* rate 1.0 */
    bw_u16(w, 0x0100u);     /* volume 1.0 */
    bw_u16(w, 0u);
    bw_zeros(w, 8u);
    bw_matrix(w);
    bw_zeros(w, 24u);                    /* pre_defined[6] */
    bw_u32(w, mux->has_audio ? 3u : 2u); /* next_track_ID */
    bw_end_box(w, box);

    mux_write_trak(w, mux, 0, video_chunk_offset, fragmented);
    if (mux->has_audio)
        mux_write_trak(w, mux, 1, audio_chunk_offset, fragmented);
    if (fragmented) mux_write_mvex(w, mux);
    bw_end_box(w, moov);
}

static int mux_finish_impl(RinMediaMp4MuxV1* mux,
                           const uint8_t* video_blob, size_t video_blob_size,
                           const uint8_t* audio_blob, size_t audio_blob_size,
                           uint8_t* output, size_t output_capacity,
                           size_t* bytes_written)
{
    BoxWriter w;
    size_t total;
    if (!bytes_written) return RIN_MEDIA_MP4_MUX_INVALID;
    *bytes_written = 0u;
    if (!mux || !mux->ready || mux->finished || mux->fragmented ||
        mux->sample_count == 0u ||
        !video_blob || video_blob_size != mux->total_sample_bytes ||
        mux->total_duration_ticks > UINT32_MAX ||
        mux_video_presented_ticks(mux) > UINT32_MAX ||
        mux->sps_size < 4u || mux->pps_size == 0u)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (mux->has_audio) {
        if (mux->audio_sample_count == 0u || !audio_blob ||
            audio_blob_size != mux->audio_total_sample_bytes ||
            mux->audio_total_duration_ticks > UINT32_MAX)
            return RIN_MEDIA_MP4_MUX_INVALID;
        /* Priming must leave at least one presented sample. */
        if (mux->audio_priming_samples != 0u &&
            (uint64_t)mux->audio_priming_samples >=
                mux->audio_total_duration_ticks)
            return RIN_MEDIA_MP4_MUX_INVALID;
    } else if (audio_blob_size != 0u) {
        return RIN_MEDIA_MP4_MUX_INVALID;
    }
    total = rin_media_mp4_mux_file_size(mux);
    if (total == 0u) return RIN_MEDIA_MP4_MUX_INVALID;
    if (!output || output_capacity < total) return RIN_MEDIA_MP4_MUX_OUTPUT_TOO_SMALL;

    w.out = output;
    w.capacity = total;
    w.pos = 0u;
    w.ok = 1;

    {
        size_t ftyp = bw_begin_box(&w, "ftyp");
        bw_tag(&w, "isom"); /* major_brand */
        bw_u32(&w, 0x00000200u); /* minor_version */
        bw_tag(&w, "isom");
        bw_tag(&w, "iso2");
        bw_tag(&w, "avc1");
        bw_tag(&w, "mp41");
        bw_end_box(&w, ftyp);
    }
    {
        size_t mdat = bw_begin_box(&w, "mdat");
        bw_bytes(&w, video_blob, video_blob_size);
        if (mux->has_audio) bw_bytes(&w, audio_blob, audio_blob_size);
        bw_end_box(&w, mdat);
    }
    /* One chunk per track: video samples start right after the mdat
     * header (ftyp 32 + 8), the audio chunk follows the video blob. */
    mux_write_moov(&w, mux, MUX_VIDEO_CHUNK_OFFSET,
                   MUX_VIDEO_CHUNK_OFFSET + (uint64_t)video_blob_size, 0);
    if (!w.ok || w.pos != total) return RIN_MEDIA_MP4_MUX_INVALID;

    mux->finished = 1u;
    *bytes_written = total;
    return RIN_MEDIA_MP4_MUX_OK;
}

int rin_media_mp4_mux_finish(RinMediaMp4MuxV1* mux,
                             const uint8_t* samples_blob,
                             size_t samples_blob_size, uint8_t* output,
                             size_t output_capacity, size_t* bytes_written)
{
    if (mux && mux->has_audio) {
        if (bytes_written) *bytes_written = 0u;
        return RIN_MEDIA_MP4_MUX_INVALID; /* use finish_av */
    }
    return mux_finish_impl(mux, samples_blob, samples_blob_size, NULL, 0u,
                           output, output_capacity, bytes_written);
}

int rin_media_mp4_mux_finish_av(RinMediaMp4MuxV1* mux,
                                const uint8_t* video_blob,
                                size_t video_blob_size,
                                const uint8_t* audio_blob,
                                size_t audio_blob_size, uint8_t* output,
                                size_t output_capacity,
                                size_t* bytes_written)
{
    return mux_finish_impl(mux, video_blob, video_blob_size, audio_blob,
                           audio_blob_size, output, output_capacity,
                           bytes_written);
}

/* --- Fragmented mode ---------------------------------------------------
 *
 * The fragmented writers below stream through the caller's write
 * callback; nothing is staged except the header, which is assembled
 * in a fixed stack buffer (bounded by the format maxima: SPS <= 512
 * and PPS <= 256 bytes, ASC <= 255 bytes, so the ftyp + moov header
 * is at most ~2.2 KB — the buffer is 3 KB and the BoxWriter capacity
 * checks fail safe if that bound is ever exceeded). */

#define MUX_FRAG_HEADER_CAPACITY 3072u

/* Exact byte size of a fragmented sample table (the same stsd as
 * the regular table, then empty stts/stsc/stsz/stco boxes). */
static size_t mux_stbl_frag_size(const RinMediaMp4MuxV1* mux,
                                 int is_audio)
{
    size_t entry_size;
    if (!is_audio) {
        /* avc1 entry (86) + avcC box + colr box (18), as in
         * mux_moov_size. */
        entry_size = 86u + (8u + mux_avcc_size(mux)) + 18u;
    } else {
        entry_size = 36u; /* AudioSampleEntry ('sowt') */
        if (mux->audio_codec == RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A)
            entry_size += mux_esds_size(mux);
    }
    return 8u /* stbl */ + (8u + 8u + entry_size) /* stsd */ +
           16u /* stts: no entries */ + 16u /* stsc: no entries */ +
           20u /* stsz: no entries */ + 16u /* stco: no entries */;
}

static size_t mux_trak_frag_size(const RinMediaMp4MuxV1* mux,
                                 int is_audio)
{
    const int has_elst =
        is_audio
            ? mux->audio_codec == RIN_MEDIA_MP4_MUX_AUDIO_CODEC_AAC_MP4A &&
                  mux->audio_priming_samples != 0u
            : mux->video_initial_offset_ticks != 0u;
    const size_t minf = 8u + (is_audio ? 16u : 20u) + 36u +
                        mux_stbl_frag_size(mux, is_audio);
    const size_t mdia = 8u + 32u + 45u + minf;
    return 8u + 92u + (has_elst ? 36u : 0u) + mdia;
}

static size_t mux_frag_header_size(const RinMediaMp4MuxV1* mux)
{
    size_t moov = 8u + 108u + mux_trak_frag_size(mux, 0);
    if (mux->has_audio) moov += mux_trak_frag_size(mux, 1);
    moov += 8u + (mux->has_audio ? 64u : 32u); /* mvex + trex boxes */
    return 36u /* ftyp */ + moov;
}

int rin_media_mp4_mux_frag_write_header(RinMediaMp4MuxV1* mux,
                                        RinMediaMp4MuxWriteFn write_fn,
                                        void* context)
{
    uint8_t header[MUX_FRAG_HEADER_CAPACITY];
    BoxWriter w;
    size_t expected;
    if (!mux || !mux->ready || mux->finished || !mux->fragmented ||
        mux->frag_header_written || !write_fn ||
        mux->sample_count == 0u || mux->sps_size < 4u ||
        mux->pps_size == 0u)
        return RIN_MEDIA_MP4_MUX_INVALID;
    expected = mux_frag_header_size(mux);
    if (expected > sizeof(header)) return RIN_MEDIA_MP4_MUX_INVALID;

    w.out = header;
    w.capacity = sizeof(header);
    w.pos = 0u;
    w.ok = 1;
    {
        size_t ftyp = bw_begin_box(&w, "ftyp");
        bw_tag(&w, "isom"); /* major_brand */
        bw_u32(&w, 0x00000200u); /* minor_version */
        bw_tag(&w, "isom");
        bw_tag(&w, "iso2");
        bw_tag(&w, "iso6"); /* movie fragments */
        bw_tag(&w, "avc1");
        bw_tag(&w, "mp41");
        bw_end_box(&w, ftyp);
    }
    mux_write_moov(&w, mux, 0u, 0u, 1);
    if (!w.ok || w.pos != expected) return RIN_MEDIA_MP4_MUX_INVALID;
    if (write_fn(context, header, w.pos) != RIN_MEDIA_MP4_MUX_OK)
        return RIN_MEDIA_MP4_MUX_WRITE_FAILED;
    mux->frag_header_written = 1u;
    return RIN_MEDIA_MP4_MUX_OK;
}

/* Callback byte writer for the fragment serialiser. Sizes are
 * computed in closed form before anything is emitted, so boxes are
 * written with their final sizes directly — no patching. */
typedef struct FragWriter {
    RinMediaMp4MuxWriteFn write_fn;
    void* context;
    int ok;
} FragWriter;

static void fw_bytes(FragWriter* w, const uint8_t* data, size_t size)
{
    if (!w->ok || size == 0u) return;
    if (w->write_fn(w->context, data, size) != RIN_MEDIA_MP4_MUX_OK)
        w->ok = 0;
}

static void fw_u8(FragWriter* w, uint8_t value) { fw_bytes(w, &value, 1u); }

static void fw_u16(FragWriter* w, uint16_t value)
{
    uint8_t b[2];
    b[0] = (uint8_t)(value >> 8);
    b[1] = (uint8_t)value;
    fw_bytes(w, b, sizeof(b));
}

static void fw_u32(FragWriter* w, uint32_t value)
{
    uint8_t b[4];
    b[0] = (uint8_t)(value >> 24);
    b[1] = (uint8_t)(value >> 16);
    b[2] = (uint8_t)(value >> 8);
    b[3] = (uint8_t)value;
    fw_bytes(w, b, sizeof(b));
}

static void fw_u64(FragWriter* w, uint64_t value)
{
    fw_u32(w, (uint32_t)(value >> 32));
    fw_u32(w, (uint32_t)value);
}

static void fw_tag(FragWriter* w, const char* tag)
{
    fw_bytes(w, (const uint8_t*)tag, 4u);
}

static void fw_full_header(FragWriter* w, uint8_t version,
                           uint32_t flags)
{
    fw_u8(w, version);
    fw_u8(w, (uint8_t)(flags >> 16));
    fw_u8(w, (uint8_t)(flags >> 8));
    fw_u8(w, (uint8_t)flags);
}

/* Size of one traf: header + tfhd + tfdt + trun (header, count,
 * data offset, and one duration/size/flags triple per sample,
 * plus a composition offset per sample when the trun declares
 * one — slice 35, video fragments with a nonzero offset only). */
static uint32_t mux_traf_size(uint32_t sample_count, int tfdt_v1,
                              int has_offsets)
{
    return 8u + 16u + (tfdt_v1 ? 20u : 16u) + 20u +
           (has_offsets ? 16u : 12u) * sample_count;
}

static void mux_write_traf(FragWriter* w, const RinMediaMp4MuxV1* mux,
                           int is_audio, uint32_t data_offset)
{
    const uint32_t count =
        is_audio ? mux->audio_sample_count : mux->sample_count;
    const uint64_t base = is_audio ? mux->frag_audio_total_ticks
                                   : mux->frag_video_total_ticks;
    const int tfdt_v1 = base > UINT32_MAX;
    const int has_offsets = !is_audio && mux_video_has_offsets(mux);
    uint32_t i;

    fw_u32(w, mux_traf_size(count, tfdt_v1, has_offsets));
    fw_tag(w, "traf");
    /* tfhd: default-base-is-moof, no optional fields — every
     * per-sample value is explicit in the trun below. */
    fw_u32(w, 16u);
    fw_tag(w, "tfhd");
    fw_full_header(w, 0u, 0x020000u);
    fw_u32(w, is_audio ? 2u : 1u);
    /* tfdt: the track's decode time at this fragment's first
     * sample — the sum of the track's durations over all previous
     * fragments, continuous across the whole stream. */
    fw_u32(w, tfdt_v1 ? 20u : 16u);
    fw_tag(w, "tfdt");
    fw_full_header(w, tfdt_v1 ? 1u : 0u, 0u);
    if (tfdt_v1)
        fw_u64(w, base);
    else
        fw_u32(w, (uint32_t)base);
    /* trun v0: data-offset (0x001) + per-sample duration (0x100),
     * size (0x200) and flags (0x400) = 0x701, plus composition
     * time offsets (0x800, slice 35) when this video fragment has
     * a nonzero one = 0xF01. Version 0 keeps the offsets unsigned,
     * which the add path guarantees; version 1 (signed) is never
     * needed. (Declaring 0x800 INSTEAD of 0x400 would reinterpret
     * the flags as offsets — same entry size, invisible to a
     * self-consistent parser, only a real reader catches it. The
     * field order within an entry is fixed by the format:
     * duration, size, flags, composition offset.) A fragment
     * whose offsets are all zero writes the pre-slice-35 0x701
     * trun byte for byte. */
    fw_u32(w, 20u + (has_offsets ? 16u : 12u) * count);
    fw_tag(w, "trun");
    fw_full_header(w, 0u, has_offsets ? 0x000F01u : 0x000701u);
    fw_u32(w, count);
    fw_u32(w, data_offset);
    for (i = 0u; i < count; ++i) {
        fw_u32(w, is_audio ? mux_audio_duration(mux, i)
                           : mux_video_duration(mux, i));
        fw_u32(w, is_audio ? mux_audio_size(mux, i)
                           : mux_video_size(mux, i));
        if (is_audio)
            fw_u32(w, 0x02000000u); /* sample_depends_on = 2: sync */
        else if (mux_video_keyframe(mux, i))
            fw_u32(w, 0x02000000u); /* keyframe */
        else
            fw_u32(w, 0x01010000u); /* depends_on = 1, non-sync set */
        if (has_offsets) fw_u32(w, mux_video_offset(mux, i));
    }
}

int rin_media_mp4_mux_frag_write_fragment(RinMediaMp4MuxV1* mux,
                                          const uint8_t* video_blob,
                                          size_t video_blob_size,
                                          const uint8_t* audio_blob,
                                          size_t audio_blob_size,
                                          RinMediaMp4MuxWriteFn write_fn,
                                          void* write_context,
                                          RinMediaMp4MuxSyncFn sync_fn,
                                          void* sync_context)
{
    FragWriter w;
    const int has_video = mux && mux->sample_count != 0u;
    const int has_audio_samples =
        mux && mux->has_audio && mux->audio_sample_count != 0u;
    uint32_t moof_size;
    uint64_t mdat_size;
    if (!mux || !mux->ready || mux->finished || !mux->fragmented ||
        !mux->frag_header_written || !write_fn)
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (video_blob_size != mux->total_sample_bytes ||
        (has_video && !video_blob))
        return RIN_MEDIA_MP4_MUX_INVALID;
    if (mux->has_audio) {
        if (audio_blob_size != mux->audio_total_sample_bytes ||
            (has_audio_samples && !audio_blob))
            return RIN_MEDIA_MP4_MUX_INVALID;
    } else if (audio_blob_size != 0u) {
        return RIN_MEDIA_MP4_MUX_INVALID;
    }
    if (!has_video && !has_audio_samples)
        return RIN_MEDIA_MP4_MUX_INVALID; /* nothing to flush */
    /* A fragment that carries video must start with a keyframe;
     * enforced, never silently produced (see the header contract). */
    if (has_video && !mux_video_keyframe(mux, 0))
        return RIN_MEDIA_MP4_MUX_UNSUPPORTED;
    mdat_size = 8ull + (uint64_t)video_blob_size +
                (uint64_t)audio_blob_size;
    if (mdat_size > UINT32_MAX) return RIN_MEDIA_MP4_MUX_INVALID;

    moof_size = 8u + 16u /* mfhd */;
    if (has_video)
        moof_size += mux_traf_size(
            mux->sample_count,
            mux->frag_video_total_ticks > UINT32_MAX,
            mux_video_has_offsets(mux));
    if (has_audio_samples)
        moof_size += mux_traf_size(
            mux->audio_sample_count,
            mux->frag_audio_total_ticks > UINT32_MAX, 0);

    w.write_fn = write_fn;
    w.context = write_context;
    w.ok = 1;
    fw_u32(&w, moof_size);
    fw_tag(&w, "moof");
    fw_u32(&w, 16u);
    fw_tag(&w, "mfhd");
    fw_full_header(&w, 0u, 0u);
    fw_u32(&w, mux->frag_sequence);
    if (has_video)
        mux_write_traf(&w, mux, 0, moof_size + 8u);
    if (has_audio_samples)
        mux_write_traf(&w, mux, 1,
                       (uint32_t)(moof_size + 8ull +
                                  (uint64_t)video_blob_size));
    fw_u32(&w, (uint32_t)mdat_size);
    fw_tag(&w, "mdat");
    if (has_video) fw_bytes(&w, video_blob, video_blob_size);
    if (has_audio_samples) fw_bytes(&w, audio_blob, audio_blob_size);
    if (!w.ok) return RIN_MEDIA_MP4_MUX_WRITE_FAILED;
    if (sync_fn &&
        sync_fn(sync_context) != RIN_MEDIA_MP4_MUX_OK)
        return RIN_MEDIA_MP4_MUX_WRITE_FAILED;

    /* Commit only on full success: fold this fragment's durations
     * into the stream totals and reset the per-fragment tables. */
    mux->frag_video_total_ticks += mux->total_duration_ticks;
    mux->frag_audio_total_ticks += mux->audio_total_duration_ticks;
    mux->total_duration_ticks = 0u;
    mux->audio_total_duration_ticks = 0u;
    mux->sample_count = 0u;
    mux->audio_sample_count = 0u;
    mux->total_sample_bytes = 0u;
    mux->audio_total_sample_bytes = 0u;
    mux->keyframe_count = 0u;
    mux->frag_sequence += 1u;
    mux->frag_count += 1u;
    return RIN_MEDIA_MP4_MUX_OK;
}

int rin_media_mp4_mux_frag_finish(RinMediaMp4MuxV1* mux)
{
    if (!mux || !mux->ready || mux->finished || !mux->fragmented ||
        !mux->frag_header_written || mux->sample_count != 0u ||
        mux->audio_sample_count != 0u)
        return RIN_MEDIA_MP4_MUX_INVALID;
    mux->finished = 1u;
    return RIN_MEDIA_MP4_MUX_OK;
}
