/* SPDX-License-Identifier: MIT */
#ifndef RIN_MEDIA_AAC_ENCODE_H
#define RIN_MEDIA_AAC_ENCODE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIN_MEDIA_AAC_ENCODE_ABI_V1 1u
#define RIN_MEDIA_AAC_ASC_MAX_BYTES 4u
#define RIN_MEDIA_AAC_FRAME_SAMPLES 1024u

/* Original AAC-LC encoder (ISO/IEC 14496-3), written from the
 * standard's structure. Implemented subset, stated plainly:
 *
 *  - AAC-LC (audio object type 2), mono (one single_channel_element)
 *    or stereo (one channel_pair_element with a common window; no
 *    mid/side or intensity stereo), sample rates from the MPEG-4
 *    sampling-frequency table (96000 .. 7350 Hz).
 *  - Long windows only (ONLY_LONG_SEQUENCE) with the sine window.
 *    There is no short-window switching: transients are coded with
 *    long windows, which smears quantization noise around the
 *    transient (pre-echo) instead of corrupting the signal; callers
 *    needing transient fidelity should treat this as a known limit.
 *  - No TNS, no PNS, no pulse data, no gain control, no LTP.
 *  - Spectral data uses the Huffman codebooks 1..11: each
 *    scalefactor band selects, per frame, the legal book with the
 *    lowest actual bit cost for its quantized values (the quad
 *    books 1..4 for magnitudes up to 1/2, the pair books 5..10 for
 *    magnitudes up to 4/7/12, book 11 with its escape sequences
 *    beyond that, to 4095); silent bands use codebook 0. Book
 *    selection is a bitrate optimisation, not a correctness
 *    requirement -- book 11 alone codes any coefficient pair, at
 *    some extra bits for small values -- but the small-value books
 *    are what let dense spectra fit a useful quantization inside
 *    the frame budget at all (see the README's measured SNRs).
 *  - Bit allocation is scalefactor-band energy based: each band's
 *    scalefactor targets a common peak quantized magnitude, bands
 *    whose peak is more than 60 dB below the frame peak (or below
 *    an absolute floor) are dropped, and a single global scalefactor
 *    offset is bisected so the frame fits the configured average
 *    bitrate. There is no bit reservoir: every frame independently
 *    fits the per-frame budget derived from the configured bitrate,
 *    and never exceeds 6144 bits per channel.
 *  - The encoder itself has no lookahead: input frame i (1024
 *    samples per channel) produces output frame i, using zero
 *    history before the first frame. Like every MDCT codec framed
 *    this way, the decoded output is delayed by one frame (1024
 *    samples) against the input: decoded frame 0 is the first input
 *    frame windowed against the zero history, and input frame i
 *    appears in decoded frame i + 1 (measured against the reference
 *    decoder; it added no further priming of its own). A stream of
 *    L samples therefore needs ceil(L / 1024) + 1 encoded frames --
 *    the last one zero-padded flush -- for the tail to appear in
 *    the decoded output, whose total length is frames * 1024.
 *
 * The Huffman and scalefactor-band tables are the standard's
 * normative constants (see rinmedia_aac_tables.h); no code or table
 * arrangement was taken from any existing AAC implementation.
 * Input is interleaved signed 16-bit PCM. The encoder performs no
 * allocation: all state lives in the caller's encoder struct and
 * scratch span. Output is failure-atomic: on error *bytes_written
 * is 0 and the encoder state (including the overlap history) is
 * unchanged, so the caller may retry with a larger output span. */
enum {
    RIN_MEDIA_AAC_ENCODE_OK = 0,
    RIN_MEDIA_AAC_ENCODE_INVALID = -1,
    RIN_MEDIA_AAC_ENCODE_UNSUPPORTED = -3,
    RIN_MEDIA_AAC_ENCODE_OUTPUT_TOO_SMALL = -4,
    RIN_MEDIA_AAC_ENCODE_LIMIT = -5
};

typedef struct RinMediaAacEncodeConfigV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t reserved0;
    uint32_t sample_rate;         /* one of the 13 MPEG-4 rates */
    uint32_t channels;            /* 1 (mono) or 2 (stereo) */
    uint32_t bitrate_per_channel; /* bits/second; 0 = 64000 default */
    uint32_t reserved1[4];
} RinMediaAacEncodeConfigV1;

typedef struct RinMediaAacEncoderV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t ready;
    uint32_t sample_rate;
    uint32_t channels;
    uint32_t sampling_index;
    uint32_t num_swb;
    uint32_t bitrate_per_channel;
    uint8_t* scratch;
    size_t scratch_bytes;
    double* cos_table;      /* 8192 entries, in scratch */
    double* overlap[2];     /* per channel, 1024 samples, in scratch */
    double* spectrum[2];    /* per channel, 1024 lines, in scratch */
    int16_t* quant[2];      /* per channel, 1024 values, in scratch */
    int32_t scalefactors[2][64];
    uint32_t reserved[4];
} RinMediaAacEncoderV1;

int rin_media_aac_encode_config_valid(
    const RinMediaAacEncodeConfigV1* config);

/* Bytes of caller-owned scratch the encoder needs for this config,
 * or 0 when the config is invalid. */
size_t rin_media_aac_encode_scratch_size(
    const RinMediaAacEncodeConfigV1* config);

int rin_media_aac_encode_init(
    RinMediaAacEncoderV1* encoder,
    const RinMediaAacEncodeConfigV1* config, uint8_t* scratch,
    size_t scratch_bytes);

/* The AudioSpecificConfig for this config (AAC-LC, no extensions),
 * written big-endian into output (at most RIN_MEDIA_AAC_ASC_MAX_BYTES
 * bytes). Returns the byte count (2 for every supported config) or a
 * negative status. The result parses with
 * rin_media_aac_config_inspect(). */
int rin_media_aac_encode_audio_specific_config(
    const RinMediaAacEncodeConfigV1* config, uint8_t* output,
    size_t output_capacity);

/* Encode one frame of 1024 interleaved S16 samples per channel as
 * one raw AAC access unit (a raw_data_block: one SCE or CPE plus an
 * END element, byte aligned). */
int rin_media_aac_encode_frame(
    RinMediaAacEncoderV1* encoder, const int16_t* pcm,
    uint8_t* output, size_t output_capacity, size_t* bytes_written);

/* Encode one frame as an ADTS packet (7-byte header, no CRC)
 * carrying the same raw access unit. */
int rin_media_aac_encode_adts_frame(
    RinMediaAacEncoderV1* encoder, const int16_t* pcm,
    uint8_t* output, size_t output_capacity, size_t* bytes_written);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_AAC_ENCODE_H */
