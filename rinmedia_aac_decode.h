/* SPDX-License-Identifier: MIT */
#ifndef RIN_MEDIA_AAC_DECODE_H
#define RIN_MEDIA_AAC_DECODE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIN_MEDIA_AAC_DECODE_ABI_V1 1u
/* Original AAC-LC decoder for ISO/IEC 14496-3 Audio Object Type 2
 * (Low Complexity), written from the standard's structure as the
 * inverse of rinmedia_aac_encode. It decodes raw_data_block access
 * units (one call, one frame of 1024 samples per channel) configured
 * by an AudioSpecificConfig, or single ADTS frames whose headers are
 * parsed per frame. Output is interleaved signed-16 PCM.
 *
 * Supported subset (everything the librinmedia encoder emits, plus
 * the tools a general LC decoder meets in the wild):
 *   - single_channel_element, channel_pair_element (common window or
 *     per-channel ICS), lfe_channel_element (a regular individual
 *     channel stream, ICS info included; encoders in practice
 *     signal a long sine window), data_stream_element (skipped),
 *     program_config_element (a stream whose channel configuration
 *     comes only from a PCE is decoded: the layout is built from
 *     the PCE, which must be the block's first element),
 *     fill_element (skipped, including extension payloads), and
 *     the byte-aligned end element.
 *   - all window sequences (ONLY_LONG, LONG_START, EIGHT_SHORT with
 *     transmitted grouping, LONG_STOP), sine and Kaiser-Bessel
 *     derived window shapes as signalled, overlap-add across every
 *     sequence transition; exactly 1024 output samples per channel
 *     per frame. The transmitted window_shape governs the frame's
 *     right half and the NEXT frame's left half (the stream starts
 *     as if a sine shape preceded it); the Kaiser-Bessel windows
 *     are built from the standard's alpha (4 long / 6 short) by
 *     cumulative summation over the half-length base window.
 *   - section data with escape lengths, Huffman scalefactor data
 *     (differential chain from global_gain), spectral data for
 *     Huffman books 1-11 including unsigned books' sign bits and the
 *     book-11 escape sequence, pulse data, and TNS decoding
 *     (all-pole synthesis filtering with the transmitted reflection
 *     coefficients, per window, orders and directions as
 *     transmitted; the filter region is clamped by max_sfb and by
 *     the standard's per-rate TNS band limit -- lines above that
 *     limit are never shaped, even when the frame codes them).
 *   - joint stereo: MS decoding (ms_mask_present 0/1/2, standard
 *     semantics; a band is excluded only when either channel codes
 *     it as noise or intensity -- a zero band on either side still
 *     takes part, which is how an all-MS frame with a vanishing
 *     side channel is signalled), intensity stereo (positions
 *     decoded from their own differential chain starting at 0; the
 *     right channel is reconstructed from the left channel's
 *     dequantised spectrum scaled by 2^(-is_position/4), negated
 *     for INTENSITY_HCB -- the phase convention verified against
 *     the reference decoder on streams using each book), and PNS
 *     decoding. Known limitation, measured: intensity stereo as
 *     the reference encoder applies it to uncorrelated noise
 *     bands at low bitrate does not follow the rule above (nor
 *     any sign/MS-participation variant tried); correlated
 *     content -- the tool's perceptual purpose -- and every
 *     intensity stream with tonal content match the reference
 *     decoder. See the README's dated progress note.
 *
 * PNS realisation note: the standard leaves the noise sequence
 * implementation-defined. This decoder generates each noise band
 * from a deterministic 64-bit LCG (Knuth MMIX constants) seeded
 * from an FNV-1a-64 hash of the access unit's own bytes at every
 * raw-block start and advanced in element / band order, then
 * normalises the band's energy to exactly the transmitted
 * 2^(nrg/2) in the decoder spectral domain, per window for grouped
 * short windows. The same access unit therefore synthesises the
 * same noise in any stream position and after any reset, and a
 * whole stream decoded from a reset reproduces bit-identical
 * output; the noise itself intentionally does not match any other
 * decoder's.
 *
 * Explicit unsupported boundaries (a typed
 * RIN_MEDIA_AAC_DECODE_UNSUPPORTED, never a silent approximation):
 * audio object types other than LC (including SBR/PS signalling),
 * an explicit (non-table) sample rate in the ASC, coupling channel
 * elements (CCE), gain control data (an SSR tool; LC streams must
 * carry gain_control_data_present = 0), predictor data (a Main
 * profile tool), intensity stereo in a pair whose channels do not
 * share window sequence and grouping, ADTS frames carrying more
 * than one raw_data_block, and channel configurations above 7.1.
 * Reserved section codebook index 12 and other syntax violations
 * are RIN_MEDIA_AAC_DECODE_CORRUPT.
 *
 * Error recovery: each access unit is self-contained given the
 * configuration; the only state crossing frames is the IMDCT
 * overlap tail and the previous frame's window shape (TNS,
 * scalefactors and section data are per-frame). A frame that
 * fails with CORRUPT or UNSUPPORTED leaves the output span
 * untouched and resets every channel's overlap tail and
 * previous-shape state to silence/sine, so the next good frame is
 * synthesised against a silent tail (it decodes, but differs from
 * an uninterrupted decode) and the frame after it is bit-
 * identical to the uninterrupted decode again: a failure poisons
 * exactly one frame of overlap history. Raw blocks carry no
 * resynchronisation markers; a caller feeding a byte stream must
 * frame access units itself (or use ADTS).
 *
 * Transform normalisation: the encoder quantises with a 2^41
 * reference, so the standard's dequantisation lands spectral
 * values in a domain 2^16 above the encoder's forward MDCT
 * domain; the IMDCT below folds a 2^-15 into its (2/N) factor so
 * the pair is an exact inverse of the encoder's unnormalised
 * forward sum and full-scale input reconstructs at full scale
 * (the same end-to-end calibration the encoder documents against
 * the reference decoder).
 *
 * The decoder is allocation-free: tables, per-channel overlap and
 * work buffers live in caller-owned scratch sized by
 * rin_media_aac_decode_scratch_size(). Correctness is the goal;
 * the IMDCT is a direct O(N^2) evaluation over a shared cosine
 * table and the Huffman reader resolves codes by sorted-table
 * binary search. */
#define RIN_MEDIA_AAC_DECODE_MAX_CHANNELS 8u
#define RIN_MEDIA_AAC_DECODE_FRAME_SAMPLES 1024u

enum {
    RIN_MEDIA_AAC_DECODE_OK = 0,
    RIN_MEDIA_AAC_DECODE_INVALID = -1,     /* API misuse / bad config */
    RIN_MEDIA_AAC_DECODE_CORRUPT = -2,     /* bitstream violates the
                                            * syntax or the subset's
                                            * structural rules */
    RIN_MEDIA_AAC_DECODE_UNSUPPORTED = -3, /* well-formed stream using
                                            * a tool outside the
                                            * documented subset */
    RIN_MEDIA_AAC_DECODE_OUTPUT_TOO_SMALL = -4,
    RIN_MEDIA_AAC_DECODE_LIMIT = -5        /* internal geometry cap */
};

/* Decoder configuration: the AAC geometry is fixed by the standard
 * (1024 samples per frame, at most 8 channels), so the config only
 * carries the ABI discipline fields; reserved fields must be zero. */
typedef struct RinMediaAacDecodeConfigV1 {
    uint32_t struct_size;
    uint16_t abi_version; /* RIN_MEDIA_AAC_DECODE_ABI_V1 */
    uint16_t reserved0;
    uint32_t reserved1[2];
} RinMediaAacDecodeConfigV1;

/* Filled by every successful decode call. */
typedef struct RinMediaAacDecodedFrameV1 {
    uint32_t struct_size;
    uint32_t sample_rate;         /* Hz */
    uint32_t channels;            /* channels actually decoded */
    uint32_t samples_per_channel; /* always 1024 */
} RinMediaAacDecodedFrameV1;

typedef struct RinMediaAacDecoderV1 {
    uint32_t struct_size;
    void* state; /* caller scratch, see
                  * rin_media_aac_decode_scratch_size() */
    uint32_t abi_version;
    /* Stream description after a successful configure (and, for a
     * PCE-defined configuration, after the first decoded frame).
     * channels is 0 while a channel_configuration of 0 still waits
     * for its program config element. */
    uint32_t audio_object_type;
    uint32_t sampling_index;
    uint32_t sample_rate;
    uint32_t channel_configuration;
    uint32_t channels;
    uint32_t reserved[4];
} RinMediaAacDecoderV1;

/* Bytes of caller scratch the decoder needs for a valid config
 * (0 when the config is invalid). The size is independent of the
 * stream: the geometry caps above bound every buffer. */
size_t rin_media_aac_decode_scratch_size(
    const RinMediaAacDecodeConfigV1* config);
int rin_media_aac_decode_config_valid(
    const RinMediaAacDecodeConfigV1* config);
int rin_media_aac_decode_init(RinMediaAacDecoderV1* decoder,
                              void* scratch, size_t scratch_bytes,
                              const RinMediaAacDecodeConfigV1* config);

/* Configure from an AudioSpecificConfig byte string (the
 * DecoderSpecificInfo payload of an esds, or the bytes an ADTS
 * header implies). Only AOT 2 (LC) with a table sample rate and
 * channel_configuration 0..7 is accepted. Any previous stream
 * state is reset. */
int rin_media_aac_decode_configure_asc(RinMediaAacDecoderV1* decoder,
                                       const uint8_t* asc,
                                       size_t asc_bytes);

/* Configure for ADTS input: each frame's header then carries the
 * stream description; the first frame locks the sample rate,
 * channel configuration and channel count, and a later header that
 * disagrees is RIN_MEDIA_AAC_DECODE_CORRUPT. */
int rin_media_aac_decode_configure_adts(RinMediaAacDecoderV1* decoder);

/* Back to the post-configure state: overlap tails and the
 * previous-shape state cleared, and any ADTS lock or PCE layout
 * released. The configuration itself is kept. (The PNS sequence
 * needs no state: it is seeded from each access unit's own
 * bytes.) */
int rin_media_aac_decode_reset(RinMediaAacDecoderV1* decoder);

/* Decode one raw_data_block access unit into interleaved S16 PCM:
 * exactly 1024 samples per channel. out_capacity_bytes must cover
 * 1024 * channels * 2 bytes (for a PCE-defined configuration the
 * channel count is only known once the block's PCE is parsed; pass
 * capacity for RIN_MEDIA_AAC_DECODE_MAX_CHANNELS channels then).
 * On success *frame (when non-NULL) describes the frame and
 * *frame_size (when non-NULL) receives its byte count. Outputs are
 * failure-atomic: on any error the output span and *frame /
 * *frame_size are untouched. */
int rin_media_aac_decode_frame(RinMediaAacDecoderV1* decoder,
                               const uint8_t* data, size_t size,
                               int16_t* out, size_t out_capacity_bytes,
                               RinMediaAacDecodedFrameV1* frame,
                               size_t* frame_size);

/* Decode one ADTS frame (header included in data/size). Same
 * output contract as rin_media_aac_decode_frame(). */
int rin_media_aac_decode_adts_frame(RinMediaAacDecoderV1* decoder,
                                    const uint8_t* data, size_t size,
                                    int16_t* out,
                                    size_t out_capacity_bytes,
                                    RinMediaAacDecodedFrameV1* frame,
                                    size_t* frame_size);

#ifdef __cplusplus
}
#endif

#endif
