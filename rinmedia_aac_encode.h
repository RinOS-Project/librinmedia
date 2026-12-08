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
 *    or stereo (one channel_pair_element with a common window;
 *    mid/side stereo per scalefactor band, and intensity stereo
 *    in high-frequency bands as documented below), sample rates
 *    from the MPEG-4 sampling-frequency table (96000 .. 7350 Hz).
 *  - Window switching with the sine window shapes: the full
 *    window-sequence machinery (ONLY_LONG_SEQUENCE,
 *    LONG_START_SEQUENCE, EIGHT_SHORT_SEQUENCE, LONG_STOP_SEQUENCE)
 *    with 128-line short windows grouped in consecutive window
 *    pairs (four groups of two). A transient detector drives the
 *    automatic mode: the 2048-sample analysis segment is split
 *    into sixteen 128-sample blocks and an attack is declared
 *    when a block in the segment's second half carries more than
 *    eight times the running mean energy of the blocks before it,
 *    is above a -54 dBFS block-energy floor (so silence and steady
 *    content never trigger), and is followed by decay (the mean
 *    energy after it is less than half its own), which separates
 *    an isolated transient from a sustained onset. An attack while long makes
 *    the current frame a LONG_START (the following frame is then
 *    EIGHT_SHORT, as the standard's transition rules require);
 *    while short, a fresh attack holds EIGHT_SHORT, otherwise the
 *    encoder returns through LONG_STOP. The config's window_mode
 *    can instead force long windows only, or force the short
 *    machinery to cycle continuously (both intended for tests and
 *    diagnostics). The encoder has no lookahead: decisions use
 *    only the current frame and the overlap history, so the
 *    stream delay is unchanged (see below).
 *  - Bit reservoir: a frame's bit budget is the per-frame average
 *    (bitrate * 1024 / sample rate) plus the reservoir fullness.
 *    The reservoir starts empty, gains the average minus the
 *    actual frame size after every encoded frame, loses the same
 *    way on expensive frames, and is capped at the per-frame hard
 *    maximum (6144 bits per channel) minus the average -- so a
 *    single frame can never exceed 6144 bits per channel, the
 *    cumulative spend over any prefix of the stream never exceeds
 *    (frames * average + initial reservoir), and a decoder buffer
 *    dimensioned for the standard's per-channel maximum is always
 *    safe. Cheap content (silence, tones) therefore banks bits
 *    that a later dense burst can spend.
 *  - Temporal noise shaping (TNS): one filter per window (the
 *    single long window, or each of the eight short windows),
 *    spanning the scalefactor bands from the first band at or
 *    above 2 kHz up to the standard's per-rate TNS band limit
 *    (rin_aac_tns_max_bands_*). The filter is derived by
 *    Levinson-Durbin LPC analysis of the window's MDCT spectrum
 *    over that region (biased autocorrelation, maximum order 12
 *    for long windows and 7 for short windows -- the AAC-LC
 *    limits the reference decoder enforces), the reflection
 *    coefficients are quantized with the standard's 4-bit
 *    coefficient table (coef_res = 1, coef_compress = 0, upward
 *    direction), converted to direct form with the decoder's own
 *    step-up recursion, and applied to the spectrum as the FIR
 *    inverse of the decoder's all-pole synthesis filter BEFORE
 *    scalefactor allocation and quantization, so allocation sees
 *    the shaped spectrum and the TNS bits are charged to the
 *    frame budget (and the reservoir accounting) like any other
 *    bits. In automatic mode two gates decide, both documented
 *    with the implementation and derived from measurements: a
 *    frame-level gate considers shaping only for frames the
 *    unshaped allocation could not fit at the encoder's nominal
 *    quality within their budget (bit-constrained frames --
 *    steady tonal frames and dense frames at generous bitrates
 *    are never shaped, and measurably must not be), and a
 *    per-window gate accepts a filter only when its realized
 *    prediction gain -- the region's spectral energy before vs
 *    after the quantized filter, measured on the actual filtered
 *    output -- is neither too small (content LPC cannot predict,
 *    such as white noise, gains nothing) nor the signature of a
 *    lone resonator (an impulse's ripple spectrum fits an
 *    order 1-2 filter at very high gain; the decoder's inverse
 *    filter would ring across the frame, so a gain ceiling and
 *    a minimum order keep those off). The config's tns_mode can
 *    instead disable TNS entirely (the pre-TNS behaviour,
 *    bit-identical) or force it on whenever the analysis
 *    succeeds (tests and diagnostics). Stereo channels are
 *    shaped independently.
 *  - Mid/side stereo (channel pairs only): for each scalefactor
 *    band (each group/band pair of a short frame) the encoder
 *    may transmit M = (L + R) / 2 and S = (L - R) / 2 instead of
 *    L and R; the decoder reconstructs L = M + S, R = M - S.
 *    The pair always shares one window sequence (the common
 *    window this encoder writes), so M/S is structurally legal
 *    on every stereo frame and band. In automatic mode the
 *    decision is a cost comparison at the working allocation:
 *    the band's actual L/R spectral bit cost under the current
 *    frame plan against the M/S cost from analysing the M and S
 *    spectra with the same allocation at the same global offset
 *    (plus the per-band mask bit); M/S wins only when strictly
 *    cheaper, so uncorrelated content, whose M/S costs match
 *    its L/R costs, stays L/R. The decision runs on the
 *    TNS-shaped spectra when TNS engaged -- the decoder applies
 *    M/S reconstruction before its TNS synthesis filtering, so
 *    the shaping belongs to the L/R signals -- and the chosen
 *    bands then replace the spectra the final allocation sees.
 *    Bands coded with PNS in either channel are never M/S (the
 *    two tools are mutually exclusive per band; the decoder
 *    likewise skips M/S there). The mask is signalled with
 *    ms_mask_present 2 when every band below max_sfb uses M/S,
 *    1 with per-band bits otherwise, 0 when none does. The
 *    config's ms_mode can instead disable M/S entirely (the
 *    pre-MS behaviour, bit-identical) or force it on every
 *    legal band (tests and diagnostics).
 *  - Perceptual noise substitution (PNS): a scalefactor band
 *    judged noise-like may be transmitted as NOISE_HCB with a
 *    noise-energy value instead of spectral data; the decoder
 *    synthesises pseudo-random coefficients whose total band
 *    energy is 2^(nrg/2) in its spectral domain, which is
 *    2^(nrg/2 - 32) in this encoder's MDCT domain, so the
 *    transmitted value is nrg = round(2 * log2(band energy)
 *    + 64), clamped to the decoder's [-100, 155] range and to
 *    the noise chain's +-60 steps between consecutive PNS
 *    bands. The noise values form their own differential
 *    chain in the scalefactor data, independent of the regular
 *    chain: it starts at global_gain - 90, its first value is
 *    sent as a 9-bit preamble (value - 256), later values use
 *    the scalefactor Huffman code like regular differences.
 *    The eligibility criterion is the band's spectral flatness
 *    (geometric over arithmetic mean of its line magnitudes):
 *    measured on the harness signals, energy-bearing tonal
 *    bands sit at or below about 0.35 while white-noise bands
 *    measure about 0.70, and the threshold is 0.5 (bands
 *    narrower than 8 lines -- 4 for a short group, which pools
 *    two windows -- and bands at or below the allocation's
 *    peak gate are not eligible). Flatness alone is not
 *    sufficient in automatic mode: a smooth deterministic
 *    spectrum (the sawtooth pattern's harmonic bands) is also
 *    flat, so the automatic decision judges a band by its
 *    coded ENERGY error, the quantity substitution actually
 *    fixes: the coded form's reconstructed energy errs both
 *    ways (the scalefactor grid misjudges the level, and
 *    quantization noise adds its own energy -- at a coded
 *    band SNR of +1 dB the decoded band measures about
 *    +2.5 dB hot; white noise at 64 kbit/s per channel
 *    measures about +3 dB per band), while the substituted
 *    band's energy is exact by construction. A coded band is
 *    substituted in one of two zones: its waveform is
 *    already worse than the substitution itself (band SNR
 *    below -3 dB; a substituted band's sample error is
 *    exactly twice the band energy, a -3.01 dB band SNR, by
 *    construction), or its waveform is poor (SNR at most
 *    +1 dB) and its energy error exceeds
 *    AAC_PNS_ENERGY_ERR_DB (2 dB). Energy error alone does
 *    not suffice: at 128 kbit/s per channel many noise bands
 *    carry a ~1 dB energy bias while coded at +10 dB SNR,
 *    and substituting those measured a 6 dB sample-SNR loss
 *    for a 1 dB energy gain. The substitution must also
 *    free more spectral bits than its noise chain costs; a
 *    dropped band (a spectral hole, the worst energy error
 *    of all) frees nothing, so it is substituted only out
 *    of the frame's unspent headroom -- an earlier gate that
 *    substituted dropped bands unconditionally measured a
 *    2.6 dB loss on dual-mono tones at 64 kbit/s per
 *    channel, whose chain bits came out of the tonal bands'
 *    budget. For short groups a stationarity guard keeps a
 *    click -- flat-spectred, but concentrated in one window
 *    of its group -- from being smeared across both windows
 *    by the group's single shared noise value.
 *    PNS is decided per
 *    channel before M/S, and the two are mutually exclusive
 *    per band: an M/S decision never touches a band that is
 *    PNS in either channel. Bands that pass the flatness
 *    criterion are excluded from the TNS LPC analysis (their
 *    lines are zeroed in the analysis copy), so a noise band
 *    inside the TNS region does not steer the filter fit --
 *    unless the eligible bands carry more than half the
 *    region's energy, in which case the fit uses the full
 *    spectrum: a fit steered by the remaining sliver (and by
 *    the artificial edge at the first excluded band) measured
 *    as TNS silently switching itself off on a sawtooth
 *    pattern's onset frame. The
 *    config's pns_mode can instead disable PNS entirely (the
 *    pre-PNS behaviour, bit-identical) or substitute every
 *    flatness-passing band regardless of its coded quality
 *    (tests and diagnostics).
 *  - Intensity stereo (channel pairs only): in a band coded
 *    with INTENSITY_HCB (14) or INTENSITY_HCB2 (15) the right
 *    channel transmits no spectral data; the decoder rebuilds
 *    it from the left channel's dequantised spectrum as
 *    R = -/+ L * 2^(-pos/4) (book 14 negates, book 15 does
 *    not), where pos is the band's intensity position, carried
 *    on the right channel's own differential scalefactor chain
 *    (the is chain: anchored at 0, independent of the regular
 *    and noise chains, one Huffman-coded difference per
 *    intensity band in transmission order). The transmitted
 *    reference is the plain left spectrum -- the position is
 *    fitted to the pair, the reference is not rescaled. A band
 *    is eligible only above 6 kHz (its lower edge), when it is
 *    not M/S and not PNS in either channel, and when the left
 *    band is coded spectrally. In automatic mode the channels'
 *    band spectra must also be shape-correlated (|rho| >= 0.75
 *    between the two channels' spectra over the band: intensity
 *    discards the right band's shape, and the residual after
 *    the best scalar fit is E_R * (1 - rho^2)), and the
 *    position is the quantised scalar (0.25-exponent steps,
 *    clamped to +-60 and to +-60 steps from the previous
 *    intensity position, as the chain's Huffman code requires)
 *    minimising the band's decoded-domain reconstruction error
 *    against the working allocation's dequantised left spectrum.
 *    Candidate bands are then re-allocated exactly (the freed
 *    right-channel bits are respent by the frame's offset
 *    search) and the finished frame is kept only when its
 *    measured decoded-domain error -- the decoder's own
 *    reconstruction, intensity bands included -- is lower than
 *    the same frame without intensity; force mode skips that
 *    comparison. The stage runs after the allocation
 *    refinement, so the comparison is against the refined
 *    allocation the frame would otherwise ship, and a kept
 *    intensity frame is the re-allocated candidate itself (the
 *    refinement's per-band pricing does not carry an intensity
 *    band's effect on the partner channel, so it never runs on
 *    one). Intensity never combines with TNS on the same
 *    frame (the decoder applies the right channel's TNS
 *    synthesis to the intensity-rebuilt spectrum, a composition
 *    the per-channel shaping model does not price). The
 *    config's intensity_mode can instead
 *    disable it entirely (the pre-intensity behaviour,
 *    bit-identical) or force it on every eligible band (tests
 *    and diagnostics).
 *  - No pulse data, no gain control, no LTP.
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
 *  - Bit allocation is masking-threshold driven. Each
 *    scalefactor band's masking threshold is computed from the
 *    spectrum itself: the band energies are spread across
 *    neighbouring bands with a 0.30-per-band exponential decay
 *    (a band masks its neighbours, less with distance), a band
 *    masks itself at 2% of its energy (about -17 dB), and an
 *    absolute floor of (0.05)^2 energy per spectral line keeps
 *    near-silence masked at any level. A band's scalefactor is
 *    the band-peak target raised by the band's energy-to-mask
 *    ratio in scalefactor steps (1 step = 1.505 dB of noise
 *    energy), discounted by 0.35, weighted by the complement of
 *    the band's share of the frame energy, and capped at +6
 *    steps, so quantization noise tracks the masking threshold
 *    instead of a flat peak rule without starving the bands that
 *    carry the frame; the global offset bisection then respends
 *    the saved bits across the whole frame. The mask deliberately never drops a band
 *    on its own -- the MDCT leakage tail of a tonal signal sits
 *    below its masking curve yet carries real signal energy, so
 *    dropping stays with the pre-existing peak gate (bands more
 *    than 60 dB below the frame peak, or below an absolute
 *    floor). This is a deliberately simple, deterministic model
 *    -- band energies and a fixed spreading kernel, no tonality
 *    estimation -- not a full psychoacoustic model.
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

/* Window-sequence policy for RinMediaAacEncodeConfigV1.window_mode. */
enum {
    RIN_MEDIA_AAC_WINDOW_AUTO = 0,       /* transient detector */
    RIN_MEDIA_AAC_WINDOW_FORCE_LONG = 1, /* never switch to short */
    RIN_MEDIA_AAC_WINDOW_FORCE_SHORT = 2 /* cycle the short path */
};

/* TNS policy for RinMediaAacEncodeConfigV1.tns_mode. */
enum {
    RIN_MEDIA_AAC_TNS_AUTO = 0,     /* gated as documented above */
    RIN_MEDIA_AAC_TNS_OFF = 1,      /* never shape (pre-TNS behaviour) */
    RIN_MEDIA_AAC_TNS_FORCE_ON = 2  /* shape whenever analysis succeeds */
};

/* Mid/side stereo policy for RinMediaAacEncodeConfigV1.ms_mode. */
enum {
    RIN_MEDIA_AAC_MS_AUTO = 0,     /* per-band cost decision */
    RIN_MEDIA_AAC_MS_OFF = 1,      /* never use M/S (pre-MS behaviour) */
    RIN_MEDIA_AAC_MS_FORCE = 2     /* M/S on every legal band */
};

/* PNS policy for RinMediaAacEncodeConfigV1.pns_mode. */
enum {
    RIN_MEDIA_AAC_PNS_AUTO = 0,     /* flatness + coded-quality gates */
    RIN_MEDIA_AAC_PNS_OFF = 1,      /* never substitute (pre-PNS) */
    RIN_MEDIA_AAC_PNS_FORCE = 2     /* every flatness-passing band */
};

/* Intensity stereo policy for
 * RinMediaAacEncodeConfigV1.intensity_mode. */
enum {
    RIN_MEDIA_AAC_INTENSITY_AUTO = 0,  /* correlation gate +
                                          decoded-error choice */
    RIN_MEDIA_AAC_INTENSITY_OFF = 1,   /* never (pre-intensity) */
    RIN_MEDIA_AAC_INTENSITY_FORCE = 2  /* every eligible band */
};

typedef struct RinMediaAacEncodeConfigV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t reserved0;
    uint32_t sample_rate;         /* one of the 13 MPEG-4 rates */
    uint32_t channels;            /* 1 (mono) or 2 (stereo) */
    uint32_t bitrate_per_channel; /* bits/second; 0 = 64000 default */
    uint32_t window_mode;         /* RIN_MEDIA_AAC_WINDOW_*; 0 = auto */
    uint32_t tns_mode;            /* RIN_MEDIA_AAC_TNS_*; 0 = auto */
    uint32_t ms_mode;             /* RIN_MEDIA_AAC_MS_*; 0 = auto */
    uint32_t pns_mode;            /* RIN_MEDIA_AAC_PNS_*; 0 = auto */
    uint32_t intensity_mode;      /* RIN_MEDIA_AAC_INTENSITY_*;
                                     0 = auto */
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
    uint32_t prev_window_seq; /* window sequence of the last frame */
    uint32_t window_mode;     /* copied from the config at init */
    uint32_t reservoir_bits;  /* bit reservoir fullness, in bits */
    uint32_t tns_mode;        /* copied from the config at init */
    uint32_t ms_mode;         /* copied from the config at init */
    uint32_t pns_mode;        /* copied from the config at init */
    uint32_t intensity_mode;  /* copied from the config at init */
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
