/* SPDX-License-Identifier: MIT */
#include "rinmedia_aac_encode.h"

#include <math.h>
#include <string.h>

#include "rinmedia_aac_tables.h"

/* Quantizer reference: the decoder reconstructs a coefficient as
 * sign(q) * |q|^(4/3) * 2^((sf - 100) / 4) under its IMDCT; this
 * constant folds that 2^-25 factor together with the gain of this
 * encoder's unnormalised MDCT against the decoder's IMDCT, so a
 * full-scale sine reconstructs at full scale. Calibrated per
 * channel against the reference decoder across rates, frequencies
 * and amplitudes (gain ratios agreed within 0.4%), the composite
 * is exactly 2^41; it is a normalisation constant of the transform
 * pair, not a per-signal tuning value. */
#define AAC_QUANT_REF 2199023255552.0 /* 2^41 */
#define AAC_TARGET_PEAK_Q 384.0
#define AAC_MAX_Q 4095
#define AAC_GATE_REL 0.0009765625 /* 2^-10 of the frame peak */
#define AAC_GATE_ABS 0.01
#define AAC_DELTA_MIN (-30)
#define AAC_DELTA_MAX 200

/* Masking model (see the header): exponential spreading of band
 * energies across neighbouring bands, a self-masking weight, an
 * absolute per-line energy floor, and the cap on the per-band
 * scalefactor raise the model may apply. */
#define AAC_SPREAD_DECAY 0.30
#define AAC_SELF_MASK 0.02
#define AAC_ATH_LINE_ENERGY 0.0025 /* (0.05)^2 per spectral line */
#define AAC_MASK_OFFSET_MAX 6
#define AAC_MASK_OFFSET_SCALE 0.35

/* Per-band masking thresholds from band energies:
 *   mask[b] = ATH * width[b] + SELF * E[b]
 *             + sum over j != b of E[j] * DECAY^|b-j|.
 * The neighbour sum is evaluated exactly with two linear
 * recurrences (the left and right partial sums of the exponential
 * kernel). widths are the band widths in spectral lines. */
static void compute_band_mask(const double* energy, const int* widths,
                              int nbands, double* mask)
{
    double left[64], right[64];
    int b;
    for (b = 0; b < nbands; ++b)
        left[b] = energy[b] +
            (b > 0 ? AAC_SPREAD_DECAY * left[b - 1] : 0.0);
    for (b = nbands - 1; b >= 0; --b)
        right[b] = energy[b] +
            (b + 1 < nbands ? AAC_SPREAD_DECAY * right[b + 1] : 0.0);
    for (b = 0; b < nbands; ++b)
        mask[b] = AAC_ATH_LINE_ENERGY * (double)widths[b] +
                  (left[b] + right[b] - 2.0 * energy[b]) +
                  AAC_SELF_MASK * energy[b];
}

/* Scalefactor raise for a coded band: the band's energy-to-mask
 * ratio expressed in scalefactor steps (one step scales the
 * quantization noise energy by 2^0.5, i.e. 1.505 dB), then
 * deliberately discounted: scaled by AAC_MASK_OFFSET_SCALE and
 * by (1 - share), the complement of the band's share of the
 * frame's total energy, and capped at AAC_MASK_OFFSET_MAX.
 * The share factor protects a band that IS the frame (a pure
 * tone's peak): its in-band noise is the frame's measured
 * fidelity, and the global offset bisection is already at its
 * floor for such cheap content, so a raise there could not be
 * bought back. The 0.35 discount is measured, not theoretical:
 * at full strength the redistribution measurably cost stationary
 * dense signals (white noise, the sawtooth pattern) about 1 dB
 * against the reservoir-only allocation, while the discounted
 * form keeps the transient and sweep gains and stays ahead of
 * the pre-masking baselines on every harness signal (see the
 * README's measured table). Bands at or below their mask get
 * no raise. */
static int mask_offset(double energy, double mask, double share)
{
    double steps;
    int off;
    if (energy <= mask) return 0;
    steps = 10.0 * log10(energy / mask) / 1.50515;
    off = (int)lrint(steps * (1.0 - share) * AAC_MASK_OFFSET_SCALE);
    if (off > AAC_MASK_OFFSET_MAX) off = AAC_MASK_OFFSET_MAX;
    if (off < 0) off = 0;
    return off;
}

static const uint32_t aac_rates[13] = {
    96000u, 88200u, 64000u, 48000u, 44100u, 32000u, 24000u,
    22050u, 16000u, 12000u, 11025u, 8000u, 7350u
};

static int rate_index(uint32_t sample_rate)
{
    int i;
    for (i = 0; i < 13; ++i)
        if (aac_rates[i] == sample_rate) return i;
    return -1;
}

int rin_media_aac_encode_config_valid(
    const RinMediaAacEncodeConfigV1* config)
{
    if (config == NULL || config->struct_size < sizeof(*config) ||
        config->abi_version != RIN_MEDIA_AAC_ENCODE_ABI_V1)
        return 0;
    if (rate_index(config->sample_rate) < 0) return 0;
    if (config->channels != 1u && config->channels != 2u) return 0;
    if (config->bitrate_per_channel != 0u &&
        (config->bitrate_per_channel < 6000u ||
         config->bitrate_per_channel > 288000u))
        return 0;
    if (config->window_mode > RIN_MEDIA_AAC_WINDOW_FORCE_SHORT)
        return 0;
    if (config->tns_mode > RIN_MEDIA_AAC_TNS_FORCE_ON)
        return 0;
    if (config->ms_mode > RIN_MEDIA_AAC_MS_FORCE)
        return 0;
    if (config->pns_mode > RIN_MEDIA_AAC_PNS_FORCE)
        return 0;
    if (config->intensity_mode > RIN_MEDIA_AAC_INTENSITY_FORCE)
        return 0;
    return 1;
}

static uint32_t effective_bitrate(const RinMediaAacEncodeConfigV1* config)
{
    return config->bitrate_per_channel != 0u ?
           config->bitrate_per_channel : 64000u;
}

/* Scratch layout: cosine table (8192 doubles), long window table
 * (2048 doubles), short window table (256 doubles), per channel
 * an analysis segment (2048 doubles), then per channel: overlap
 * (1024 doubles), spectrum (1024 doubles), quantized values
 * (1024 int16). */
#define AAC_COS_DOUBLES 8192u
#define AAC_WIN_DOUBLES 2048u
#define AAC_SWIN_DOUBLES 256u
#define AAC_SEG_DOUBLES 2048u
#define AAC_CHAN_DOUBLES 2048u
#define AAC_CHAN_Q_BYTES (1024u * sizeof(int16_t))

static size_t scratch_layout(uint32_t channels, size_t* cos_off,
                             size_t* win_off, size_t* swin_off,
                             size_t* seg_off, size_t* chan_off)
{
    size_t off = 0u;
    *cos_off = off;
    off += AAC_COS_DOUBLES * sizeof(double);
    *win_off = off;
    off += AAC_WIN_DOUBLES * sizeof(double);
    *swin_off = off;
    off += AAC_SWIN_DOUBLES * sizeof(double);
    *seg_off = off;
    off += (size_t)channels * AAC_SEG_DOUBLES * sizeof(double);
    *chan_off = off;
    off += (size_t)channels * (AAC_CHAN_DOUBLES * sizeof(double) +
                               AAC_CHAN_Q_BYTES);
    return off;
}

size_t rin_media_aac_encode_scratch_size(
    const RinMediaAacEncodeConfigV1* config)
{
    size_t a, b, c, d, e;
    if (!rin_media_aac_encode_config_valid(config)) return 0u;
    return scratch_layout(config->channels, &a, &b, &c, &d, &e);
}

int rin_media_aac_encode_init(
    RinMediaAacEncoderV1* encoder,
    const RinMediaAacEncodeConfigV1* config, uint8_t* scratch,
    size_t scratch_bytes)
{
    size_t cos_off, win_off, swin_off, seg_off, chan_off, need;
    uint32_t ch;
    int i;

    if (encoder == NULL || config == NULL || scratch == NULL)
        return RIN_MEDIA_AAC_ENCODE_INVALID;
    if (!rin_media_aac_encode_config_valid(config))
        return RIN_MEDIA_AAC_ENCODE_UNSUPPORTED;
    need = scratch_layout(config->channels, &cos_off, &win_off,
                          &swin_off, &seg_off, &chan_off);
    if (scratch_bytes < need) return RIN_MEDIA_AAC_ENCODE_LIMIT;

    memset(encoder, 0, sizeof(*encoder));
    encoder->struct_size = sizeof(*encoder);
    encoder->abi_version = RIN_MEDIA_AAC_ENCODE_ABI_V1;
    encoder->ready = 1u;
    encoder->sample_rate = config->sample_rate;
    encoder->channels = config->channels;
    encoder->sampling_index = (uint32_t)rate_index(config->sample_rate);
    encoder->num_swb =
        rin_aac_num_swb_1024[encoder->sampling_index];
    encoder->bitrate_per_channel = effective_bitrate(config);
    encoder->prev_window_seq = 0u; /* ONLY_LONG_SEQUENCE */
    encoder->window_mode = config->window_mode;
    encoder->tns_mode = config->tns_mode;
    encoder->ms_mode = config->ms_mode;
    encoder->pns_mode = config->pns_mode;
    encoder->intensity_mode = config->intensity_mode;
    encoder->scratch = scratch;
    encoder->scratch_bytes = scratch_bytes;
    encoder->cos_table = (double*)(scratch + cos_off);
    for (i = 0; i < (int)AAC_COS_DOUBLES; ++i)
        encoder->cos_table[i] =
            cos(2.0 * 3.14159265358979323846 * (double)i / 8192.0);
    {
        double* window = (double*)(scratch + win_off);
        for (i = 0; i < (int)AAC_WIN_DOUBLES; ++i)
            window[i] = sin(3.14159265358979323846 *
                            ((double)i + 0.5) / 2048.0);
    }
    {
        double* swindow = (double*)(scratch + swin_off);
        for (i = 0; i < (int)AAC_SWIN_DOUBLES; ++i)
            swindow[i] = sin(3.14159265358979323846 *
                             ((double)i + 0.5) / 256.0);
    }
    (void)seg_off;
    for (ch = 0u; ch < config->channels; ++ch) {
        uint8_t* base = scratch + chan_off +
            (size_t)ch * (AAC_CHAN_DOUBLES * sizeof(double) +
                          AAC_CHAN_Q_BYTES);
        encoder->overlap[ch] = (double*)base;
        encoder->spectrum[ch] = (double*)(base + 1024u * sizeof(double));
        encoder->quant[ch] =
            (int16_t*)(base + AAC_CHAN_DOUBLES * sizeof(double));
        memset(encoder->overlap[ch], 0, 1024u * sizeof(double));
    }
    return RIN_MEDIA_AAC_ENCODE_OK;
}

int rin_media_aac_encode_audio_specific_config(
    const RinMediaAacEncodeConfigV1* config, uint8_t* output,
    size_t output_capacity)
{
    int index;
    if (config == NULL || output == NULL ||
        !rin_media_aac_encode_config_valid(config))
        return RIN_MEDIA_AAC_ENCODE_INVALID;
    if (output_capacity < 2u) return RIN_MEDIA_AAC_ENCODE_LIMIT;
    index = rate_index(config->sample_rate);
    output[0] = (uint8_t)((2u << 3) | ((uint32_t)index >> 1));
    output[1] = (uint8_t)(((uint32_t)(index & 1) << 7) |
                          (config->channels << 3));
    return 2;
}

/* ---- bit writer (a NULL output span only counts bits) ---- */

typedef struct AacBitWriter {
    uint8_t* output;
    size_t capacity_bits;
    size_t bits;
} AacBitWriter;

static void bw_put(AacBitWriter* bw, uint32_t value, unsigned count)
{
    unsigned i;
    for (i = 0u; i < count; ++i) {
        size_t pos = bw->bits++;
        if (bw->output != NULL && pos < bw->capacity_bits) {
            uint8_t mask = (uint8_t)(0x80u >> (pos & 7u));
            if ((value >> (count - 1u - i)) & 1u)
                bw->output[pos >> 3] |= mask;
            else
                bw->output[pos >> 3] &= (uint8_t)~mask;
        }
    }
}

/* ---- analysis: MDCT, scalefactor choice, quantization, bit count */

/* Window sequences (ISO/IEC 14496-3 numbering). */
enum {
    AAC_SEQ_ONLY_LONG = 0,
    AAC_SEQ_LONG_START = 1,
    AAC_SEQ_EIGHT_SHORT = 2,
    AAC_SEQ_LONG_STOP = 3
};

/* Short windows are grouped in consecutive pairs: four groups of
 * two windows carry one section/scalefactor set per group. */
#define AAC_NUM_GROUPS 4
#define AAC_GROUP_LEN 2

static double* seg_ptr(const RinMediaAacEncoderV1* enc, uint32_t ch)
{
    size_t a, b, c, seg_off, e;
    (void)scratch_layout(enc->channels, &a, &b, &c, &seg_off, &e);
    return (double*)(enc->scratch + seg_off) +
           (size_t)ch * AAC_SEG_DOUBLES;
}

static const double* win_table(const RinMediaAacEncoderV1* enc)
{
    size_t a, win_off, c, d, e;
    (void)scratch_layout(enc->channels, &a, &win_off, &c, &d, &e);
    return (const double*)(enc->scratch + win_off);
}

static const double* swin_table(const RinMediaAacEncoderV1* enc)
{
    size_t a, b, swin_off, d, e;
    (void)scratch_layout(enc->channels, &a, &b, &swin_off, &d, &e);
    return (const double*)(enc->scratch + swin_off);
}

/* Build one channel's 2048-sample analysis segment: overlap
 * history followed by the current frame. */
static void build_segment(const RinMediaAacEncoderV1* enc,
                          const int16_t* pcm, uint32_t channels,
                          uint32_t ch, double* seg)
{
    int n;
    for (n = 0; n < 1024; ++n) seg[n] = enc->overlap[ch][n];
    for (n = 0; n < 1024; ++n)
        seg[1024 + n] =
            (double)pcm[(size_t)n * channels + ch] / 32768.0;
}

/* Window weight of sample n for a long-family sequence. The shapes
 * are the standard's: the start window keeps the long left slope,
 * is flat through sample 1471, follows the short right slope
 * (centred at 1536) and is zero to the segment end; the stop
 * window is the mirror image (short left slope centred at 512). */
static double long_window_weight(int seq, int n, const double* win,
                                 const double* swin)
{
    switch (seq) {
    case AAC_SEQ_LONG_START:
        if (n < 1024) return win[n];
        if (n < 1472) return 1.0;
        if (n < 1600) return swin[128 + (n - 1472)];
        return 0.0;
    case AAC_SEQ_LONG_STOP:
        if (n < 448) return 0.0;
        if (n < 576) return swin[n - 448];
        if (n < 1024) return 1.0;
        return win[n];
    default: /* AAC_SEQ_ONLY_LONG */
        return win[n];
    }
}

/* Forward MDCT over the 2048-sample windowed segment (previous
 * frame in the first half, current frame in the second):
 *   X[k] = sum_n z[n] cos((2 pi / 2048) (n + 512.5) (k + 0.5))
 * evaluated through an 8192-entry cosine table: the angle is
 * 2 pi * ((2n + 1025) (2k + 1) mod 8192) / 8192. The 512.5 phase
 * offset is the one the reference decoder's IMDCT inverts (a
 * 256.5 offset decodes with frame-rate amplitude wobble, verified
 * empirically during development). The window applied is the
 * sequence's shape (only-long, start or stop). */
static void compute_mdct_long(const RinMediaAacEncoderV1* enc,
                              const double* seg, int seq, double* spec)
{
    const double* window = win_table(enc);
    const double* swindow = swin_table(enc);
    double z[2048];
    int n, k;
    for (n = 0; n < 2048; ++n)
        z[n] = seg[n] * long_window_weight(seq, n, window, swindow);
    for (k = 0; k < 1024; ++k) {
        double sum = 0.0;
        uint32_t odd = (uint32_t)(2 * k + 1);
        for (n = 0; n < 2048; ++n) {
            uint32_t idx = (uint32_t)(((uint32_t)(2 * n + 1025)) * odd) &
                           8191u;
            sum += z[n] * enc->cos_table[idx];
        }
        spec[k] = sum;
    }
}

/* Short MDCT of one channel: eight 128-line transforms. Window w
 * starts at segment offset 448 + 128*w (the standard's short
 * window placement inside the 2048 segment) and uses the 256-point
 * sine window; the phase offset (n + 64.5) is the N=256 analogue
 * of the long transform's. Results land in window-major order:
 * window w's line k at index w*128 + k. */
static void compute_mdct_short(const RinMediaAacEncoderV1* enc,
                               const double* seg, double* spec)
{
    const double* swindow = swin_table(enc);
    int w, k;
    for (w = 0; w < 8; ++w) {
        const double* s = seg + 448 + 128 * w;
        for (k = 0; k < 128; ++k) {
            double sum = 0.0;
            uint32_t odd = (uint32_t)(2 * k + 1);
            int n;
            for (n = 0; n < 256; ++n) {
                uint32_t idx =
                    (uint32_t)(((uint32_t)(2 * n + 129)) * odd * 8u) &
                    8191u;
                sum += s[n] * swindow[n] * enc->cos_table[idx];
            }
            spec[w * 128 + k] = sum;
        }
    }
}

/* Transient detector (see the header for the full description).
 * The analysis segment is split into sixteen 128-sample blocks,
 * energies summed over channels; an attack is a block in the
 * segment's second half that
 *   - exceeds eight times the running mean energy of the blocks
 *     before it (steady periodic content varies by far less),
 *   - exceeds an absolute floor of 5.12e-4 (128 samples at 0.002
 *     RMS, about -54 dBFS), so silence and near-silence never
 *     trigger on numerical noise, and
 *   - is followed by decay: the mean energy of the blocks after
 *     it is less than half its own. The decay condition separates
 *     an isolated transient from a sustained onset (a signal
 *     starting from silence stays loud after its first loud
 *     block, so a stream onset or a level step is coded with long
 *     windows, whose pre-echo lands in the preceding silence
 *     where nothing masks the distinction in the measurements
 *     that matter -- and sustained content gains nothing from
 *     short windows). */
static int detect_attack(const double* seg0, const double* seg1,
                         uint32_t channels)
{
    double energy[16];
    double run_sum = 0.0;
    int b, n, j;

    for (b = 0; b < 16; ++b) {
        double e = 0.0;
        for (n = 0; n < 128; ++n) {
            double v = seg0[b * 128 + n];
            e += v * v;
            if (channels == 2u) {
                double w = seg1[b * 128 + n];
                e += w * w;
            }
        }
        energy[b] = e;
    }
    for (j = 0; j < 16; ++j) {
        if (j >= 8) {
            double mean = run_sum / (double)j;
            if (energy[j] > 8.0 * mean && energy[j] > 5.12e-4) {
                double after = 0.0;
                int m;
                if (j == 15) return 1;
                for (m = j + 1; m < 16; ++m) after += energy[m];
                after /= (double)(15 - j);
                if (after * 2.0 < energy[j]) return 1;
            }
        }
        run_sum += energy[j];
    }
    return 0;
}

/* Choose the next window sequence from the previous one, the
 * attack flag and the configured policy, following the standard's
 * legal transitions. */
static int choose_sequence(const RinMediaAacEncoderV1* enc, int attack)
{
    int prev = (int)enc->prev_window_seq;
    if (enc->window_mode == RIN_MEDIA_AAC_WINDOW_FORCE_LONG) {
        if (prev == AAC_SEQ_LONG_START) return AAC_SEQ_EIGHT_SHORT;
        if (prev == AAC_SEQ_EIGHT_SHORT) return AAC_SEQ_LONG_STOP;
        return AAC_SEQ_ONLY_LONG;
    }
    if (enc->window_mode == RIN_MEDIA_AAC_WINDOW_FORCE_SHORT) {
        if (prev == AAC_SEQ_LONG_START) return AAC_SEQ_EIGHT_SHORT;
        if (prev == AAC_SEQ_EIGHT_SHORT) return AAC_SEQ_EIGHT_SHORT;
        return AAC_SEQ_LONG_START;
    }
    /* Automatic: the detector drives the state machine. */
    if (prev == AAC_SEQ_LONG_START) return AAC_SEQ_EIGHT_SHORT;
    if (prev == AAC_SEQ_EIGHT_SHORT)
        return attack ? AAC_SEQ_EIGHT_SHORT : AAC_SEQ_LONG_STOP;
    return attack ? AAC_SEQ_LONG_START : AAC_SEQ_ONLY_LONG;
}

typedef struct AacChannelPlan {
    int is_short;        /* nonzero: EIGHT_SHORT_SEQUENCE plan */
    int32_t sf[64];      /* final scalefactor per band, -1 = zero band */
    int cb[64];          /* chosen spectral codebook per band, 0 = zero */
    int last_nonzero;    /* last band index with coefficients, or -1 */
    /* Short-window plan: one scalefactor/codebook per (group, band);
     * group g covers windows 2g and 2g+1. slast[g] is the last band
     * index with coefficients in group g, or -1. */
    int32_t ssf[AAC_NUM_GROUPS][16];
    int scb[AAC_NUM_GROUPS][16];
    int slast[AAC_NUM_GROUPS];
    size_t sf_bits;
    size_t spectral_bits;
    size_t tns_bits; /* TNS present bit + tns_data bits (set by caller) */
} AacChannelPlan;

/* PNS (perceptual noise substitution): a band transmitted with
 * this codebook carries no spectral data; the decoder fills it
 * with pseudo-random values normalised so the band's total
 * energy is 2^(nrg/2) in the decoder's spectral domain. */
#define AAC_NOISE_HCB 13
/* Intensity stereo codebooks: a band of the right channel coded
 * with one of these carries no spectral data; the decoder
 * rebuilds the band from the left channel's dequantised spectrum
 * scaled by 2^(-pos/4), where pos is the value this channel's
 * scalefactor chain carries for the band (the is chain, anchored
 * at 0 -- see sf_chain_bits). INTENSITY_HCB (14) negates the
 * partner spectrum (out of phase); INTENSITY_HCB2 (15) keeps
 * its sign. The convention is the decoder's own
 * (rinmedia_aac_decode.c, dequant_channel), which was pinned
 * against the reference decoder in slice 12. */
#define AAC_INTENSITY_HCB 14
#define AAC_INTENSITY_HCB2 15
/* Sentinel for "band is coded spectrally" in a PNS plan. The
 * legal noise values span [-100, 155], so -1000 cannot occur. */
#define AAC_PNS_NONE (-1000)
/* Noise-likeness threshold on a band's spectral flatness
 * (geometric / arithmetic mean of its line magnitudes).
 * Measured on the harness signals: energy-bearing tonal bands
 * sit at or below about 0.35 (1 kHz sine loud bands 0.30,
 * stereo pair 0.29, full-scale 300 Hz 0.34), white-noise bands
 * measure about 0.70. A smooth deterministic spectrum is also
 * flat (the sawtooth pattern's harmonic bands reach 0.99), so
 * in automatic mode flatness is only the eligibility gate --
 * the coded-quality check in decide_pns() makes the call. */
#define AAC_PNS_FLAT_MIN 0.5
/* Automatic mode judges a flat band by its coded ENERGY
 * error, the quantity PNS exists to fix: the decoder's noise
 * carries the band's exact energy, while the coded form's
 * reconstructed energy errs both ways (the scalefactor grid
 * misjudges the level, and quantization noise adds its own
 * energy on top -- at a coded band SNR of +1 dB the decoded
 * band measures about +2.5 dB hot, and a dropped band is a
 * spectral hole, the worst energy error of all). The
 * automatic decision substitutes a coded band in one of two
 * zones (see decide_pns): its waveform is already worse
 * than the substitution itself (band SNR below -3 dB, the
 * break-even of the substituted band's exact 2E sample
 * error), or its waveform is poor (SNR at most +1 dB) AND
 * its energy error exceeds this threshold. Energy error
 * alone is not sufficient: at 128 kbit/s per channel many
 * noise bands carry a ~1 dB energy bias while coded at
 * +10 dB SNR, and substituting those measured a 6 dB
 * sample-SNR loss for a 1 dB energy gain. The substitution
 * must also be bit-affordable: a coded band must free more
 * spectral bits than its noise chain costs, and a dropped
 * band -- which frees nothing -- may be substituted only
 * out of the frame's unspent headroom (an earlier gate that
 * substituted dropped bands unconditionally measured a
 * 2.6 dB loss on dual-mono tones at 64 kbit/s per channel,
 * whose chain bits came out of the tonal bands' budget).
 * For short groups an additional stationarity guard keeps
 * a click -- flat-spectred, but concentrated in one window
 * of its group -- from being smeared across both windows
 * by the group's single shared noise value. */
#define AAC_PNS_ENERGY_ERR_DB 2.0

/* Per-channel PNS decision for one frame: nrg[b] (long) or
 * snrg[g][b] (short) holds AAC_PNS_NONE for a spectral band or
 * the transmitted noise value for a substituted one. */
typedef struct AacPnsPlan {
    int any;
    int nrg[64];
    int snrg[AAC_NUM_GROUPS][16];
} AacPnsPlan;

/* Per-frame intensity stereo decision for a channel pair (the
 * plan is a property of the pair, not of one channel): for each
 * band the right channel may transmit an intensity position
 * instead of its spectrum. pos[b] (long) / spos[g][b] (short)
 * is the position the right channel's is chain carries; inv
 * selects INTENSITY_HCB (out of phase) over INTENSITY_HCB2.
 * Only bands with used / sused set are intensity bands. */
typedef struct AacIntensityPlan {
    int any;
    int32_t pos[64];
    uint8_t used[64];
    uint8_t inv[64];
    int32_t spos[AAC_NUM_GROUPS][16];
    uint8_t sused[AAC_NUM_GROUPS][16];
    uint8_t sinv[AAC_NUM_GROUPS][16];
} AacIntensityPlan;

/* Intensity eligibility floor: a band's lower edge must sit at
 * or above this frequency. Below it the ear localises by phase
 * and waveform, which intensity discards; above it localisation
 * is level-driven, which is exactly what the position carries.
 * 6 kHz sits in the range real encoders use for the tool and,
 * at the harness rates, keeps the decision clear of the bands
 * that carry the stereo image's tonal content. */
#define AAC_INTENSITY_MIN_FREQ 6000.0
/* Automatic-mode shape gate: the normalised correlation
 * between the two channels' band spectra must reach this
 * magnitude. The intensity residual after the best scalar fit
 * is E_R * (1 - rho^2), so 0.75 bounds the shape error at 44%
 * of the right band's energy before quantisation is priced in;
 * the decoded-error comparison of the finished frame (see
 * run_intensity_stage) is the final arbiter. */
#define AAC_INTENSITY_MIN_CORR 0.75

/* Per-channel flatness eligibility, computed from the raw
 * (pre-TNS) spectra: flat[b] / sflat[g][b] mark the bands that
 * pass the flatness, width and peak floors. Used by the TNS
 * analysis exclusion and by decide_pns(). */
typedef struct AacPnsElig {
    uint8_t flat[64];
    uint8_t sflat[AAC_NUM_GROUPS][16];
} AacPnsElig;

/* ------------------------------------------------------------------ */
/* Scalefactor chains: the global gain and the bit count of the
 * scalefactor data, shared verbatim by the analysis accounting
 * and the writer so the two can never drift apart. A frame's
 * bands carry three independent differential chains: regular
 * scalefactors (anchored at the global gain), noise values once
 * PNS exists (anchored at global gain - 90, the first one sent
 * as a 9-bit preamble, later ones Huffman-coded like regular
 * differences), and intensity positions once intensity stereo
 * exists (anchored at 0, Huffman-coded like regular
 * differences; only the right channel of a pair carries them). The global gain is the first spectral
 * band's scalefactor, shifted the minimum amount needed when
 * the first noise value could not otherwise be reached: the
 * first scalefactor difference must stay within the code's
 * +-60 range and the noise preamble (noise value - gain + 346)
 * must stay within its 9 bits [0, 511]; the two intervals
 * provably overlap because the first spectral value and the
 * first noise value differ by at most 355 + 90 in the worst
 * case, well inside their combined reach. With no spectral
 * band the gain anchors on the first noise value; with
 * neither, it is 0. */

static int plan_global_gain(const int32_t* sf, const int* cb, int n)
{
    int fs = -1, fn = -1, i;
    for (i = 0; i < n; ++i) {
        if (cb[i] == 0) continue;
        if (cb[i] == AAC_NOISE_HCB) { if (fn < 0) fn = i; }
        else if (cb[i] == AAC_INTENSITY_HCB ||
                 cb[i] == AAC_INTENSITY_HCB2) {
            /* Intensity positions ride their own chain (anchored
             * at 0), never the global gain. */
            continue;
        }
        else if (fs < 0) fs = i;
    }
    if (fs < 0 && fn < 0) return 0;
    if (fs < 0) {
        int gg = (int)sf[fn] + 90;
        if (gg < 0) gg = 0;
        if (gg > 255) gg = 255;
        return gg;
    }
    {
        int gg = (int)sf[fs];
        if (fn >= 0) {
            int lo = gg - 60, hi = gg + 60;
            int nlo = (int)sf[fn] - 165, nhi = (int)sf[fn] + 346;
            if (lo < nlo) lo = nlo;
            if (hi > nhi) hi = nhi;
            if (lo < 0) lo = 0;
            if (hi > 255) hi = 255;
            if (gg < lo) gg = lo;
            if (gg > hi) gg = hi;
        }
        return gg;
    }
}

static size_t sf_chain_bits(const int32_t* sf, const int* cb, int n,
                            int gg)
{
    size_t bits = 0u;
    int prev_sf = gg, prev_nrg = 0, noise_started = 0, prev_is = 0, i;
    for (i = 0; i < n; ++i) {
        if (cb[i] == 0) continue;
        if (cb[i] == AAC_NOISE_HCB) {
            if (!noise_started) {
                bits += 9u;
                noise_started = 1;
            } else {
                bits += rin_aac_sf_bits[sf[i] - prev_nrg + 60];
            }
            prev_nrg = (int)sf[i];
        } else if (cb[i] == AAC_INTENSITY_HCB ||
                   cb[i] == AAC_INTENSITY_HCB2) {
            bits += rin_aac_sf_bits[sf[i] - prev_is + 60];
            prev_is = (int)sf[i];
        } else {
            bits += rin_aac_sf_bits[sf[i] - prev_sf + 60];
            prev_sf = (int)sf[i];
        }
    }
    return bits;
}

static int plan_global_gain_short(const AacChannelPlan* plan)
{
    int32_t sf[AAC_NUM_GROUPS * 16];
    int cb[AAC_NUM_GROUPS * 16];
    int g, b, t = 0;
    for (g = 0; g < AAC_NUM_GROUPS; ++g)
        for (b = 0; b < 16; ++b) {
            sf[t] = plan->ssf[g][b];
            cb[t] = plan->scb[g][b];
            ++t;
        }
    return plan_global_gain(sf, cb, t);
}

static size_t sf_chain_bits_short(const AacChannelPlan* plan, int gg)
{
    int32_t sf[AAC_NUM_GROUPS * 16];
    int cb[AAC_NUM_GROUPS * 16];
    int g, b, t = 0;
    for (g = 0; g < AAC_NUM_GROUPS; ++g)
        for (b = 0; b < 16; ++b) {
            sf[t] = plan->ssf[g][b];
            cb[t] = plan->scb[g][b];
            ++t;
        }
    return sf_chain_bits(sf, cb, t, gg);
}


/* Spectral codebook descriptors for books 1..11. dim is the tuple
 * size (4 for the quad books 1..4, 2 for the pair books), maxval
 * the largest magnitude the book codes directly, range the index
 * radix (2 * maxval + 1 for the signed books 1, 2, 5, 6, whose
 * tuple index offsets each value by maxval; maxval + 1 for the
 * unsigned books, whose tuple index carries magnitudes and whose
 * nonzero coefficients carry one separate sign bit each). Book 11
 * additionally escapes magnitudes >= 16. */
typedef struct AacBook {
    const uint32_t* code;
    const uint8_t* bits;
    uint8_t dim;
    uint8_t is_unsigned;
    uint8_t maxval;
    uint8_t range;
} AacBook;

static const AacBook aac_books[12] = {
    { NULL, NULL, 0, 0, 0, 0 },
    { rin_aac_cb1_code, rin_aac_cb1_bits, 4, 0, 1, 3 },
    { rin_aac_cb2_code, rin_aac_cb2_bits, 4, 0, 1, 3 },
    { rin_aac_cb3_code, rin_aac_cb3_bits, 4, 1, 2, 3 },
    { rin_aac_cb4_code, rin_aac_cb4_bits, 4, 1, 2, 3 },
    { rin_aac_cb5_code, rin_aac_cb5_bits, 2, 0, 4, 9 },
    { rin_aac_cb6_code, rin_aac_cb6_bits, 2, 0, 4, 9 },
    { rin_aac_cb7_code, rin_aac_cb7_bits, 2, 1, 7, 8 },
    { rin_aac_cb8_code, rin_aac_cb8_bits, 2, 1, 7, 8 },
    { rin_aac_cb9_code, rin_aac_cb9_bits, 2, 1, 12, 13 },
    { rin_aac_cb10_code, rin_aac_cb10_bits, 2, 1, 12, 13 },
    { rin_aac_cb11_code, rin_aac_cb11_bits, 2, 1, 16, 17 }
};

/* Bit cost of one tuple under book `cb` (cb in 1..11), including
 * sign bits (unsigned books) and escape sequences (book 11). The
 * values are the band's quantized coefficients; legality (every
 * magnitude within the book's direct range, or book 11) is the
 * caller's responsibility. */
static size_t aac_tuple_bits(int cb, const int16_t* q)
{
    const AacBook* book = &aac_books[cb];
    uint32_t index = 0u;
    size_t bits;
    int j;
    for (j = 0; j < book->dim; ++j) {
        int v = q[j];
        int m = v < 0 ? -v : v;
        if (cb == 11) {
            if (m > 16) m = 16;
            index = index * book->range + (uint32_t)m;
        } else if (book->is_unsigned) {
            index = index * book->range + (uint32_t)m;
        } else {
            index = index * book->range + (uint32_t)(v + book->maxval);
        }
    }
    bits = book->bits[index];
    if (book->is_unsigned) {
        for (j = 0; j < book->dim; ++j)
            if (q[j] != 0) bits += 1u;
    }
    if (cb == 11) {
        for (j = 0; j < book->dim; ++j) {
            int m = q[j] < 0 ? -q[j] : q[j];
            if (m >= 16) {
                int e = 0;
                while ((1 << (e + 1)) <= m) ++e;
                bits += (size_t)(2 * e - 3);
            }
        }
    }
    return bits;
}

/* Cheapest legal spectral codebook for one scalefactor band of
 * quantized coefficients [start, end), and its bit cost. A book is
 * legal when the band's largest magnitude fits its direct range
 * (book 11 always qualifies) and the band width is a multiple of
 * the book's tuple size, so tuples never straddle a band boundary
 * (sections are runs of same-book bands and every band offset in
 * the 1024-line tables is a multiple of 4, so section-continuous
 * grouping and per-band grouping coincide). The comparison uses
 * the books' actual codeword lengths over the band's actual
 * values -- this is a real per-band cost minimisation over all
 * legal books, not a magnitude-only heuristic. */
static int aac_choose_book(const int16_t* quant, int start, int end,
                           size_t* cost_out)
{
    int max_magnitude = 0;
    int best_cb = 11;
    size_t best_cost = 0u;
    int cb, k;
    for (k = start; k < end; ++k) {
        int m = quant[k] < 0 ? -quant[k] : quant[k];
        if (m > max_magnitude) max_magnitude = m;
    }
    best_cost = (size_t)-1;
    for (cb = 1; cb <= 11; ++cb) {
        const AacBook* book = &aac_books[cb];
        size_t cost = 0u;
        if (cb != 11 && max_magnitude > book->maxval) continue;
        if ((end - start) % book->dim != 0) continue;
        for (k = start; k < end; k += book->dim)
            cost += aac_tuple_bits(cb, quant + k);
        if (cost < best_cost) {
            best_cb = cb;
            best_cost = cost;
        }
    }
    *cost_out = best_cost;
    return best_cb;
}

/* Cheapest legal codebook for one (group, band) of a short frame:
 * the same band in each window of the group, coded with the
 * group's shared book, so the cost sums the per-window segment
 * costs. ranges holds one [lo, hi) pair per window in the group;
 * every width is a multiple of 4 (see the short tables), so the
 * tuple-alignment argument of aac_choose_book applies per segment. */
static int aac_choose_book_multi(const int16_t* quant,
                                 const int (*ranges)[2], int nranges,
                                 size_t* cost_out)
{
    int max_magnitude = 0;
    int best_cb = 11;
    size_t best_cost = (size_t)-1;
    int cb, r, k;
    for (r = 0; r < nranges; ++r)
        for (k = ranges[r][0]; k < ranges[r][1]; ++k) {
            int m = quant[k] < 0 ? -quant[k] : quant[k];
            if (m > max_magnitude) max_magnitude = m;
        }
    for (cb = 1; cb <= 11; ++cb) {
        const AacBook* book = &aac_books[cb];
        size_t cost = 0u;
        if (cb != 11 && max_magnitude > book->maxval) continue;
        for (r = 0; r < nranges; ++r)
            for (k = ranges[r][0]; k < ranges[r][1]; k += book->dim)
                cost += aac_tuple_bits(cb, quant + k);
        if (cost < best_cost) {
            best_cb = cb;
            best_cost = cost;
        }
    }
    *cost_out = best_cost;
    return best_cb;
}

static int quantize_value(double x, double scale)
{
    double v = pow(fabs(x) * scale, 0.75);
    int q = (int)floor(v + 0.5);
    if (q > AAC_MAX_Q) q = AAC_MAX_Q;
    return x < 0.0 ? -q : q;
}

/* Build the plan for one channel at a global scalefactor offset.
 * Fills enc->quant[ch] and returns the section/sf/spectral bits via
 * the plan; section bits depend on the shared max_sfb and are
 * computed by the caller. */
static void analyse_channel(const RinMediaAacEncoderV1* enc,
                            uint32_t ch, int delta, double gate_abs,
                            const AacPnsPlan* pns,
                            const AacIntensityPlan* inten,
                            AacChannelPlan* plan)
{
    const uint16_t* swb =
        rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
            enc->sampling_index]];
    const double* spec = enc->spectrum[ch];
    int16_t* quant = enc->quant[ch];
    double frame_peak = 0.0;
    double gate;
    int32_t raw_sf[64];
    int nonzero[64];
    int pnsflag[64];
    int intflag[64];
    int b, k, i;

    plan->is_short = 0;

    for (k = 0; k < 1024; ++k)
        if (fabs(spec[k]) > frame_peak) frame_peak = fabs(spec[k]);
    gate = frame_peak * AAC_GATE_REL;
    if (gate < AAC_GATE_ABS) gate = AAC_GATE_ABS;
    /* A caller-supplied absolute gate floor (used for the
     * post-M/S hybrid allocation: the pair's shared peak, so a
     * near-silent side channel's leakage floor is treated as
     * silence rather than as that channel's content). Zero
     * disables it, which is every other caller's behaviour. */
    if (gate_abs > gate) gate = gate_abs;

    {
        double band_peak[64];
        double band_energy[64];
        double band_mask[64];
        double band_share[64];
        int widths[64];
        for (b = 0; b < (int)enc->num_swb; ++b) {
            double peak = 0.0;
            double energy = 0.0;
            for (k = swb[b]; k < swb[b + 1]; ++k) {
                double a = fabs(spec[k]);
                if (a > peak) peak = a;
                energy += spec[k] * spec[k];
            }
            band_peak[b] = peak;
            band_energy[b] = energy;
            widths[b] = swb[b + 1] - swb[b];
        }
        compute_band_mask(band_energy, widths, (int)enc->num_swb,
                          band_mask);
        {
            double total = 0.0;
            int bb;
            for (bb = 0; bb < (int)enc->num_swb; ++bb)
                total += band_energy[bb];
            if (total <= 0.0) total = 1.0;
            for (bb = 0; bb < (int)enc->num_swb; ++bb)
                band_share[bb] = band_energy[bb] / total;
        }
        for (b = 0; b < (int)enc->num_swb; ++b) {
            double peak = band_peak[b];
            double need;
            int32_t s;
            pnsflag[b] = (pns != NULL &&
                          pns->nrg[b] != AAC_PNS_NONE);
            intflag[b] = (inten != NULL && inten->used[b]);
            if (pnsflag[b]) {
                /* Substituted band: no spectral scalefactor is
                 * derived; the noise value replaces it below and
                 * the band stays out of the regular chain's
                 * pre-limiting passes, exactly as the decoder's
                 * independent noise chain treats it. */
                nonzero[b] = 0;
                raw_sf[b] = -1;
                continue;
            }
            if (intflag[b]) {
                /* Intensity band: this channel transmits no
                 * spectrum here; the position replaces the
                 * scalefactor below and the band stays out of
                 * the regular chain's pre-limiting passes,
                 * exactly as the decoder's independent is chain
                 * treats it. */
                nonzero[b] = 0;
                raw_sf[b] = -1;
                continue;
            }
            if (peak <= gate) {
                nonzero[b] = 0;
                raw_sf[b] = -1;
                continue;
            }
            nonzero[b] = 1;
            /* Scalefactor that puts the band peak at
             * AAC_TARGET_PEAK_Q, raised as needed so the peak
             * stays within AAC_MAX_Q, then raised further by the
             * masking offset so the band's quantization noise
             * tracks its masking threshold. (The mask never drops
             * a band on its own: tonal MDCT leakage sits below
             * the masking curve yet carries real signal energy,
             * so dropping is left to the peak gate above.) */
            need = 4.0 * log2(AAC_QUANT_REF * peak / 256.0);
            s = (int32_t)lrint(need);
            {
                double cap_need = 4.0 * log2(AAC_QUANT_REF * peak) -
                    (4.0 / 3.0) * log2((double)AAC_MAX_Q);
                int32_t cap_s = (int32_t)ceil(cap_need);
                if (cap_s > s) s = cap_s;
            }
            s += mask_offset(band_energy[b], band_mask[b],
                             band_share[b]);
            if (s < 0) s = 0;
            if (s > 255) s = 255;
            raw_sf[b] = s;
        }
    }

    /* Difference pre-limiting between scalefactors (|diff| <= 60
     * is a bitstream requirement), raise-only so the magnitude
     * caps stay valid: a backward pass lifts predecessors of
     * too-high bands, a forward pass lifts successors of too-low
     * bands. The forward repair pass during quantization below is
     * what guarantees the invariant for the transmitted set. */
    for (b = (int)enc->num_swb - 2; b >= 0; --b) {
        if (!nonzero[b]) continue;
        {
            int j = b + 1;
            while (j < (int)enc->num_swb && !nonzero[j]) ++j;
            if (j < (int)enc->num_swb && raw_sf[j] - raw_sf[b] > 60)
                raw_sf[b] = raw_sf[j] - 60;
        }
    }
    {
        int prev = -1;
        for (b = 0; b < (int)enc->num_swb; ++b) {
            if (!nonzero[b]) continue;
            if (prev >= 0 && raw_sf[b] < raw_sf[prev] - 60)
                raw_sf[b] = raw_sf[prev] - 60;
            prev = b;
        }
    }

    /* Quantize band by band in transmission order. Each band's
     * scalefactor is first clamped into [prev - 60, prev + 60]
     * against the previous *transmitted* band, then the band is
     * quantized with the clamped value (quantize_value clamps
     * magnitudes to AAC_MAX_Q, so lowering a scalefactor here can
     * never produce an unencodable coefficient); a band that
     * quantizes to all zeros drops out of the transmitted set and
     * the chain continues from the previous transmitted band.
     * This makes the transmitted differences valid by
     * construction. */
    plan->last_nonzero = -1;
    plan->sf_bits = 0u;
    plan->spectral_bits = 0u;
    for (b = 0; b < (int)enc->num_swb; ++b) {
        if (pnsflag[b]) {
            plan->sf[b] = pns->nrg[b];
            plan->cb[b] = AAC_NOISE_HCB;
            continue;
        }
        if (intflag[b]) {
            plan->sf[b] = inten->pos[b];
            plan->cb[b] = inten->inv[b] ? AAC_INTENSITY_HCB
                                        : AAC_INTENSITY_HCB2;
            continue;
        }
        if (!nonzero[b]) { plan->sf[b] = -1; plan->cb[b] = 0; continue; }
        plan->sf[b] = raw_sf[b] + delta;
        if (plan->sf[b] < 0) plan->sf[b] = 0;
        if (plan->sf[b] > 255) plan->sf[b] = 255;
    }
    {
        int prev_sf = -1;
        for (b = 0; b < (int)enc->num_swb; ++b) {
            int start = swb[b];
            int end = swb[b + 1];
            int any = 0;
            if (pnsflag[b]) {
                /* No spectral data: the decoder synthesises the
                 * band from the noise value alone. The band
                 * counts as transmitted (it bounds max_sfb) but
                 * never touches the regular scalefactor chain. */
                for (k = start; k < end; ++k) quant[k] = 0;
                plan->last_nonzero = b;
                continue;
            }
            if (intflag[b]) {
                /* No spectral data: the decoder rebuilds the
                 * band from the partner channel. The band counts
                 * as transmitted (it bounds max_sfb) but never
                 * touches the regular scalefactor chain. */
                for (k = start; k < end; ++k) quant[k] = 0;
                plan->last_nonzero = b;
                continue;
            }
            if (plan->sf[b] < 0) {
                for (k = start; k < end; ++k) quant[k] = 0;
                continue;
            }
            if (prev_sf >= 0) {
                if (plan->sf[b] > prev_sf + 60)
                    plan->sf[b] = prev_sf + 60;
                if (plan->sf[b] < prev_sf - 60)
                    plan->sf[b] = prev_sf - 60;
            }
            {
                double scale = AAC_QUANT_REF *
                    pow(2.0, -0.25 * (double)plan->sf[b]);
                for (k = start; k < end; ++k) {
                    quant[k] = (int16_t)quantize_value(spec[k], scale);
                    if (quant[k] != 0) any = 1;
                }
            }
            if (!any) {
                plan->sf[b] = -1;
                plan->cb[b] = 0;
                continue;
            }
            plan->last_nonzero = b;
            prev_sf = plan->sf[b];
            {
                size_t cost = 0u;
                plan->cb[b] = aac_choose_book(quant, start, end, &cost);
                plan->spectral_bits += cost;
            }
        }
    }
    /* The scalefactor bit count comes from the shared chain
     * accounting (global gain + both differential chains), the
     * same walk the writer performs. */
    plan->sf_bits = sf_chain_bits(
        plan->sf, plan->cb, (int)enc->num_swb,
        plan_global_gain(plan->sf, plan->cb, (int)enc->num_swb));
    (void)i;
}

/* Short-frame counterpart of analyse_channel: one scalefactor and
 * codebook per (group, band), the peak taken over the group's two
 * windows, the same target-peak scalefactor rule, the same
 * difference pre-limiting and clamp-by-construction quantization,
 * with the transmitted chain running in (group, band) order.
 * Spectrum and quant buffers use the window-major short layout
 * (window w's line k at w*128 + k). */
static void analyse_short(const RinMediaAacEncoderV1* enc, uint32_t ch,
                          int delta, double gate_abs,
                          const AacPnsPlan* pns,
                          const AacIntensityPlan* inten,
                          AacChannelPlan* plan)
{
    const uint32_t idx = enc->sampling_index;
    const uint16_t* swb =
        rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[idx]];
    const int nswb = rin_aac_num_swb_128[idx];
    const double* spec = enc->spectrum[ch];
    int16_t* quant = enc->quant[ch];
    double frame_peak = 0.0;
    double gate;
    int32_t raw_sf[AAC_NUM_GROUPS * 16];
    int nonzero[AAC_NUM_GROUPS * 16];
    int pnsflag[AAC_NUM_GROUPS * 16];
    int intflag[AAC_NUM_GROUPS * 16];
    int g, b, k, t;

    plan->is_short = 1;
    for (k = 0; k < 1024; ++k)
        if (fabs(spec[k]) > frame_peak) frame_peak = fabs(spec[k]);
    gate = frame_peak * AAC_GATE_REL;
    if (gate < AAC_GATE_ABS) gate = AAC_GATE_ABS;
    if (gate_abs > gate) gate = gate_abs;

    for (g = 0; g < AAC_NUM_GROUPS; ++g) {
        plan->slast[g] = -1;
        for (b = 0; b < 16; ++b) {
            plan->ssf[g][b] = -1;
            plan->scb[g][b] = 0;
        }
    }
    for (g = 0; g < AAC_NUM_GROUPS; ++g) {
        double band_peak[16];
        double band_energy[16];
        double band_mask[16];
        int widths[16];
        int w;
        for (b = 0; b < nswb; ++b) {
            double peak = 0.0;
            double energy = 0.0;
            for (w = 0; w < AAC_GROUP_LEN; ++w) {
                int base = (g * AAC_GROUP_LEN + w) * 128;
                for (k = swb[b]; k < swb[b + 1]; ++k) {
                    double a = fabs(spec[base + k]);
                    if (a > peak) peak = a;
                    energy += spec[base + k] * spec[base + k];
                }
            }
            band_peak[b] = peak;
            band_energy[b] = energy;
            widths[b] = swb[b + 1] - swb[b];
        }
        compute_band_mask(band_energy, widths, nswb, band_mask);
        {
            double total = 0.0;
            int bb;
            for (bb = 0; bb < nswb; ++bb) total += band_energy[bb];
            if (total <= 0.0) total = 1.0;
            for (b = 0; b < nswb; ++b) {
                int t = g * nswb + b;
                double peak = band_peak[b];
                double need;
                int32_t s;
                pnsflag[t] = (pns != NULL &&
                              pns->snrg[g][b] != AAC_PNS_NONE);
                intflag[t] = (inten != NULL && inten->sused[g][b]);
                if (pnsflag[t]) {
                    nonzero[t] = 0;
                    raw_sf[t] = -1;
                    continue;
                }
                if (intflag[t]) {
                    nonzero[t] = 0;
                    raw_sf[t] = -1;
                    continue;
                }
                if (peak <= gate) {
                    nonzero[t] = 0;
                    raw_sf[t] = -1;
                    continue;
                }
                nonzero[t] = 1;
                need = 4.0 * log2(AAC_QUANT_REF * peak / 256.0);
                s = (int32_t)lrint(need);
                {
                    double cap_need =
                        4.0 * log2(AAC_QUANT_REF * peak) -
                        (4.0 / 3.0) * log2((double)AAC_MAX_Q);
                    int32_t cap_s = (int32_t)ceil(cap_need);
                    if (cap_s > s) s = cap_s;
                }
                s += mask_offset(band_energy[b], band_mask[b],
                                 band_energy[b] / total);
                if (s < 0) s = 0;
                if (s > 255) s = 255;
                raw_sf[t] = s;
            }
        }
    }

    /* Difference pre-limiting in transmission order, as in
     * analyse_channel. */
    for (t = AAC_NUM_GROUPS * nswb - 2; t >= 0; --t) {
        if (!nonzero[t]) continue;
        {
            int j = t + 1;
            while (j < AAC_NUM_GROUPS * nswb && !nonzero[j]) ++j;
            if (j < AAC_NUM_GROUPS * nswb &&
                raw_sf[j] - raw_sf[t] > 60)
                raw_sf[t] = raw_sf[j] - 60;
        }
    }
    {
        int prev = -1;
        for (t = 0; t < AAC_NUM_GROUPS * nswb; ++t) {
            if (!nonzero[t]) continue;
            if (prev >= 0 && raw_sf[t] < raw_sf[prev] - 60)
                raw_sf[t] = raw_sf[prev] - 60;
            prev = t;
        }
    }

    plan->sf_bits = 0u;
    plan->spectral_bits = 0u;
    for (t = 0; t < AAC_NUM_GROUPS * nswb; ++t) {
        if (!nonzero[t]) continue;
        raw_sf[t] += delta;
        if (raw_sf[t] < 0) raw_sf[t] = 0;
        if (raw_sf[t] > 255) raw_sf[t] = 255;
    }
    {
        int prev_sf = -1;
        for (t = 0; t < AAC_NUM_GROUPS * nswb; ++t) {
            int gg = t / nswb;
            int bb = t % nswb;
            int ranges[AAC_GROUP_LEN][2];
            int any = 0;
            int w;
            for (w = 0; w < AAC_GROUP_LEN; ++w) {
                int base = (gg * AAC_GROUP_LEN + w) * 128;
                ranges[w][0] = base + swb[bb];
                ranges[w][1] = base + swb[bb + 1];
            }
            if (pnsflag[t]) {
                /* Substituted pair: no spectral data in either
                 * window; the noise value stands in the plan and
                 * the regular chain is untouched. */
                for (w = 0; w < AAC_GROUP_LEN; ++w)
                    for (k = ranges[w][0]; k < ranges[w][1]; ++k)
                        quant[k] = 0;
                plan->ssf[gg][bb] = pns->snrg[gg][bb];
                plan->scb[gg][bb] = AAC_NOISE_HCB;
                plan->slast[gg] = bb;
                continue;
            }
            if (intflag[t]) {
                /* Intensity pair: no spectral data in either
                 * window; the position stands in the plan and
                 * the regular chain is untouched. */
                for (w = 0; w < AAC_GROUP_LEN; ++w)
                    for (k = ranges[w][0]; k < ranges[w][1]; ++k)
                        quant[k] = 0;
                plan->ssf[gg][bb] = inten->spos[gg][bb];
                plan->scb[gg][bb] = inten->sinv[gg][bb]
                                        ? AAC_INTENSITY_HCB
                                        : AAC_INTENSITY_HCB2;
                plan->slast[gg] = bb;
                continue;
            }
            if (raw_sf[t] < 0) {
                for (w = 0; w < AAC_GROUP_LEN; ++w)
                    for (k = ranges[w][0]; k < ranges[w][1]; ++k)
                        quant[k] = 0;
                continue;
            }
            if (prev_sf >= 0) {
                if (raw_sf[t] > prev_sf + 60)
                    raw_sf[t] = prev_sf + 60;
                if (raw_sf[t] < prev_sf - 60)
                    raw_sf[t] = prev_sf - 60;
            }
            {
                double scale = AAC_QUANT_REF *
                    pow(2.0, -0.25 * (double)raw_sf[t]);
                for (w = 0; w < AAC_GROUP_LEN; ++w)
                    for (k = ranges[w][0]; k < ranges[w][1]; ++k) {
                        quant[k] =
                            (int16_t)quantize_value(spec[k], scale);
                        if (quant[k] != 0) any = 1;
                    }
            }
            if (!any) continue; /* ssf stays -1: pair drops out */
            plan->ssf[gg][bb] = raw_sf[t];
            plan->slast[gg] = bb;
            prev_sf = raw_sf[t];
            {
                size_t cost = 0u;
                plan->scb[gg][bb] = aac_choose_book_multi(
                    quant, (const int (*)[2])ranges, AAC_GROUP_LEN,
                    &cost);
                plan->spectral_bits += cost;
            }
        }
    }
    /* Scalefactor bits from the shared chain accounting, as in
     * analyse_channel. */
    plan->sf_bits = sf_chain_bits_short(
        plan, plan_global_gain_short(plan));
}

/* Section-data bits for one run-coded codebook array: 4 bits per
 * section plus len_bits per length chunk (runs longer than the
 * escape value are split into escape-sized chunks). Long sections
 * use 5-bit lengths with escape 31; short sections (one array per
 * group) use 3-bit lengths with escape 7. */
static size_t section_bits_for(const int* cbs, int max_sfb,
                               int len_bits, int esc)
{
    size_t bits = 0u;
    int b = 0;
    while (b < max_sfb) {
        int cb = cbs[b];
        int run = 1;
        while (b + run < max_sfb && cbs[b + run] == cb)
            ++run;
        bits += 4u + (size_t)len_bits * (size_t)(run / esc + 1);
        b += run;
    }
    return bits;
}

static size_t section_bits(const AacChannelPlan* plan, int max_sfb)
{
    if (!plan->is_short)
        return section_bits_for(plan->cb, max_sfb, 5, 31);
    {
        size_t bits = 0u;
        int g;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            bits += section_bits_for(plan->scb[g], max_sfb, 3, 7);
        return bits;
    }
}

/* The max_sfb a plan needs: at least 1 (an all-zero frame still
 * signals one band), else one past the last nonzero band (per
 * group for short frames, taking the largest group). */
static int plan_max_sfb(const AacChannelPlan* plan)
{
    int m = 1;
    if (!plan->is_short) {
        if (plan->last_nonzero + 1 > m) m = plan->last_nonzero + 1;
    } else {
        int g;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            if (plan->slast[g] + 1 > m) m = plan->slast[g] + 1;
    }
    return m;
}

/* ---- temporal noise shaping (TNS) ---- */

/* Maximum filter orders: the AAC-LC limits the reference decoder
 * enforces (12 for long windows, 7 for short windows). */
#define AAC_TNS_ORDER_LONG 12
#define AAC_TNS_ORDER_SHORT 7

/* Auto-mode gate, derived from the harness signals' measured
 * behaviour (see the README's TNS note). Two levels:
 *
 * Frame level (in encode_raw): the unshaped frame is analysed
 * first, and TNS is considered only when that analysis is
 * bit-constrained -- when the smallest scalefactor offset that
 * fits the budget is above the nominal operating point
 * (delta > 0: the frame cannot reach the encoder's per-band
 * target quantization within its budget). When bits are not
 * the binding constraint, shaping cannot help: it spends
 * coefficient bits and perturbs the allocation for nothing.
 * This one condition keeps TNS off every steady tonal signal
 * in the harness (their shaped leakage-skirt filters measurably
 * hurt, up to -6 dB on a 1760 Hz tone) and off dense spectra at
 * generous bitrates (the sawtooth pattern at 288 kbit/s per
 * channel measures worse shaped than unshaped). The pattern at
 * 64-128 kbit/s per channel is bit-constrained and passes this
 * gate -- but see the slice-16 addendum below: engagement
 * there turned out to hurt, which is why the gate no longer
 * makes the final call on long frames.
 *
 * Window level (in tns_one_window), on the actual quantized
 * filter:
 *  - the realized prediction gain (the region's spectral energy
 *    before vs after filtering) must reach AAC_TNS_GAIN_MIN_DB:
 *    content LPC cannot predict (white noise measures about
 *    0 dB) gains nothing and pays the coefficient bits;
 *  - it must not exceed AAC_TNS_GAIN_MAX_DB, and the chosen
 *    order must reach AAC_TNS_ORDER_MIN: an impulse's MDCT
 *    spectrum is a single cosine ripple, which LPC models with
 *    an order 1-2 filter at 17..32 dB gain -- a lone resonator
 *    whose inverse filter at the decoder rings across the
 *    frame (measured: forcing those on destroyed the click
 *    train, 17.2 -> 2.7 dB). The filters that measurably help
 *    model a spectral envelope, at orders 3-5 and gains up to
 *    about 18 dB.
 *
 * Slice 16 (2026-12-07) addendum: for AUTO long frames the gate
 * above is now only an admission test. Per-frame diagnosis on
 * the sawtooth pattern showed the realised gain is genuine
 * (18.1 dB, order 5) yet engagement still cost about 15 dB end
 * to end: the allocation's audibility gate is anchored to the
 * frame peak, which lives in the unshaped low bands, so after
 * whitening most of the TNS region's bands fall under the gate
 * and are dropped -- and a dropped band costs its full
 * original energy after the decoder's synthesis filter, error
 * no downstream stage can repair (the shaped-domain error
 * understates the decoded error by about 22 dB on those
 * frames). Whether the unshaped path's own dominant error is
 * repaired downstream (M/S budget concentration, allocation
 * refinement) is not predictable at the gate. So when a filter
 * engages on an AUTO long frame, encode_raw runs the full
 * allocation pipeline for BOTH the shaped and the unshaped
 * candidate and keeps the one with the lower decoded-domain
 * error (decoded_error_long: dequantise, undo the M/S
 * rotation, run the decoder's own inverse-TNS synthesis).
 * Short frames keep the gate's decision unchanged, and the
 * off / force-on modes are untouched. Measured effect: pattern
 * AUTO 25.24 -> 43.37 dB at 128 kbit/s per channel and
 * 22.34 -> 24.93 at 64 (TNS-off scores 43.37 / 25.31), with
 * the rates where shaping genuinely wins (pattern at 32-48k,
 * starved mono at 64k) keeping their shaped frames. */
#define AAC_TNS_GAIN_MIN_DB 2.5
#define AAC_TNS_GAIN_MAX_DB 20.0
#define AAC_TNS_ORDER_MIN 3

/* One TNS filter: a length in scalefactor bands and quantized
 * reflection-coefficient indices (into rin_aac_tns_coef_4). */
typedef struct AacTnsFilterPlan {
    int length;
    int order; /* 0 = no filter on this window */
    int idx[AAC_TNS_ORDER_LONG];
} AacTnsFilterPlan;

/* Per-channel TNS plan for one frame: one filter slot per window
 * (long frames use slot 0 only). bits counts the tns_data_present
 * bit plus, when present, the whole tns_data payload. */
typedef struct AacTnsPlan {
    int present;
    AacTnsFilterPlan win[8];
    size_t bits;
} AacTnsPlan;

/* First scalefactor band whose lower edge is at or above 2 kHz:
 * swb[b] * rate >= 2000 Hz * (2 * nlines). Returns num_swb when
 * no band qualifies. */
static int tns_start_band(const uint16_t* swb, int num_swb,
                          int nlines, uint32_t rate)
{
    int b;
    for (b = 0; b < num_swb; ++b)
        if ((uint64_t)swb[b] * (uint64_t)rate >=
            4000ull * (uint64_t)nlines)
            return b;
    return num_swb;
}

/* Levinson-Durbin on the biased autocorrelation of spec[0..n).
 * Fills rc[0..max_order) with the reflection coefficients (the
 * convention in which the direct form is built by the step-up
 * a_j <- a_j + rc * a_{m-j}, rc_1 = -r[1]/r[0]) and err[i] with
 * the residual energy after order i + 1. Returns the usable order
 * (max_order, or less when the recursion degenerates: a
 * coefficient magnitude >= 1 truncates the order there), or 0
 * when the region is silent. */
static int tns_levinson(const double* spec, int n, int max_order,
                        double* rc, double* err)
{
    double r[AAC_TNS_ORDER_LONG + 1];
    double a[AAC_TNS_ORDER_LONG];
    double e;
    int i, j, m;
    for (i = 0; i <= max_order; ++i) {
        double s = 0.0;
        for (j = 0; j + i < n; ++j) s += spec[j] * spec[j + i];
        r[i] = s;
    }
    if (r[0] <= 0.0) return 0;
    e = r[0];
    for (i = 0; i < max_order; ++i) a[i] = 0.0;
    for (m = 1; m <= max_order; ++m) {
        double acc = r[m];
        double k, anew[AAC_TNS_ORDER_LONG];
        for (j = 1; j < m; ++j) acc += a[j - 1] * r[m - j];
        k = -acc / e;
        if (!(k > -1.0 && k < 1.0)) return m - 1;
        rc[m - 1] = k;
        for (j = 1; j < m; ++j)
            anew[j - 1] = a[j - 1] + k * a[m - j - 1];
        anew[m - 1] = k;
        for (j = 0; j < m; ++j) a[j] = anew[j];
        e *= 1.0 - k * k;
        if (!(e > 0.0)) return m - 1;
        err[m - 1] = e;
    }
    return max_order;
}

/* Quantize a reflection value to the nearest entry of the
 * standard's 4-bit coefficient table; returns the index. Every
 * table entry satisfies |k| < 1, so quantized filters are stable
 * by construction. */
static int tns_quantize(double v)
{
    int best = 0, i;
    double bd = 0.0;
    for (i = 0; i < 16; ++i) {
        double d = fabs(v - rin_aac_tns_coef_4[i]);
        if (i == 0 || d < bd) { bd = d; best = i; }
    }
    return best;
}

/* Build the direct-form filter coefficients from the quantized
 * reflection values with the reference decoder's own step-up
 * recursion (its compute_lpc_coefs with normalization off): the
 * step multiplier at order step i is the negated reflection value,
 * and the in-place pair update reads both partners before writing
 * either. The transmitted value for reflection coefficient rc is
 * therefore the quantization of -rc, as tns_one_window does. */
static void tns_step_up(const double* par, int order, double* lpc)
{
    int i, j;
    for (i = 0; i < order; ++i) lpc[i] = 0.0;
    for (i = 0; i < order; ++i) {
        double r = -par[i];
        lpc[i] = r;
        for (j = 0; j < (i + 1) / 2; ++j) {
            double f = lpc[j];
            double b = lpc[i - 1 - j];
            lpc[j] = f + r * b;
            lpc[i - 1 - j] = b + r * f;
        }
    }
}

/* Analyse one window's spectrum region spec[start..end) and, when
 * the gate passes, replace it with the TNS-filtered spectrum (the
 * FIR inverse of the decoder's all-pole synthesis filter, applied
 * with the original coefficients as its state, exactly mirroring
 * the decoder's in-region zero-state recursion). Fills filt and
 * returns the filter's tns_data bits beyond the per-window n_filt
 * field, or 0 (spectrum untouched) when the window is not shaped.
 * length_bands is the transmitted filter length (num_swb minus the
 * region's start band): the decoder anchors the region at the top
 * of the band table, so this places its start at start. */
static size_t tns_one_window(const RinMediaAacEncoderV1* enc,
                             double* spec, const double* aspec,
                             int start, int end,
                             int max_order, int length_bands,
                             AacTnsFilterPlan* filt, int is_short)
{
    double rc[AAC_TNS_ORDER_LONG];
    double err[AAC_TNS_ORDER_LONG];
    double par[AAC_TNS_ORDER_LONG];
    double lpc[AAC_TNS_ORDER_LONG];
    double tmp[1024];
    double ein = 0.0, eout = 0.0;
    int usable, order, i, m;
    int n = end - start;

    filt->length = length_bands;
    filt->order = 0;
    if (n < 24) return 0u;
    /* The LPC fit runs on aspec, which may have PNS-eligible
     * bands zeroed (they are noise, not signal structure); the
     * filtering itself and the realized-gain measurement use the
     * real spectrum, and the decoder's synthesis filter spans
     * the whole region contiguously, PNS bands included. */
    usable = tns_levinson(aspec + start, n, max_order, rc, err);
    if (usable <= 0) return 0u;

    /* Order: the smallest whose residual energy is within about
     * 0.75 dB of the full-order residual (higher orders cost four
     * bits each and buy nothing once the residual flattens). */
    order = usable;
    for (i = 0; i < usable; ++i) {
        if (err[i] <= 1.19 * err[usable - 1]) { order = i + 1; break; }
    }

    /* Quantize -rc (see tns_step_up) and build the filter. */
    for (i = 0; i < order; ++i) {
        filt->idx[i] = tns_quantize(-rc[i]);
        par[i] = rin_aac_tns_coef_4[filt->idx[i]];
    }
    tns_step_up(par, order, lpc);

    /* Filter into tmp, measuring the realized prediction gain of
     * the actual quantized filter on this window's spectrum. */
    for (m = 0; m < n; ++m) {
        double v = spec[start + m];
        int up = m < order ? m : order;
        int j;
        ein += v * v;
        for (j = 1; j <= up; ++j) v += lpc[j - 1] * spec[start + m - j];
        tmp[m] = v;
        eout += v * v;
    }
    {
        double gain_db;
        if (!(ein > 0.0) || !(eout > 0.0)) return 0u;
        gain_db = 10.0 * log10(ein / eout);
        if (enc->tns_mode == RIN_MEDIA_AAC_TNS_AUTO &&
            (gain_db < AAC_TNS_GAIN_MIN_DB ||
             gain_db > AAC_TNS_GAIN_MAX_DB ||
             order < AAC_TNS_ORDER_MIN))
            return 0u;
    }
    for (m = 0; m < n; ++m) spec[start + m] = tmp[m];
    filt->order = order;
    /* coef_res bit + length + order + direction + compress +
     * order 4-bit coefficients. */
    return (size_t)(1 + (is_short ? 4 + 3 : 6 + 5) + 1 + 1 +
                    4 * order);
}

/* Build one channel's TNS plan for this frame and shape its
 * spectrum in place. The region per window runs from the first
 * band at or above 2 kHz to the standard's per-rate TNS band
 * limit; the decoder clamps its region by the transmitted
 * max_sfb, which can only narrow the region from the top, where
 * the shaped bands are exactly the ones allocation may still
 * drop -- the filters are exact inverses on the intersection. */
static void tns_plan_channel(const RinMediaAacEncoderV1* enc,
                             uint32_t ch, int is_short,
                             const AacPnsElig* excl,
                             AacTnsPlan* plan)
{
    double* spec = enc->spectrum[ch];
    int w;
    plan->present = 0;
    plan->bits = 1u; /* tns_data_present = 0 */
    for (w = 0; w < 8; ++w) {
        plan->win[w].length = 0;
        plan->win[w].order = 0;
    }
    if (enc->tns_mode == RIN_MEDIA_AAC_TNS_OFF) return;
    if (!is_short) {
        const uint16_t* swb =
            rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                enc->sampling_index]];
        int nswb = (int)enc->num_swb;
        int top = rin_aac_tns_max_bands_1024[enc->sampling_index];
        int b0;
        size_t extra;
        if (top > nswb) top = nswb;
        b0 = tns_start_band(swb, nswb, 1024, enc->sample_rate);
        if (b0 >= top) return;
        {
            double masked[1024];
            const double* aspec = spec;
            if (excl != NULL) {
                /* Exclusion guard: the masked copy serves the
                 * fit only when the excluded bands carry at
                 * most half the region's energy. Beyond that
                 * the fit would be steered by the remaining
                 * sliver (and by the artificial edge at the
                 * first excluded band) -- measured on the
                 * sawtooth pattern's onset frame, where nearly
                 * every band is flatness-eligible and the
                 * exclusion silently disabled TNS altogether. */
                double etot = 0.0, eex = 0.0;
                int b, k;
                for (k = 0; k < 1024; ++k) masked[k] = spec[k];
                for (b = 0; b < nswb; ++b) {
                    if (!excl->flat[b]) continue;
                    for (k = swb[b]; k < swb[b + 1]; ++k)
                        masked[k] = 0.0;
                }
                for (k = swb[b0]; k < swb[top]; ++k)
                    etot += spec[k] * spec[k];
                for (b = b0; b < top; ++b) {
                    if (!excl->flat[b]) continue;
                    for (k = swb[b]; k < swb[b + 1]; ++k)
                        eex += spec[k] * spec[k];
                }
                if (etot > 0.0 && eex <= 0.5 * etot)
                    aspec = masked;
            }
            extra = tns_one_window(enc, spec, aspec, swb[b0],
                                   swb[top], AAC_TNS_ORDER_LONG,
                                   nswb - b0, &plan->win[0], 0);
        }
        if (plan->win[0].order > 0) {
            plan->present = 1;
            plan->bits = 1u + 2u + extra; /* present + n_filt */
        }
    } else {
        const uint16_t* swb =
            rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
                enc->sampling_index]];
        int nswb = rin_aac_num_swb_128[enc->sampling_index];
        int top = rin_aac_tns_max_bands_128[enc->sampling_index];
        int b0;
        size_t bits = 1u;
        if (top > nswb) top = nswb;
        b0 = tns_start_band(swb, nswb, 128, enc->sample_rate);
        if (b0 >= top) return;
        {
            double masked[1024];
            const double* aspec = spec;
            double share[8];
            int use_masked = 0;
            int wi;
            for (wi = 0; wi < 8; ++wi) share[wi] = 0.0;
            if (excl != NULL) {
                /* Per-window exclusion guard, as in the long
                 * path: a window uses the masked copy only
                 * when its excluded bands carry at most half
                 * its region energy. */
                int g, b, k;
                for (k = 0; k < 1024; ++k) masked[k] = spec[k];
                for (w = 0; w < 8; ++w) {
                    g = w / AAC_GROUP_LEN;
                    for (b = 0; b < nswb; ++b) {
                        if (!excl->sflat[g][b]) continue;
                        for (k = swb[b]; k < swb[b + 1]; ++k)
                            masked[w * 128 + k] = 0.0;
                    }
                }
                use_masked = 1;
                for (w = 0; w < 8; ++w) {
                    double etot = 0.0, eex = 0.0;
                    g = w / AAC_GROUP_LEN;
                    for (k = swb[b0]; k < swb[top]; ++k) {
                        double v = spec[w * 128 + k];
                        etot += v * v;
                    }
                    for (b = b0; b < top; ++b) {
                        if (!excl->sflat[g][b]) continue;
                        for (k = swb[b]; k < swb[b + 1]; ++k) {
                            double v = spec[w * 128 + k];
                            eex += v * v;
                        }
                    }
                    share[w] = etot > 0.0 ? eex / etot : 0.0;
                }
            }
            for (w = 0; w < 8; ++w) {
                size_t extra;
                const double* aw = (use_masked && share[w] <= 0.5)
                                       ? masked : spec;
                bits += 1u; /* n_filt[w] */
                extra = tns_one_window(enc, spec, aw,
                                       w * 128 + swb[b0],
                                       w * 128 + swb[top],
                                       AAC_TNS_ORDER_SHORT,
                                       nswb - b0, &plan->win[w], 1);
                bits += extra;
                if (plan->win[w].order > 0) plan->present = 1;
            }
            (void)aspec;
        }
        if (plan->present) plan->bits = bits;
    }
}


/* ---- perceptual noise substitution ---- */

/* Spectral flatness of one band: geometric over arithmetic
 * mean of its line magnitudes, with the encoder's usual
 * magnitude floor. An all-zero band measures 0. */
static double band_flatness(const double* spec, int start, int end)
{
    double sa = 0.0, sl = 0.0;
    int n = end - start, k;
    if (n <= 0) return 0.0;
    for (k = start; k < end; ++k) {
        double a = fabs(spec[k]);
        if (a < 1e-9) a = 1e-9;
        sa += a;
        sl += log(a);
    }
    if (sa <= 0.0) return 0.0;
    return exp(sl / (double)n) / (sa / (double)n);
}

/* Fill the per-channel flatness eligibility from the current
 * (raw, pre-TNS) spectra. A band is eligible when it is wide
 * enough (8 lines long; 4 per window for a short group, whose
 * flatness is pooled over the group's two windows), carries a
 * peak above the absolute gate floor, and measures at least
 * AAC_PNS_FLAT_MIN. */
static void pns_eligibility(const RinMediaAacEncoderV1* enc,
                            int is_short, AacPnsElig elig[2])
{
    uint32_t ch;
    memset(elig, 0, sizeof(AacPnsElig) * 2u);
    for (ch = 0; ch < enc->channels; ++ch) {
        const double* spec = enc->spectrum[ch];
        if (!is_short) {
            const uint16_t* swb =
                rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                    enc->sampling_index]];
            int b, k;
            for (b = 0; b < (int)enc->num_swb; ++b) {
                double peak = 0.0;
                if (swb[b + 1] - swb[b] < 8) continue;
                for (k = swb[b]; k < swb[b + 1]; ++k)
                    if (fabs(spec[k]) > peak) peak = fabs(spec[k]);
                if (peak <= AAC_GATE_ABS) continue;
                if (band_flatness(spec, swb[b], swb[b + 1]) >=
                    AAC_PNS_FLAT_MIN)
                    elig[ch].flat[b] = 1u;
            }
        } else {
            const uint16_t* swb =
                rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
                    enc->sampling_index]];
            int nswb = rin_aac_num_swb_128[enc->sampling_index];
            int g, b, w, k;
            for (g = 0; g < AAC_NUM_GROUPS; ++g)
                for (b = 0; b < nswb; ++b) {
                    double sa = 0.0, sl = 0.0, peak = 0.0;
                    int n = 0;
                    if (swb[b + 1] - swb[b] < 4) continue;
                    for (w = 0; w < AAC_GROUP_LEN; ++w) {
                        int base = (g * AAC_GROUP_LEN + w) * 128;
                        for (k = swb[b]; k < swb[b + 1]; ++k) {
                            double a = fabs(spec[base + k]);
                            if (a > peak) peak = a;
                            if (a < 1e-9) a = 1e-9;
                            sa += a;
                            sl += log(a);
                            ++n;
                        }
                    }
                    if (peak <= AAC_GATE_ABS) continue;
                    if (exp(sl / (double)n) / (sa / (double)n) >=
                        AAC_PNS_FLAT_MIN)
                        elig[ch].sflat[g][b] = 1u;
                }
        }
    }
}

/* Coded-form statistics of one band in the working plan:
 * dequantize with the plan's scalefactor and report both the
 * band SNR against the spectrum and the absolute energy
 * error in dB (the two axes of the automatic PNS decision). */
static void coded_band_stats(const double* spec,
                             const int16_t* quant, int sf,
                             int start, int end,
                             double* snr_db, double* edb)
{
    double es = 0.0, ee = 0.0, ec = 0.0;
    double inv = pow(2.0, 0.25 * (double)sf) / AAC_QUANT_REF;
    int k;
    for (k = start; k < end; ++k) {
        double q = (double)quant[k];
        double xh = q == 0.0 ? 0.0 :
            (q > 0.0 ? 1.0 : -1.0) * pow(fabs(q), 4.0 / 3.0) * inv;
        double d = spec[k] - xh;
        es += spec[k] * spec[k];
        ee += d * d;
        ec += xh * xh;
    }
    *snr_db = (es > 0.0 && ee > 0.0) ? 10.0 * log10(es / ee)
                                     : 1e30;
    *edb = (ec > 0.0 && es > 0.0)
               ? fabs(10.0 * log10(ec / es))
               : 1e30;
}

static void coded_band_stats_multi(const double* spec,
                                   const int16_t* quant, int sf,
                                   const int ranges[][2], int count,
                                   double* snr_db, double* edb)
{
    double es = 0.0, ee = 0.0, ec = 0.0;
    double inv = pow(2.0, 0.25 * (double)sf) / AAC_QUANT_REF;
    int r, k;
    for (r = 0; r < count; ++r)
        for (k = ranges[r][0]; k < ranges[r][1]; ++k) {
            double q = (double)quant[k];
            double xh = q == 0.0 ? 0.0 :
                (q > 0.0 ? 1.0 : -1.0) *
                pow(fabs(q), 4.0 / 3.0) * inv;
            double d = spec[k] - xh;
            es += spec[k] * spec[k];
            ee += d * d;
            ec += xh * xh;
        }
    *snr_db = (es > 0.0 && ee > 0.0) ? 10.0 * log10(es / ee)
                                     : 1e30;
    *edb = (ec > 0.0 && es > 0.0)
               ? fabs(10.0 * log10(ec / es))
               : 1e30;
}

/* The transmitted noise value for a band of the given encoder-
 * domain energy: the decoder normalises its synthesised band
 * to energy 2^(nrg/2) in its own spectral domain, whose values
 * are this encoder's times 2^16 (energies times 2^32), so
 * nrg = round(2 * log2(E) + 64), clamped to the decoder's
 * legal range. */
static int pns_noise_value(double energy)
{
    int v = (int)lrint(2.0 * log2(energy) + 64.0);
    if (v < -100) v = -100;
    if (v > 155) v = 155;
    return v;
}

/* Decide this frame's PNS substitutions from the working
 * allocation (plans + quantizers describe the coded form the
 * decision is measured against; the spectra are the current,
 * possibly TNS-shaped ones). A band is substituted when it is
 * flatness-eligible, its peak clears the allocation's gate,
 * and -- automatic mode only -- its coded energy error
 * exceeds AAC_PNS_ENERGY_ERR_DB while the substitution is
 * bit-affordable (a coded band must free bits; a dropped band
 * only out of unspent headroom). Noise values are then
 * clamped so the
 * noise chain stays encodable: consecutive values within the
 * code's +-60 steps, and the first value within the preamble's
 * reach of the frame's global gain estimate (the working
 * plan's first transmitted scalefactor). */
static void decide_pns(const RinMediaAacEncoderV1* enc,
                       const AacChannelPlan plans[2], int is_short,
                       const AacPnsElig elig[2], size_t budget_bits,
                       AacPnsPlan pns[2])
{
    const int force = enc->pns_mode == RIN_MEDIA_AAC_PNS_FORCE;
    /* Approximate spend of the working allocation, for the
     * dropped-band headroom test below. */
    size_t frame_spend = 64u;
    uint32_t ch;
    int b, g;
    for (ch = 0u; ch < enc->channels; ++ch)
        frame_spend += plans[ch].sf_bits + plans[ch].spectral_bits +
                       plans[ch].tns_bits;
    for (ch = 0; ch < 2u; ++ch) {
        for (b = 0; b < 64; ++b) pns[ch].nrg[b] = AAC_PNS_NONE;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < 16; ++b)
                pns[ch].snrg[g][b] = AAC_PNS_NONE;
        pns[ch].any = 0;
    }
    for (ch = 0; ch < enc->channels; ++ch) {
        const double* spec = enc->spectrum[ch];
        const int16_t* quant = enc->quant[ch];
        const AacChannelPlan* plan = &plans[ch];
        double frame_peak = 0.0, gate;
        int k;
        for (k = 0; k < 1024; ++k)
            if (fabs(spec[k]) > frame_peak) frame_peak = fabs(spec[k]);
        gate = frame_peak * AAC_GATE_REL;
        if (gate < AAC_GATE_ABS) gate = AAC_GATE_ABS;
        if (!is_short) {
            const uint16_t* swb =
                rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                    enc->sampling_index]];
            int prev_nrg = 0, have_prev = 0, gg_est = -1;
            for (b = 0; b < (int)enc->num_swb; ++b)
                if (plan->cb[b] != 0) { gg_est = plan->sf[b]; break; }
            for (b = 0; b < (int)enc->num_swb; ++b) {
                double energy = 0.0, peak = 0.0;
                int nrg;
                if (!elig[ch].flat[b]) continue;
                for (k = swb[b]; k < swb[b + 1]; ++k) {
                    double a = fabs(spec[k]);
                    if (a > peak) peak = a;
                    energy += spec[k] * spec[k];
                }
                if (peak <= gate || energy <= 0.0) continue;
                nrg = pns_noise_value(energy);
                if (!force) {
                    size_t spec_bits = 0u;
                    int d = have_prev ? nrg - prev_nrg : 0;
                    size_t chain_est;
                    if (d > 60) d = 60;
                    if (d < -60) d = -60;
                    chain_est = (size_t)(have_prev
                                             ? rin_aac_sf_bits[d + 60]
                                             : 9);
                    if (plan->sf[b] >= 0) {
                        /* Coded band: substitute in one of two
                         * measured zones -- the coded waveform
                         * is worse than the substitution
                         * itself (band SNR below the -3.01 dB
                         * break-even), or the waveform is poor
                         * AND its energy is wrong by more than
                         * AAC_PNS_ENERGY_ERR_DB -- and only
                         * when the substitution frees bits net
                         * of its noise-chain cost (preamble or
                         * one Huffman difference, plus slack
                         * for the section-run change). */
                        double snr_db, edb;
                        coded_band_stats(spec, quant, plan->sf[b],
                                         swb[b], swb[b + 1],
                                         &snr_db, &edb);
                        if (!(snr_db <= -3.0 ||
                              (snr_db <= 1.0 &&
                               edb > AAC_PNS_ENERGY_ERR_DB)))
                            continue;
                        (void)aac_choose_book(quant, swb[b],
                                              swb[b + 1],
                                              &spec_bits);
                        if (spec_bits <= chain_est + 4u)
                            continue;
                    } else {
                        /* Dropped band: its energy error is
                         * total, but substitution frees
                         * nothing, so it is allowed only out
                         * of the frame's unspent headroom. */
                        if (frame_spend + chain_est + 16u >=
                            budget_bits)
                            continue;
                    }
                }
                if (have_prev) {
                    if (nrg > prev_nrg + 60) nrg = prev_nrg + 60;
                    if (nrg < prev_nrg - 60) nrg = prev_nrg - 60;
                } else if (gg_est >= 0) {
                    if (nrg > gg_est + 150) nrg = gg_est + 150;
                    if (nrg < gg_est - 330) nrg = gg_est - 330;
                }
                if (nrg < -100) nrg = -100;
                if (nrg > 155) nrg = 155;
                pns[ch].nrg[b] = nrg;
                prev_nrg = nrg;
                have_prev = 1;
                pns[ch].any = 1;
            }
        } else {
            const uint16_t* swb =
                rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
                    enc->sampling_index]];
            int nswb = rin_aac_num_swb_128[enc->sampling_index];
            int prev_nrg = 0, have_prev = 0, gg_est = -1, w;
            for (g = 0; g < AAC_NUM_GROUPS && gg_est < 0; ++g)
                for (b = 0; b < nswb; ++b)
                    if (plan->scb[g][b] != 0) {
                        gg_est = plan->ssf[g][b];
                        break;
                    }
            for (g = 0; g < AAC_NUM_GROUPS; ++g)
                for (b = 0; b < nswb; ++b) {
                    int ranges[AAC_GROUP_LEN][2];
                    double energy = 0.0, peak = 0.0;
                    double ew[AAC_GROUP_LEN] = {0.0, 0.0};
                    int nrg;
                    if (!elig[ch].sflat[g][b]) continue;
                    for (w = 0; w < AAC_GROUP_LEN; ++w) {
                        int base = (g * AAC_GROUP_LEN + w) * 128;
                        ranges[w][0] = base + swb[b];
                        ranges[w][1] = base + swb[b + 1];
                        for (k = ranges[w][0]; k < ranges[w][1];
                             ++k) {
                            double a = fabs(spec[k]);
                            if (a > peak) peak = a;
                            energy += spec[k] * spec[k];
                            ew[w] += spec[k] * spec[k];
                        }
                    }
                    if (peak <= gate || energy <= 0.0) continue;
                    /* Stationarity guard (automatic mode): one
                     * noise value serves both windows of the
                     * group and the decoder normalises each
                     * window to that same energy, so a band
                     * whose energy sits mostly in one window --
                     * a click, whose flat spectrum otherwise
                     * passes every test -- would smear across
                     * the group. Bands whose two window energies
                     * differ by more than about 6 dB are not
                     * substituted. */
                    if (!force && ew[0] > 0.0 && ew[1] > 0.0) {
                        double hi = ew[0] > ew[1] ? ew[0] : ew[1];
                        double lo = ew[0] > ew[1] ? ew[1] : ew[0];
                        if (hi > 4.0 * lo) continue;
                    }
                    /* One noise value serves both windows of
                     * the group; the decoder normalises each
                     * window separately, so the value targets
                     * the windows' mean energy. */
                    energy /= (double)AAC_GROUP_LEN;
                    nrg = pns_noise_value(energy);
                    if (!force) {
                        size_t spec_bits = 0u;
                        int d = have_prev ? nrg - prev_nrg : 0;
                        size_t chain_est;
                        if (d > 60) d = 60;
                        if (d < -60) d = -60;
                        chain_est = (size_t)(have_prev
                                                 ? rin_aac_sf_bits[d + 60]
                                                 : 9);
                        if (plan->ssf[g][b] >= 0) {
                            double snr_db, edb;
                            coded_band_stats_multi(
                                spec, quant, plan->ssf[g][b],
                                (const int (*)[2])ranges,
                                AAC_GROUP_LEN, &snr_db, &edb);
                            if (!(snr_db <= -3.0 ||
                                  (snr_db <= 1.0 &&
                                   edb > AAC_PNS_ENERGY_ERR_DB)))
                                continue;
                            (void)aac_choose_book_multi(
                                quant, (const int (*)[2])ranges,
                                AAC_GROUP_LEN, &spec_bits);
                            if (spec_bits <= chain_est + 4u)
                                continue;
                        } else {
                            if (frame_spend + chain_est + 16u >=
                                budget_bits)
                                continue;
                        }
                    }
                    if (have_prev) {
                        if (nrg > prev_nrg + 60) nrg = prev_nrg + 60;
                        if (nrg < prev_nrg - 60) nrg = prev_nrg - 60;
                    } else if (gg_est >= 0) {
                        if (nrg > gg_est + 150) nrg = gg_est + 150;
                        if (nrg < gg_est - 330) nrg = gg_est - 330;
                    }
                    if (nrg < -100) nrg = -100;
                    if (nrg > 155) nrg = 155;
                    pns[ch].snrg[g][b] = nrg;
                    prev_nrg = nrg;
                    have_prev = 1;
                    pns[ch].any = 1;
                }
        }
    }
}

/* ---- mid/side stereo ---- */

/* Per-frame M/S decision for a channel pair: used[b] for long
 * frames, sused[g][b] for short frames (group g, band b). The
 * decoder reads the per-band mask only for bands below the
 * shared max_sfb (per group for short frames), which is what
 * ms_mask_value accounts. */
typedef struct AacMsPlan {
    int any;
    uint8_t used[64];
    uint8_t sused[AAC_NUM_GROUPS][16];
} AacMsPlan;

/* The ms_mask_present value for a decision set at a given
 * max_sfb: 0 when no signalled band uses M/S, 2 when every
 * signalled band does (no mask bits follow), else 1 (one mask
 * bit per signalled band). *bits_out receives the mask-bit
 * count (the 2-bit mask field itself is already in the CPE
 * header accounting). */
static int ms_mask_value(const AacMsPlan* ms, int is_short,
                         int max_sfb, size_t* bits_out)
{
    int groups = is_short ? AAC_NUM_GROUPS : 1;
    int total = groups * max_sfb;
    int count = 0;
    int g, b;
    *bits_out = 0u;
    if (ms == NULL) return 0;
    for (g = 0; g < groups; ++g)
        for (b = 0; b < max_sfb; ++b)
            if (is_short ? ms->sused[g][b] : ms->used[b])
                ++count;
    if (count == 0) return 0;
    if (count == total) return 2;
    *bits_out = (size_t)total;
    return 1;
}

static size_t frame_bits(const RinMediaAacEncoderV1* enc,
                         const AacChannelPlan* plans, int max_sfb,
                         const AacMsPlan* ms)
{
    size_t bits;
    size_t ics = plans[0].is_short ? 15u : 11u;
    uint32_t ch;
    if (enc->channels == 1u)
        bits = 3u + 4u + ics;         /* SCE: id, tag, ics_info */
    else
        bits = 3u + 4u + 1u + ics + 2u; /* CPE: + common, ms mask */
    if (enc->channels == 2u && ms != NULL) {
        size_t mbits = 0u;
        (void)ms_mask_value(ms, plans[0].is_short, max_sfb, &mbits);
        bits += mbits;
    }
    for (ch = 0u; ch < enc->channels; ++ch)
        bits += 8u + section_bits(&plans[ch], max_sfb) +
                plans[ch].sf_bits + 2u + plans[ch].tns_bits +
                plans[ch].spectral_bits;
    return bits + 3u; /* END element */
}

/* ---- writing ---- */

static void write_section_for(AacBitWriter* bw, const int* cbs,
                              int max_sfb, int len_bits, int esc)
{
    int b = 0;
    while (b < max_sfb) {
        int cb = cbs[b];
        int run = 1;
        int left;
        while (b + run < max_sfb && cbs[b + run] == cb)
            ++run;
        bw_put(bw, (uint32_t)cb, 4u);
        left = run;
        for (;;) {
            int incr = left > esc ? esc : left;
            bw_put(bw, (uint32_t)incr, (unsigned)len_bits);
            left -= incr;
            if (incr != esc) break;
        }
        b += run;
    }
}

static void write_section(AacBitWriter* bw, const AacChannelPlan* plan,
                          int max_sfb)
{
    if (!plan->is_short) {
        write_section_for(bw, plan->cb, max_sfb, 5, 31);
    } else {
        int g;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            write_section_for(bw, plan->scb[g], max_sfb, 3, 7);
    }
}

static void write_escape(AacBitWriter* bw, int magnitude)
{
    int e = 0;
    int i;
    while ((1 << (e + 1)) <= magnitude) ++e;
    /* e in [4, 11]: e - 4 one bits, a zero bit, then the low e bits
     * of (magnitude - 2^e) in e bits. */
    for (i = 0; i < e - 4; ++i) bw_put(bw, 1u, 1u);
    bw_put(bw, 0u, 1u);
    bw_put(bw, (uint32_t)(magnitude - (1 << e)), (unsigned)e);
}

static void write_ics_info(int seq, int max_sfb, AacBitWriter* bw)
{
    /* reserved, window_sequence, sine window shape */
    bw_put(bw, 0u, 1u);
    bw_put(bw, (uint32_t)seq, 2u);
    bw_put(bw, 0u, 1u);
    if (seq == AAC_SEQ_EIGHT_SHORT) {
        int w;
        bw_put(bw, (uint32_t)max_sfb, 4u);
        /* Group lengths for four groups of two windows: for
         * window w = 1..7, a 1 bit means "same group as w - 1". */
        for (w = 1; w < 8; ++w)
            bw_put(bw, (w % AAC_GROUP_LEN) != 0 ? 1u : 0u, 1u);
    } else {
        bw_put(bw, (uint32_t)max_sfb, 6u);
        bw_put(bw, 0u, 1u); /* predictor_present = 0 */
    }
}

/* Write the spectral tuples of one coefficient range [start, end)
 * under codebook cb (sign bits for unsigned books, escapes for
 * book 11), exactly as aac_tuple_bits counts them. */
static void write_spectral_range(AacBitWriter* bw, int cb,
                                 const int16_t* quant, int start,
                                 int end)
{
    const AacBook* book = &aac_books[cb];
    int k;
    for (k = start; k < end; k += book->dim) {
        const int16_t* q = quant + k;
        uint32_t index = 0u;
        int j;
        for (j = 0; j < book->dim; ++j) {
            int v = q[j];
            int m = v < 0 ? -v : v;
            if (cb == 11) {
                if (m > 16) m = 16;
                index = index * book->range + (uint32_t)m;
            } else if (book->is_unsigned) {
                index = index * book->range + (uint32_t)m;
            } else {
                index = index * book->range +
                        (uint32_t)(v + book->maxval);
            }
        }
        bw_put(bw, book->code[index], book->bits[index]);
        if (book->is_unsigned) {
            for (j = 0; j < book->dim; ++j)
                if (q[j] != 0) bw_put(bw, q[j] < 0 ? 1u : 0u, 1u);
        }
        if (cb == 11) {
            for (j = 0; j < book->dim; ++j) {
                int m = q[j] < 0 ? -q[j] : q[j];
                if (m >= 16) write_escape(bw, m);
            }
        }
    }
}

/* Write one channel's tns_data (the present bit is the caller's
 * first bit here): per window a filter count, the coefficient
 * resolution (always 1: 4-bit coefficients), and per filter its
 * length, order, upward direction, no coefficient compression,
 * and the quantized coefficient indices. Mirrors
 * tns_plan_channel's bit accounting exactly. */
static void write_tns(AacBitWriter* bw, const AacTnsPlan* tns,
                      int is_short)
{
    int w, i;
    bw_put(bw, tns->present ? 1u : 0u, 1u);
    if (!tns->present) return;
    if (!is_short) {
        const AacTnsFilterPlan* f = &tns->win[0];
        bw_put(bw, 1u, 2u); /* n_filt */
        bw_put(bw, 1u, 1u); /* coef_res = 1 */
        bw_put(bw, (uint32_t)f->length, 6u);
        bw_put(bw, (uint32_t)f->order, 5u);
        bw_put(bw, 0u, 1u); /* direction: upward */
        bw_put(bw, 0u, 1u); /* coef_compress = 0 */
        for (i = 0; i < f->order; ++i)
            bw_put(bw, (uint32_t)f->idx[i], 4u);
    } else {
        for (w = 0; w < 8; ++w) {
            const AacTnsFilterPlan* f = &tns->win[w];
            bw_put(bw, f->order > 0 ? 1u : 0u, 1u); /* n_filt[w] */
            if (f->order <= 0) continue;
            bw_put(bw, 1u, 1u); /* coef_res = 1 */
            bw_put(bw, (uint32_t)f->length, 4u);
            bw_put(bw, (uint32_t)f->order, 3u);
            bw_put(bw, 0u, 1u); /* direction: upward */
            bw_put(bw, 0u, 1u); /* coef_compress = 0 */
            for (i = 0; i < f->order; ++i)
                bw_put(bw, (uint32_t)f->idx[i], 4u);
        }
    }
}

static void write_channel(const RinMediaAacEncoderV1* enc, uint32_t ch,
                          const AacChannelPlan* plan,
                          const AacTnsPlan* tns, int seq,
                          int max_sfb, int ics_after_gain,
                          AacBitWriter* bw)
{
    const int16_t* quant = enc->quant[ch];
    int global_gain;
    int prev_sf, prev_nrg = 0, noise_started = 0, prev_is = 0;
    int b;

    /* The global gain comes from the shared chain accounting:
     * the first spectral band's scalefactor, shifted when the
     * first noise value needs the room (see plan_global_gain). */
    if (!plan->is_short)
        global_gain = plan_global_gain(plan->sf, plan->cb,
                                       (int)enc->num_swb);
    else
        global_gain = plan_global_gain_short(plan);
    bw_put(bw, (uint32_t)global_gain, 8u);
    if (ics_after_gain) write_ics_info(seq, max_sfb, bw);
    write_section(bw, plan, max_sfb);
    /* Scalefactor data: three independent differential chains
     * in transmission order. Regular bands difference against
     * the previous regular band (the chain starts at the global
     * gain); noise bands difference against the previous noise
     * value, and the first noise band of the frame instead
     * sends its 9-bit preamble (value - global gain + 346,
     * which plan_global_gain keeps inside [0, 511]; the clamp
     * below is a last-resort guard, never expected to engage);
     * intensity bands difference against the previous intensity
     * position (the is chain starts at 0). This walk is exactly
     * what sf_chain_bits accounts. */
    prev_sf = global_gain;
    if (!plan->is_short) {
        for (b = 0; b < (int)enc->num_swb; ++b) {
            if (plan->cb[b] == 0) continue;
            if (plan->cb[b] == AAC_NOISE_HCB) {
                if (!noise_started) {
                    int field = plan->sf[b] - global_gain + 346;
                    if (field < 0) field = 0;
                    if (field > 511) field = 511;
                    bw_put(bw, (uint32_t)field, 9u);
                    noise_started = 1;
                } else {
                    int diff = plan->sf[b] - prev_nrg;
                    bw_put(bw, rin_aac_sf_code[diff + 60],
                           rin_aac_sf_bits[diff + 60]);
                }
                prev_nrg = plan->sf[b];
            } else if (plan->cb[b] == AAC_INTENSITY_HCB ||
                       plan->cb[b] == AAC_INTENSITY_HCB2) {
                int diff = plan->sf[b] - prev_is;
                bw_put(bw, rin_aac_sf_code[diff + 60],
                       rin_aac_sf_bits[diff + 60]);
                prev_is = plan->sf[b];
            } else {
                int diff = plan->sf[b] - prev_sf;
                bw_put(bw, rin_aac_sf_code[diff + 60],
                       rin_aac_sf_bits[diff + 60]);
                prev_sf = plan->sf[b];
            }
        }
    } else {
        int g;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < 16; ++b) {
                if (plan->scb[g][b] == 0) continue;
                if (plan->scb[g][b] == AAC_NOISE_HCB) {
                    if (!noise_started) {
                        int field = plan->ssf[g][b] - global_gain +
                                    346;
                        if (field < 0) field = 0;
                        if (field > 511) field = 511;
                        bw_put(bw, (uint32_t)field, 9u);
                        noise_started = 1;
                    } else {
                        int diff = plan->ssf[g][b] - prev_nrg;
                        bw_put(bw, rin_aac_sf_code[diff + 60],
                               rin_aac_sf_bits[diff + 60]);
                    }
                    prev_nrg = plan->ssf[g][b];
                } else if (plan->scb[g][b] == AAC_INTENSITY_HCB ||
                           plan->scb[g][b] == AAC_INTENSITY_HCB2) {
                    int diff = plan->ssf[g][b] - prev_is;
                    bw_put(bw, rin_aac_sf_code[diff + 60],
                           rin_aac_sf_bits[diff + 60]);
                    prev_is = plan->ssf[g][b];
                } else {
                    int diff = plan->ssf[g][b] - prev_sf;
                    bw_put(bw, rin_aac_sf_code[diff + 60],
                           rin_aac_sf_bits[diff + 60]);
                    prev_sf = plan->ssf[g][b];
                }
            }
    }
    bw_put(bw, 0u, 1u); /* pulse_data_present */
    write_tns(bw, tns, plan->is_short);
    bw_put(bw, 0u, 1u); /* gain_control_data_present */
    /* Spectral data: spectral bands only -- a NOISE band's
     * coefficients are synthesised by the decoder and an
     * INTENSITY band's are rebuilt from the partner channel. */
    if (!plan->is_short) {
        const uint16_t* swb =
            rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                enc->sampling_index]];
        for (b = 0; b < (int)enc->num_swb; ++b) {
            if (plan->cb[b] == 0 || plan->cb[b] == AAC_NOISE_HCB ||
                plan->cb[b] == AAC_INTENSITY_HCB ||
                plan->cb[b] == AAC_INTENSITY_HCB2)
                continue;
            write_spectral_range(bw, plan->cb[b], quant, swb[b],
                                 swb[b + 1]);
        }
    } else {
        const uint16_t* swb =
            rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
                enc->sampling_index]];
        int g, w;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < 16; ++b) {
                if (plan->scb[g][b] == 0 ||
                    plan->scb[g][b] == AAC_NOISE_HCB ||
                    plan->scb[g][b] == AAC_INTENSITY_HCB ||
                    plan->scb[g][b] == AAC_INTENSITY_HCB2)
                    continue;
                for (w = 0; w < AAC_GROUP_LEN; ++w) {
                    int base = (g * AAC_GROUP_LEN + w) * 128;
                    write_spectral_range(bw, plan->scb[g][b], quant,
                                         base + swb[b],
                                         base + swb[b + 1]);
                }
            }
    }
}

/* Bisect the global scalefactor offset over the encoder's
 * current spectra: the smallest offset whose frame fits the
 * budget (bits are non-increasing in the offset). Fills the
 * per-channel plans at the chosen offset and the shared
 * max_sfb; returns the chosen offset. */
static int bisect_frame(RinMediaAacEncoderV1* enc,
                        int is_short, const AacTnsPlan tns[2],
                        const AacMsPlan* ms,
                        const AacPnsPlan pns[2],
                        const AacIntensityPlan* inten,
                        size_t budget_bits,
                        double gate_abs, AacChannelPlan plans[2],
                        int* max_sfb_out)
{
    int lo = AAC_DELTA_MIN;
    int hi = AAC_DELTA_MAX;
    int max_sfb = 1;
    uint32_t ch;
    while (lo < hi) {
        int mid = lo + (hi - lo) / 2;
        int msf = 1;
        size_t bits;
        for (ch = 0u; ch < enc->channels; ++ch) {
            if (is_short)
                analyse_short(enc, ch, mid, gate_abs,
                              pns ? &pns[ch] : NULL,
                              ch == 1u ? inten : NULL, &plans[ch]);
            else
                analyse_channel(enc, ch, mid, gate_abs,
                                pns ? &pns[ch] : NULL,
                              ch == 1u ? inten : NULL, &plans[ch]);
            plans[ch].tns_bits = tns[ch].bits;
            if (plan_max_sfb(&plans[ch]) > msf)
                msf = plan_max_sfb(&plans[ch]);
        }
        bits = frame_bits(enc, plans, msf, ms);
        if (bits <= budget_bits)
            hi = mid;
        else
            lo = mid + 1;
    }
    for (ch = 0u; ch < enc->channels; ++ch) {
        if (is_short)
            analyse_short(enc, ch, lo, gate_abs,
                              pns ? &pns[ch] : NULL,
                              ch == 1u ? inten : NULL, &plans[ch]);
        else
            analyse_channel(enc, ch, lo, gate_abs,
                                pns ? &pns[ch] : NULL,
                              ch == 1u ? inten : NULL, &plans[ch]);
        plans[ch].tns_bits = tns[ch].bits;
        if (plan_max_sfb(&plans[ch]) > max_sfb)
            max_sfb = plan_max_sfb(&plans[ch]);
    }
    /* The bisection assumes the frame size is non-increasing in
     * the offset, which holds for the spectral/scalefactor terms
     * but not exactly for the discrete ones (section runs, and
     * the M/S mask: at a coarser offset the signalled band count
     * can shrink onto the M/S bands alone, flipping the mask
     * from per-band bits to the all-ones form and dropping its
     * cost to zero). The final offset the search lands on can
     * therefore overshoot the budget by a few tens of bits; the
     * byte alignment of the written frame adds up to seven more
     * (the reservoir is charged the byte-rounded size). Verify
     * the chosen offset against the exact byte-rounded size and
     * step it up until the frame truly fits, so the budget (and
     * with it the reservoir invariant) is guaranteed, not
     * empirical. On content where the search already lands on a
     * fitting offset this loop never runs. */
    while (lo < AAC_DELTA_MAX &&
           ((frame_bits(enc, plans, max_sfb, ms) + 7u) & ~7u) >
               budget_bits) {
        ++lo;
        max_sfb = 1;
        for (ch = 0u; ch < enc->channels; ++ch) {
            if (is_short)
                analyse_short(enc, ch, lo, gate_abs,
                              pns ? &pns[ch] : NULL,
                              ch == 1u ? inten : NULL, &plans[ch]);
            else
                analyse_channel(enc, ch, lo, gate_abs,
                                pns ? &pns[ch] : NULL,
                              ch == 1u ? inten : NULL, &plans[ch]);
            plans[ch].tns_bits = tns[ch].bits;
            if (plan_max_sfb(&plans[ch]) > max_sfb)
                max_sfb = plan_max_sfb(&plans[ch]);
        }
    }
    *max_sfb_out = max_sfb;
    return lo;
}

/* Decide M/S per band by cost comparison at the working
 * allocation (see the header). plans[] holds the current L/R
 * allocation at global offset delta; its per-band spectral costs
 * are recomputed from the quantized values it produced. The M/S
 * estimate analyses the full M and S spectra with the same
 * allocation functions at the same offset (the encoder's
 * spectrum pointers are swapped to the view buffers for the
 * analysis and restored, with the quantized values, afterwards),
 * so both sides of the comparison are actual quantized costs
 * under the encoder's real allocation rule, not energy proxies.
 * A band uses M/S in automatic mode only when the M/S spectral
 * cost plus one mask bit is strictly below the L/R cost; in
 * force mode every band uses M/S. The scalefactor-chain bit
 * differences between the two representations are second-order
 * (a few bits on bands whose spectral costs differ by tens to
 * hundreds) and are not part of the comparison; the final frame
 * is re-allocated exactly on the hybrid spectra afterwards.
 * On return, when ms->any is set, the spectra in enc->spectrum
 * have been replaced band-wise by M (channel 0) and S
 * (channel 1); otherwise they are untouched. */
static void decide_ms(RinMediaAacEncoderV1* enc,
                      const AacChannelPlan plans[2], int is_short,
                      int delta, const AacPnsPlan pns[2],
                      AacMsPlan* ms)
{
    double view_m[1024], view_s[1024];
    int16_t saved_quant[2][1024];
    AacChannelPlan vplan[2];
    double* saved_spec[2];
    size_t lr_cost[64], ms_cost[64];
    const uint16_t* swb;
    int nswb, b, k;
    uint32_t ch;

    memset(ms, 0, sizeof *ms);
    if (!is_short) {
        swb = rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
            enc->sampling_index]];
        nswb = (int)enc->num_swb;
    } else {
        swb = rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
            enc->sampling_index]];
        nswb = rin_aac_num_swb_128[enc->sampling_index];
    }

    /* Current L/R per-band costs from the working allocation. */
    if (!is_short) {
        for (b = 0; b < nswb; ++b) {
            size_t c = 0u;
            lr_cost[b] = 0u;
            ms_cost[b] = 0u;
            for (ch = 0u; ch < 2u; ++ch) {
                if (plans[ch].sf[b] < 0) continue;
                (void)aac_choose_book(enc->quant[ch], swb[b],
                                      swb[b + 1], &c);
                lr_cost[b] += c;
            }
        }
    } else {
        int g, t;
        for (t = 0; t < AAC_NUM_GROUPS * 16; ++t) {
            lr_cost[t] = 0u;
            ms_cost[t] = 0u;
        }
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < nswb; ++b) {
                int ranges[AAC_GROUP_LEN][2];
                int w;
                size_t c = 0u;
                for (w = 0; w < AAC_GROUP_LEN; ++w) {
                    int base = (g * AAC_GROUP_LEN + w) * 128;
                    ranges[w][0] = base + swb[b];
                    ranges[w][1] = base + swb[b + 1];
                }
                for (ch = 0u; ch < 2u; ++ch) {
                    if (plans[ch].ssf[g][b] < 0) continue;
                    (void)aac_choose_book_multi(
                        enc->quant[ch],
                        (const int (*)[2])ranges, AAC_GROUP_LEN, &c);
                    lr_cost[g * 16 + b] += c;
                }
            }
    }

    /* Build the M and S views of the current spectra and
     * analyse them at the same offset. */
    for (k = 0; k < 1024; ++k) {
        double l = enc->spectrum[0][k];
        double r = enc->spectrum[1][k];
        view_m[k] = 0.5 * (l + r);
        view_s[k] = 0.5 * (l - r);
    }
    for (ch = 0u; ch < 2u; ++ch) {
        memcpy(saved_quant[ch], enc->quant[ch],
               sizeof saved_quant[ch]);
        saved_spec[ch] = enc->spectrum[ch];
    }
    enc->spectrum[0] = view_m;
    enc->spectrum[1] = view_s;
    if (is_short) {
        analyse_short(enc, 0u, delta, 0.0, NULL, NULL, &vplan[0]);
        analyse_short(enc, 1u, delta, 0.0, NULL, NULL, &vplan[1]);
    } else {
        analyse_channel(enc, 0u, delta, 0.0, NULL, NULL, &vplan[0]);
        analyse_channel(enc, 1u, delta, 0.0, NULL, NULL, &vplan[1]);
    }
    if (!is_short) {
        for (b = 0; b < nswb; ++b) {
            size_t c = 0u;
            if (vplan[0].sf[b] >= 0) {
                (void)aac_choose_book(enc->quant[0], swb[b],
                                      swb[b + 1], &c);
                ms_cost[b] += c;
            }
            if (vplan[1].sf[b] >= 0) {
                (void)aac_choose_book(enc->quant[1], swb[b],
                                      swb[b + 1], &c);
                ms_cost[b] += c;
            }
        }
    } else {
        int g;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < nswb; ++b) {
                int ranges[AAC_GROUP_LEN][2];
                int w;
                size_t c = 0u;
                for (w = 0; w < AAC_GROUP_LEN; ++w) {
                    int base = (g * AAC_GROUP_LEN + w) * 128;
                    ranges[w][0] = base + swb[b];
                    ranges[w][1] = base + swb[b + 1];
                }
                if (vplan[0].ssf[g][b] >= 0) {
                    (void)aac_choose_book_multi(
                        enc->quant[0],
                        (const int (*)[2])ranges, AAC_GROUP_LEN, &c);
                    ms_cost[g * 16 + b] += c;
                }
                if (vplan[1].ssf[g][b] >= 0) {
                    (void)aac_choose_book_multi(
                        enc->quant[1],
                        (const int (*)[2])ranges, AAC_GROUP_LEN, &c);
                    ms_cost[g * 16 + b] += c;
                }
            }
    }
    for (ch = 0u; ch < 2u; ++ch) {
        enc->spectrum[ch] = saved_spec[ch];
        memcpy(enc->quant[ch], saved_quant[ch],
               sizeof saved_quant[ch]);
    }

    /* Apply the decision and, where M/S wins, replace the
     * spectra band-wise with the hybrid M/S form. */
    if (!is_short) {
        for (b = 0; b < nswb; ++b) {
            int use = enc->ms_mode == RIN_MEDIA_AAC_MS_FORCE ||
                      ms_cost[b] + 1u < lr_cost[b];
            /* PNS and M/S are mutually exclusive per band: a
             * band substituted in either channel is never
             * transformed, in force mode too. */
            if (pns != NULL &&
                (pns[0].nrg[b] != AAC_PNS_NONE ||
                 pns[1].nrg[b] != AAC_PNS_NONE))
                use = 0;
            if (!use) continue;
            ms->used[b] = 1u;
            ms->any = 1;
            for (k = swb[b]; k < swb[b + 1]; ++k) {
                enc->spectrum[0][k] = view_m[k];
                enc->spectrum[1][k] = view_s[k];
            }
        }
    } else {
        int g;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < nswb; ++b) {
                int use = enc->ms_mode == RIN_MEDIA_AAC_MS_FORCE ||
                          ms_cost[g * 16 + b] + 1u < lr_cost[g * 16 + b];
                int w;
                if (pns != NULL &&
                    (pns[0].snrg[g][b] != AAC_PNS_NONE ||
                     pns[1].snrg[g][b] != AAC_PNS_NONE))
                    use = 0;
                if (!use) continue;
                ms->sused[g][b] = 1u;
                ms->any = 1;
                for (w = 0; w < AAC_GROUP_LEN; ++w) {
                    int base = (g * AAC_GROUP_LEN + w) * 128;
                    for (k = base + swb[b]; k < base + swb[b + 1];
                         ++k) {
                        enc->spectrum[0][k] = view_m[k];
                        enc->spectrum[1][k] = view_s[k];
                    }
                }
            }
    }
}


/* Remove the highest substituted band of one channel's PNS
 * plan and re-clamp the remaining noise chain (removing a
 * band can leave its neighbours more than the code's +-60
 * steps apart). Returns 1 when a band was removed. Used by
 * the starved-budget repair in encode_raw: substituted bands
 * cost the same at every allocation offset (section data plus
 * the noise chain), so when that fixed cost alone exceeds a
 * tiny frame budget no offset search can make the frame fit,
 * and bands come off from the top until it does. */
static int pns_drop_highest(const RinMediaAacEncoderV1* enc,
                            AacPnsPlan* p, int is_short)
{
    int found = 0;
    if (!is_short) {
        int b;
        for (b = (int)enc->num_swb - 1; b >= 0 && !found; --b)
            if (p->nrg[b] != AAC_PNS_NONE) {
                p->nrg[b] = AAC_PNS_NONE;
                found = 1;
            }
        if (found) {
            int prev = 0, have = 0;
            p->any = 0;
            for (b = 0; b < (int)enc->num_swb; ++b) {
                if (p->nrg[b] == AAC_PNS_NONE) continue;
                if (have) {
                    if (p->nrg[b] > prev + 60) p->nrg[b] = prev + 60;
                    if (p->nrg[b] < prev - 60) p->nrg[b] = prev - 60;
                }
                prev = p->nrg[b];
                have = 1;
                p->any = 1;
            }
        }
    } else {
        int nswb = rin_aac_num_swb_128[enc->sampling_index];
        int t;
        for (t = AAC_NUM_GROUPS * nswb - 1; t >= 0 && !found; --t)
            if (p->snrg[t / nswb][t % nswb] != AAC_PNS_NONE) {
                p->snrg[t / nswb][t % nswb] = AAC_PNS_NONE;
                found = 1;
            }
        if (found) {
            int prev = 0, have = 0;
            p->any = 0;
            for (t = 0; t < AAC_NUM_GROUPS * nswb; ++t) {
                int* v = &p->snrg[t / nswb][t % nswb];
                if (*v == AAC_PNS_NONE) continue;
                if (have) {
                    if (*v > prev + 60) *v = prev + 60;
                    if (*v < prev - 60) *v = prev - 60;
                }
                prev = *v;
                have = 1;
                p->any = 1;
            }
        }
    }
    return found;
}



/* Total coded error energy of a frame's plans against the
 * encoder's current spectra, in the spectra's own domain: a
 * spectral band contributes its dequantization error, a
 * dropped band its full energy, a PNS band twice its energy
 * (the decoder's independent realisation: E + E). For a hybrid
 * (M/S) frame the caller scales by 2 to compare against an
 * L/R frame, since e_L^2 + e_R^2 = 2 * (e_M^2 + e_S^2). Used
 * by the PNS underspend fallback to choose between the PNS
 * path and the no-PNS path on measured distortion rather
 * than on bit spend, which is meaningless for noise (the
 * spectral coding of noise spends more for the same
 * perception). */
static double frame_error(const RinMediaAacEncoderV1* enc,
                          const AacChannelPlan plans[2],
                          int is_short)
{
    double err = 0.0;
    uint32_t ch;
    int b, k;
    for (ch = 0u; ch < enc->channels; ++ch) {
        const double* spec = enc->spectrum[ch];
        const int16_t* quant = enc->quant[ch];
        const AacChannelPlan* plan = &plans[ch];
        if (!is_short) {
            const uint16_t* swb =
                rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                    enc->sampling_index]];
            for (b = 0; b < (int)enc->num_swb; ++b) {
                double e = 0.0;
                for (k = swb[b]; k < swb[b + 1]; ++k)
                    e += spec[k] * spec[k];
                if (ch == 1u &&
                    (plan->cb[b] == AAC_INTENSITY_HCB ||
                     plan->cb[b] == AAC_INTENSITY_HCB2)) {
                    /* Intensity band: the decoder rebuilds this
                     * channel from channel 0's dequantised
                     * spectrum, scaled (and, for book 14,
                     * negated) by the position. Price exactly
                     * that reconstruction. */
                    double gain = pow(2.0, -0.25 * (double)plan->sf[b]);
                    double invl = 0.0;
                    if (plan->cb[b] == AAC_INTENSITY_HCB) gain = -gain;
                    if (plans[0].sf[b] >= 0 &&
                        plans[0].cb[b] >= 1 &&
                        plans[0].cb[b] <= 11)
                        invl = pow(2.0, 0.25 * (double)plans[0].sf[b]) /
                               AAC_QUANT_REF;
                    for (k = swb[b]; k < swb[b + 1]; ++k) {
                        double q = (double)enc->quant[0][k];
                        double ld = invl == 0.0 || q == 0.0 ? 0.0 :
                            (q > 0.0 ? 1.0 : -1.0) *
                            pow(fabs(q), 4.0 / 3.0) * invl;
                        double d = spec[k] - gain * ld;
                        err += d * d;
                    }
                } else if (plan->cb[b] == AAC_NOISE_HCB) {
                    err += 2.0 * e;
                } else if (plan->sf[b] < 0) {
                    err += e;
                } else {
                    double inv = pow(2.0, 0.25 * (double)plan->sf[b]) /
                                 AAC_QUANT_REF;
                    for (k = swb[b]; k < swb[b + 1]; ++k) {
                        double q = (double)quant[k];
                        double xh = q == 0.0 ? 0.0 :
                            (q > 0.0 ? 1.0 : -1.0) *
                            pow(fabs(q), 4.0 / 3.0) * inv;
                        double d = spec[k] - xh;
                        err += d * d;
                    }
                }
            }
        } else {
            const uint16_t* swb =
                rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
                    enc->sampling_index]];
            int nswb = rin_aac_num_swb_128[enc->sampling_index];
            int g, w;
            for (g = 0; g < AAC_NUM_GROUPS; ++g)
                for (b = 0; b < nswb; ++b) {
                    double e = 0.0;
                    for (w = 0; w < AAC_GROUP_LEN; ++w) {
                        int base = (g * AAC_GROUP_LEN + w) * 128;
                        for (k = base + swb[b]; k < base + swb[b + 1];
                             ++k)
                            e += spec[k] * spec[k];
                    }
                    if (ch == 1u &&
                        (plan->scb[g][b] == AAC_INTENSITY_HCB ||
                         plan->scb[g][b] == AAC_INTENSITY_HCB2)) {
                        /* Intensity pair, as in the long branch:
                         * rebuilt from channel 0's dequantised
                         * spectra of the group's windows. */
                        double gain =
                            pow(2.0, -0.25 * (double)plan->ssf[g][b]);
                        double invl = 0.0;
                        if (plan->scb[g][b] == AAC_INTENSITY_HCB)
                            gain = -gain;
                        if (plans[0].ssf[g][b] >= 0 &&
                            plans[0].scb[g][b] >= 1 &&
                            plans[0].scb[g][b] <= 11)
                            invl = pow(2.0, 0.25 *
                                       (double)plans[0].ssf[g][b]) /
                                   AAC_QUANT_REF;
                        for (w = 0; w < AAC_GROUP_LEN; ++w) {
                            int base = (g * AAC_GROUP_LEN + w) * 128;
                            for (k = base + swb[b];
                                 k < base + swb[b + 1]; ++k) {
                                double q = (double)enc->quant[0][k];
                                double ld = invl == 0.0 || q == 0.0
                                    ? 0.0 :
                                    (q > 0.0 ? 1.0 : -1.0) *
                                    pow(fabs(q), 4.0 / 3.0) * invl;
                                double d = spec[k] - gain * ld;
                                err += d * d;
                            }
                        }
                    } else if (plan->scb[g][b] == AAC_NOISE_HCB) {
                        err += 2.0 * e;
                    } else if (plan->ssf[g][b] < 0) {
                        err += e;
                    } else {
                        double inv =
                            pow(2.0, 0.25 * (double)plan->ssf[g][b]) /
                            AAC_QUANT_REF;
                        for (w = 0; w < AAC_GROUP_LEN; ++w) {
                            int base = (g * AAC_GROUP_LEN + w) * 128;
                            for (k = base + swb[b];
                                 k < base + swb[b + 1]; ++k) {
                                double q = (double)quant[k];
                                double xh = q == 0.0 ? 0.0 :
                                    (q > 0.0 ? 1.0 : -1.0) *
                                    pow(fabs(q), 4.0 / 3.0) * inv;
                                double d = spec[k] - xh;
                                err += d * d;
                            }
                        }
                    }
                }
        }
    }
    return err;
}

/* Decoded-domain spectral error of a finished long-frame
 * allocation, measured against the frame's original (pre-TNS)
 * spectra: dequantize the transmitted spectra, undo the M/S
 * rotation on M/S bands, run the decoder's all-pole TNS
 * synthesis over its region (zero state at the region start,
 * the end clamped by max_sfb and the standard's per-rate TNS
 * band limit, exactly as the decoder clamps it), and sum the
 * squared error against the original spectra. A PNS band on
 * an unshaped candidate contributes twice its original band
 * energy (the decoder's independent realisation), the model
 * frame_error uses. On a TNS-shaped candidate that charge is
 * wrong, and measurably so: the decoder generates the band's
 * noise in the transmitted (shaped) domain -- total energy
 * 2^((nrg - 64) / 2) in this domain, spread evenly over the
 * band's coefficients -- and the all-pole synthesis filter
 * then amplifies it by its own power gain, ringing it over
 * the rest of the region. The flat 2x charge prices that
 * noise as if it had been generated in the original domain
 * at the original energy with unit gain. On the sawtooth
 * pattern at 32 kbit/s per channel mono the shaped
 * candidate's PNS bands sit inside its TNS region, the true
 * post-synthesis noise cost is about 2.7 times the flat
 * charge, and the finished-candidate comparison keeps the
 * shaped candidate on every admitted frame for a net
 * 1.05 dB loss against the TNS-off stream (the unshaped
 * candidate's charge is honest: no filter, and its noise
 * energy is its own band energy). A shaped candidate's PNS
 * band is therefore charged exactly: the base error against
 * the synthesised reconstruction over the band, plus, per
 * coefficient, the transmitted noise energy per coefficient
 * times the synthesis filter's impulse-response tail energy
 * from that coefficient to the region end (1 outside the
 * region, where the decoder applies no filter).
 *
 * Neither candidate's own spectral domain predicts this
 * number: on the dense sawtooth pattern the shaped allocation's
 * error measured in the shaped domain understates the decoded
 * error by about 22 dB, because a band the shaped allocation
 * drops costs only its small whitened energy in the shaped
 * domain but its full original energy once the synthesis
 * filter is applied (a zero residual synthesises to zero).
 * The automatic TNS choice in encode_raw therefore compares
 * the shaped and unshaped candidates with this measure after
 * both have run the full allocation pipeline. */
static double decoded_error_long(const RinMediaAacEncoderV1* enc,
                                 const AacChannelPlan plans[2],
                                 const AacMsPlan* ms,
                                 const AacTnsPlan tns[2],
                                 int max_sfb,
                                 const double orig[2][1024])
{
    const uint16_t* swb =
        rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
            enc->sampling_index]];
    double recon[2][1024];
    double total = 0.0;
    uint32_t ch;
    int b, k, i, j;
    for (ch = 0u; ch < enc->channels; ++ch) {
        const AacChannelPlan* plan = &plans[ch];
        for (b = 0; b < (int)enc->num_swb; ++b)
            for (k = swb[b]; k < swb[b + 1]; ++k) {
                double q = (double)enc->quant[ch][k];
                recon[ch][k] =
                    (plan->sf[b] < 0 ||
                     plan->cb[b] == AAC_NOISE_HCB || q == 0.0)
                        ? 0.0
                        : (q > 0.0 ? 1.0 : -1.0) *
                              pow(fabs(q), 4.0 / 3.0) *
                              pow(2.0, 0.25 * (double)plan->sf[b]) /
                              AAC_QUANT_REF;
            }
    }
    if (enc->channels == 2u) {
        /* Intensity reconstruction precedes the M/S un-rotation,
         * exactly as in the decoder: channel 1's intensity bands
         * are rebuilt from channel 0's dequantised spectrum
         * (which, on those bands, is the left spectrum itself --
         * intensity and M/S never share a band). */
        const AacChannelPlan* p1 = &plans[1];
        for (b = 0; b < (int)enc->num_swb; ++b) {
            double gain;
            if (p1->cb[b] != AAC_INTENSITY_HCB &&
                p1->cb[b] != AAC_INTENSITY_HCB2)
                continue;
            gain = pow(2.0, -0.25 * (double)p1->sf[b]);
            if (p1->cb[b] == AAC_INTENSITY_HCB) gain = -gain;
            for (k = swb[b]; k < swb[b + 1]; ++k)
                recon[1][k] = recon[0][k] * gain;
        }
    }
    if (enc->channels == 2u && ms->any) {
        for (b = 0; b < (int)enc->num_swb; ++b) {
            if (!ms->used[b]) continue;
            for (k = swb[b]; k < swb[b + 1]; ++k) {
                double m = recon[0][k], s = recon[1][k];
                recon[0][k] = m + s;
                recon[1][k] = m - s;
            }
        }
    }
    for (ch = 0u; ch < enc->channels; ++ch) {
        const AacChannelPlan* plan = &plans[ch];
        double e = 0.0;
        int have_filter = tns[ch].present &&
                          tns[ch].win[0].order > 0;
        int reg_start = 0, reg_end = 0;
        double tail[1024];
        if (have_filter) {
            const AacTnsFilterPlan* f = &tns[ch].win[0];
            double par[AAC_TNS_ORDER_LONG];
            double lpc[AAC_TNS_ORDER_LONG];
            int end_band = (int)enc->num_swb;
            int top = rin_aac_tns_max_bands_1024[enc->sampling_index];
            int start, end;
            for (i = 0; i < f->order; ++i)
                par[i] = rin_aac_tns_coef_4[f->idx[i]];
            tns_step_up(par, f->order, lpc);
            if (max_sfb < end_band) end_band = max_sfb;
            if (top < end_band) end_band = top;
            start = swb[(int)enc->num_swb - f->length];
            end = swb[end_band];
            for (i = start; i < end; ++i) {
                double acc = recon[ch][i];
                int up = i - start < f->order ? i - start : f->order;
                for (j = 1; j <= up; ++j)
                    acc -= lpc[j - 1] * recon[ch][i - j];
                recon[ch][i] = acc;
            }
            /* The synthesis filter's impulse response over the
             * region and its cumulative energy: tail[m] is the
             * energy a unit impulse injected m coefficients
             * before the region end deposits inside the region
             * (see the PNS charge in the band loop below). */
            {
                double h[1024];
                int rlen = end - start;
                int m, l;
                h[0] = 1.0;
                for (m = 1; m < rlen; ++m) {
                    double acc = 0.0;
                    int up = m < f->order ? m : f->order;
                    for (l = 1; l <= up; ++l)
                        acc += lpc[l - 1] * h[m - l];
                    h[m] = -acc;
                }
                tail[0] = 1.0;
                for (m = 1; m < rlen; ++m)
                    tail[m] = tail[m - 1] + h[m] * h[m];
                reg_start = start;
                reg_end = end;
            }
        }
        for (b = 0; b < (int)enc->num_swb; ++b) {
            if (plan->cb[b] == AAC_NOISE_HCB) {
                double be = 0.0;
                for (k = swb[b]; k < swb[b + 1]; ++k)
                    be += orig[ch][k] * orig[ch][k];
                if (!have_filter) {
                    e += 2.0 * be;
                    continue;
                }
                /* Shaped candidate (see the header comment):
                 * the base error against the synthesised
                 * reconstruction over the band, plus the
                 * transmitted noise energy per coefficient
                 * spread through the synthesis filter. The
                 * plan's scalefactor on a noise band is the
                 * transmitted noise value nrg, whose band
                 * energy in this domain is 2^((nrg - 64) / 2)
                 * (pns_noise_value). */
                {
                    double en = pow(2.0, 0.5 *
                                    ((double)plan->sf[b] - 64.0));
                    double sigma2 =
                        en / (double)(swb[b + 1] - swb[b]);
                    for (k = swb[b]; k < swb[b + 1]; ++k) {
                        double d = orig[ch][k] - recon[ch][k];
                        double hg = (k >= reg_start && k < reg_end)
                                        ? tail[reg_end - 1 - k]
                                        : 1.0;
                        e += d * d + sigma2 * hg;
                    }
                }
                continue;
            }
            for (k = swb[b]; k < swb[b + 1]; ++k) {
                double d = orig[ch][k] - recon[ch][k];
                e += d * d;
            }
        }
        total += e;
    }
    return total;
}

/* ---- allocation refinement (local descent) ----
 *
 * The bisection above chooses one global scalefactor offset for
 * the whole frame. That search has cliffs: at the chosen offset
 * the frame can sit far below its budget (the offset one step
 * lower overflows), stranding bits the allocation could have
 * spent on the bands whose distortion dominates -- the dense
 * sawtooth pattern is the harness's standing example, a frame
 * whose bands are near-uniform and tip over together. The
 * refinement below is a local descent run once per frame on the
 * final allocation (after TNS shaping, PNS substitution and the
 * M/S stage, on the spectra the frame will actually transmit):
 *
 *   Phase A spends the budget the bisection left over: among
 *   all coded bands it repeatedly applies the single-step
 *   scalefactor decrease (finer quantization) with the best
 *   measured distortion gain per added bit, until no step both
 *   fits the remaining budget and reduces distortion.
 *
 *   Phase B rebalances a frame that is already at its budget:
 *   it pairs the best refinement with the cheapest coarsening
 *   (a step up on the band that loses the least distortion per
 *   freed bit) and applies both when the pair's net measured
 *   distortion improves; the pair is applied atomically (a
 *   failed or non-improving second half reverts the first).
 *
 * Distortion is the spectral dequantization error energy of
 * frame_error, evaluated per band against the encoder's current
 * spectra. A move never drops or adds a band (a step that would
 * zero a coded band out is rejected), so max_sfb is unchanged;
 * a move CAN change its band's codebook and with it the section
 * data, whose exact delta refine_try recomputes from the plan's
 * codebook array on every such move (slice 17: the descent
 * originally omitted that term, its tracked total drifted from
 * the emitted size by up to a few hundred bits on dense
 * content, and a refined frame could be emitted over its
 * budget). The scalefactor chain is revalidated with the
 * writer's own walk (sf_chain_valid mirrors write_channel's two
 * chains, including the noise preamble reach) and the frame
 * total is rechecked against the frame budget after every
 * accepted move, so the reservoir invariant the bisection
 * guarantees is preserved exactly. PNS bands are
 * not moved (their value is a noise energy, not a quantizer
 * step). Iteration caps bound the added runtime. */

#define AAC_REFINE_MAX_SPEND_MOVES 48
#define AAC_REFINE_MAX_SWAPS 16

/* The writer's chain walk, as a validity predicate: every
 * regular difference from the running previous scalefactor
 * (anchored at the global gain) and every noise difference
 * must land in the Huffman code's +-60 window, and the first
 * noise value's 9-bit preamble field (value - gain + 346)
 * must stay inside [0, 511] without the writer's last-resort
 * clamp. */
static int sf_chain_valid(const int32_t* sf, const int* cb, int n)
{
    int gg = plan_global_gain(sf, cb, n);
    int prev_sf = gg, prev_nrg = 0, noise_started = 0, prev_is = 0, i;
    for (i = 0; i < n; ++i) {
        if (cb[i] == 0) continue;
        if (cb[i] == AAC_NOISE_HCB) {
            if (!noise_started) {
                int field = (int)sf[i] - gg + 346;
                if (field < 0 || field > 511) return 0;
                noise_started = 1;
            } else {
                int d = (int)sf[i] - prev_nrg;
                if (d < -60 || d > 60) return 0;
            }
            prev_nrg = (int)sf[i];
        } else if (cb[i] == AAC_INTENSITY_HCB ||
                   cb[i] == AAC_INTENSITY_HCB2) {
            int d = (int)sf[i] - prev_is;
            if (d < -60 || d > 60) return 0;
            prev_is = (int)sf[i];
        } else {
            int d = (int)sf[i] - prev_sf;
            if (d < -60 || d > 60) return 0;
            prev_sf = (int)sf[i];
        }
    }
    return 1;
}

static int refine_nbands(const RinMediaAacEncoderV1* enc, int is_short)
{
    if (!is_short) return (int)enc->num_swb;
    return AAC_NUM_GROUPS * rin_aac_num_swb_128[enc->sampling_index];
}

static int refine_nswb128(const RinMediaAacEncoderV1* enc)
{
    return rin_aac_num_swb_128[enc->sampling_index];
}

static int32_t refine_get_sf(const AacChannelPlan* plan, int is_short,
                             int nswb128, int t)
{
    if (!is_short) return plan->sf[t];
    return plan->ssf[t / nswb128][t % nswb128];
}

static void refine_set_sf(AacChannelPlan* plan, int is_short,
                          int nswb128, int t, int32_t value)
{
    if (!is_short) plan->sf[t] = value;
    else plan->ssf[t / nswb128][t % nswb128] = value;
}

static int refine_get_cb(const AacChannelPlan* plan, int is_short,
                         int nswb128, int t)
{
    if (!is_short) return plan->cb[t];
    return plan->scb[t / nswb128][t % nswb128];
}

static void refine_set_cb(AacChannelPlan* plan, int is_short,
                          int nswb128, int t, int value)
{
    if (!is_short) plan->cb[t] = value;
    else plan->scb[t / nswb128][t % nswb128] = value;
}

/* The spectral ranges band t covers: one for a long band, one
 * per window of the group for a short band. Returns the count. */
static int refine_ranges(const RinMediaAacEncoderV1* enc, int is_short,
                         int t, int ranges[2][2])
{
    if (!is_short) {
        const uint16_t* swb =
            rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                enc->sampling_index]];
        ranges[0][0] = swb[t];
        ranges[0][1] = swb[t + 1];
        return 1;
    }
    {
        const uint16_t* swb =
            rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
                enc->sampling_index]];
        int nswb = refine_nswb128(enc);
        int g = t / nswb, b = t % nswb, w;
        for (w = 0; w < AAC_GROUP_LEN; ++w) {
            int base = (g * AAC_GROUP_LEN + w) * 128;
            ranges[w][0] = base + swb[b];
            ranges[w][1] = base + swb[b + 1];
        }
        return AAC_GROUP_LEN;
    }
}

static double refine_band_error(const RinMediaAacEncoderV1* enc,
                                uint32_t ch, int is_short, int t,
                                int32_t sf)
{
    int ranges[2][2];
    int nr = refine_ranges(enc, is_short, t, ranges);
    const double* spec = enc->spectrum[ch];
    const int16_t* quant = enc->quant[ch];
    double inv = pow(2.0, 0.25 * (double)sf) / AAC_QUANT_REF;
    double err = 0.0;
    int r, k;
    for (r = 0; r < nr; ++r)
        for (k = ranges[r][0]; k < ranges[r][1]; ++k) {
            double q = (double)quant[k];
            double xh = q == 0.0 ? 0.0 :
                (q > 0.0 ? 1.0 : -1.0) * pow(fabs(q), 4.0 / 3.0) * inv;
            double d = spec[k] - xh;
            err += d * d;
        }
    return err;
}

static size_t refine_band_cost(const RinMediaAacEncoderV1* enc,
                               uint32_t ch, int is_short, int t,
                               int* cb_out)
{
    int ranges[2][2];
    int nr = refine_ranges(enc, is_short, t, ranges);
    size_t cost = 0u;
    int cb;
    if (nr == 1)
        cb = aac_choose_book(enc->quant[ch], ranges[0][0],
                             ranges[0][1], &cost);
    else
        cb = aac_choose_book_multi(enc->quant[ch],
                                   (const int (*)[2])ranges, nr,
                                   &cost);
    *cb_out = cb;
    return cost;
}

/* Flattened chain cost of one channel plan (the same accounting
 * analyse_* stores in plan->sf_bits). */
static size_t refine_chain_bits(const RinMediaAacEncoderV1* enc,
                                const AacChannelPlan* plan,
                                int is_short)
{
    int32_t sf[64];
    int cb[64];
    int nswb128 = refine_nswb128(enc);
    int nb = refine_nbands(enc, is_short);
    int t;
    for (t = 0; t < nb; ++t) {
        sf[t] = refine_get_sf(plan, is_short, nswb128, t);
        cb[t] = refine_get_cb(plan, is_short, nswb128, t);
    }
    return sf_chain_bits(sf, cb, nb, plan_global_gain(sf, cb, nb));
}

static int refine_chain_ok(const RinMediaAacEncoderV1* enc,
                           const AacChannelPlan* plan, int is_short)
{
    int32_t sf[64];
    int cb[64];
    int nswb128 = refine_nswb128(enc);
    int nb = refine_nbands(enc, is_short);
    int t;
    for (t = 0; t < nb; ++t) {
        sf[t] = refine_get_sf(plan, is_short, nswb128, t);
        cb[t] = refine_get_cb(plan, is_short, nswb128, t);
    }
    return sf_chain_valid(sf, cb, nb);
}

/* Try moving band t of channel ch by dir (-1 finer, +1 coarser).
 * On a legal move (chain valid, band stays coded, byte-rounded
 * frame total within budget) fills *gain_out (distortion change:
 * old minus new, so positive is an improvement), *delta_out
 * (change in the byte-rounded frame total) and
 * *new_unrounded_out (the frame's exact unrounded bit count
 * after the move) and returns 1; with commit != 0 the move is
 * left applied, otherwise every touched field is restored
 * exactly. Returns 0 for an illegal move, leaving the frame
 * untouched either way. The frame total is tracked
 * incrementally: with the M/S mask, TNS data and max_sfb fixed,
 * the bit counts a scalefactor step can change are the
 * channel's own sf_bits and spectral_bits and -- when the step
 * changes the band's codebook, merging or splitting section
 * runs -- its section_bits. All three deltas are recomputed
 * exactly (the section size from the plan's whole codebook
 * array at the frame's max_sfb), so the tracked total equals
 * frame_bits() of the resulting plans bit for bit. */
static int refine_try(RinMediaAacEncoderV1* enc,
                      AacChannelPlan plans[2], int is_short,
                      int max_sfb, size_t budget_bits,
                      size_t cur_unrounded,
                      uint32_t ch, int t, int dir, int commit,
                      double* gain_out, long* delta_out,
                      size_t* new_unrounded_out)
{
    AacChannelPlan* plan = &plans[ch];
    int nswb128 = refine_nswb128(enc);
    int32_t old_sf = refine_get_sf(plan, is_short, nswb128, t);
    int old_cb = refine_get_cb(plan, is_short, nswb128, t);
    int32_t new_sf = old_sf + dir;
    int ranges[2][2];
    int nr, r, k, nsaved = 0;
    int16_t saved[1024];
    double old_err, new_err;
    size_t old_cost, new_cost;
    size_t old_sf_bits, old_spectral_bits;
    size_t old_section_bits = 0u;
    int new_cb = 0, trial_cb = 0;
    size_t total;

    if (old_cb == 0 || old_cb == AAC_NOISE_HCB) return 0;
    if (new_sf < 0 || new_sf > 255) return 0;
    nr = refine_ranges(enc, is_short, t, ranges);
    for (r = 0; r < nr; ++r)
        for (k = ranges[r][0]; k < ranges[r][1]; ++k)
            saved[nsaved++] = enc->quant[ch][k];
    old_err = refine_band_error(enc, ch, is_short, t, old_sf);
    old_cost = refine_band_cost(enc, ch, is_short, t, &trial_cb);
    old_sf_bits = plan->sf_bits;
    old_spectral_bits = plan->spectral_bits;

    /* Trial quantization at the new scalefactor. */
    {
        double scale = AAC_QUANT_REF *
                       pow(2.0, -0.25 * (double)new_sf);
        int any = 0;
        for (r = 0; r < nr; ++r)
            for (k = ranges[r][0]; k < ranges[r][1]; ++k) {
                enc->quant[ch][k] = (int16_t)quantize_value(
                    enc->spectrum[ch][k], scale);
                if (enc->quant[ch][k] != 0) any = 1;
            }
        if (!any) {
            nsaved = 0;
            for (r = 0; r < nr; ++r)
                for (k = ranges[r][0]; k < ranges[r][1]; ++k)
                    enc->quant[ch][k] = saved[nsaved++];
            return 0;
        }
    }
    new_cost = refine_band_cost(enc, ch, is_short, t, &new_cb);
    new_err = refine_band_error(enc, ch, is_short, t, new_sf);

    /* Tentative plan update for the chain and total checks.
     * A codebook change rewrites the channel's section data, so
     * its exact size under the old array is taken first. */
    if (new_cb != old_cb)
        old_section_bits = section_bits(plan, max_sfb);
    refine_set_sf(plan, is_short, nswb128, t, new_sf);
    refine_set_cb(plan, is_short, nswb128, t, new_cb);
    if (!refine_chain_ok(enc, plan, is_short)) {
        refine_set_sf(plan, is_short, nswb128, t, old_sf);
        refine_set_cb(plan, is_short, nswb128, t, old_cb);
        nsaved = 0;
        for (r = 0; r < nr; ++r)
            for (k = ranges[r][0]; k < ranges[r][1]; ++k)
                enc->quant[ch][k] = saved[nsaved++];
        return 0;
    }
    plan->sf_bits = refine_chain_bits(enc, plan, is_short);
    plan->spectral_bits = old_spectral_bits - old_cost + new_cost;
    *new_unrounded_out = cur_unrounded +
        (plan->sf_bits - old_sf_bits) +
        (plan->spectral_bits - old_spectral_bits);
    if (new_cb != old_cb)
        *new_unrounded_out += section_bits(plan, max_sfb) -
                              old_section_bits;
    total = (*new_unrounded_out + 7u) & ~(size_t)7u;
    if (total > budget_bits) {
        refine_set_sf(plan, is_short, nswb128, t, old_sf);
        refine_set_cb(plan, is_short, nswb128, t, old_cb);
        plan->sf_bits = old_sf_bits;
        plan->spectral_bits = old_spectral_bits;
        nsaved = 0;
        for (r = 0; r < nr; ++r)
            for (k = ranges[r][0]; k < ranges[r][1]; ++k)
                enc->quant[ch][k] = saved[nsaved++];
        return 0;
    }
    *gain_out = old_err - new_err;
    *delta_out = (long)total -
                 (long)((cur_unrounded + 7u) & ~(size_t)7u);
    if (!commit) {
        refine_set_sf(plan, is_short, nswb128, t, old_sf);
        refine_set_cb(plan, is_short, nswb128, t, old_cb);
        plan->sf_bits = old_sf_bits;
        plan->spectral_bits = old_spectral_bits;
        nsaved = 0;
        for (r = 0; r < nr; ++r)
            for (k = ranges[r][0]; k < ranges[r][1]; ++k)
                enc->quant[ch][k] = saved[nsaved++];
    }
    return 1;
}

/* The descent works from candidate tables evaluated once per
 * phase: after a move commits, only the moved band's own next
 * step is re-evaluated. Neighbouring bands' entries can go
 * slightly stale through scalefactor-chain coupling, but every
 * commit goes through refine_try again, which re-checks the
 * chain and the budget exactly -- a stale entry can only cause
 * a rejected commit (the entry is then dropped), never an
 * illegal frame. */
static void refine_allocation(RinMediaAacEncoderV1* enc,
                              AacChannelPlan plans[2], int is_short,
                              const AacMsPlan* ms, int max_sfb,
                              size_t budget_bits)
{
    size_t cur_unrounded = frame_bits(enc, plans, max_sfb, ms);
    size_t cur_total = (cur_unrounded + 7u) & ~(size_t)7u;
    int nb = refine_nbands(enc, is_short);
    int iter;
    if (cur_total > budget_bits) return;
    /* Phase A: spend leftover budget, best gain per bit first. */
    {
        double gain_tab[2][64];
        long delta_tab[2][64];
        int ok_tab[2][64];
        uint32_t ch;
        int t;
        for (ch = 0u; ch < enc->channels; ++ch)
            for (t = 0; t < nb; ++t) {
                size_t new_unrounded;
                ok_tab[ch][t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    ch, t, -1, 0, &gain_tab[ch][t], &delta_tab[ch][t],
                    &new_unrounded);
            }
        for (iter = 0; iter < AAC_REFINE_MAX_SPEND_MOVES; ++iter) {
            double best_ratio = 0.0;
            int best_ch = -1, best_t = -1;
            for (ch = 0u; ch < enc->channels; ++ch)
                for (t = 0; t < nb; ++t) {
                    double ratio;
                    if (!ok_tab[ch][t] || gain_tab[ch][t] <= 0.0)
                        continue;
                    ratio = gain_tab[ch][t] /
                            (double)(delta_tab[ch][t] > 0
                                         ? delta_tab[ch][t]
                                         : 1);
                    if (ratio > best_ratio) {
                        best_ratio = ratio;
                        best_ch = (int)ch;
                        best_t = t;
                    }
                }
            if (best_ch < 0) break;
            {
                double gain;
                long delta;
                size_t new_unrounded;
                if (!refine_try(enc, plans, is_short, max_sfb, budget_bits,
                                cur_unrounded, (uint32_t)best_ch,
                                best_t, -1, 1, &gain, &delta,
                                &new_unrounded)) {
                    ok_tab[best_ch][best_t] = 0;
                    continue;
                }
                cur_unrounded = new_unrounded;
                cur_total = (size_t)((long)cur_total + delta);
                /* Refresh the moved band's next step. */
                ok_tab[best_ch][best_t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    (uint32_t)best_ch, best_t, -1, 0,
                    &gain_tab[best_ch][best_t],
                    &delta_tab[best_ch][best_t], &new_unrounded);
            }
        }
    }
    /* Phase B: coarsen/refine swaps at a full budget. Each swap
     * is applied as coarsen-then-refine and kept only when the
     * two committed halves measure a net improvement; otherwise
     * both halves are reverted by their exact inverse moves
     * (requantization at the original scalefactor reproduces
     * the original coefficients deterministically). The
     * candidate tables are built once; a kept swap refreshes
     * only the two bands it touched. */
    {
        double gain_tab[2][64], loss_tab[2][64];
        long dref_tab[2][64], dcoarse_tab[2][64];
        int ok_ref[2][64], ok_coarse[2][64];
        uint32_t ch;
        int t;
        for (ch = 0u; ch < enc->channels; ++ch)
            for (t = 0; t < nb; ++t) {
                double gain;
                long delta;
                size_t new_unrounded;
                ok_ref[ch][t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    ch, t, -1, 0, &gain, &delta, &new_unrounded);
                gain_tab[ch][t] = gain;
                dref_tab[ch][t] = delta;
                ok_coarse[ch][t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    ch, t, 1, 0, &gain, &delta, &new_unrounded);
                loss_tab[ch][t] = -gain;
                dcoarse_tab[ch][t] = delta;
            }
    for (iter = 0; iter < AAC_REFINE_MAX_SWAPS; ++iter) {
        double best_net = 0.0;
        int bc_ch = -1, bc_t = -1, br_ch = -1, br_t = -1;
        {
            uint32_t cch, rch;
            int ct, rt;
            for (cch = 0u; cch < enc->channels; ++cch)
                for (ct = 0; ct < nb; ++ct) {
                    if (!ok_coarse[cch][ct]) continue;
                    for (rch = 0u; rch < enc->channels; ++rch)
                        for (rt = 0; rt < nb; ++rt) {
                            double net;
                            if (!ok_ref[rch][rt]) continue;
                            if (cch == rch && ct == rt) continue;
                            if ((long)cur_total + dcoarse_tab[cch][ct] +
                                    dref_tab[rch][rt] >
                                (long)budget_bits)
                                continue;
                            net = gain_tab[rch][rt] - loss_tab[cch][ct];
                            if (net > best_net) {
                                best_net = net;
                                bc_ch = (int)cch; bc_t = ct;
                                br_ch = (int)rch; br_t = rt;
                            }
                        }
                }
        }
        if (bc_ch < 0) break;
        {
            double gain_c = 0.0, gain_r = 0.0, gi;
            long delta_c = 0, delta_r = 0, di;
            size_t new_unrounded;
            int applied_r;
            if (!refine_try(enc, plans, is_short, max_sfb, budget_bits,
                            cur_unrounded, (uint32_t)bc_ch, bc_t, 1,
                            1, &gain_c, &delta_c, &new_unrounded))
                break;
            cur_unrounded = new_unrounded;
            cur_total = (size_t)((long)cur_total + delta_c);
            applied_r = refine_try(enc, plans, is_short, max_sfb,
                                   budget_bits, cur_unrounded,
                                   (uint32_t)br_ch, br_t, -1, 1,
                                   &gain_r, &delta_r, &new_unrounded);
            if (applied_r) {
                cur_unrounded = new_unrounded;
                cur_total = (size_t)((long)cur_total + delta_r);
            }
            if (applied_r && gain_c + gain_r > 0.0) {
                /* The swap improved the frame: keep it, and
                 * refresh the two touched bands' table entries
                 * at the new state. */
                double gain;
                long delta;
                size_t nu;
                ok_ref[bc_ch][bc_t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    (uint32_t)bc_ch, bc_t, -1, 0, &gain, &delta, &nu);
                gain_tab[bc_ch][bc_t] = gain;
                dref_tab[bc_ch][bc_t] = delta;
                ok_coarse[bc_ch][bc_t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    (uint32_t)bc_ch, bc_t, 1, 0, &gain, &delta, &nu);
                loss_tab[bc_ch][bc_t] = -gain;
                dcoarse_tab[bc_ch][bc_t] = delta;
                ok_ref[br_ch][br_t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    (uint32_t)br_ch, br_t, -1, 0, &gain, &delta, &nu);
                gain_tab[br_ch][br_t] = gain;
                dref_tab[br_ch][br_t] = delta;
                ok_coarse[br_ch][br_t] = refine_try(
                    enc, plans, is_short, max_sfb, budget_bits, cur_unrounded,
                    (uint32_t)br_ch, br_t, 1, 0, &gain, &delta, &nu);
                loss_tab[br_ch][br_t] = -gain;
                dcoarse_tab[br_ch][br_t] = delta;
                continue;
            }
            /* Revert both halves by their exact inverse moves
             * (the refine half first when it was applied), then
             * stop: the table's best pair did not survive contact
             * with the post-coarsen state. */
            if (applied_r &&
                refine_try(enc, plans, is_short, max_sfb, budget_bits,
                           cur_unrounded, (uint32_t)br_ch, br_t, 1,
                           1, &gi, &di, &new_unrounded)) {
                cur_unrounded = new_unrounded;
                cur_total = (size_t)((long)cur_total + di);
            }
            if (refine_try(enc, plans, is_short, max_sfb, budget_bits,
                           cur_unrounded, (uint32_t)bc_ch, bc_t, -1,
                           1, &gi, &di, &new_unrounded)) {
                cur_unrounded = new_unrounded;
                cur_total = (size_t)((long)cur_total + di);
            }
            break;
        }
    }
    }
}
static void run_ms_stage(RinMediaAacEncoderV1* enc,
                         AacChannelPlan plans[2],
                         const AacTnsPlan tns[2], int is_short,
                         size_t budget_bits,
                         const AacPnsPlan* pns_arg, int* delta_io,
                         int* max_sfb_io, AacMsPlan* ms)
{
    double pair_peak = 0.0;
    double pair_gate;
    int k;
    uint32_t ch;
    if (enc->channels != 2u ||
        enc->ms_mode == RIN_MEDIA_AAC_MS_OFF)
        return;
    /* The hybrid allocation gates both channels against the
     * pair's shared spectral peak: after the transform the
     * side channel is often near-silent, and gating it against
     * its own peak would spend the frame's bits coding its
     * leakage floor as if it were content. */
    for (ch = 0u; ch < 2u; ++ch)
        for (k = 0; k < 1024; ++k) {
            double a = fabs(enc->spectrum[ch][k]);
            if (a > pair_peak) pair_peak = a;
        }
    pair_gate = pair_peak * AAC_GATE_REL;
    decide_ms(enc, plans, is_short, *delta_io, pns_arg, ms);
    if (ms->any) {
        *delta_io = bisect_frame(enc, is_short, tns, ms, pns_arg,
                                 NULL, budget_bits, pair_gate, plans,
                                 max_sfb_io);
        if (pns_arg != NULL &&
            ((frame_bits(enc, plans, *max_sfb_io, ms) + 7u) &
             ~7u) > budget_bits) {
            /* The mask's discrete cost on top of the PNS fixed
             * cost can still overflow a starved budget; the
             * hybrid frame without PNS fits by the search's
             * guarantee. (The caller's underspend fallback
             * re-runs this stage with pns_arg NULL in that
             * case; this branch only keeps the frame legal if
             * the fallback does not trigger.) */
            *delta_io = bisect_frame(enc, is_short, tns, ms, NULL,
                                     NULL, budget_bits, pair_gate,
                                     plans, max_sfb_io);
        }
    }
}

/* ---- intensity stereo ---- */

/* Dequantise one coefficient exactly as the decoder does (and
 * as coded_band_stats does): sign * |q|^(4/3) * 2^(sf/4) / REF,
 * with inv precomputed as 2^(sf/4) / REF. */
static double is_dequant(int16_t qv, double inv)
{
    double q = (double)qv;
    if (q == 0.0) return 0.0;
    return (q > 0.0 ? 1.0 : -1.0) * pow(fabs(q), 4.0 / 3.0) * inv;
}

/* Fit one intensity band: given the two channels' true spectra
 * (el / er / c their energies and cross-correlation), the left
 * channel's dequantised spectrum at the working allocation
 * (summarised by eld = sum of squares and cd = its correlation
 * with the right spectrum), and the previous intensity position
 * (the is chain's running value), choose the position and phase
 * minimising the decoded-domain reconstruction error
 * sum (R - g * Ldec)^2 = er - 2 g cd + g^2 eld over the
 * quantised gains g = +/-2^(-pos/4). The position is clamped
 * to +-60 and to +-60 steps of the previous position, the
 * chain code's reach. Returns 1 and fills *pos_out / *inv_out /
 * *err_out (the minimised error) on success, 0 when no scalar
 * fit exists (no dequantised left energy, or zero correlation
 * to fit). In force mode the fit falls back to the true
 * spectra's energy ratio when the dequantised fit degenerates. */
static int is_fit_band(double el, double er, double c,
                       double eld, double cd, int prev_is,
                       int force, int32_t* pos_out, uint8_t* inv_out,
                       double* err_out)
{
    double g, posr;
    int inv, p0, dp, best_pos = 0;
    double best_err = -1.0;
    if (eld > 0.0 && cd != 0.0) {
        g = cd / eld;
        inv = g < 0.0;
        posr = -4.0 * log2(fabs(g));
    } else if (force && el > 0.0 && er > 0.0) {
        inv = c < 0.0;
        posr = 2.0 * log2(el / er);
    } else {
        return 0;
    }
    p0 = (int)lrint(posr);
    for (dp = -1; dp <= 1; ++dp) {
        int p = p0 + dp;
        double gh, ei;
        if (p < -60) p = -60;
        if (p > 60) p = 60;
        if (p < prev_is - 60) p = prev_is - 60;
        if (p > prev_is + 60) p = prev_is + 60;
        gh = (inv ? -1.0 : 1.0) * pow(2.0, -0.25 * (double)p);
        ei = er - 2.0 * gh * cd + gh * gh * eld;
        if (eld <= 0.0) {
            /* Force fallback: price against the true spectra. */
            double gt = (inv ? -1.0 : 1.0) *
                        pow(2.0, -0.25 * (double)p);
            ei = er - 2.0 * gt * c + gt * gt * el;
        }
        if (best_err < 0.0 || ei < best_err) {
            best_err = ei;
            best_pos = p;
        }
    }
    *pos_out = best_pos;
    *inv_out = (uint8_t)inv;
    *err_out = best_err;
    return 1;
}

/* Decide this frame's intensity bands from the working
 * allocation (plans + quantizers describe the coded form the
 * decision is measured against; the spectra are the current
 * ones, in which non-M/S bands still hold the channels' own
 * spectra). Eligibility and the automatic decision are as
 * documented in the header: high bands only, never on an M/S
 * or PNS band, the left band coded spectrally, a shape
 * correlation gate, and the reconstruction error of the fitted
 * position no worse than the right band's own coded error at
 * the working allocation while the substitution frees bits
 * (the right band's spectral and scalefactor-chain cost
 * against the position's chain cost; section-run and
 * next-band chain effects are second-order and, following the
 * M/S decision's precedent, not priced here -- the finished
 * frame's exact comparison in run_intensity_stage is the
 * arbiter). Force mode engages every structurally eligible
 * band. */
static void decide_intensity(const RinMediaAacEncoderV1* enc,
                             const AacChannelPlan plans[2],
                             int is_short, const AacMsPlan* ms,
                             AacIntensityPlan* ip)
{
    const int force =
        enc->intensity_mode == RIN_MEDIA_AAC_INTENSITY_FORCE;
    const double* spec0 = enc->spectrum[0];
    const double* spec1 = enc->spectrum[1];
    memset(ip, 0, sizeof *ip);
    if (!is_short) {
        const uint16_t* swb =
            rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                enc->sampling_index]];
        int prev_is = 0;
        int prev_sf1 = plan_global_gain(plans[1].sf, plans[1].cb,
                                        (int)enc->num_swb);
        int b, k;
        for (b = 0; b < (int)enc->num_swb; ++b) {
            int cb0 = plans[0].cb[b], cb1 = plans[1].cb[b];
            double lo_freq = (double)swb[b] *
                             (double)enc->sample_rate / 2048.0;
            int eligible = lo_freq >= AAC_INTENSITY_MIN_FREQ &&
                           cb0 >= 1 && cb0 <= 11 &&
                           cb1 != AAC_NOISE_HCB &&
                           !(ms != NULL && ms->used[b]);
            if (eligible) {
                double el = 0.0, er = 0.0, c = 0.0;
                double eld = 0.0, cd = 0.0, errl = 0.0, errr;
                double invl = pow(2.0, 0.25 * (double)plans[0].sf[b]) /
                              AAC_QUANT_REF;
                int32_t pos = 0;
                uint8_t inv = 0u;
                double erri = 0.0;
                for (k = swb[b]; k < swb[b + 1]; ++k) {
                    double l = spec0[k], r = spec1[k];
                    double ld = is_dequant(enc->quant[0][k], invl);
                    double d = l - ld;
                    el += l * l;
                    er += r * r;
                    c += l * r;
                    eld += ld * ld;
                    cd += r * ld;
                    errl += d * d;
                }
                if (el <= 0.0 || er <= 0.0)
                    eligible = 0;
                if (eligible && !force &&
                    fabs(c) < AAC_INTENSITY_MIN_CORR * sqrt(el * er))
                    eligible = 0;
                if (eligible &&
                    !is_fit_band(el, er, c, eld, cd, prev_is, force,
                                 &pos, &inv, &erri))
                    eligible = 0;
                if (eligible && !force) {
                    size_t spec_r = 0u, is_cost;
                    if (plans[1].sf[b] >= 0) {
                        double invr =
                            pow(2.0, 0.25 * (double)plans[1].sf[b]) /
                            AAC_QUANT_REF;
                        errr = 0.0;
                        for (k = swb[b]; k < swb[b + 1]; ++k) {
                            double rd = is_dequant(enc->quant[1][k],
                                                   invr);
                            double d = spec1[k] - rd;
                            errr += d * d;
                        }
                        (void)aac_choose_book(enc->quant[1], swb[b],
                                              swb[b + 1], &spec_r);
                        spec_r += (size_t)rin_aac_sf_bits[
                            plans[1].sf[b] - prev_sf1 + 60];
                    } else {
                        errr = er;
                    }
                    is_cost = (size_t)rin_aac_sf_bits[pos - prev_is +
                                                      60];
                    if (!(errl + erri <= errl + errr &&
                          spec_r > is_cost))
                        eligible = 0;
                }
                if (eligible) {
                    ip->used[b] = 1u;
                    ip->pos[b] = pos;
                    ip->inv[b] = inv;
                    ip->any = 1;
                    prev_is = pos;
                }
            }
            if (cb1 >= 1 && cb1 <= 11) prev_sf1 = plans[1].sf[b];
        }
    } else {
        const uint16_t* swb =
            rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[
                enc->sampling_index]];
        int nswb = rin_aac_num_swb_128[enc->sampling_index];
        int prev_is = 0;
        int prev_sf1 = plan_global_gain_short(&plans[1]);
        int g, b, w, k;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < nswb; ++b) {
                int cb0 = plans[0].scb[g][b], cb1 = plans[1].scb[g][b];
                double lo_freq = (double)swb[b] *
                                 (double)enc->sample_rate / 256.0;
                int eligible = lo_freq >= AAC_INTENSITY_MIN_FREQ &&
                               cb0 >= 1 && cb0 <= 11 &&
                               cb1 != AAC_NOISE_HCB &&
                               !(ms != NULL && ms->sused[g][b]);
                if (eligible) {
                    double el = 0.0, er = 0.0, c = 0.0;
                    double eld = 0.0, cd = 0.0, errl = 0.0, errr;
                    double invl =
                        pow(2.0, 0.25 * (double)plans[0].ssf[g][b]) /
                        AAC_QUANT_REF;
                    int32_t pos = 0;
                    uint8_t inv = 0u;
                    double erri = 0.0;
                    for (w = 0; w < AAC_GROUP_LEN; ++w) {
                        int base = (g * AAC_GROUP_LEN + w) * 128;
                        for (k = base + swb[b]; k < base + swb[b + 1];
                             ++k) {
                            double l = spec0[k], r = spec1[k];
                            double ld = is_dequant(enc->quant[0][k],
                                                   invl);
                            double d = l - ld;
                            el += l * l;
                            er += r * r;
                            c += l * r;
                            eld += ld * ld;
                            cd += r * ld;
                            errl += d * d;
                        }
                    }
                    if (el <= 0.0 || er <= 0.0)
                        eligible = 0;
                    if (eligible && !force &&
                        fabs(c) <
                            AAC_INTENSITY_MIN_CORR * sqrt(el * er))
                        eligible = 0;
                    if (eligible &&
                        !is_fit_band(el, er, c, eld, cd, prev_is,
                                     force, &pos, &inv, &erri))
                        eligible = 0;
                    if (eligible && !force) {
                        size_t spec_r = 0u, is_cost;
                        if (plans[1].ssf[g][b] >= 0) {
                            double invr = pow(
                                2.0, 0.25 *
                                (double)plans[1].ssf[g][b]) /
                                AAC_QUANT_REF;
                            int ranges[AAC_GROUP_LEN][2];
                            errr = 0.0;
                            for (w = 0; w < AAC_GROUP_LEN; ++w) {
                                int base =
                                    (g * AAC_GROUP_LEN + w) * 128;
                                ranges[w][0] = base + swb[b];
                                ranges[w][1] = base + swb[b + 1];
                                for (k = ranges[w][0];
                                     k < ranges[w][1]; ++k) {
                                    double rd = is_dequant(
                                        enc->quant[1][k], invr);
                                    double d = spec1[k] - rd;
                                    errr += d * d;
                                }
                            }
                            (void)aac_choose_book_multi(
                                enc->quant[1],
                                (const int (*)[2])ranges,
                                AAC_GROUP_LEN, &spec_r);
                            spec_r += (size_t)rin_aac_sf_bits[
                                plans[1].ssf[g][b] - prev_sf1 + 60];
                        } else {
                            errr = er;
                        }
                        is_cost = (size_t)rin_aac_sf_bits[pos -
                                                          prev_is +
                                                          60];
                        if (!(errl + erri <= errl + errr &&
                              spec_r > is_cost))
                            eligible = 0;
                    }
                    if (eligible) {
                        ip->sused[g][b] = 1u;
                        ip->spos[g][b] = pos;
                        ip->sinv[g][b] = inv;
                        ip->any = 1;
                        prev_is = pos;
                    }
                }
                if (cb1 >= 1 && cb1 <= 11)
                    prev_sf1 = plans[1].ssf[g][b];
            }
    }
}

/* Run the intensity stage on the frame's finished allocation:
 * decide the candidate bands, re-run the offset search with
 * the intensity plan (the freed right-channel bits are respent
 * across the frame), and -- in automatic mode -- keep the
 * result only when the finished frame's measured decoded error
 * beats the same frame without intensity, restoring the
 * pre-stage allocation exactly otherwise. Long frames are
 * compared with decoded_error_long (the decoder's own
 * reconstruction, intensity included, against the frame's true
 * L/R spectra); short frames with frame_error, the measure the
 * PNS fallback uses (its M/S-domain bias is common to both
 * candidates of the same frame). Returns 1 when intensity is
 * in effect on return. The stage never runs on a TNS-shaped
 * frame: the decoder applies the right channel's TNS synthesis
 * to the intensity-rebuilt spectrum, and the encoder's
 * per-channel shaping model does not price that composition,
 * so the tools are kept mutually exclusive per frame. */
static int run_intensity_stage(RinMediaAacEncoderV1* enc,
                               AacChannelPlan plans[2],
                               const AacTnsPlan tns[2],
                               int is_short, size_t budget_bits,
                               const AacMsPlan* ms,
                               const AacPnsPlan* pns_arg,
                               int* delta_io, int* max_sfb_io,
                               AacIntensityPlan* ip)
{
    AacChannelPlan saved_plans[2];
    int16_t saved_quant[2][1024];
    int saved_delta = *delta_io, saved_msfb = *max_sfb_io;
    double orig[2][1024];
    double err_before = 0.0;
    uint32_t ch;
    int k;

    memset(ip, 0, sizeof *ip);
    if (enc->channels != 2u ||
        enc->intensity_mode == RIN_MEDIA_AAC_INTENSITY_OFF ||
        tns[0].present || tns[1].present)
        return 0;
    decide_intensity(enc, plans, is_short, ms, ip);
    if (!ip->any) return 0;

    if (enc->intensity_mode != RIN_MEDIA_AAC_INTENSITY_FORCE) {
        if (!is_short) {
            /* True L/R spectra for the decoded-domain measure:
             * the current spectra hold M/S views on M/S bands,
             * which the measure's un-rotation expects to undo
             * from the reconstruction side, so invert the views
             * here (L = M + S, R = M - S on M/S bands). */
            const uint16_t* swb =
                rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                    enc->sampling_index]];
            int b;
            for (ch = 0u; ch < 2u; ++ch)
                memcpy(orig[ch], enc->spectrum[ch],
                       sizeof orig[ch]);
            if (ms != NULL && ms->any)
                for (b = 0; b < (int)enc->num_swb; ++b) {
                    if (!ms->used[b]) continue;
                    for (k = swb[b]; k < swb[b + 1]; ++k) {
                        double m = orig[0][k], s = orig[1][k];
                        orig[0][k] = m + s;
                        orig[1][k] = m - s;
                    }
                }
            err_before = decoded_error_long(
                enc, plans, ms, tns, *max_sfb_io,
                (const double (*)[1024])orig);
        } else {
            err_before = frame_error(enc, plans, is_short);
        }
        saved_plans[0] = plans[0];
        saved_plans[1] = plans[1];
        for (ch = 0u; ch < 2u; ++ch)
            memcpy(saved_quant[ch], enc->quant[ch],
                   sizeof saved_quant[ch]);
    }
    *delta_io = bisect_frame(enc, is_short, tns, ms,
                             (const AacPnsPlan*)pns_arg, ip,
                             budget_bits, 0.0, plans, max_sfb_io);
    if (enc->intensity_mode == RIN_MEDIA_AAC_INTENSITY_FORCE)
        return 1;
    {
        double err_after = !is_short
            ? decoded_error_long(enc, plans, ms, tns, *max_sfb_io,
                                 (const double (*)[1024])orig)
            : frame_error(enc, plans, is_short);
        if (err_after < err_before) return 1;
    }
    /* The re-allocation did not pay: restore the pre-stage
     * allocation exactly. */
    plans[0] = saved_plans[0];
    plans[1] = saved_plans[1];
    for (ch = 0u; ch < 2u; ++ch)
        memcpy(enc->quant[ch], saved_quant[ch],
               sizeof saved_quant[ch]);
    *delta_io = saved_delta;
    *max_sfb_io = saved_msfb;
    memset(ip, 0, sizeof *ip);
    return 0;
}

/* The allocation stages that follow a frame's TNS decision:
 * PNS substitution, the M/S stage, the PNS underspend fallback
 * and the allocation refinement, run on the encoder's current
 * spectra and working allocation (plans, with *delta_io /
 * *max_sfb_io carrying the allocation in and out). Extracted
 * from encode_raw so the automatic TNS choice can run them for
 * both the shaped and the unshaped candidate and keep the
 * better one; a single run is exactly the behaviour the code
 * had inline. On entry *ms is zeroed and *pns_active_io is 0. */
static void run_frame_stages(RinMediaAacEncoderV1* enc,
                             AacChannelPlan plans[2],
                             const AacTnsPlan tns[2],
                             int is_short, size_t budget_bits,
                             size_t refine_budget_bits,
                             const AacPnsElig elig[2],
                             int* delta_io, int* max_sfb_io,
                             AacMsPlan* ms, AacPnsPlan pns[2],
                             int* pns_active_io)
{
    double saved_spec[2][1024];
    size_t saved_bits;
    int delta = *delta_io;
    int max_sfb = *max_sfb_io;
    int pns_active = 0;
    uint32_t ch;

    /* Snapshot of the pre-PNS spectra and frame size for the
     * underspend fallback below. */
    {
        uint32_t c2;
        for (c2 = 0u; c2 < enc->channels; ++c2)
            memcpy(saved_spec[c2], enc->spectrum[c2],
                   sizeof saved_spec[c2]);
    }
    saved_bits = (frame_bits(enc, plans, max_sfb, NULL) + 7u) &
                 ~(size_t)7u;

    /* Perceptual noise substitution: decided per channel on
     * the working allocation -- the automatic gate measures
     * each flat band's coded quality there -- and before M/S,
     * so the two tools partition the frame's bands (they are
     * mutually exclusive per band). When any band is
     * substituted the allocation is re-run with the PNS plans
     * so the noise chain's bits are charged to the same frame
     * budget and the freed spectral budget is redistributed. */
    if (enc->pns_mode != RIN_MEDIA_AAC_PNS_OFF) {
        decide_pns(enc, plans, is_short, elig, budget_bits, pns);
        pns_active = pns[0].any ||
                     (enc->channels == 2u && pns[1].any);
        if (pns_active) {
            delta = bisect_frame(enc, is_short, tns, NULL, pns,
                                 NULL, budget_bits, 0.0, plans,
                                 &max_sfb);
            /* A substituted band's cost does not depend on the
             * allocation offset, so at a starved budget the
             * offset search alone cannot guarantee the fit:
             * un-substitute from the top until the byte-rounded
             * frame fits. The loop terminates at the latest
             * with the pre-PNS frame, which fits by the
             * search's own guarantee. */
            while (((frame_bits(enc, plans, max_sfb, NULL) + 7u) &
                    ~7u) > budget_bits) {
                int removed = 0;
                for (ch = 0u; ch < enc->channels; ++ch)
                    removed |= pns_drop_highest(enc, &pns[ch],
                                                is_short);
                if (!removed) break;
                pns_active = pns[0].any ||
                             (enc->channels == 2u && pns[1].any);
                delta = bisect_frame(enc, is_short, tns, NULL,
                                     pns_active ? pns : NULL, NULL,
                                     budget_bits, 0.0, plans,
                                     &max_sfb);
            }
        }
    }

    /* Mid/side stereo: decided on the (possibly TNS-shaped)
     * spectra at the working allocation, because the decoder
     * reconstructs L/R from M/S before applying its TNS
     * synthesis filters -- the transmitted TNS data describes
     * the L/R shaping, and the M/S transform applies to the
     * shaped spectra. When a band chooses M/S the spectra are
     * replaced band-wise and the allocation is re-run exactly
     * on the hybrid spectra, with the mask bits charged to the
     * same frame budget. When no band chooses M/S (or M/S is
     * off) the spectra and plans are untouched, so the output
     * is bit-identical to the pre-MS encoder. */
    run_ms_stage(enc, plans, tns, is_short, budget_bits,
                 pns_active ? pns : NULL, &delta, &max_sfb, ms);

    /* PNS underspend fallback (automatic mode only; force
     * mode means what it says). The offset search assumes the
     * frame size is non-increasing in the offset, but the
     * allocation has cliffs (a one-step offset change can drop
     * a whole set of similar bands at once), so a search can
     * strand on a high offset whose frame spends little of
     * the budget while a much lower offset would also fit.
     * PNS adds a fixed cost (sections plus the noise chain)
     * that can push the hybrid search over a cliff edge it
     * would otherwise land inside -- measured on the -30 dBFS
     * sawtooth pattern at 64 kbit/s per channel, whose first
     * frame collapsed from 331 to 92 bytes (0.2 dB) with PNS
     * while the M/S-only path spent 2647 of its 2730-bit
     * budget at an offset 20 steps lower. When the PNS path
     * both underspends the budget badly and spends less than
     * the pre-PNS frame did, re-run the allocation and the
     * M/S stage without PNS and keep whichever result has
     * the lower measured distortion (frame_error; bit spend
     * itself is no quality measure for noise, whose spectral
     * coding spends more for the same perception, so purely
     * efficient PNS frames -- whose distortion wins -- are
     * untouched). */
    if (pns_active && enc->pns_mode == RIN_MEDIA_AAC_PNS_AUTO) {
        size_t final_bits = (frame_bits(enc, plans, max_sfb,
                                        ms) + 7u) & ~(size_t)7u;
        if (final_bits * 4u < budget_bits * 3u &&
            final_bits < saved_bits) {
            double err_pns = frame_error(enc, plans, is_short) *
                             (ms->any ? 2.0 : 1.0);
            double hyb_spec[2][1024];
            AacMsPlan hyb_ms = *ms;
            int hyb_delta = delta, hyb_msfb = max_sfb;
            uint32_t c2;
            for (c2 = 0u; c2 < enc->channels; ++c2)
                memcpy(hyb_spec[c2], enc->spectrum[c2],
                       sizeof hyb_spec[c2]);
            for (c2 = 0u; c2 < enc->channels; ++c2)
                memcpy(enc->spectrum[c2], saved_spec[c2],
                       sizeof saved_spec[c2]);
            memset(ms, 0, sizeof *ms);
            delta = bisect_frame(enc, is_short, tns, NULL, NULL,
                                 NULL, budget_bits, 0.0, plans,
                                 &max_sfb);
            run_ms_stage(enc, plans, tns, is_short, budget_bits,
                         NULL, &delta, &max_sfb, ms);
            if (frame_error(enc, plans, is_short) *
                    (ms->any ? 2.0 : 1.0) >= err_pns) {
                /* The PNS path was better after all: restore
                 * it (spectra, mask plan) and re-derive its
                 * allocation exactly. */
                double pair_peak = 0.0, pair_gate = 0.0;
                int k;
                for (c2 = 0u; c2 < enc->channels; ++c2)
                    memcpy(enc->spectrum[c2], hyb_spec[c2],
                           sizeof hyb_spec[c2]);
                *ms = hyb_ms;
                delta = hyb_delta;
                max_sfb = hyb_msfb;
                if (ms->any) {
                    for (c2 = 0u; c2 < enc->channels; ++c2)
                        for (k = 0; k < 1024; ++k) {
                            double a = fabs(enc->spectrum[c2][k]);
                            if (a > pair_peak) pair_peak = a;
                        }
                    pair_gate = pair_peak * AAC_GATE_REL;
                }
                delta = bisect_frame(enc, is_short, tns,
                                     ms->any ? ms : NULL, pns, NULL,
                                     budget_bits, pair_gate, plans,
                                     &max_sfb);
            } else {
                pns_active = 0;
            }
        }
    }

    /* Allocation refinement: a local descent over per-band
     * scalefactor steps on this final allocation (see the
     * section above refine_allocation). It only ever moves
     * within the frame budget the searches above guaranteed,
     * so the reservoir accounting in encode_raw is unaffected.
     * It is skipped on TNS-shaped frames: the descent's
     * distortion is measured in the transmitted (shaped)
     * spectral domain, but the decoder's inverse TNS filter
     * re-weights each band's error by its own synthesis gain,
     * so shaped-domain moves are not output-domain
     * improvements -- measured on the sawtooth pattern at
     * 128 kbit/s per channel, refining the shaped allocation
     * cost 1.0 dB of output SNR while refining the same frame
     * unshaped gained 1.9 dB. (The automatic TNS choice in
     * encode_raw compares finished candidates in the decoded
     * domain, so a shaped frame is never kept on the strength
     * of its shaped-domain numbers.) */
    if (!tns[0].present &&
        (enc->channels == 1u || !tns[1].present))
        refine_allocation(enc, plans, is_short, ms, max_sfb,
                          refine_budget_bits);

    /* Intensity stereo runs LAST, on the refined allocation:
     * its keep/revert comparison (inside the stage) is then
     * against the allocation the frame would otherwise ship --
     * refinement included -- and a kept candidate has beaten
     * exactly that in measured decoded error. Running it
     * before refinement instead measured a candidate that had
     * silently forfeited the refinement against one that had
     * not, which cost the music-like harness signal about
     * 1.5 dB at 32 kbit/s per channel. The descent itself
     * never sees an intensity plan (it prices a band of
     * channel 0 against channel 0 alone, but an intensity
     * band's step also moves the right channel's rebuilt
     * spectrum), so a kept intensity frame is unrefined --
     * the price of the tool, paid only when the measured
     * comparison says it is worth it. */
    {
        AacIntensityPlan ip;
        (void)run_intensity_stage(enc, plans, tns, is_short,
                                  budget_bits, ms,
                                  pns_active ? pns : NULL, &delta,
                                  &max_sfb, &ip);
    }

    *delta_io = delta;
    *max_sfb_io = max_sfb;
    *pns_active_io = pns_active;
}

static int encode_raw(RinMediaAacEncoderV1* enc, const int16_t* pcm,
                      uint8_t* output, size_t output_capacity,
                      size_t* bytes_written)
{
    AacChannelPlan plans[2];
    AacTnsPlan tns[2];
    AacMsPlan ms;
    AacPnsPlan pns[2];
    AacPnsElig elig[2];
    int pns_active = 0;
    size_t budget_bits, hard_bits, avg_bits, reservoir_max;
    int max_sfb = 1;
    int delta;
    int seq, is_short, attack;
    uint32_t ch;
    AacBitWriter bw;

    memset(&ms, 0, sizeof ms);

    /* Analysis segments (overlap history + current frame) drive
     * both the transient detector and the transforms. The window
     * sequence is chosen per element (shared by both channels of
     * a pair, as the common-window syntax requires). */
    for (ch = 0u; ch < enc->channels; ++ch)
        build_segment(enc, pcm, enc->channels, ch, seg_ptr(enc, ch));
    attack = detect_attack(seg_ptr(enc, 0u),
                           enc->channels == 2u ? seg_ptr(enc, 1u)
                                               : NULL,
                           enc->channels);
    seq = choose_sequence(enc, attack);
    is_short = (seq == AAC_SEQ_EIGHT_SHORT);
    for (ch = 0u; ch < enc->channels; ++ch) {
        if (is_short)
            compute_mdct_short(enc, seg_ptr(enc, ch),
                               enc->spectrum[ch]);
        else
            compute_mdct_long(enc, seg_ptr(enc, ch), seq,
                              enc->spectrum[ch]);
    }

    /* PNS flatness eligibility is measured on the raw spectra,
     * before any TNS shaping; it also drives the exclusion of
     * noise-like bands from the TNS analysis below. */
    if (enc->pns_mode != RIN_MEDIA_AAC_PNS_OFF)
        pns_eligibility(enc, is_short, elig);

    /* Frame budget: the per-frame average plus whatever the bit
     * reservoir has banked, never above the 6144 bits/channel
     * hard maximum. avg_bits is the configured average capped at
     * the hard maximum; the reservoir capacity is the headroom
     * between them, so at the maximum bitrate the reservoir is
     * always empty and behaviour matches a per-frame cap. */
    avg_bits = (size_t)enc->bitrate_per_channel * enc->channels *
               1024u / enc->sample_rate;
    hard_bits = 6144u * enc->channels;
    if (avg_bits > hard_bits) avg_bits = hard_bits;
    reservoir_max = hard_bits - avg_bits;
    budget_bits = avg_bits + (size_t)enc->reservoir_bits;
    if (budget_bits > hard_bits) budget_bits = hard_bits;

    /* Allocation runs on the unshaped spectra first. In
     * automatic mode that first pass doubles as the frame-level
     * TNS gate (see the gate comment with the TNS constants):
     * shaping is considered only for a bit-constrained frame
     * (chosen offset above the nominal operating point), or
     * unconditionally in force-on mode. When a filter engages,
     * the spectra are shaped in place and the allocation is
     * re-run on them, so the masking allocation, quantization
     * and book selection all see the shaped spectrum and the
     * TNS bits are charged to the same frame budget. When no
     * filter engages the spectra are untouched and the first
     * pass stands -- the off and auto-off paths are bit-exact
     * with the pre-TNS encoder. */
    for (ch = 0u; ch < enc->channels; ++ch) {
        int w;
        tns[ch].present = 0;
        tns[ch].bits = 1u;
        for (w = 0; w < 8; ++w) {
            tns[ch].win[w].length = 0;
            tns[ch].win[w].order = 0;
        }
    }
    delta = bisect_frame(enc, is_short, tns, NULL, NULL,
                         NULL, budget_bits, 0.0, plans, &max_sfb);
    {
        int engaged = 0;
        /* The unshaped pass's spectra, plans and quantized
         * values, snapshotted in automatic mode before any
         * shaping so the unshaped candidate of the choice
         * below can be restored exactly. */
        double orig_spec[2][1024];
        int16_t quant_u[2][1024];
        AacChannelPlan plans_u[2];
        int delta_u = delta, max_sfb_u = max_sfb;
        int choose = 0;
        if (enc->tns_mode == RIN_MEDIA_AAC_TNS_FORCE_ON ||
            (enc->tns_mode == RIN_MEDIA_AAC_TNS_AUTO && delta > 0)) {
            if (enc->tns_mode == RIN_MEDIA_AAC_TNS_AUTO) {
                uint32_t c2;
                for (c2 = 0u; c2 < enc->channels; ++c2) {
                    memcpy(orig_spec[c2], enc->spectrum[c2],
                           sizeof orig_spec[c2]);
                    memcpy(quant_u[c2], enc->quant[c2],
                           sizeof quant_u[c2]);
                }
                plans_u[0] = plans[0];
                plans_u[1] = plans[1];
            }
            for (ch = 0u; ch < enc->channels; ++ch) {
                tns_plan_channel(enc, ch, is_short,
                                 enc->pns_mode != RIN_MEDIA_AAC_PNS_OFF
                                     ? &elig[ch] : NULL,
                                 &tns[ch]);
                if (tns[ch].present) engaged = 1;
            }
            if (engaged) {
                delta = bisect_frame(enc, is_short, tns, NULL,
                                     NULL, NULL, budget_bits, 0.0,
                                     plans, &max_sfb);
                choose = enc->tns_mode == RIN_MEDIA_AAC_TNS_AUTO &&
                         !is_short;
            }
        }
        if (!choose) {
            run_frame_stages(enc, plans, tns, is_short,
                             budget_bits, budget_bits, elig,
                             &delta, &max_sfb, &ms, pns,
                             &pns_active);
        } else {
            /* Automatic TNS choice (long frames): the gate
             * above is only an admission test -- both the
             * shaped and the unshaped candidate now run the
             * full allocation pipeline, and the frame keeps
             * the candidate whose decoded-domain error
             * (decoded_error_long, measured through the
             * decoder's own M/S un-rotation and TNS synthesis)
             * is lower. The per-window gain gate cannot make
             * this call: its prediction gain is real on the
             * dense pattern (about 18 dB of spectral
             * flattening), yet the shaped allocation drops
             * most of the TNS region's bands against the
             * frame-peak gate (their whitened peaks fall under
             * it), and a dropped band's absence costs its full
             * original energy after synthesis -- error no
             * downstream stage can repair, while the unshaped
             * candidate's dominant error sits in coded bands
             * the M/S stage and the refinement do repair.
             * Comparing finished candidates in the decoded
             * domain prices both effects exactly. Each
             * candidate is byte-identical to what the encoder
             * would have emitted on that path alone; the
             * choice only selects between them. Short frames
             * keep the gate's decision (their protection is
             * the window gate's resonator rejection, and the
             * click train's numbers are pinned to it). */
            double spec_a[2][1024];
            int16_t quant_a[2][1024];
            AacChannelPlan plans_a[2];
            AacMsPlan ms_a;
            AacPnsPlan pns_a[2];
            AacTnsPlan tns_none[2];
            int delta_a, max_sfb_a, pns_active_a;
            double err_s, err_u;
            int take_a;
            uint32_t c2;
            run_frame_stages(enc, plans, tns, is_short,
                             budget_bits, budget_bits, elig,
                             &delta, &max_sfb, &ms, pns,
                             &pns_active);
            err_s = decoded_error_long(
                enc, plans, &ms, tns, max_sfb,
                (const double (*)[1024])orig_spec);
            /* Snapshot the shaped candidate's finished state. */
            for (c2 = 0u; c2 < enc->channels; ++c2) {
                memcpy(spec_a[c2], enc->spectrum[c2],
                       sizeof spec_a[c2]);
                memcpy(quant_a[c2], enc->quant[c2],
                       sizeof quant_a[c2]);
            }
            plans_a[0] = plans[0];
            plans_a[1] = plans[1];
            ms_a = ms;
            pns_a[0] = pns[0];
            pns_a[1] = pns[1];
            delta_a = delta;
            max_sfb_a = max_sfb;
            pns_active_a = pns_active;
            /* Restore the unshaped candidate and run it. */
            memset(tns_none, 0, sizeof tns_none);
            tns_none[0].bits = 1u;
            tns_none[1].bits = 1u;
            for (c2 = 0u; c2 < enc->channels; ++c2) {
                memcpy(enc->spectrum[c2], orig_spec[c2],
                       sizeof orig_spec[c2]);
                memcpy(enc->quant[c2], quant_u[c2],
                       sizeof quant_u[c2]);
            }
            plans[0] = plans_u[0];
            plans[1] = plans_u[1];
            delta = delta_u;
            max_sfb = max_sfb_u;
            memset(&ms, 0, sizeof ms);
            pns_active = 0;
            run_frame_stages(enc, plans, tns_none, is_short,
                             budget_bits, budget_bits, elig,
                             &delta, &max_sfb, &ms, pns,
                             &pns_active);
            err_u = decoded_error_long(
                enc, plans, &ms, tns_none, max_sfb,
                (const double (*)[1024])orig_spec);
            /* The choice is purely by decoded error: both
             * candidates are exactly accounted (the refinement
             * tracks the section-bit delta of a codebook change
             * since slice 17) and each fits the frame budget by
             * the pipeline's construction, so no budget guard
             * belongs here. (Slice 16 carried a reduced-budget
             * re-run of the unshaped candidate plus a shaped
             * fallback against the refinement's accounting
             * drift; the root fix made both unnecessary.) */
            take_a = err_s < err_u;
            if (take_a && enc->reservoir_bits == 0u) {
                /* Empty-reservoir guard (slice 28): with the
                 * reservoir empty the frame is funded by its
                 * average share alone, and bits the unshaped
                 * candidate leaves unspent are the only funding
                 * the next frames can bank. A shaped win that
                 * costs more bits than the unshaped candidate
                 * must therefore be overwhelming -- at least
                 * 6 dB of decoded error -- before it may spend
                 * that bank. Measured on the sawtooth pattern
                 * at 64 kbit/s per channel stereo: frame 1's
                 * shaped candidate wins locally (error 2.06
                 * against 4.76) but spends 2647 bits against
                 * the unshaped candidate's 1473; the drained
                 * reservoir then funds the next long frame at
                 * 5070 bits instead of 6238, and that frame's
                 * decoded error rises 6.8-fold (its allocation
                 * sits on a band-dropping cliff), for a net
                 * 0.39 dB loss against the TNS-off stream,
                 * whose frames are byte-identical to the
                 * automatic stream from frame 5 on. At
                 * 96 kbit/s per channel the same first-frame
                 * shape (1.24 against 4.76, 4056 against 1473
                 * bits) costs 0.33 dB the same way. Genuine
                 * shaped wins at an empty reservoir clear the
                 * 6 dB bar (the mono pattern at 128 kbit/s per
                 * channel: 0.89 against 8.23); the steady-state
                 * shaped wins on this signal family at 32/48
                 * kbit/s per channel run with a non-empty
                 * reservoir and are untouched. */
                size_t bits_s = frame_bits(enc, plans_a,
                                           max_sfb_a, &ms_a);
                size_t bits_u = frame_bits(enc, plans, max_sfb,
                                           &ms);
                if (bits_s > bits_u && !(err_s * 4.0 < err_u))
                    take_a = 0;
            }
            if (take_a) {
                /* The shaped candidate wins: restore its
                 * finished state (its TNS plans in tns[] were
                 * never touched by either run). */
                for (c2 = 0u; c2 < enc->channels; ++c2) {
                    memcpy(enc->spectrum[c2], spec_a[c2],
                           sizeof spec_a[c2]);
                    memcpy(enc->quant[c2], quant_a[c2],
                           sizeof quant_a[c2]);
                }
                plans[0] = plans_a[0];
                plans[1] = plans_a[1];
                ms = ms_a;
                pns[0] = pns_a[0];
                pns[1] = pns_a[1];
                delta = delta_a;
                max_sfb = max_sfb_a;
                pns_active = pns_active_a;
            } else {
                /* The unshaped candidate wins: the frame is
                 * written without TNS. */
                memset(tns, 0, sizeof(AacTnsPlan) * 2u);
                tns[0].bits = 1u;
                tns[1].bits = 1u;
            }
        }
    }

    bw.output = output;
    bw.capacity_bits = output_capacity * 8u;
    bw.bits = 0u;
    if (output != NULL) memset(output, 0, output_capacity);
    if (enc->channels == 1u) {
        bw_put(&bw, 0u, 3u); /* single_channel_element */
        bw_put(&bw, 0u, 4u); /* element instance tag */
        /* SCE order: global_gain, then ics_info (inside
         * write_channel via ics_after_gain), then the rest. */
        write_channel(enc, 0u, &plans[0], &tns[0], seq, max_sfb, 1,
                      &bw);
    } else {
        bw_put(&bw, 1u, 3u); /* channel_pair_element */
        bw_put(&bw, 0u, 4u);
        bw_put(&bw, 1u, 1u); /* common_window */
        write_ics_info(seq, max_sfb, &bw);
        {
            size_t mbits = 0u;
            int mask = ms_mask_value(&ms, is_short, max_sfb,
                                     &mbits);
            bw_put(&bw, (uint32_t)mask, 2u); /* ms_mask_present */
            if (mask == 1) {
                /* Per-band mask bits in (group, band) order,
                 * exactly the count frame_bits charged. */
                int groups = is_short ? AAC_NUM_GROUPS : 1;
                int g, b;
                for (g = 0; g < groups; ++g)
                    for (b = 0; b < max_sfb; ++b)
                        bw_put(&bw,
                               is_short ? ms.sused[g][b]
                                        : ms.used[b],
                               1u);
            }
        }
        write_channel(enc, 0u, &plans[0], &tns[0], seq, max_sfb, 0,
                      &bw);
        write_channel(enc, 1u, &plans[1], &tns[1], seq, max_sfb, 0,
                      &bw);
    }
    bw_put(&bw, 7u, 3u); /* END element */
    while ((bw.bits & 7u) != 0u) bw_put(&bw, 0u, 1u);

    if (bw.bits > output_capacity * 8u)
        return RIN_MEDIA_AAC_ENCODE_OUTPUT_TOO_SMALL;
    *bytes_written = bw.bits / 8u;

    /* Commit the overlap history, the window-sequence state and
     * the reservoir only on success. The reservoir gains the
     * average minus the actual frame size (byte-rounded, as the
     * decoder buffer sees it), clamped to [0, reservoir_max];
     * this keeps the cumulative spend over any prefix of the
     * stream at or below frames * average + initial fullness. */
    for (ch = 0u; ch < enc->channels; ++ch) {
        int n;
        for (n = 0; n < 1024; ++n)
            enc->overlap[ch][n] =
                (double)pcm[(size_t)n * enc->channels + ch] / 32768.0;
    }
    enc->prev_window_seq = (uint32_t)seq;
    {
        long next = (long)enc->reservoir_bits + (long)avg_bits -
                    (long)(*bytes_written * 8u);
        if (next < 0) next = 0;
        if ((size_t)next > reservoir_max) next = (long)reservoir_max;
        enc->reservoir_bits = (uint32_t)next;
    }
    return RIN_MEDIA_AAC_ENCODE_OK;
}

int rin_media_aac_encode_frame(
    RinMediaAacEncoderV1* encoder, const int16_t* pcm,
    uint8_t* output, size_t output_capacity, size_t* bytes_written)
{
    if (bytes_written != NULL) *bytes_written = 0u;
    if (encoder == NULL || pcm == NULL || output == NULL ||
        bytes_written == NULL)
        return RIN_MEDIA_AAC_ENCODE_INVALID;
    if (!encoder->ready) return RIN_MEDIA_AAC_ENCODE_INVALID;
    return encode_raw(encoder, pcm, output, output_capacity,
                      bytes_written);
}

int rin_media_aac_encode_adts_frame(
    RinMediaAacEncoderV1* encoder, const int16_t* pcm,
    uint8_t* output, size_t output_capacity, size_t* bytes_written)
{
    size_t raw_written = 0u;
    size_t frame_length;
    int status;

    if (bytes_written != NULL) *bytes_written = 0u;
    if (encoder == NULL || pcm == NULL || output == NULL ||
        bytes_written == NULL)
        return RIN_MEDIA_AAC_ENCODE_INVALID;
    if (!encoder->ready) return RIN_MEDIA_AAC_ENCODE_INVALID;
    if (output_capacity < 8u) return RIN_MEDIA_AAC_ENCODE_OUTPUT_TOO_SMALL;

    status = encode_raw(encoder, pcm, output + 7u,
                        output_capacity - 7u, &raw_written);
    if (status != RIN_MEDIA_AAC_ENCODE_OK) {
        memset(output, 0, output_capacity < 7u ? output_capacity : 7u);
        return status;
    }
    frame_length = 7u + raw_written;
    /* ADTS fixed + variable header, 7 bytes, no CRC. */
    output[0] = 0xffu;
    output[1] = 0xf1u; /* sync, MPEG-4, layer 0, no CRC */
    output[2] = (uint8_t)((1u << 6) |
                          (encoder->sampling_index << 2) |
                          (encoder->channels >> 2));
    output[3] = (uint8_t)(((encoder->channels & 3u) << 6) |
                          (uint32_t)(frame_length >> 11));
    output[4] = (uint8_t)((frame_length >> 3) & 0xffu);
    output[5] = (uint8_t)(((frame_length & 7u) << 5) | 0x1fu);
    output[6] = 0xfcu; /* fullness low bits + 0 raw blocks */
    *bytes_written = frame_length;
    return RIN_MEDIA_AAC_ENCODE_OK;
}
