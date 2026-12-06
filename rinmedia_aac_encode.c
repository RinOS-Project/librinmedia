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
            if (prev_sf < 0) {
                plan->sf_bits += rin_aac_sf_bits[60]; /* diff 0 */
            } else {
                int diff = plan->sf[b] - prev_sf;
                plan->sf_bits += rin_aac_sf_bits[diff + 60];
            }
            prev_sf = plan->sf[b];
            {
                size_t cost = 0u;
                plan->cb[b] = aac_choose_book(quant, start, end, &cost);
                plan->spectral_bits += cost;
            }
        }
    }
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
            if (prev_sf < 0) {
                plan->sf_bits += rin_aac_sf_bits[60]; /* diff 0 */
            } else {
                int diff = raw_sf[t] - prev_sf;
                plan->sf_bits += rin_aac_sf_bits[diff + 60];
            }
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
 * channel measures worse shaped than unshaped), while the same
 * pattern at 64-128 kbit/s per channel is bit-constrained and
 * improves by 4-8 dB.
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
 *    about 18 dB. */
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
                             double* spec, int start, int end,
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
    usable = tns_levinson(spec + start, n, max_order, rc, err);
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
        extra = tns_one_window(enc, spec, swb[b0], swb[top],
                               AAC_TNS_ORDER_LONG, nswb - b0,
                               &plan->win[0], 0);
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
        for (w = 0; w < 8; ++w) {
            size_t extra;
            bits += 1u; /* n_filt[w] */
            extra = tns_one_window(enc, spec, w * 128 + swb[b0],
                                   w * 128 + swb[top],
                                   AAC_TNS_ORDER_SHORT, nswb - b0,
                                   &plan->win[w], 1);
            bits += extra;
            if (plan->win[w].order > 0) plan->present = 1;
        }
        if (plan->present) plan->bits = bits;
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
    int global_gain = 0;
    int prev_sf;
    int b;

    if (!plan->is_short) {
        for (b = 0; b < (int)enc->num_swb; ++b)
            if (plan->sf[b] >= 0) { global_gain = plan->sf[b]; break; }
    } else {
        int g;
        int found = 0;
        for (g = 0; g < AAC_NUM_GROUPS && !found; ++g)
            for (b = 0; b < 16; ++b)
                if (plan->ssf[g][b] >= 0) {
                    global_gain = plan->ssf[g][b];
                    found = 1;
                    break;
                }
    }
    bw_put(bw, (uint32_t)global_gain, 8u);
    if (ics_after_gain) write_ics_info(seq, max_sfb, bw);
    write_section(bw, plan, max_sfb);
    prev_sf = global_gain;
    if (!plan->is_short) {
        for (b = 0; b < (int)enc->num_swb; ++b) {
            if (plan->sf[b] < 0) continue;
            {
                int diff = plan->sf[b] - prev_sf;
                bw_put(bw, rin_aac_sf_code[diff + 60],
                       rin_aac_sf_bits[diff + 60]);
            }
            prev_sf = plan->sf[b];
        }
    } else {
        int g;
        for (g = 0; g < AAC_NUM_GROUPS; ++g)
            for (b = 0; b < 16; ++b) {
                if (plan->ssf[g][b] < 0) continue;
                {
                    int diff = plan->ssf[g][b] - prev_sf;
                    bw_put(bw, rin_aac_sf_code[diff + 60],
                           rin_aac_sf_bits[diff + 60]);
                }
                prev_sf = plan->ssf[g][b];
            }
    }
    bw_put(bw, 0u, 1u); /* pulse_data_present */
    write_tns(bw, tns, plan->is_short);
    bw_put(bw, 0u, 1u); /* gain_control_data_present */
    if (!plan->is_short) {
        const uint16_t* swb =
            rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
                enc->sampling_index]];
        for (b = 0; b < (int)enc->num_swb; ++b) {
            if (plan->sf[b] < 0) continue;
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
                if (plan->ssf[g][b] < 0) continue;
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
                        const AacMsPlan* ms, size_t budget_bits,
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
                analyse_short(enc, ch, mid, gate_abs, &plans[ch]);
            else
                analyse_channel(enc, ch, mid, gate_abs, &plans[ch]);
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
            analyse_short(enc, ch, lo, gate_abs, &plans[ch]);
        else
            analyse_channel(enc, ch, lo, gate_abs, &plans[ch]);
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
                analyse_short(enc, ch, lo, gate_abs, &plans[ch]);
            else
                analyse_channel(enc, ch, lo, gate_abs, &plans[ch]);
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
                      int delta, AacMsPlan* ms)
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
        analyse_short(enc, 0u, delta, 0.0, &vplan[0]);
        analyse_short(enc, 1u, delta, 0.0, &vplan[1]);
    } else {
        analyse_channel(enc, 0u, delta, 0.0, &vplan[0]);
        analyse_channel(enc, 1u, delta, 0.0, &vplan[1]);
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

static int encode_raw(RinMediaAacEncoderV1* enc, const int16_t* pcm,
                      uint8_t* output, size_t output_capacity,
                      size_t* bytes_written)
{
    AacChannelPlan plans[2];
    AacTnsPlan tns[2];
    AacMsPlan ms;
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
    delta = bisect_frame(enc, is_short, tns, NULL, budget_bits,
                         0.0, plans, &max_sfb);
    if (enc->tns_mode == RIN_MEDIA_AAC_TNS_FORCE_ON ||
        (enc->tns_mode == RIN_MEDIA_AAC_TNS_AUTO && delta > 0)) {
        int engaged = 0;
        for (ch = 0u; ch < enc->channels; ++ch) {
            tns_plan_channel(enc, ch, is_short, &tns[ch]);
            if (tns[ch].present) engaged = 1;
        }
        if (engaged)
            delta = bisect_frame(enc, is_short, tns, NULL,
                                 budget_bits, 0.0, plans, &max_sfb);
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
    if (enc->channels == 2u &&
        enc->ms_mode != RIN_MEDIA_AAC_MS_OFF) {
        /* The hybrid allocation gates both channels against the
         * pair's shared spectral peak: after the transform the
         * side channel is often near-silent, and gating it
         * against its own peak would spend the frame's bits
         * coding its leakage floor as if it were content. */
        double pair_peak = 0.0;
        double pair_gate;
        int k;
        for (ch = 0u; ch < 2u; ++ch)
            for (k = 0; k < 1024; ++k) {
                double a = fabs(enc->spectrum[ch][k]);
                if (a > pair_peak) pair_peak = a;
            }
        pair_gate = pair_peak * AAC_GATE_REL;
        decide_ms(enc, plans, is_short, delta, &ms);
        if (ms.any)
            delta = bisect_frame(enc, is_short, tns, &ms,
                                 budget_bits, pair_gate, plans,
                                 &max_sfb);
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
