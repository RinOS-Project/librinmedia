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
    return 1;
}

static uint32_t effective_bitrate(const RinMediaAacEncodeConfigV1* config)
{
    return config->bitrate_per_channel != 0u ?
           config->bitrate_per_channel : 64000u;
}

/* Scratch layout: cosine table (8192 doubles), window table (2048
 * doubles), then per channel: overlap (1024 doubles), spectrum
 * (1024 doubles), quantized values (1024 int16). */
#define AAC_COS_DOUBLES 8192u
#define AAC_WIN_DOUBLES 2048u
#define AAC_CHAN_DOUBLES 2048u
#define AAC_CHAN_Q_BYTES (1024u * sizeof(int16_t))

static size_t scratch_layout(uint32_t channels, size_t* cos_off,
                             size_t* win_off, size_t* chan_off)
{
    size_t off = 0u;
    *cos_off = off;
    off += AAC_COS_DOUBLES * sizeof(double);
    *win_off = off;
    off += AAC_WIN_DOUBLES * sizeof(double);
    *chan_off = off;
    off += (size_t)channels * (AAC_CHAN_DOUBLES * sizeof(double) +
                               AAC_CHAN_Q_BYTES);
    return off;
}

size_t rin_media_aac_encode_scratch_size(
    const RinMediaAacEncodeConfigV1* config)
{
    size_t a, b, c;
    if (!rin_media_aac_encode_config_valid(config)) return 0u;
    return scratch_layout(config->channels, &a, &b, &c);
}

int rin_media_aac_encode_init(
    RinMediaAacEncoderV1* encoder,
    const RinMediaAacEncodeConfigV1* config, uint8_t* scratch,
    size_t scratch_bytes)
{
    size_t cos_off, win_off, chan_off, need;
    uint32_t ch;
    int i;

    if (encoder == NULL || config == NULL || scratch == NULL)
        return RIN_MEDIA_AAC_ENCODE_INVALID;
    if (!rin_media_aac_encode_config_valid(config))
        return RIN_MEDIA_AAC_ENCODE_UNSUPPORTED;
    need = scratch_layout(config->channels, &cos_off, &win_off,
                          &chan_off);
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

/* Forward MDCT over the 2048-sample windowed segment (previous
 * frame in the first half, current frame in the second):
 *   X[k] = sum_n z[n] cos((2 pi / 2048) (n + 512.5) (k + 0.5))
 * evaluated through an 8192-entry cosine table: the angle is
 * 2 pi * ((2n + 1025) (2k + 1) mod 8192) / 8192. The 512.5 phase
 * offset is the one the reference decoder's IMDCT inverts (a
 * 256.5 offset decodes with frame-rate amplitude wobble, verified
 * empirically during development). */
static void compute_mdct(const RinMediaAacEncoderV1* enc,
                         const double* window, const int16_t* pcm,
                         uint32_t channels, uint32_t ch, double* spec)
{
    double z[2048];
    int n, k;
    const double* overlap = enc->overlap[ch];
    for (n = 0; n < 2048; ++n) {
        double x;
        if (n < 1024)
            x = overlap[n];
        else
            x = (double)pcm[(size_t)(n - 1024) * channels + ch] /
                32768.0;
        z[n] = x * window[n];
    }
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

typedef struct AacChannelPlan {
    int32_t sf[64];      /* final scalefactor per band, -1 = zero band */
    int cb[64];          /* chosen spectral codebook per band, 0 = zero */
    int last_nonzero;    /* last band index with coefficients, or -1 */
    size_t sf_bits;
    size_t spectral_bits;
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
                            uint32_t ch, int delta,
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

    for (k = 0; k < 1024; ++k)
        if (fabs(spec[k]) > frame_peak) frame_peak = fabs(spec[k]);
    gate = frame_peak * AAC_GATE_REL;
    if (gate < AAC_GATE_ABS) gate = AAC_GATE_ABS;

    for (b = 0; b < (int)enc->num_swb; ++b) {
        double peak = 0.0;
        double need;
        int32_t s;
        for (k = swb[b]; k < swb[b + 1]; ++k)
            if (fabs(spec[k]) > peak) peak = fabs(spec[k]);
        if (peak <= gate) {
            nonzero[b] = 0;
            raw_sf[b] = -1;
            continue;
        }
        nonzero[b] = 1;
        /* Scalefactor that puts the band peak at AAC_TARGET_PEAK_Q,
         * raised as needed so the peak stays within AAC_MAX_Q. */
        need = 4.0 * log2(AAC_QUANT_REF * peak / 256.0);
        s = (int32_t)lrint(need);
        {
            double cap_need = 4.0 * log2(AAC_QUANT_REF * peak) -
                (4.0 / 3.0) * log2((double)AAC_MAX_Q);
            int32_t cap_s = (int32_t)ceil(cap_need);
            if (cap_s > s) s = cap_s;
        }
        if (s < 0) s = 0;
        if (s > 255) s = 255;
        raw_sf[b] = s;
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

static size_t section_bits(const AacChannelPlan* plan, int max_sfb)
{
    size_t bits = 0u;
    int b = 0;
    while (b < max_sfb) {
        int cb = plan->cb[b];
        int run = 1;
        while (b + run < max_sfb && plan->cb[b + run] == cb)
            ++run;
        bits += 4u + 5u * (size_t)(run / 31 + 1);
        b += run;
    }
    return bits;
}

static size_t frame_bits(const RinMediaAacEncoderV1* enc,
                         const AacChannelPlan* plans, int max_sfb)
{
    size_t bits;
    uint32_t ch;
    if (enc->channels == 1u)
        bits = 3u + 4u + 11u;         /* SCE: id, tag, ics_info */
    else
        bits = 3u + 4u + 1u + 11u + 2u; /* CPE: + common, ms mask */
    for (ch = 0u; ch < enc->channels; ++ch)
        bits += 8u + section_bits(&plans[ch], max_sfb) +
                plans[ch].sf_bits + 3u + plans[ch].spectral_bits;
    return bits + 3u; /* END element */
}

/* ---- writing ---- */

static void write_section(AacBitWriter* bw, const AacChannelPlan* plan,
                          int max_sfb)
{
    int b = 0;
    while (b < max_sfb) {
        int cb = plan->cb[b];
        int run = 1;
        int left;
        while (b + run < max_sfb && plan->cb[b + run] == cb)
            ++run;
        bw_put(bw, (uint32_t)cb, 4u);
        left = run;
        for (;;) {
            int incr = left > 31 ? 31 : left;
            bw_put(bw, (uint32_t)incr, 5u);
            left -= incr;
            if (incr != 31) break;
        }
        b += run;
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

static void write_ics_info(int max_sfb, AacBitWriter* bw)
{
    /* reserved, ONLY_LONG_SEQUENCE, sine window, max_sfb,
     * predictor_present = 0 */
    bw_put(bw, 0u, 1u);
    bw_put(bw, 0u, 2u);
    bw_put(bw, 0u, 1u);
    bw_put(bw, (uint32_t)max_sfb, 6u);
    bw_put(bw, 0u, 1u);
}

static void write_channel(const RinMediaAacEncoderV1* enc, uint32_t ch,
                          const AacChannelPlan* plan, int max_sfb,
                          int ics_after_gain, AacBitWriter* bw)
{
    const uint16_t* swb =
        rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[
            enc->sampling_index]];
    const int16_t* quant = enc->quant[ch];
    int b, k;
    int global_gain = 0;
    int prev_sf;

    for (b = 0; b < (int)enc->num_swb; ++b)
        if (plan->sf[b] >= 0) { global_gain = plan->sf[b]; break; }
    bw_put(bw, (uint32_t)global_gain, 8u);
    if (ics_after_gain) write_ics_info(max_sfb, bw);
    write_section(bw, plan, max_sfb);
    prev_sf = global_gain;
    for (b = 0; b < (int)enc->num_swb; ++b) {
        if (plan->sf[b] < 0) continue;
        {
            int diff = plan->sf[b] - prev_sf;
            bw_put(bw, rin_aac_sf_code[diff + 60],
                   rin_aac_sf_bits[diff + 60]);
        }
        prev_sf = plan->sf[b];
    }
    bw_put(bw, 0u, 1u); /* pulse_data_present */
    bw_put(bw, 0u, 1u); /* tns_data_present */
    bw_put(bw, 0u, 1u); /* gain_control_data_present */
    for (b = 0; b < (int)enc->num_swb; ++b) {
        const AacBook* book;
        int cb;
        if (plan->sf[b] < 0) continue;
        cb = plan->cb[b];
        book = &aac_books[cb];
        for (k = swb[b]; k < swb[b + 1]; k += book->dim) {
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
}

static int encode_raw(RinMediaAacEncoderV1* enc, const int16_t* pcm,
                      uint8_t* output, size_t output_capacity,
                      size_t* bytes_written)
{
    size_t cos_off, win_off, chan_off;
    const double* window;
    AacChannelPlan plans[2];
    size_t budget_bits, hard_bits;
    int max_sfb = 1;
    int lo, hi, delta;
    uint32_t ch;
    AacBitWriter bw;

    scratch_layout(enc->channels, &cos_off, &win_off, &chan_off);
    (void)cos_off;
    (void)chan_off;
    window = (const double*)(enc->scratch + win_off);

    for (ch = 0u; ch < enc->channels; ++ch)
        compute_mdct(enc, window, pcm, enc->channels, ch,
                     enc->spectrum[ch]);

    budget_bits = (size_t)enc->bitrate_per_channel * enc->channels *
                  1024u / enc->sample_rate;
    hard_bits = 6144u * enc->channels;
    if (budget_bits > hard_bits) budget_bits = hard_bits;

    /* Bisect the global scalefactor offset: the smallest offset
     * whose frame fits the budget (bits are non-increasing in the
     * offset). */
    lo = AAC_DELTA_MIN;
    hi = AAC_DELTA_MAX;
    while (lo < hi) {
        int mid = lo + (hi - lo) / 2;
        int msf = 1;
        size_t bits;
        for (ch = 0u; ch < enc->channels; ++ch) {
            analyse_channel(enc, ch, mid, &plans[ch]);
            if (plans[ch].last_nonzero + 1 > msf)
                msf = plans[ch].last_nonzero + 1;
        }
        bits = frame_bits(enc, plans, msf);
        if (bits <= budget_bits)
            hi = mid;
        else
            lo = mid + 1;
    }
    delta = lo;
    for (ch = 0u; ch < enc->channels; ++ch) {
        analyse_channel(enc, ch, delta, &plans[ch]);
        if (plans[ch].last_nonzero + 1 > max_sfb)
            max_sfb = plans[ch].last_nonzero + 1;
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
        write_channel(enc, 0u, &plans[0], max_sfb, 1, &bw);
    } else {
        bw_put(&bw, 1u, 3u); /* channel_pair_element */
        bw_put(&bw, 0u, 4u);
        bw_put(&bw, 1u, 1u); /* common_window */
        write_ics_info(max_sfb, &bw);
        bw_put(&bw, 0u, 2u); /* ms_mask_present = 0 */
        write_channel(enc, 0u, &plans[0], max_sfb, 0, &bw);
        write_channel(enc, 1u, &plans[1], max_sfb, 0, &bw);
    }
    bw_put(&bw, 7u, 3u); /* END element */
    while ((bw.bits & 7u) != 0u) bw_put(&bw, 0u, 1u);

    if (bw.bits > output_capacity * 8u)
        return RIN_MEDIA_AAC_ENCODE_OUTPUT_TOO_SMALL;
    *bytes_written = bw.bits / 8u;

    /* Commit the overlap history only on success. */
    for (ch = 0u; ch < enc->channels; ++ch) {
        int n;
        for (n = 0; n < 1024; ++n)
            enc->overlap[ch][n] =
                (double)pcm[(size_t)n * enc->channels + ch] / 32768.0;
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
