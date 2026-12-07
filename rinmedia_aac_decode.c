/* SPDX-License-Identifier: MIT */
#include "rinmedia_aac_decode.h"

#include <math.h>
#include <string.h>

#include "rinmedia_aac_tables.h"

/* AAC-LC decoder; see rinmedia_aac_decode.h for the supported
 * subset and the documented unsupported boundaries. The parser
 * mirrors the standard's raw_data_block walk (and, field for
 * field, the librinmedia encoder's writer, which is verified
 * against the reference decoder). */

#define AAC_PI 3.14159265358979323846

/* Syntax element ids. */
enum {
    ELE_SCE = 0,
    ELE_CPE = 1,
    ELE_CCE = 2,
    ELE_LFE = 3,
    ELE_DSE = 4,
    ELE_PCE = 5,
    ELE_FIL = 6,
    ELE_END = 7
};

/* Section codebook indices with special meaning. */
enum {
    CB_ZERO = 0,
    CB_NOISE = 13,
    CB_INTENSITY = 14,
    CB_INTENSITY2 = 15
};

/* Window sequences. */
enum { SEQ_ONLY_LONG = 0, SEQ_LONG_START = 1, SEQ_EIGHT_SHORT = 2,
       SEQ_LONG_STOP = 3 };

#define AAC_MAX_GROUPS 8
#define AAC_MAX_SFB 64
#define AAC_TNS_MAX_ORDER_LONG 12
#define AAC_TNS_MAX_ORDER_SHORT 7
#define AAC_TNS_MAX_FILT 3
#define AAC_MAX_ELEMENTS_PER_BLOCK 48
#define AAC_VLC_POOL 1400
#define AAC_VLC_MAX_LEN 21

typedef struct AacBookInfo {
    int dim;
    int maxval;
    int range;
    int is_signed;
} AacBookInfo;

/* Spectral Huffman book descriptors, mirroring the encoder's. */
static const AacBookInfo k_books[12] = {
    {0, 0, 0, 0},   /* 0: unused */
    {4, 1, 3, 1},   /* 1 */
    {4, 1, 3, 1},   /* 2 */
    {4, 2, 3, 0},   /* 3 */
    {4, 2, 3, 0},   /* 4 */
    {2, 4, 9, 1},   /* 5 */
    {2, 4, 9, 1},   /* 6 */
    {2, 7, 8, 0},   /* 7 */
    {2, 7, 8, 0},   /* 8 */
    {2, 12, 13, 0}, /* 9 */
    {2, 12, 13, 0}, /* 10 */
    {2, 16, 17, 0}  /* 11 */
};

static const uint32_t k_sample_rates[13] = {
    96000u, 88200u, 64000u, 48000u, 44100u, 32000u, 24000u,
    22050u, 16000u, 12000u, 11025u, 8000u, 7350u
};
/* Channel count per channel_configuration 1..7. */
static const uint32_t k_config_channels[8] = {0u, 1u, 2u, 3u,
                                              4u, 5u, 6u, 8u};

/* ---------------------------------------------------------------- */
/* Bit reader (bounded; any overrun is sticky and reported).        */

typedef struct BitReader {
    const uint8_t* data;
    size_t size;   /* bytes */
    size_t bitpos; /* bits consumed */
    int overrun;
} BitReader;

static int br_bit(BitReader* br)
{
    size_t byte;
    int bit;
    if (br->bitpos >= br->size * 8u) {
        br->overrun = 1;
        return 0;
    }
    byte = br->bitpos >> 3;
    bit = (br->data[byte] >> (7 - (int)(br->bitpos & 7u))) & 1;
    ++br->bitpos;
    return bit;
}

static uint32_t br_bits(BitReader* br, int n)
{
    uint32_t v = 0;
    int i;
    for (i = 0; i < n; ++i) v = (v << 1) | (uint32_t)br_bit(br);
    return v;
}

static void br_skip(BitReader* br, size_t n)
{
    size_t total = br->size * 8u;
    if (br->bitpos > total || n > total - br->bitpos) {
        br->overrun = 1;
        br->bitpos = total;
        return;
    }
    br->bitpos += n;
}

static void br_align_byte(BitReader* br)
{
    br->bitpos = (br->bitpos + 7u) & ~(size_t)7u;
    if (br->bitpos > br->size * 8u) {
        br->overrun = 1;
        br->bitpos = br->size * 8u;
    }
}

/* ---------------------------------------------------------------- */
/* Huffman decoding: per-book (length, code) tables sorted for       */
/* binary search, built once at init from rinmedia_aac_tables.h.     */

typedef struct VlcBook {
    uint16_t pool_off;
    uint16_t count;
    uint8_t max_len;
    uint16_t len_start[AAC_VLC_MAX_LEN + 2]; /* per code length */
    uint16_t len_count[AAC_VLC_MAX_LEN + 2];
} VlcBook;

typedef struct AacChanData AacChanData;

typedef struct AacDecState {
    double cos_tab[8192];
    double win_long[2][2048];  /* [0] sine, [1] KBD */
    double win_short[2][256];  /* [0] sine, [1] KBD */
    double win_build[2048];
    double pow43[8192]; /* |q|^(4/3), q in [0, 8192) */
    uint32_t vlc_code[AAC_VLC_POOL];
    uint16_t vlc_sym[AAC_VLC_POOL];
    VlcBook vlc[12]; /* 0: scalefactor book, 1..11: spectral */
    double overlap[RIN_MEDIA_AAC_DECODE_MAX_CHANNELS][1024];
    double pending_overlap[RIN_MEDIA_AAC_DECODE_MAX_CHANNELS][1024];
    /* Window shape transmitted by the previous frame, per output
     * channel: the shape bit governs the frame's right half and
     * the NEXT frame's left half, so synthesis of a frame's left
     * half uses the shape its predecessor transmitted (0 = sine at
     * stream start). Staged through the pending copy like the
     * overlap tails. */
    int prev_shape[RIN_MEDIA_AAC_DECODE_MAX_CHANNELS];
    int pending_prev_shape[RIN_MEDIA_AAC_DECODE_MAX_CHANNELS];
    double imdct_buf[2048];
    int16_t out_buf[RIN_MEDIA_AAC_DECODE_FRAME_SAMPLES *
                    RIN_MEDIA_AAC_DECODE_MAX_CHANNELS];
    AacChanData* chan[2];
    /* Stream state. */
    int mode; /* 0 unconfigured, 1 ASC, 2 ADTS */
    int adts_locked;
    uint32_t sr_index;
    uint32_t chan_config;
    uint32_t channels;
    int layout_valid;
    uint8_t layout[AAC_MAX_ELEMENTS_PER_BLOCK];
    int layout_count;
    uint64_t rng_state;
} AacDecState;

struct AacChanData {
    /* ICS info. */
    int window_sequence;
    int window_shape;
    int max_sfb;
    int num_window_groups;
    int group_len[AAC_MAX_GROUPS];
    int group_start[AAC_MAX_GROUPS];
    int num_swb;
    const uint16_t* swb;
    int tns_max_bands; /* per-rate TNS band limit for the current
                        * window size (the standard's cap on the
                        * top of every TNS filter region) */
    int global_gain;
    uint8_t sect_cb[AAC_MAX_GROUPS][AAC_MAX_SFB];
    int32_t sf[AAC_MAX_GROUPS][AAC_MAX_SFB];
    /* Pulse data (positions are absolute line indices). */
    int pulse_count;
    uint16_t pulse_pos[4];
    uint8_t pulse_amp[4];
    /* TNS: filters per window (long windows use window 0 only). */
    int tns_present;
    uint8_t tns_n_filt[8];
    uint8_t tns_length[8][AAC_TNS_MAX_FILT];
    uint8_t tns_order[8][AAC_TNS_MAX_FILT];
    uint8_t tns_direction[8][AAC_TNS_MAX_FILT];
    double tns_lpc[8][AAC_TNS_MAX_FILT][AAC_TNS_MAX_ORDER_LONG];
    int32_t specq[1024];
    double spec[1024];
};

/* The two channel contexts live outside AacDecState's fixed arrays
 * only in the sense that they are the state's tail; they are part
 * of the scratch block. */
typedef struct AacScratch {
    AacDecState st;
    AacChanData chan0;
    AacChanData chan1;
} AacScratch;

static int vlc_decode(const AacDecState* st, const VlcBook* book,
                      BitReader* br)
{
    uint32_t code = 0;
    int len;
    for (len = 1; len <= book->max_len; ++len) {
        int lo, hi;
        if (br->overrun) return -1;
        code = (code << 1) | (uint32_t)br_bit(br);
        if (br->overrun) return -1;
        lo = book->len_start[len];
        hi = lo + book->len_count[len];
        while (lo < hi) {
            int mid = lo + (hi - lo) / 2;
            uint32_t c = st->vlc_code[book->pool_off + mid];
            if (c == code) return (int)st->vlc_sym[book->pool_off + mid];
            if (c < code)
                lo = mid + 1;
            else
                hi = mid;
        }
    }
    return -1;
}

static void vlc_build_book(AacDecState* st, int slot,
                           const uint32_t* codes, const uint8_t* bits,
                           int count, uint16_t* pool_next)
{
    VlcBook* book = &st->vlc[slot];
    int order[512]; /* largest book has 289 entries */
    int i, j;
    /* Insertion sort of symbol indices by (length, code). Counts
     * here are at most 289, so the quadratic sort is fine. */
    for (i = 0; i < count; ++i) order[i] = i;
    for (i = 1; i < count; ++i) {
        int v = order[i];
        j = i - 1;
        while (j >= 0 && (bits[order[j]] > bits[v] ||
                          (bits[order[j]] == bits[v] &&
                           codes[order[j]] > codes[v]))) {
            order[j + 1] = order[j];
            --j;
        }
        order[j + 1] = v;
    }
    book->pool_off = *pool_next;
    book->count = (uint16_t)count;
    book->max_len = 0;
    memset(book->len_start, 0, sizeof(book->len_start));
    memset(book->len_count, 0, sizeof(book->len_count));
    for (i = 0; i < count; ++i) {
        int sym = order[i];
        int len = bits[sym];
        st->vlc_code[*pool_next] = codes[sym];
        st->vlc_sym[*pool_next] = (uint16_t)sym;
        ++(*pool_next);
        if (len > book->max_len) book->max_len = (uint8_t)len;
        book->len_count[len]++;
    }
    {
        uint16_t acc = 0;
        for (i = 1; i <= AAC_VLC_MAX_LEN; ++i) {
            book->len_start[i] = acc;
            acc = (uint16_t)(acc + book->len_count[i]);
        }
    }
}

/* ---------------------------------------------------------------- */
/* Window tables.                                                    */

static double bessel_i0(double x)
{
    /* I0(x) = sum_k (x^2/4)^k / (k!)^2; converges quickly for the
     * arguments used here (|x| <= 6*pi). */
    double term = 1.0, sum = 1.0, xq = x * x * 0.25;
    int k;
    for (k = 1; k < 200; ++k) {
        term *= xq / ((double)k * (double)k);
        sum += term;
        if (term < 1e-15 * sum) break;
    }
    return sum;
}

/* Kaiser-Bessel derived window of full length L, built the way the
 * standard defines it: a Kaiser-Bessel base sequence over the
 * window's half length, normalised cumulative sums for the rising
 * half, and the complement for the falling half, so
 * w[n]^2 + w[n + L/2]^2 = 1 exactly (the TDAC condition).
 * alpha is 4 for the long window and 6 for the short window.
 * (Verified against the reference decoder's effective window,
 * recovered by least squares over decoded KBD frames.) */
static void build_kbd_window(double* w, int length, double alpha)
{
    double cs[1024]; /* cumulative sums of the KB base sequence */
    double run = 0.0;
    int half = length / 2;
    int i;
    for (i = 0; i < half; ++i) {
        double u = (double)(half - 2 * i) / (double)half;
        double s = 1.0 - u * u;
        run += bessel_i0(AAC_PI * alpha * sqrt(s > 0.0 ? s : 0.0));
        cs[i] = run;
    }
    for (i = 0; i < half; ++i) w[i] = sqrt(cs[i] / run);
    for (i = 0; i < half; ++i) w[half + i] = sqrt(1.0 - cs[i] / run);
}


/* ---------------------------------------------------------------- */
/* ICS info and per-channel stream parsing.                          */

static void set_swb(AacChanData* cd, uint32_t sr_index, int is_short)
{
    if (is_short) {
        cd->num_swb = rin_aac_num_swb_128[sr_index];
        cd->swb =
            rin_aac_swb_offset_128[rin_aac_swb_table128_for_index[sr_index]];
        cd->tns_max_bands = rin_aac_tns_max_bands_128[sr_index];
    } else {
        cd->num_swb = rin_aac_num_swb_1024[sr_index];
        cd->swb =
            rin_aac_swb_offset_1024[rin_aac_swb_table_for_index[sr_index]];
        cd->tns_max_bands = rin_aac_tns_max_bands_1024[sr_index];
    }
}

static int parse_ics_info(BitReader* br, AacChanData* cd,
                          uint32_t sr_index)
{
    (void)br_bits(br, 1); /* ics_reserved_bit */
    cd->window_sequence = (int)br_bits(br, 2);
    cd->window_shape = (int)br_bits(br, 1);
    if (cd->window_sequence == SEQ_EIGHT_SHORT) {
        int g = 0, len = 1, w;
        set_swb(cd, sr_index, 1);
        cd->max_sfb = (int)br_bits(br, 4);
        if (cd->max_sfb > cd->num_swb)
            return RIN_MEDIA_AAC_DECODE_CORRUPT;
        for (w = 1; w < 8; ++w) {
            if (br_bit(br)) {
                ++len;
            } else {
                cd->group_len[g++] = len;
                len = 1;
            }
        }
        cd->group_len[g] = len;
        cd->num_window_groups = g + 1;
    } else {
        set_swb(cd, sr_index, 0);
        cd->max_sfb = (int)br_bits(br, 6);
        if (cd->max_sfb > cd->num_swb)
            return RIN_MEDIA_AAC_DECODE_CORRUPT;
        cd->num_window_groups = 1;
        cd->group_len[0] = 1;
        if (br_bit(br)) /* predictor_present: a Main-profile tool */
            return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    }
    {
        int acc = 0, g;
        for (g = 0; g < cd->num_window_groups; ++g) {
            cd->group_start[g] = acc;
            acc += cd->group_len[g];
        }
    }
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

static int parse_section_data(BitReader* br, AacChanData* cd)
{
    int is_short = cd->window_sequence == SEQ_EIGHT_SHORT;
    int esc = is_short ? 7 : 31;
    int len_bits = is_short ? 3 : 5;
    int g, sfb;
    for (g = 0; g < cd->num_window_groups; ++g) {
        sfb = 0;
        while (sfb < cd->max_sfb) {
            int cb = (int)br_bits(br, 4);
            int len = 0, incr;
            if (cb == 12) /* reserved */
                return RIN_MEDIA_AAC_DECODE_CORRUPT;
            do {
                incr = (int)br_bits(br, len_bits);
                len += incr;
                if (len > cd->max_sfb - sfb)
                    return RIN_MEDIA_AAC_DECODE_CORRUPT;
            } while (incr == esc);
            {
                int i;
                for (i = 0; i < len; ++i)
                    cd->sect_cb[g][sfb + i] = (uint8_t)cb;
            }
            sfb += len;
            if (br->overrun) return RIN_MEDIA_AAC_DECODE_CORRUPT;
        }
    }
    return RIN_MEDIA_AAC_DECODE_OK;
}

static int parse_scalefactor_data(AacDecState* st, BitReader* br,
                                  AacChanData* cd)
{
    int sf_chain = cd->global_gain;
    int noise_chain = 0, noise_first = 1;
    int is_chain = 0;
    int g, sfb;
    for (g = 0; g < cd->num_window_groups; ++g) {
        for (sfb = 0; sfb < cd->max_sfb; ++sfb) {
            int cb = cd->sect_cb[g][sfb];
            if (cb == CB_ZERO) {
                cd->sf[g][sfb] = 0;
                continue;
            }
            if (cb == CB_NOISE) {
                if (noise_first) {
                    /* 9-bit preamble: nrg = field + global_gain
                     * - 346 (see the encoder's writer). */
                    int field = (int)br_bits(br, 9);
                    noise_chain = field + cd->global_gain - 346;
                    noise_first = 0;
                } else {
                    int idx = vlc_decode(st, &st->vlc[0], br);
                    if (idx < 0) return RIN_MEDIA_AAC_DECODE_CORRUPT;
                    noise_chain += idx - 60;
                }
                if (noise_chain < -400 || noise_chain > 500)
                    return RIN_MEDIA_AAC_DECODE_CORRUPT;
                cd->sf[g][sfb] = noise_chain;
            } else if (cb == CB_INTENSITY || cb == CB_INTENSITY2) {
                int idx = vlc_decode(st, &st->vlc[0], br);
                if (idx < 0) return RIN_MEDIA_AAC_DECODE_CORRUPT;
                is_chain += idx - 60;
                cd->sf[g][sfb] = is_chain;
            } else {
                int idx = vlc_decode(st, &st->vlc[0], br);
                if (idx < 0) return RIN_MEDIA_AAC_DECODE_CORRUPT;
                sf_chain += idx - 60;
                cd->sf[g][sfb] = sf_chain;
            }
        }
    }
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

static int parse_pulse_data(BitReader* br, AacChanData* cd)
{
    int n = (int)br_bits(br, 2) + 1;
    int start_sfb = (int)br_bits(br, 6);
    int pos, i;
    if (start_sfb >= cd->num_swb)
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    pos = cd->swb[start_sfb];
    cd->pulse_count = n;
    for (i = 0; i < n; ++i) {
        pos += (int)br_bits(br, 5);
        if (pos >= 1024) return RIN_MEDIA_AAC_DECODE_CORRUPT;
        cd->pulse_pos[i] = (uint16_t)pos;
        cd->pulse_amp[i] = (uint8_t)br_bits(br, 4);
    }
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

/* Step-up recursion identical to the encoder's (which mirrors the
 * reference decoder): builds direct-form coefficients from the
 * reflection values. */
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

static int parse_tns_one_filter(BitReader* br, AacChanData* cd, int w,
                                int f, int coef_res, int is_short)
{
    int length = (int)br_bits(br, is_short ? 4 : 6);
    int order = (int)br_bits(br, is_short ? 3 : 5);
    int max_order = is_short ? AAC_TNS_MAX_ORDER_SHORT
                             : AAC_TNS_MAX_ORDER_LONG;
    cd->tns_length[w][f] = (uint8_t)length;
    cd->tns_order[w][f] = (uint8_t)order;
    cd->tns_direction[w][f] = 0;
    if (length > cd->num_swb)
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    if (order > max_order)
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    if (order > 0) {
        int direction = br_bit(br);
        int compress = br_bit(br);
        int bits = (coef_res ? 4 : 3) - (compress ? 1 : 0);
        double par[AAC_TNS_MAX_ORDER_LONG];
        int i;
        cd->tns_direction[w][f] = (uint8_t)direction;
        for (i = 0; i < order; ++i) {
            int v = (int)br_bits(br, bits);
            int idx = v;
            if (compress) {
                /* Compressed indices keep the table extremes: the
                 * middle indices are the omitted ones. */
                int half = 1 << (bits - 1);
                if (v >= half) idx = v + ((coef_res ? 16 : 8) - (1 << bits));
            }
            par[i] = coef_res ? rin_aac_tns_coef_4[idx & 15]
                              : rin_aac_tns_coef_3[idx & 7];
        }
        tns_step_up(par, order, cd->tns_lpc[w][f]);
    }
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

static int parse_tns_data(BitReader* br, AacChanData* cd)
{
    int is_short = cd->window_sequence == SEQ_EIGHT_SHORT;
    int w;
    memset(cd->tns_n_filt, 0, sizeof(cd->tns_n_filt));
    if (is_short) {
        for (w = 0; w < 8; ++w) {
            int n_filt = br_bit(br);
            cd->tns_n_filt[w] = (uint8_t)n_filt;
            if (n_filt) {
                int coef_res = br_bit(br);
                int rc = parse_tns_one_filter(br, cd, w, 0, coef_res, 1);
                if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
            }
        }
    } else {
        int n_filt = (int)br_bits(br, 2);
        cd->tns_n_filt[0] = (uint8_t)n_filt;
        if (n_filt) {
            int coef_res = br_bit(br);
            int f;
            for (f = 0; f < n_filt; ++f) {
                int rc = parse_tns_one_filter(br, cd, 0, f, coef_res, 0);
                if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
            }
        }
    }
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

/* ---------------------------------------------------------------- */
/* Spectral data, dequantisation, joint stereo, TNS synthesis.       */

static int parse_spectral_data(AacDecState* st, BitReader* br,
                               AacChanData* cd)
{
    int is_short = cd->window_sequence == SEQ_EIGHT_SHORT;
    int g, sfb;
    memset(cd->specq, 0, sizeof(cd->specq));
    for (g = 0; g < cd->num_window_groups; ++g) {
        for (sfb = 0; sfb < cd->max_sfb; ++sfb) {
            int cb = cd->sect_cb[g][sfb];
            const AacBookInfo* book;
            int lo_b = cd->swb[sfb], hi_b = cd->swb[sfb + 1];
            int wi;
            if (cb == CB_ZERO || cb == CB_NOISE ||
                cb == CB_INTENSITY || cb == CB_INTENSITY2)
                continue;
            book = &k_books[cb];
            for (wi = 0; wi < cd->group_len[g]; ++wi) {
                int w = cd->group_start[g] + wi;
                int base = is_short ? w * 128 : 0;
                int k;
                for (k = lo_b; k < hi_b; k += book->dim) {
                    int idx, j;
                    int32_t vals[4];
                    if (k + book->dim > hi_b)
                        return RIN_MEDIA_AAC_DECODE_CORRUPT;
                    idx = vlc_decode(st, &st->vlc[cb], br);
                    if (idx < 0) return RIN_MEDIA_AAC_DECODE_CORRUPT;
                    /* The tuple index packs the FIRST coefficient
                     * as the most significant digit (the writer's
                     * Horner order in write_spectral_range). */
                    {
                        int div = 1, rem = idx, j;
                        for (j = 1; j < book->dim; ++j)
                            div *= book->range;
                        if (book->is_signed) {
                            for (j = 0; j < book->dim; ++j) {
                                int digit = rem / div;
                                rem -= digit * div;
                                div /= book->range;
                                vals[j] = digit - book->maxval;
                            }
                        } else {
                            int mag[4];
                            for (j = 0; j < book->dim; ++j) {
                                int digit = rem / div;
                                rem -= digit * div;
                                div /= book->range;
                                mag[j] = digit;
                            }
                            for (j = 0; j < book->dim; ++j) {
                                vals[j] = mag[j];
                                if (mag[j] != 0 && br_bit(br))
                                    vals[j] = -mag[j];
                            }
                            if (cb == 11) {
                                for (j = 0; j < book->dim; ++j) {
                                    if (mag[j] == 16) {
                                        /* Escape sequence: (e-4)
                                         * one bits, a zero bit,
                                         * then the low e bits of
                                         * (mag - 2^e), e in
                                         * [4, 11]. */
                                        int ones = 0, e, low;
                                        while (ones <= 7 && br_bit(br))
                                            ++ones;
                                        if (br->overrun || ones > 7)
                                            return RIN_MEDIA_AAC_DECODE_CORRUPT;
                                        e = ones + 4;
                                        low = (int)br_bits(br, e);
                                        if (br->overrun)
                                            return RIN_MEDIA_AAC_DECODE_CORRUPT;
                                        mag[j] = (1 << e) + low;
                                        vals[j] = vals[j] < 0
                                                      ? -mag[j]
                                                      : mag[j];
                                    }
                                }
                            }
                        }
                    }
                    for (j = 0; j < book->dim; ++j)
                        cd->specq[base + k + j] = vals[j];
                }
            }
        }
    }
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

static void apply_pulse_data(AacChanData* cd)
{
    int i;
    for (i = 0; i < cd->pulse_count; ++i) {
        int32_t q = cd->specq[cd->pulse_pos[i]];
        int amp = cd->pulse_amp[i];
        if (q > 0)
            q += amp;
        else if (q < 0)
            q -= amp;
        else
            q = amp;
        cd->specq[cd->pulse_pos[i]] = q;
    }
}

static double pns_random(AacDecState* st)
{
    /* 64-bit LCG (Knuth MMIX constants); the state is seeded from
     * the access unit's bytes at each frame start, so a given AU
     * always synthesises the same noise (see the header note). */
    uint64_t u;
    st->rng_state = st->rng_state * 6364136223846793005ULL +
                    1442695040888963407ULL;
    u = st->rng_state >> 11;
    return 2.0 * ((double)u * (1.0 / 9007199254740992.0)) - 1.0;
}

/* Dequantise one channel into cd->spec. intensity_src, when
 * non-NULL, is the pair partner whose dequantised spectrum feeds
 * this channel's intensity bands. */
static int dequant_channel(AacDecState* st, AacChanData* cd,
                           const AacChanData* intensity_src)
{
    int is_short = cd->window_sequence == SEQ_EIGHT_SHORT;
    int g, sfb;
    memset(cd->spec, 0, sizeof(cd->spec));
    for (g = 0; g < cd->num_window_groups; ++g) {
        for (sfb = 0; sfb < cd->max_sfb; ++sfb) {
            int cb = cd->sect_cb[g][sfb];
            int lo_b = cd->swb[sfb], hi_b = cd->swb[sfb + 1];
            int wi;
            if (cb == CB_ZERO) continue;
            if (cb == CB_NOISE) {
                double target = pow(2.0, 0.5 * (double)cd->sf[g][sfb]);
                for (wi = 0; wi < cd->group_len[g]; ++wi) {
                    int w = cd->group_start[g] + wi;
                    int base = is_short ? w * 128 : 0;
                    double r[1024];
                    double sum = 0.0, scale;
                    int i, cnt = hi_b - lo_b;
                    for (i = 0; i < cnt; ++i) {
                        r[i] = pns_random(st);
                        sum += r[i] * r[i];
                    }
                    if (sum <= 0.0) {
                        cd->spec[base + lo_b] = sqrt(target);
                        continue;
                    }
                    scale = sqrt(target / sum);
                    for (i = 0; i < cnt; ++i)
                        cd->spec[base + lo_b + i] = r[i] * scale;
                }
            } else if (cb == CB_INTENSITY || cb == CB_INTENSITY2) {
                double gain;
                if (intensity_src == NULL)
                    return RIN_MEDIA_AAC_DECODE_CORRUPT;
                if (intensity_src->window_sequence !=
                        cd->window_sequence ||
                    intensity_src->num_window_groups !=
                        cd->num_window_groups ||
                    memcmp(intensity_src->group_len, cd->group_len,
                           sizeof(cd->group_len)) != 0)
                    return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
                gain = pow(2.0, -0.25 * (double)cd->sf[g][sfb]);
                /* INTENSITY_HCB (14) is the out-of-phase book:
                 * the partner spectrum is negated. INTENSITY_
                 * HCB2 (15) reconstructs in phase. (Verified
                 * against the reference decoder on streams using
                 * each book: negating book 15 instead collapses
                 * those frames to ~0 dB agreement.) */
                if (cb == CB_INTENSITY) gain = -gain;
                for (wi = 0; wi < cd->group_len[g]; ++wi) {
                    int w = cd->group_start[g] + wi;
                    int base = is_short ? w * 128 : 0;
                    int k;
                    for (k = lo_b; k < hi_b; ++k)
                        cd->spec[base + k] =
                            intensity_src->spec[base + k] * gain;
                }
            } else {
                double gain =
                    pow(2.0, 0.25 * ((double)cd->sf[g][sfb] - 100.0));
                for (wi = 0; wi < cd->group_len[g]; ++wi) {
                    int w = cd->group_start[g] + wi;
                    int base = is_short ? w * 128 : 0;
                    int k;
                    for (k = lo_b; k < hi_b; ++k) {
                        int32_t q = cd->specq[base + k];
                        double mag = st->pow43[q < 0 ? -q : q];
                        cd->spec[base + k] = (q < 0 ? -mag : mag) * gain;
                    }
                }
            }
        }
    }
    return RIN_MEDIA_AAC_DECODE_OK;
}

static void apply_ms(AacChanData* c0, AacChanData* c1,
                     int mask_present, const uint8_t* ms_used)
{
    int is_short = c0->window_sequence == SEQ_EIGHT_SHORT;
    int g, sfb;
    for (g = 0; g < c0->num_window_groups; ++g) {
        for (sfb = 0; sfb < c0->max_sfb; ++sfb) {
            int cb0, cb1, wi;
            if (mask_present == 1 &&
                !ms_used[g * AAC_MAX_SFB + sfb])
                continue;
            cb0 = c0->sect_cb[g][sfb];
            cb1 = c1->sect_cb[g][sfb];
            /* MS combines real spectral values only: noise bands
             * (synthesised locally per channel) and intensity
             * bands (already reconstructed from the partner) are
             * excluded. A zero band on either side is fine: it
             * contributes zeros, which is exactly how an encoder
             * signals an all-MS frame whose side channel vanishes
             * (ms_mask_present = 2 with zero side bands). */
            if (cb0 >= CB_NOISE || cb1 >= CB_NOISE)
                continue;
            for (wi = 0; wi < c0->group_len[g]; ++wi) {
                int w = c0->group_start[g] + wi;
                int base = is_short ? w * 128 : 0;
                int k;
                for (k = c0->swb[sfb]; k < c0->swb[sfb + 1]; ++k) {
                    double m = c0->spec[base + k];
                    double s = c1->spec[base + k];
                    c0->spec[base + k] = m + s;
                    c1->spec[base + k] = m - s;
                }
            }
        }
    }
}

/* All-pole TNS synthesis over one region with zero state at the
 * region start: the exact inverse of the encoder's in-region FIR
 * (see tns_one_window in rinmedia_aac_encode.c). */
static void tns_filter(double* spec, const double* lpc, int order,
                       int start, int end, int direction)
{
    int i, j;
    if (order <= 0 || end <= start) return;
    if (direction == 0) {
        for (i = start; i < end; ++i) {
            double acc = spec[i];
            int up = (i - start < order) ? i - start : order;
            for (j = 1; j <= up; ++j) acc -= lpc[j - 1] * spec[i - j];
            spec[i] = acc;
        }
    } else {
        for (i = end - 1; i >= start; --i) {
            double acc = spec[i];
            int up = (end - 1 - i < order) ? end - 1 - i : order;
            for (j = 1; j <= up; ++j) acc -= lpc[j - 1] * spec[i + j];
            spec[i] = acc;
        }
    }
}

/* The top band of a TNS filter region whose bottom edge is
 * `bottom`: the region is clamped by max_sfb and by the standard's
 * per-rate TNS band limit -- spectral lines above tns_max_bands are
 * never shaped, even when the frame codes them (max_sfb can exceed
 * the TNS limit; the encoder's shaping region ends at the limit,
 * so synthesis must end there too or it filters unshaped lines). */
static int tns_region_end(const AacChanData* cd, int bottom)
{
    int end = bottom < cd->max_sfb ? bottom : cd->max_sfb;
    if (end > cd->tns_max_bands) end = cd->tns_max_bands;
    return end;
}

static void apply_tns(AacChanData* cd)
{
    if (!cd->tns_present) return;
    if (cd->window_sequence == SEQ_EIGHT_SHORT) {
        int w;
        for (w = 0; w < 8; ++w) {
            int bottom, top, start, end;
            if (!cd->tns_n_filt[w]) continue;
            bottom = cd->num_swb;
            top = bottom - cd->tns_length[w][0];
            start = cd->swb[top];
            end = cd->swb[tns_region_end(cd, bottom)];
            tns_filter(cd->spec + w * 128, cd->tns_lpc[w][0],
                       cd->tns_order[w][0], start, end,
                       cd->tns_direction[w][0]);
        }
    } else {
        int bottom = cd->num_swb;
        int f;
        for (f = 0; f < cd->tns_n_filt[0]; ++f) {
            int top = bottom - cd->tns_length[0][f];
            int start = cd->swb[top];
            int end = cd->swb[tns_region_end(cd, bottom)];
            tns_filter(cd->spec, cd->tns_lpc[0][f], cd->tns_order[0][f],
                       start, end, cd->tns_direction[0][f]);
            bottom = top;
        }
    }
}

/* ---------------------------------------------------------------- */
/* Filterbank: IMDCT, windowing, overlap-add.                        */

/* IMDCT normalisation: the standard's dequantisation places the
 * spectrum 2^16 above the encoder's forward MDCT domain (see the
 * header), and the synthesis factor folded into the (2/N) IMDCT
 * below -- (2/2048) * 2^-15 * 32768 = 1/1024 for long windows and
 * (2/256) * 2^-15 * 32768 = 1/128 for short windows, in S16 output
 * units -- is the composite that makes the pair an exact inverse
 * of the encoder's unnormalised forward sum, calibrated against
 * the reference decoder (a full-scale sine reconstructs at full
 * scale). The overlap tail is kept in these S16 units. */
static void synthesize_channel(AacDecState* st, const AacChanData* cd,
                               int out_channel, uint32_t total_channels)
{
    double* frame = st->imdct_buf;
    /* The transmitted window_shape governs this frame's right
     * half and the next frame's left half (ISO/IEC 14496-3 window
     * pairing): the left half is built from the shape the previous
     * frame transmitted (st->prev_shape, sine at stream start),
     * the right half from this frame's own shape. The start slope
     * belongs to the right half, the stop slope to the left. For
     * EIGHT_SHORT only the first short window's left half pairs
     * with the previous frame; all other short-window halves are
     * this frame's own. */
    const int prev_shape = st->prev_shape[out_channel];
    const int cur_shape = cd->window_shape;
    int i, n;
    memset(frame, 0, 2048 * sizeof(double));
    st->pending_prev_shape[out_channel] = cur_shape;
    if (cd->window_sequence == SEQ_EIGHT_SHORT) {
        const double* win_prev = st->win_short[prev_shape];
        const double* win_cur = st->win_short[cur_shape];
        int w, k;
        for (w = 0; w < 8; ++w) {
            const double* spec = cd->spec + w * 128;
            double* dst = frame + 448 + w * 128;
            for (n = 0; n < 256; ++n) {
                double acc = 0.0;
                double wgt;
                for (k = 0; k < 128; ++k) {
                    int idx = (int)(((2 * n + 129) * (2 * k + 1) * 8) &
                                    8191);
                    acc += spec[k] * st->cos_tab[idx];
                }
                wgt = (w == 0 && n < 128) ? win_prev[n] : win_cur[n];
                dst[n] += acc * wgt * (1.0 / 128.0);
            }
        }
    } else {
        const double* lw_prev = st->win_long[prev_shape];
        const double* lw_cur = st->win_long[cur_shape];
        const double* sw_prev = st->win_short[prev_shape];
        const double* sw_cur = st->win_short[cur_shape];
        double* win = st->win_build;
        int k;
        if (cd->window_sequence == SEQ_ONLY_LONG) {
            memcpy(win, lw_prev, 1024 * sizeof(double));
            memcpy(win + 1024, lw_cur + 1024, 1024 * sizeof(double));
        } else if (cd->window_sequence == SEQ_LONG_START) {
            memcpy(win, lw_prev, 1024 * sizeof(double));
            for (n = 1024; n < 1472; ++n) win[n] = 1.0;
            for (n = 1472; n < 1600; ++n)
                win[n] = sw_cur[128 + (n - 1472)];
            for (n = 1600; n < 2048; ++n) win[n] = 0.0;
        } else { /* SEQ_LONG_STOP */
            for (n = 0; n < 448; ++n) win[n] = 0.0;
            for (n = 448; n < 576; ++n) win[n] = sw_prev[n - 448];
            for (n = 576; n < 1024; ++n) win[n] = 1.0;
            memcpy(win + 1024, lw_cur + 1024, 1024 * sizeof(double));
        }
        for (n = 0; n < 2048; ++n) {
            double acc = 0.0;
            for (k = 0; k < 1024; ++k) {
                int idx = (int)(((2 * n + 1025) * (2 * k + 1)) & 8191);
                acc += cd->spec[k] * st->cos_tab[idx];
            }
            frame[n] = acc * win[n] * (1.0 / 1024.0);
        }
    }
    for (i = 0; i < 1024; ++i) {
        double v = st->overlap[out_channel][i] + frame[i];
        long s;
        if (v > 32767.0)
            s = 32767;
        else if (v < -32768.0)
            s = -32768;
        else
            s = lrint(v);
        st->out_buf[i * (int)total_channels + out_channel] =
            (int16_t)s;
        st->pending_overlap[out_channel][i] = frame[1024 + i];
    }
}

/* ---------------------------------------------------------------- */
/* Element-level parsing.                                            */

/* Parse one individual channel stream (global gain through
 * spectral data) and dequantise it. ics_mode: 0 = parse ICS here,
 * 1 = ICS already installed in cd (common window / LFE template). */
static int parse_channel_stream(AacDecState* st, BitReader* br,
                                AacChanData* cd, uint32_t sr_index,
                                int ics_mode,
                                const AacChanData* intensity_src)
{
    int rc;
    cd->global_gain = (int)br_bits(br, 8);
    if (ics_mode == 0) {
        rc = parse_ics_info(br, cd, sr_index);
        if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    }
    rc = parse_section_data(br, cd);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    rc = parse_scalefactor_data(st, br, cd);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    cd->pulse_count = 0;
    if (br_bit(br)) {
        rc = parse_pulse_data(br, cd);
        if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    }
    cd->tns_present = br_bit(br);
    if (cd->tns_present) {
        rc = parse_tns_data(br, cd);
        if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    }
    if (br_bit(br)) /* gain_control_data_present: an SSR tool */
        return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    if (br->overrun) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    rc = parse_spectral_data(st, br, cd);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    apply_pulse_data(cd);
    return dequant_channel(st, cd, intensity_src);
}

static void install_ics(AacChanData* cd, const AacChanData* src)
{
    cd->window_sequence = src->window_sequence;
    cd->window_shape = src->window_shape;
    cd->max_sfb = src->max_sfb;
    cd->num_window_groups = src->num_window_groups;
    memcpy(cd->group_len, src->group_len, sizeof(cd->group_len));
    memcpy(cd->group_start, src->group_start,
           sizeof(cd->group_start));
    cd->num_swb = src->num_swb;
    cd->swb = src->swb;
    cd->tns_max_bands = src->tns_max_bands;
}

static int parse_sce(AacDecState* st, BitReader* br, uint32_t sr_index,
                     int out_channel, uint32_t total_channels)
{
    AacChanData* cd = st->chan[0];
    int rc;
    (void)br_bits(br, 4); /* element_instance_tag */
    rc = parse_channel_stream(st, br, cd, sr_index, 0, NULL);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    apply_tns(cd);
    synthesize_channel(st, cd, out_channel, total_channels);
    return RIN_MEDIA_AAC_DECODE_OK;
}

static int parse_lfe(AacDecState* st, BitReader* br, uint32_t sr_index,
                     int out_channel, uint32_t total_channels)
{
    AacChanData* cd = st->chan[0];
    int rc;
    (void)br_bits(br, 4); /* element_instance_tag */
    /* The LFE carries a regular individual channel stream, ICS
     * info included (encoders in practice always signal a long
     * sine window, but the syntax is the general one). */
    rc = parse_channel_stream(st, br, cd, sr_index, 0, NULL);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    apply_tns(cd);
    synthesize_channel(st, cd, out_channel, total_channels);
    return RIN_MEDIA_AAC_DECODE_OK;
}

static int parse_cpe(AacDecState* st, BitReader* br, uint32_t sr_index,
                     int out_channel, uint32_t total_channels)
{
    AacChanData* c0 = st->chan[0];
    AacChanData* c1 = st->chan[1];
    uint8_t ms_used[AAC_MAX_GROUPS * AAC_MAX_SFB];
    int common, mask_present = 0, rc;
    (void)br_bits(br, 4); /* element_instance_tag */
    common = br_bit(br);
    memset(ms_used, 0, sizeof(ms_used));
    if (common) {
        rc = parse_ics_info(br, c0, sr_index);
        if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
        install_ics(c1, c0);
        mask_present = (int)br_bits(br, 2);
        if (mask_present == 1) {
            int g, sfb;
            for (g = 0; g < c0->num_window_groups; ++g)
                for (sfb = 0; sfb < c0->max_sfb; ++sfb)
                    ms_used[g * AAC_MAX_SFB + sfb] =
                        (uint8_t)br_bit(br);
        }
        if (br->overrun) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    }
    rc = parse_channel_stream(st, br, c0, sr_index, common ? 1 : 0,
                              NULL);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    rc = parse_channel_stream(st, br, c1, sr_index, common ? 1 : 0,
                              c0);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
    if (common && mask_present != 0)
        apply_ms(c0, c1, mask_present, ms_used);
    apply_tns(c0);
    apply_tns(c1);
    synthesize_channel(st, c0, out_channel, total_channels);
    synthesize_channel(st, c1, out_channel + 1, total_channels);
    return RIN_MEDIA_AAC_DECODE_OK;
}

static int skip_dse(BitReader* br)
{
    uint32_t count;
    int align;
    (void)br_bits(br, 4); /* element_instance_tag */
    align = br_bit(br);
    count = br_bits(br, 8);
    if (count == 255) count += br_bits(br, 8);
    if (align) br_align_byte(br);
    br_skip(br, (size_t)count * 8u);
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

static int skip_fil(BitReader* br)
{
    uint32_t count = br_bits(br, 4);
    if (count == 15) count += br_bits(br, 8) - 1u;
    /* count payload bytes follow, the first nibble being the
     * extension type; every extension payload is skipped whole. */
    br_skip(br, (size_t)count * 8u);
    return br->overrun ? RIN_MEDIA_AAC_DECODE_CORRUPT
                       : RIN_MEDIA_AAC_DECODE_OK;
}

/* Parse a program config element. When the stream's layout is not
 * established yet (channel_configuration 0) the PCE establishes
 * it; otherwise the PCE's layout must match the configured one. */
static int parse_pce(AacDecState* st, BitReader* br)
{
    uint8_t layout[AAC_MAX_ELEMENTS_PER_BLOCK];
    int count = 0;
    uint32_t channels = 0;
    int i, j;
    (void)br_bits(br, 4); /* element_instance_tag */
    if (br_bits(br, 2) != 1) /* profile: 1 = LC in the 2-bit field */
        return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    if (br_bits(br, 4) != st->sr_index)
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    for (i = 0; i < 3; ++i) { /* front, side, back */
        int n = (int)br_bits(br, 4);
        for (j = 0; j < n; ++j) {
            int is_cpe = br_bit(br);
            (void)br_bits(br, 4); /* tag select */
            if (count >= AAC_MAX_ELEMENTS_PER_BLOCK)
                return RIN_MEDIA_AAC_DECODE_CORRUPT;
            layout[count++] = (uint8_t)(is_cpe ? ELE_CPE : ELE_SCE);
            channels += is_cpe ? 2u : 1u;
        }
    }
    {
        int n = (int)br_bits(br, 4); /* LFE elements */
        for (j = 0; j < n; ++j) {
            (void)br_bits(br, 4);
            if (count >= AAC_MAX_ELEMENTS_PER_BLOCK)
                return RIN_MEDIA_AAC_DECODE_CORRUPT;
            layout[count++] = ELE_LFE;
            channels += 1u;
        }
    }
    {
        int n = (int)br_bits(br, 4); /* associated data elements */
        for (j = 0; j < n; ++j) (void)br_bits(br, 4);
        n = (int)br_bits(br, 4); /* valid CC elements */
        for (j = 0; j < n; ++j) {
            (void)br_bit(br);
            (void)br_bits(br, 4);
        }
    }
    if (br_bit(br)) (void)br_bits(br, 4); /* mono mixdown */
    if (br_bit(br)) (void)br_bits(br, 4); /* stereo mixdown */
    if (br_bit(br)) {
        (void)br_bits(br, 2);
        (void)br_bit(br);
    }
    {
        uint32_t comment_bytes = br_bits(br, 8);
        br_skip(br, (size_t)comment_bytes * 8u);
    }
    if (br->overrun) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    if (channels == 0 || channels > RIN_MEDIA_AAC_DECODE_MAX_CHANNELS)
        return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    if (st->layout_valid) {
        if (st->layout_count != count ||
            memcmp(st->layout, layout, (size_t)count) != 0 ||
            st->channels != channels)
            return RIN_MEDIA_AAC_DECODE_CORRUPT;
    } else {
        memcpy(st->layout, layout, (size_t)count);
        st->layout_count = count;
        st->channels = channels;
        st->layout_valid = 1;
    }
    return RIN_MEDIA_AAC_DECODE_OK;
}

static void build_layout(AacDecState* st, uint32_t chan_config)
{
    static const uint8_t layouts[8][5] = {
        {0, 0, 0, 0, 0},
        {ELE_SCE, 0, 0, 0, 0},
        {ELE_CPE, 0, 0, 0, 0},
        {ELE_SCE, ELE_CPE, 0, 0, 0},
        {ELE_SCE, ELE_CPE, ELE_SCE, 0, 0},
        {ELE_SCE, ELE_CPE, ELE_CPE, 0, 0},
        {ELE_SCE, ELE_CPE, ELE_CPE, ELE_LFE, 0},
        {ELE_SCE, ELE_CPE, ELE_CPE, ELE_CPE, ELE_LFE}
    };
    static const uint8_t counts[8] = {0, 1, 1, 2, 3, 3, 4, 5};
    st->layout_count = counts[chan_config];
    memcpy(st->layout, layouts[chan_config],
           (size_t)st->layout_count);
    st->channels = k_config_channels[chan_config];
    st->layout_valid = chan_config != 0;
}

/* Decode one raw_data_block into st->out_buf (interleaved with the
 * layout's channel count). On success *channels_out receives the
 * channel count; the pending overlap tails are committed by the
 * caller. On failure the overlap state is left for the caller to
 * reset per the documented recovery rule. */
static int decode_raw_block(AacDecState* st, const uint8_t* data,
                            size_t size, uint32_t* channels_out)
{
    BitReader br;
    int layout_idx = 0, out_channel = 0, elements = 0;
    uint64_t hash = 1469598103934665603ULL;
    size_t i;
    /* Seed the PNS generator from the access unit itself (FNV-1a
     * 64): the same AU always synthesises the same noise, in any
     * stream position and after any reset. */
    for (i = 0; i < size; ++i) {
        hash ^= data[i];
        hash *= 1099511628211ULL;
    }
    st->rng_state = hash | 1u;
    br.data = data;
    br.size = size;
    br.bitpos = 0;
    br.overrun = 0;
    for (;;) {
        int id, rc = RIN_MEDIA_AAC_DECODE_OK;
        if (br.bitpos + 3 > size * 8u)
            return RIN_MEDIA_AAC_DECODE_CORRUPT;
        id = (int)br_bits(&br, 3);
        if (id == ELE_END) break;
        if (++elements > AAC_MAX_ELEMENTS_PER_BLOCK)
            return RIN_MEDIA_AAC_DECODE_CORRUPT;
        switch (id) {
        case ELE_DSE:
            rc = skip_dse(&br);
            break;
        case ELE_FIL:
            rc = skip_fil(&br);
            break;
        case ELE_PCE:
            rc = parse_pce(st, &br);
            break;
        case ELE_CCE:
            return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
        case ELE_SCE:
        case ELE_CPE:
        case ELE_LFE:
            if (!st->layout_valid ||
                layout_idx >= st->layout_count ||
                st->layout[layout_idx] != (uint8_t)id)
                return RIN_MEDIA_AAC_DECODE_CORRUPT;
            if (id == ELE_SCE)
                rc = parse_sce(st, &br, st->sr_index, out_channel,
                               st->channels);
            else if (id == ELE_CPE)
                rc = parse_cpe(st, &br, st->sr_index, out_channel,
                               st->channels);
            else
                rc = parse_lfe(st, &br, st->sr_index, out_channel,
                               st->channels);
            if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
            out_channel += (id == ELE_CPE) ? 2 : 1;
            ++layout_idx;
            break;
        default:
            return RIN_MEDIA_AAC_DECODE_CORRUPT;
        }
        if (rc != RIN_MEDIA_AAC_DECODE_OK) return rc;
        if (br.overrun) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    }
    if (!st->layout_valid || layout_idx != st->layout_count)
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    *channels_out = st->channels;
    return RIN_MEDIA_AAC_DECODE_OK;
}

/* ---------------------------------------------------------------- */
/* Public API.                                                       */

size_t rin_media_aac_decode_scratch_size(
    const RinMediaAacDecodeConfigV1* config)
{
    if (!rin_media_aac_decode_config_valid(config)) return 0;
    return sizeof(AacScratch);
}

int rin_media_aac_decode_config_valid(
    const RinMediaAacDecodeConfigV1* config)
{
    if (config == NULL) return 0;
    if (config->struct_size < sizeof(RinMediaAacDecodeConfigV1))
        return 0;
    if (config->abi_version != RIN_MEDIA_AAC_DECODE_ABI_V1) return 0;
    if (config->reserved0 != 0) return 0;
    if (config->reserved1[0] != 0 || config->reserved1[1] != 0)
        return 0;
    return 1;
}

static void build_tables(AacDecState* st)
{
    uint16_t pool = 0;
    int i;
    for (i = 0; i < 8192; ++i)
        st->cos_tab[i] = cos(2.0 * AAC_PI * (double)i / 8192.0);
    for (i = 0; i < 2048; ++i)
        st->win_long[0][i] =
            sin(AAC_PI * ((double)i + 0.5) / 2048.0);
    for (i = 0; i < 256; ++i)
        st->win_short[0][i] =
            sin(AAC_PI * ((double)i + 0.5) / 256.0);
    build_kbd_window(st->win_long[1], 2048, 4.0);
    build_kbd_window(st->win_short[1], 256, 6.0);
    for (i = 0; i < 8192; ++i)
        st->pow43[i] = pow((double)i, 4.0 / 3.0);
    vlc_build_book(st, 0, rin_aac_sf_code, rin_aac_sf_bits, 121,
                   &pool);
    vlc_build_book(st, 1, rin_aac_cb1_code, rin_aac_cb1_bits, 81,
                   &pool);
    vlc_build_book(st, 2, rin_aac_cb2_code, rin_aac_cb2_bits, 81,
                   &pool);
    vlc_build_book(st, 3, rin_aac_cb3_code, rin_aac_cb3_bits, 81,
                   &pool);
    vlc_build_book(st, 4, rin_aac_cb4_code, rin_aac_cb4_bits, 81,
                   &pool);
    vlc_build_book(st, 5, rin_aac_cb5_code, rin_aac_cb5_bits, 81,
                   &pool);
    vlc_build_book(st, 6, rin_aac_cb6_code, rin_aac_cb6_bits, 81,
                   &pool);
    vlc_build_book(st, 7, rin_aac_cb7_code, rin_aac_cb7_bits, 64,
                   &pool);
    vlc_build_book(st, 8, rin_aac_cb8_code, rin_aac_cb8_bits, 64,
                   &pool);
    vlc_build_book(st, 9, rin_aac_cb9_code, rin_aac_cb9_bits, 169,
                   &pool);
    vlc_build_book(st, 10, rin_aac_cb10_code, rin_aac_cb10_bits,
                   169, &pool);
    vlc_build_book(st, 11, rin_aac_cb11_code, rin_aac_cb11_bits,
                   289, &pool);
}

int rin_media_aac_decode_init(RinMediaAacDecoderV1* decoder,
                              void* scratch, size_t scratch_bytes,
                              const RinMediaAacDecodeConfigV1* config)
{
    AacScratch* sc;
    if (decoder == NULL || scratch == NULL) return 0;
    if (!rin_media_aac_decode_config_valid(config)) return 0;
    if (scratch_bytes < sizeof(AacScratch)) return 0;
    memset(decoder, 0, sizeof(*decoder));
    memset(scratch, 0, sizeof(AacScratch));
    sc = (AacScratch*)scratch;
    sc->st.chan[0] = &sc->chan0;
    sc->st.chan[1] = &sc->chan1;
    build_tables(&sc->st);
    decoder->struct_size = (uint32_t)sizeof(*decoder);
    decoder->state = scratch;
    decoder->abi_version = RIN_MEDIA_AAC_DECODE_ABI_V1;
    return 1;
}

static AacDecState* dec_state(RinMediaAacDecoderV1* decoder)
{
    if (decoder == NULL || decoder->state == NULL) return NULL;
    if (decoder->struct_size < sizeof(RinMediaAacDecoderV1))
        return NULL;
    return &((AacScratch*)decoder->state)->st;
}

static void reset_stream_state(RinMediaAacDecoderV1* decoder,
                               AacDecState* st)
{
    memset(st->overlap, 0, sizeof(st->overlap));
    memset(st->pending_overlap, 0, sizeof(st->pending_overlap));
    memset(st->prev_shape, 0, sizeof(st->prev_shape));
    memset(st->pending_prev_shape, 0, sizeof(st->pending_prev_shape));
    st->adts_locked = 0;
    if (st->mode == 1) {
        build_layout(st, st->chan_config);
    } else {
        st->layout_valid = 0;
        st->layout_count = 0;
        st->channels = 0;
    }
    if (st->mode == 1) {
        decoder->channels = st->channels;
    } else {
        decoder->channels = 0;
    }
}

int rin_media_aac_decode_configure_asc(RinMediaAacDecoderV1* decoder,
                                       const uint8_t* asc,
                                       size_t asc_bytes)
{
    AacDecState* st = dec_state(decoder);
    BitReader br;
    uint32_t aot, sr_index, chan_config;
    if (st == NULL || asc == NULL || asc_bytes < 2)
        return RIN_MEDIA_AAC_DECODE_INVALID;
    br.data = asc;
    br.size = asc_bytes;
    br.bitpos = 0;
    br.overrun = 0;
    aot = br_bits(&br, 5);
    if (aot == 31) aot = 32 + br_bits(&br, 6);
    sr_index = br_bits(&br, 4);
    if (sr_index == 15) /* explicit rate: no scalefactor-band table */
        return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    if (sr_index > 12) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    chan_config = br_bits(&br, 4);
    if (br.overrun) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    if (aot != 2) /* only AAC LC is in the subset */
        return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    if (chan_config > 7) return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    st->mode = 1;
    st->sr_index = sr_index;
    st->chan_config = chan_config;
    decoder->audio_object_type = aot;
    decoder->sampling_index = sr_index;
    decoder->sample_rate = k_sample_rates[sr_index];
    decoder->channel_configuration = chan_config;
    reset_stream_state(decoder, st);
    return RIN_MEDIA_AAC_DECODE_OK;
}

int rin_media_aac_decode_configure_adts(RinMediaAacDecoderV1* decoder)
{
    AacDecState* st = dec_state(decoder);
    if (st == NULL) return RIN_MEDIA_AAC_DECODE_INVALID;
    st->mode = 2;
    st->sr_index = 0;
    st->chan_config = 0;
    decoder->audio_object_type = 2;
    decoder->sampling_index = 0;
    decoder->sample_rate = 0;
    decoder->channel_configuration = 0;
    reset_stream_state(decoder, st);
    return RIN_MEDIA_AAC_DECODE_OK;
}

int rin_media_aac_decode_reset(RinMediaAacDecoderV1* decoder)
{
    AacDecState* st = dec_state(decoder);
    if (st == NULL || st->mode == 0)
        return RIN_MEDIA_AAC_DECODE_INVALID;
    reset_stream_state(decoder, st);
    if (st->mode == 2) {
        decoder->sampling_index = 0;
        decoder->sample_rate = 0;
        decoder->channel_configuration = 0;
    }
    return RIN_MEDIA_AAC_DECODE_OK;
}

/* Shared tail of both decode entry points: run the block, commit
 * or roll back per the documented recovery rule, and copy out. */
static int finish_decode(RinMediaAacDecoderV1* decoder,
                         AacDecState* st, const uint8_t* data,
                         size_t size, int16_t* out,
                         size_t out_capacity_bytes,
                         RinMediaAacDecodedFrameV1* frame,
                         size_t* frame_size)
{
    uint32_t channels = 0;
    size_t needed;
    int rc;
    if (out == NULL) return RIN_MEDIA_AAC_DECODE_INVALID;
    if (st->layout_valid &&
        out_capacity_bytes <
            (size_t)RIN_MEDIA_AAC_DECODE_FRAME_SAMPLES * st->channels *
                sizeof(int16_t))
        return RIN_MEDIA_AAC_DECODE_OUTPUT_TOO_SMALL;
    if (!st->layout_valid &&
        out_capacity_bytes <
            (size_t)RIN_MEDIA_AAC_DECODE_FRAME_SAMPLES *
                RIN_MEDIA_AAC_DECODE_MAX_CHANNELS * sizeof(int16_t))
        return RIN_MEDIA_AAC_DECODE_OUTPUT_TOO_SMALL;
    memcpy(st->pending_prev_shape, st->prev_shape,
           sizeof(st->prev_shape));
    rc = decode_raw_block(st, data, size, &channels);
    if (rc != RIN_MEDIA_AAC_DECODE_OK) {
        /* Documented recovery: overlap tails reset to silence and
         * the previous-shape state resets with them; the caller's
         * output span is untouched. */
        memset(st->overlap, 0, sizeof(st->overlap));
        memset(st->pending_overlap, 0, sizeof(st->pending_overlap));
        memset(st->prev_shape, 0, sizeof(st->prev_shape));
        memset(st->pending_prev_shape, 0,
               sizeof(st->pending_prev_shape));
        return rc;
    }
    needed = (size_t)RIN_MEDIA_AAC_DECODE_FRAME_SAMPLES * channels *
             sizeof(int16_t);
    if (out_capacity_bytes < needed)
        return RIN_MEDIA_AAC_DECODE_OUTPUT_TOO_SMALL;
    memcpy(st->overlap, st->pending_overlap, sizeof(st->overlap));
    memcpy(st->prev_shape, st->pending_prev_shape,
           sizeof(st->prev_shape));
    memcpy(out, st->out_buf, needed);
    decoder->channels = channels;
    if (frame != NULL) {
        frame->struct_size = (uint32_t)sizeof(*frame);
        frame->sample_rate = decoder->sample_rate;
        frame->channels = channels;
        frame->samples_per_channel =
            RIN_MEDIA_AAC_DECODE_FRAME_SAMPLES;
    }
    if (frame_size != NULL) *frame_size = needed;
    return RIN_MEDIA_AAC_DECODE_OK;
}

int rin_media_aac_decode_frame(RinMediaAacDecoderV1* decoder,
                               const uint8_t* data, size_t size,
                               int16_t* out, size_t out_capacity_bytes,
                               RinMediaAacDecodedFrameV1* frame,
                               size_t* frame_size)
{
    AacDecState* st = dec_state(decoder);
    if (st == NULL || data == NULL || size == 0)
        return RIN_MEDIA_AAC_DECODE_INVALID;
    if (st->mode != 1) return RIN_MEDIA_AAC_DECODE_INVALID;
    return finish_decode(decoder, st, data, size, out,
                         out_capacity_bytes, frame, frame_size);
}

int rin_media_aac_decode_adts_frame(RinMediaAacDecoderV1* decoder,
                                    const uint8_t* data, size_t size,
                                    int16_t* out,
                                    size_t out_capacity_bytes,
                                    RinMediaAacDecodedFrameV1* frame,
                                    size_t* frame_size)
{
    AacDecState* st = dec_state(decoder);
    BitReader br;
    uint32_t profile, sr_index, chan_config, frame_length;
    int protection_absent, header_bytes;
    if (st == NULL || data == NULL || size < 7)
        return RIN_MEDIA_AAC_DECODE_INVALID;
    if (st->mode != 2) return RIN_MEDIA_AAC_DECODE_INVALID;
    br.data = data;
    br.size = size;
    br.bitpos = 0;
    br.overrun = 0;
    if (br_bits(&br, 12) != 0xFFFu)
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    (void)br_bit(&br); /* ID: MPEG-4 (0) or MPEG-2 (1); same layout */
    if (br_bits(&br, 2) != 0) /* layer */
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    protection_absent = br_bit(&br);
    profile = br_bits(&br, 2);
    sr_index = br_bits(&br, 4);
    (void)br_bit(&br); /* private */
    chan_config = br_bits(&br, 3);
    (void)br_bit(&br); /* original/copy */
    (void)br_bit(&br); /* home */
    (void)br_bit(&br); /* copyright identification bit */
    (void)br_bit(&br); /* copyright identification start */
    frame_length = br_bits(&br, 13);
    (void)br_bits(&br, 11); /* buffer fullness */
    if (br_bits(&br, 2) != 0) /* raw_data_blocks > 0: not supported */
        return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    if (br.overrun) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    if (profile + 1 != 2) /* only AAC LC */
        return RIN_MEDIA_AAC_DECODE_UNSUPPORTED;
    if (sr_index >= 13) return RIN_MEDIA_AAC_DECODE_CORRUPT;
    header_bytes = protection_absent ? 7 : 9;
    if (frame_length < (uint32_t)header_bytes ||
        frame_length > size)
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    if (!st->adts_locked) {
        st->sr_index = sr_index;
        st->chan_config = chan_config;
        build_layout(st, chan_config);
        st->adts_locked = 1;
        decoder->sampling_index = sr_index;
        decoder->sample_rate = k_sample_rates[sr_index];
        decoder->channel_configuration = chan_config;
        decoder->channels = st->channels;
    } else if (sr_index != st->sr_index ||
               chan_config != st->chan_config) {
        return RIN_MEDIA_AAC_DECODE_CORRUPT;
    }
    return finish_decode(decoder, st, data + header_bytes,
                         frame_length - (size_t)header_bytes, out,
                         out_capacity_bytes, frame, frame_size);
}
