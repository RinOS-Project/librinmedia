/* SPDX-License-Identifier: MIT */
/*
 * Original H.264/AVC encoder core for librinmedia.
 *
 * Constrained subset (see rinmedia_h264_encode.h): Baseline profile
 * with CAVLC entropy coding or Main profile with CABAC entropy
 * coding (config-selected), 8-bit 4:2:0, Intra_16x16 and Intra_4x4
 * macroblocks, IDR and P pictures, fixed-QP or frame-level rate
 * control (see the rate-control section below), and optional
 * macroblock-level adaptive quantization around the picture QP
 * (see the AQ section below). Written from the structure of ITU-T
 * H.264: SPS/PPS/slice syntax, the 4x4 integer transform and its
 * inverse, Hadamard DC transforms, intra prediction, CAVLC (Tables
 * 9-5, 9-7, 9-8, 9-10) and CABAC (clause 9.3; the context
 * initialisation and arithmetic tables are the standard's normative
 * values, shared with the decoder in rinmedia_h264_cabac.h).
 * No code from x264, OpenH264, FFmpeg, or any other encoder is used.
 */

#include "rinmedia_h264_encode.h"
#include "rinmedia_h264_cabac.h"

#include <math.h>
#include <string.h>

/* Quantization scaling factors (ITU-T H.264 8.5.11): category A is
 * (even, even) positions, B is (odd, odd), C is the rest. */
static const uint16_t h264_mf[6][3] = {
    {13107u, 5243u, 8066u}, {11916u, 4660u, 7490u},
    {10082u, 4194u, 6554u}, {9362u, 3647u, 5825u},
    {8192u, 3355u, 5243u},  {7282u, 2893u, 4559u},
};
static const uint16_t h264_v[6][3] = {
    {10u, 16u, 13u}, {11u, 18u, 14u}, {13u, 20u, 16u},
    {14u, 23u, 18u}, {16u, 25u, 20u}, {18u, 29u, 23u},
};
/* Luma QP -> chroma QP mapping (ITU-T H.264 Table 8-15). */
static const uint8_t h264_chroma_qp[52] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
    20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 29, 30, 31, 32, 32, 33, 34,
    34, 35, 35, 36, 36, 37, 37, 37, 38, 38, 39, 39, 39, 39, 39,
};

static int h264_cat(int x, int y)
{
    if ((x & 1) == 0 && (y & 1) == 0) return 0;
    if ((x & 1) != 0 && (y & 1) != 0) return 1;
    return 2;
}

static int32_t h264_asr(int32_t v, int shift)
{
    if (v >= 0) return v >> shift;
    return (int32_t)(-((-(int64_t)v + ((1 << shift) - 1)) >> shift));
}

static int h264_clip_u8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

/* Bit writer with on-the-fly emulation prevention. The writer can run
 * in counting mode (out == NULL) so a frame is encoded twice: once to
 * size it (failure leaves the caller's buffer untouched) and once to
 * store it. */
typedef struct H264Writer {
    uint8_t* out;
    size_t capacity;
    size_t bytes;      /* NAL payload bytes produced (with EP) */
    uint32_t bitbuf;
    int bitcount;      /* bits pending in bitbuf */
    int zero_run;      /* consecutive zero RBSP bytes */
    int overflow;
} H264Writer;

static void hw_put_byte(H264Writer* w, uint8_t byte)
{
    if (w->zero_run >= 2 && byte <= 3u) {
        if (w->out != NULL) {
            if (w->bytes < w->capacity) w->out[w->bytes] = 3u;
            else w->overflow = 1;
        }
        w->bytes++;
        w->zero_run = 0;
    }
    if (w->out != NULL) {
        if (w->bytes < w->capacity) w->out[w->bytes] = byte;
        else w->overflow = 1;
    }
    w->bytes++;
    w->zero_run = (byte == 0u) ? w->zero_run + 1 : 0;
}

static void hw_bits(H264Writer* w, uint32_t value, int count)
{
    int i;
    for (i = count - 1; i >= 0; --i) {
        w->bitbuf = (w->bitbuf << 1) | ((value >> i) & 1u);
        w->bitcount++;
        if (w->bitcount == 8) {
            hw_put_byte(w, (uint8_t)(w->bitbuf & 0xffu));
            w->bitbuf = 0;
            w->bitcount = 0;
        }
    }
}

static void hw_u(H264Writer* w, uint32_t value, int count)
{
    hw_bits(w, value, count);
}

static void hw_ue(H264Writer* w, uint32_t value)
{
    uint32_t code = value + 1u;
    int leading = 0;
    uint32_t t = code;
    while (t > 1u) { t >>= 1; leading++; }
    hw_bits(w, 0u, leading);
    hw_bits(w, code, leading + 1);
}

static void hw_se(H264Writer* w, int32_t value)
{
    uint32_t code_num = (value <= 0) ? (uint32_t)(-(int64_t)value * 2)
                                     : (uint32_t)(value * 2 - 1);
    hw_ue(w, code_num);
}

/* Start-code prefix + NAL header (not part of the RBSP). */
static void hw_nal_begin(H264Writer* w, int nal_ref_idc, int nal_type)
{
    int i;
    for (i = 0; i < 3; ++i) {
        if (w->out != NULL) {
            if (w->bytes < w->capacity) w->out[w->bytes] = 0u;
            else w->overflow = 1;
        }
        w->bytes++;
    }
    if (w->out != NULL) {
        if (w->bytes < w->capacity) w->out[w->bytes] = 1u;
        else w->overflow = 1;
    }
    w->bytes++;
    w->bitbuf = 0;
    w->bitcount = 0;
    w->zero_run = 0;
    hw_u(w, 0u, 1); /* forbidden_zero_bit */
    hw_u(w, (uint32_t)nal_ref_idc, 2);
    hw_u(w, (uint32_t)nal_type, 5);
}

static void hw_rbsp_trailing(H264Writer* w)
{
    hw_bits(w, 1u, 1);
    while (w->bitcount != 0) hw_bits(w, 0u, 1);
}

/* CAVLC VLC tables: ITU-T H.264 Tables 9-5, 9-7, 9-8 and 9-10.
 * These are the standard's normative code values (functional constants),
 * transcribed from the published tables. Packed as (code << 5) | len. */
static const uint16_t cavlc_coeff_token[5][17][4] = {
  { /* CT0 */
    {0x0021u, 0x0000u, 0x0000u, 0x0000u},
    {0x00a6u, 0x0022u, 0x0000u, 0x0000u},
    {0x00e8u, 0x0086u, 0x0023u, 0x0000u},
    {0x00e9u, 0x00c8u, 0x00a7u, 0x0065u},
    {0x00eau, 0x00c9u, 0x00a8u, 0x0066u},
    {0x00ebu, 0x00cau, 0x00a9u, 0x0087u},
    {0x01edu, 0x00cbu, 0x00aau, 0x0088u},
    {0x016du, 0x01cdu, 0x00abu, 0x0089u},
    {0x010du, 0x014du, 0x01adu, 0x008au},
    {0x01eeu, 0x01ceu, 0x012du, 0x008bu},
    {0x016eu, 0x014eu, 0x01aeu, 0x018du},
    {0x01efu, 0x01cfu, 0x012eu, 0x018eu},
    {0x016fu, 0x014fu, 0x01afu, 0x010eu},
    {0x01f0u, 0x002fu, 0x012fu, 0x018fu},
    {0x0170u, 0x01d0u, 0x01b0u, 0x010fu},
    {0x00f0u, 0x0150u, 0x0130u, 0x0190u},
    {0x0090u, 0x00d0u, 0x00b0u, 0x0110u},
  },
  { /* CT1 */
    {0x0062u, 0x0000u, 0x0000u, 0x0000u},
    {0x0166u, 0x0042u, 0x0000u, 0x0000u},
    {0x00e6u, 0x00e5u, 0x0063u, 0x0000u},
    {0x00e7u, 0x0146u, 0x0126u, 0x00a4u},
    {0x00e8u, 0x00c6u, 0x00a6u, 0x0084u},
    {0x0088u, 0x00c7u, 0x00a7u, 0x00c5u},
    {0x00e9u, 0x00c8u, 0x00a8u, 0x0106u},
    {0x01ebu, 0x00c9u, 0x00a9u, 0x0086u},
    {0x016bu, 0x01cbu, 0x01abu, 0x0087u},
    {0x01ecu, 0x014bu, 0x012bu, 0x0089u},
    {0x016cu, 0x01ccu, 0x01acu, 0x018bu},
    {0x010cu, 0x014cu, 0x012cu, 0x010bu},
    {0x01edu, 0x01cdu, 0x01adu, 0x018cu},
    {0x016du, 0x014du, 0x012du, 0x018du},
    {0x00edu, 0x016eu, 0x00cdu, 0x010du},
    {0x012eu, 0x010eu, 0x014eu, 0x002du},
    {0x00eeu, 0x00ceu, 0x00aeu, 0x008eu},
  },
  { /* CT2 */
    {0x01e4u, 0x0000u, 0x0000u, 0x0000u},
    {0x01e6u, 0x01c4u, 0x0000u, 0x0000u},
    {0x0166u, 0x01e5u, 0x01a4u, 0x0000u},
    {0x0106u, 0x0185u, 0x01c5u, 0x0184u},
    {0x01e7u, 0x0145u, 0x0165u, 0x0164u},
    {0x0167u, 0x0105u, 0x0125u, 0x0144u},
    {0x0127u, 0x01c6u, 0x01a6u, 0x0124u},
    {0x0107u, 0x0146u, 0x0126u, 0x0104u},
    {0x01e8u, 0x01c7u, 0x01a7u, 0x01a5u},
    {0x0168u, 0x01c8u, 0x0147u, 0x0186u},
    {0x01e9u, 0x0148u, 0x01a8u, 0x0187u},
    {0x0169u, 0x01c9u, 0x0128u, 0x0188u},
    {0x0109u, 0x0149u, 0x01a9u, 0x0108u},
    {0x01aau, 0x00e9u, 0x0129u, 0x0189u},
    {0x012au, 0x018au, 0x016au, 0x014au},
    {0x00aau, 0x010au, 0x00eau, 0x00cau},
    {0x002au, 0x008au, 0x006au, 0x004au},
  },
  { /* CT3 */
    {0x0066u, 0x0000u, 0x0000u, 0x0000u},
    {0x0006u, 0x0026u, 0x0000u, 0x0000u},
    {0x0086u, 0x00a6u, 0x00c6u, 0x0000u},
    {0x0106u, 0x0126u, 0x0146u, 0x0166u},
    {0x0186u, 0x01a6u, 0x01c6u, 0x01e6u},
    {0x0206u, 0x0226u, 0x0246u, 0x0266u},
    {0x0286u, 0x02a6u, 0x02c6u, 0x02e6u},
    {0x0306u, 0x0326u, 0x0346u, 0x0366u},
    {0x0386u, 0x03a6u, 0x03c6u, 0x03e6u},
    {0x0406u, 0x0426u, 0x0446u, 0x0466u},
    {0x0486u, 0x04a6u, 0x04c6u, 0x04e6u},
    {0x0506u, 0x0526u, 0x0546u, 0x0566u},
    {0x0586u, 0x05a6u, 0x05c6u, 0x05e6u},
    {0x0606u, 0x0626u, 0x0646u, 0x0666u},
    {0x0686u, 0x06a6u, 0x06c6u, 0x06e6u},
    {0x0706u, 0x0726u, 0x0746u, 0x0766u},
    {0x0786u, 0x07a6u, 0x07c6u, 0x07e6u},
  },
  { /* CT4 */
    {0x0022u, 0x0000u, 0x0000u, 0x0000u},
    {0x00e6u, 0x0021u, 0x0000u, 0x0000u},
    {0x0086u, 0x00c6u, 0x0023u, 0x0000u},
    {0x0066u, 0x0067u, 0x0047u, 0x00a6u},
    {0x0046u, 0x0068u, 0x0048u, 0x0007u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
    {0x0000u, 0x0000u, 0x0000u, 0x0000u},
  },
};
static const uint16_t cavlc_total_zeros[16][16] = {
  {0},
  {0x0021u, 0x0063u, 0x0043u, 0x0064u, 0x0044u, 0x0065u, 0x0045u, 0x0066u, 0x0046u, 0x0067u, 0x0047u, 0x0068u, 0x0048u, 0x0069u, 0x0049u, 0x0029u},
  {0x00e3u, 0x00c3u, 0x00a3u, 0x0083u, 0x0063u, 0x00a4u, 0x0084u, 0x0064u, 0x0044u, 0x0065u, 0x0045u, 0x0066u, 0x0046u, 0x0026u, 0x0006u, 0x0000u},
  {0x00a4u, 0x00e3u, 0x00c3u, 0x00a3u, 0x0084u, 0x0064u, 0x0083u, 0x0063u, 0x0044u, 0x0065u, 0x0045u, 0x0026u, 0x0025u, 0x0006u, 0x0000u, 0x0000u},
  {0x0065u, 0x00e3u, 0x00a4u, 0x0084u, 0x00c3u, 0x00a3u, 0x0083u, 0x0064u, 0x0063u, 0x0044u, 0x0045u, 0x0025u, 0x0005u, 0x0000u, 0x0000u, 0x0000u},
  {0x00a4u, 0x0084u, 0x0064u, 0x00e3u, 0x00c3u, 0x00a3u, 0x0083u, 0x0063u, 0x0044u, 0x0025u, 0x0024u, 0x0005u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0026u, 0x0025u, 0x00e3u, 0x00c3u, 0x00a3u, 0x0083u, 0x0063u, 0x0043u, 0x0024u, 0x0023u, 0x0006u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0026u, 0x0025u, 0x00a3u, 0x0083u, 0x0063u, 0x0062u, 0x0043u, 0x0024u, 0x0023u, 0x0006u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0026u, 0x0024u, 0x0025u, 0x0063u, 0x0062u, 0x0042u, 0x0043u, 0x0023u, 0x0006u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0026u, 0x0006u, 0x0024u, 0x0062u, 0x0042u, 0x0023u, 0x0022u, 0x0025u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0025u, 0x0005u, 0x0023u, 0x0062u, 0x0042u, 0x0022u, 0x0024u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0004u, 0x0024u, 0x0023u, 0x0043u, 0x0021u, 0x0063u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0004u, 0x0024u, 0x0022u, 0x0021u, 0x0023u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0003u, 0x0023u, 0x0021u, 0x0022u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0002u, 0x0022u, 0x0021u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0001u, 0x0021u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
};
static const uint16_t cavlc_total_zeros_cdc[4][4] = {
  {0},
  {0x0021u, 0x0022u, 0x0023u, 0x0003u},
  {0x0021u, 0x0022u, 0x0002u, 0x0000u},
  {0x0021u, 0x0001u, 0x0000u, 0x0000u},
};
static const uint16_t cavlc_run_before[8][15] = {
  {0},
  {0x0021u, 0x0001u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0021u, 0x0022u, 0x0002u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0062u, 0x0042u, 0x0022u, 0x0002u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0062u, 0x0042u, 0x0022u, 0x0023u, 0x0003u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0062u, 0x0042u, 0x0063u, 0x0043u, 0x0023u, 0x0003u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x0062u, 0x0003u, 0x0023u, 0x0063u, 0x0043u, 0x00a3u, 0x0083u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u, 0x0000u},
  {0x00e3u, 0x00c3u, 0x00a3u, 0x0083u, 0x0063u, 0x0043u, 0x0023u, 0x0024u, 0x0025u, 0x0026u, 0x0027u, 0x0028u, 0x0029u, 0x002au, 0x002bu},
};


/* Transform / quantization */
static void h264_fwd_transform(int32_t b[16])
{
    int32_t t[16];
    int x, y;
    for (y = 0; y < 4; ++y) {
        const int32_t* r = &b[y * 4];
        int32_t* o = &t[y * 4];
        o[0] = r[0] + r[1] + r[2] + r[3];
        o[1] = 2 * r[0] + r[1] - r[2] - 2 * r[3];
        o[2] = r[0] - r[1] - r[2] + r[3];
        o[3] = r[0] - 2 * r[1] + 2 * r[2] - r[3];
    }
    for (x = 0; x < 4; ++x) {
        int32_t c0 = t[x], c1 = t[4 + x], c2 = t[8 + x], c3 = t[12 + x];
        b[x] = c0 + c1 + c2 + c3;
        b[4 + x] = 2 * c0 + c1 - c2 - 2 * c3;
        b[8 + x] = c0 - c1 - c2 + c3;
        b[12 + x] = c0 - 2 * c1 + 2 * c2 - c3;
    }
}

static void h264_inv_transform(int32_t b[16])
{
    int32_t t[16];
    int x, y;
    /* The standard's inverse transform (8.5.12) applies the 1-D
     * transform to the rows first and to the columns second, with
     * the final (x + 32) >> 6 scaling in the second pass. The
     * order matters for bit-exactness: the (z >> 1) terms inside
     * the butterfly round intermediate values, so a columns-first
     * order (as this function used to run) leaves the encoder's
     * reconstruction one off from every standard decoder on blocks
     * whose dequantised coefficients are odd -- routinely the case
     * for QP <= 5, where the dequant scale carries no factor of 2.
     * This now mirrors the decoder's h264_inv_transform in
     * rinmedia_h264_decode.c exactly. The 4x4 Hadamard DC paths
     * (h264_hadamard4 and the inline 2x2 chroma DC) are separate
     * functions and are unaffected: their butterflies have no
     * rounding shifts, so pass order cannot change their results. */
    for (y = 0; y < 4; ++y) {
        int32_t* r = &b[y * 4];
        int32_t z0 = r[0], z1 = r[1], z2 = r[2], z3 = r[3];
        int32_t e0 = z0 + z2, e1 = z0 - z2;
        int32_t e2 = h264_asr(z1, 1) - z3, e3 = z1 + h264_asr(z3, 1);
        t[y * 4 + 0] = e0 + e3;
        t[y * 4 + 1] = e1 + e2;
        t[y * 4 + 2] = e1 - e2;
        t[y * 4 + 3] = e0 - e3;
    }
    for (x = 0; x < 4; ++x) {
        int32_t z0 = t[x], z1 = t[4 + x], z2 = t[8 + x], z3 = t[12 + x];
        int32_t e0 = z0 + z2, e1 = z0 - z2;
        int32_t e2 = h264_asr(z1, 1) - z3, e3 = z1 + h264_asr(z3, 1);
        b[x] = h264_asr(e0 + e3 + 32, 6);
        b[4 + x] = h264_asr(e1 + e2 + 32, 6);
        b[8 + x] = h264_asr(e1 - e2 + 32, 6);
        b[12 + x] = h264_asr(e0 - e3 + 32, 6);
    }
}

static int32_t h264_quant(int32_t w, int qp, int cat, int force_cat_a)
{
    int32_t mf = h264_mf[qp % 6][force_cat_a ? 0 : cat];
    int32_t qbits = 15 + qp / 6;
    int32_t f = (int32_t)((1 << qbits) / 3);
    int64_t a = w >= 0 ? w : -(int64_t)w;
    int32_t level = (int32_t)((a * mf + f) >> qbits);
    return w >= 0 ? level : -level;
}

static int32_t h264_dequant(int32_t level, int qp, int cat, int force_cat_a)
{
    int32_t v = h264_v[qp % 6][force_cat_a ? 0 : cat];
    /* Multiply instead of shifting: the level may be negative. */
    return (int32_t)((int64_t)level * v * (1 << (qp / 6)));
}

/* 4x4 Hadamard used for the Intra_16x16 DC block. The forward output
 * is scaled by 1/4 before quantization; the decoder-side inverse adds
 * the matching (x + 2) >> 2 after the inverse Hadamard. */
static void h264_hadamard4(int32_t b[16])
{
    int32_t t[16];
    int x, y;
    for (y = 0; y < 4; ++y) {
        int32_t* r = &b[y * 4];
        int32_t a0 = r[0] + r[3], a1 = r[1] + r[2];
        int32_t a2 = r[1] - r[2], a3 = r[0] - r[3];
        t[y * 4 + 0] = a0 + a1;
        t[y * 4 + 1] = a3 + a2;
        t[y * 4 + 2] = a0 - a1;
        t[y * 4 + 3] = a3 - a2;
    }
    for (x = 0; x < 4; ++x) {
        int32_t c0 = t[x], c1 = t[4 + x], c2 = t[8 + x], c3 = t[12 + x];
        int32_t a0 = c0 + c3, a1 = c1 + c2;
        int32_t a2 = c1 - c2, a3 = c0 - c3;
        b[x] = a0 + a1;
        b[4 + x] = a3 + a2;
        b[8 + x] = a0 - a1;
        b[12 + x] = a3 - a2;
    }
}

static int32_t h264_round_div4(int32_t v)
{
    return v >= 0 ? (v + 2) >> 2 : -((-(int64_t)v + 2) >> 2);
}
static int32_t h264_round_div2(int32_t v)
{
    return v >= 0 ? (v + 1) >> 1 : -((-(int64_t)v + 1) >> 1);
}

/* CAVLC block writer. levels[] are in scan order (index 0 = lowest
 * frequency). max_coeffs is 16 for 4x4 blocks, 4 for chroma DC.
 * table_class: 0..3 by nC, 4 for chroma DC. */
/* Write a level escape: prefix p >= 15 unary, then the offset from
 * the range base in p-3 bits. Range bases follow the standard's
 * levelCode reconstruction: the first range starts at `base` and each
 * subsequent prefix covers twice as many codes as the previous. */
static void h264_cavlc_level_escape(H264Writer* w, uint32_t code,
                                    uint32_t base)
{
    int p = 15;
    while (code >= base + (1u << (p - 3))) {
        base += (1u << (p - 3));
        p++;
    }
    hw_bits(w, 0u, p);
    hw_bits(w, 1u, 1);
    hw_bits(w, code - base, p - 3);
}

/* Write one non-trailing level. `first` marks the first level coded
 * in the block (highest frequency first): when the block has fewer
 * than 3 trailing ones, the standard codes that level with its
 * magnitude reduced by 1 (the decoder adds it back), which the
 * caller requests via `adjust_first`. The suffix-length state in
 * *suffix is updated with the true (unadjusted) level magnitude. */
static void h264_cavlc_level(H264Writer* w, int level, int* suffix,
                             int adjust_first)
{
    int coded = level;
    uint32_t code;
    int s = *suffix;
    int alevel = level >= 0 ? level : -level;
    if (adjust_first) coded = level > 0 ? level - 1 : level + 1;
    code = (coded > 0) ? (uint32_t)(2 * coded - 2)
                       : (uint32_t)(-2 * coded - 1);
    if (s == 0) {
        if (code < 14u) {
            hw_bits(w, 0u, (int)code);
            hw_bits(w, 1u, 1);
        } else if (code < 30u) {
            hw_bits(w, 0u, 14);
            hw_bits(w, 1u, 1);
            hw_bits(w, code - 14u, 4);
        } else {
            h264_cavlc_level_escape(w, code, 30u);
        }
    } else {
        if ((code >> s) < 15u) {
            hw_bits(w, 0u, (int)(code >> s));
            hw_bits(w, 1u, 1);
            hw_bits(w, code & ((1u << s) - 1u), s);
        } else {
            h264_cavlc_level_escape(w, code, 15u << s);
        }
    }
    if (s == 0) s = 1;
    if (s < 6 && alevel > (3 << (s - 1))) s++;
    *suffix = s;
}

/* scan_start is 1 for AC-only blocks (the DC coefficient travels in
 * the separate DC block; the standard treats these as 15-coefficient
 * blocks) and 0 for full blocks and the 2x2 chroma DC block. */
static void h264_cavlc_block(H264Writer* w, const int32_t* levels,
                             int scan_start, int max_coeffs,
                             int table_class, int is_chroma_dc)
{
    int total = 0, trailing = 0, i;
    int positions[16];
    int suffix, zeros_left, last_index;
    uint16_t packed;
    for (i = scan_start; i < scan_start + max_coeffs; ++i) {
        if (levels[i] != 0) positions[total++] = i;
    }
    if (total == 0) {
        packed = cavlc_coeff_token[table_class][0][0];
        hw_bits(w, (uint32_t)(packed >> 5), packed & 31u);
        return;
    }
    for (i = total - 1; i >= 0 && trailing < 3; --i) {
        int32_t v = levels[positions[i]];
        if (v == 1 || v == -1) trailing++;
        else break;
    }
    packed = cavlc_coeff_token[table_class][total][trailing];
    hw_bits(w, (uint32_t)(packed >> 5), packed & 31u);
    /* Trailing-one signs, highest frequency first. */
    for (i = total - 1; i >= total - trailing; --i) {
        hw_bits(w, levels[positions[i]] < 0 ? 1u : 0u, 1);
    }
    /* Remaining levels, highest frequency first. The first of them
     * is magnitude-adjusted when trailing < 3 (see h264_cavlc_level). */
    suffix = (total > 10 && trailing < 3) ? 1 : 0;
    for (i = total - trailing - 1; i >= 0; --i) {
        int first = (i == total - trailing - 1);
        h264_cavlc_level(w, levels[positions[i]], &suffix,
                         first && trailing < 3);
    }
    last_index = positions[total - 1];
    if (total < max_coeffs) {
        int total_zeros = last_index - scan_start - total + 1;
        if (is_chroma_dc) {
            packed = cavlc_total_zeros_cdc[total][total_zeros];
        } else {
            packed = cavlc_total_zeros[total][total_zeros];
        }
        hw_bits(w, (uint32_t)(packed >> 5), packed & 31u);
        zeros_left = total_zeros;
        for (i = total - 1; i >= 1 && zeros_left > 0; --i) {
            int run = positions[i] - positions[i - 1] - 1;
            int zl = zeros_left > 7 ? 7 : zeros_left;
            packed = cavlc_run_before[zl][run];
            hw_bits(w, (uint32_t)(packed >> 5), packed & 31u);
            zeros_left -= run;
        }
    }
}

/* Intra prediction */
static const int8_t h264_zigzag[16] = {0, 1, 4, 8, 5, 2, 3, 6,
                                       9, 12, 13, 10, 7, 11, 14, 15};

enum { PRED16_VERTICAL = 0, PRED16_HORIZONTAL = 1, PRED16_DC = 2,
       PRED16_PLANE = 3 };
enum { PREDC_DC = 0, PREDC_HORIZONTAL = 1, PREDC_VERTICAL = 2,
       PREDC_PLANE = 3 };

static void h264_pred16(const uint8_t* recon, int stride, int x0, int y0,
                        int mode, uint8_t* pred)
{
    int top_ok = y0 > 0, left_ok = x0 > 0;
    int x, y;
    if (mode == PRED16_VERTICAL && top_ok) {
        for (y = 0; y < 16; ++y)
            memcpy(&pred[y * 16], &recon[(y0 - 1) * stride + x0], 16);
    } else if (mode == PRED16_HORIZONTAL && left_ok) {
        for (y = 0; y < 16; ++y) {
            uint8_t v = recon[(y0 + y) * stride + x0 - 1];
            for (x = 0; x < 16; ++x) pred[y * 16 + x] = v;
        }
    } else if (mode == PRED16_PLANE && top_ok && left_ok) {
        int32_t hsum = 0, vsum = 0, a, b, c;
        for (x = 0; x < 8; ++x)
            hsum += (x + 1) * (recon[(y0 - 1) * stride + x0 + 8 + x] -
                               recon[(y0 - 1) * stride + x0 + 6 - x]);
        for (y = 0; y < 8; ++y)
            vsum += (y + 1) * (recon[(y0 + 8 + y) * stride + x0 - 1] -
                               recon[(y0 + 6 - y) * stride + x0 - 1]);
        a = 16 * (recon[(y0 - 1) * stride + x0 + 15] +
                  recon[(y0 + 15) * stride + x0 - 1]);
        b = h264_asr(5 * hsum + 32, 6);
        c = h264_asr(5 * vsum + 32, 6);
        for (y = 0; y < 16; ++y)
            for (x = 0; x < 16; ++x)
                pred[y * 16 + x] = (uint8_t)h264_clip_u8(
                    h264_asr(a + b * (x - 7) + c * (y - 7) + 16, 5));
    } else { /* DC (also the fallback when a directional mode is
              * unavailable) */
        int32_t sum = 0, count = 0, v;
        if (top_ok) {
            for (x = 0; x < 16; ++x) sum += recon[(y0 - 1) * stride + x0 + x];
            count += 16;
        }
        if (left_ok) {
            for (y = 0; y < 16; ++y) sum += recon[(y0 + y) * stride + x0 - 1];
            count += 16;
        }
        v = (count == 0) ? 128 : (sum + count / 2) / count;
        for (y = 0; y < 16; ++y)
            for (x = 0; x < 16; ++x) pred[y * 16 + x] = (uint8_t)v;
    }
}

static void h264_pred8_chroma(const uint8_t* recon, int stride, int x0,
                              int y0, int mode, uint8_t* pred)
{
    int top_ok = y0 > 0, left_ok = x0 > 0;
    int x, y;
    if (mode == PREDC_VERTICAL && top_ok) {
        for (y = 0; y < 8; ++y)
            memcpy(&pred[y * 8], &recon[(y0 - 1) * stride + x0], 8);
    } else if (mode == PREDC_HORIZONTAL && left_ok) {
        for (y = 0; y < 8; ++y) {
            uint8_t v = recon[(y0 + y) * stride + x0 - 1];
            for (x = 0; x < 8; ++x) pred[y * 8 + x] = v;
        }
    } else if (mode == PREDC_PLANE && top_ok && left_ok) {
        int32_t hsum = 0, vsum = 0, a, b, c;
        for (x = 0; x < 4; ++x)
            hsum += (x + 1) * (recon[(y0 - 1) * stride + x0 + 4 + x] -
                               recon[(y0 - 1) * stride + x0 + 2 - x]);
        for (y = 0; y < 4; ++y)
            vsum += (y + 1) * (recon[(y0 + 4 + y) * stride + x0 - 1] -
                               recon[(y0 + 2 - y) * stride + x0 - 1]);
        a = 16 * (recon[(y0 - 1) * stride + x0 + 7] +
                  recon[(y0 + 7) * stride + x0 - 1]);
        /* The 8x8 chroma plane slope uses (34*H + 32) >> 6 (the
         * standard's 8.3.4.4 process), NOT the (5*H + 32) >> 6 of
         * the 16x16 luma plane in h264_pred16 above: the two plane
         * processes scale their sums differently. This matches the
         * decoder's arithmetic in rinmedia_h264_decode.c exactly. */
        b = h264_asr(34 * hsum + 32, 6);
        c = h264_asr(34 * vsum + 32, 6);
        for (y = 0; y < 8; ++y)
            for (x = 0; x < 8; ++x)
                pred[y * 8 + x] = (uint8_t)h264_clip_u8(
                    h264_asr(a + b * (x - 3) + c * (y - 3) + 16, 5));
    } else { /* chroma DC: one mean per 4x4 quadrant (ITU-T H.264
              * 8.3.4.4: the top-right quadrant prefers the top samples,
              * the bottom-left quadrant prefers the left samples, the
              * diagonal quadrant averages both) */
        int qx, qy;
        for (qy = 0; qy < 2; ++qy) {
            for (qx = 0; qx < 2; ++qx) {
                int32_t sum_top = 0, sum_left = 0, v;
                if (top_ok) {
                    for (x = 0; x < 4; ++x)
                        sum_top += recon[(y0 - 1) * stride + x0 + qx * 4 + x];
                }
                if (left_ok) {
                    for (y = 0; y < 4; ++y)
                        sum_left += recon[(y0 + qy * 4 + y) * stride + x0 - 1];
                }
                if (qx == 1 && qy == 0) {
                    if (top_ok) v = (sum_top + 2) >> 2;
                    else if (left_ok) v = (sum_left + 2) >> 2;
                    else v = 128;
                } else if (qx == 0 && qy == 1) {
                    if (left_ok) v = (sum_left + 2) >> 2;
                    else if (top_ok) v = (sum_top + 2) >> 2;
                    else v = 128;
                } else {
                    if (top_ok && left_ok) v = (sum_top + sum_left + 4) >> 3;
                    else if (top_ok) v = (sum_top + 2) >> 2;
                    else if (left_ok) v = (sum_left + 2) >> 2;
                    else v = 128;
                }
                for (y = 0; y < 4; ++y)
                    for (x = 0; x < 4; ++x)
                        pred[(qy * 4 + y) * 8 + qx * 4 + x] = (uint8_t)v;
            }
        }
    }
}

static int h264_nc(const uint8_t* nz, int grid_w, int gx, int gy)
{
    int has_a = gx > 0, has_b = gy > 0;
    if (has_a && has_b)
        return (nz[gy * grid_w + gx - 1] + nz[(gy - 1) * grid_w + gx] + 1) >> 1;
    if (has_a) return nz[gy * grid_w + gx - 1];
    if (has_b) return nz[(gy - 1) * grid_w + gx];
    return 0;
}

static int h264_nc_class(int nc)
{
    if (nc < 2) return 0;
    if (nc < 4) return 1;
    if (nc < 8) return 2;
    return 3;
}

/* Macroblock encoding */
typedef struct H264Frame {
    const uint8_t* y;
    size_t stride_y;
    const uint8_t* u;
    size_t stride_u;
    const uint8_t* v;
    size_t stride_v;
} H264Frame;

/* 4x4 block index (the specification's i4x4 + 4*i8x8 order, also the
 * order the CAVLC writer walks) from block coordinates inside a
 * macroblock, and back. */
static int h264_blk_idx(int bx, int by)
{
    return (bx & 1) | ((by & 1) << 1) | ((bx >> 1) << 2) | ((by >> 1) << 3);
}
static int h264_blk_bx(int idx) { return ((idx >> 2 & 1) << 1) | (idx & 1); }
static int h264_blk_by(int idx) { return ((idx >> 3) << 1) | ((idx >> 1) & 1); }

/* Quantize one 4x4 residual block. dc_out receives the (unquantized)
 * core-transform DC; ac_levels_scan receives quantized levels in
 * zigzag scan order (index 0 unused, always zero). dq_out receives the
 * dequantized AC coefficients in raster (transform-domain) order with
 * the DC entry zero; the caller folds in the reconstructed DC and
 * applies the inverse transform once. */
static void h264_quant_block(const int32_t* residual, int qp,
                             int32_t* dc_out, int32_t* ac_levels_scan,
                             int32_t* dq_out)
{
    int32_t w[16];
    int i;
    memcpy(w, residual, sizeof(w));
    h264_fwd_transform(w);
    *dc_out = w[0];
    for (i = 0; i < 16; ++i) { ac_levels_scan[i] = 0; dq_out[i] = 0; }
    for (i = 1; i < 16; ++i) {
        int pos = h264_zigzag[i];
        int32_t level = h264_quant(w[pos], qp, h264_cat(pos & 3, pos >> 2), 0);
        ac_levels_scan[i] = level;
        dq_out[pos] = h264_dequant(level, qp, h264_cat(pos & 3, pos >> 2), 0);
    }
}

/* Quantize one full 4x4 residual block (DC included). levels_scan
 * receives the quantized levels in zigzag scan order; dq_raster
 * receives the dequantized coefficients in raster (transform-domain)
 * order, ready for the inverse transform. */
static void h264_quant_block_full(const int32_t* residual, int qp,
                                  int32_t* levels_scan, int32_t* dq_raster)
{
    int32_t w[16];
    int i;
    memcpy(w, residual, sizeof(w));
    h264_fwd_transform(w);
    for (i = 0; i < 16; ++i) {
        int pos = h264_zigzag[i];
        int cat = h264_cat(pos & 3, pos >> 2);
        int32_t level = h264_quant(w[pos], qp, cat, 0);
        levels_scan[i] = level;
        dq_raster[pos] = h264_dequant(level, qp, cat, 0);
    }
}

/* Intra_4x4 prediction (ITU-T H.264 8.3.1.2). Neighbour samples come
 * from the reconstruction plane; the top-right samples are used only
 * when the block that carries them is coded before this block in
 * decoding order (an earlier macroblock, or an earlier block of this
 * macroblock), otherwise they are replaced by the last top sample,
 * exactly as the decoder derives them. */
static int h264_pred4_mode_avail(int mode, int top_avail, int left_avail)
{
    switch (mode) {
    case 0: case 3: case 7: return top_avail;
    case 1: case 8: return left_avail;
    case 2: return 1;
    default: return top_avail && left_avail; /* 4, 5, 6 */
    }
}

static void h264_pred4(const RinMediaH264EncoderV1* enc, int X, int Y,
                       int mode, uint8_t* pred)
{
    const uint8_t* recon = enc->recon_y;
    const int stride = (int)enc->width;
    const int top_avail = Y > 0;
    const int left_avail = X > 0;
    int T[9], L[4], PT[9], PL[5], XC = 128;
    int i, x, y;
    for (i = 0; i < 9; ++i) T[i] = 128;
    for (i = 0; i < 4; ++i) L[i] = 128;
    if (top_avail) {
        int bx = (X >> 2) & 3, by = (Y >> 2) & 3;
        int tr_avail = 0;
        for (i = 0; i < 4; ++i) T[i] = recon[(Y - 1) * stride + X + i];
        if (X + 4 < (int)enc->width) {
            if (by == 0) tr_avail = 1;
            else if (bx < 3)
                tr_avail = h264_blk_idx(bx + 1, by - 1) <
                           h264_blk_idx(bx, by);
        }
        if (tr_avail) {
            for (i = 0; i < 4; ++i)
                T[4 + i] = recon[(Y - 1) * stride + X + 4 + i];
        } else {
            for (i = 0; i < 4; ++i) T[4 + i] = T[3];
        }
        T[8] = T[7];
    }
    if (left_avail)
        for (i = 0; i < 4; ++i) L[i] = recon[(Y + i) * stride + X - 1];
    if (top_avail && left_avail) XC = recon[(Y - 1) * stride + X - 1];
    PT[0] = XC;
    for (i = 0; i < 8; ++i) PT[i + 1] = T[i];
    PL[0] = XC;
    for (i = 0; i < 4; ++i) PL[i + 1] = L[i];
    for (y = 0; y < 4; ++y) {
        for (x = 0; x < 4; ++x) {
            int v = 128;
            switch (mode) {
            case 0: v = T[x]; break;
            case 1: v = L[y]; break;
            case 2: {
                if (top_avail && left_avail)
                    v = (T[0] + T[1] + T[2] + T[3] + L[0] + L[1] + L[2] +
                         L[3] + 4) >> 3;
                else if (top_avail)
                    v = (T[0] + T[1] + T[2] + T[3] + 2) >> 2;
                else if (left_avail)
                    v = (L[0] + L[1] + L[2] + L[3] + 2) >> 2;
                break; }
            case 3:
                v = (T[x + y] + 2 * T[x + y + 1] + T[x + y + 2] + 2) >> 2;
                break;
            case 4:
                if (x > y) {
                    int k = x - y;
                    v = (PT[k - 1] + 2 * PT[k] + PT[k + 1] + 2) >> 2;
                } else if (x < y) {
                    int k = y - x;
                    v = (PL[k - 1] + 2 * PL[k] + PL[k + 1] + 2) >> 2;
                } else {
                    v = (L[0] + 2 * XC + T[0] + 2) >> 2;
                }
                break;
            case 5: {
                /* Vertical-Right: a 1-D path along the left edge,
                 * the corner and the top edge (A = l2 l1 l0 lt t0
                 * t1 t2 t3); u = 2x - y picks two-sample averages on
                 * the top side and (1,2,1) filters centred on the
                 * path elsewhere. */
                int A[8];
                int u = 2 * x - y;
                A[0] = L[2]; A[1] = L[1]; A[2] = L[0]; A[3] = XC;
                A[4] = T[0]; A[5] = T[1]; A[6] = T[2]; A[7] = T[3];
                if (u >= 0 && (u & 1) == 0)
                    v = (A[3 + u / 2] + A[4 + u / 2] + 1) >> 1;
                else if (u > 0) {
                    int c = (u + 7) / 2;
                    v = (A[c - 1] + 2 * A[c] + A[c + 1] + 2) >> 2;
                } else {
                    int c = u + 4;
                    v = (A[c - 1] + 2 * A[c] + A[c + 1] + 2) >> 2;
                }
                break; }
            case 6: {
                /* Horizontal-Down: the transposed path
                 * (A = t2 t1 t0 lt l0 l1 l2 l3), u = 2y - x. */
                int A[8];
                int u = 2 * y - x;
                A[0] = T[2]; A[1] = T[1]; A[2] = T[0]; A[3] = XC;
                A[4] = L[0]; A[5] = L[1]; A[6] = L[2]; A[7] = L[3];
                if (u >= 0 && (u & 1) == 0)
                    v = (A[3 + u / 2] + A[4 + u / 2] + 1) >> 1;
                else if (u > 0) {
                    int c = (u + 7) / 2;
                    v = (A[c - 1] + 2 * A[c] + A[c + 1] + 2) >> 2;
                } else {
                    int c = u + 4;
                    v = (A[c - 1] + 2 * A[c] + A[c + 1] + 2) >> 2;
                }
                break; }
            case 7:
                if ((y & 1) == 0)
                    v = (T[x + y / 2] + T[x + y / 2 + 1] + 1) >> 1;
                else
                    v = (T[x + y / 2] + 2 * T[x + y / 2 + 1] +
                         T[x + y / 2 + 2] + 2) >> 2;
                break;
            default: { /* 8: Horizontal-Up */
                int z = x + 2 * y;
                if (z < 4) {
                    if ((x & 1) == 0)
                        v = (L[y + x / 2] + L[y + x / 2 + 1] + 1) >> 1;
                    else
                        v = (L[y + (x - 1) / 2] + 2 * L[y + (x + 1) / 2] +
                             L[y + (x + 3) / 2] + 2) >> 2;
                } else if (z == 4) {
                    v = (L[2] + L[3] + 1) >> 1;
                } else if (z == 5) {
                    v = (L[2] + 3 * L[3] + 2) >> 2;
                } else {
                    v = L[3];
                }
                break; }
            }
            pred[y * 4 + x] = (uint8_t)v;
        }
    }
}

/* Most probable Intra_4x4 mode for the block at 4x4-grid position
 * (gx, gy), derived exactly as ITU-T H.264 8.3.1.1 prescribes and
 * as the decoder in rinmedia_h264_decode.c implements it: a
 * neighbouring block coded Intra_4x4 contributes its own mode; a
 * neighbouring block that exists but is not Intra_4x4 -- an
 * Intra_16x16 block, an inter block or a skip block, all marked
 * 0xff in the mode grid -- contributes DC (2) to the minimum; only
 * a neighbour outside the picture leaves its side unset, which
 * also yields DC overall. This encoder's PPS declares
 * constrained_intra_pred_flag = 0, so an inter neighbour is NOT
 * treated as unavailable for this derivation (that treatment
 * applies only when the flag is set). An earlier version of this
 * function forced DC outright whenever a cross-macroblock
 * neighbour was inter-coded, which desynchronised the
 * prev/rem_intra4x4_pred_mode bits from every standard decoder at
 * mixed intra/inter macroblock boundaries whenever the other
 * neighbour contributed mode 0 or 1. */
static int h264_i4_mpm(const RinMediaH264EncoderV1* enc, int gx, int gy)
{
    const int gw = (int)(enc->mb_width * 4u);
    int ma = -1, mb = -1;
    if (gx > 0) {
        int m = enc->i4_modes[gy * gw + gx - 1];
        ma = m == 0xff ? 2 : m;
    }
    if (gy > 0) {
        int m = enc->i4_modes[(gy - 1) * gw + gx];
        mb = m == 0xff ? 2 : m;
    }
    if (ma < 0 || mb < 0) return 2;
    return ma < mb ? ma : mb;
}

/* CodedBlockPattern codeNum mapping (ITU-T H.264 Table 9-4): these
 * arrays map the ue(v) codeNum written in the bitstream to the
 * CodedBlockPattern value (luma bits | chroma << 4); the encoder
 * inverts them by search. */
static const uint8_t h264_golomb_to_intra_cbp[48] = {
    47, 31, 15, 0, 23, 27, 29, 30, 7, 11, 13, 14, 39, 43, 45, 46,
    16, 3, 5, 10, 12, 19, 21, 26, 28, 35, 37, 42, 44, 1, 2, 4,
    8, 17, 18, 20, 24, 6, 9, 22, 25, 32, 33, 34, 36, 40, 38, 41
};
static const uint8_t h264_golomb_to_inter_cbp[48] = {
    0, 16, 1, 2, 4, 8, 32, 3, 5, 10, 12, 15, 47, 7, 11, 13,
    14, 6, 9, 31, 35, 37, 42, 44, 33, 34, 36, 40, 39, 43, 45, 46,
    17, 18, 20, 24, 19, 21, 26, 28, 23, 27, 29, 30, 22, 25, 38, 41
};
static uint32_t h264_cbp_code(int cbp, int intra)
{
    const uint8_t* table = intra ? h264_golomb_to_intra_cbp
                                 : h264_golomb_to_inter_cbp;
    uint32_t i;
    for (i = 0; i < 48u; ++i)
        if (table[i] == (uint8_t)cbp) return i;
    return 0;
}

/* A macroblock coding plan: everything the bitstream writer needs,
 * produced by the prediction/quantization phase (which also writes
 * the reconstruction and the CAVLC neighbour contexts). Trial encodes
 * fill a plan and write it to a counting writer; the winning plan is
 * then regenerated into the real writer. */
typedef struct H264ChromaPlan {
    int mode;
    int cbp_chroma;
    int32_t dc_levels[2][4];
    int32_t ac_levels[2][4][16];
} H264ChromaPlan;

/* Slice-34 partition assignment for one inter macroblock: the
 * partition mode, the sub-partition types of mode 3, and one
 * leaf per coded partition (position and size in 4x4-block
 * units relative to the macroblock, reference index, chosen
 * vector and the predictor the plan derived for it). The legacy
 * single-vector plan ignores this; the partition plan fills it
 * and the partition writers consume it. */
typedef struct H264PartPlan {
    int mode;        /* 0 = 16x16, 1 = 16x8, 2 = 8x16, 3 = 8x8 */
    int sub_type[4]; /* mode 3, per 8x8 sub-block: 0 = 8x8,
                      * 1 = 8x4, 2 = 4x8, 3 = 4x4 */
    int nleaf;
    int leaf_bx[16], leaf_by[16], leaf_bw[16], leaf_bh[16];
    int leaf_sub[16]; /* mode 3: owning 8x8 sub-block index */
    int leaf_ref[16];
    int leaf_mvx[16], leaf_mvy[16];
    int leaf_mvpx[16], leaf_mvpy[16];
} H264PartPlan;

typedef struct H264MbPlan {
    int is_i4;    /* luma coded Intra_4x4 */
    int is_inter; /* luma coded P_L0_16x16 (P pictures) */
    int qp;       /* this macroblock's QP (the picture QP plus its
                   * AQ offset; the picture QP itself when AQ is
                   * off). The writers emit it as
                   * qp - (the slice's running QP) whenever the
                   * syntax carries an mb_qp_delta for the block. */
    int i16_mode; /* Intra_16x16 luma mode when !is_i4 && !is_inter */
    int i4_mode[16];
    int mvx, mvy; /* inter: chosen motion vector, quarter-pel */
    int32_t dc_levels_scan[16]; /* Intra_16x16 DC block */
    int32_t ac_levels[16][16];  /* Intra_16x16 AC blocks (scan order) */
    int32_t blk_levels[16][16]; /* full 4x4 blocks by block index
                                 * (Intra_4x4 and inter residual) */
    int cbp_luma; /* 0/15 for Intra_16x16; 8x8 bitmask otherwise */
    H264ChromaPlan chroma;
    H264PartPlan part; /* slice 34: partition assignment when the
                        * partition plan produced this plan */
} H264MbPlan;

/* Snapshot of everything one macroblock's coding writes outside its
 * own plan, so a trial encode can be rolled back exactly. */
typedef struct H264MbSnapshot {
    uint8_t luma[256];
    uint8_t chroma_u[64];
    uint8_t chroma_v[64];
    uint8_t nz_l[16];
    uint8_t nz_c[8];
    uint8_t modes[16];
    int16_t mv[2];
    uint8_t kind;
    /* Slice-34 partition grids for this macroblock's 16 blocks
     * (captured only when the partition state exists). */
    int16_t pmv[16][2];
    int8_t pref[16];
    int16_t pmvd[16][2];
    /* Slice-35 list-1 grids and direct marks (captured only
     * when the B state exists). */
    int16_t pmv1[16][2];
    int8_t pref1[16];
    int16_t pmvd1[16][2];
    uint8_t direct4[16];
} H264MbSnapshot;

static void h264_mb_snapshot_take(RinMediaH264EncoderV1* enc,
                                  H264MbSnapshot* snap, int mbx, int mby)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int gw = (int)(enc->mb_width * 4u);
    const int cw = (int)(enc->mb_width * 2u);
    int y, i;
    for (y = 0; y < 16; ++y)
        memcpy(&snap->luma[y * 16],
               &enc->recon_y[(y0 + y) * (int)enc->width + x0], 16);
    for (y = 0; y < 8; ++y) {
        memcpy(&snap->chroma_u[y * 8],
               &enc->recon_u[(y0 / 2 + y) * (int)(enc->width / 2) + x0 / 2],
               8);
        memcpy(&snap->chroma_v[y * 8],
               &enc->recon_v[(y0 / 2 + y) * (int)(enc->width / 2) + x0 / 2],
               8);
    }
    for (i = 0; i < 16; ++i) {
        int bx = i & 3, by = i >> 2;
        snap->nz_l[i] = enc->nz_luma[(mby * 4 + by) * gw + mbx * 4 + bx];
        snap->modes[i] = enc->i4_modes[(mby * 4 + by) * gw + mbx * 4 + bx];
    }
    for (i = 0; i < 8; ++i) {
        int comp = i >> 2, blk = i & 3;
        int gx = mbx * 2 + (blk & 1), gy = mby * 2 + (blk >> 1);
        snap->nz_c[i] = enc->nz_chroma[comp * cw * (int)(enc->mb_height * 2u) +
                                       gy * cw + gx];
    }
    memcpy(snap->mv, &enc->mb_mv[(mby * (int)enc->mb_width + mbx) * 2],
           sizeof(snap->mv));
    snap->kind = enc->mb_kind[mby * (int)enc->mb_width + mbx];
    if (enc->part_mv != NULL) {
        for (i = 0; i < 16; ++i) {
            int bx = i & 3, by = i >> 2;
            size_t gi = (size_t)(mby * 4 + by) * (size_t)gw +
                        (size_t)(mbx * 4 + bx);
            snap->pmv[i][0] = enc->part_mv[gi * 2u];
            snap->pmv[i][1] = enc->part_mv[gi * 2u + 1u];
            snap->pref[i] = enc->part_ref[gi];
            snap->pmvd[i][0] = enc->part_mvd[gi * 2u];
            snap->pmvd[i][1] = enc->part_mvd[gi * 2u + 1u];
            if (enc->b_part_mv1 != NULL) {
                snap->pmv1[i][0] = enc->b_part_mv1[gi * 2u];
                snap->pmv1[i][1] = enc->b_part_mv1[gi * 2u + 1u];
                snap->pref1[i] = enc->b_part_ref1[gi];
                snap->pmvd1[i][0] = enc->b_part_mvd1[gi * 2u];
                snap->pmvd1[i][1] = enc->b_part_mvd1[gi * 2u + 1u];
                snap->direct4[i] = enc->b_direct4[gi];
            }
        }
    }
}

static void h264_mb_snapshot_restore(RinMediaH264EncoderV1* enc,
                                     const H264MbSnapshot* snap, int mbx,
                                     int mby)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int gw = (int)(enc->mb_width * 4u);
    const int cw = (int)(enc->mb_width * 2u);
    int y, i;
    for (y = 0; y < 16; ++y)
        memcpy(&enc->recon_y[(y0 + y) * (int)enc->width + x0],
               &snap->luma[y * 16], 16);
    for (y = 0; y < 8; ++y) {
        memcpy(&enc->recon_u[(y0 / 2 + y) * (int)(enc->width / 2) + x0 / 2],
               &snap->chroma_u[y * 8], 8);
        memcpy(&enc->recon_v[(y0 / 2 + y) * (int)(enc->width / 2) + x0 / 2],
               &snap->chroma_v[y * 8], 8);
    }
    for (i = 0; i < 16; ++i) {
        int bx = i & 3, by = i >> 2;
        enc->nz_luma[(mby * 4 + by) * gw + mbx * 4 + bx] = snap->nz_l[i];
        enc->i4_modes[(mby * 4 + by) * gw + mbx * 4 + bx] = snap->modes[i];
    }
    for (i = 0; i < 8; ++i) {
        int comp = i >> 2, blk = i & 3;
        int gx = mbx * 2 + (blk & 1), gy = mby * 2 + (blk >> 1);
        enc->nz_chroma[comp * cw * (int)(enc->mb_height * 2u) + gy * cw +
                       gx] = snap->nz_c[i];
    }
    memcpy(&enc->mb_mv[(mby * (int)enc->mb_width + mbx) * 2], snap->mv,
           sizeof(snap->mv));
    enc->mb_kind[mby * (int)enc->mb_width + mbx] = snap->kind;
    if (enc->part_mv != NULL) {
        for (i = 0; i < 16; ++i) {
            int bx = i & 3, by = i >> 2;
            size_t gi = (size_t)(mby * 4 + by) * (size_t)gw +
                        (size_t)(mbx * 4 + bx);
            enc->part_mv[gi * 2u] = snap->pmv[i][0];
            enc->part_mv[gi * 2u + 1u] = snap->pmv[i][1];
            enc->part_ref[gi] = snap->pref[i];
            enc->part_mvd[gi * 2u] = snap->pmvd[i][0];
            enc->part_mvd[gi * 2u + 1u] = snap->pmvd[i][1];
            if (enc->b_part_mv1 != NULL) {
                enc->b_part_mv1[gi * 2u] = snap->pmv1[i][0];
                enc->b_part_mv1[gi * 2u + 1u] = snap->pmv1[i][1];
                enc->b_part_ref1[gi] = snap->pref1[i];
                enc->b_part_mvd1[gi * 2u] = snap->pmvd1[i][0];
                enc->b_part_mvd1[gi * 2u + 1u] = snap->pmvd1[i][1];
                enc->b_direct4[gi] = snap->direct4[i];
            }
        }
    }
}

/* Sum of squared errors between the reconstruction and the source
 * over one macroblock (luma + both chroma planes). */
static int64_t h264_mb_sse(RinMediaH264EncoderV1* enc,
                           const H264Frame* frame, int mbx, int mby)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    int64_t sse = 0;
    int x, y, comp;
    for (y = 0; y < 16; ++y)
        for (x = 0; x < 16; ++x) {
            int d = (int)frame->y[(y0 + y) * (int)frame->stride_y + x0 + x] -
                    enc->recon_y[(y0 + y) * (int)enc->width + x0 + x];
            sse += (int64_t)d * d;
        }
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* src = comp == 0 ? frame->u : frame->v;
        const uint8_t* rec = comp == 0 ? enc->recon_u : enc->recon_v;
        size_t stride = comp == 0 ? frame->stride_u : frame->stride_v;
        for (y = 0; y < 8; ++y)
            for (x = 0; x < 8; ++x) {
                int d = (int)src[(y0 / 2 + y) * (int)stride + x0 / 2 + x] -
                        rec[(y0 / 2 + y) * (int)(enc->width / 2) + x0 / 2 + x];
                sse += (int64_t)d * d;
            }
    }
    return sse;
}

/* SSE-mode-decision lambda, 0.85 * 2^((QP-12)/3), in Q10 fixed
 * point (2^(1/3) and 2^(2/3) as 1024-based fractions). */
static int64_t h264_lambda_q10(int qp)
{
    static const int32_t pow2_third[3] = {1024, 1290, 1625};
    int e = qp - 12;
    int q = e >= 0 ? e / 3 : -((-e + 2) / 3); /* floor(e/3) */
    int r = e - 3 * q;                       /* 0..2 */
    int64_t num = (int64_t)85 * pow2_third[r];
    if (q >= 0) return (num << q) / 100;
    return num / (100 << (-q));
}

static int64_t h264_rd_cost_bits(int64_t sse, int64_t bits, int qp)
{
    return sse + (h264_lambda_q10(qp) * bits) / 1024;
}

/* Bits a writer has produced so far, including the partial byte
 * still pending in its bit buffer. Trial encodes are priced in
 * bits: a sub-byte macroblock must not look free next to a skip. */
static int64_t h264_writer_bits(const H264Writer* w)
{
    return (int64_t)w->bytes * 8 + w->bitcount;
}

/* --- plan phase: chroma (shared by every intra macroblock type) --- */
static void h264_mb_chroma_plan(RinMediaH264EncoderV1* enc,
                                const H264Frame* frame, int mbx, int mby,
                                H264ChromaPlan* plan)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int qpc = (int)enc->mb_qp_chroma;
    int cbest_mode = PREDC_DC;
    int32_t cbest_sad = INT32_MAX;
    int mode, comp, i;
    plan->cbp_chroma = 0;
    for (mode = 0; mode < 4; ++mode) {
        int32_t sad = 0;
        int x, y;
        if (mode == PREDC_VERTICAL && mby == 0) continue;
        if (mode == PREDC_HORIZONTAL && mbx == 0) continue;
        if (mode == PREDC_PLANE && (mbx == 0 || mby == 0)) continue;
        for (comp = 0; comp < 2; ++comp) {
            const uint8_t* src = comp == 0 ? frame->u : frame->v;
            const uint8_t* rec = comp == 0 ? enc->recon_u : enc->recon_v;
            size_t stride = comp == 0 ? frame->stride_u : frame->stride_v;
            uint8_t cpred[64];
            h264_pred8_chroma(rec, (int)(enc->width / 2), x0 / 2, y0 / 2,
                              mode, cpred);
            for (y = 0; y < 8; ++y)
                for (x = 0; x < 8; ++x) {
                    int d = (int)src[(y0 / 2 + y) * (int)stride + x0 / 2 + x] -
                            cpred[y * 8 + x];
                    sad += d < 0 ? -d : d;
                }
        }
        if (sad < cbest_sad) { cbest_sad = sad; cbest_mode = mode; }
    }
    plan->mode = cbest_mode;
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* src = comp == 0 ? frame->u : frame->v;
        uint8_t* rec = comp == 0 ? enc->recon_u : enc->recon_v;
        size_t stride = comp == 0 ? frame->stride_u : frame->stride_v;
        uint8_t cpred[64];
        int32_t c_dc_raw[4];
        int32_t c_recon_res[4][16];
        int bx, by;
        h264_pred8_chroma(rec, (int)(enc->width / 2), x0 / 2, y0 / 2,
                          cbest_mode, cpred);
        for (by = 0; by < 2; ++by) {
            for (bx = 0; bx < 2; ++bx) {
                int blk = by * 2 + bx;
                int32_t residual[16];
                int x, y;
                for (y = 0; y < 4; ++y)
                    for (x = 0; x < 4; ++x)
                        residual[y * 4 + x] =
                            (int32_t)src[(y0 / 2 + by * 4 + y) * (int)stride +
                                         x0 / 2 + bx * 4 + x] -
                            cpred[(by * 4 + y) * 8 + bx * 4 + x];
                h264_quant_block(residual, qpc, &c_dc_raw[blk],
                                 plan->ac_levels[comp][blk],
                                 c_recon_res[blk]);
            }
        }
        {
            /* 2x2 DC Hadamard. */
            int32_t a = c_dc_raw[0], b = c_dc_raw[1];
            int32_t c = c_dc_raw[2], d = c_dc_raw[3];
            int32_t had[4], dq[4];
            had[0] = a + b + c + d;
            had[1] = a - b + c - d;
            had[2] = a + b - c - d;
            had[3] = a - b - c + d;
            for (i = 0; i < 4; ++i) {
                int32_t level = h264_quant(h264_round_div2(had[i]), qpc, 0, 1);
                plan->dc_levels[comp][i] = level;
                dq[i] = h264_dequant(level, qpc, 0, 1);
            }
            {
                int32_t ra = dq[0], rb = dq[1], rc = dq[2], rd = dq[3];
                int32_t rec_dc[4];
                rec_dc[0] = ra + rb + rc + rd;
                rec_dc[1] = ra - rb + rc - rd;
                rec_dc[2] = ra + rb - rc - rd;
                rec_dc[3] = ra - rb - rc + rd;
                for (i = 0; i < 4; ++i)
                    rec_dc[i] = h264_asr(rec_dc[i] + 1, 1);
                for (by = 0; by < 2; ++by) {
                    for (bx = 0; bx < 2; ++bx) {
                        int blk = by * 2 + bx;
                        int x, y, nz = 0;
                        c_recon_res[blk][0] = rec_dc[blk];
                        h264_inv_transform(c_recon_res[blk]);
                        for (y = 0; y < 4; ++y)
                            for (x = 0; x < 4; ++x)
                                rec[(y0 / 2 + by * 4 + y) *
                                        (int)(enc->width / 2) +
                                    x0 / 2 + bx * 4 + x] =
                                    (uint8_t)h264_clip_u8(
                                        cpred[(by * 4 + y) * 8 + bx * 4 + x] +
                                        c_recon_res[blk][y * 4 + x]);
                        for (i = 1; i < 16; ++i)
                            if (plan->ac_levels[comp][blk][i] != 0) nz++;
                        enc->nz_chroma[comp * (int)(enc->mb_width * 2) *
                                           (int)(enc->mb_height * 2) +
                                       (mby * 2 + by) *
                                           (int)(enc->mb_width * 2) +
                                       mbx * 2 + bx] = (uint8_t)nz;
                    }
                }
            }
        }
    }
    for (comp = 0; comp < 2; ++comp) {
        int k;
        for (k = 0; k < 4; ++k)
            if (plan->dc_levels[comp][k] != 0 && plan->cbp_chroma == 0)
                plan->cbp_chroma = 1;
        for (k = 0; k < 4; ++k) {
            int j;
            for (j = 1; j < 16; ++j)
                if (plan->ac_levels[comp][k][j] != 0) plan->cbp_chroma = 2;
        }
    }
}

/* --- plan phase: Intra_16x16 luma --- */
static void h264_mb_luma_i16_plan(RinMediaH264EncoderV1* enc,
                                  const H264Frame* frame, int mbx, int mby,
                                  H264MbPlan* plan)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int qp = (int)enc->mb_qp;
    uint8_t pred[256];
    int best_mode = PRED16_DC;
    int32_t best_sad = INT32_MAX;
    int mode, bx, by, i;
    int32_t dc_raw[16];
    int32_t recon_res[16][16];
    plan->is_i4 = 0;
    plan->cbp_luma = 0;
    for (mode = 0; mode < 4; ++mode) {
        int32_t sad = 0;
        int x, y;
        if (mode == PRED16_VERTICAL && mby == 0) continue;
        if (mode == PRED16_HORIZONTAL && mbx == 0) continue;
        if (mode == PRED16_PLANE && (mbx == 0 || mby == 0)) continue;
        h264_pred16(enc->recon_y, (int)enc->width, x0, y0, mode, pred);
        for (y = 0; y < 16; ++y)
            for (x = 0; x < 16; ++x) {
                int d = (int)frame->y[(y0 + y) * (int)frame->stride_y + x0 + x] -
                        pred[y * 16 + x];
                sad += d < 0 ? -d : d;
            }
        if (sad < best_sad) { best_sad = sad; best_mode = mode; }
    }
    plan->i16_mode = best_mode;
    h264_pred16(enc->recon_y, (int)enc->width, x0, y0, best_mode, pred);
    for (by = 0; by < 4; ++by) {
        for (bx = 0; bx < 4; ++bx) {
            int blk = by * 4 + bx;
            int32_t residual[16];
            int x, y;
            for (y = 0; y < 4; ++y)
                for (x = 0; x < 4; ++x)
                    residual[y * 4 + x] =
                        (int32_t)frame->y[(y0 + by * 4 + y) *
                                              (int)frame->stride_y +
                                          x0 + bx * 4 + x] -
                        pred[(by * 4 + y) * 16 + bx * 4 + x];
            h264_quant_block(residual, qp, &dc_raw[blk], plan->ac_levels[blk],
                             recon_res[blk]);
        }
    }
    {
        int32_t dcblock[16], dqdc[16];
        memcpy(dcblock, dc_raw, sizeof(dcblock));
        h264_hadamard4(dcblock);
        for (i = 0; i < 16; ++i) {
            int32_t qin = h264_round_div4(dcblock[i]);
            int32_t level = h264_quant(qin, qp, 0, 1);
            plan->dc_levels_scan[i] = level;
            dqdc[i] = h264_dequant(level, qp, 0, 1);
        }
        {
            int32_t scan[16];
            for (i = 0; i < 16; ++i)
                scan[i] = plan->dc_levels_scan[h264_zigzag[i]];
            memcpy(plan->dc_levels_scan, scan, sizeof(scan));
        }
        h264_hadamard4(dqdc);
        for (i = 0; i < 16; ++i) dqdc[i] = h264_asr(dqdc[i] + 2, 2);
        for (by = 0; by < 4; ++by) {
            for (bx = 0; bx < 4; ++bx) {
                int blk = by * 4 + bx;
                int x, y, nz = 0;
                recon_res[blk][0] = dqdc[blk];
                h264_inv_transform(recon_res[blk]);
                for (y = 0; y < 4; ++y)
                    for (x = 0; x < 4; ++x)
                        enc->recon_y[(y0 + by * 4 + y) * (int)enc->width +
                                     x0 + bx * 4 + x] =
                            (uint8_t)h264_clip_u8(
                                pred[(by * 4 + y) * 16 + bx * 4 + x] +
                                recon_res[blk][y * 4 + x]);
                for (i = 1; i < 16; ++i)
                    if (plan->ac_levels[blk][i] != 0) nz++;
                /* The neighbour context of an Intra_16x16 block is
                 * its AC coefficient count; the DC coefficient
                 * belongs to the separate DC block. */
                enc->nz_luma[(mby * 4 + by) * (int)(enc->mb_width * 4) +
                             mbx * 4 + bx] = (uint8_t)nz;
            }
        }
        for (i = 0; i < 16 && plan->cbp_luma == 0; ++i) {
            int k;
            for (k = 1; k < 16; ++k)
                if (plan->ac_levels[i][k] != 0) { plan->cbp_luma = 15; break; }
        }
    }
    /* This macroblock is not Intra_4x4: mark its blocks so later
     * most-probable-mode derivations see the boundary. */
    for (i = 0; i < 16; ++i) {
        int bx2 = i & 3, by2 = i >> 2;
        enc->i4_modes[(mby * 4 + by2) * (int)(enc->mb_width * 4) +
                      mbx * 4 + bx2] = 0xffu;
    }
}

/* --- plan phase: Intra_4x4 luma ---
 * Per block, in decoding order: choose the available prediction mode
 * minimizing SATD of the residual plus the mode signalling cost
 * (1 bit when the mode equals the most probable mode, 4 bits
 * otherwise, weighted by 2 * 2^(QP/6)); then quantize the full block
 * and publish its reconstruction before the next block predicts from
 * it. The neighbour context is the block's total coefficient count,
 * DC included, matching the decoder's stored TotalCoeff. */
static void h264_mb_luma_i4_plan(RinMediaH264EncoderV1* enc,
                                 const H264Frame* frame, int mbx, int mby,
                                 H264MbPlan* plan)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int qp = (int)enc->mb_qp;
    const int gw = (int)(enc->mb_width * 4u);
    const int64_t mode_lambda = 2 * (1 << (qp / 6));
    int idx;
    plan->is_i4 = 1;
    plan->cbp_luma = 0;
    for (idx = 0; idx < 16; ++idx) {
        const int bx = h264_blk_bx(idx), by = h264_blk_by(idx);
        const int X = x0 + bx * 4, Y = y0 + by * 4;
        const int top_avail = Y > 0, left_avail = X > 0;
        const int mpm = h264_i4_mpm(enc, mbx * 4 + bx, mby * 4 + by);
        uint8_t pred[16], best_pred[16];
        int best_mode = 2, mode;
        int64_t best_cost = -1;
        int32_t residual[16], dq[16];
        int x, y, i, nz = 0;
        for (mode = 0; mode < 9; ++mode) {
            int32_t had[16];
            int64_t satd = 0, cost;
            if (!h264_pred4_mode_avail(mode, top_avail, left_avail))
                continue;
            h264_pred4(enc, X, Y, mode, pred);
            for (i = 0; i < 16; ++i) {
                int sx = (i & 3), sy = i >> 2;
                had[i] = (int32_t)frame->y[(Y + sy) * (int)frame->stride_y +
                                           X + sx] -
                         pred[i];
            }
            {
                int32_t t[16];
                memcpy(t, had, sizeof(t));
                h264_hadamard4(t);
                for (i = 0; i < 16; ++i)
                    satd += t[i] < 0 ? -t[i] : t[i];
            }
            satd >>= 1;
            cost = satd + (mode == mpm ? 1 : 4) * mode_lambda;
            if (best_cost < 0 || cost < best_cost) {
                best_cost = cost;
                best_mode = mode;
                memcpy(best_pred, pred, sizeof(best_pred));
            }
        }
        plan->i4_mode[idx] = best_mode;
        enc->i4_modes[(mby * 4 + by) * gw + mbx * 4 + bx] =
            (uint8_t)best_mode;
        for (y = 0; y < 4; ++y)
            for (x = 0; x < 4; ++x)
                residual[y * 4 + x] =
                    (int32_t)frame->y[(Y + y) * (int)frame->stride_y + X + x] -
                    best_pred[y * 4 + x];
        h264_quant_block_full(residual, qp, plan->blk_levels[idx], dq);
        h264_inv_transform(dq);
        for (y = 0; y < 4; ++y)
            for (x = 0; x < 4; ++x)
                enc->recon_y[(Y + y) * (int)enc->width + X + x] =
                    (uint8_t)h264_clip_u8(best_pred[y * 4 + x] +
                                          dq[y * 4 + x]);
        for (i = 0; i < 16; ++i)
            if (plan->blk_levels[idx][i] != 0) nz++;
        enc->nz_luma[(mby * 4 + by) * gw + mbx * 4 + bx] = (uint8_t)nz;
        if (nz > 0) plan->cbp_luma |= 1 << ((by >> 1) * 2 + (bx >> 1));
    }
}

/* --- CABAC entropy coding (ITU-T H.264 clause 9.3) -------------
 * The binary arithmetic encoder of clause 9.3.4 with the standard's
 * context modelling for exactly the syntax the CAVLC writers emit:
 * mb_skip_flag, mb_type (I and P slices, including the intra types
 * inside P slices), the Intra_4x4 prediction-mode fields,
 * intra_chroma_pred_mode, coded_block_pattern, mb_qp_delta, mvd for
 * the single-reference 16x16 P path, and the residual coefficient
 * syntax (coded_block_flag, significant_coeff_flag,
 * last_significant_coeff_flag, coeff_abs_level_minus1 and the
 * bypass coeff_sign_flag) for the block categories 0..4 of Table
 * 9-42. Context initialisation follows clause 9.3.1.1 from Tables
 * 9-12/9-13/9-15..9-21 (shared with the decoder through
 * rinmedia_h264_cabac.h); cabac_init_idc is fixed at 0 for the P
 * slices this encoder writes, while the tables for all three
 * values are compiled in because the decoder needs them.
 *
 * The engine state is a plain value struct: trial encodes clone it
 * and discard the clone, exactly as trial encodes write into a
 * counting H264Writer and discard the count, so the frame's
 * two-pass / failure-atomic discipline is unchanged. Bits leave
 * through the same H264Writer as everything else, so emulation
 * prevention and the counting pass behave identically.
 *
 * Neighbour context derivation reads the per-macroblock arrays in
 * the scratch (cab_cbp / cab_flags / cab_cmode / cab_qpdelta /
 * cab_mvd), which only COMMITTED macroblock writes update: a trial
 * write of the current macroblock sees the same neighbour state
 * the committed write will see. Blocks inside the current
 * macroblock derive their neighbours from the plan being written
 * and the coefficient-count grids the plan phase already filled,
 * which is the same information the decoder has at that point. */

#define H264_CAB_FLAG_SKIP 0x01u  /* mb_type is P_Skip */
#define H264_CAB_FLAG_INTRA 0x02u /* intra macroblock */
#define H264_CAB_FLAG_I16 0x04u   /* Intra_16x16 (vs Intra_4x4) */
#define H264_CAB_FLAG_QPD 0x08u   /* mb_qp_delta present */
#define H264_CAB_FLAG_DC 0x10u    /* Intra_16x16 DC coded flag */
#define H264_CAB_FLAG_CDC0 0x20u  /* chroma DC coded flag, comp 0 */
#define H264_CAB_FLAG_CDC1 0x40u  /* chroma DC coded flag, comp 1 */
#define H264_CAB_FLAG_DIRECT 0x80u /* B_Skip / B_Direct_16x16 (the
                                    * B mb_type first-bin context
                                    * counts exactly these, plus
                                    * unavailable, as direct; a
                                    * B_8x8 neighbour never does) */

typedef struct H264CabacEnc {
    H264Writer* w;
    uint32_t low;   /* codILow, 10 bits of state plus carry room */
    uint32_t range; /* codIRange, 9 bits */
    uint32_t outstanding;
    int first_bit;
    uint8_t pstate[277];
    uint8_t mps[277];
    int is_p;
    int mb_width;
    int mb_height;
    /* The macroblock currently being written and its coded block
     * patterns (from its plan): the in-macroblock neighbour
     * derivations read these, as the decoder reads its own
     * already-decoded values for the current macroblock. */
    int cur_cbp_luma;
    int cur_cbp_chroma;
} H264CabacEnc;

/* PutBit (Figure 9-9): the first bit of a slice is suppressed (it
 * is implied by the initialisation), but the pending outstanding
 * bits are flushed as complements of the bit in BOTH cases -- the
 * suppression applies to the bit itself only. */
static void cab_put_bit(H264CabacEnc* c, int bit)
{
    if (c->first_bit) {
        c->first_bit = 0;
    } else {
        hw_bits(c->w, (uint32_t)bit, 1);
    }
    while (c->outstanding != 0u) {
        hw_bits(c->w, (uint32_t)(bit ^ 1), 1);
        c->outstanding--;
    }
}

/* RenormE (Figure 9-8). */
static void cab_renorm(H264CabacEnc* c)
{
    while (c->range < 256u) {
        if (c->low < 256u) {
            cab_put_bit(c, 0);
        } else if (c->low >= 512u) {
            c->low -= 512u;
            cab_put_bit(c, 1);
        } else {
            c->low -= 256u;
            c->outstanding++;
        }
        c->range <<= 1;
        c->low <<= 1;
    }
}

/* EncodeDecision (Figure 9-7) for ctxIdx 0..275. */
static void cab_bin(H264CabacEnc* c, int ctx, int bin)
{
    uint32_t lps = rin_cabac_range_lps[c->pstate[ctx]]
                                     [(c->range >> 6) & 3u];
    c->range -= lps;
    if (bin != (int)c->mps[ctx]) {
        c->low += c->range;
        c->range = lps;
        if (c->pstate[ctx] == 0u)
            c->mps[ctx] = (uint8_t)(c->mps[ctx] ^ 1u);
        c->pstate[ctx] = rin_cabac_trans_lps[c->pstate[ctx]];
    } else {
        c->pstate[ctx] = rin_cabac_trans_mps[c->pstate[ctx]];
    }
    cab_renorm(c);
}

/* EncodeBypass (Figure 9-10). */
static void cab_bypass(H264CabacEnc* c, int bin)
{
    c->low <<= 1;
    if (bin != 0) c->low += c->range;
    if (c->low >= 1024u) {
        cab_put_bit(c, 1);
        c->low -= 1024u;
    } else if (c->low < 512u) {
        cab_put_bit(c, 0);
    } else {
        c->low -= 512u;
        c->outstanding++;
    }
}

/* EncodeTerminate (Figure 9-11) with the EncodeFlush of Figure
 * 9-12 when bin is 1. Used for end_of_slice_flag and for the
 * I_PCM-indicating bin of mb_type (always written 0 here: this
 * encoder never emits I_PCM), both on the fixed ctxIdx 276. For
 * bin 0 the process coincides with EncodeDecision on that fixed
 * context (pStateIdx 63, valMPS 0), as clause 9.3.3.2.4 notes. */
static void cab_terminate(H264CabacEnc* c, int bin)
{
    c->range -= 2u;
    if (bin != 0) {
        c->low += c->range;
        /* EncodeFlush: */
        c->range = 2u;
        cab_renorm(c);
        cab_put_bit(c, (int)((c->low >> 9) & 1u));
        hw_bits(c->w, ((c->low >> 7) & 3u) | 1u, 2);
        c->outstanding = 0; /* drained by the final PutBit */
    } else {
        cab_renorm(c);
    }
}

/* Initialise the engine for one slice (clause 9.3.1): contexts
 * from the slice-type / cabac_init_idc tables at SliceQPY, the
 * fixed terminate context, and the register reset. */
static void cab_init_slice(H264CabacEnc* c, H264Writer* w, int is_p,
                           int cabac_init_idc, int slice_qp,
                           int mb_width, int mb_height)
{
    int i;
    memset(c, 0, sizeof(*c));
    c->w = w;
    c->range = 510u;
    c->low = 0;
    c->outstanding = 0;
    c->first_bit = 1;
    c->is_p = is_p;
    c->mb_width = mb_width;
    c->mb_height = mb_height;
    {
        int qp = slice_qp < 0 ? 0 : (slice_qp > 51 ? 51 : slice_qp);
        for (i = 0; i < 276; ++i) {
            int m, n, pre;
            if (is_p) {
                const int8_t (*tab)[2] =
                    cabac_init_idc == 0
                        ? rin_cabac_init_p0
                        : cabac_init_idc == 1
                              ? rin_cabac_init_p1
                              : rin_cabac_init_p2;
                m = tab[i][0];
                n = tab[i][1];
            } else {
                m = rin_cabac_init_i[i][0];
                n = rin_cabac_init_i[i][1];
            }
            pre = ((m * qp) >> 4) + n;
            pre = pre < 1 ? 1 : (pre > 126 ? 126 : pre);
            if (pre <= 63) {
                c->pstate[i] = (uint8_t)(63 - pre);
                c->mps[i] = 0;
            } else {
                c->pstate[i] = (uint8_t)(pre - 64);
                c->mps[i] = 1;
            }
        }
    }
    c->pstate[276] = 63u;
    c->mps[276] = 0u;
}

/* --- neighbour access for context derivation (encoder side) --- */

static int cab_flag(const RinMediaH264EncoderV1* enc, int mb_idx,
                    uint8_t bit)
{
    return (enc->cab_flags[mb_idx] & bit) != 0u;
}

/* ctxIdxInc for mb_type binIdx 0 (clause 9.3.3.1.1.3, used with
 * ctxIdxOffset 3 in I slices): a neighbour contributes 0 when it
 * is unavailable or is I_NxN, else 1. */
static int cab_mbtype_cond(const RinMediaH264EncoderV1* enc, int mb_idx)
{
    if (mb_idx < 0) return 0;
    if (cab_flag(enc, mb_idx, H264_CAB_FLAG_INTRA) &&
        !cab_flag(enc, mb_idx, H264_CAB_FLAG_I16))
        return 0; /* I_NxN */
    return 1;
}

/* mb_skip_flag (P slices at ctxIdxOffset 11, B slices at 24),
 * clause 9.3.3.1.1.1: a neighbour contributes 0 when
 * unavailable or itself skipped, else 1. */
static void cab_write_skip_flag(H264CabacEnc* c,
                                const RinMediaH264EncoderV1* enc,
                                int mbx, int mby, int skip)
{
    int a = 0, b = 0;
    if (mbx > 0) {
        int n = mby * c->mb_width + mbx - 1;
        a = cab_flag(enc, n, H264_CAB_FLAG_SKIP) ? 0 : 1;
    }
    if (mby > 0) {
        int n = (mby - 1) * c->mb_width + mbx;
        b = cab_flag(enc, n, H264_CAB_FLAG_SKIP) ? 0 : 1;
    }
    cab_bin(c,
            (enc->b_cur_valid &&
                     enc->b_cur_type == RIN_MEDIA_H264_PICTURE_B
                 ? 24
                 : 11) +
                a + b,
            skip);
}

/* mb_type of an I slice (Table 9-36 binarization, ctxIdxOffset
 * 3). Only I_NxN and I_16x16 are produced; the I_PCM-indicating
 * second bin is written 0 through the terminate process, as the
 * standard prescribes for ctxIdx 276. */
static void cab_write_mb_type_i(H264CabacEnc* c,
                                const RinMediaH264EncoderV1* enc,
                                int mbx, int mby, int is_i16,
                                int i16_mode, int cbp_luma,
                                int cbp_chroma)
{
    int inc = cab_mbtype_cond(enc, mbx > 0
                                       ? mby * c->mb_width + mbx - 1
                                       : -1) +
              cab_mbtype_cond(enc, mby > 0
                                       ? (mby - 1) * c->mb_width + mbx
                                       : -1);
    if (!is_i16) {
        cab_bin(c, 3 + inc, 0);
        return;
    }
    cab_bin(c, 3 + inc, 1);
    cab_terminate(c, 0); /* not I_PCM */
    cab_bin(c, 6, cbp_luma != 0 ? 1 : 0);
    cab_bin(c, 7, cbp_chroma != 0 ? 1 : 0);
    if (cbp_chroma != 0) {
        cab_bin(c, 8, cbp_chroma == 2 ? 1 : 0);
        cab_bin(c, 9, (i16_mode >> 1) & 1);
        cab_bin(c, 10, i16_mode & 1);
    } else {
        cab_bin(c, 9, (i16_mode >> 1) & 1);
        cab_bin(c, 10, i16_mode & 1);
    }
}

/* mb_type of a P slice (Table 9-37): the inter type this encoder
 * emits (P_L0_16x16, prefix "0 0 0" on ctxIdxOffset 14) and the
 * intra types (prefix bin 1, then the Table 9-36 string for
 * mb_type - 5 as the suffix on ctxIdxOffset 17). */
static void cab_write_mb_type_p(H264CabacEnc* c,
                                const RinMediaH264EncoderV1* enc,
                                int mbx, int mby, int is_intra,
                                int is_i16, int i16_mode, int cbp_luma,
                                int cbp_chroma)
{
    (void)enc;
    (void)mbx;
    (void)mby;
    if (!is_intra) {
        cab_bin(c, 14, 0);
        cab_bin(c, 15, 0);
        cab_bin(c, 16, 0);
        return;
    }
    cab_bin(c, 14, 1);
    if (!is_i16) {
        cab_bin(c, 17, 0);
        return;
    }
    cab_bin(c, 17, 1);
    cab_terminate(c, 0); /* not I_PCM */
    cab_bin(c, 18, cbp_luma != 0 ? 1 : 0);
    cab_bin(c, 19, cbp_chroma != 0 ? 1 : 0);
    if (cbp_chroma != 0) {
        cab_bin(c, 19, cbp_chroma == 2 ? 1 : 0);
        cab_bin(c, 20, (i16_mode >> 1) & 1);
        cab_bin(c, 20, i16_mode & 1);
    } else {
        cab_bin(c, 20, (i16_mode >> 1) & 1);
        cab_bin(c, 20, i16_mode & 1);
    }
}

/* mb_type of a B slice (Table 9-37, ctxIdxOffset 27). The first
 * bin's context counts the neighbours that are NOT
 * direct-predicted: an unavailable, skipped or B_Direct_16x16
 * neighbour counts as direct, a B_8x8 neighbour never does even
 * with direct sub-blocks (clause 9.3.3.1.1.3; the decoder's
 * reader is the mirror). The bin strings below are Table 9-37's
 * for the inter types 0..22; the context sequence is 27+inc,
 * 30, then 32 for types 1/2 and 31 followed by 32s for the
 * rest. Every bin write is its own statement. */
static int cab_b_mbtype_inc(const RinMediaH264EncoderV1* enc,
                            const H264CabacEnc* c, int mbx, int mby)
{
    int inc = 0;
    if (mbx > 0 &&
        (enc->cab_flags[mby * c->mb_width + mbx - 1] &
         (H264_CAB_FLAG_SKIP | H264_CAB_FLAG_DIRECT)) == 0u)
        inc++;
    if (mby > 0 &&
        (enc->cab_flags[(mby - 1) * c->mb_width + mbx] &
         (H264_CAB_FLAG_SKIP | H264_CAB_FLAG_DIRECT)) == 0u)
        inc++;
    return inc;
}

static void cab_write_mb_type_b(H264CabacEnc* c,
                                const RinMediaH264EncoderV1* enc,
                                int mbx, int mby, int mb_type)
{
    /* Table 9-37 inter bin strings (first bin included), with
     * their lengths. */
    static const int8_t bins[23][7] = {
        {0, 0, 0, 0, 0, 0, 0}, {1, 0, 0, 0, 0, 0, 0},
        {1, 0, 1, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 0, 0},
        {1, 1, 0, 0, 0, 1, 0}, {1, 1, 0, 0, 1, 0, 0},
        {1, 1, 0, 0, 1, 1, 0}, {1, 1, 0, 1, 0, 0, 0},
        {1, 1, 0, 1, 0, 1, 0}, {1, 1, 0, 1, 1, 0, 0},
        {1, 1, 0, 1, 1, 1, 0}, {1, 1, 1, 1, 1, 0, 0},
        {1, 1, 1, 0, 0, 0, 0}, {1, 1, 1, 0, 0, 0, 1},
        {1, 1, 1, 0, 0, 1, 0}, {1, 1, 1, 0, 0, 1, 1},
        {1, 1, 1, 0, 1, 0, 0}, {1, 1, 1, 0, 1, 0, 1},
        {1, 1, 1, 0, 1, 1, 0}, {1, 1, 1, 0, 1, 1, 1},
        {1, 1, 1, 1, 0, 0, 0}, {1, 1, 1, 1, 0, 0, 1},
        {1, 1, 1, 1, 1, 1, 0}};
    static const int8_t len[23] = {1, 3, 3, 6, 6, 6, 6, 6,
                                   6, 6, 6, 6, 7, 7, 7, 7,
                                   7, 7, 7, 7, 7, 7, 6};
    int i;
    for (i = 0; i < len[mb_type]; ++i) {
        int ctx = i == 0 ? 27 + cab_b_mbtype_inc(enc, c, mbx, mby)
                  : i == 1 ? 30
                  : i == 2 && mb_type >= 3 ? 31
                                           : 32;
        cab_bin(c, ctx, bins[mb_type][i]);
    }
}

/* The intra forms of a B mb_type: the Table 9-37 intra prefix,
 * then the Table 9-36 suffix at ctxIdxOffset 32 (I_NxN, or
 * I_16x16 with the I_PCM terminate bin written 0). */
static void cab_write_mb_type_b_intra(H264CabacEnc* c,
                                      const RinMediaH264EncoderV1* enc,
                                      int mbx, int mby, int is_i16,
                                      int i16_mode, int cbp_luma,
                                      int cbp_chroma)
{
    cab_bin(c, 27 + cab_b_mbtype_inc(enc, c, mbx, mby), 1);
    cab_bin(c, 30, 1);
    cab_bin(c, 31, 1);
    cab_bin(c, 32, 1);
    cab_bin(c, 32, 0);
    cab_bin(c, 32, 1);
    if (!is_i16) {
        cab_bin(c, 32, 0);
        return;
    }
    cab_bin(c, 32, 1);
    cab_terminate(c, 0); /* not I_PCM */
    cab_bin(c, 33, cbp_luma != 0 ? 1 : 0);
    cab_bin(c, 34, cbp_chroma != 0 ? 1 : 0);
    if (cbp_chroma != 0)
        cab_bin(c, 34, cbp_chroma == 2 ? 1 : 0);
    cab_bin(c, 35, (i16_mode >> 1) & 1);
    cab_bin(c, 35, i16_mode & 1);
}

/* sub_mb_type of a B slice (Table 9-38, ctxIdxOffset 36): the
 * bin strings for types 0..12; contexts 36, 37, then 39 for
 * types 1/2 and 38 followed by 39s for the rest. */
static void cab_write_sub_mb_type_b(H264CabacEnc* c, int sub_type)
{
    static const int8_t bins[13][6] = {
        {0, 0, 0, 0, 0, 0}, {1, 0, 0, 0, 0, 0}, {1, 0, 1, 0, 0, 0},
        {1, 1, 0, 0, 0, 0}, {1, 1, 0, 0, 1, 0}, {1, 1, 0, 1, 0, 0},
        {1, 1, 0, 1, 1, 0}, {1, 1, 1, 0, 0, 0}, {1, 1, 1, 0, 0, 1},
        {1, 1, 1, 0, 1, 0}, {1, 1, 1, 0, 1, 1}, {1, 1, 1, 1, 0, 0},
        {1, 1, 1, 1, 1, 0}};
    static const int8_t len[13] = {1, 3, 3, 5, 5, 5, 5,
                                   6, 6, 6, 6, 5, 5};
    int i;
    for (i = 0; i < len[sub_type]; ++i) {
        int ctx = i == 0 ? 36
                  : i == 1 ? 37
                  : i == 2 && sub_type >= 3 ? 38
                                            : 39;
        cab_bin(c, ctx, bins[sub_type][i]);
    }
}

/* The Intra_4x4 mode fields: prev_intra4x4_pred_mode_flag on
 * ctxIdx 68, and rem_intra4x4_pred_mode as an FL(7) value whose
 * bins all use ctxIdx 69 (Table 9-39: ctxIdxInc 0 for every
 * binIdx at offset 69), least significant bit first (clause
 * 9.3.2.4). */
static void cab_write_i4_mode(H264CabacEnc* c, int mode, int mpm)
{
    if (mode == mpm) {
        cab_bin(c, 68, 1);
        return;
    }
    cab_bin(c, 68, 0);
    {
        int rem = mode < mpm ? mode : mode - 1;
        cab_bin(c, 69, rem & 1);
        cab_bin(c, 69, (rem >> 1) & 1);
        cab_bin(c, 69, (rem >> 2) & 1);
    }
}

/* intra_chroma_pred_mode: TU with cMax 3 on ctxIdxOffset 64;
 * binIdx 0's increment follows clause 9.3.3.1.1.8 (a neighbour
 * contributes 0 when unavailable, inter, or its own mode is 0). */
static void cab_write_chroma_mode(H264CabacEnc* c,
                                  const RinMediaH264EncoderV1* enc,
                                  int mbx, int mby, int mode)
{
    int inc = 0;
    if (mbx > 0) {
        int n = mby * c->mb_width + mbx - 1;
        if (cab_flag(enc, n, H264_CAB_FLAG_INTRA) &&
            enc->cab_cmode[n] != 0u)
            inc += 1;
    }
    if (mby > 0) {
        int n = (mby - 1) * c->mb_width + mbx;
        if (cab_flag(enc, n, H264_CAB_FLAG_INTRA) &&
            enc->cab_cmode[n] != 0u)
            inc += 1;
    }
    cab_bin(c, 64 + inc, mode != 0 ? 1 : 0);
    if (mode == 0) return;
    cab_bin(c, 67, mode != 1 ? 1 : 0);
    if (mode == 1) return;
    cab_bin(c, 67, mode != 2 ? 1 : 0);
}

/* coded_block_pattern (clause 9.3.2.6): the four luma bins (FL
 * order = 8x8 block order) on ctxIdxOffset 73 with clause
 * 9.3.3.1.1.4 increments from the neighbouring 8x8 blocks
 * (clause 6.4.11.2), then CodedBlockPatternChroma as TU(2) on
 * ctxIdxOffset 77. */
static int cab_cbp_luma_cond(const RinMediaH264EncoderV1* enc,
                             const H264CabacEnc* c, int mbx, int mby,
                             int side_b, int blk8)
{
    /* Neighbouring 8x8 block for (mbx, mby, blk8) on side A (left)
     * or B (top); resolves to a macroblock index plus the 8x8
     * index within it, or to the current macroblock itself. */
    int nmb, nblk;
    if (!side_b) {
        if ((blk8 & 1) != 0) {
            nmb = mby * c->mb_width + mbx; /* own left block */
            nblk = blk8 - 1;
            return c->cur_cbp_luma != 0 &&
                           ((c->cur_cbp_luma >> nblk) & 1) != 0
                       ? 0
                       : 1;
        }
        if (mbx == 0) return 0;
        nmb = mby * c->mb_width + mbx - 1;
        nblk = blk8 + 1;
    } else {
        if ((blk8 & 2) != 0) {
            nmb = mby * c->mb_width + mbx;
            nblk = blk8 - 2;
            return c->cur_cbp_luma != 0 &&
                           ((c->cur_cbp_luma >> nblk) & 1) != 0
                       ? 0
                       : 1;
        }
        if (mby == 0) return 0;
        nmb = (mby - 1) * c->mb_width + mbx;
        nblk = blk8 + 2;
    }
    if (cab_flag(enc, nmb, H264_CAB_FLAG_SKIP)) return 1;
    return ((enc->cab_cbp[nmb] >> nblk) & 1) != 0 ? 0 : 1;
}

static void cab_write_cbp(H264CabacEnc* c,
                          const RinMediaH264EncoderV1* enc, int mbx,
                          int mby, int cbp_luma, int cbp_chroma)
{
    int k;
    for (k = 0; k < 4; ++k) {
        int inc = cab_cbp_luma_cond(enc, c, mbx, mby, 0, k) +
                  2 * cab_cbp_luma_cond(enc, c, mbx, mby, 1, k);
        cab_bin(c, 73 + inc, (cbp_luma >> k) & 1);
    }
    {
        /* Chroma bins (binIdx resets for the suffix): binIdx 0
         * uses increments 0..3, binIdx 1 increments 4..7, both
         * from clause 9.3.3.1.1.4 over the neighbouring
         * macroblocks (clause 6.4.11.1). */
        int a0 = 0, b0 = 0, a1 = 0, b1 = 0;
        if (mbx > 0) {
            int n = mby * c->mb_width + mbx - 1;
            int cc = (enc->cab_cbp[n] >> 4) & 3;
            if (!cab_flag(enc, n, H264_CAB_FLAG_SKIP)) {
                a0 = cc != 0 ? 1 : 0;
                a1 = cc == 2 ? 1 : 0;
            }
        }
        if (mby > 0) {
            int n = (mby - 1) * c->mb_width + mbx;
            int cc = (enc->cab_cbp[n] >> 4) & 3;
            if (!cab_flag(enc, n, H264_CAB_FLAG_SKIP)) {
                b0 = cc != 0 ? 1 : 0;
                b1 = cc == 2 ? 1 : 0;
            }
        }
        cab_bin(c, 77 + a0 + 2 * b0, cbp_chroma != 0 ? 1 : 0);
        if (cbp_chroma != 0)
            cab_bin(c, 77 + 4 + a1 + 2 * b1, cbp_chroma == 2 ? 1 : 0);
    }
}

/* mb_qp_delta (clause 9.3.2.7): the U binarization of the
 * se-mapped value on ctxIdxOffset 60; binIdx 0's increment is
 * clause 9.3.3.1.1.5 over the previous macroblock in decoding
 * order. */
static void cab_write_qp_delta(H264CabacEnc* c,
                               const RinMediaH264EncoderV1* enc,
                               int mbx, int mby, int delta)
{
    int mapped = delta <= 0 ? -2 * delta : 2 * delta - 1;
    int inc = 0;
    int mb_idx = mby * c->mb_width + mbx;
    int i;
    if (mb_idx > 0) {
        int p = mb_idx - 1;
        if (!cab_flag(enc, p, H264_CAB_FLAG_SKIP) &&
            (cab_flag(enc, p, H264_CAB_FLAG_I16) ||
             ((enc->cab_cbp[p] & 15) != 0 ||
              ((enc->cab_cbp[p] >> 4) & 3) != 0)) &&
            cab_flag(enc, p, H264_CAB_FLAG_QPD) &&
            enc->cab_qpdelta[p] != 0)
            inc = 1;
    }
    for (i = 0; i <= mapped; ++i) {
        int ctx = i == 0 ? 60 + inc : (i == 1 ? 62 : 63);
        cab_bin(c, ctx, i < mapped ? 1 : 0);
    }
}

/* mvd_l0 for one component: UEG3 with signedValFlag 1 and
 * uCoff 9 (clause 9.3.2.3) on ctxIdxOffset 40 (x) or 47 (y) for
 * the prefix; the EG3 suffix and the sign bin are bypass. The
 * prefix increment for binIdx 0 is clause 9.3.3.1.1.7 over the
 * neighbouring partitions' absolute mvd values (with only 16x16
 * partitions, the left and top macroblocks). */
static void cab_write_mvd(H264CabacEnc* c,
                          const RinMediaH264EncoderV1* enc, int mbx,
                          int mby, int comp, int value)
{
    int off = comp == 0 ? 40 : 47;
    int aabs = 0, babs = 0, inc, i;
    int a = value < 0 ? -value : value;
    if (mbx > 0) {
        int n = mby * c->mb_width + mbx - 1;
        if (!cab_flag(enc, n, H264_CAB_FLAG_SKIP) &&
            !cab_flag(enc, n, H264_CAB_FLAG_INTRA)) {
            int v = enc->cab_mvd[n * 2 + comp];
            aabs = v < 0 ? -v : v;
        }
    }
    if (mby > 0) {
        int n = (mby - 1) * c->mb_width + mbx;
        if (!cab_flag(enc, n, H264_CAB_FLAG_SKIP) &&
            !cab_flag(enc, n, H264_CAB_FLAG_INTRA)) {
            int v = enc->cab_mvd[n * 2 + comp];
            babs = v < 0 ? -v : v;
        }
    }
    inc = (aabs > 32 || babs > 32 || aabs + babs > 32)
              ? 2
              : (aabs + babs > 2 ? 1 : 0);
    {
        int prefix = a < 9 ? a : 9;
        for (i = 0; i <= prefix; ++i) {
            int ctx = off + (i == 0 ? inc : (i == 1 ? 3 : (i == 2 ? 4 : (i == 3 ? 5 : 6))));
            if (i < prefix)
                cab_bin(c, ctx, 1);
            else if (prefix < 9)
                cab_bin(c, ctx, 0);
        }
        if (a >= 9) {
            /* EG3 suffix for a - 9 (clause 9.3.2.3 pseudo-code). */
            int suf = a - 9, k = 3;
            for (;;) {
                if (suf >= (1 << k)) {
                    cab_bypass(c, 1);
                    suf -= 1 << k;
                    k++;
                } else {
                    int j;
                    cab_bypass(c, 0);
                    for (j = k - 1; j >= 0; --j)
                        cab_bypass(c, (suf >> j) & 1);
                    break;
                }
            }
        }
        if (value != 0) cab_bypass(c, value < 0 ? 1 : 0);
    }
}

/* --- residual blocks (clause 7.3.5.3.3) --- */

/* Table 9-40 ctxIdxBlockCatOffset values for block categories
 * 0..4, per syntax element family. */
static const int8_t cab_cat_off_cbf[5] = {0, 4, 8, 12, 16};
static const int8_t cab_cat_off_sig[5] = {0, 15, 29, 44, 47};
static const int8_t cab_cat_off_level[5] = {0, 10, 20, 30, 39};

/* condTermFlag for one side of the coded_block_flag derivation
 * (clause 9.3.3.1.1.9): mb_avail / trans_avail / trans_flag
 * describe the neighbouring transform block; cur_intra is the
 * current macroblock's prediction mode. (The constrained-intra /
 * data-partitioning case cannot occur in this subset.) */
static int cab_cbf_cond(int mb_avail, int trans_avail, int trans_flag,
                        int cur_intra)
{
    if (!mb_avail) return cur_intra ? 1 : 0;
    if (!trans_avail) return 0;
    return trans_flag;
}

/* coded_block_flag context for a luma block (categories 1 and 2)
 * at block position (bx, by) of the current macroblock: the
 * neighbouring 4x4 block follows clause 6.4.11.4. */
static int cab_cbf_ctx_luma(H264CabacEnc* c,
                            const RinMediaH264EncoderV1* enc, int cat,
                            int mbx, int mby, int bx, int by,
                            int cur_intra)
{
    const int gw = (int)(enc->mb_width * 4u);
    int cond_a, cond_b;
    {
        int nmb, nbx, navail = 1, tavail, tflag;
        if (bx > 0) {
            nmb = mby * c->mb_width + mbx;
            nbx = bx - 1;
            tavail = ((c->cur_cbp_luma >> ((by >> 1) * 2 + (nbx >> 1))) &
                      1) != 0;
            tflag = enc->nz_luma[(mby * 4 + by) * gw + mbx * 4 + nbx] > 0;
        } else if (mbx > 0) {
            nmb = mby * c->mb_width + mbx - 1;
            nbx = 3;
            tavail = !cab_flag(enc, nmb, H264_CAB_FLAG_SKIP) &&
                     ((enc->cab_cbp[nmb] >> ((by >> 1) * 2 + 1)) & 1) != 0;
            tflag = enc->nz_luma[(mby * 4 + by) * gw + (mbx - 1) * 4 + 3] > 0;
        } else {
            navail = 0;
            tavail = 0;
            tflag = 0;
        }
        cond_a = cab_cbf_cond(navail, tavail, tflag, cur_intra);
    }
    {
        int nmb, nby, navail = 1, tavail, tflag;
        if (by > 0) {
            nmb = mby * c->mb_width + mbx;
            nby = by - 1;
            tavail = ((c->cur_cbp_luma >> ((nby >> 1) * 2 + (bx >> 1))) &
                      1) != 0;
            tflag = enc->nz_luma[(mby * 4 + nby) * gw + mbx * 4 + bx] > 0;
        } else if (mby > 0) {
            nmb = (mby - 1) * c->mb_width + mbx;
            nby = 3;
            tavail = !cab_flag(enc, nmb, H264_CAB_FLAG_SKIP) &&
                     ((enc->cab_cbp[nmb] >> (2 + (bx >> 1))) & 1) != 0;
            tflag = enc->nz_luma[((mby - 1) * 4 + 3) * gw + mbx * 4 + bx] > 0;
        } else {
            navail = 0;
            tavail = 0;
            tflag = 0;
        }
        cond_b = cab_cbf_cond(navail, tavail, tflag, cur_intra);
    }
    return 85 + cab_cat_off_cbf[cat] + cond_a + 2 * cond_b;
}

/* coded_block_flag context for a chroma AC block (category 4) at
 * (bx, by) of component comp: neighbouring 4x4 chroma blocks per
 * clause 6.4.11.5, available only when the neighbouring
 * macroblock codes chroma AC (CodedBlockPatternChroma == 2). */
static int cab_cbf_ctx_chroma_ac(H264CabacEnc* c,
                                 const RinMediaH264EncoderV1* enc,
                                 int mbx, int mby, int bx, int by,
                                 int comp, int cur_intra)
{
    const int cw = (int)(enc->mb_width * 2u);
    const int coff = comp * cw * (int)(enc->mb_height * 2u);
    int cond_a, cond_b;
    {
        int navail = 1, tavail, tflag;
        if (bx > 0) {
            tavail = c->cur_cbp_chroma == 2;
            tflag = enc->nz_chroma[coff + (mby * 2 + by) * cw + mbx * 2 +
                                   bx - 1] > 0;
        } else if (mbx > 0) {
            int nmb = mby * c->mb_width + mbx - 1;
            tavail = !cab_flag(enc, nmb, H264_CAB_FLAG_SKIP) &&
                     ((enc->cab_cbp[nmb] >> 4) & 3) == 2;
            tflag = enc->nz_chroma[coff + (mby * 2 + by) * cw +
                                   (mbx - 1) * 2 + 1] > 0;
        } else {
            navail = 0;
            tavail = 0;
            tflag = 0;
        }
        cond_a = cab_cbf_cond(navail, tavail, tflag, cur_intra);
    }
    {
        int navail = 1, tavail, tflag;
        if (by > 0) {
            tavail = c->cur_cbp_chroma == 2;
            tflag = enc->nz_chroma[coff + (mby * 2 + by - 1) * cw +
                                   mbx * 2 + bx] > 0;
        } else if (mby > 0) {
            int nmb = (mby - 1) * c->mb_width + mbx;
            tavail = !cab_flag(enc, nmb, H264_CAB_FLAG_SKIP) &&
                     ((enc->cab_cbp[nmb] >> 4) & 3) == 2;
            tflag = enc->nz_chroma[coff + ((mby - 1) * 2 + 1) * cw +
                                   mbx * 2 + bx] > 0;
        } else {
            navail = 0;
            tavail = 0;
            tflag = 0;
        }
        cond_b = cab_cbf_cond(navail, tavail, tflag, cur_intra);
    }
    return 85 + cab_cat_off_cbf[4] + cond_a + 2 * cond_b;
}

/* coded_block_flag context for a macroblock-level block: the
 * Intra_16x16 DC block (category 0) and the chroma DC blocks
 * (category 3, per component). Neighbours are macroblocks
 * (clause 6.4.11.1). */
static int cab_cbf_ctx_mb(H264CabacEnc* c,
                          const RinMediaH264EncoderV1* enc, int cat,
                          int mbx, int mby, int comp, int cur_intra)
{
    int cond_a = 0, cond_b = 0;
    if (mbx > 0) {
        int n = mby * c->mb_width + mbx - 1;
        int tavail, tflag = 0;
        if (cat == 0) {
            tavail = cab_flag(enc, n, H264_CAB_FLAG_INTRA) &&
                     cab_flag(enc, n, H264_CAB_FLAG_I16);
            tflag = cab_flag(enc, n, H264_CAB_FLAG_DC);
        } else {
            tavail = !cab_flag(enc, n, H264_CAB_FLAG_SKIP) &&
                     ((enc->cab_cbp[n] >> 4) & 3) != 0;
            tflag = cab_flag(enc, n, comp == 0 ? H264_CAB_FLAG_CDC0
                                               : H264_CAB_FLAG_CDC1);
        }
        cond_a = cab_cbf_cond(1, tavail, tflag, cur_intra);
    } else {
        cond_a = cab_cbf_cond(0, 0, 0, cur_intra);
    }
    if (mby > 0) {
        int n = (mby - 1) * c->mb_width + mbx;
        int tavail, tflag = 0;
        if (cat == 0) {
            tavail = cab_flag(enc, n, H264_CAB_FLAG_INTRA) &&
                     cab_flag(enc, n, H264_CAB_FLAG_I16);
            tflag = cab_flag(enc, n, H264_CAB_FLAG_DC);
        } else {
            tavail = !cab_flag(enc, n, H264_CAB_FLAG_SKIP) &&
                     ((enc->cab_cbp[n] >> 4) & 3) != 0;
            tflag = cab_flag(enc, n, comp == 0 ? H264_CAB_FLAG_CDC0
                                               : H264_CAB_FLAG_CDC1);
        }
        cond_b = cab_cbf_cond(1, tavail, tflag, cur_intra);
    } else {
        cond_b = cab_cbf_cond(0, 0, 0, cur_intra);
    }
    return 85 + cab_cat_off_cbf[cat] + cond_a + 2 * cond_b;
}

/* Write one residual block (residual_block_cabac): levels[base +
 * j] is list position j (j in 0..count-1) in scan order. Returns
 * the coded_block_flag written. bx/by/comp locate the block for
 * the coded_block_flag context (unused for categories 0 and 3
 * beyond comp). */
static int cab_write_block(H264CabacEnc* c,
                           const RinMediaH264EncoderV1* enc, int cat,
                           const int32_t* levels, int base, int count,
                           int mbx, int mby, int bx, int by, int comp,
                           int cur_intra)
{
    int coded = 0, j;
    int ctx;
    for (j = 0; j < count; ++j)
        if (levels[base + j] != 0) coded = 1;
    if (cat == 0 || cat == 3)
        ctx = cab_cbf_ctx_mb(c, enc, cat, mbx, mby, comp, cur_intra);
    else if (cat == 4)
        ctx = cab_cbf_ctx_chroma_ac(c, enc, mbx, mby, bx, by, comp,
                                    cur_intra);
    else
        ctx = cab_cbf_ctx_luma(c, enc, cat, mbx, mby, bx, by,
                               cur_intra);
    cab_bin(c, ctx, coded);
    if (!coded) return 0;
    {
        int num_coeff = count;
        int last_sig = 0;
        int ngt1 = 0, neq1 = 0;
        for (j = 0; j < count; ++j)
            if (levels[base + j] != 0) last_sig = j;
        /* significant / last flags in scan order: the loop stops
         * after the position whose last flag is set (the final
         * list position is implicitly significant and carries
         * neither flag). */
        j = 0;
        while (j < num_coeff - 1) {
            int inc = cat == 3 ? (j < 2 ? j : 2) : j;
            int s = levels[base + j] != 0;
            cab_bin(c, 105 + cab_cat_off_sig[cat] + inc, s);
            if (s) {
                int last = j == last_sig;
                cab_bin(c, 166 + cab_cat_off_sig[cat] + inc, last);
                if (last) num_coeff = j + 1;
            }
            ++j;
        }
        /* Levels in reverse scan order; the context counters
         * accumulate the levels already written (clause 9.3.3.1.3). */
        for (j = num_coeff - 1; j >= 0; --j) {
            int32_t lv = levels[base + j];
            int a, v, ctx0, ctxn, p, i;
            if (lv == 0) continue;
            a = lv < 0 ? -lv : lv;
            v = a - 1; /* coeff_abs_level_minus1 */
            ctx0 = 227 + cab_cat_off_level[cat] +
                   (ngt1 != 0 ? 0 : (neq1 + 1 < 4 ? neq1 + 1 : 4));
            ctxn = 227 + cab_cat_off_level[cat] + 5 +
                   (ngt1 < 4 - (cat == 3 ? 1 : 0)
                        ? ngt1
                        : 4 - (cat == 3 ? 1 : 0));
            p = v < 14 ? v : 14;
            for (i = 0; i <= p; ++i) {
                if (i < p)
                    cab_bin(c, i == 0 ? ctx0 : ctxn, 1);
                else if (p < 14)
                    cab_bin(c, i == 0 ? ctx0 : ctxn, 0);
            }
            if (v >= 14) {
                /* EG0 suffix (bypass), clause 9.3.2.3. */
                int suf = v - 14, k = 0;
                for (;;) {
                    if (suf >= (1 << k)) {
                        cab_bypass(c, 1);
                        suf -= 1 << k;
                        k++;
                    } else {
                        int t;
                        cab_bypass(c, 0);
                        for (t = k - 1; t >= 0; --t)
                            cab_bypass(c, (suf >> t) & 1);
                        break;
                    }
                }
            }
            cab_bypass(c, lv < 0 ? 1 : 0); /* coeff_sign_flag */
            if (a == 1)
                neq1++;
            else
                ngt1++;
        }
    }
    return 1;
}

/* Record one committed macroblock in the CABAC neighbour arrays.
 * Only the write that lands in the stream calls this (never a
 * trial), so the arrays always describe the macroblocks a decoder
 * would have decoded so far. */
static void cab_commit_mb(RinMediaH264EncoderV1* enc, int mb_idx,
                          uint8_t flags, int cbp_luma, int cbp_chroma,
                          int cmode, int qpdelta, int mvdx, int mvdy)
{
    enc->cab_cbp[mb_idx] = (uint8_t)(cbp_luma | (cbp_chroma << 4));
    enc->cab_flags[mb_idx] = flags;
    enc->cab_cmode[mb_idx] = (uint8_t)cmode;
    enc->cab_qpdelta[mb_idx] = (int8_t)qpdelta;
    enc->cab_mvd[mb_idx * 2] = (int16_t)mvdx;
    enc->cab_mvd[mb_idx * 2 + 1] = (int16_t)mvdy;
}

/* --- bitstream phase --- */
static void h264_write_chroma_residual(RinMediaH264EncoderV1* enc,
                                       H264Writer* w, H264CabacEnc* cab,
                                       const H264ChromaPlan* plan, int mbx,
                                       int mby, int cur_intra,
                                       uint8_t* cdc_flags)
{
    int comp, i;
    *cdc_flags = 0;
    if (cab != NULL) {
        if (plan->cbp_chroma == 0) return;
        for (comp = 0; comp < 2; ++comp) {
            int f = cab_write_block(cab, enc, 3, plan->dc_levels[comp],
                                    0, 4, mbx, mby, 0, 0, comp,
                                    cur_intra);
            if (f)
                *cdc_flags |= comp == 0 ? H264_CAB_FLAG_CDC0
                                        : H264_CAB_FLAG_CDC1;
        }
        if (plan->cbp_chroma == 2) {
            for (comp = 0; comp < 2; ++comp)
                for (i = 0; i < 4; ++i)
                    cab_write_block(cab, enc, 4,
                                    plan->ac_levels[comp][i], 1, 15,
                                    mbx, mby, i & 1, i >> 1, comp,
                                    cur_intra);
        }
        return;
    }
    if (plan->cbp_chroma == 0) return;
    for (comp = 0; comp < 2; ++comp)
        h264_cavlc_block(w, plan->dc_levels[comp], 0, 4, 4, 1);
    if (plan->cbp_chroma == 2) {
        for (comp = 0; comp < 2; ++comp) {
            for (i = 0; i < 4; ++i) {
                int gx = mbx * 2 + (i & 1), gy = mby * 2 + (i >> 1);
                int nc = h264_nc(enc->nz_chroma +
                                     comp * (int)(enc->mb_width * 2) *
                                         (int)(enc->mb_height * 2),
                                 (int)(enc->mb_width * 2), gx, gy);
                h264_cavlc_block(w, plan->ac_levels[comp][i], 1, 15,
                                 h264_nc_class(nc), 0);
            }
        }
    }
}

/* Full 4x4 luma blocks (Intra_4x4 or inter residual), walked in
 * block-index order and gated by the 8x8 bits of cbp_luma. */
static void h264_write_luma_blocks_full(RinMediaH264EncoderV1* enc,
                                        H264Writer* w, H264CabacEnc* cab,
                                        const H264MbPlan* plan, int mbx,
                                        int mby, int cur_intra)
{
    int idx;
    for (idx = 0; idx < 16; ++idx) {
        int bx = h264_blk_bx(idx), by = h264_blk_by(idx);
        int gx, gy, nc;
        if ((plan->cbp_luma & (1 << ((by >> 1) * 2 + (bx >> 1)))) == 0)
            continue;
        if (cab != NULL) {
            cab_write_block(cab, enc, 2, plan->blk_levels[idx], 0, 16,
                            mbx, mby, bx, by, -1, cur_intra);
            continue;
        }
        gx = mbx * 4 + bx;
        gy = mby * 4 + by;
        nc = h264_nc(enc->nz_luma, (int)(enc->mb_width * 4), gx, gy);
        h264_cavlc_block(w, plan->blk_levels[idx], 0, 16,
                         h264_nc_class(nc), 0);
    }
}

static void h264_write_mb_i16(RinMediaH264EncoderV1* enc, H264Writer* w,
                              H264CabacEnc* cab, const H264MbPlan* plan,
                              int mbx, int mby, int p_slice, int chain_qp,
                              int commit)
{
    uint8_t cdc = 0;
    if (cab != NULL) {
        int dcf;
        cab->cur_cbp_luma = plan->cbp_luma;
        cab->cur_cbp_chroma = plan->chroma.cbp_chroma;
        if (p_slice && enc->b_cur_valid &&
            enc->b_cur_type == RIN_MEDIA_H264_PICTURE_B)
            cab_write_mb_type_b_intra(cab, enc, mbx, mby, 1,
                                      plan->i16_mode, plan->cbp_luma,
                                      plan->chroma.cbp_chroma);
        else if (p_slice)
            cab_write_mb_type_p(cab, enc, mbx, mby, 1, 1,
                                plan->i16_mode, plan->cbp_luma,
                                plan->chroma.cbp_chroma);
        else
            cab_write_mb_type_i(cab, enc, mbx, mby, 1, plan->i16_mode,
                                plan->cbp_luma, plan->chroma.cbp_chroma);
        cab_write_chroma_mode(cab, enc, mbx, mby, plan->chroma.mode);
        cab_write_qp_delta(cab, enc, mbx, mby, plan->qp - chain_qp);
        dcf = cab_write_block(cab, enc, 0, plan->dc_levels_scan, 0, 16,
                              mbx, mby, 0, 0, -1, 1);
        if (plan->cbp_luma != 0) {
            int idx;
            for (idx = 0; idx < 16; ++idx) {
                int bx = h264_blk_bx(idx), by = h264_blk_by(idx);
                int blk = by * 4 + bx;
                cab_write_block(cab, enc, 1, plan->ac_levels[blk], 1,
                                15, mbx, mby, bx, by, -1, 1);
            }
        }
        h264_write_chroma_residual(enc, w, cab, &plan->chroma, mbx, mby,
                                   1, &cdc);
        if (commit)
            cab_commit_mb(enc, mby * (int)enc->mb_width + mbx,
                          (uint8_t)(H264_CAB_FLAG_INTRA |
                                    H264_CAB_FLAG_I16 |
                                    H264_CAB_FLAG_QPD |
                                    (dcf ? H264_CAB_FLAG_DC : 0u) | cdc),
                          plan->cbp_luma, plan->chroma.cbp_chroma,
                          plan->chroma.mode, plan->qp - chain_qp, 0, 0);
        return;
    }
    {
        /* Intra_16x16 base: 1 in an I slice, 6 in a P slice,
         * 24 in a B slice (Tables 7-11 / 7-14). */
        uint32_t base = !p_slice ? 1u
                        : enc->b_cur_valid &&
                                  enc->b_cur_type ==
                                      RIN_MEDIA_H264_PICTURE_B
                              ? 24u
                              : 6u;
        uint32_t mb_type = base + (uint32_t)plan->i16_mode +
                           4u * (uint32_t)plan->chroma.cbp_chroma +
                           (plan->cbp_luma != 0 ? 12u : 0u);
        hw_ue(w, mb_type);
    }
    hw_ue(w, (uint32_t)plan->chroma.mode);
    /* mb_qp_delta is always present for Intra_16x16 (its DC block is
     * always coded), even when both coded block patterns are 0. It
     * moves the slice's running QP to this macroblock's QP. */
    hw_se(w, plan->qp - chain_qp);
    {
        int nc = h264_nc(enc->nz_luma, (int)(enc->mb_width * 4),
                         mbx * 4, mby * 4);
        h264_cavlc_block(w, plan->dc_levels_scan, 0, 16,
                         h264_nc_class(nc), 0);
    }
    if (plan->cbp_luma != 0) {
        int idx;
        for (idx = 0; idx < 16; ++idx) {
            int bx = h264_blk_bx(idx), by = h264_blk_by(idx);
            int blk = by * 4 + bx;
            int gx = mbx * 4 + bx, gy = mby * 4 + by;
            int nc = h264_nc(enc->nz_luma, (int)(enc->mb_width * 4),
                             gx, gy);
            h264_cavlc_block(w, plan->ac_levels[blk], 1, 15,
                             h264_nc_class(nc), 0);
        }
    }
    h264_write_chroma_residual(enc, w, NULL, &plan->chroma, mbx, mby, 1,
                               &cdc);
}

static void h264_write_mb_i4(RinMediaH264EncoderV1* enc, H264Writer* w,
                             H264CabacEnc* cab, const H264MbPlan* plan,
                             int mbx, int mby, int p_slice, int chain_qp,
                             int commit)
{
    int idx;
    uint8_t cdc = 0;
    int has_delta = plan->cbp_luma != 0 || plan->chroma.cbp_chroma != 0;
    if (cab != NULL) {
        cab->cur_cbp_luma = plan->cbp_luma;
        cab->cur_cbp_chroma = plan->chroma.cbp_chroma;
        if (p_slice && enc->b_cur_valid &&
            enc->b_cur_type == RIN_MEDIA_H264_PICTURE_B)
            cab_write_mb_type_b_intra(cab, enc, mbx, mby, 0, 0, 0, 0);
        else if (p_slice)
            cab_write_mb_type_p(cab, enc, mbx, mby, 1, 0, 0, 0, 0);
        else
            cab_write_mb_type_i(cab, enc, mbx, mby, 0, 0, 0, 0);
        for (idx = 0; idx < 16; ++idx) {
            int bx = h264_blk_bx(idx), by = h264_blk_by(idx);
            int mpm = h264_i4_mpm(enc, mbx * 4 + bx, mby * 4 + by);
            cab_write_i4_mode(cab, plan->i4_mode[idx], mpm);
        }
        cab_write_chroma_mode(cab, enc, mbx, mby, plan->chroma.mode);
        cab_write_cbp(cab, enc, mbx, mby, plan->cbp_luma,
                      plan->chroma.cbp_chroma);
        if (has_delta)
            cab_write_qp_delta(cab, enc, mbx, mby, plan->qp - chain_qp);
        h264_write_luma_blocks_full(enc, w, cab, plan, mbx, mby, 1);
        h264_write_chroma_residual(enc, w, cab, &plan->chroma, mbx,
                                   mby, 1, &cdc);
        if (commit)
            cab_commit_mb(enc, mby * (int)enc->mb_width + mbx,
                          (uint8_t)(H264_CAB_FLAG_INTRA |
                                    (has_delta ? H264_CAB_FLAG_QPD : 0u) |
                                    cdc),
                          plan->cbp_luma, plan->chroma.cbp_chroma,
                          plan->chroma.mode,
                          has_delta ? plan->qp - chain_qp : 0, 0, 0);
        return;
    }
    hw_ue(w, !p_slice ? 0u
             : enc->b_cur_valid &&
                       enc->b_cur_type == RIN_MEDIA_H264_PICTURE_B
                   ? 23u
                   : 5u); /* mb_type: Intra_4x4 */
    for (idx = 0; idx < 16; ++idx) {
        int bx = h264_blk_bx(idx), by = h264_blk_by(idx);
        int mpm = h264_i4_mpm(enc, mbx * 4 + bx, mby * 4 + by);
        int mode = plan->i4_mode[idx];
        if (mode == mpm) {
            hw_bits(w, 1u, 1); /* prev_intra4x4_pred_mode_flag */
        } else {
            hw_bits(w, 0u, 1);
            hw_bits(w, (uint32_t)(mode < mpm ? mode : mode - 1), 3);
        }
    }
    hw_ue(w, (uint32_t)plan->chroma.mode);
    hw_ue(w, h264_cbp_code(plan->cbp_luma |
                               (plan->chroma.cbp_chroma << 4),
                           1));
    /* mb_qp_delta is present exactly when the coded block pattern
     * is nonzero; when it is absent the decoder keeps the running
     * QP for this macroblock (which then has no residual, so the
     * quantiser it would use is unobservable) and the running QP
     * does not move. */
    if (has_delta)
        hw_se(w, plan->qp - chain_qp); /* mb_qp_delta */
    h264_write_luma_blocks_full(enc, w, NULL, plan, mbx, mby, 1);
    h264_write_chroma_residual(enc, w, NULL, &plan->chroma, mbx, mby, 1,
                               &cdc);
}

/* Adaptive quantization (macroblock-level)
 *
 * With aq_strength nonzero, each macroblock is coded at the
 * picture QP plus a per-macroblock offset derived from the
 * macroblock's local luma activity in the SOURCE picture (so the
 * map is a deterministic function of the input, computed once per
 * picture before its two encode passes):
 *
 *   activity(mb) = mean of the four 8x8 sub-block luma variances
 *                  of the macroblock, plus 1. The sub-block mean is
 *                  used instead of the whole-macroblock variance
 *                  so that a single strong edge crossing an
 *                  otherwise smooth macroblock does not mark the
 *                  whole block busy; the +1 keeps flat macroblocks
 *                  finite and bounds the ratio on flat pictures.
 *   raw(mb)      = strength * log2(activity(mb) / activity_avg),
 *                  strength = aq_strength / 1000, activity_avg the
 *                  picture mean of activity. Smooth macroblocks
 *                  (below-average activity) get a negative offset
 *                  (finer quantization, where the eye sees
 *                  banding and blocking first); busy ones get a
 *                  positive offset.
 *   offset(mb)   = clamp(round(raw(mb) - recenter), -6, +6), where
 *                  recenter = 6 * log2(mean of 2^(raw/6)) over the
 *                  picture. The recentering makes the offsets
 *                  neutral in the 2^(QP/6) quantiser-step domain
 *                  -- the domain the rate controller's complexity
 *                  model works in -- so AQ redistributes the
 *                  picture's bits between macroblocks without
 *                  systematically raising or lowering its total,
 *                  and the frame-level controller (which prices
 *                  pictures at the picture QP) stays calibrated.
 *
 * The macroblock QP is clamp(picture QP + offset, 0, 51). The
 * rate-control min_qp / max_qp bounds bind the PICTURE QP only:
 * they are documented frame-QP bounds, and clamping the offsets
 * into them would silently disable AQ exactly when the controller
 * rides a bound. The buffer model stays honest because the
 * offsets are step-neutral on average (above) and the controller
 * tracks actual emitted bits regardless.
 *
 * Offsets are bounded by +-6, and the running QP and a macroblock's
 * target QP are both always a picture QP plus such an offset (or
 * the picture QP itself), so every emitted mb_qp_delta lies in
 * [-12, +12] -- well inside the standard's [-26, +25] range for
 * the syntax element. Deblocking plays no part in any of this:
 * every slice this encoder writes disables the deblocking filter
 * (disable_deblocking_filter_idc = 1), so neither the encoder's
 * reconstruction nor a decoder's output of these streams depends
 * on per-macroblock QP through the filter. (The companion decoder
 * does implement the filter with per-macroblock QPs, for external
 * streams that enable it.) */
#define H264_AQ_OFFSET_LIMIT 6

static void h264_set_mb_qp(RinMediaH264EncoderV1* enc, int qp)
{
    enc->mb_qp = qp;
    enc->mb_qp_chroma = h264_chroma_qp[qp];
}

/* The QP macroblock mb_idx is planned at: the picture QP plus its
 * AQ offset, clamped to the legal range. With AQ off this is the
 * picture QP for every macroblock. */
static int h264_mb_target_qp(const RinMediaH264EncoderV1* enc,
                             int mb_idx)
{
    int qp = (int)enc->qp;
    if (enc->aq_offsets != NULL) {
        qp += enc->aq_offsets[mb_idx];
        if (qp < 0) qp = 0;
        if (qp > (int)RIN_MEDIA_H264_ENCODE_MAX_QP)
            qp = (int)RIN_MEDIA_H264_ENCODE_MAX_QP;
    }
    return qp;
}

/* The activity of one macroblock: the mean of its four 8x8
 * sub-block luma variances, plus 1 (see the AQ section comment).
 * The variance sums are integers below 2^29, so the double
 * arithmetic is exact. */
static double h264_aq_mb_activity(const H264Frame* frame, int mbx,
                                  int mby)
{
    double act = 0.0;
    int sx, sy;
    for (sy = 0; sy < 2; ++sy) {
        for (sx = 0; sx < 2; ++sx) {
            const int X = mbx * 16 + sx * 8, Y = mby * 16 + sy * 8;
            uint32_t sum = 0;
            uint64_t sumsq = 0;
            int x, y;
            for (y = 0; y < 8; ++y) {
                const uint8_t* row =
                    frame->y + (size_t)(Y + y) * frame->stride_y + X;
                for (x = 0; x < 8; ++x) {
                    sum += row[x];
                    sumsq += (uint64_t)row[x] * row[x];
                }
            }
            /* variance = E[x^2] - E[x]^2 over the 64 samples. */
            act += ((double)sumsq * 64.0 - (double)sum * (double)sum) /
                   4096.0;
        }
    }
    return act / 4.0 + 1.0;
}

/* Recompute the current picture's AQ offset map from the source
 * luma. Runs once per picture, before its two encode passes; the
 * result depends only on the source and the configured strength,
 * so both passes (and any retry of the picture) see the same map.
 * Activities are recomputed per pass over the macroblocks rather
 * than stored: the map itself holds only the final int8 offsets,
 * and the activity of a macroblock is a few hundred adds. */
static void h264_aq_compute_offsets(RinMediaH264EncoderV1* enc,
                                    const H264Frame* frame)
{
    const double strength = (double)enc->aq_strength / 1000.0;
    const int count = (int)(enc->mb_width * enc->mb_height);
    double act_avg = 0.0;
    double step_mean = 0.0;
    double recenter;
    int i;
    for (i = 0; i < count; ++i)
        act_avg += h264_aq_mb_activity(frame, i % (int)enc->mb_width,
                                       i / (int)enc->mb_width);
    act_avg /= (double)count;
    for (i = 0; i < count; ++i) {
        double act = h264_aq_mb_activity(frame,
                                         i % (int)enc->mb_width,
                                         i / (int)enc->mb_width);
        step_mean += pow(2.0,
                         strength * log2(act / act_avg) / 6.0);
    }
    step_mean /= (double)count;
    recenter = 6.0 * log2(step_mean);
    for (i = 0; i < count; ++i) {
        double act = h264_aq_mb_activity(frame,
                                         i % (int)enc->mb_width,
                                         i / (int)enc->mb_width);
        long off = lround(strength * log2(act / act_avg) - recenter);
        if (off > H264_AQ_OFFSET_LIMIT) off = H264_AQ_OFFSET_LIMIT;
        if (off < -H264_AQ_OFFSET_LIMIT) off = -H264_AQ_OFFSET_LIMIT;
        enc->aq_offsets[i] = (int8_t)off;
    }
}

/* The slice's running QP (the QP the decoder tracks, ITU-T H.264
 * 7.4.5 / 8.5.1) as a value threaded through the macroblock loop:
 * it starts at SliceQPy, and a macroblock moves it to its own QP
 * exactly when its syntax carries an mb_qp_delta -- always for
 * Intra_16x16, and for Intra_4x4 / P_L0_16x16 exactly when the
 * coded block pattern is nonzero. A macroblock that carries no
 * delta (P_Skip, or a coded block pattern of 0) leaves it where it
 * was; the decoder assigns such a macroblock the running QP. The
 * chain is a pure function of the macroblock sequence, so trial
 * encodes and the frame's counting pass compute the same deltas as
 * the storing pass; only the committed encode of each macroblock
 * advances the caller's copy. */

/* Encode one macroblock with the given luma path (plan + write).
 * chain_qp is the running QP before this macroblock; the return
 * value is the running QP after it. */
static int h264_encode_mb_as(RinMediaH264EncoderV1* enc, H264Writer* w,
                             H264CabacEnc* cab, const H264Frame* frame,
                             int mbx, int mby, int use_i4, int p_slice,
                             int chain_qp, int commit)
{
    H264MbPlan plan;
    int emitted;
    memset(&plan, 0, sizeof(plan));
    plan.is_inter = 0;
    plan.qp = (int)enc->mb_qp;
    if (use_i4)
        h264_mb_luma_i4_plan(enc, frame, mbx, mby, &plan);
    else
        h264_mb_luma_i16_plan(enc, frame, mbx, mby, &plan);
    h264_mb_chroma_plan(enc, frame, mbx, mby, &plan.chroma);
    if (use_i4)
        h264_write_mb_i4(enc, w, cab, &plan, mbx, mby, p_slice, chain_qp,
                         commit);
    else
        h264_write_mb_i16(enc, w, cab, &plan, mbx, mby, p_slice,
                          chain_qp, commit);
    enc->mb_kind[mby * (int)enc->mb_width + mbx] = 0u;
    /* Statistics describe the stored picture only: trial encodes and
     * the frame-level counting pass run with out == NULL. */
    if (w->out != NULL) {
        if (use_i4)
            enc->stat_mb_i4++;
        else
            enc->stat_mb_i16++;
    }
    emitted = !use_i4 || plan.cbp_luma != 0 ||
              plan.chroma.cbp_chroma != 0;
    return emitted ? plan.qp : chain_qp;
}

/* Encode one intra macroblock, applying the configured intra
 * policy. In AUTO the two luma paths are trial-encoded into
 * counting writers and the winner is chosen by SSE + lambda * bits
 * over the whole macroblock (chroma included, identical in both),
 * with lambda taken at this macroblock's own QP. Returns the
 * slice's running QP after this macroblock. */
static int h264_encode_mb_intra(RinMediaH264EncoderV1* enc, H264Writer* w,
                                H264CabacEnc* cab, const H264Frame* frame,
                                int mbx, int mby, int p_slice, int chain_qp,
                                int commit)
{
    const int target_qp =
        h264_mb_target_qp(enc, mby * (int)enc->mb_width + mbx);
    h264_set_mb_qp(enc, target_qp);
    if (enc->intra_mode == RIN_MEDIA_H264_INTRA_FORCE_16X16)
        return h264_encode_mb_as(enc, w, cab, frame, mbx, mby, 0,
                                 p_slice, chain_qp, commit);
    if (enc->intra_mode == RIN_MEDIA_H264_INTRA_FORCE_4X4)
        return h264_encode_mb_as(enc, w, cab, frame, mbx, mby, 1,
                                 p_slice, chain_qp, commit);
    {
        H264MbSnapshot snap;
        H264Writer cw;
        int64_t cost16, cost4;
        uint32_t saved_i16 = enc->stat_mb_i16, saved_i4 = enc->stat_mb_i4;
        h264_mb_snapshot_take(enc, &snap, mbx, mby);
        memset(&cw, 0, sizeof(cw));
        if (cab != NULL) {
            /* Trial: run the CABAC engine on a clone pointed at
             * the counting writer; the clone is discarded, so the
             * real engine and the neighbour arrays are untouched. */
            H264CabacEnc clone = *cab;
            clone.w = &cw;
            h264_encode_mb_as(enc, &cw, &clone, frame, mbx, mby, 0,
                              p_slice, chain_qp, 0);
        } else {
            h264_encode_mb_as(enc, &cw, NULL, frame, mbx, mby, 0,
                              p_slice, chain_qp, 0);
        }
        cost16 = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                                   h264_writer_bits(&cw), target_qp);
        h264_mb_snapshot_restore(enc, &snap, mbx, mby);
        memset(&cw, 0, sizeof(cw));
        if (cab != NULL) {
            H264CabacEnc clone = *cab;
            clone.w = &cw;
            h264_encode_mb_as(enc, &cw, &clone, frame, mbx, mby, 1,
                              p_slice, chain_qp, 0);
        } else {
            h264_encode_mb_as(enc, &cw, NULL, frame, mbx, mby, 1,
                              p_slice, chain_qp, 0);
        }
        cost4 = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                                  h264_writer_bits(&cw), target_qp);
        h264_mb_snapshot_restore(enc, &snap, mbx, mby);
        enc->stat_mb_i16 = saved_i16;
        enc->stat_mb_i4 = saved_i4;
        return h264_encode_mb_as(enc, w, cab, frame, mbx, mby,
                                 cost4 < cost16, p_slice, chain_qp,
                                 commit);
    }
}

/* --- inter (P picture) coding ------------------------------------
 * One reference picture: the previous reconstructed picture, kept in
 * the ref_* planes and swapped with the recon planes after every
 * successfully encoded picture. Motion compensation is quarter-pel
 * for luma (6-tap half-pel interpolation; quarter samples are the
 * rounded averages of the neighbouring half-grid samples, with the
 * diagonal half sample computed from unclipped horizontal tap sums,
 * exactly as the reference decoder forms them) and bilinear
 * eighth-pel for chroma. Deblocking stays disabled, so the decoder's
 * output is bit-exactly this reconstruction. */

static int h264_ref_sample(const uint8_t* ref, int stride, int w, int h,
                           int x, int y)
{
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > w - 1) x = w - 1;
    if (y > h - 1) y = h - 1;
    return ref[y * stride + x];
}

/* Unshifted horizontal 6-tap sum centred on integer (x, y). */
static int h264_tap6_raw(const uint8_t* ref, int stride, int w, int h,
                         int x, int y)
{
    return h264_ref_sample(ref, stride, w, h, x - 2, y) -
           5 * h264_ref_sample(ref, stride, w, h, x - 1, y) +
           20 * h264_ref_sample(ref, stride, w, h, x, y) +
           20 * h264_ref_sample(ref, stride, w, h, x + 1, y) -
           5 * h264_ref_sample(ref, stride, w, h, x + 2, y) +
           h264_ref_sample(ref, stride, w, h, x + 3, y);
}

static int h264_half_h(const uint8_t* ref, int stride, int w, int h,
                       int x, int y)
{
    return h264_clip_u8(
        h264_asr(h264_tap6_raw(ref, stride, w, h, x, y) + 16, 5));
}

static int h264_half_v(const uint8_t* ref, int stride, int w, int h,
                       int x, int y)
{
    int s = h264_ref_sample(ref, stride, w, h, x, y - 2) -
            5 * h264_ref_sample(ref, stride, w, h, x, y - 1) +
            20 * h264_ref_sample(ref, stride, w, h, x, y) +
            20 * h264_ref_sample(ref, stride, w, h, x, y + 1) -
            5 * h264_ref_sample(ref, stride, w, h, x, y + 2) +
            h264_ref_sample(ref, stride, w, h, x, y + 3);
    return h264_clip_u8(h264_asr(s + 16, 5));
}

/* Diagonal half sample at (x + 1/2, y + 1/2): vertical 6-tap over
 * the unshifted horizontal tap sums, (sum + 512) >> 10. */
static int h264_half_j(const uint8_t* ref, int stride, int w, int h,
                       int x, int y)
{
    int t0 = h264_tap6_raw(ref, stride, w, h, x, y - 2);
    int t1 = h264_tap6_raw(ref, stride, w, h, x, y - 1);
    int t2 = h264_tap6_raw(ref, stride, w, h, x, y);
    int t3 = h264_tap6_raw(ref, stride, w, h, x, y + 1);
    int t4 = h264_tap6_raw(ref, stride, w, h, x, y + 2);
    int t5 = h264_tap6_raw(ref, stride, w, h, x, y + 3);
    return h264_clip_u8(
        h264_asr(t0 - 5 * t1 + 20 * t2 + 20 * t3 - 5 * t4 + t5 + 512, 10));
}

/* One luma sample at quarter-pel position (qx, qy). */
static int h264_qpel_sample(const uint8_t* ref, int stride, int w, int h,
                            int qx, int qy)
{
    int x = qx >> 2, y = qy >> 2;
    int fx = qx & 3, fy = qy & 3;
    int g, b, hv, j, k, s;
    if (fx == 0 && fy == 0)
        return h264_ref_sample(ref, stride, w, h, x, y);
    g = h264_ref_sample(ref, stride, w, h, x, y);
    b = h264_half_h(ref, stride, w, h, x, y);
    hv = h264_half_v(ref, stride, w, h, x, y);
    switch ((fy << 2) | fx) {
    case 1: return (g + b + 1) >> 1;
    case 2: return b;
    case 3: return (b + h264_ref_sample(ref, stride, w, h, x + 1, y) + 1) >> 1;
    case 4: return (g + hv + 1) >> 1;
    case 8: return hv;
    case 12: return (hv + h264_ref_sample(ref, stride, w, h, x, y + 1) + 1) >> 1;
    default: break;
    }
    j = h264_half_j(ref, stride, w, h, x, y);
    k = h264_half_v(ref, stride, w, h, x + 1, y);
    s = h264_half_h(ref, stride, w, h, x, y + 1);
    switch ((fy << 2) | fx) {
    case 5: return (b + hv + 1) >> 1;
    case 6: return (b + j + 1) >> 1;
    case 7: return (b + k + 1) >> 1;
    case 9: return (hv + j + 1) >> 1;
    case 10: return j;
    case 11: return (j + k + 1) >> 1;
    case 13: return (s + hv + 1) >> 1;
    case 14: return (s + j + 1) >> 1;
    default: return (s + k + 1) >> 1; /* (3,3) */
    }
}

/* Motion-compensated prediction of one macroblock (luma 16x16 into
 * pred, chroma 8x8 per component into pred_u / pred_v) from the
 * reference planes at quarter-pel vector (mvx, mvy). */
static void h264_mc_mb(const RinMediaH264EncoderV1* enc, int mbx, int mby,
                       int mvx, int mvy, uint8_t* pred, uint8_t* pred_u,
                       uint8_t* pred_v)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int w = (int)enc->width, h = (int)enc->height;
    int dx, dy, comp;
    for (dy = 0; dy < 16; ++dy)
        for (dx = 0; dx < 16; ++dx)
            pred[dy * 16 + dx] = (uint8_t)h264_qpel_sample(
                enc->ref_y, w, w, h, (x0 + dx) * 4 + mvx,
                (y0 + dy) * 4 + mvy);
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* ref = comp == 0 ? enc->ref_u : enc->ref_v;
        uint8_t* dst = comp == 0 ? pred_u : pred_v;
        const int cw = w / 2, ch = h / 2;
        for (dy = 0; dy < 8; ++dy) {
            for (dx = 0; dx < 8; ++dx) {
                /* The luma quarter-pel value is the chroma
                 * eighth-pel offset on the half-resolution grid. */
                int ex = (x0 / 2 + dx) * 8 + mvx;
                int ey = (y0 / 2 + dy) * 8 + mvy;
                int ix = ex >> 3, iy = ey >> 3;
                int fx = ex & 7, fy = ey & 7;
                int s00 = h264_ref_sample(ref, cw, cw, ch, ix, iy);
                int s01 = h264_ref_sample(ref, cw, cw, ch, ix + 1, iy);
                int s10 = h264_ref_sample(ref, cw, cw, ch, ix, iy + 1);
                int s11 = h264_ref_sample(ref, cw, cw, ch, ix + 1, iy + 1);
                dst[dy * 8 + dx] = (uint8_t)h264_asr(
                    (8 - fx) * (8 - fy) * s00 + fx * (8 - fy) * s01 +
                        (8 - fx) * fy * s10 + fx * fy * s11 + 32,
                    6);
            }
        }
    }
}

/* Neighbour motion information for prediction: kind 0 (intra) counts
 * as reference -1 with a zero vector, kinds 1 (inter) and 2 (skip)
 * as reference 0 with their stored vector. */
static void h264_mv_neighbour(const RinMediaH264EncoderV1* enc, int mbx,
                              int mby, int* ref, int* mvx, int* mvy)
{
    int idx = mby * (int)enc->mb_width + mbx;
    if (enc->mb_kind[idx] == 0u) {
        *ref = -1;
        *mvx = 0;
        *mvy = 0;
    } else {
        *ref = 0;
        *mvx = enc->mb_mv[idx * 2];
        *mvy = enc->mb_mv[idx * 2 + 1];
    }
}

static int h264_mid3(int a, int b, int c)
{
    /* Componentwise median of the three predictors (sorting
     * network). */
    if (a > b) { int t = a; a = b; b = t; }
    if (b > c) { int t = b; b = c; c = t; }
    if (a > b) { int t = a; a = b; b = t; }
    return b;
}

/* Median motion vector predictor for a P_L0_16x16 macroblock with
 * reference 0 (the only reference in this subset): the median of
 * the left / top / top-right neighbours (top-left when top-right is
 * outside the picture), with the single-match rule when exactly one
 * neighbour uses reference 0. */
static void h264_mvp(const RinMediaH264EncoderV1* enc, int mbx, int mby,
                     int* out_x, int* out_y)
{
    int ra = -1, rb = -1, rc = -1;
    int ax = 0, ay = 0, bx = 0, by = 0, cx = 0, cy = 0;
    int matches;
    if (mbx > 0) h264_mv_neighbour(enc, mbx - 1, mby, &ra, &ax, &ay);
    if (mby > 0) h264_mv_neighbour(enc, mbx, mby - 1, &rb, &bx, &by);
    if (mby > 0 && mbx + 1 < (int)enc->mb_width)
        h264_mv_neighbour(enc, mbx + 1, mby - 1, &rc, &cx, &cy);
    else if (mby > 0 && mbx > 0)
        h264_mv_neighbour(enc, mbx - 1, mby - 1, &rc, &cx, &cy);
    matches = (ra == 0) + (rb == 0) + (rc == 0);
    if (matches == 1) {
        if (ra == 0) { *out_x = ax; *out_y = ay; }
        else if (rb == 0) { *out_x = bx; *out_y = by; }
        else { *out_x = cx; *out_y = cy; }
        return;
    }
    *out_x = h264_mid3(ax, bx, cx);
    *out_y = h264_mid3(ay, by, cy);
}

/* The P_Skip vector derivation: (0,0) when the left or top neighbour
 * is outside the picture or is an inter macroblock whose vector is
 * (0,0) with reference 0; otherwise the median predictor. */
static void h264_skip_mv(const RinMediaH264EncoderV1* enc, int mbx, int mby,
                         int* out_x, int* out_y)
{
    int ref, vx, vy;
    *out_x = 0;
    *out_y = 0;
    if (mbx == 0 || mby == 0) return;
    h264_mv_neighbour(enc, mbx - 1, mby, &ref, &vx, &vy);
    if (ref == 0 && vx == 0 && vy == 0) return;
    h264_mv_neighbour(enc, mbx, mby - 1, &ref, &vx, &vy);
    if (ref == 0 && vx == 0 && vy == 0) return;
    h264_mvp(enc, mbx, mby, out_x, out_y);
}

/* Bit length of the se(v) codeNum for a signed delta. */
static int h264_se_bits(int v)
{
    uint32_t code_num = v <= 0 ? (uint32_t)(-2 * v) : (uint32_t)(2 * v - 1);
    uint32_t n = code_num + 1u;
    int bits = 0;
    while (n != 0u) { bits++; n >>= 1; }
    return 2 * bits - 1;
}

/* SAD of the motion-compensated prediction at (mvx, mvy) against the
 * source macroblock (luma + both chroma planes). */
static int64_t h264_mb_sad_mc(const RinMediaH264EncoderV1* enc,
                              const H264Frame* frame, int mbx, int mby,
                              int mvx, int mvy)
{
    uint8_t pred[256], pred_u[64], pred_v[64];
    const int x0 = mbx * 16, y0 = mby * 16;
    int64_t sad = 0;
    int x, y, comp;
    h264_mc_mb(enc, mbx, mby, mvx, mvy, pred, pred_u, pred_v);
    for (y = 0; y < 16; ++y)
        for (x = 0; x < 16; ++x) {
            int d = (int)frame->y[(y0 + y) * (int)frame->stride_y + x0 + x] -
                    pred[y * 16 + x];
            sad += d < 0 ? -d : d;
        }
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* src = comp == 0 ? frame->u : frame->v;
        const uint8_t* pr = comp == 0 ? pred_u : pred_v;
        size_t stride = comp == 0 ? frame->stride_u : frame->stride_v;
        for (y = 0; y < 8; ++y)
            for (x = 0; x < 8; ++x) {
                int d = (int)src[(y0 / 2 + y) * (int)stride + x0 / 2 + x] -
                        pr[y * 8 + x];
                sad += d < 0 ? -d : d;
            }
    }
    return sad;
}

/* Motion estimation: three-step integer search (steps 4, 2, 1 over
 * a +/-16 pixel window, seeded by (0,0) and the predictor), then
 * half-pel and quarter-pel refinement. Cost is SAD plus lambda
 * times the mvd bit count, so vectors near the predictor win ties. */
static void h264_motion_estimate(const RinMediaH264EncoderV1* enc,
                                 const H264Frame* frame, int mbx, int mby,
                                 int mvpx, int mvpy, int* out_x, int* out_y)
{
    const int64_t lambda = h264_lambda_q10((int)enc->mb_qp) >> 10;
    int best_x = 0, best_y = 0;
    int64_t best_cost = -1;
    int step, dx, dy;
    static const int seeds[2][2] = {{0, 0}, {0, 0}};
    int seed_x[2], seed_y[2];
    seed_x[0] = seeds[0][0];
    seed_y[0] = seeds[0][1];
    seed_x[1] = mvpx;
    seed_y[1] = mvpy;
    for (step = 0; step < 2; ++step) {
        int vx = seed_x[step], vy = seed_y[step];
        int64_t c;
        if (vx < -64) vx = -64;
        if (vx > 64) vx = 64;
        if (vy < -64) vy = -64;
        if (vy > 64) vy = 64;
        vx &= ~3;
        vy &= ~3;
        c = h264_mb_sad_mc(enc, frame, mbx, mby, vx, vy) +
            lambda * (h264_se_bits(vx - mvpx) + h264_se_bits(vy - mvpy));
        if (best_cost < 0 || c < best_cost) {
            best_cost = c;
            best_x = vx;
            best_y = vy;
        }
    }
    for (step = 4; step >= 1; step >>= 1) {
        int cx = best_x, cy = best_y;
        for (dy = -1; dy <= 1; ++dy) {
            for (dx = -1; dx <= 1; ++dx) {
                int vx, vy;
                int64_t c;
                if (dx == 0 && dy == 0) continue;
                vx = cx + dx * step * 4;
                vy = cy + dy * step * 4;
                if (vx < -64 || vx > 64 || vy < -64 || vy > 64) continue;
                c = h264_mb_sad_mc(enc, frame, mbx, mby, vx, vy) +
                    lambda * (h264_se_bits(vx - mvpx) +
                              h264_se_bits(vy - mvpy));
                if (c < best_cost) {
                    best_cost = c;
                    best_x = vx;
                    best_y = vy;
                }
            }
        }
    }
    for (step = 2; step >= 1; step >>= 1) {
        int cx = best_x, cy = best_y;
        for (dy = -1; dy <= 1; ++dy) {
            for (dx = -1; dx <= 1; ++dx) {
                int vx, vy;
                int64_t c;
                if (dx == 0 && dy == 0) continue;
                vx = cx + dx * step;
                vy = cy + dy * step;
                if (vx < -66 || vx > 66 || vy < -66 || vy > 66) continue;
                c = h264_mb_sad_mc(enc, frame, mbx, mby, vx, vy) +
                    lambda * (h264_se_bits(vx - mvpx) +
                              h264_se_bits(vy - mvpy));
                if (c < best_cost) {
                    best_cost = c;
                    best_x = vx;
                    best_y = vy;
                }
            }
        }
    }
    *out_x = best_x;
    *out_y = best_y;
}

/* Quantize and reconstruct the inter residual of one macroblock
 * from ready prediction buffers (luma 16x16, chroma 8x8 per
 * component), filling the plan's block levels, the coefficient
 * counts and the reconstruction. Returns 1 when every coded
 * level is zero. Shared by the single-vector plan below and the
 * partition plan (slice 34), which differ only in how the
 * prediction buffers are formed. */
static int h264_inter_residual(RinMediaH264EncoderV1* enc,
                               const H264Frame* frame, int mbx, int mby,
                               const uint8_t* pred, const uint8_t* pred_u,
                               const uint8_t* pred_v, H264MbPlan* plan)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int qp = (int)enc->mb_qp;
    const int qpc = (int)enc->mb_qp_chroma;
    const int gw = (int)(enc->mb_width * 4u);
    int idx, comp, i, all_zero = 1;
    for (idx = 0; idx < 16; ++idx) {
        const int bx = h264_blk_bx(idx), by = h264_blk_by(idx);
        const int X = x0 + bx * 4, Y = y0 + by * 4;
        int32_t residual[16], dq[16];
        int x, y, nz = 0;
        for (y = 0; y < 4; ++y)
            for (x = 0; x < 4; ++x)
                residual[y * 4 + x] =
                    (int32_t)frame->y[(Y + y) * (int)frame->stride_y + X + x] -
                    pred[(by * 4 + y) * 16 + bx * 4 + x];
        h264_quant_block_full(residual, qp, plan->blk_levels[idx], dq);
        h264_inv_transform(dq);
        for (y = 0; y < 4; ++y)
            for (x = 0; x < 4; ++x)
                enc->recon_y[(Y + y) * (int)enc->width + X + x] =
                    (uint8_t)h264_clip_u8(
                        pred[(by * 4 + y) * 16 + bx * 4 + x] +
                        dq[y * 4 + x]);
        for (i = 0; i < 16; ++i)
            if (plan->blk_levels[idx][i] != 0) nz++;
        enc->nz_luma[(mby * 4 + by) * gw + mbx * 4 + bx] = (uint8_t)nz;
        if (nz > 0) {
            plan->cbp_luma |= 1 << ((by >> 1) * 2 + (bx >> 1));
            all_zero = 0;
        }
    }
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* src = comp == 0 ? frame->u : frame->v;
        uint8_t* rec = comp == 0 ? enc->recon_u : enc->recon_v;
        const uint8_t* cpred = comp == 0 ? pred_u : pred_v;
        size_t stride = comp == 0 ? frame->stride_u : frame->stride_v;
        int32_t c_dc_raw[4];
        int32_t c_recon_res[4][16];
        int bx, by;
        for (by = 0; by < 2; ++by) {
            for (bx = 0; bx < 2; ++bx) {
                int blk = by * 2 + bx;
                int32_t residual[16];
                int x, y;
                for (y = 0; y < 4; ++y)
                    for (x = 0; x < 4; ++x)
                        residual[y * 4 + x] =
                            (int32_t)src[(y0 / 2 + by * 4 + y) *
                                             (int)stride +
                                         x0 / 2 + bx * 4 + x] -
                            cpred[(by * 4 + y) * 8 + bx * 4 + x];
                h264_quant_block(residual, qpc, &c_dc_raw[blk],
                                 plan->chroma.ac_levels[comp][blk],
                                 c_recon_res[blk]);
            }
        }
        {
            int32_t a = c_dc_raw[0], b = c_dc_raw[1];
            int32_t c = c_dc_raw[2], d = c_dc_raw[3];
            int32_t had[4], dq[4];
            had[0] = a + b + c + d;
            had[1] = a - b + c - d;
            had[2] = a + b - c - d;
            had[3] = a - b - c + d;
            for (i = 0; i < 4; ++i) {
                int32_t level = h264_quant(h264_round_div2(had[i]), qpc, 0, 1);
                plan->chroma.dc_levels[comp][i] = level;
                dq[i] = h264_dequant(level, qpc, 0, 1);
                if (level != 0) all_zero = 0;
            }
            {
                int32_t ra = dq[0], rb = dq[1], rc = dq[2], rd = dq[3];
                int32_t rec_dc[4];
                rec_dc[0] = ra + rb + rc + rd;
                rec_dc[1] = ra - rb + rc - rd;
                rec_dc[2] = ra + rb - rc - rd;
                rec_dc[3] = ra - rb - rc + rd;
                for (i = 0; i < 4; ++i)
                    rec_dc[i] = h264_asr(rec_dc[i] + 1, 1);
                for (by = 0; by < 2; ++by) {
                    for (bx = 0; bx < 2; ++bx) {
                        int blk = by * 2 + bx;
                        int x, y, nz = 0;
                        c_recon_res[blk][0] = rec_dc[blk];
                        h264_inv_transform(c_recon_res[blk]);
                        for (y = 0; y < 4; ++y)
                            for (x = 0; x < 4; ++x)
                                rec[(y0 / 2 + by * 4 + y) *
                                        (int)(enc->width / 2) +
                                    x0 / 2 + bx * 4 + x] =
                                    (uint8_t)h264_clip_u8(
                                        cpred[(by * 4 + y) * 8 + bx * 4 + x] +
                                        c_recon_res[blk][y * 4 + x]);
                        for (i = 1; i < 16; ++i)
                            if (plan->chroma.ac_levels[comp][blk][i] != 0)
                                nz++;
                        enc->nz_chroma[comp * (int)(enc->mb_width * 2) *
                                           (int)(enc->mb_height * 2) +
                                       (mby * 2 + by) *
                                           (int)(enc->mb_width * 2) +
                                       mbx * 2 + bx] = (uint8_t)nz;
                        if (nz > 0) all_zero = 0;
                    }
                }
            }
        }
    }
    for (comp = 0; comp < 2; ++comp) {
        int k;
        for (k = 0; k < 4; ++k)
            if (plan->chroma.dc_levels[comp][k] != 0 &&
                plan->chroma.cbp_chroma == 0)
                plan->chroma.cbp_chroma = 1;
        for (k = 0; k < 4; ++k) {
            int j;
            for (j = 1; j < 16; ++j)
                if (plan->chroma.ac_levels[comp][k][j] != 0)
                    plan->chroma.cbp_chroma = 2;
        }
    }
    return all_zero;
}

/* Plan an inter macroblock at the given vector: motion-compensated
 * prediction, full-block quantization of the residual, and
 * reconstruction, for luma and (via the shared chroma residual
 * shape) chroma. Returns 1 when every coded level is zero (the
 * macroblock is then a P_Skip candidate at this vector). */
static int h264_mb_inter_plan(RinMediaH264EncoderV1* enc,
                              const H264Frame* frame, int mbx, int mby,
                              int mvx, int mvy, H264MbPlan* plan)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int qp = (int)enc->mb_qp;
    const int qpc = (int)enc->mb_qp_chroma;
    const int gw = (int)(enc->mb_width * 4u);
    uint8_t pred[256], pred_u[64], pred_v[64];
    int all_zero;
    plan->is_inter = 1;
    plan->is_i4 = 0;
    plan->qp = qp;
    plan->mvx = mvx;
    plan->mvy = mvy;
    plan->cbp_luma = 0;
    plan->chroma.mode = 0;
    plan->chroma.cbp_chroma = 0;
    h264_mc_mb(enc, mbx, mby, mvx, mvy, pred, pred_u, pred_v);
    all_zero = h264_inter_residual(enc, frame, mbx, mby, pred,
                                     pred_u, pred_v, plan);
    {
        int idx_mb = mby * (int)enc->mb_width + mbx;
        int i;
        enc->mb_kind[idx_mb] = 1u;
        enc->mb_mv[idx_mb * 2] = (int16_t)mvx;
        enc->mb_mv[idx_mb * 2 + 1] = (int16_t)mvy;
        for (i = 0; i < 16; ++i) {
            int bx = i & 3, by = i >> 2;
            enc->i4_modes[(mby * 4 + by) * gw + mbx * 4 + bx] = 0xffu;
        }
    }
    return all_zero;
}

/* Write one P_L0_16x16 macroblock (mb_type 0, no ref_idx: the PPS
 * keeps one active reference and the slice does not override it). */
static void h264_write_mb_inter(RinMediaH264EncoderV1* enc, H264Writer* w,
                                H264CabacEnc* cab, const H264MbPlan* plan,
                                int mbx, int mby, int chain_qp, int commit)
{
    int mvpx, mvpy;
    uint8_t cdc = 0;
    int has_delta = plan->cbp_luma != 0 || plan->chroma.cbp_chroma != 0;
    h264_mvp(enc, mbx, mby, &mvpx, &mvpy);
    if (cab != NULL) {
        cab->cur_cbp_luma = plan->cbp_luma;
        cab->cur_cbp_chroma = plan->chroma.cbp_chroma;
        cab_write_mb_type_p(cab, enc, mbx, mby, 0, 0, 0, 0, 0);
        cab_write_mvd(cab, enc, mbx, mby, 0, plan->mvx - mvpx);
        cab_write_mvd(cab, enc, mbx, mby, 1, plan->mvy - mvpy);
        cab_write_cbp(cab, enc, mbx, mby, plan->cbp_luma,
                      plan->chroma.cbp_chroma);
        if (has_delta)
            cab_write_qp_delta(cab, enc, mbx, mby, plan->qp - chain_qp);
        h264_write_luma_blocks_full(enc, w, cab, plan, mbx, mby, 0);
        h264_write_chroma_residual(enc, w, cab, &plan->chroma, mbx,
                                   mby, 0, &cdc);
        if (commit)
            cab_commit_mb(enc, mby * (int)enc->mb_width + mbx,
                          (uint8_t)((has_delta ? H264_CAB_FLAG_QPD : 0u) |
                                    cdc),
                          plan->cbp_luma, plan->chroma.cbp_chroma, 0,
                          has_delta ? plan->qp - chain_qp : 0,
                          plan->mvx - mvpx, plan->mvy - mvpy);
        return;
    }
    hw_ue(w, 0u); /* mb_type: P_L0_16x16 */
    hw_se(w, plan->mvx - mvpx);
    hw_se(w, plan->mvy - mvpy);
    hw_ue(w, h264_cbp_code(plan->cbp_luma |
                               (plan->chroma.cbp_chroma << 4),
                           0));
    /* mb_qp_delta, under the same presence rule as Intra_4x4. */
    if (has_delta)
        hw_se(w, plan->qp - chain_qp); /* mb_qp_delta */
    h264_write_luma_blocks_full(enc, w, NULL, plan, mbx, mby, 0);
    h264_write_chroma_residual(enc, w, NULL, &plan->chroma, mbx, mby, 0,
                               &cdc);
}

/* ==================================================================
 * Slice 34: sub-16x16 P partitions and multiple reference frames
 * (encoder side). Everything in this section runs only when the
 * config engages the features (sub_partitions != 0 or the resolved
 * max_ref_frames > 1); with both at their defaults the original
 * code paths above run unchanged and the output is bit-identical.
 *
 * Partition geometry follows clause 8.4.1: a P macroblock is one
 * of P_L0_16x16, P_L0_16x8, P_L0_8x16, P_8x8 (sub-partitions
 * 8x8 / 8x4 / 4x8 / 4x4) or P_8x8ref0 (the P_8x8 shape with every
 * sub-partition on reference 0, which carries no ref_idx
 * syntax). Motion state lives on the per-4x4-block grids
 * (part_mv / part_ref / part_mvd); the neighbour derivation
 * reads blocks in coding order exactly as the standard's
 * derivation does, so the plan that fills the grids leaf by leaf
 * and the writers that price contexts from them always agree.
 * P_Skip stays what the standard defines it to be: a 16x16
 * single-vector decision (reference 0, the skip-derived vector,
 * no residual), evaluated before the partition modes.
 * ================================================================== */

/* Enumerate the leaves of one partition mode into pp (positions
 * and sizes in 4x4-block units, macroblock relative). */
static void h264_part_leaves(int mode, const int sub_type[4],
                             H264PartPlan* pp)
{
    int n = 0, s, k;
    pp->mode = mode;
    for (s = 0; s < 4; ++s) pp->sub_type[s] = sub_type[s];
    switch (mode) {
    case 0:
        pp->leaf_bx[0] = 0; pp->leaf_by[0] = 0;
        pp->leaf_bw[0] = 4; pp->leaf_bh[0] = 4;
        pp->leaf_sub[0] = 0;
        n = 1;
        break;
    case 1:
        for (k = 0; k < 2; ++k) {
            pp->leaf_bx[k] = 0; pp->leaf_by[k] = 2 * k;
            pp->leaf_bw[k] = 4; pp->leaf_bh[k] = 2;
            pp->leaf_sub[k] = k;
        }
        n = 2;
        break;
    case 2:
        for (k = 0; k < 2; ++k) {
            pp->leaf_bx[k] = 2 * k; pp->leaf_by[k] = 0;
            pp->leaf_bw[k] = 2; pp->leaf_bh[k] = 4;
            pp->leaf_sub[k] = k;
        }
        n = 2;
        break;
    default:
        for (s = 0; s < 4; ++s) {
            int sx = 2 * (s & 1), sy = 2 * (s >> 1);
            switch (sub_type[s]) {
            case 0:
                pp->leaf_bx[n] = sx; pp->leaf_by[n] = sy;
                pp->leaf_bw[n] = 2; pp->leaf_bh[n] = 2;
                pp->leaf_sub[n] = s; ++n;
                break;
            case 1:
                for (k = 0; k < 2; ++k) {
                    pp->leaf_bx[n] = sx; pp->leaf_by[n] = sy + k;
                    pp->leaf_bw[n] = 2; pp->leaf_bh[n] = 1;
                    pp->leaf_sub[n] = s; ++n;
                }
                break;
            case 2:
                for (k = 0; k < 2; ++k) {
                    pp->leaf_bx[n] = sx + k; pp->leaf_by[n] = sy;
                    pp->leaf_bw[n] = 1; pp->leaf_bh[n] = 2;
                    pp->leaf_sub[n] = s; ++n;
                }
                break;
            default:
                for (k = 0; k < 4; ++k) {
                    pp->leaf_bx[n] = sx + (k & 1);
                    pp->leaf_by[n] = sy + (k >> 1);
                    pp->leaf_bw[n] = 1; pp->leaf_bh[n] = 1;
                    pp->leaf_sub[n] = s; ++n;
                }
                break;
            }
        }
        break;
    }
    pp->nleaf = n;
}

/* Motion state of the 4x4 block at picture block coordinates
 * (gx, gy): 0 when the block is outside the picture; otherwise
 * its reference (-1 for intra blocks, whose vector reads as 0)
 * and its vector. Only blocks earlier in coding order are ever
 * consulted, so no stale state is read. */
static int h264_part_neighbour_g(const RinMediaH264EncoderV1* enc,
                                 const int8_t* refg, const int16_t* mvg,
                                 int gx, int gy, int* ref, int* mvx,
                                 int* mvy)
{
    size_t gi;
    if (gx < 0 || gy < 0 || gx >= (int)(enc->mb_width * 4u) ||
        gy >= (int)(enc->mb_height * 4u))
        return 0;
    gi = (size_t)gy * (enc->mb_width * 4u) + (size_t)gx;
    *ref = refg[gi];
    if (*ref < 0) {
        *mvx = 0;
        *mvy = 0;
    } else {
        *mvx = mvg[gi * 2u];
        *mvy = mvg[gi * 2u + 1u];
    }
    return 1;
}

static int h264_part_neighbour(const RinMediaH264EncoderV1* enc, int gx,
                               int gy, int* ref, int* mvx, int* mvy)
{
    return h264_part_neighbour_g(enc, enc->part_ref, enc->part_mv, gx,
                                 gy, ref, mvx, mvy);
}

/* Motion vector prediction for one partition (clause 8.4.1.3):
 * neighbours A (left), B (above), C (above right, with D --
 * above left -- substituted when C is outside the picture). The
 * directional special cases of clause 8.4.1.3.2 apply to the
 * 16x8 and 8x16 shapes; otherwise exactly one neighbour sharing
 * the partition's reference supplies the predictor, and failing
 * that the componentwise median of A, B, C. (px, py) is the
 * partition's first block in picture block coordinates, (pw, ph)
 * its size in blocks. */
static void h264_part_mvp_g(const RinMediaH264EncoderV1* enc,
                            const int8_t* refg, const int16_t* mvg,
                            int px, int py, int pw, int ph, int ref,
                            int* out_x, int* out_y)
{
    int ra = -1, rb = -1, rc = -1;
    int ax = 0, ay = 0, bx = 0, by = 0, cx = 0, cy = 0;
    int matches;
    {
        int aok = h264_part_neighbour_g(enc, refg, mvg, px - 1, py, &ra, &ax, &ay);
        int bok = h264_part_neighbour_g(enc, refg, mvg, px, py - 1, &rb, &bx, &by);
        if (!aok) ra = -1;
        if (!bok) rb = -1;
        /* When B is not available (the partition is in the top
         * macroblock row), B takes A's motion vector and
         * reference index (clause 8.4.1.3.1; mirrors the
         * decoder, verified against x264 streams). */
        if (!bok && aok) {
            rb = ra;
            bx = ax;
            by = ay;
        }
    }
    {
        /* C (above right) is unavailable when it lies in a
         * macroblock that comes later in raster order than the
         * current one (the macroblock to the right on the same
         * row, whose grid entries still hold the previous
         * picture's data), or in the same macroblock at a 4x4
         * scan position not yet coded (it can point into a later
         * sub-block of this macroblock, e.g. from the bottom
         * leaf of an 8x4 pair); D (above left) substitutes
         * (clause 8.4.1.2's neighbour derivation; the same
         * scan-availability rule the intra path applies to its
         * top-right sample). */
        int ok = h264_part_neighbour_g(enc, refg, mvg, px + pw, py - 1, &rc, &cx,
                                     &cy);
        if (ok) {
            int cmb_x = px / 4, cmb_y = py / 4;
            int xmb = (px + pw) / 4, ymb = (py - 1) / 4;
            if ((ymb == cmb_y && xmb > cmb_x) ||
                (xmb == cmb_x && ymb == cmb_y &&
                 h264_blk_idx((px + pw) & 3, (py - 1) & 3) >=
                     h264_blk_idx(px & 3, py & 3)))
                ok = 0;
        }
        if (!ok) {
            if (!h264_part_neighbour_g(enc, refg, mvg, px - 1, py - 1, &rc, &cx,
                                     &cy)) {
                rc = -1;
                cx = 0;
                cy = 0;
            }
        }
    }
    if (pw == 4 && ph == 2) {
        /* 16x8: the top partition predicts from B when B shares
         * its reference; the bottom one from A. */
        if ((py & 3) == 0) {
            if (rb == ref) { *out_x = bx; *out_y = by; return; }
        } else {
            if (ra == ref) { *out_x = ax; *out_y = ay; return; }
        }
    } else if (pw == 2 && ph == 4) {
        /* 8x16: the left partition predicts from A when A shares
         * its reference; the right one from C. */
        if ((px & 3) == 0) {
            if (ra == ref) { *out_x = ax; *out_y = ay; return; }
        } else {
            if (rc == ref) { *out_x = cx; *out_y = cy; return; }
        }
    }
    matches = (ra == ref) + (rb == ref) + (rc == ref);
    if (matches == 1) {
        if (ra == ref) { *out_x = ax; *out_y = ay; }
        else if (rb == ref) { *out_x = bx; *out_y = by; }
        else { *out_x = cx; *out_y = cy; }
        return;
    }
    *out_x = h264_mid3(ax, bx, cx);
    *out_y = h264_mid3(ay, by, cy);
}

static void h264_part_mvp(const RinMediaH264EncoderV1* enc, int px,
                          int py, int pw, int ph, int ref, int* out_x,
                          int* out_y)
{
    h264_part_mvp_g(enc, enc->part_ref, enc->part_mv, px, py, pw, ph,
                    ref, out_x, out_y);
}

/* The P_Skip vector derivation on the partition grids (clause
 * 8.4.1.1): (0,0) when A or B is unavailable or is an inter
 * partition with reference 0 and a zero vector; otherwise the
 * 16x16 predictor for reference 0. */
static void h264_part_skip_mv(const RinMediaH264EncoderV1* enc, int mbx,
                              int mby, int* out_x, int* out_y)
{
    int ra, rb, ax, ay, bx, by;
    *out_x = 0;
    *out_y = 0;
    if (!h264_part_neighbour(enc, mbx * 4 - 1, mby * 4, &ra, &ax, &ay))
        return;
    if (ra == 0 && ax == 0 && ay == 0) return;
    if (!h264_part_neighbour(enc, mbx * 4, mby * 4 - 1, &rb, &bx, &by))
        return;
    if (rb == 0 && bx == 0 && by == 0) return;
    h264_part_mvp(enc, mbx * 4, mby * 4, 4, 4, 0, out_x, out_y);
}

/* Fill one partition's blocks of one list's motion grids. */
static void h264_part_grid_fill_g(RinMediaH264EncoderV1* enc,
                                  int8_t* refg, int16_t* mvg,
                                  int16_t* mvdg, int px, int py, int pw,
                                  int ph, int ref, int mvx, int mvy,
                                  int mvdx, int mvdy)
{
    const int gw = (int)(enc->mb_width * 4u);
    int dx, dy;
    for (dy = 0; dy < ph; ++dy)
        for (dx = 0; dx < pw; ++dx) {
            size_t gi = (size_t)(py + dy) * (size_t)gw + (size_t)(px + dx);
            mvg[gi * 2u] = (int16_t)mvx;
            mvg[gi * 2u + 1u] = (int16_t)mvy;
            refg[gi] = (int8_t)ref;
            mvdg[gi * 2u] = (int16_t)mvdx;
            mvdg[gi * 2u + 1u] = (int16_t)mvdy;
        }
}

static void h264_part_grid_fill(RinMediaH264EncoderV1* enc, int px,
                                int py, int pw, int ph, int ref, int mvx,
                                int mvy, int mvdx, int mvdy)
{
    h264_part_grid_fill_g(enc, enc->part_ref, enc->part_mv,
                          enc->part_mvd, px, py, pw, ph, ref, mvx, mvy,
                          mvdx, mvdy);
}

/* Motion compensation of one rectangular partition from explicit
 * reference planes into the macroblock prediction buffers (luma
 * at (X%16, Y%16), chroma at half resolution). Chroma prediction
 * is per partition, derived from the partition's own vector, as
 * clause 8.4.2.2 requires -- not per residual block. */
static void h264_mc_rect(const RinMediaH264EncoderV1* enc,
                         const uint8_t* ry, const uint8_t* ru,
                         const uint8_t* rv, int X, int Y, int Wd,
                         int Ht, int mvx, int mvy, uint8_t* pred,
                         uint8_t* pred_u, uint8_t* pred_v)
{
    const int w = (int)enc->width, h = (int)enc->height;
    const int cw = w / 2, ch = h / 2;
    int dx, dy, comp;
    for (dy = 0; dy < Ht; ++dy)
        for (dx = 0; dx < Wd; ++dx)
            pred[(Y % 16 + dy) * 16 + (X % 16) + dx] =
                (uint8_t)h264_qpel_sample(ry, w, w, h, (X + dx) * 4 + mvx,
                                          (Y + dy) * 4 + mvy);
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* ref = comp == 0 ? ru : rv;
        uint8_t* dst = comp == 0 ? pred_u : pred_v;
        for (dy = 0; dy < Ht / 2; ++dy) {
            for (dx = 0; dx < Wd / 2; ++dx) {
                int ex = (X / 2 + dx) * 8 + mvx;
                int ey = (Y / 2 + dy) * 8 + mvy;
                int ix = ex >> 3, iy = ey >> 3;
                int fx = ex & 7, fy = ey & 7;
                int s00 = h264_ref_sample(ref, cw, cw, ch, ix, iy);
                int s01 = h264_ref_sample(ref, cw, cw, ch, ix + 1, iy);
                int s10 = h264_ref_sample(ref, cw, cw, ch, ix, iy + 1);
                int s11 = h264_ref_sample(ref, cw, cw, ch, ix + 1, iy + 1);
                dst[((Y / 2) % 8 + dy) * 8 + (X / 2) % 8 + dx] =
                    (uint8_t)h264_asr(
                        (8 - fx) * (8 - fy) * s00 + fx * (8 - fy) * s01 +
                            (8 - fx) * fy * s10 + fx * fy * s11 + 32,
                        6);
            }
        }
    }
}

/* SAD of one partition's prediction at (mvx, mvy) against the
 * source (luma + both chroma planes). */
static int64_t h264_rect_sad(const RinMediaH264EncoderV1* enc,
                             const H264Frame* frame, const uint8_t* ry,
                             const uint8_t* ru, const uint8_t* rv, int X,
                             int Y, int Wd, int Ht, int mvx, int mvy)
{
    uint8_t pred[256], pred_u[64], pred_v[64];
    int64_t sad = 0;
    int x, y, comp;
    h264_mc_rect(enc, ry, ru, rv, X, Y, Wd, Ht, mvx, mvy, pred, pred_u,
                 pred_v);
    for (y = 0; y < Ht; ++y)
        for (x = 0; x < Wd; ++x) {
            int d = (int)frame->y[(Y + y) * (int)frame->stride_y + X + x] -
                    pred[(Y % 16 + y) * 16 + (X % 16) + x];
            sad += d < 0 ? -d : d;
        }
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* src = comp == 0 ? frame->u : frame->v;
        const uint8_t* pr = comp == 0 ? pred_u : pred_v;
        size_t stride = comp == 0 ? frame->stride_u : frame->stride_v;
        for (y = 0; y < Ht / 2; ++y)
            for (x = 0; x < Wd / 2; ++x) {
                int d = (int)src[(Y / 2 + y) * (int)stride + X / 2 + x] -
                        pr[((Y / 2) % 8 + y) * 8 + (X / 2) % 8 + x];
                sad += d < 0 ? -d : d;
            }
    }
    return sad;
}

/* Motion search for one partition against one reference: the
 * legacy search shape (integer diamond steps 4/2/1 over a +-16
 * pixel window, then half/quarter-pel refinement), priced SAD +
 * lambda * mvd bits. With full != 0 the seeds are (0,0), the
 * predictor and the caller's seed (the 16x16 full search on the
 * nearest reference); otherwise only the predictor and the seed
 * (the stated simplification for older references and for
 * sub-partitions: a predictor/parent-centred search). Returns
 * the winning cost. */
static int64_t h264_me_rect(const RinMediaH264EncoderV1* enc,
                            const H264Frame* frame, int X, int Y, int Wd,
                            int Ht, const uint8_t* ry, const uint8_t* ru,
                            const uint8_t* rv, int mvpx, int mvpy,
                            int seedx, int seedy, int full, int* out_x,
                            int* out_y)
{
    const int64_t lambda = h264_lambda_q10((int)enc->mb_qp) >> 10;
    int64_t best_cost = -1;
    int best_x = 0, best_y = 0;
    int seeds[3][2];
    int nseeds = 0, si, step, dx, dy;
    if (full) {
        seeds[nseeds][0] = 0; seeds[nseeds][1] = 0; ++nseeds;
    }
    seeds[nseeds][0] = mvpx; seeds[nseeds][1] = mvpy; ++nseeds;
    seeds[nseeds][0] = seedx; seeds[nseeds][1] = seedy; ++nseeds;
    for (si = 0; si < nseeds; ++si) {
        int vx = seeds[si][0], vy = seeds[si][1];
        int64_t c;
        if (vx < -64) vx = -64;
        if (vx > 64) vx = 64;
        if (vy < -64) vy = -64;
        if (vy > 64) vy = 64;
        vx &= ~3;
        vy &= ~3;
        c = h264_rect_sad(enc, frame, ry, ru, rv, X, Y, Wd, Ht, vx, vy) +
            lambda * (h264_se_bits(vx - mvpx) + h264_se_bits(vy - mvpy));
        if (best_cost < 0 || c < best_cost) {
            best_cost = c;
            best_x = vx;
            best_y = vy;
        }
    }
    if (full && enc->max_b != 0u) {
        /* B mode only (B off stays bit-identical): an anchor
         * predicts from up to four pictures away and a B picture
         * from either side, so motion the causal three-step
         * search reaches from (0,0) or the predictor at one
         * picture's distance -- a block at 2 px/frame is 8 px
         * away at the next anchor, a hash-noise patch has a flat
         * SAD landscape with one exact vector -- is outside its
         * greedy path. A coarse 4-pixel grid over the whole
         * window seeds the same refinement; measured on the
         * mixed corpus this is the difference between B pictures
         * costing more than the P pictures they replace and
         * costing less. */
        int gx, gy;
        for (gy = -64; gy <= 64; gy += 16)
            for (gx = -64; gx <= 64; gx += 16) {
                int64_t c = h264_rect_sad(enc, frame, ry, ru, rv, X, Y,
                                          Wd, Ht, gx, gy) +
                            lambda * (h264_se_bits(gx - mvpx) +
                                      h264_se_bits(gy - mvpy));
                if (c < best_cost) {
                    best_cost = c;
                    best_x = gx;
                    best_y = gy;
                }
            }
    }
    for (step = 4; step >= 1; step >>= 1) {
        int cx = best_x, cy = best_y;
        for (dy = -1; dy <= 1; ++dy)
            for (dx = -1; dx <= 1; ++dx) {
                int vx, vy;
                int64_t c;
                if (dx == 0 && dy == 0) continue;
                vx = cx + dx * step * 4;
                vy = cy + dy * step * 4;
                if (vx < -64 || vx > 64 || vy < -64 || vy > 64) continue;
                c = h264_rect_sad(enc, frame, ry, ru, rv, X, Y, Wd, Ht,
                                  vx, vy) +
                    lambda * (h264_se_bits(vx - mvpx) +
                              h264_se_bits(vy - mvpy));
                if (c < best_cost) {
                    best_cost = c;
                    best_x = vx;
                    best_y = vy;
                }
            }
    }
    for (step = 2; step >= 1; step >>= 1) {
        int cx = best_x, cy = best_y;
        for (dy = -1; dy <= 1; ++dy)
            for (dx = -1; dx <= 1; ++dx) {
                int vx, vy;
                int64_t c;
                if (dx == 0 && dy == 0) continue;
                vx = cx + dx * step;
                vy = cy + dy * step;
                if (vx < -66 || vx > 66 || vy < -66 || vy > 66) continue;
                c = h264_rect_sad(enc, frame, ry, ru, rv, X, Y, Wd, Ht,
                                  vx, vy) +
                    lambda * (h264_se_bits(vx - mvpx) +
                              h264_se_bits(vy - mvpy));
                if (c < best_cost) {
                    best_cost = c;
                    best_x = vx;
                    best_y = vy;
                }
            }
    }
    *out_x = best_x;
    *out_y = best_y;
    return best_cost;
}

/* Estimated ref_idx cost in bits, for the search's cross-reference
 * comparison only (the final decision re-prices the exact syntax
 * through the trial writers): te(v) costs 1 bit with two
 * references and a few bits beyond that. */
static int h264_ref_est_bits(const RinMediaH264EncoderV1* enc, int ref)
{
    if (enc->max_refs <= 1u) return 0;
    if (enc->max_refs == 2u) return 1;
    return ref == 0 ? 1 : 3;
}

/* Choose (ref, mv) for one partition at picture block position
 * (px, py) of size (pw, ph): every available reference is
 * searched (full search only where full != 0 and the reference
 * is the nearest), each priced SAD + lambda * (mvd bits +
 * ref estimate); the winner is returned. The predictor is
 * derived per reference from the current grid state. */
static int64_t h264_me_leaf_at(RinMediaH264EncoderV1* enc,
                               const H264Frame* frame, int px, int py,
                               int pw, int ph, int seedx, int seedy,
                               int full, int* o_ref, int* o_mvx,
                               int* o_mvy)
{
    const int64_t lambda = h264_lambda_q10((int)enc->mb_qp) >> 10;
    int64_t best_cost = -1;
    uint32_t r;
    *o_ref = 0;
    *o_mvx = 0;
    *o_mvy = 0;
    for (r = 0; r < enc->dpb_count; ++r) {
        int mvpx, mvpy, mvx, mvy;
        int64_t c;
        h264_part_mvp(enc, px, py, pw, ph, (int)r, &mvpx, &mvpy);
        c = h264_me_rect(enc, frame, px * 4, py * 4, pw * 4, ph * 4,
                         enc->dpb_y[r], enc->dpb_u[r], enc->dpb_v[r],
                         mvpx, mvpy, seedx, seedy,
                         full && r == 0u, &mvx, &mvy);
        c += lambda * h264_ref_est_bits(enc, (int)r);
        if (best_cost < 0 || c < best_cost) {
            best_cost = c;
            *o_ref = (int)r;
            *o_mvx = mvx;
            *o_mvy = mvy;
        }
    }
    return best_cost;
}

/* Choose a vector for one partition against a FIXED reference
 * (the P_8x8 sub-partition case: every leaf of an 8x8 sub-block
 * shares the sub-block's single ref_idx, so once the 8x8 search
 * has picked the sub-block's reference the split leaves search
 * vectors only). Returns the winning cost (SAD + lambda * mvd
 * bits; no reference term). */
static int64_t h264_me_leaf_fixed(RinMediaH264EncoderV1* enc,
                                  const H264Frame* frame, int px, int py,
                                  int pw, int ph, int ref, int seedx,
                                  int seedy, int* o_mvx, int* o_mvy)
{
    int mvpx, mvpy;
    h264_part_mvp(enc, px, py, pw, ph, ref, &mvpx, &mvpy);
    return h264_me_rect(enc, frame, px * 4, py * 4, pw * 4, ph * 4,
                        enc->dpb_y[ref], enc->dpb_u[ref],
                        enc->dpb_v[ref], mvpx, mvpy, seedx, seedy, 0,
                        o_mvx, o_mvy);
}

/* Motion-estimate one partition mode's assignment into pp.
 * seed16 is the 16x16 mode's winning vector (the parent seed for
 * sub-partitions). Tentative choices are written into the grids
 * leaf by leaf so later leaves predict from earlier ones, exactly
 * as the plan will see them. */
static void h264_me_mode(RinMediaH264EncoderV1* enc,
                         const H264Frame* frame, int mbx, int mby,
                         int mode, int seed16x, int seed16y,
                         H264PartPlan* pp)
{
    static const int zero_sub[4] = {0, 0, 0, 0};
    int k, s;
    if (mode != 3) {
        h264_part_leaves(mode, zero_sub, pp);
        for (k = 0; k < pp->nleaf; ++k) {
            int px = mbx * 4 + pp->leaf_bx[k];
            int py = mby * 4 + pp->leaf_by[k];
            int ref, mvx, mvy;
            h264_me_leaf_at(enc, frame, px, py, pp->leaf_bw[k],
                            pp->leaf_bh[k], seed16x, seed16y,
                            mode == 0, &ref, &mvx, &mvy);
            pp->leaf_ref[k] = ref;
            pp->leaf_mvx[k] = mvx;
            pp->leaf_mvy[k] = mvy;
            h264_part_grid_fill(enc, px, py, pp->leaf_bw[k],
                                pp->leaf_bh[k], ref, mvx, mvy, 0, 0);
        }
        return;
    }
    /* Mode 3: per 8x8 sub-block, first an 8x8 search (parent seed
     * + predictor), then the split candidates (8x4 / 4x8 / 4x4)
     * priced by the same SAD + lambda rule over their own
     * predictor/parent-centred searches, plus a small per-extra-
     * leaf syntax estimate (the stated simplification: the split
     * choice is heuristic RD over searched candidates; the
     * macroblock-mode choice among 16x16 / 16x8 / 8x16 / 8x8 in
     * the caller is exact RD through the trial writers). The
     * winning split is left in the grids before the next
     * sub-block is priced, so the search state is deterministic. */
    {
        /* Leaf shapes of one sub-block by type, sub-block
         * relative, in h264_part_leaves' emission order. */
        static const int8_t sub_dx[4][4] = {
            {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 1, 0, 0}, {0, 1, 0, 1}};
        static const int8_t sub_dy[4][4] = {
            {0, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 0, 0}, {0, 0, 1, 1}};
        static const int8_t sub_bw[4][4] = {
            {2, 0, 0, 0}, {2, 2, 0, 0}, {1, 1, 0, 0}, {1, 1, 1, 1}};
        static const int8_t sub_bh[4][4] = {
            {2, 0, 0, 0}, {1, 1, 0, 0}, {2, 2, 0, 0}, {1, 1, 1, 1}};
        static const int8_t sub_n[4] = {1, 2, 2, 4};
        const int64_t lambda = h264_lambda_q10((int)enc->mb_qp) >> 10;
        int chosen_type[4];
        int chosen_ref[16], chosen_mvx[16], chosen_mvy[16];
        int nchosen = 0;
        for (s = 0; s < 4; ++s) {
            int sx = mbx * 4 + 2 * (s & 1), sy = mby * 4 + 2 * (s >> 1);
            int r8, mx8, my8;
            int64_t best_cost;
            int best_type = 0;
            int best_ref[4], best_mvx[4], best_mvy[4];
            int t, q;
            best_cost = h264_me_leaf_at(enc, frame, sx, sy, 2, 2,
                                        seed16x, seed16y, 0, &r8, &mx8,
                                        &my8);
            best_ref[0] = r8;
            best_mvx[0] = mx8;
            best_mvy[0] = my8;
            for (t = 1; t < 4; ++t) {
                int64_t cost = lambda * (4 * (sub_n[t] - 1) + 2);
                int tref[4], tmvx[4], tmvy[4];
                /* Price the split from the 8x8 winner's grid
                 * state, leaves filled in as they are chosen. */
                h264_part_grid_fill(enc, sx, sy, 2, 2, r8, mx8, my8,
                                    0, 0);
                for (q = 0; q < sub_n[t]; ++q) {
                    int px = sx + sub_dx[t][q], py = sy + sub_dy[t][q];
                    /* Every leaf of the sub-block shares its one
                     * ref_idx (the 8x8 winner's reference). */
                    tref[q] = r8;
                    cost += h264_me_leaf_fixed(
                        enc, frame, px, py, sub_bw[t][q], sub_bh[t][q],
                        r8, mx8, my8, &tmvx[q], &tmvy[q]);
                    h264_part_grid_fill(enc, px, py, sub_bw[t][q],
                                        sub_bh[t][q], tref[q], tmvx[q],
                                        tmvy[q], 0, 0);
                }
                if (cost < best_cost) {
                    best_cost = cost;
                    best_type = t;
                    for (q = 0; q < sub_n[t]; ++q) {
                        best_ref[q] = tref[q];
                        best_mvx[q] = tmvx[q];
                        best_mvy[q] = tmvy[q];
                    }
                }
            }
            chosen_type[s] = best_type;
            /* Leave the winning split in the grids. */
            h264_part_grid_fill(enc, sx, sy, 2, 2, r8, mx8, my8, 0, 0);
            for (q = 0; q < sub_n[best_type]; ++q) {
                int px = sx + sub_dx[best_type][q];
                int py = sy + sub_dy[best_type][q];
                h264_part_grid_fill(enc, px, py, sub_bw[best_type][q],
                                    sub_bh[best_type][q], best_ref[q],
                                    best_mvx[q], best_mvy[q], 0, 0);
                chosen_ref[nchosen] = best_ref[q];
                chosen_mvx[nchosen] = best_mvx[q];
                chosen_mvy[nchosen] = best_mvy[q];
                ++nchosen;
            }
        }
        h264_part_leaves(3, chosen_type, pp);
        for (k = 0; k < pp->nleaf; ++k) {
            pp->leaf_ref[k] = chosen_ref[k];
            pp->leaf_mvx[k] = chosen_mvx[k];
            pp->leaf_mvy[k] = chosen_mvy[k];
        }
    }
}

/* Plan an inter macroblock from a partition assignment: derive
 * each leaf's predictor from the grids (previous macroblocks plus
 * this macroblock's earlier leaves), compensate each leaf from
 * its reference, fill the grids, then run the shared residual
 * machinery over the assembled prediction. Returns 1 when every
 * coded level is zero. */
static int h264_mb_inter_plan2(RinMediaH264EncoderV1* enc,
                               const H264Frame* frame, int mbx, int mby,
                               H264MbPlan* plan)
{
    H264PartPlan* pp = &plan->part;
    uint8_t pred[256], pred_u[64], pred_v[64];
    int k, i, all_zero;
    plan->is_inter = 1;
    plan->is_i4 = 0;
    plan->qp = (int)enc->mb_qp;
    plan->mvx = pp->leaf_mvx[0];
    plan->mvy = pp->leaf_mvy[0];
    plan->cbp_luma = 0;
    plan->chroma.mode = 0;
    plan->chroma.cbp_chroma = 0;
    for (k = 0; k < pp->nleaf; ++k) {
        int px = mbx * 4 + pp->leaf_bx[k];
        int py = mby * 4 + pp->leaf_by[k];
        int ref = pp->leaf_ref[k];
        int mvpx, mvpy;
        h264_part_mvp(enc, px, py, pp->leaf_bw[k], pp->leaf_bh[k], ref,
                      &mvpx, &mvpy);
        pp->leaf_mvpx[k] = mvpx;
        pp->leaf_mvpy[k] = mvpy;
        h264_mc_rect(enc, enc->dpb_y[ref], enc->dpb_u[ref],
                     enc->dpb_v[ref], px * 4, py * 4, pp->leaf_bw[k] * 4,
                     pp->leaf_bh[k] * 4, pp->leaf_mvx[k], pp->leaf_mvy[k],
                     pred, pred_u, pred_v);
        h264_part_grid_fill(enc, px, py, pp->leaf_bw[k], pp->leaf_bh[k],
                            ref, pp->leaf_mvx[k], pp->leaf_mvy[k],
                            pp->leaf_mvx[k] - mvpx,
                            pp->leaf_mvy[k] - mvpy);
    }
    all_zero = h264_inter_residual(enc, frame, mbx, mby, pred, pred_u,
                                   pred_v, plan);
    {
        int idx_mb = mby * (int)enc->mb_width + mbx;
        const int gw = (int)(enc->mb_width * 4u);
        enc->mb_kind[idx_mb] = 1u;
        enc->mb_mv[idx_mb * 2] = (int16_t)pp->leaf_mvx[0];
        enc->mb_mv[idx_mb * 2 + 1] = (int16_t)pp->leaf_mvy[0];
        for (i = 0; i < 16; ++i) {
            int bx = i & 3, by = i >> 2;
            enc->i4_modes[(mby * 4 + by) * gw + mbx * 4 + bx] = 0xffu;
        }
    }
    return all_zero;
}

/* te(v) for a reference index with cMax = maxv: a single inverted
 * bit when maxv == 1; ue(v) below the maximum; at the maximum the
 * truncated form (the ue prefix without its suffix) when maxv + 1
 * is a power of two (maxv 3, 7, ...), where the suffix range
 * collapses to the single permitted value, and plain ue(v)
 * otherwise. The decoder mirrors this exactly. */
static void hw_te_ref(H264Writer* w, uint32_t maxv, uint32_t v)
{
    if (maxv == 1u) {
        hw_bits(w, v == 0u ? 1u : 0u, 1);
        return;
    }
    /* te(v) for a range above 1 is ue(v) (see the decoder's
     * note: verified against x264 at four active references). */
    (void)maxv;
    hw_ue(w, v);
}

/* mb_type of a P slice, CABAC (Table 9-37): the partition modes
 * share the first bins on ctxIdxOffset 14 with P_L0_16x16
 * (0,0,0); 16x8 is (0,0,1), 8x16 is (0,1,1), and the 8x8 modes
 * are (0,1,0) followed by a bin on ctxIdx 17 distinguishing
 * P_8x8 (1) from P_8x8ref0 (0). */
static void cab_write_mb_type_p2(H264CabacEnc* c, int mode, int all_ref0)
{
    /* Table 9-37 prefix: 16x16 = 000, 16x8 = 011, 8x16 = 010,
     * P_8x8 = 001 (P_8x8ref0 is not a separate CABAC type). */
    (void)all_ref0;
    switch (mode) {
    case 0:
        cab_bin(c, 14, 0);
        cab_bin(c, 15, 0);
        cab_bin(c, 16, 0);
        return;
    case 1:
        cab_bin(c, 14, 0);
        cab_bin(c, 15, 1);
        cab_bin(c, 17, 1); /* binIdx 2 at ctxIdx 17 when bin1 == 1 */
        return;
    case 2:
        cab_bin(c, 14, 0);
        cab_bin(c, 15, 1);
        cab_bin(c, 17, 0);
        return;
    default:
        cab_bin(c, 14, 0);
        cab_bin(c, 15, 0);
        cab_bin(c, 16, 1);
        return;
    }
}

/* sub_mb_type of a P slice, CABAC (Table 9-38): binarization
 * 8x8 = [1], 8x4 = [0,0], 4x8 = [0,1,1], 4x4 = [0,1,0] on
 * ctxIdxOffset 21. */
static void cab_write_sub_mb_type(H264CabacEnc* c, int sub_type)
{
    /* Table 9-38: 8x8 = [1], 8x4 = [0,0], 4x8 = [0,1,1],
     * 4x4 = [0,1,0] on ctxIdxOffset 21. */
    switch (sub_type) {
    case 0:
        cab_bin(c, 21, 1);
        return;
    case 1:
        cab_bin(c, 21, 0);
        cab_bin(c, 22, 0);
        return;
    case 2:
        cab_bin(c, 21, 0);
        cab_bin(c, 22, 1);
        cab_bin(c, 23, 1);
        return;
    default:
        cab_bin(c, 21, 0);
        cab_bin(c, 22, 1);
        cab_bin(c, 23, 0);
        return;
    }
}

/* ref_idx_l0, CABAC: TU binarization with cMax = max_refs - 1.
 * binIdx 0's context increment follows clause 9.3.3.1.1.6: the
 * partitions containing the blocks left of and above this
 * partition's first block each contribute 1 when their reference
 * is greater than 0 (unavailable and intra neighbours contribute
 * 0); later bins use ctxIdx 58 / 59 (clause 9.3.3.1.1.6 /
 * Table 9-39 at offset 54). */
static void cab_write_ref_idx_g(H264CabacEnc* c,
                                const RinMediaH264EncoderV1* enc,
                                const int8_t* refg, const int16_t* mvg,
                                int px, int py, int ref)
{
    int ra, rb, ax, ay, bx, by, inc, v;
    int ha = h264_part_neighbour_g(enc, refg, mvg, px - 1, py, &ra,
                                   &ax, &ay);
    int hb = h264_part_neighbour_g(enc, refg, mvg, px, py - 1, &rb,
                                   &bx, &by);
    /* A direct-predicted neighbour contributes 0 however large
     * its derived reference index is (clause 9.3.3.1.1.6); the
     * direct grid exists only in B mode and is all-zero outside
     * B slices. */
    if (enc->b_direct4 != NULL) {
        const int gw = (int)(enc->mb_width * 4u);
        if (ha && enc->b_direct4[py * gw + px - 1] != 0u) ra = 0;
        if (hb && enc->b_direct4[(py - 1) * gw + px] != 0u) rb = 0;
    }
    inc = (ha && ra > 0 ? 1 : 0) + (hb && rb > 0 ? 2 : 0);
    (void)ax; (void)ay; (void)bx; (void)by;
    for (v = 0; v < ref; ++v)
        cab_bin(c, v == 0 ? 54 + inc : v == 1 ? 58 : 59, 1);
    /* Plain U binarization: the terminating zero always follows. */
    cab_bin(c, ref == 0 ? 54 + inc : ref == 1 ? 58 : 59, 0);
}

static void cab_write_ref_idx2(H264CabacEnc* c,
                               const RinMediaH264EncoderV1* enc, int px,
                               int py, int ref)
{
    cab_write_ref_idx_g(c, enc, enc->part_ref, enc->part_mv, px, py,
                        ref);
}

/* mvd, CABAC, at partition granularity: the same UEG3 shape and
 * increment rule as cab_write_mvd, but the neighbours are the
 * partitions containing the blocks left of / above the current
 * partition's first block, read from the per-block mvd grid; a
 * neighbour contributes 0 when it is unavailable, intra, or part
 * of a skipped macroblock. */
static void cab_write_mvd_g(H264CabacEnc* c,
                            const RinMediaH264EncoderV1* enc,
                            const int8_t* refg, const int16_t* mvdg,
                            int px, int py, int comp, int value)
{
    const int gw = (int)(enc->mb_width * 4u);
    int off = comp == 0 ? 40 : 47;
    int aabs = 0, babs = 0, inc, i;
    int a = value < 0 ? -value : value;
    if (px > 0) {
        size_t gi = (size_t)py * (size_t)gw + (size_t)(px - 1);
        int nmb = (py / 4) * (int)enc->mb_width + (px - 1) / 4;
        if (refg[gi] >= 0 && enc->mb_kind[nmb] == 1u) {
            int v = mvdg[gi * 2u + (size_t)comp];
            aabs = v < 0 ? -v : v;
        }
    }
    if (py > 0) {
        size_t gi = (size_t)(py - 1) * (size_t)gw + (size_t)px;
        int nmb = ((py - 1) / 4) * (int)enc->mb_width + px / 4;
        if (refg[gi] >= 0 && enc->mb_kind[nmb] == 1u) {
            int v = mvdg[gi * 2u + (size_t)comp];
            babs = v < 0 ? -v : v;
        }
    }
    inc = (aabs > 32 || babs > 32 || aabs + babs > 32)
              ? 2
              : (aabs + babs > 2 ? 1 : 0);
    {
        int prefix = a < 9 ? a : 9;
        for (i = 0; i <= prefix; ++i) {
            int ctx = off + (i == 0 ? inc : (i == 1 ? 3 : (i == 2 ? 4 : (i == 3 ? 5 : 6))));
            if (i < prefix)
                cab_bin(c, ctx, 1);
            else if (prefix < 9)
                cab_bin(c, ctx, 0);
        }
        if (a >= 9) {
            int suf = a - 9, k = 3;
            for (;;) {
                if (suf >= (1 << k)) {
                    cab_bypass(c, 1);
                    suf -= 1 << k;
                    k++;
                } else {
                    int j;
                    cab_bypass(c, 0);
                    for (j = k - 1; j >= 0; --j)
                        cab_bypass(c, (suf >> j) & 1);
                    break;
                }
            }
        }
        if (value != 0) cab_bypass(c, value < 0 ? 1 : 0);
    }
}

static void cab_write_mvd2(H264CabacEnc* c,
                           const RinMediaH264EncoderV1* enc, int px,
                           int py, int comp, int value)
{
    cab_write_mvd_g(c, enc, enc->part_ref, enc->part_mvd, px, py, comp,
                    value);
}

/* Write one partition-coded inter macroblock (either entropy
 * mode). The plan's grids already hold this macroblock's motion
 * state (the plan filled them), which the CABAC context
 * derivations read. */
static void h264_write_mb_inter2(RinMediaH264EncoderV1* enc, H264Writer* w,
                                 H264CabacEnc* cab, const H264MbPlan* plan,
                                 int mbx, int mby, int chain_qp, int commit)
{
    const H264PartPlan* pp = &plan->part;
    uint8_t cdc = 0;
    int has_delta = plan->cbp_luma != 0 || plan->chroma.cbp_chroma != 0;
    int all_ref0 = 1, k, s;
    for (k = 0; k < pp->nleaf; ++k)
        if (pp->leaf_ref[k] != 0) all_ref0 = 0;
    if (cab != NULL) {
        cab->cur_cbp_luma = plan->cbp_luma;
        cab->cur_cbp_chroma = plan->chroma.cbp_chroma;
        cab_write_mb_type_p2(cab, pp->mode, all_ref0);
        if (pp->mode == 3)
            for (s = 0; s < 4; ++s)
                cab_write_sub_mb_type(cab, pp->sub_type[s]);
        if (enc->max_refs > 1u) {
            if (pp->mode == 3) {
                /* CABAC has no P_8x8ref0 type: the four sub-block
                 * ref_idx are coded whenever more than one
                 * reference is active, even if all are zero
                 * (unlike the CAVLC path below, where all-zero
                 * refs select mb_type P_8x8ref0 instead). */
                if (1)
                    for (s = 0; s < 4; ++s) {
                        /* The sub-block's reference is its first
                         * leaf's (all leaves of a sub-block share
                         * it by construction of the search). */
                        int px = mbx * 4 + 2 * (s & 1);
                        int py = mby * 4 + 2 * (s >> 1);
                        int ref = 0;
                        for (k = 0; k < pp->nleaf; ++k)
                            if (pp->leaf_sub[k] == s) {
                                ref = pp->leaf_ref[k];
                                break;
                            }
                        cab_write_ref_idx2(cab, enc, px, py, ref);
                    }
            } else {
                for (k = 0; k < pp->nleaf; ++k)
                    cab_write_ref_idx2(cab, enc,
                                       mbx * 4 + pp->leaf_bx[k],
                                       mby * 4 + pp->leaf_by[k],
                                       pp->leaf_ref[k]);
            }
        }
        for (k = 0; k < pp->nleaf; ++k) {
            int px = mbx * 4 + pp->leaf_bx[k];
            int py = mby * 4 + pp->leaf_by[k];
            cab_write_mvd2(cab, enc, px, py, 0,
                           pp->leaf_mvx[k] - pp->leaf_mvpx[k]);
            cab_write_mvd2(cab, enc, px, py, 1,
                           pp->leaf_mvy[k] - pp->leaf_mvpy[k]);
        }
        cab_write_cbp(cab, enc, mbx, mby, plan->cbp_luma,
                      plan->chroma.cbp_chroma);
        if (has_delta)
            cab_write_qp_delta(cab, enc, mbx, mby, plan->qp - chain_qp);
        h264_write_luma_blocks_full(enc, w, cab, plan, mbx, mby, 0);
        h264_write_chroma_residual(enc, w, cab, &plan->chroma, mbx, mby,
                                   0, &cdc);
        if (commit)
            cab_commit_mb(enc, mby * (int)enc->mb_width + mbx,
                          (uint8_t)((has_delta ? H264_CAB_FLAG_QPD : 0u) |
                                    cdc),
                          plan->cbp_luma, plan->chroma.cbp_chroma, 0,
                          has_delta ? plan->qp - chain_qp : 0,
                          pp->leaf_mvx[0] - pp->leaf_mvpx[0],
                          pp->leaf_mvy[0] - pp->leaf_mvpy[0]);
        return;
    }
    /* CAVLC */
    if (pp->mode == 3 && all_ref0) {
        hw_ue(w, 4u); /* P_8x8ref0 */
    } else {
        hw_ue(w, pp->mode == 0 ? 0u : pp->mode == 1 ? 1u
                             : pp->mode == 2 ? 2u
                                             : 3u);
    }
    if (pp->mode == 3)
        for (s = 0; s < 4; ++s) hw_ue(w, (uint32_t)pp->sub_type[s]);
    if (enc->max_refs > 1u) {
        if (pp->mode == 3) {
            if (!all_ref0)
                for (s = 0; s < 4; ++s) {
                    int ref = 0;
                    for (k = 0; k < pp->nleaf; ++k)
                        if (pp->leaf_sub[k] == s) {
                            ref = pp->leaf_ref[k];
                            break;
                        }
                    hw_te_ref(w, enc->max_refs - 1u, (uint32_t)ref);
                }
        } else {
            for (k = 0; k < pp->nleaf; ++k)
                hw_te_ref(w, enc->max_refs - 1u,
                          (uint32_t)pp->leaf_ref[k]);
        }
    }
    for (k = 0; k < pp->nleaf; ++k) {
        hw_se(w, pp->leaf_mvx[k] - pp->leaf_mvpx[k]);
        hw_se(w, pp->leaf_mvy[k] - pp->leaf_mvpy[k]);
    }
    hw_ue(w, h264_cbp_code(plan->cbp_luma |
                               (plan->chroma.cbp_chroma << 4),
                           0));
    if (has_delta) hw_se(w, plan->qp - chain_qp);
    h264_write_luma_blocks_full(enc, w, NULL, plan, mbx, mby, 0);
    h264_write_chroma_residual(enc, w, NULL, &plan->chroma, mbx, mby, 0,
                               &cdc);
}

/* Encode one macroblock of a P picture with the slice-34
 * features engaged: P_Skip first (a 16x16 single-vector decision
 * at the skip-derived vector and reference 0, exactly as the
 * standard defines skip), then the partition modes priced by
 * exact trial writes (16x16 always; 16x8 / 8x16 / 8x8 when
 * sub_partitions is enabled), then the intra paths; keep the RD
 * winner. The QP discipline mirrors h264_encode_mb_p exactly:
 * the skip trial runs at the running QP, the coded trials at the
 * macroblock's target QP. */
static int h264_encode_mb_p2(RinMediaH264EncoderV1* enc, H264Writer* w,
                             H264CabacEnc* cab, const H264Frame* frame,
                             int mbx, int mby, uint32_t* skip_run,
                             int chain_qp)
{
    static const int zsub[4] = {0, 0, 0, 0};
    H264MbSnapshot snap;
    H264Writer cw;
    H264MbPlan plan;
    H264PartPlan best_pp;
    int64_t best_cost = -1, cost;
    int best_kind = 0; /* 0 = inter (best_mode), 1 = skip, 2 = intra */
    int best_mode = 0;
    const int target_qp =
        h264_mb_target_qp(enc, mby * (int)enc->mb_width + mbx);
    const int is_last = mbx + 1 == (int)enc->mb_width &&
                        mby + 1 == (int)enc->mb_height;
    int smvx, smvy;
    int modes[4], nmodes = 0, mi;
    h264_part_skip_mv(enc, mbx, mby, &smvx, &smvy);
    h264_mb_snapshot_take(enc, &snap, mbx, mby);
    /* P_Skip trial at the running QP. */
    h264_set_mb_qp(enc, chain_qp);
    h264_part_leaves(0, zsub, &plan.part);
    plan.part.leaf_ref[0] = 0;
    plan.part.leaf_mvx[0] = smvx;
    plan.part.leaf_mvy[0] = smvy;
    if (h264_mb_inter_plan2(enc, frame, mbx, mby, &plan)) {
        best_cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                                      2, chain_qp);
        best_kind = 1;
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    /* Partition-mode trials at the target QP. */
    h264_set_mb_qp(enc, target_qp);
    modes[nmodes++] = 0;
    if (enc->part_enabled != 0u) {
        modes[nmodes++] = 1;
        modes[nmodes++] = 2;
        modes[nmodes++] = 3;
    }
    {
        int seedx = 0, seedy = 0;
        for (mi = 0; mi < nmodes; ++mi) {
            int mode = modes[mi];
            h264_me_mode(enc, frame, mbx, mby, mode, seedx, seedy,
                         &plan.part);
            if (mode == 0) {
                seedx = plan.part.leaf_mvx[0];
                seedy = plan.part.leaf_mvy[0];
            }
            h264_mb_inter_plan2(enc, frame, mbx, mby, &plan);
            memset(&cw, 0, sizeof(cw));
            if (cab != NULL) {
                H264CabacEnc clone = *cab;
                clone.w = &cw;
                h264_write_mb_inter2(enc, &cw, &clone, &plan, mbx, mby,
                                     chain_qp, 0);
            } else {
                h264_write_mb_inter2(enc, &cw, NULL, &plan, mbx, mby,
                                     chain_qp, 0);
            }
            cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                                     h264_writer_bits(&cw), target_qp);
            if (best_cost < 0 || cost < best_cost) {
                best_cost = cost;
                best_kind = 0;
                best_mode = mode;
                best_pp = plan.part;
            }
            h264_mb_snapshot_restore(enc, &snap, mbx, mby);
        }
    }
    /* Intra trial (the configured intra policy). */
    memset(&cw, 0, sizeof(cw));
    if (cab != NULL) {
        H264CabacEnc clone = *cab;
        clone.w = &cw;
        h264_encode_mb_intra(enc, &cw, &clone, frame, mbx, mby, 1,
                             chain_qp, 0);
    } else {
        h264_encode_mb_intra(enc, &cw, NULL, frame, mbx, mby, 1,
                             chain_qp, 0);
    }
    cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                             h264_writer_bits(&cw), target_qp);
    if (cost < best_cost) {
        best_cost = cost;
        best_kind = 2;
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    if (best_kind == 1) {
        h264_set_mb_qp(enc, chain_qp);
        h264_part_leaves(0, zsub, &plan.part);
        plan.part.leaf_ref[0] = 0;
        plan.part.leaf_mvx[0] = smvx;
        plan.part.leaf_mvy[0] = smvy;
        h264_mb_inter_plan2(enc, frame, mbx, mby, &plan);
        enc->mb_kind[mby * (int)enc->mb_width + mbx] = 2u;
        if (w->out != NULL) enc->stat_mb_skip++;
        if (cab != NULL) {
            cab_write_skip_flag(cab, enc, mbx, mby, 1);
            cab_commit_mb(enc, mby * (int)enc->mb_width + mbx,
                          H264_CAB_FLAG_SKIP, 0, 0, 0, 0, 0, 0);
            cab_terminate(cab, is_last);
        } else {
            (*skip_run)++;
        }
        return chain_qp;
    }
    if (cab != NULL) {
        cab_write_skip_flag(cab, enc, mbx, mby, 0);
    } else {
        hw_ue(w, *skip_run);
        *skip_run = 0;
    }
    if (best_kind == 0) {
        h264_set_mb_qp(enc, target_qp);
        plan.part = best_pp;
        h264_mb_inter_plan2(enc, frame, mbx, mby, &plan);
        h264_write_mb_inter2(enc, w, cab, &plan, mbx, mby, chain_qp, 1);
        if (w->out != NULL) {
            int k, mr = 0;
            enc->stat_mb_inter++;
            if (best_mode == 1) enc->stat_mb_p16x8++;
            else if (best_mode == 2) enc->stat_mb_p8x16++;
            else if (best_mode == 3) {
                int q4 = 0;
                enc->stat_mb_p8x8++;
                for (k = 0; k < plan.part.nleaf; ++k)
                    if (plan.part.leaf_bw[k] == 1 &&
                        plan.part.leaf_bh[k] == 1)
                        q4 = 1;
                if (q4) enc->stat_mb_p4x4++;
            }
            for (k = 0; k < plan.part.nleaf; ++k)
                if (plan.part.leaf_ref[k] > 0) mr = 1;
            if (mr) enc->stat_mb_multiref++;
        }
        if (cab != NULL) cab_terminate(cab, is_last);
        return (plan.cbp_luma != 0 || plan.chroma.cbp_chroma != 0)
                   ? target_qp
                   : chain_qp;
    }
    {
        int next = h264_encode_mb_intra(enc, w, cab, frame, mbx, mby, 1,
                                        chain_qp, 1);
        /* The macroblock's blocks are intra in the motion grids. */
        h264_part_grid_fill(enc, mbx * 4, mby * 4, 4, 4, -1, 0, 0, 0,
                            0);
        if (cab != NULL) cab_terminate(cab, is_last);
        return next;
    }
}

/* Encode one macroblock of a P picture: try P_Skip (when the
 * skip-derived vector predicts the block exactly), P_L0_16x16 at the
 * estimated vector, and the intra paths; keep the RD winner.
 * *skip_run accumulates consecutive skips for the caller. Returns
 * the slice's running QP after this macroblock.
 *
 * The three candidates are not priced at the same QP, because they
 * do not carry the same QP in the stream. A skipped macroblock
 * emits nothing: the decoder assigns it the running QP (chain_qp)
 * and the running QP does not move, so the skip trial quantizes
 * its residual at chain_qp (its legality test -- the residual must
 * vanish at the QP the skip would actually carry) and its RD price
 * uses lambda at chain_qp. The coded candidates move the chain to
 * this macroblock's own target QP whenever they emit an
 * mb_qp_delta, so they are planned and priced at the target. */
static int h264_encode_mb_p(RinMediaH264EncoderV1* enc, H264Writer* w,
                            H264CabacEnc* cab, const H264Frame* frame,
                            int mbx, int mby, uint32_t* skip_run,
                            int chain_qp)
{
    H264MbSnapshot snap;
    H264Writer cw;
    H264MbPlan plan;
    int64_t best_cost = -1, cost;
    int best_kind = 0; /* 0 = inter, 1 = skip, 2 = intra */
    const int target_qp =
        h264_mb_target_qp(enc, mby * (int)enc->mb_width + mbx);
    const int is_last = mbx + 1 == (int)enc->mb_width &&
                        mby + 1 == (int)enc->mb_height;
    int mvpx, mvpy, mvx = 0, mvy = 0, smvx, smvy;
    int have_skip = 0;
    if (enc->part_mv != NULL)
        return h264_encode_mb_p2(enc, w, cab, frame, mbx, mby, skip_run,
                                 chain_qp);
    h264_mvp(enc, mbx, mby, &mvpx, &mvpy);
    h264_skip_mv(enc, mbx, mby, &smvx, &smvy);
    h264_mb_snapshot_take(enc, &snap, mbx, mby);
    /* P_Skip trial: legal only when the prediction at the derived
     * vector quantizes to an all-zero residual at the running QP. */
    h264_set_mb_qp(enc, chain_qp);
    if (h264_mb_inter_plan(enc, frame, mbx, mby, smvx, smvy, &plan)) {
        have_skip = 1;
        /* A skipped macroblock costs only its share of the
         * mb_skip_run code (about a bit or two amortised); in
         * CABAC mode it costs its mb_skip_flag bin, priced the
         * same way. */
        best_cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                                      2, chain_qp);
        best_kind = 1;
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    /* Inter trial at the estimated vector, at the target QP. */
    h264_set_mb_qp(enc, target_qp);
    h264_motion_estimate(enc, frame, mbx, mby, mvpx, mvpy, &mvx, &mvy);
    h264_mb_inter_plan(enc, frame, mbx, mby, mvx, mvy, &plan);
    memset(&cw, 0, sizeof(cw));
    if (cab != NULL) {
        H264CabacEnc clone = *cab;
        clone.w = &cw;
        h264_write_mb_inter(enc, &cw, &clone, &plan, mbx, mby, chain_qp,
                            0);
    } else {
        h264_write_mb_inter(enc, &cw, NULL, &plan, mbx, mby, chain_qp,
                            0);
    }
    cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                             h264_writer_bits(&cw), target_qp);
    if (best_cost < 0 || cost < best_cost) {
        best_cost = cost;
        best_kind = 0;
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    /* Intra trial (the configured intra policy, as in I pictures;
     * it plans at the target QP itself). */
    memset(&cw, 0, sizeof(cw));
    if (cab != NULL) {
        H264CabacEnc clone = *cab;
        clone.w = &cw;
        h264_encode_mb_intra(enc, &cw, &clone, frame, mbx, mby, 1,
                             chain_qp, 0);
    } else {
        h264_encode_mb_intra(enc, &cw, NULL, frame, mbx, mby, 1,
                             chain_qp, 0);
    }
    cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                             h264_writer_bits(&cw), target_qp);
    if (cost < best_cost) {
        best_cost = cost;
        best_kind = 2;
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    if (best_kind == 1) {
        /* Rebuild the skip reconstruction (identical to the trial's:
         * planned at the running QP, so its residual vanishes and
         * the reconstruction is the prediction alone, exactly what
         * the decoder forms) and count the macroblock as skipped.
         * The running QP does not move. */
        h264_set_mb_qp(enc, chain_qp);
        h264_mb_inter_plan(enc, frame, mbx, mby, smvx, smvy, &plan);
        enc->mb_kind[mby * (int)enc->mb_width + mbx] = 2u;
        if (w->out != NULL) enc->stat_mb_skip++;
        if (cab != NULL) {
            cab_write_skip_flag(cab, enc, mbx, mby, 1);
            cab_commit_mb(enc, mby * (int)enc->mb_width + mbx,
                          H264_CAB_FLAG_SKIP, 0, 0, 0, 0, 0, 0);
            cab_terminate(cab, is_last);
        } else {
            (*skip_run)++;
        }
        (void)have_skip;
        return chain_qp;
    }
    if (cab != NULL) {
        cab_write_skip_flag(cab, enc, mbx, mby, 0);
    } else {
        /* mb_skip_run precedes every non-skipped macroblock in a
         * P slice, including when it is zero: the decoder reads it
         * unconditionally before each coded macroblock. */
        hw_ue(w, *skip_run);
        *skip_run = 0;
    }
    if (best_kind == 0) {
        h264_set_mb_qp(enc, target_qp);
        h264_mb_inter_plan(enc, frame, mbx, mby, mvx, mvy, &plan);
        h264_write_mb_inter(enc, w, cab, &plan, mbx, mby, chain_qp, 1);
        if (w->out != NULL) enc->stat_mb_inter++;
        if (cab != NULL) cab_terminate(cab, is_last);
        return (plan.cbp_luma != 0 || plan.chroma.cbp_chroma != 0)
                   ? target_qp
                   : chain_qp;
    }
    /* The committed intra encode is the same deterministic
     * regeneration the trial ran, so the chain it returns is the
     * chain the trial's plan implied. */
    {
        int next = h264_encode_mb_intra(enc, w, cab, frame, mbx, mby, 1,
                                        chain_qp, 1);
        if (cab != NULL) cab_terminate(cab, is_last);
        return next;
    }
}

/* ==================================================================
 * Slice 35: B pictures (encoder side). Everything in this section
 * runs only when the config enables max_b_frames; at 0 the
 * original code paths run unchanged and the output is
 * bit-identical.
 *
 * A B picture's list 0 is the past anchors still in the
 * sliding-window DPB (dpb entries 1.., most recent first -- entry
 * 0 is the following anchor) and its list 1 is exactly that
 * following anchor, which the slice header's exact active-count
 * override states, so the default POC-ordered lists of clause
 * 8.2.4.2 reduce to precisely these. B pictures are never
 * references. Motion state lives on the per-4x4-block grids, one
 * set per list plus the direct marks; the plan derives direct
 * units before explicit partitions and explicit partitions in
 * coding order, exactly as a decoder does, so every predictor
 * and CABAC context the writers price is the one the decoder
 * will derive. Spatial direct (clause 8.4.1.2.1) mirrors the
 * in-house decoder's derivation, which is conformance-verified
 * against external streams: one (ref, mv) pair per list per
 * macroblock from the macroblock's A/B/C neighbours, then the
 * co-located zero flag per 8x8 region reading the co-located
 * macroblock-corner block (direct_8x8_inference_flag is 1 in
 * every SPS this encoder writes).
 * ================================================================== */

/* One explicit B partition: geometry in 4x4 blocks relative to
 * the macroblock, the ref-carrying unit (partition index, or
 * 8x8 sub-block index for B_8x8), direction (0 = L0, 1 = L1,
 * 2 = bi) and per-list reference, vector and predictor (-1 / 0
 * for a list the direction does not use). */
typedef struct H264BLeaf {
    int bx, by, bw, bh, unit, dir;
    int ref[2];
    int mv[2][2];
    int mvp[2][2];
} H264BLeaf;

typedef struct H264BPlan {
    int mb_type; /* Table 7-11 inter type 0..22 */
    int sub_type[4];
    int nunits;
    int nleaf;
    H264BLeaf leaf[16];
    int ndunit; /* direct units, macroblock-relative blocks */
    int dux[4], duy[4], duw[4], duh[4];
} H264BPlan;

/* Direction pairs of the two-partition types 4..21 (Table 7-11);
 * even types split 16x8, odd types 8x16. */
static const int8_t h264_b_pair_dir[18][2] = {
    {0, 0}, {0, 0}, {1, 1}, {1, 1}, {0, 1}, {0, 1},
    {1, 0}, {1, 0}, {0, 2}, {0, 2}, {1, 2}, {1, 2},
    {2, 0}, {2, 0}, {2, 1}, {2, 1}, {2, 2}, {2, 2}};
/* B_8x8 sub_mb_type (Table 7-13) by [shape][direction], shape
 * 0 = 8x8, 1 = 8x4, 2 = 4x8, 3 = 4x4; type 0 is B_Direct_8x8. */
static const int8_t h264_b_sub_type_of[4][3] = {
    {1, 2, 3}, {4, 6, 8}, {5, 7, 9}, {10, 11, 12}};

static void h264_b_list_planes(const RinMediaH264EncoderV1* enc,
                               int list, int ref, const uint8_t** y,
                               const uint8_t** u, const uint8_t** v)
{
    int i = list == 0 ? ref + 1 : 0;
    *y = enc->dpb_y[i];
    *u = enc->dpb_u[i];
    *v = enc->dpb_v[i];
}

static void h264_b_grids(RinMediaH264EncoderV1* enc, int list,
                         int8_t** refg, int16_t** mvg, int16_t** mvdg)
{
    if (list == 0) {
        *refg = enc->part_ref;
        *mvg = enc->part_mv;
        *mvdg = enc->part_mvd;
    } else {
        *refg = enc->b_part_ref1;
        *mvg = enc->b_part_mv1;
        *mvdg = enc->b_part_mvd1;
    }
}

/* Motion-compensate one rectangle from the two lists (either ref
 * may be -1); bi-prediction averages the two compensated blocks
 * with the standard's rounding, (a + b + 1) >> 1. */
static void h264_b_mc_rect(RinMediaH264EncoderV1* enc, int ref0,
                           int mv0x, int mv0y, int ref1, int mv1x,
                           int mv1y, int X, int Y, int Wd, int Ht,
                           uint8_t* pred, uint8_t* pred_u,
                           uint8_t* pred_v)
{
    const uint8_t *ry, *ru, *rv;
    if (ref0 >= 0 && ref1 >= 0) {
        uint8_t ty[256], tu[64], tv[64];
        int i;
        h264_b_list_planes(enc, 0, ref0, &ry, &ru, &rv);
        h264_mc_rect(enc, ry, ru, rv, X, Y, Wd, Ht, mv0x, mv0y, ty,
                     tu, tv);
        h264_b_list_planes(enc, 1, ref1, &ry, &ru, &rv);
        h264_mc_rect(enc, ry, ru, rv, X, Y, Wd, Ht, mv1x, mv1y, pred,
                     pred_u, pred_v);
        for (i = 0; i < Wd * Ht; ++i) {
            int off = (Y % 16) * 16 + (X % 16) + (i / Wd) * 16 +
                      (i % Wd);
            pred[off] = (uint8_t)((ty[off] + pred[off] + 1) >> 1);
        }
        for (i = 0; i < (Wd / 2) * (Ht / 2); ++i) {
            int off = ((Y / 2) % 8) * 8 + (X / 2) % 8 +
                      (i / (Wd / 2)) * 8 + (i % (Wd / 2));
            pred_u[off] = (uint8_t)((tu[off] + pred_u[off] + 1) >> 1);
            pred_v[off] = (uint8_t)((tv[off] + pred_v[off] + 1) >> 1);
        }
        return;
    }
    if (ref0 >= 0) {
        h264_b_list_planes(enc, 0, ref0, &ry, &ru, &rv);
        h264_mc_rect(enc, ry, ru, rv, X, Y, Wd, Ht, mv0x, mv0y, pred,
                     pred_u, pred_v);
    } else {
        h264_b_list_planes(enc, 1, ref1, &ry, &ru, &rv);
        h264_mc_rect(enc, ry, ru, rv, X, Y, Wd, Ht, mv1x, mv1y, pred,
                     pred_u, pred_v);
    }
}

/* SAD of an assembled prediction rectangle against the source
 * (luma + both chroma planes), the search's pricing unit. */
static int64_t h264_b_pred_sad(const H264Frame* frame, int X, int Y,
                               int Wd, int Ht, const uint8_t* pred,
                               const uint8_t* pred_u,
                               const uint8_t* pred_v)
{
    int64_t sad = 0;
    int x, y, comp;
    for (y = 0; y < Ht; ++y)
        for (x = 0; x < Wd; ++x) {
            int d = (int)frame->y[(Y + y) * (int)frame->stride_y + X +
                                  x] -
                    pred[(Y % 16 + y) * 16 + (X % 16) + x];
            sad += d < 0 ? -d : d;
        }
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* src = comp == 0 ? frame->u : frame->v;
        const uint8_t* pr = comp == 0 ? pred_u : pred_v;
        size_t stride = comp == 0 ? frame->stride_u : frame->stride_v;
        for (y = 0; y < Ht / 2; ++y)
            for (x = 0; x < Wd / 2; ++x) {
                int d = (int)src[(Y / 2 + y) * (int)stride + X / 2 +
                                 x] -
                        pr[((Y / 2) % 8 + y) * 8 + (X / 2) % 8 + x];
                sad += d < 0 ? -d : d;
            }
    }
    return sad;
}

/* Spatial direct neighbour derivation for one list (clause
 * 8.4.1.2.1), mirroring the decoder: the reference is the
 * smallest non-negative index among the macroblock's available
 * A / B / C neighbours (D when C is unavailable); the vector is
 * the single matching neighbour's, else the component median. */
static void h264_b_direct_spatial_list(RinMediaH264EncoderV1* enc,
                                       int list, int mx, int my,
                                       int* ref_out, int* mvx_out,
                                       int* mvy_out)
{
    int8_t* refg;
    int16_t *mvg, *mvdg;
    int ra = -1, rb = -1, rc = -1;
    int ax = 0, ay = 0, bx = 0, by = 0, cx = 0, cy = 0;
    int aok, bok, cok, ref, matches;
    h264_b_grids(enc, list, &refg, &mvg, &mvdg);
    aok = h264_part_neighbour_g(enc, refg, mvg, mx - 1, my, &ra, &ax,
                                &ay);
    bok = h264_part_neighbour_g(enc, refg, mvg, mx, my - 1, &rb, &bx,
                                &by);
    cok = h264_part_neighbour_g(enc, refg, mvg, mx + 4, my - 1, &rc,
                                &cx, &cy);
    if (cok) {
        int cmb_x = mx / 4, cmb_y = my / 4;
        int xmb = (mx + 4) / 4, ymb = (my - 1) / 4;
        if ((ymb == cmb_y && xmb > cmb_x) ||
            (xmb == cmb_x && ymb == cmb_y &&
             h264_blk_idx((mx + 4) & 3, (my - 1) & 3) >=
                 h264_blk_idx(mx & 3, my & 3)))
            cok = 0;
    }
    if (!cok) {
        cok = h264_part_neighbour_g(enc, refg, mvg, mx - 1, my - 1,
                                    &rc, &cx, &cy);
        if (!cok) {
            rc = -1;
            cx = 0;
            cy = 0;
        }
    }
    if (!aok) ra = -1;
    if (!bok) rb = -1;
    ref = -1;
    if (ra >= 0) ref = ra;
    if (rb >= 0 && (ref < 0 || rb < ref)) ref = rb;
    if (rc >= 0 && (ref < 0 || rc < ref)) ref = rc;
    *ref_out = ref;
    if (ref < 0) {
        *mvx_out = 0;
        *mvy_out = 0;
        return;
    }
    matches = (aok && ra == ref) + (bok && rb == ref) +
              (cok && rc == ref);
    if (matches == 1) {
        if (aok && ra == ref) {
            *mvx_out = ax;
            *mvy_out = ay;
        } else if (bok && rb == ref) {
            *mvx_out = bx;
            *mvy_out = by;
        } else {
            *mvx_out = cx;
            *mvy_out = cy;
        }
        return;
    }
    *mvx_out = h264_mid3(ax, bx, cx);
    *mvy_out = h264_mid3(ay, by, cy);
}

/* The co-located zero flag for the 8x8 region whose top-left 4x4
 * block is (rx, ry): set when the co-located macroblock-corner
 * block of the following anchor (direct_8x8_inference_flag = 1,
 * so the top-right region reads the macroblock's top-right block,
 * not its own top-left) predicts from its list 0 index 0 with a
 * near-zero vector. The anchor is a P picture, so its list 1
 * never exists and an intra co-located macroblock never sets the
 * flag. */
static int h264_b_direct_col_zero(const RinMediaH264EncoderV1* enc,
                                  int rx, int ry)
{
    int cx = (rx & ~3) + ((rx & 2) != 0 ? 3 : 0);
    int cy = (ry & ~3) + ((ry & 2) != 0 ? 3 : 0);
    size_t gi = (size_t)cy * (enc->mb_width * 4u) + (size_t)cx;
    int cmb = (ry / 4) * (int)enc->mb_width + rx / 4;
    int mx, my;
    if (enc->b_col_kind[cmb] == 0u) return 0;
    if (enc->b_col_ref[gi] != 0) return 0;
    mx = enc->b_col_mv[gi * 2u];
    my = enc->b_col_mv[gi * 2u + 1u];
    return (mx >= -1 && mx <= 1 && my >= -1 && my <= 1) ? 1 : 0;
}

/* Derive and compensate one spatial-direct unit at absolute
 * block position (ux, uy) of size (uw, uh) blocks. The motion is
 * derived once per macroblock from the macroblock's own
 * neighbours, however small the unit is (a B_Direct_8x8
 * sub-block does not look at its siblings); both lists
 * unavailable means reference 0 / 0 with zero vectors, and the
 * co-located zero flag then zeroes, per 8x8 region, only the
 * lists whose reference is 0. With fill set the unit's grids and
 * direct marks are written (the plan); without it only the
 * prediction is formed (the search's pricing). */
static void h264_b_direct_unit(RinMediaH264EncoderV1* enc, int ux,
                               int uy, int uw, int uh, int fill,
                               uint8_t* pred, uint8_t* pred_u,
                               uint8_t* pred_v)
{
    int mx = (ux / 4) * 4, my = (uy / 4) * 4;
    int sref[2], smv[2][2];
    int ry, rx, list;
    for (list = 0; list < 2; ++list)
        h264_b_direct_spatial_list(enc, list, mx, my, &sref[list],
                                   &smv[list][0], &smv[list][1]);
    if (sref[0] < 0 && sref[1] < 0) {
        sref[0] = 0;
        sref[1] = 0;
    }
    for (ry = uy; ry < uy + uh; ry += 2) {
        for (rx = ux; rx < ux + uw; rx += 2) {
            int ref[2] = {sref[0], sref[1]};
            int mv[2][2] = {{smv[0][0], smv[0][1]},
                            {smv[1][0], smv[1][1]}};
            if (h264_b_direct_col_zero(enc, rx, ry))
                for (list = 0; list < 2; ++list)
                    if (ref[list] == 0) mv[list][0] = mv[list][1] = 0;
            if (fill) {
                const int gw = (int)(enc->mb_width * 4u);
                int dx, dy;
                for (list = 0; list < 2; ++list) {
                    int8_t* refg;
                    int16_t *mvg, *mvdg;
                    h264_b_grids(enc, list, &refg, &mvg, &mvdg);
                    h264_part_grid_fill_g(enc, refg, mvg, mvdg, rx, ry,
                                          2, 2, ref[list], mv[list][0],
                                          mv[list][1], 0, 0);
                }
                for (dy = 0; dy < 2; ++dy)
                    for (dx = 0; dx < 2; ++dx)
                        enc->b_direct4[(ry + dy) * gw + rx + dx] = 1u;
            }
            h264_b_mc_rect(enc, ref[0], mv[0][0], mv[0][1], ref[1],
                           mv[1][0], mv[1][1], rx * 4, ry * 4, 8, 8,
                           pred, pred_u, pred_v);
        }
    }
}

/* --- B motion search --- */

typedef struct H264BChoice {
    int ref[2];
    int mv[2][2];
    int64_t cost; /* SAD + lambda * (mvd bits + ref estimate) */
} H264BChoice;

typedef struct H264BLeafME {
    H264BChoice c[3]; /* by direction: L0, L1, bi */
    int best;
} H264BLeafME;

static int h264_b_ref_est_bits(const RinMediaH264EncoderV1* enc,
                               int ref)
{
    if (enc->b_cur_l0_count <= 1u) return 0;
    if (enc->b_cur_l0_count == 2u) return 1;
    return ref == 0 ? 1 : 3;
}

/* Search one partition in both directions (need_mask bit 0 = list
 * 0, bit 1 = list 1; bi needs both) and price L0 / L1 / bi. The
 * bi candidate averages the two uni-directional winners (the
 * stated simplification: no joint bi refinement -- the uni
 * vectors are already SAD-optimal per list, and the exact trial
 * writes make the macroblock-mode choice). fixed_ref0 >= 0 pins
 * the list-0 reference (the B_8x8 sub-block case: every leaf of a
 * sub-block shares its one ref_idx per list). */
static void h264_b_me_leaf(RinMediaH264EncoderV1* enc,
                           const H264Frame* frame, int px, int py,
                           int pw, int ph, const int seed[2][2],
                           int full, int fixed_ref0, int need_mask,
                           H264BLeafME* out)
{
    const int64_t lambda = h264_lambda_q10((int)enc->mb_qp) >> 10;
    int mvp[2][2] = {{0, 0}, {0, 0}};
    int list, d;
    memset(out, 0, sizeof(*out));
    for (d = 0; d < 3; ++d) {
        out->c[d].ref[0] = out->c[d].ref[1] = -1;
        out->c[d].cost = -1;
    }
    for (list = 0; list < 2; ++list) {
        int8_t* refg;
        int16_t *mvg, *mvdg;
        int nref, r;
        if ((need_mask & (1 << list)) == 0) continue;
        h264_b_grids(enc, list, &refg, &mvg, &mvdg);
        nref = list == 0 ? (int)enc->b_cur_l0_count : 1;
        for (r = 0; r < nref; ++r) {
            const uint8_t *ry, *ru, *rv;
            int mvpx, mvpy, mvx, mvy;
            int64_t c;
            if (list == 0 && fixed_ref0 >= 0 && r != fixed_ref0)
                continue;
            h264_part_mvp_g(enc, refg, mvg, px, py, pw, ph, r, &mvpx,
                            &mvpy);
            h264_b_list_planes(enc, list, r, &ry, &ru, &rv);
            c = h264_me_rect(enc, frame, px * 4, py * 4, pw * 4,
                             ph * 4, ry, ru, rv, mvpx, mvpy,
                             seed[list][0], seed[list][1],
                             full && r == 0, &mvx, &mvy);
            if (list == 0) c += lambda * h264_b_ref_est_bits(enc, r);
            if (out->c[list].cost < 0 || c < out->c[list].cost) {
                out->c[list].cost = c;
                out->c[list].ref[list] = r;
                out->c[list].mv[list][0] = mvx;
                out->c[list].mv[list][1] = mvy;
                mvp[list][0] = mvpx;
                mvp[list][1] = mvpy;
            }
        }
    }
    if (need_mask == 3) {
        uint8_t pred[256], pred_u[64], pred_v[64];
        H264BChoice* bi = &out->c[2];
        bi->ref[0] = out->c[0].ref[0];
        bi->ref[1] = out->c[1].ref[1];
        for (list = 0; list < 2; ++list) {
            bi->mv[list][0] = out->c[list].mv[list][0];
            bi->mv[list][1] = out->c[list].mv[list][1];
        }
        h264_b_mc_rect(enc, bi->ref[0], bi->mv[0][0], bi->mv[0][1],
                       bi->ref[1], bi->mv[1][0], bi->mv[1][1], px * 4,
                       py * 4, pw * 4, ph * 4, pred, pred_u, pred_v);
        bi->cost = h264_b_pred_sad(frame, px * 4, py * 4, pw * 4,
                                   ph * 4, pred, pred_u, pred_v) +
                   lambda * (h264_se_bits(bi->mv[0][0] - mvp[0][0]) +
                             h264_se_bits(bi->mv[0][1] - mvp[0][1]) +
                             h264_se_bits(bi->mv[1][0] - mvp[1][0]) +
                             h264_se_bits(bi->mv[1][1] - mvp[1][1]) +
                             h264_b_ref_est_bits(enc, bi->ref[0]));
    }
    out->best = -1;
    for (d = 0; d < 3; ++d)
        if (out->c[d].cost >= 0 &&
            (out->best < 0 || out->c[d].cost < out->c[out->best].cost))
            out->best = d;
}

/* Leave one searched leaf in the grids (both lists, the unused
 * one at -1) so later leaves predict from it. */
static void h264_b_leaf_fill(RinMediaH264EncoderV1* enc, int px,
                             int py, const H264BLeaf* lf)
{
    int list;
    for (list = 0; list < 2; ++list) {
        int8_t* refg;
        int16_t *mvg, *mvdg;
        h264_b_grids(enc, list, &refg, &mvg, &mvdg);
        h264_part_grid_fill_g(enc, refg, mvg, mvdg, px, py, lf->bw,
                              lf->bh, lf->ref[list], lf->mv[list][0],
                              lf->mv[list][1], 0, 0);
    }
}

static void h264_b_leaf_from(H264BLeaf* lf, int bx, int by, int bw,
                             int bh, int unit, int dir,
                             const H264BChoice* c)
{
    memset(lf, 0, sizeof(*lf));
    lf->bx = bx;
    lf->by = by;
    lf->bw = bw;
    lf->bh = bh;
    lf->unit = unit;
    lf->dir = dir;
    lf->ref[0] = dir == 1 ? -1 : c->ref[0];
    lf->ref[1] = dir == 0 ? -1 : c->ref[1];
    memcpy(lf->mv, c->mv, sizeof(lf->mv));
}

/* The 16x16 assignment for one direction, from a searched leaf. */
static void h264_b_assign_16(H264BPlan* bp, int dir,
                             const H264BLeafME* me)
{
    memset(bp, 0, sizeof(*bp));
    bp->mb_type = 1 + dir;
    bp->nunits = 1;
    bp->nleaf = 1;
    h264_b_leaf_from(&bp->leaf[0], 0, 0, 4, 4, 0, dir, &me->c[dir]);
}

/* A two-partition assignment (16x8 when split16x8, else 8x16):
 * each partition searches both directions and keeps its own
 * winner; every direction pair has a Table 7-11 type. */
static void h264_b_assign_pair(RinMediaH264EncoderV1* enc,
                               const H264Frame* frame, int mbx,
                               int mby, int split16x8,
                               const int seed[2][2], H264BPlan* bp)
{
    int k, t;
    memset(bp, 0, sizeof(*bp));
    bp->nunits = 2;
    bp->nleaf = 2;
    for (k = 0; k < 2; ++k) {
        int bx = split16x8 ? 0 : 2 * k, by = split16x8 ? 2 * k : 0;
        int bw = split16x8 ? 4 : 2, bh = split16x8 ? 2 : 4;
        H264BLeafME me;
        h264_b_me_leaf(enc, frame, mbx * 4 + bx, mby * 4 + by, bw, bh,
                       seed, 0, -1, 3, &me);
        h264_b_leaf_from(&bp->leaf[k], bx, by, bw, bh, k, me.best,
                         &me.c[me.best]);
        h264_b_leaf_fill(enc, mbx * 4 + bx, mby * 4 + by,
                         &bp->leaf[k]);
    }
    bp->mb_type = 4;
    for (t = 0; t < 18; ++t)
        if (((t & 1) == 0) == (split16x8 != 0) &&
            h264_b_pair_dir[t][0] == bp->leaf[0].dir &&
            h264_b_pair_dir[t][1] == bp->leaf[1].dir)
            bp->mb_type = 4 + t;
}

/* The B_8x8 assignment: per sub-block, B_Direct_8x8 against the
 * 8x8 search's winning direction and its splits (8x4 / 4x8 / 4x4
 * in that direction, sharing the sub-block's references), priced
 * SAD + lambda like the P tree's split choice; the macroblock
 * choice among modes is exact RD through the trial writers. */
static void h264_b_assign_8x8(RinMediaH264EncoderV1* enc,
                              const H264Frame* frame, int mbx, int mby,
                              const int seed[2][2], H264BPlan* bp)
{
    static const int8_t sub_dx[4][4] = {
        {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 1, 0, 0}, {0, 1, 0, 1}};
    static const int8_t sub_dy[4][4] = {
        {0, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 0, 0}, {0, 0, 1, 1}};
    static const int8_t sub_bw[4][4] = {
        {2, 0, 0, 0}, {2, 2, 0, 0}, {1, 1, 0, 0}, {1, 1, 1, 1}};
    static const int8_t sub_bh[4][4] = {
        {2, 0, 0, 0}, {1, 1, 0, 0}, {2, 2, 0, 0}, {1, 1, 1, 1}};
    static const int8_t sub_n[4] = {1, 2, 2, 4};
    const int64_t lambda = h264_lambda_q10((int)enc->mb_qp) >> 10;
    int s;
    memset(bp, 0, sizeof(*bp));
    bp->mb_type = 22;
    bp->nunits = 4;
    for (s = 0; s < 4; ++s) {
        int sx = 2 * (s & 1), sy = 2 * (s >> 1);
        int px = mbx * 4 + sx, py = mby * 4 + sy;
        H264BLeafME me;
        uint8_t pred[256], pred_u[64], pred_v[64];
        int64_t direct_cost, best_cost;
        int dir, best_shape = 0, t, q;
        H264BLeaf best_leaf[4], leaf8;
        int best_n = 1;
        h264_b_direct_unit(enc, px, py, 2, 2, 0, pred, pred_u,
                           pred_v);
        direct_cost = h264_b_pred_sad(frame, px * 4, py * 4, 8, 8,
                                      pred, pred_u, pred_v);
        h264_b_me_leaf(enc, frame, px, py, 2, 2, seed, 0, -1, 3, &me);
        dir = me.best;
        best_cost = me.c[dir].cost + lambda * 2;
        h264_b_leaf_from(&leaf8, sx, sy, 2, 2, s, dir, &me.c[dir]);
        best_leaf[0] = leaf8;
        for (t = 1; t < 4; ++t) {
            int64_t cost = lambda * (4 * (sub_n[t] - 1) + 2);
            H264BLeaf tl[4];
            int sub_seed[2][2];
            memcpy(sub_seed, me.c[dir].mv, sizeof(sub_seed));
            /* Price the split from the 8x8 winner's grid state. */
            h264_b_leaf_fill(enc, px, py, &leaf8);
            for (q = 0; q < sub_n[t]; ++q) {
                H264BLeafME lme;
                int lx = sx + sub_dx[t][q], ly = sy + sub_dy[t][q];
                h264_b_me_leaf(enc, frame, mbx * 4 + lx, mby * 4 + ly,
                               sub_bw[t][q], sub_bh[t][q],
                               (const int (*)[2])sub_seed, 0,
                               me.c[dir].ref[0], dir == 2 ? 3
                                               : dir == 0 ? 1
                                                          : 2,
                               &lme);
                cost += lme.c[dir].cost;
                h264_b_leaf_from(&tl[q], lx, ly, sub_bw[t][q],
                                 sub_bh[t][q], s, dir, &lme.c[dir]);
                h264_b_leaf_fill(enc, mbx * 4 + lx, mby * 4 + ly,
                                 &tl[q]);
            }
            if (cost < best_cost) {
                best_cost = cost;
                best_shape = t;
                best_n = sub_n[t];
                memcpy(best_leaf, tl, sizeof(tl));
            }
        }
        if (direct_cost <= best_cost) {
            bp->sub_type[s] = 0;
            bp->dux[bp->ndunit] = sx;
            bp->duy[bp->ndunit] = sy;
            bp->duw[bp->ndunit] = 2;
            bp->duh[bp->ndunit] = 2;
            bp->ndunit++;
            h264_b_direct_unit(enc, px, py, 2, 2, 1, pred, pred_u,
                               pred_v);
        } else {
            bp->sub_type[s] = h264_b_sub_type_of[best_shape][dir];
            /* Leave the winning shape in the grids. */
            for (q = 0; q < best_n; ++q) {
                bp->leaf[bp->nleaf++] = best_leaf[q];
                h264_b_leaf_fill(enc, mbx * 4 + best_leaf[q].bx,
                                 mby * 4 + best_leaf[q].by,
                                 &best_leaf[q]);
            }
        }
    }
}

/* Plan one B macroblock from an assignment: clear the
 * macroblock's grids, derive the direct units first, then each
 * explicit leaf's predictors from the grids (previous
 * macroblocks plus this one's direct units and earlier leaves --
 * a decoder's exact view), compensate, fill, and run the shared
 * residual machinery. Returns 1 when every coded level is zero. */
static int h264_b_mb_plan(RinMediaH264EncoderV1* enc,
                          const H264Frame* frame, int mbx, int mby,
                          H264BPlan* bp, H264MbPlan* plan)
{
    uint8_t pred[256], pred_u[64], pred_v[64];
    const int gw = (int)(enc->mb_width * 4u);
    int k, i, list, all_zero;
    plan->is_inter = 1;
    plan->is_i4 = 0;
    plan->qp = (int)enc->mb_qp;
    plan->cbp_luma = 0;
    plan->chroma.mode = 0;
    plan->chroma.cbp_chroma = 0;
    for (list = 0; list < 2; ++list) {
        int8_t* refg;
        int16_t *mvg, *mvdg;
        h264_b_grids(enc, list, &refg, &mvg, &mvdg);
        h264_part_grid_fill_g(enc, refg, mvg, mvdg, mbx * 4, mby * 4,
                              4, 4, -1, 0, 0, 0, 0);
    }
    for (i = 0; i < 16; ++i)
        enc->b_direct4[(mby * 4 + (i >> 2)) * gw + mbx * 4 + (i & 3)] =
            0u;
    for (k = 0; k < bp->ndunit; ++k)
        h264_b_direct_unit(enc, mbx * 4 + bp->dux[k],
                           mby * 4 + bp->duy[k], bp->duw[k], bp->duh[k],
                           1, pred, pred_u, pred_v);
    for (k = 0; k < bp->nleaf; ++k) {
        H264BLeaf* lf = &bp->leaf[k];
        int px = mbx * 4 + lf->bx, py = mby * 4 + lf->by;
        for (list = 0; list < 2; ++list) {
            int8_t* refg;
            int16_t *mvg, *mvdg;
            if (lf->ref[list] < 0) continue;
            h264_b_grids(enc, list, &refg, &mvg, &mvdg);
            h264_part_mvp_g(enc, refg, mvg, px, py, lf->bw, lf->bh,
                            lf->ref[list], &lf->mvp[list][0],
                            &lf->mvp[list][1]);
            h264_part_grid_fill_g(
                enc, refg, mvg, mvdg, px, py, lf->bw, lf->bh,
                lf->ref[list], lf->mv[list][0], lf->mv[list][1],
                lf->mv[list][0] - lf->mvp[list][0],
                lf->mv[list][1] - lf->mvp[list][1]);
        }
        h264_b_mc_rect(enc, lf->ref[0], lf->mv[0][0], lf->mv[0][1],
                       lf->ref[1], lf->mv[1][0], lf->mv[1][1], px * 4,
                       py * 4, lf->bw * 4, lf->bh * 4, pred, pred_u,
                       pred_v);
    }
    all_zero = h264_inter_residual(enc, frame, mbx, mby, pred, pred_u,
                                   pred_v, plan);
    enc->mb_kind[mby * (int)enc->mb_width + mbx] = 1u;
    for (i = 0; i < 16; ++i)
        enc->i4_modes[(mby * 4 + (i >> 2)) * gw + mbx * 4 + (i & 3)] =
            0xffu;
    return all_zero;
}

/* The first leaf of one unit that uses one list, or -1. */
static int h264_b_unit_leaf(const H264BPlan* bp, int unit, int list)
{
    int k;
    for (k = 0; k < bp->nleaf; ++k)
        if (bp->leaf[k].unit == unit && bp->leaf[k].ref[list] >= 0)
            return k;
    return -1;
}

/* Write one B macroblock (either entropy mode): sub types, all
 * list-0 reference indices (list 1 has exactly one active
 * reference, so it carries none), all list-0 motion differences,
 * all list-1 differences, then the shared residual walk (clause
 * 7.3.5). The plan's grids already hold the macroblock's final
 * motion, which the CABAC contexts read exactly as a decoder's
 * in-order derivation leaves them for every left/above neighbour
 * a context consults. */
static void h264_write_mb_b(RinMediaH264EncoderV1* enc, H264Writer* w,
                            H264CabacEnc* cab, const H264BPlan* bp,
                            const H264MbPlan* plan, int mbx, int mby,
                            int chain_qp, int commit)
{
    uint8_t cdc = 0;
    int has_delta = plan->cbp_luma != 0 || plan->chroma.cbp_chroma != 0;
    int k, s, u, list;
    if (cab != NULL) {
        cab->cur_cbp_luma = plan->cbp_luma;
        cab->cur_cbp_chroma = plan->chroma.cbp_chroma;
        cab_write_mb_type_b(cab, enc, mbx, mby, bp->mb_type);
        if (bp->mb_type == 22)
            for (s = 0; s < 4; ++s)
                cab_write_sub_mb_type_b(cab, bp->sub_type[s]);
        if (enc->b_cur_l0_count > 1u)
            for (u = 0; u < bp->nunits; ++u) {
                k = h264_b_unit_leaf(bp, u, 0);
                if (k >= 0)
                    cab_write_ref_idx_g(
                        cab, enc, enc->part_ref, enc->part_mv,
                        mbx * 4 + bp->leaf[k].bx,
                        mby * 4 + bp->leaf[k].by, bp->leaf[k].ref[0]);
            }
        for (list = 0; list < 2; ++list) {
            int8_t* refg;
            int16_t *mvg, *mvdg;
            h264_b_grids(enc, list, &refg, &mvg, &mvdg);
            for (k = 0; k < bp->nleaf; ++k) {
                const H264BLeaf* lf = &bp->leaf[k];
                if (lf->ref[list] < 0) continue;
                cab_write_mvd_g(cab, enc, refg, mvdg, mbx * 4 + lf->bx,
                                mby * 4 + lf->by, 0,
                                lf->mv[list][0] - lf->mvp[list][0]);
                cab_write_mvd_g(cab, enc, refg, mvdg, mbx * 4 + lf->bx,
                                mby * 4 + lf->by, 1,
                                lf->mv[list][1] - lf->mvp[list][1]);
            }
        }
        cab_write_cbp(cab, enc, mbx, mby, plan->cbp_luma,
                      plan->chroma.cbp_chroma);
        if (has_delta)
            cab_write_qp_delta(cab, enc, mbx, mby, plan->qp - chain_qp);
        h264_write_luma_blocks_full(enc, w, cab, plan, mbx, mby, 0);
        h264_write_chroma_residual(enc, w, cab, &plan->chroma, mbx,
                                   mby, 0, &cdc);
        if (commit)
            cab_commit_mb(
                enc, mby * (int)enc->mb_width + mbx,
                (uint8_t)((has_delta ? H264_CAB_FLAG_QPD : 0u) |
                          (bp->mb_type == 0 ? H264_CAB_FLAG_DIRECT
                                            : 0u) |
                          cdc),
                plan->cbp_luma, plan->chroma.cbp_chroma, 0,
                has_delta ? plan->qp - chain_qp : 0, 0, 0);
        return;
    }
    hw_ue(w, (uint32_t)bp->mb_type);
    if (bp->mb_type == 22)
        for (s = 0; s < 4; ++s) hw_ue(w, (uint32_t)bp->sub_type[s]);
    if (enc->b_cur_l0_count > 1u)
        for (u = 0; u < bp->nunits; ++u) {
            k = h264_b_unit_leaf(bp, u, 0);
            if (k >= 0)
                hw_te_ref(w, enc->b_cur_l0_count - 1u,
                          (uint32_t)bp->leaf[k].ref[0]);
        }
    for (list = 0; list < 2; ++list)
        for (k = 0; k < bp->nleaf; ++k) {
            const H264BLeaf* lf = &bp->leaf[k];
            if (lf->ref[list] < 0) continue;
            hw_se(w, lf->mv[list][0] - lf->mvp[list][0]);
            hw_se(w, lf->mv[list][1] - lf->mvp[list][1]);
        }
    hw_ue(w, h264_cbp_code(plan->cbp_luma |
                               (plan->chroma.cbp_chroma << 4),
                           0));
    if (has_delta) hw_se(w, plan->qp - chain_qp);
    h264_write_luma_blocks_full(enc, w, NULL, plan, mbx, mby, 0);
    h264_write_chroma_residual(enc, w, NULL, &plan->chroma, mbx, mby, 0,
                               &cdc);
}

/* Encode one macroblock of a B picture: B_Skip first (the direct
 * prediction, legal only when its residual vanishes at the
 * running QP, the same discipline as P_Skip), then
 * B_Direct_16x16, the three 16x16 directions and -- when
 * sub_partitions is enabled -- 16x8, 8x16 and B_8x8, each priced
 * by an exact trial write, then the intra paths; keep the RD
 * winner. The QP discipline mirrors the P path: the skip trial
 * at the running QP, the coded trials at the macroblock's target
 * QP, so the AQ delta chain runs inside B slices unchanged. */
static int h264_encode_mb_b(RinMediaH264EncoderV1* enc, H264Writer* w,
                            H264CabacEnc* cab, const H264Frame* frame,
                            int mbx, int mby, uint32_t* skip_run,
                            int chain_qp)
{
    H264MbSnapshot snap;
    H264Writer cw;
    H264MbPlan plan;
    H264BPlan cand[7], best_bp;
    int ncand = 0, ci;
    int64_t best_cost = -1, cost;
    int best_kind = 0; /* 0 = inter (best_bp), 1 = skip, 2 = intra */
    const int target_qp =
        h264_mb_target_qp(enc, mby * (int)enc->mb_width + mbx);
    const int is_last = mbx + 1 == (int)enc->mb_width &&
                        mby + 1 == (int)enc->mb_height;
    H264BPlan direct;
    memset(&direct, 0, sizeof(direct));
    direct.mb_type = 0;
    direct.nunits = 1;
    direct.ndunit = 1;
    direct.duw[0] = 4;
    direct.duh[0] = 4;
    h264_mb_snapshot_take(enc, &snap, mbx, mby);
    /* B_Skip trial at the running QP. */
    h264_set_mb_qp(enc, chain_qp);
    {
        H264BPlan bp = direct;
        if (h264_b_mb_plan(enc, frame, mbx, mby, &bp, &plan)) {
            best_cost = h264_rd_cost_bits(
                h264_mb_sse(enc, frame, mbx, mby), 2, chain_qp);
            best_kind = 1;
        }
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    /* Candidate assignments at the target QP. Each mode's search
     * starts from the snapshot (its tentative grid fills are its
     * own), and the assignment is kept for the exact trial. */
    h264_set_mb_qp(enc, target_qp);
    cand[ncand++] = direct;
    {
        static const int zero_seed[2][2] = {{0, 0}, {0, 0}};
        H264BLeafME me;
        int seed[2][2];
        int d;
        h264_b_me_leaf(enc, frame, mbx * 4, mby * 4, 4, 4, zero_seed,
                       1, -1, 3, &me);
        for (d = 0; d < 3; ++d)
            h264_b_assign_16(&cand[ncand++], d, &me);
        seed[0][0] = me.c[0].mv[0][0];
        seed[0][1] = me.c[0].mv[0][1];
        seed[1][0] = me.c[1].mv[1][0];
        seed[1][1] = me.c[1].mv[1][1];
        if (enc->part_enabled != 0u) {
            int m;
            for (m = 0; m < 3; ++m) {
                h264_mb_snapshot_restore(enc, &snap, mbx, mby);
                if (m == 0)
                    h264_b_assign_pair(enc, frame, mbx, mby, 1,
                                       (const int (*)[2])seed,
                                       &cand[ncand]);
                else if (m == 1)
                    h264_b_assign_pair(enc, frame, mbx, mby, 0,
                                       (const int (*)[2])seed,
                                       &cand[ncand]);
                else
                    h264_b_assign_8x8(enc, frame, mbx, mby,
                                      (const int (*)[2])seed,
                                      &cand[ncand]);
                ncand++;
            }
        }
    }
    for (ci = 0; ci < ncand; ++ci) {
        H264BPlan bp = cand[ci];
        h264_mb_snapshot_restore(enc, &snap, mbx, mby);
        h264_b_mb_plan(enc, frame, mbx, mby, &bp, &plan);
        memset(&cw, 0, sizeof(cw));
        if (cab != NULL) {
            H264CabacEnc clone = *cab;
            clone.w = &cw;
            h264_write_mb_b(enc, &cw, &clone, &bp, &plan, mbx, mby,
                            chain_qp, 0);
        } else {
            h264_write_mb_b(enc, &cw, NULL, &bp, &plan, mbx, mby,
                            chain_qp, 0);
        }
        cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                                 h264_writer_bits(&cw), target_qp);
        if (best_cost < 0 || cost < best_cost) {
            best_cost = cost;
            best_kind = 0;
            best_bp = cand[ci];
        }
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    /* Intra trial (the configured intra policy). */
    memset(&cw, 0, sizeof(cw));
    if (cab != NULL) {
        H264CabacEnc clone = *cab;
        clone.w = &cw;
        h264_encode_mb_intra(enc, &cw, &clone, frame, mbx, mby, 1,
                             chain_qp, 0);
    } else {
        h264_encode_mb_intra(enc, &cw, NULL, frame, mbx, mby, 1,
                             chain_qp, 0);
    }
    cost = h264_rd_cost_bits(h264_mb_sse(enc, frame, mbx, mby),
                             h264_writer_bits(&cw), target_qp);
    if (cost < best_cost) {
        best_cost = cost;
        best_kind = 2;
    }
    h264_mb_snapshot_restore(enc, &snap, mbx, mby);
    if (best_kind == 1) {
        H264BPlan bp = direct;
        h264_set_mb_qp(enc, chain_qp);
        h264_b_mb_plan(enc, frame, mbx, mby, &bp, &plan);
        enc->mb_kind[mby * (int)enc->mb_width + mbx] = 2u;
        if (w->out != NULL) enc->stat_mb_skip++;
        if (cab != NULL) {
            cab_write_skip_flag(cab, enc, mbx, mby, 1);
            cab_commit_mb(enc, mby * (int)enc->mb_width + mbx,
                          (uint8_t)(H264_CAB_FLAG_SKIP |
                                    H264_CAB_FLAG_DIRECT),
                          0, 0, 0, 0, 0, 0);
            cab_terminate(cab, is_last);
        } else {
            (*skip_run)++;
        }
        return chain_qp;
    }
    if (cab != NULL) {
        cab_write_skip_flag(cab, enc, mbx, mby, 0);
    } else {
        hw_ue(w, *skip_run);
        *skip_run = 0;
    }
    if (best_kind == 0) {
        h264_set_mb_qp(enc, target_qp);
        h264_b_mb_plan(enc, frame, mbx, mby, &best_bp, &plan);
        h264_write_mb_b(enc, w, cab, &best_bp, &plan, mbx, mby,
                        chain_qp, 1);
        if (w->out != NULL) {
            int k, uses0 = 0, uses1 = 0, mr = 0, q4 = 0;
            enc->stat_mb_inter++;
            if (best_bp.mb_type == 0) {
                enc->stat_mb_b_direct++;
            } else {
                for (k = 0; k < best_bp.nleaf; ++k) {
                    if (best_bp.leaf[k].ref[0] >= 0) uses0 = 1;
                    if (best_bp.leaf[k].ref[1] >= 0) uses1 = 1;
                    if (best_bp.leaf[k].ref[0] > 0) mr = 1;
                    if (best_bp.leaf[k].bw == 1 &&
                        best_bp.leaf[k].bh == 1)
                        q4 = 1;
                }
                if (best_bp.ndunit > 0 || (uses0 && uses1))
                    enc->stat_mb_b_bi++;
                else if (uses0)
                    enc->stat_mb_b_l0++;
                else
                    enc->stat_mb_b_l1++;
                if (best_bp.mb_type >= 4 && best_bp.mb_type <= 21) {
                    if ((best_bp.mb_type & 1) == 0)
                        enc->stat_mb_p16x8++;
                    else
                        enc->stat_mb_p8x16++;
                } else if (best_bp.mb_type == 22) {
                    enc->stat_mb_p8x8++;
                    if (q4) enc->stat_mb_p4x4++;
                }
                if (mr) enc->stat_mb_multiref++;
            }
        }
        if (cab != NULL) cab_terminate(cab, is_last);
        return (plan.cbp_luma != 0 || plan.chroma.cbp_chroma != 0)
                   ? target_qp
                   : chain_qp;
    }
    {
        int next = h264_encode_mb_intra(enc, w, cab, frame, mbx, mby, 1,
                                        chain_qp, 1);
        int list, i;
        const int gw = (int)(enc->mb_width * 4u);
        /* The macroblock's blocks are intra in both lists. */
        for (list = 0; list < 2; ++list) {
            int8_t* refg;
            int16_t *mvg, *mvdg;
            h264_b_grids(enc, list, &refg, &mvg, &mvdg);
            h264_part_grid_fill_g(enc, refg, mvg, mvdg, mbx * 4,
                                  mby * 4, 4, 4, -1, 0, 0, 0, 0);
        }
        for (i = 0; i < 16; ++i)
            enc->b_direct4[(mby * 4 + (i >> 2)) * gw + mbx * 4 +
                           (i & 3)] = 0u;
        if (cab != NULL) cab_terminate(cab, is_last);
        return next;
    }
}

/* The pic_init_qp every PPS carries. In fixed-QP mode it is the
 * configured QP and slice_qp_delta is always 0, exactly as before
 * rate control existed. In rate-control mode pic_init_qp is fixed
 * at init (the initial QP estimate) for the whole stream, and each
 * slice's slice_qp_delta carries that picture's chosen QP relative
 * to it; the frame QP itself lives in enc->qp while the picture is
 * coded, so every quantiser / lambda consumer follows it. */
static uint32_t h264_pic_init_qp(const RinMediaH264EncoderV1* enc)
{
    return enc->rc_enabled ? enc->rc_pic_init_qp : enc->qp;
}

static int32_t h264_slice_qp_delta(const RinMediaH264EncoderV1* enc)
{
    if (enc->rc_enabled)
        return (int32_t)enc->qp - (int32_t)enc->rc_pic_init_qp;
    /* Fixed-QP B pictures code 2 QP coarser than the configured
     * QP (see max_b_frames in the header); anchors stay at the
     * configured QP, so the delta is the B offset or 0. */
    if (enc->max_b != 0u)
        return (int32_t)enc->qp - (int32_t)enc->config_qp;
    return 0;
}

/* pic_order_cnt_lsb of the picture being coded (8 bits in B
 * mode; the full POC's low byte, wrapping every 128 pictures). */
static uint32_t h264_b_poc_lsb(const RinMediaH264EncoderV1* enc)
{
    return (uint32_t)(enc->b_cur_poc & 255);
}

/* Parameter sets and slice header */
static void h264_write_sps(RinMediaH264EncoderV1* enc, H264Writer* w)
{
    hw_nal_begin(w, 3, 7);
    /* profile_idc: Baseline (66) for CAVLC, Main (77) for CABAC --
     * Main is the lowest profile that permits
     * entropy_coding_mode_flag 1. The remaining SPS fields are
     * identical in meaning (and in syntax) for the two profiles. */
    /* B pictures also force Main: Baseline permits neither
     * CABAC nor B slices. */
    hw_u(w, enc->entropy_mode == RIN_MEDIA_H264_ENTROPY_CABAC ||
                    enc->max_b != 0u
                ? 77u
                : 66u,
         8);
    hw_u(w, enc->max_b != 0u ? 0x40u : 0xe0u,
         8); /* constraint_set flags (B mode claims only the
              * Main constraint set) */
    hw_u(w, 30u, 8);   /* level_idc 3.0 */
    hw_ue(w, 0u);      /* seq_parameter_set_id */
    hw_ue(w, 0u);      /* log2_max_frame_num_minus4 */
    if (enc->max_b != 0u) {
        hw_ue(w, 0u); /* pic_order_cnt_type = 0 */
        hw_ue(w, 4u); /* log2_max_pic_order_cnt_lsb_minus4: 8-bit
                       * LSB, wrapping every 128 pictures; anchor
                       * spacing of at most 4 keeps every reference
                       * POC gap far below the 64-picture MSB
                       * derivation bound, at any GOP length */
    } else {
        hw_ue(w, 2u); /* pic_order_cnt_type = 2 (no POC in slice) */
    }
    /* max_num_ref_frames: 1 in the original subset; the resolved
     * max_ref_frames when the slice-34 features are engaged. */
    hw_ue(w, enc->max_refs);
    hw_u(w, 0u, 1);    /* gaps_in_frame_num_value_allowed_flag */
    hw_ue(w, enc->mb_width - 1u);
    hw_ue(w, enc->mb_height - 1u);
    hw_u(w, 1u, 1);    /* frame_mbs_only_flag */
    hw_u(w, 1u, 1);    /* direct_8x8_inference_flag */
    hw_u(w, 0u, 1);    /* frame_cropping_flag */
    if (enc->max_b == 0u) {
        hw_u(w, 0u, 1); /* vui_parameters_present_flag */
    } else {
        /* VUI carrying only the bitstream restriction a decoder
         * needs to size its reorder buffer (clause E.1.1). */
        hw_u(w, 1u, 1); /* vui_parameters_present_flag */
        hw_u(w, 0u, 1); /* aspect_ratio_info_present_flag */
        hw_u(w, 0u, 1); /* overscan_info_present_flag */
        hw_u(w, 0u, 1); /* video_signal_type_present_flag */
        hw_u(w, 0u, 1); /* chroma_loc_info_present_flag */
        hw_u(w, 0u, 1); /* timing_info_present_flag */
        hw_u(w, 0u, 1); /* nal_hrd_parameters_present_flag */
        hw_u(w, 0u, 1); /* vcl_hrd_parameters_present_flag */
        hw_u(w, 0u, 1); /* pic_struct_present_flag */
        hw_u(w, 1u, 1); /* bitstream_restriction_flag */
        hw_u(w, 1u, 1); /* motion_vectors_over_pic_boundaries */
        hw_ue(w, 0u);   /* max_bytes_per_pic_denom */
        hw_ue(w, 0u);   /* max_bits_per_mb_denom */
        hw_ue(w, 16u);  /* log2_max_mv_length_horizontal */
        hw_ue(w, 16u);  /* log2_max_mv_length_vertical */
        /* max_num_reorder_frames (clause E.2.1) counts, for any
         * picture, the pictures that precede it in decoding
         * order and follow it in output order. With no pyramid
         * only the following anchor ever does that to a B
         * picture, so the exact value is 1 for every
         * max_b_frames -- the value x264 writes for the same
         * structure (verified from its stream headers), not
         * max_b_frames. */
        hw_ue(w, 1u); /* max_num_reorder_frames */
        hw_ue(w, enc->max_refs + enc->max_b);
        /* max_dec_frame_buffering: the reference anchors plus
         * the B pictures that can be waiting for output */
    }
    hw_rbsp_trailing(w);
}

static void h264_write_pps(RinMediaH264EncoderV1* enc, H264Writer* w)
{
    hw_nal_begin(w, 3, 8);
    hw_ue(w, 0u); /* pic_parameter_set_id */
    hw_ue(w, 0u); /* seq_parameter_set_id */
    hw_u(w, enc->entropy_mode == RIN_MEDIA_H264_ENTROPY_CABAC ? 1u : 0u,
         1); /* entropy_coding_mode_flag */
    hw_u(w, 0u, 1); /* bottom_field_pic_order_in_frame_present_flag */
    hw_ue(w, 0u);   /* num_slice_groups_minus1 */
    /* num_ref_idx_l0_default_active_minus1: the resolved
     * reference count minus one (0 in the original subset), so
     * P slices need no active-count override. */
    hw_ue(w, enc->max_refs - 1u);
    hw_ue(w, 0u);   /* num_ref_idx_l1_default_active_minus1 */
    hw_u(w, 0u, 1); /* weighted_pred_flag */
    hw_u(w, 0u, 2); /* weighted_bipred_idc */
    hw_se(w, (int32_t)h264_pic_init_qp(enc) - 26); /* pic_init_qp */
    hw_se(w, 0);                     /* pic_init_qs_minus26 */
    hw_se(w, 0);                     /* chroma_qp_index_offset */
    hw_u(w, 1u, 1); /* deblocking_filter_control_present_flag */
    hw_u(w, 0u, 1); /* constrained_intra_pred_flag */
    hw_u(w, 0u, 1); /* redundant_pic_cnt_present_flag */
    hw_rbsp_trailing(w);
}

static void h264_write_slice_header(RinMediaH264EncoderV1* enc,
                                    H264Writer* w)
{
    hw_nal_begin(w, 3, 5); /* IDR slice */
    hw_ue(w, 0u);          /* first_mb_in_slice */
    hw_ue(w, 2u);          /* slice_type: I */
    hw_ue(w, 0u);          /* pic_parameter_set_id */
    hw_u(w, 0u, 4);        /* frame_num (log2_max_frame_num = 4) */
    hw_ue(w, enc->idr_pic_id);
    /* pic_order_cnt_type == 2: no POC fields. In B mode the IDR
     * carries POC 0 (its own GOP epoch starts here). */
    if (enc->max_b != 0u) hw_u(w, h264_b_poc_lsb(enc), 8);
    /* dec_ref_pic_marking (IDR): */
    hw_u(w, 0u, 1); /* no_output_of_prior_pics_flag */
    hw_u(w, 0u, 1); /* long_term_reference_flag */
    hw_se(w, h264_slice_qp_delta(enc)); /* slice_qp_delta */
    hw_ue(w, 1u);   /* disable_deblocking_filter_idc = 1: the decoder
                     * output is then exactly the encoder's
                     * reconstruction, which the tests rely on. */
}

static void h264_write_slice_header_p(RinMediaH264EncoderV1* enc,
                                      H264Writer* w, uint32_t frame_num)
{
    hw_nal_begin(w, 3, 1); /* non-IDR slice, reference picture */
    hw_ue(w, 0u);          /* first_mb_in_slice */
    hw_ue(w, 0u);          /* slice_type: P */
    hw_ue(w, 0u);          /* pic_parameter_set_id */
    hw_u(w, frame_num, 4); /* frame_num (log2_max_frame_num = 4) */
    /* pic_order_cnt_type == 2: no POC fields. */
    if (enc->max_b != 0u) hw_u(w, h264_b_poc_lsb(enc), 8);
    hw_u(w, 0u, 1); /* num_ref_idx_active_override_flag: the PPS
                     * value (one active reference) stands */
    hw_u(w, 0u, 1); /* ref_pic_list_reordering_flag_l0 */
    /* dec_ref_pic_marking for a non-IDR picture is only the
     * adaptive flag: 0 selects the sliding window over the single
     * reference (the no_output / long_term flags exist only in IDR
     * slice headers). */
    hw_u(w, 0u, 1); /* adaptive_ref_pic_marking_mode_flag = 0 */
    /* cabac_init_idc is present for CABAC P slices (after
     * dec_ref_pic_marking, before slice_qp_delta); this encoder
     * fixes it at 0. I slices never carry it. */
    if (enc->entropy_mode == RIN_MEDIA_H264_ENTROPY_CABAC)
        hw_ue(w, 0u);
    hw_se(w, h264_slice_qp_delta(enc)); /* slice_qp_delta */
    hw_ue(w, 1u);   /* disable_deblocking_filter_idc = 1, as in the
                     * I slices: decoder output == reconstruction */
}

/* B slice header: a non-reference picture (nal_ref_idc 0, so no
 * dec_ref_pic_marking), spatial direct, and the exact active
 * counts -- list 0 the past anchors in the DPB, list 1 the
 * following anchor alone -- which truncate the default
 * POC-ordered lists of clause 8.2.4.2 to exactly the pictures
 * the encoder searched (without the override, list 0 would
 * continue into the future anchor and list 1 into the past). No
 * reordering, cabac_init_idc 0, deblocking disabled, as in every
 * slice this encoder writes. */
static void h264_write_slice_header_b(RinMediaH264EncoderV1* enc,
                                      H264Writer* w, uint32_t frame_num)
{
    hw_nal_begin(w, 0, 1); /* non-IDR slice, not a reference */
    hw_ue(w, 0u);          /* first_mb_in_slice */
    hw_ue(w, 1u);          /* slice_type: B (the P path likewise
                            * uses the plain, non-"all slices"
                            * value) */
    hw_ue(w, 0u);          /* pic_parameter_set_id */
    hw_u(w, frame_num, 4); /* the next reference's frame_num */
    hw_u(w, h264_b_poc_lsb(enc), 8); /* pic_order_cnt_lsb */
    hw_u(w, 1u, 1); /* direct_spatial_mv_pred_flag */
    hw_u(w, 1u, 1); /* num_ref_idx_active_override_flag */
    hw_ue(w, enc->b_cur_l0_count - 1u); /* l0 active minus1 */
    hw_ue(w, 0u);                       /* l1 active minus1 */
    hw_u(w, 0u, 1); /* ref_pic_list_reordering_flag_l0 */
    hw_u(w, 0u, 1); /* ref_pic_list_reordering_flag_l1 */
    if (enc->entropy_mode == RIN_MEDIA_H264_ENTROPY_CABAC)
        hw_ue(w, 0u); /* cabac_init_idc */
    hw_se(w, h264_slice_qp_delta(enc)); /* slice_qp_delta */
    hw_ue(w, 1u); /* disable_deblocking_filter_idc = 1 */
}

/* Rate control (frame-level, VBV-style)
 *
 * Model: a decoder buffer of rc_vbv_bits capacity fills at the
 * target bitrate and drains by one picture per frame interval.
 * The level is tracked with the ACTUAL emitted bits of every
 * picture (counted exactly by the two-pass writer), never with
 * estimates; estimates only steer the QP choice. Level invariant:
 * 0 <= level <= capacity, maintained by clamping; bits discarded
 * by the clamp accumulate in rc_clamped_bits and surface in the
 * stats, so a stream that overruns the model (a frame too large
 * for the buffer even at max_qp, or too small at min_qp) is
 * visible to the caller instead of silently absorbed.
 *
 * Per picture the controller works in the QP domain, not the
 * bits domain (a budget-first controller was measured first and
 * rejected: forcing each picture to a bit budget starves intra
 * pictures relative to the fixed-QP allocation at the same total
 * rate and cost 0.5-1.4 dB across the test sequences):
 *   1. an equilibrium QP is solved from per-type complexity
 *      estimates X = bits * 2^(qp/6) (bits halve per +6 QP in this
 *      quantiser family), tracked separately for intra and inter
 *      pictures from measured pictures (exponential blend 0.6 new
 *      / 0.4 old; replaced outright after a scene cut, whose
 *      content the old estimate does not describe). The
 *      equilibrium is the constant-QP point where the GOP's
 *      average picture cost equals one frame interval of target
 *      bits, with inter pictures priced 2 QP coarser than intra
 *      pictures -- so the I:P bit ratio stays the one the content
 *      itself dictates at a shared QP, as in fixed-QP coding.
 *      Before any inter measurement exists, X_inter seeds at
 *      X_intra / 6 (the conservative end of the 6-10x I:P ratio
 *      measured on this encoder's content). Before any intra
 *      measurement, X_intra seeds from the first picture's own
 *      source-domain intra cost (slice 33: the lookahead
 *      estimator's intra proxy times a fixed calibration --
 *      see h264_rc_seed_x's comment for the measurements that
 *      replaced the original flat ~1.0 bit/pixel seed, which
 *      survives only as the no-proxy fallback).
 *      The intra side of the equation uses the effective GOP
 *      length (pictures since the last IDR, capped by the
 *      configured interval), so a scene-cut storm is priced as
 *      the all-intra stream it is.
 *   2. the equilibrium is solved against a buffer-corrected
 *      average bitrate (the level's deviation from half capacity
 *      repaid at 35% per picture), which holds the long-run
 *      average on target while leaving the GOP's internal
 *      distribution to the QP-domain allocation.
 *   3. the result is clamped against the previous picture's QP
 *      (+-3 inter, +-6 IDR, +-10 scene-cut IDR), clamped to
 *      [min_qp, max_qp], and finally passed through the buffer
 *      guards, which override the step clamp: raise QP while the
 *      predicted picture exceeds the bits the buffer will hold
 *      (underflow guard), lower it while the predicted remainder
 *      would exceed capacity (overflow guard).
 *
 * The chosen QP is applied by setting enc->qp for the duration of
 * the picture (restored on failure), so quantisers, RD lambdas
 * and motion estimation all follow it, and it reaches the stream
 * as slice_qp_delta against the stream-fixed pic_init_qp. Rate
 * control changes only QP choice; reconstruction rules are
 * untouched, so decoder output still equals the encoder's
 * reconstruction bit-for-bit. The controllers in this section
 * are the causal ones; the optional lookahead planner (the
 * slice-32 section further down) replaces only the QP choice
 * when lookahead_frames is configured, reusing this section's
 * equilibrium, finish and update machinery. Macroblock-level
 * adaptive quantization (the AQ section)
 * is a separate, orthogonal layer: it redistributes quantization
 * between macroblocks around the picture QP this controller
 * picks, with offsets recentred to be neutral in the 2^(QP/6)
 * step domain the complexity model works in, so the controller's
 * calibration and its buffer accounting (which track actual
 * emitted bits) are unaffected in aggregate. The min_qp / max_qp
 * bounds bind the picture QP the controller picks; they do not
 * clamp the per-macroblock AQ offsets. */
#define H264_RC_DEFAULT_MIN_QP 10u
#define H264_RC_DEFAULT_MAX_QP 45u

static double h264_rc_tpf(const RinMediaH264EncoderV1* enc)
{
    return (double)enc->rc_target_bitrate / (double)enc->rc_frame_rate;
}

static double h264_rc_seed_x(const RinMediaH264EncoderV1* enc)
{
    return (double)enc->width * (double)enc->height *
           pow(2.0, 28.0 / 6.0);
}

/* Startup seed (slice 33): the flat seed above prices the
 * first picture at ~1.0 bit/pixel at QP 28 whatever the
 * content is. Measured on the corpus, that underestimates
 * noise's intra complexity by ~5x at the QP-28 reference (and
 * ~12x at its QP-44 operating point) while overestimating the
 * easy contents ~2.5x: at an 800 kbit/s target the noise
 * stream's first picture was coded at the QP floor, the
 * overspend drained the buffer, and the controller then sat
 * pinned at max_qp for ~29 pictures while the buffer crawled
 * back (slice-32 traces). The first picture's own intra cost
 * is computable from its source before it is coded -- it is
 * the lookahead estimator's intra proxy (defined with the
 * estimator below; declared here) -- and the proxy tracks the
 * frame's true complexity closely (per-content X/proxy at the
 * QP-28 reference measured 0.57..0.95 in slice 33, against the
 * flat seed's 0.11..2.52). The seed is the proxy times the
 * fixed calibration below: the QP-28-referenced factor for the
 * structured contents, chosen from the slice-33 sweep reported
 * in the README. */
#ifndef H264_RC_SEED_PROXY_FACTOR
#define H264_RC_SEED_PROXY_FACTOR 0.9
#endif
static double h264_la_intra_cost(const RinMediaH264EncoderV1* enc,
                                 const uint8_t* y, size_t sy,
                                 const uint8_t* u, size_t su,
                                 const uint8_t* v, size_t sv);

static double h264_rc_predict(double x, int qp)
{
    return x * pow(2.0, -(double)qp / 6.0);
}

/* The per-type complexity estimates. Before any intra
 * measurement the intra side is the first picture's own
 * proxy-derived seed when one has been taken (slice 33; see
 * h264_rc_seed_x's comment), else the historical flat seed
 * (X at ~1.0 bit/pixel at QP 28); inter seeds at intra / 6
 * before any inter measurement. */
static void h264_rc_complexities(const RinMediaH264EncoderV1* enc,
                                 double* xi_out, double* xp_out)
{
    double xi = (enc->rc_x_valid & 1u)
                    ? enc->rc_x_intra
                    : enc->rc_x_seed_intra > 0.0
                          ? enc->rc_x_seed_intra
                          : h264_rc_seed_x(enc);
    double xp = (enc->rc_x_valid & 2u)
                    ? enc->rc_x_inter
                    : xi / 6.0; /* conservative end of the measured
                                 * 6-10x I:P complexity ratio */
    *xi_out = xi;
    *xp_out = xp;
}

/* Rate-control picture classes are the RIN_MEDIA_H264_PICTURE_*
 * values. B is its own complexity class (slice 35): priced 2 QP
 * coarser than inter -- it is never referenced, so its distortion
 * does not propagate, and a P/B bit ratio near 1.3 at a shared
 * quality is what +2 QP expresses in this quantiser family --
 * and tracked from its own measured pictures, because a B
 * picture's cost at a shared QP is systematically below a P
 * picture's (two directions, nearer anchors) and one mixed
 * inter estimate would misprice both in alternation. Before any
 * B measurement it seeds at 0.65 of the inter estimate. */
static double h264_rc_x_b(const RinMediaH264EncoderV1* enc, double xp)
{
    return (enc->rc_x_valid & 4u) ? enc->rc_x_b : 0.65 * xp;
}

static double h264_rc_class_x(const RinMediaH264EncoderV1* enc, int cls)
{
    double xi, xp;
    h264_rc_complexities(enc, &xi, &xp);
    return cls == RIN_MEDIA_H264_PICTURE_I   ? xi
           : cls == RIN_MEDIA_H264_PICTURE_B ? h264_rc_x_b(enc, xp)
                                             : xp;
}

static double h264_rc_class_offset(int cls)
{
    return cls == RIN_MEDIA_H264_PICTURE_I   ? 0.0
           : cls == RIN_MEDIA_H264_PICTURE_B ? 4.0
                                             : 2.0;
}

/* Equilibrium QP for a GOP whose average picture cost must
 * equal `avg` bits: the constant-QP point of the GOP equation,
 * with inter pictures priced 2 QP coarser than intra pictures.
 * Both picture types solve the same equation, so the pair
 * (q, q + 2) is consistent. The intra side uses the effective
 * GOP length -- pictures since the last IDR, capped by the
 * configured interval -- so a scene-cut storm (an IDR every
 * picture) is priced as the all-intra stream it is, not as a
 * 30-picture GOP. */
static double h264_rc_equilibrium(const RinMediaH264EncoderV1* enc,
                                  double avg, int cls)
{
    uint32_t gop = enc->idr_interval >= 2u ? enc->idr_interval : 1u;
    int keyframe = cls == RIN_MEDIA_H264_PICTURE_I;
    double xi, xp;
    h264_rc_complexities(enc, &xi, &xp);
    if (gop == 1u) {
        double x_frame = h264_rc_class_x(enc, cls);
        return 6.0 * log2(x_frame / avg);
    }
    {
        double g = (double)gop;
        if (keyframe) {
            uint32_t eff = enc->rc_idr_credit + 1u;
            if (eff < gop) g = (double)eff;
        }
        if (enc->max_b != 0u) {
            /* The GOP average counts every picture: one IDR, and
             * of the rest a max_b / (max_b + 1) share of B
             * pictures at +4 and the remainder anchors at +2
             * (the P chain in front of an IDR makes the true B
             * share slightly smaller; the buffer correction
             * absorbs the difference, as it absorbs every other
             * composition approximation here). Every class
             * solves the same equation, so (q, q + 2, q + 4) is
             * consistent. */
            double b = (double)enc->max_b;
            double nb = (g - 1.0) * b / (b + 1.0);
            double np = (g - 1.0) - nb;
            double total = xi + np * xp * pow(2.0, -2.0 / 6.0) +
                           nb * h264_rc_x_b(enc, xp) *
                               pow(2.0, -4.0 / 6.0);
            return 6.0 * log2(total / (g * avg)) +
                   h264_rc_class_offset(cls);
        }
        if (keyframe) {
            return 6.0 * log2((xi + (g - 1.0) * xp * pow(2.0, -2.0 / 6.0)) /
                              (g * avg));
        }
        return 6.0 * log2((xi * pow(2.0, 2.0 / 6.0) + (g - 1.0) * xp) /
                          (g * avg)) +
               2.0;
    }
}

/* Shared tail of every controller: round, clamp against the
 * previous picture's QP (+-3 inter, +-6 IDR, +-10 scene-cut
 * IDR), clamp to [min_qp, max_qp], and -- when a buffer model
 * runs (cap > 0) -- pass through the buffer guards, which
 * override the step clamp. The underflow guard (never promise
 * a picture the buffer cannot hold) runs in every buffered
 * mode. The overflow guard (never leave the buffer fuller
 * than capacity, i.e. spend up when the model would overflow)
 * runs only where the buffer is a genuine decoder-buffer
 * model whose fill rate is the rate being targeted -- legacy
 * CBR alone. In VBR the buffer fills at the PEAK while
 * spending targets the AVERAGE, and in capped CRF it fills
 * at the cap while spending follows quality; in both it sits
 * near full by design, and an overflow guard would force
 * spending the mode never asked for (measured in VBR: +35%
 * over the average target on the scene-change sequence; in
 * capped CRF: a 200 kbit/s cap on a 96 kbit/s stream inflated
 * it to 164 kbit/s). Both therefore run the underflow guard
 * only: their buffers are one-sided burst credits, not
 * decoder-buffer models. `avail` is the buffer level plus
 * one frame interval of fill at the model's fill rate. */
static int h264_rc_finish_qp(RinMediaH264EncoderV1* enc, double q,
                             int keyframe, int scene_cut,
                             double x_frame, double avail, double cap,
                             int overflow_guard)
{
    int qp = (int)lround(q);
    if (enc->rc_prev_qp >= 0) {
        /* In decode order B mode alternates classes priced 2 QP
         * apart, so the inter step clamp widens to 5 there: 3
         * would clip the class offset itself whenever the buffer
         * correction also moves. */
        int lim = scene_cut ? 10 : keyframe ? 6 : enc->max_b ? 5 : 3;
        if (qp > enc->rc_prev_qp + lim) qp = enc->rc_prev_qp + lim;
        if (qp < enc->rc_prev_qp - lim) qp = enc->rc_prev_qp - lim;
    }
    if (qp < (int)enc->rc_min_qp) qp = (int)enc->rc_min_qp;
    if (qp > (int)enc->rc_max_qp) qp = (int)enc->rc_max_qp;
    if (cap > 0.0) {
        while (qp < (int)enc->rc_max_qp &&
               h264_rc_predict(x_frame, qp) > avail)
            ++qp;
        if (overflow_guard) {
            while (qp > (int)enc->rc_min_qp &&
                   avail - h264_rc_predict(x_frame, qp) > cap)
                --qp;
        }
    }
    return qp;
}

static int h264_rc_choose_qp(RinMediaH264EncoderV1* enc, int cls,
                             int scene_cut)
{
    double tpf = h264_rc_tpf(enc);
    double cap = (double)enc->rc_vbv_bits;
    double avail = enc->rc_buffer_level + tpf;
    int keyframe = cls == RIN_MEDIA_H264_PICTURE_I;
    double x_frame = h264_rc_class_x(enc, cls);
    double avg, q;
    /* The equilibrium is solved against a buffer-corrected
     * average: the level's deviation from half capacity is repaid
     * at 35% per picture, so a surplus or deficit drains in a few
     * pictures instead of accumulating. This corrects the GOP
     * AVERAGE only; the distribution across the GOP stays the
     * QP-domain allocation, unlike a per-picture bit budget. */
    avg = tpf + (enc->rc_buffer_level - 0.5 * cap) * 0.35;
    if (avg < 0.25 * tpf) avg = 0.25 * tpf;
    q = h264_rc_equilibrium(enc, avg, cls);
    return h264_rc_finish_qp(enc, q, keyframe, scene_cut, x_frame,
                             avail, cap, 1);
}

/* CRF and VBR controllers (slice 30)
 *
 * The mode field selects the controller; the legacy path above
 * is untouched by either (its arithmetic is shared only through
 * the equilibrium / finish helpers, which reproduce it exactly).
 *
 * CRF (constant quality): there is no bitrate target and, unless
 * a peak cap is configured, no buffer at all. The picture QP is
 *
 *     qp = crf + (inter ? 2 : 0) - 6 * QCOMP * log2(b_pred / b_slow)
 *
 * where crf is the configured quality in QP units, the inter
 * offset is the same +2 pricing the CBR equilibrium uses, and
 * the last term is the complexity adjustment. The complexity
 * signal is the picture's bit cost translated to the type's
 * base QP (crf for intra, crf + 2 for inter): b = bits *
 * 2^((qp_used - qp_base) / 6) is what the picture would have
 * cost at the base quality. Each type keeps its own slow
 * blend of it (0.05/0.95 per picture) as a long-run anchor:
 * the anchors are per type because an IDR costs 6-10x an
 * inter picture at their base QPs, so no single anchor can
 * serve both (two earlier designs failed exactly there --
 * one normalised inter complexity by the equilibrium's
 * 2^(2/6) pricing factor, which is not the measured I:P
 * complexity ratio, and one anchored both types to a single
 * mixed blend; both oscillated the picture QP by +-5 on
 * panning content at a measured -1.0 to -4.1 dB, and both
 * were replaced before this slice landed). b_pred is the
 * current picture's predicted base-QP cost from its type's
 * (fast-blended) complexity estimate, and b_slow in the
 * formula is that type's anchor. On stationary content
 * b_pred == b_slow and the adjustment vanishes -- the mode
 * is then exactly fixed-QP at the crf value with type
 * offsets, and the bitrate floats with the content's
 * complexity at that quality. When content gets harder
 * than the stream's history (an action scene after a quiet
 * one), the adjustment codes it finer -- clamped to +-6 QP
 * -- until the slow anchor catches up; easier content is
 * coded coarser by the same rule. QCOMP scales the
 * response: measured at crf 28 over the slice-30 corpus,
 * QCOMP 0 (no adjustment) / 0.5 / 1.0 gave pan 40.77 /
 * 41.15 / 41.53 dB and the two-scene stream 37.33 / 39.25
 * / 40.44 dB, so the landed value is 1.0: the emitted rate
 * then tracks the complexity ratio itself, not just its
 * square root.
 * With a peak cap (max_bitrate), the CRF choice passes through
 * the underflow buffer guard against a buffer filled at the
 * peak rate with capacity vbv_buffer_bits (default one second
 * of peak bits) -- one-sided, like VBR's (see
 * h264_rc_finish_qp): the cap is a ceiling, never a spending
 * target, and only underflow discards count in
 * rc_clamped_bits.
 *
 * VBR (variable bitrate): target_bitrate is a long-run AVERAGE
 * enforced on a one-second horizon, not per picture. The
 * controller keeps rc_avg_error, the cumulative (actual -
 * target) bits over the stream, and solves the same GOP
 * equilibrium as CBR against avg = tpf - rc_avg_error /
 * frame_rate, clamped to [tpf/4, peak per picture]: an
 * overspent second is repaid over the next second, an
 * underspent one is banked the same way. The peak is a VBV
 * model filled at the peak rate with capacity vbv_buffer_bits
 * (default one second of peak bits, i.e. two seconds of average
 * at the default 2x peak): its guards bound every picture, and
 * through the buffer every window, to what the peak rate can
 * carry, while its size is what lets a complex segment burst
 * above the average for about a second before the average
 * correction and the draining buffer pull QP back up. The
 * VBR buffer is one-sided: only its underflow guard runs and
 * only underflow discards count in rc_clamped_bits (see
 * h264_rc_finish_qp); it is a burst credit, not a
 * decoder-buffer model, and no HRD-style claim is made for
 * it. */
#ifndef H264_RC_CRF_QCOMP
#define H264_RC_CRF_QCOMP 1.0
#endif

static int h264_rc_choose_qp_crf(RinMediaH264EncoderV1* enc, int cls,
                                 int scene_cut)
{
    double x_frame, adj = 0.0, q;
    double base = (double)enc->rc_crf_milli / 1000.0;
    int keyframe = cls == RIN_MEDIA_H264_PICTURE_I;
    int capped = enc->rc_peak_bitrate != 0u;
    double avail = 0.0, cap = 0.0;
    x_frame = h264_rc_class_x(enc, cls);
    if (enc->rc_x_valid & (1u << cls)) {
        /* Predicted base-QP bit cost of this picture: its
         * type's complexity priced at the type's base QP,
         * measured against the SAME type's slow anchor (an
         * IDR costs 6-10x an inter picture at their base QPs,
         * so the anchors are per type). */
        double qp_base = base + h264_rc_class_offset(cls);
        double b_pred = x_frame * pow(2.0, -qp_base / 6.0);
        double slow = cls == RIN_MEDIA_H264_PICTURE_I
                          ? enc->rc_x_slow_intra
                      : cls == RIN_MEDIA_H264_PICTURE_B
                          ? enc->rc_x_slow_b
                          : enc->rc_x_slow_inter;
        adj = -6.0 * H264_RC_CRF_QCOMP * log2(b_pred / slow);
        if (adj > 6.0) adj = 6.0;
        if (adj < -6.0) adj = -6.0;
    }
    q = base + h264_rc_class_offset(cls) + adj;
    if (capped) {
        cap = (double)enc->rc_vbv_bits;
        avail = enc->rc_buffer_level +
                (double)enc->rc_peak_bitrate /
                    (double)enc->rc_frame_rate;
    }
    return h264_rc_finish_qp(enc, q, keyframe, scene_cut, x_frame,
                             avail, cap, 0);
}

static int h264_rc_choose_qp_vbr(RinMediaH264EncoderV1* enc, int cls,
                                 int scene_cut)
{
    double tpf = h264_rc_tpf(enc);
    double peak_tpf = (double)enc->rc_peak_bitrate /
                      (double)enc->rc_frame_rate;
    double cap = (double)enc->rc_vbv_bits;
    double avail = enc->rc_buffer_level + peak_tpf;
    int keyframe = cls == RIN_MEDIA_H264_PICTURE_I;
    double x_frame = h264_rc_class_x(enc, cls);
    double avg, q;
    /* The average correction: the cumulative error repaid over
     * a one-second horizon (frame_rate pictures). */
    avg = tpf - enc->rc_avg_error / (double)enc->rc_frame_rate;
    if (avg < 0.25 * tpf) avg = 0.25 * tpf;
    if (avg > peak_tpf) avg = peak_tpf;
    q = h264_rc_equilibrium(enc, avg, cls);
    return h264_rc_finish_qp(enc, q, keyframe, scene_cut, x_frame,
                             avail, cap, 0);
}

/* Rate-control lookahead (slice 32)
 *
 * With lookahead_frames N > 0 the encoder queues source frames
 * (see the queue section after the picture encoder) and each
 * picture is encoded only when N later frames are known. A
 * cheap source-domain analysis (the estimator, with the queue
 * machinery below) records two raw costs and a predicted scene
 * cut per queued frame; this planner turns them into the head
 * frame's QP.
 *
 * Calibration: a raw cost is not in the controllers' units, so
 * each picture type keeps a calibration factor (X units per
 * raw unit) blended 50/50 from every measured picture of that
 * type, its step clamped to a factor of 4 so one outlier
 * cannot swing it. Until a type has a measured picture, every
 * queued frame of that type is priced at the causal complexity
 * estimate -- the planner then differs from the causal
 * controller only by averaging the budget over the window,
 * which is the conservative start.
 *
 * Planning (CBR and VBR): the window's pictures are priced
 * with the same type pricing as the equilibrium (inter at
 * +2 QP), and the base QP q* solves
 *
 *     sum_j  X_j * 2^(-(q* + off_j)/6)  =  W * avg
 *
 * in closed form (the left side is 2^(-q/6) times a constant),
 * where avg is exactly the causal controller's per-picture
 * average for the mode (buffer-corrected for CBR, the
 * one-second-horizon average for VBR) and W is the number of
 * queued pictures, head included. Each picture's share of the
 * horizon budget is therefore proportional to its estimated
 * complexity: a scene cut visible in the window is funded out
 * of the whole window (the pre-cut pictures tighten by their
 * share) instead of being discovered after it drained the
 * buffer, and near-stationary complexity (noise) is allocated
 * almost evenly instead of being chased picture by picture.
 * The head's QP then passes through the same finish as every
 * controller -- step clamps against the previous picture, the
 * QP bounds, and the buffer guards with the head's own
 * estimated cost -- so the guards stay authoritative over the
 * plan: when they disagree, the guard wins and the difference
 * lands in rc_clamped_bits exactly as in causal operation.
 * During a flush drain the window shrinks below N + 1; the
 * solve simply runs over what remains, degenerating to
 * pricing the last picture at the per-picture average with
 * its own estimate.
 *
 * CRF: there is no budget to distribute, so the planner only
 * replaces the causal complexity prediction for the head
 * picture with the picture's own calibrated estimate (the
 * slow anchors, the QCOMP response and the +-6 clamp are
 * unchanged). Whether that substitution earns its keep is a
 * measurement question; see the README's slice-32 section. */

/* The calibrated complexity estimate of one queued frame, in
 * X units (bits * 2^(qp/6)). The additive floor stands for the
 * per-picture costs no energy proxy can see (headers, the
 * minimum syntax of an almost-empty picture) and keeps the
 * estimate positive for the solver's logarithm. */
static double h264_la_x(const RinMediaH264EncoderV1* enc,
                        uint32_t slot, int intra)
{
    double xi, xp, x;
    if (intra) {
        if (enc->la_cal_valid & 1u) {
            x = enc->la_cal_intra * enc->la_proxy_intra[slot];
        } else {
            h264_rc_complexities(enc, &xi, &xp);
            x = xi;
        }
    } else {
        if (enc->la_cal_valid & 2u) {
            x = enc->la_cal_inter * enc->la_proxy_inter[slot];
        } else {
            h264_rc_complexities(enc, &xi, &xp);
            x = xp;
        }
    }
    return x + 2048.0;
}

static int h264_rc_choose_qp_la(RinMediaH264EncoderV1* enc,
                                int keyframe, int scene_cut)
{
    uint32_t slots = enc->la_frames + 1u;
    int w = (int)enc->la_count; /* queued frames, head included */
    double s = 0.0, x_head = 0.0;
    int j;
    for (j = 0; j < w; ++j) {
        uint32_t slot = (enc->la_head + (uint32_t)j) % slots;
        int idr;
        double x;
        if (j == 0) {
            /* The head's type is the picture encoder's real
             * decision (interval, the reconstruction-based cut
             * rule, a caller's keyframe request), already made. */
            idr = keyframe;
        } else if (enc->idr_interval < 2u) {
            idr = 1;
        } else {
            /* Later frames are predicted: the interval rule on
             * their absolute picture index, or the estimator's
             * source-domain cut flag. The interval phase is
             * absolute (pic_count), as in the causal rule, so a
             * predicted cut does not shift later IDRs. */
            uint32_t idx = enc->pic_count + (uint32_t)j;
            idr = (idx % enc->idr_interval) == 0u ||
                  enc->la_cut[slot] != 0u;
        }
        x = h264_la_x(enc, slot, idr);
        if (j == 0) x_head = x;
        s += idr ? x : x * pow(2.0, -2.0 / 6.0);
    }
    if (enc->rc_mode == RIN_MEDIA_H264_RC_CRF) {
        double base = (double)enc->rc_crf_milli / 1000.0;
        double adj = 0.0, q;
        double avail = 0.0, cap = 0.0;
        if (enc->la_cal_valid & (keyframe ? 1u : 2u)) {
            /* The head's own estimated cost at its type's base
             * QP, against the same type's slow anchor -- the
             * causal formula with the prediction replaced by
             * the measurement-based estimate. */
            double qp_base = base + (keyframe ? 0.0 : 2.0);
            double b_pred = x_head * pow(2.0, -qp_base / 6.0);
            double slow = keyframe ? enc->rc_x_slow_intra
                                   : enc->rc_x_slow_inter;
            adj = -6.0 * H264_RC_CRF_QCOMP * log2(b_pred / slow);
            if (adj > 6.0) adj = 6.0;
            if (adj < -6.0) adj = -6.0;
        }
        q = base + (keyframe ? 0.0 : 2.0) + adj;
        if (enc->rc_peak_bitrate != 0u) {
            cap = (double)enc->rc_vbv_bits;
            avail = enc->rc_buffer_level +
                    (double)enc->rc_peak_bitrate /
                        (double)enc->rc_frame_rate;
        }
        return h264_rc_finish_qp(enc, q, keyframe, scene_cut,
                                 x_head, avail, cap, 0);
    }
    {
        double avg, avail, cap, q;
        int overflow_guard;
        if (enc->rc_mode == RIN_MEDIA_H264_RC_VBR) {
            double tpf = h264_rc_tpf(enc);
            double peak_tpf = (double)enc->rc_peak_bitrate /
                              (double)enc->rc_frame_rate;
            avg = tpf - enc->rc_avg_error /
                            (double)enc->rc_frame_rate;
            if (avg < 0.25 * tpf) avg = 0.25 * tpf;
            if (avg > peak_tpf) avg = peak_tpf;
            avail = enc->rc_buffer_level + peak_tpf;
            cap = (double)enc->rc_vbv_bits;
            overflow_guard = 0;
        } else {
            double tpf = h264_rc_tpf(enc);
            avg = tpf + (enc->rc_buffer_level -
                         0.5 * (double)enc->rc_vbv_bits) *
                            0.35;
            if (avg < 0.25 * tpf) avg = 0.25 * tpf;
            avail = enc->rc_buffer_level + tpf;
            cap = (double)enc->rc_vbv_bits;
            overflow_guard = 1;
        }
        q = 6.0 * log2(s / (avg * (double)w)) +
            (keyframe ? 0.0 : 2.0);
        return h264_rc_finish_qp(enc, q, keyframe, scene_cut,
                                 x_head, avail, cap,
                                 overflow_guard);
    }
}

/* The complexity / bookkeeping half of the per-picture update,
 * shared by all three controllers: per-type complexity from the
 * measured picture (exponential blend 0.6/0.4, intra replaced
 * outright after a scene cut), previous QP, IDR credit. */
static void h264_rc_update_complexity(RinMediaH264EncoderV1* enc,
                                      int cls, int scene_cut,
                                      double actual, int qp_used)
{
    double xm = actual * pow(2.0, (double)qp_used / 6.0);
    int keyframe = cls == RIN_MEDIA_H264_PICTURE_I;
    if (keyframe) {
        if (scene_cut || !(enc->rc_x_valid & 1u))
            enc->rc_x_intra = xm;
        else
            enc->rc_x_intra = 0.6 * xm + 0.4 * enc->rc_x_intra;
        enc->rc_x_valid |= 1u;
        /* The startup seed has done its work once a real intra
         * measurement exists (slice 33). */
        enc->rc_x_seed_intra = 0.0;
    } else if (cls == RIN_MEDIA_H264_PICTURE_B) {
        if (!(enc->rc_x_valid & 4u))
            enc->rc_x_b = xm;
        else
            enc->rc_x_b = 0.6 * xm + 0.4 * enc->rc_x_b;
        enc->rc_x_valid |= 4u;
    } else {
        if (!(enc->rc_x_valid & 2u))
            enc->rc_x_inter = xm;
        else
            enc->rc_x_inter = 0.6 * xm + 0.4 * enc->rc_x_inter;
        enc->rc_x_valid |= 2u;
    }
    enc->rc_prev_qp = qp_used;
    if (keyframe)
        enc->rc_idr_credit = 0;
    else
        enc->rc_idr_credit++;
}

/* The peak-rate buffer half of the update for VBR and capped
 * CRF: the level fills at the peak rate and drains by the
 * actual picture, clamped to [0, capacity]. The model is
 * one-sided in both modes (the cap is a ceiling, not a
 * target): underflow discards (a picture overrunning the
 * model) accumulate in rc_clamped_bits, as in the legacy
 * model, but surplus the buffer cannot hold is not an
 * overrun -- the buffer sits near full by design whenever
 * the stream runs below its cap -- and is not counted. */
static void h264_rc_update_peak_buffer(RinMediaH264EncoderV1* enc,
                                       double actual)
{
    double cap = (double)enc->rc_vbv_bits;
    double level = enc->rc_buffer_level +
                   (double)enc->rc_peak_bitrate /
                       (double)enc->rc_frame_rate -
                   actual;
    if (level < 0.0) {
        enc->rc_clamped_bits += (uint64_t)(-level + 0.5);
        level = 0.0;
    } else if (level > cap) {
        level = cap;
    }
    enc->rc_buffer_level = level;
}

static void h264_rc_update(RinMediaH264EncoderV1* enc, int cls,
                           int scene_cut, uint32_t au_bytes, int qp_used)
{
    double actual = (double)au_bytes * 8.0;
    double cap = (double)enc->rc_vbv_bits;
    double level = enc->rc_buffer_level + h264_rc_tpf(enc) - actual;
    if (level < 0.0) {
        enc->rc_clamped_bits += (uint64_t)(-level + 0.5);
        level = 0.0;
    } else if (level > cap) {
        enc->rc_clamped_bits += (uint64_t)(level - cap + 0.5);
        level = cap;
    }
    enc->rc_buffer_level = level;
    h264_rc_update_complexity(enc, cls, scene_cut, actual,
                              qp_used);
}

static void h264_rc_update_crf(RinMediaH264EncoderV1* enc,
                               int cls, int scene_cut,
                               uint32_t au_bytes, int qp_used)
{
    double actual = (double)au_bytes * 8.0;
    double base = (double)enc->rc_crf_milli / 1000.0;
    double qp_base = base + h264_rc_class_offset(cls);
    /* The picture's bit cost translated to its type's base QP:
     * what it would have cost at the configured quality. */
    double b = actual * pow(2.0, ((double)qp_used - qp_base) / 6.0);
    {
        double* slow = cls == RIN_MEDIA_H264_PICTURE_I
                           ? &enc->rc_x_slow_intra
                       : cls == RIN_MEDIA_H264_PICTURE_B
                           ? &enc->rc_x_slow_b
                           : &enc->rc_x_slow_inter;
        /* rc_x_valid's per-type bits are still the pre-update
         * ones here (the complexity update runs below), so they
         * say whether this type has a slow anchor yet. */
        if (!(enc->rc_x_valid & (1u << cls)))
            *slow = b;
        else
            *slow = 0.05 * b + 0.95 * *slow;
    }
    if (enc->rc_peak_bitrate != 0u)
        h264_rc_update_peak_buffer(enc, actual);
    h264_rc_update_complexity(enc, cls, scene_cut, actual,
                              qp_used);
}

static void h264_rc_update_vbr(RinMediaH264EncoderV1* enc,
                               int cls, int scene_cut,
                               uint32_t au_bytes, int qp_used)
{
    double actual = (double)au_bytes * 8.0;
    enc->rc_avg_error += actual - h264_rc_tpf(enc);
    h264_rc_update_peak_buffer(enc, actual);
    h264_rc_update_complexity(enc, cls, scene_cut, actual,
                              qp_used);
}

/* Shared config-validation halves for the rate-control modes:
 * the VBV capacity, when given, is a sane size; the QP bounds
 * are either both 0 (defaults) or a valid ordered pair. */
static int h264_vbv_valid(const RinMediaH264EncodeConfigV1* config)
{
    return config->vbv_buffer_bits == 0u ||
           (config->vbv_buffer_bits >= 8192u &&
            config->vbv_buffer_bits < (1u << 31));
}

static int h264_qp_bounds_valid(
    const RinMediaH264EncodeConfigV1* config)
{
    return (config->min_qp == 0u && config->max_qp == 0u) ||
           (config->max_qp != 0u &&
            config->max_qp <= RIN_MEDIA_H264_ENCODE_MAX_QP &&
            config->min_qp <= config->max_qp);
}

/* Public API */
int rin_media_h264_encode_config_valid(
    const RinMediaH264EncodeConfigV1* config)
{
    if (config == NULL || config->struct_size != sizeof(*config) ||
        config->abi_version != RIN_MEDIA_H264_ENCODE_ABI_V1 ||
        config->reserved0 != 0u)
        return 0;
    if (config->width == 0u || config->height == 0u ||
        config->width % 16u != 0u || config->height % 16u != 0u ||
        config->width > RIN_MEDIA_H264_ENCODE_MAX_WIDTH ||
        config->height > RIN_MEDIA_H264_ENCODE_MAX_HEIGHT ||
        config->qp > RIN_MEDIA_H264_ENCODE_MAX_QP)
        return 0;
    if (config->intra_mode > 2u)
        return 0;
    /* Entropy selection: CAVLC (0) or CABAC (1); orthogonal to
     * every other knob. */
    if (config->entropy_mode > 1u)
        return 0;
    /* Slice-34 P-slice features: sub_partitions is a boolean;
     * max_ref_frames resolves 0 to 1 and is bounded by 4 (the
     * in-house decoder's default reference capacity). Both are
     * orthogonal to every other knob. */
    if (config->sub_partitions > 1u)
        return 0;
    if (config->max_ref_frames > 4u)
        return 0;
    /* Slice-35 B pictures: at most 3 between anchors; an
     * all-IDR stream has no anchors to put them between; and
     * the lookahead planner prices a presentation-order I/P
     * window from a previous-source inter proxy, so combining
     * the two is refused typed at config time rather than
     * silently mispricing every B picture (see max_b_frames in
     * the header for what a correct composition needs). */
    if (config->max_b_frames > 3u)
        return 0;
    if (config->max_b_frames != 0u &&
        (config->idr_interval < 2u || config->lookahead_frames != 0u))
        return 0;
    /* Lookahead: bounded, and a rate-control feature. With no
     * active controller (legacy mode at a fixed QP) there is no
     * QP decision for the planner to make, so the combination
     * is invalid rather than silently queueing frames for no
     * benefit. (The per-mode checks below validate the rest of
     * each mode's field combinations independently.) */
    if (config->lookahead_frames >
        RIN_MEDIA_H264_ENCODE_MAX_LOOKAHEAD_FRAMES)
        return 0;
    if (config->lookahead_frames != 0u &&
        config->rc_mode == RIN_MEDIA_H264_RC_LEGACY &&
        config->target_bitrate == 0u)
        return 0;
    /* AQ strength is a per-mille value in [0, 2000]; it is
     * independent of rate control (it applies in both modes). */
    if (config->aq_strength > 2000u)
        return 0;
    /* Any IDR interval is meaningful: 0/1 = all-IDR, N >= 2 = P
     * pictures between IDRs (frame_num wraps at 16 either way). */
    if (config->rc_mode > 2u)
        return 0;
    if (config->rc_mode == RIN_MEDIA_H264_RC_LEGACY) {
        if (config->crf != 0u || config->max_bitrate != 0u)
            return 0;
        if (config->target_bitrate == 0u) {
            /* Rate control off: its parameters must all be at
             * their defaults so an off config is unambiguous. */
            if (config->frame_rate != 0u ||
                config->vbv_buffer_bits != 0u ||
                config->min_qp != 0u || config->max_qp != 0u)
                return 0;
        } else {
            if (config->frame_rate == 0u ||
                config->frame_rate > 1000u)
                return 0;
            if (!h264_vbv_valid(config) || !h264_qp_bounds_valid(config))
                return 0;
        }
    } else if (config->rc_mode == RIN_MEDIA_H264_RC_CRF) {
        /* CRF: a quality target, not a rate target. A bitrate
         * target alongside it is a contradiction and fails here
         * rather than one of the two being silently ignored. */
        if (config->target_bitrate != 0u)
            return 0;
        if (config->crf < 1000u || config->crf > 51000u)
            return 0;
        if (config->max_bitrate == 0u) {
            /* Uncapped: no time base exists, so the rate fields
             * must be at their defaults, as in legacy-off. */
            if (config->frame_rate != 0u ||
                config->vbv_buffer_bits != 0u)
                return 0;
        } else {
            if (config->frame_rate == 0u ||
                config->frame_rate > 1000u)
                return 0;
            if (config->max_bitrate < 8192u ||
                config->max_bitrate >= (1u << 31))
                return 0;
            if (!h264_vbv_valid(config))
                return 0;
        }
        if (!h264_qp_bounds_valid(config))
            return 0;
    } else { /* RIN_MEDIA_H264_RC_VBR */
        if (config->crf != 0u)
            return 0;
        /* The average target is the mode's defining input. */
        if (config->target_bitrate == 0u)
            return 0;
        if (config->frame_rate == 0u || config->frame_rate > 1000u)
            return 0;
        if (config->max_bitrate != 0u) {
            /* A peak below the average can never be met and is
             * a config error, not a constraint. */
            if (config->max_bitrate < config->target_bitrate ||
                config->max_bitrate >= (1u << 31))
                return 0;
        } else if (config->target_bitrate >= (1u << 30)) {
            /* The default peak is twice the average and must
             * stay inside the resolved field's range. */
            return 0;
        }
        if (!h264_vbv_valid(config) || !h264_qp_bounds_valid(config))
            return 0;
    }
    return 1;
}

/* Whether the slice-34 P-slice features are engaged for a
 * config: sub-16x16 partitions on, or more than one reference
 * (max_ref_frames 0 resolves to 1). With neither engaged the
 * scratch layout and every code path are the pre-slice-34 ones. */
/* The resolved reference capacity: max_ref_frames (0 = 1), but
 * at least 2 with B pictures on -- the sliding-window DPB must
 * hold the following anchor alongside at least one past anchor,
 * or a B picture's two lists would be the same picture. */
static uint32_t h264_resolved_refs_cfg(
    const RinMediaH264EncodeConfigV1* config)
{
    uint32_t refs = config->max_ref_frames != 0u
                        ? config->max_ref_frames
                        : 1u;
    if (config->max_b_frames != 0u && refs < 2u) refs = 2u;
    return refs;
}

static int h264_features_on_cfg(const RinMediaH264EncodeConfigV1* config)
{
    /* B pictures force the slice-34 ring DPB and motion grids. */
    return config->sub_partitions != 0u ||
           h264_resolved_refs_cfg(config) > 1u ||
           config->max_b_frames != 0u;
}

/* Scratch layout: current reconstruction frame (Y + U + V), the
 * reference frame for inter coding (same size), luma and chroma
 * coefficient-count grids, the Intra_4x4 mode grid, per-macroblock
 * motion vectors (2 x int16) and per-macroblock kinds, and -- only
 * when AQ is enabled -- one signed QP-offset byte per macroblock.
 * A config with aq_strength == 0 therefore sizes its scratch
 * exactly as before AQ existed. CABAC mode appends eight bytes
 * per macroblock of neighbour-context state (coded block pattern,
 * syntax flags, intra chroma mode, mb_qp_delta, and the 2 x int16
 * motion vector difference); a CAVLC config sizes its scratch
 * exactly as before CABAC existed. Lookahead appends an 8-byte
 * alignment pad, (lookahead_frames + 2) whole source frames
 * (the queue ring plus the last emitted frame kept as the
 * analysis reference), and per queued frame two doubles and a
 * byte of analysis records; a config with lookahead_frames == 0
 * sizes its scratch exactly as before lookahead existed. With
 * the slice-34 features engaged the two frame buffers become a
 * ring of (max_refs + 1) frame buffers (the reconstruction slot
 * plus one slot per list-0 picture), and the per-4x4-block
 * motion grids (vectors, reference indices and -- for CABAC --
 * motion vector differences: 4 + 1 + 4 bytes per 4x4 block)
 * follow the macroblock sections; a config with both features
 * at their defaults sizes its scratch exactly as before
 * slice 34 existed. */
static size_t h264_scratch_layout(const RinMediaH264EncodeConfigV1* config,
                                  size_t* frame_bytes, size_t* nz_l,
                                  size_t* nz_c, size_t* mb_count)
{
    size_t y = (size_t)config->width * config->height;
    size_t c = y / 4u;
    *frame_bytes = y + 2u * c;
    *nz_l = (size_t)(config->width / 4u) * (config->height / 4u);
    *nz_c = 2u * (size_t)(config->width / 8u) * (config->height / 8u);
    *mb_count = (size_t)(config->width / 16u) * (config->height / 16u);
    {
        size_t total =
            2u * *frame_bytes + 2u * *nz_l + *nz_c + *mb_count * 4u +
            *mb_count + (config->aq_strength != 0u ? *mb_count : 0u) +
            (config->entropy_mode == RIN_MEDIA_H264_ENTROPY_CABAC
                 ? *mb_count * 8u
                 : 0u);
        if (h264_features_on_cfg(config)) {
            uint32_t refs = h264_resolved_refs_cfg(config);
            /* Replace the two frame buffers with the ring, and
             * add the per-4x4 motion grids. */
            total += (size_t)(refs + 1u) * *frame_bytes -
                     2u * *frame_bytes + *nz_l * 9u;
        }
        if (config->max_b_frames != 0u) {
            /* List-1 grids (9 bytes per 4x4 block), direct marks,
             * the co-located anchor's motion field, the input
             * queue's packed source frames and the previous
             * source luma, and the co-located kinds. */
            total += *nz_l * (9u + 1u + 5u) +
                     (size_t)(config->max_b_frames + 2u) *
                         *frame_bytes +
                     (size_t)config->width * config->height +
                     *mb_count;
        }
        if (config->lookahead_frames != 0u) {
            size_t slots = (size_t)config->lookahead_frames + 1u;
            total += 7u + (slots + 1u) * *frame_bytes +
                     slots * (2u * sizeof(double) + 1u);
        }
        return total;
    }
}

size_t rin_media_h264_encode_scratch_size(
    const RinMediaH264EncodeConfigV1* config)
{
    size_t fb, nz_l, nz_c, mbc;
    if (!rin_media_h264_encode_config_valid(config)) return 0;
    return h264_scratch_layout(config, &fb, &nz_l, &nz_c, &mbc);
}

int rin_media_h264_encode_init(
    RinMediaH264EncoderV1* encoder,
    const RinMediaH264EncodeConfigV1* config, uint8_t* scratch,
    size_t scratch_bytes)
{
    size_t need, y, c, fb, nz_l, nz_c, mbc;
    uint8_t* p;
    if (encoder == NULL || scratch == NULL)
        return RIN_MEDIA_H264_ENCODE_INVALID;
    need = rin_media_h264_encode_scratch_size(config);
    if (need == 0u) return RIN_MEDIA_H264_ENCODE_INVALID;
    if (scratch_bytes < need) return RIN_MEDIA_H264_ENCODE_LIMIT;
    memset(encoder, 0, sizeof(*encoder));
    y = (size_t)config->width * config->height;
    c = y / 4u;
    {
        RinMediaH264EncodeConfigV1 cfg = *config;
        h264_scratch_layout(&cfg, &fb, &nz_l, &nz_c, &mbc);
    }
    encoder->struct_size = sizeof(*encoder);
    encoder->abi_version = RIN_MEDIA_H264_ENCODE_ABI_V1;
    encoder->ready = 1u;
    encoder->width = config->width;
    encoder->height = config->height;
    encoder->qp = config->qp;
    encoder->qp_chroma = h264_chroma_qp[config->qp];
    encoder->mb_width = config->width / 16u;
    encoder->mb_height = config->height / 16u;
    encoder->idr_pic_id = 0u;
    encoder->intra_mode = config->intra_mode;
    encoder->idr_interval = config->idr_interval;
    encoder->max_b = config->max_b_frames;
    encoder->config_qp = config->qp;
    encoder->b_queue.last_anchor_index = -1;
    encoder->b_queue.last_idr_index = -1;
    encoder->stat_last_idr_index = 0;
    encoder->rc_prev_qp = -1;
    if (config->rc_mode != RIN_MEDIA_H264_RC_LEGACY ||
        config->target_bitrate != 0u) {
        encoder->rc_enabled = 1u;
        encoder->rc_mode = config->rc_mode;
        encoder->rc_crf_milli = config->crf;
        encoder->rc_target_bitrate = config->target_bitrate;
        encoder->rc_frame_rate = config->frame_rate;
        /* Resolved peak: VBR defaults to twice the average; CRF
         * takes the configured cap (0 = uncapped); legacy has
         * no peak (its buffer fills at the target rate). */
        encoder->rc_peak_bitrate =
            config->rc_mode == RIN_MEDIA_H264_RC_VBR
                ? (config->max_bitrate != 0u
                       ? config->max_bitrate
                       : 2u * config->target_bitrate)
                : config->max_bitrate;
        /* Resolved buffer capacity: legacy fills at the target
         * (default one second of target bits); VBR and capped
         * CRF fill at the peak (default one second of peak
         * bits); uncapped CRF runs no buffer model at all. */
        if (config->rc_mode == RIN_MEDIA_H264_RC_LEGACY)
            encoder->rc_vbv_bits = config->vbv_buffer_bits != 0u
                                       ? config->vbv_buffer_bits
                                       : config->target_bitrate;
        else if (encoder->rc_peak_bitrate != 0u)
            encoder->rc_vbv_bits = config->vbv_buffer_bits != 0u
                                       ? config->vbv_buffer_bits
                                       : encoder->rc_peak_bitrate;
        else
            encoder->rc_vbv_bits = 0u;
        encoder->rc_min_qp = config->max_qp == 0u
                                 ? H264_RC_DEFAULT_MIN_QP
                                 : config->min_qp;
        encoder->rc_max_qp = config->max_qp == 0u
                                 ? H264_RC_DEFAULT_MAX_QP
                                 : config->max_qp;
        /* The buffer starts half full: the first picture may draw
         * on half a buffer of credit, and steady state is centred. */
        encoder->rc_buffer_level = 0.5 * (double)encoder->rc_vbv_bits;
        encoder->rc_idr_credit =
            config->idr_interval >= 2u ? config->idr_interval - 1u : 0u;
        /* pic_init_qp is fixed for the stream at the initial QP
         * estimate: the seeded complexity priced at the first
         * picture's budget. The first picture's own chosen QP is
         * computed by the same formula, so its slice_qp_delta
         * starts at (or near) zero. */
        {
            int q0 = encoder->rc_mode == RIN_MEDIA_H264_RC_CRF
                         ? h264_rc_choose_qp_crf(encoder, RIN_MEDIA_H264_PICTURE_I, 0)
                         : encoder->rc_mode == RIN_MEDIA_H264_RC_VBR
                               ? h264_rc_choose_qp_vbr(encoder, RIN_MEDIA_H264_PICTURE_I, 0)
                               : h264_rc_choose_qp(encoder, RIN_MEDIA_H264_PICTURE_I, 0);
            if (q0 < (int)encoder->rc_min_qp) q0 = (int)encoder->rc_min_qp;
            if (q0 > (int)encoder->rc_max_qp) q0 = (int)encoder->rc_max_qp;
            encoder->rc_pic_init_qp = (uint32_t)q0;
        }
    }
    encoder->scratch = scratch;
    encoder->scratch_bytes = scratch_bytes;
    p = scratch;
    encoder->recon_y = p;
    encoder->recon_u = p + y;
    encoder->recon_v = p + y + c;
    p += fb;
    encoder->ref_y = p;
    encoder->ref_u = p + y;
    encoder->ref_v = p + y + c;
    p += fb;
    encoder->part_enabled = config->sub_partitions;
    encoder->max_refs = h264_resolved_refs_cfg(config);
    if (h264_features_on_cfg(config)) {
        /* The frame section is a ring of max_refs + 1 buffers;
         * slot 0 is the first reconstruction slot and the
         * remaining slots join the ring after the legacy ref
         * buffer position. */
        encoder->ring_base = scratch;
        encoder->ring_slot = 0u;
        encoder->dpb_count = 0u;
        p += (size_t)(encoder->max_refs - 1u) * fb;
    }
    encoder->nz_luma = p;
    p += nz_l;
    encoder->nz_chroma = p;
    p += nz_c;
    encoder->i4_modes = p;
    p += nz_l;
    encoder->mb_mv = (int16_t*)(void*)p;
    p += mbc * 4u;
    encoder->mb_kind = p;
    p += mbc;
    encoder->aq_strength = config->aq_strength;
    encoder->mb_qp = (int32_t)config->qp;
    encoder->mb_qp_chroma = (int32_t)h264_chroma_qp[config->qp];
    encoder->aq_offsets =
        config->aq_strength != 0u ? (int8_t*)(void*)p : NULL;
    if (config->aq_strength != 0u) p += mbc;
    encoder->entropy_mode = config->entropy_mode;
    if (config->entropy_mode == RIN_MEDIA_H264_ENTROPY_CABAC) {
        encoder->cab_cbp = p;
        encoder->cab_flags = p + mbc;
        encoder->cab_cmode = p + 2u * mbc;
        encoder->cab_qpdelta = (int8_t*)(void*)(p + 3u * mbc);
        encoder->cab_mvd = (int16_t*)(void*)(p + 4u * mbc);
        p += mbc * 8u;
    }
    if (h264_features_on_cfg(config)) {
        encoder->part_mv = (int16_t*)(void*)p;
        p += nz_l * 4u;
        encoder->part_ref = (int8_t*)(void*)p;
        p += nz_l;
        encoder->part_mvd = (int16_t*)(void*)p;
        p += nz_l * 4u;
    }
    if (config->max_b_frames != 0u) {
        encoder->b_part_mv1 = (int16_t*)(void*)p;
        p += nz_l * 4u;
        encoder->b_part_ref1 = (int8_t*)(void*)p;
        p += nz_l;
        encoder->b_part_mvd1 = (int16_t*)(void*)p;
        p += nz_l * 4u;
        encoder->b_direct4 = p;
        p += nz_l;
        encoder->b_col_mv = (int16_t*)(void*)p;
        p += nz_l * 4u;
        encoder->b_col_ref = (int8_t*)(void*)p;
        p += nz_l;
        encoder->b_queue_frames = p;
        p += (size_t)(config->max_b_frames + 2u) * fb;
        encoder->b_prev_luma = p;
        p += y;
        encoder->b_col_kind = p;
        p += mbc;
    }
    encoder->la_frames = config->lookahead_frames;
    if (config->lookahead_frames != 0u) {
        size_t slots = (size_t)config->lookahead_frames + 1u;
        /* The analysis records hold doubles; align the section
         * (the layout reserved up to 7 pad bytes for this). */
        p = (uint8_t*)(void*)(((uintptr_t)p + 7u) & ~(uintptr_t)7u);
        encoder->la_ring = p;
        p += slots * fb;
        encoder->la_prev = p;
        p += fb;
        encoder->la_proxy_intra = (double*)(void*)p;
        p += slots * sizeof(double);
        encoder->la_proxy_inter = (double*)(void*)p;
        p += slots * sizeof(double);
        encoder->la_cut = p;
        p += slots;
    }
    return RIN_MEDIA_H264_ENCODE_OK;
}

/* Encode one picture (the frame is caller-described planes;
 * queued lookahead frames arrive packed) as one access unit.
 * This is the whole pre-slice-32 encode_frame body: the public
 * entry points below either call it directly (lookahead off)
 * or drive it from the frame queue (lookahead on). */
static int h264_encode_picture(RinMediaH264EncoderV1* encoder,
                               const H264Frame* frame,
                               uint8_t* output,
                               size_t output_capacity,
                               size_t* bytes_written)
{
    int pass;
    /* Pass 0 counts the exact access-unit size without touching the
     * caller's buffer; pass 1 stores it. Both passes read the same
     * reference planes and rebuild the same reconstruction, so they
     * are bit-identical; stream-visible state (idr_pic_id, frame_num,
     * statistics, the reference swap) advances only on success. */
    {
        uint32_t saved_stats[4] = {encoder->stat_mb_i16, encoder->stat_mb_i4,
                                   encoder->stat_mb_inter,
                                   encoder->stat_mb_skip};
        uint32_t saved_stats2[5] = {encoder->stat_mb_p16x8,
                                    encoder->stat_mb_p8x16,
                                    encoder->stat_mb_p8x8,
                                    encoder->stat_mb_multiref,
                                    encoder->stat_mb_p4x4};
        uint32_t saved_stats_b[4] = {encoder->stat_mb_b_l0,
                                     encoder->stat_mb_b_l1,
                                     encoder->stat_mb_b_bi,
                                     encoder->stat_mb_b_direct};
        uint32_t saved_keyframe = encoder->last_keyframe;
        int keyframe = 1;
        int scene_cut = 0;
        int cls = RIN_MEDIA_H264_PICTURE_I;
        uint32_t frame_num = 0;
        if (encoder->b_cur_valid) {
            /* A queued picture arrives fully typed by the reorder
             * machine (anchor grid, interval, source-domain cut,
             * caller request -- all decided before coding, so no
             * decision here can straddle a segment). Reference
             * pictures carry and increment frame_num; a
             * non-reference B picture carries the NEXT reference
             * picture's frame_num (the previous reference's plus
             * one, clause 7.4.3 -- verified against x264 stream
             * headers; the following anchor's own value is what a
             * decoder rejects as a duplicate), and does not
             * advance the counter. */
            cls = (int)encoder->b_cur_type;
            keyframe = cls == RIN_MEDIA_H264_PICTURE_I;
            scene_cut = (int)encoder->b_cur_scene_cut;
            frame_num = keyframe ? 0u : (encoder->frame_num + 1u) & 15u;
            if (cls == RIN_MEDIA_H264_PICTURE_B)
                encoder->b_cur_l0_count = encoder->dpb_count - 1u;
        } else if (encoder->idr_interval >= 2u &&
                   encoder->pic_count != 0u) {
            keyframe =
                (encoder->pic_count % encoder->idr_interval) == 0u;
            if (!keyframe) {
                if ((encoder->part_enabled != 0u || encoder->max_refs > 1u) &&
                    encoder->dpb_count > 0u) {
                    /* The scene-cut check reads list entry 0
                     * through the legacy ref pointers. */
                    encoder->ref_y = (uint8_t*)encoder->dpb_y[0];
                    encoder->ref_u = (uint8_t*)encoder->dpb_u[0];
                    encoder->ref_v = (uint8_t*)encoder->dpb_v[0];
                }
                /* Scene-cut rule: when the mean absolute luma
                 * difference against the reference exceeds 32, an
                 * IDR is forced -- inter prediction across a cut
                 * wastes bits and propagates the wrong picture. */
                uint64_t sad = 0;
                uint32_t x, y;
                for (y = 0; y < encoder->height; ++y)
                    for (x = 0; x < encoder->width; ++x) {
                        int d = (int)frame->y[y * frame->stride_y + x] -
                                (int)encoder->ref_y[y * encoder->width + x];
                        sad += (uint64_t)(d < 0 ? -d : d);
                    }
                if (sad > 32ull * (uint64_t)encoder->width *
                              (uint64_t)encoder->height) {
                    keyframe = 1;
                    scene_cut = 1;
                }
            }
        }
        /* A caller-requested keyframe overrides the interval and
         * scene-cut decisions; the flag is consumed in the success
         * commit below, so a failed encode keeps the request
         * pending for the retry. */
        if (!encoder->b_cur_valid) {
            if (encoder->force_keyframe) keyframe = 1;
            if (!keyframe)
                frame_num = (encoder->frame_num + 1u) & 15u;
            cls = keyframe ? RIN_MEDIA_H264_PICTURE_I
                           : RIN_MEDIA_H264_PICTURE_P;
        }
        /* Startup seed (slice 33): before the first picture is
         * priced, take the intra seed from that picture's own
         * source (see the seed comment at h264_rc_seed_x). The
         * seed is a pure function of the first frame's pixels,
         * so taking it before the two passes keeps a failed
         * call's retry identical: the value cannot differ
         * between attempts, and the first real measurement
         * clears it in the success commit's controller update. */
        if (encoder->rc_enabled && encoder->pic_count == 0u &&
            !(encoder->rc_x_valid & 1u) &&
            encoder->rc_x_seed_intra == 0.0) {
            double proxy = h264_la_intra_cost(
                encoder, frame->y, frame->stride_y, frame->u,
                frame->stride_u, frame->v, frame->stride_v);
            if (proxy > 0.0)
                encoder->rc_x_seed_intra =
                    H264_RC_SEED_PROXY_FACTOR * proxy;
        }
        /* Rate control picks this picture's QP before either pass
         * (both passes must see the same QP); the pick is applied
         * through enc->qp so every quantiser and lambda follows,
         * and restored if the encode fails, keeping a failed call
         * fully side-effect free. The controller state itself
         * (buffer level, complexity, previous QP) advances only
         * in the success commit below. */
        {
            uint32_t saved_qp = encoder->qp;
            uint32_t saved_qpc = encoder->qp_chroma;
            int frame_qp = (int)encoder->qp;
            if (encoder->rc_enabled) {
                frame_qp =
                    encoder->la_frames != 0u
                        ? h264_rc_choose_qp_la(encoder, keyframe,
                                               scene_cut)
                        : encoder->rc_mode == RIN_MEDIA_H264_RC_CRF
                              ? h264_rc_choose_qp_crf(encoder, cls,
                                                      scene_cut)
                              : encoder->rc_mode ==
                                        RIN_MEDIA_H264_RC_VBR
                                    ? h264_rc_choose_qp_vbr(
                                          encoder, cls, scene_cut)
                                    : h264_rc_choose_qp(encoder, cls,
                                                        scene_cut);
                encoder->qp = (uint32_t)frame_qp;
                encoder->qp_chroma = h264_chroma_qp[frame_qp];
            } else if (encoder->max_b != 0u) {
                /* Fixed-QP B mode: anchors at the configured QP,
                 * B pictures 2 QP coarser (never referenced, so
                 * the distortion does not propagate), carried by
                 * slice_qp_delta against the PPS. */
                frame_qp = (int)encoder->config_qp +
                           (cls == RIN_MEDIA_H264_PICTURE_B ? 2 : 0);
                if (frame_qp > (int)RIN_MEDIA_H264_ENCODE_MAX_QP)
                    frame_qp = (int)RIN_MEDIA_H264_ENCODE_MAX_QP;
                encoder->qp = (uint32_t)frame_qp;
                encoder->qp_chroma = h264_chroma_qp[frame_qp];
            }
        /* The AQ offset map for this picture (a pure function of
         * the source and the configured strength) is computed once,
         * before both passes. */
        if (encoder->aq_offsets != NULL)
            h264_aq_compute_offsets(encoder, frame);
        for (pass = 0; pass < 2; ++pass) {
            H264Writer w;
            H264CabacEnc cab;
            H264CabacEnc* cabp = NULL;
            uint32_t mbx, mby;
            /* The slice's running QP starts at SliceQPy, which is
             * the picture QP in both modes (pic_init_qp +
             * slice_qp_delta in rate-control mode, the configured
             * QP otherwise). */
            int qp_chain = (int)encoder->qp;
            memset(&w, 0, sizeof(w));
            w.out = pass == 1 ? output : NULL;
            w.capacity = output_capacity;
            encoder->stat_mb_i16 = 0;
            encoder->stat_mb_i4 = 0;
            encoder->stat_mb_inter = 0;
            encoder->stat_mb_skip = 0;
            encoder->stat_mb_p16x8 = 0;
            encoder->stat_mb_p8x16 = 0;
            encoder->stat_mb_p8x8 = 0;
            encoder->stat_mb_multiref = 0;
            encoder->stat_mb_p4x4 = 0;
            encoder->stat_mb_b_l0 = 0;
            encoder->stat_mb_b_l1 = 0;
            encoder->stat_mb_b_bi = 0;
            encoder->stat_mb_b_direct = 0;
            if (encoder->max_b != 0u) {
                /* Both passes start from clean motion grids, as a
                 * decoder's picture does: no stale direct mark or
                 * list-1 reference may leak into a context. */
                size_t nb = (size_t)(encoder->mb_width * 4u) *
                            (encoder->mb_height * 4u);
                memset(encoder->part_ref, 0xff, nb);
                memset(encoder->b_part_ref1, 0xff, nb);
                memset(encoder->b_direct4, 0, nb);
            }
            if (encoder->entropy_mode == RIN_MEDIA_H264_ENTROPY_CABAC)
                cabp = &cab;
            if (keyframe) {
                h264_write_sps(encoder, &w);
                h264_write_pps(encoder, &w);
                h264_write_slice_header(encoder, &w);
                if (cabp != NULL) {
                    /* cabac_alignment_one_bit(s) to the byte
                     * boundary, then the arithmetic engine starts
                     * (clause 7.3.3 / 9.3.1). Both passes initialise
                     * it identically, so the counting pass measures
                     * exactly what the storing pass emits. */
                    while (w.bitcount != 0) hw_bits(&w, 1u, 1);
                    cab_init_slice(cabp, &w, 0, 0, (int)encoder->qp,
                                   (int)encoder->mb_width,
                                   (int)encoder->mb_height);
                }
                for (mby = 0; mby < encoder->mb_height; ++mby)
                    for (mbx = 0; mbx < encoder->mb_width; ++mbx) {
                        qp_chain = h264_encode_mb_intra(
                            encoder, &w, cabp, frame, (int)mbx,
                            (int)mby, 0, qp_chain, 1);
                        if (cabp != NULL)
                            cab_terminate(cabp,
                                          mbx + 1 == encoder->mb_width &&
                                              mby + 1 ==
                                                  encoder->mb_height);
                    }
            } else if (cls == RIN_MEDIA_H264_PICTURE_B) {
                uint32_t skip_run = 0;
                h264_write_slice_header_b(encoder, &w, frame_num);
                if (cabp != NULL) {
                    while (w.bitcount != 0) hw_bits(&w, 1u, 1);
                    cab_init_slice(cabp, &w, 1, 0, (int)encoder->qp,
                                   (int)encoder->mb_width,
                                   (int)encoder->mb_height);
                }
                for (mby = 0; mby < encoder->mb_height; ++mby)
                    for (mbx = 0; mbx < encoder->mb_width; ++mbx)
                        qp_chain = h264_encode_mb_b(
                            encoder, &w, cabp, frame, (int)mbx,
                            (int)mby, &skip_run, qp_chain);
                if (cabp == NULL && skip_run != 0u)
                    hw_ue(&w, skip_run); /* trailing skipped MBs */
            } else {
                uint32_t skip_run = 0;
                h264_write_slice_header_p(encoder, &w, frame_num);
                if (cabp != NULL) {
                    while (w.bitcount != 0) hw_bits(&w, 1u, 1);
                    cab_init_slice(cabp, &w, 1, 0, (int)encoder->qp,
                                   (int)encoder->mb_width,
                                   (int)encoder->mb_height);
                }
                for (mby = 0; mby < encoder->mb_height; ++mby)
                    for (mbx = 0; mbx < encoder->mb_width; ++mbx)
                        qp_chain = h264_encode_mb_p(
                            encoder, &w, cabp, frame, (int)mbx,
                            (int)mby, &skip_run, qp_chain);
                if (cabp == NULL && skip_run != 0u)
                    hw_ue(&w, skip_run); /* trailing skipped MBs */
            }
            if (cabp != NULL) {
                /* The arithmetic flush already emitted the
                 * rbsp_stop_one_bit as its final bit; the byte is
                 * completed with zero bits (no second stop bit). */
                while (w.bitcount != 0) hw_bits(&w, 0u, 1);
            } else {
                hw_rbsp_trailing(&w);
            }
            if (pass == 0) {
                if (w.bytes > output_capacity)
                    goto fail;
            } else {
                if (w.overflow != 0)
                    goto fail;
                *bytes_written = w.bytes;
            }
        }
        if (keyframe)
            encoder->idr_pic_id = (encoder->idr_pic_id + 1u) & 0xffffu;
        if (cls != RIN_MEDIA_H264_PICTURE_B)
            encoder->frame_num = frame_num;
        /* Picture stamps (see the statistics): decode index is
         * the emission order, presentation index the input order,
         * equal whenever B pictures are off. */
        encoder->stat_picture_type = (uint32_t)cls;
        encoder->stat_frame_num = frame_num;
        encoder->stat_decode_index = encoder->pic_count;
        if (encoder->b_cur_valid) {
            encoder->stat_presentation_index =
                encoder->b_cur_presentation;
            encoder->stat_poc = encoder->b_cur_poc;
        } else {
            encoder->stat_presentation_index = encoder->pic_count;
            if (keyframe)
                encoder->stat_last_idr_index =
                    (int64_t)encoder->pic_count;
            encoder->stat_poc =
                2 * ((int64_t)encoder->pic_count -
                     encoder->stat_last_idr_index);
        }
        if (encoder->max_b != 0u && cls == RIN_MEDIA_H264_PICTURE_P) {
            /* The anchor's motion field is the co-located field
             * the B pictures in front of it derive their direct
             * zero flags from; they are coded next, before any
             * other anchor can replace it. */
            size_t nb = (size_t)(encoder->mb_width * 4u) *
                        (encoder->mb_height * 4u);
            memcpy(encoder->b_col_mv, encoder->part_mv, nb * 4u);
            memcpy(encoder->b_col_ref, encoder->part_ref, nb);
            memcpy(encoder->b_col_kind, encoder->mb_kind,
                   (size_t)encoder->mb_width * encoder->mb_height);
        }
        encoder->pic_count++;
        encoder->last_keyframe = keyframe ? 1u : 0u;
        encoder->force_keyframe = 0u; /* request consumed */
        encoder->stat_frame_bytes = (uint32_t)*bytes_written;
        encoder->stat_frame_qp = (uint32_t)frame_qp;
        if (encoder->rc_enabled) {
            if (encoder->rc_mode == RIN_MEDIA_H264_RC_CRF)
                h264_rc_update_crf(encoder, cls, scene_cut,
                                   (uint32_t)*bytes_written, frame_qp);
            else if (encoder->rc_mode == RIN_MEDIA_H264_RC_VBR)
                h264_rc_update_vbr(encoder, cls, scene_cut,
                                   (uint32_t)*bytes_written, frame_qp);
            else
                h264_rc_update(encoder, cls, scene_cut,
                               (uint32_t)*bytes_written, frame_qp);
        }
        if (cls == RIN_MEDIA_H264_PICTURE_B) {
            /* Never a reference: the DPB is untouched and the
             * reconstruction stays in the ring's free slot, where
             * the next picture will overwrite it. */
        } else if ((encoder->part_enabled != 0u ||
                    encoder->max_refs > 1u)) {
            /* Slice-34 ring discipline: the slot just
             * reconstructed becomes list entry 0 (an IDR flushes
             * the list to itself alone), older entries slide
             * back and the oldest falls out at max_refs. The
             * next reconstruction slot is a ring slot the list
             * does not hold. */
            uint32_t fb = (uint32_t)(encoder->width * encoder->height) +
                          2u * (uint32_t)(encoder->width / 2u) *
                                   (uint32_t)(encoder->height / 2u);
            uint32_t slot = encoder->ring_slot;
            uint32_t i, next;
            if (keyframe) {
                encoder->dpb_count = 1u;
                encoder->dpb_slot[0] = slot;
            } else {
                uint32_t n = encoder->dpb_count + 1u;
                if (n > encoder->max_refs) n = encoder->max_refs;
                for (i = n - 1u; i > 0u; --i)
                    encoder->dpb_slot[i] = encoder->dpb_slot[i - 1u];
                encoder->dpb_slot[0] = slot;
                encoder->dpb_count = n;
            }
            for (i = 0; i < encoder->dpb_count; ++i) {
                const uint8_t* base = encoder->ring_base +
                                      (size_t)encoder->dpb_slot[i] * fb;
                encoder->dpb_y[i] = base;
                encoder->dpb_u[i] = base +
                                    (size_t)encoder->width *
                                        encoder->height;
                encoder->dpb_v[i] = encoder->dpb_u[i] +
                                    (size_t)(encoder->width / 2u) *
                                        (encoder->height / 2u);
            }
            next = 0u;
            for (;;) {
                int held = 0;
                for (i = 0; i < encoder->dpb_count; ++i)
                    if (encoder->dpb_slot[i] == next) held = 1;
                if (!held) break;
                ++next;
            }
            encoder->ring_slot = next;
            encoder->recon_y = encoder->ring_base + (size_t)next * fb;
            encoder->recon_u = encoder->recon_y +
                               (size_t)encoder->width * encoder->height;
            encoder->recon_v = encoder->recon_u +
                               (size_t)(encoder->width / 2u) *
                                   (encoder->height / 2u);
            encoder->ref_y = (uint8_t*)encoder->dpb_y[0];
            encoder->ref_u = (uint8_t*)encoder->dpb_u[0];
            encoder->ref_v = (uint8_t*)encoder->dpb_v[0];
        } else {
            /* The picture just reconstructed becomes the reference
             * for the next one. */
            uint8_t* ty = encoder->recon_y;
            uint8_t* tu = encoder->recon_u;
            uint8_t* tv = encoder->recon_v;
            encoder->recon_y = encoder->ref_y;
            encoder->recon_u = encoder->ref_u;
            encoder->recon_v = encoder->ref_v;
            encoder->ref_y = ty;
            encoder->ref_u = tu;
            encoder->ref_v = tv;
        }
        return RIN_MEDIA_H264_ENCODE_OK;
    fail:
        encoder->stat_mb_i16 = saved_stats[0];
        encoder->stat_mb_i4 = saved_stats[1];
        encoder->stat_mb_inter = saved_stats[2];
        encoder->stat_mb_skip = saved_stats[3];
        encoder->stat_mb_p16x8 = saved_stats2[0];
        encoder->stat_mb_p8x16 = saved_stats2[1];
        encoder->stat_mb_p8x8 = saved_stats2[2];
        encoder->stat_mb_multiref = saved_stats2[3];
        encoder->stat_mb_p4x4 = saved_stats2[4];
        encoder->stat_mb_b_l0 = saved_stats_b[0];
        encoder->stat_mb_b_l1 = saved_stats_b[1];
        encoder->stat_mb_b_bi = saved_stats_b[2];
        encoder->stat_mb_b_direct = saved_stats_b[3];
        encoder->last_keyframe = saved_keyframe;
        encoder->qp = saved_qp;
        encoder->qp_chroma = saved_qpc;
        return RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL;
        }
    }
}

/* Lookahead frame queue and source analysis (slice 32)
 *
 * The estimator prices a queued frame without encoding it,
 * from the source alone:
 *
 * - Intra cost: the sum, over every 4x4 block of every plane,
 *   of the absolute Hadamard AC coefficients (the DC term
 *   excluded -- a flat block is free however bright it is).
 *   This is the texture energy an intra picture must spend
 *   bits describing, in the transform domain the encoder
 *   itself codes in.
 * - Inter cost: per macroblock, a small integer-pel diamond
 *   search (steps 8/4/2/1) against the previous SOURCE frame
 *   (the lookahead has no future reconstructions; the previous
 *   source is the standard stand-in) gives a motion vector;
 *   the macroblock is priced at the Hadamard energy of its
 *   residual at that vector (all coefficients, DC included --
 *   residual DC is real inter cost), capped by the
 *   macroblock's own intra cost, since the encoder can always
 *   fall back to coding it intra. Chroma is priced by its
 *   zero-motion residual energy. A frame with no predecessor
 *   is priced as intra.
 * - Predicted cut: the encoder's own rule (mean absolute luma
 *   difference against the reference above 32) applied to
 *   source frames instead of the reconstruction.
 *
 * On noise the per-frame costs come out near-equal -- the
 * estimator is deliberately honest about that: it cannot rank
 * one noise frame against another, and the planner's response
 * (spread the budget evenly) is exactly the behaviour the
 * causal controller lacks there. The analysis is
 * O(pixels * search taps): measured against full encodes in
 * the slice-32 harness (see README), and its memory is the
 * queue itself, accounted in the scratch layout. */

/* Hadamard energy of one 4x4 block: absolute coefficient sum
 * with (with_dc == 0) or without the DC term. */
static double h264_la_block_energy(const uint8_t* p, size_t stride,
                                   int with_dc)
{
    int32_t b[16];
    double s = 0.0;
    int x, y, i;
    for (y = 0; y < 4; ++y)
        for (x = 0; x < 4; ++x)
            b[y * 4 + x] = (int32_t)p[(size_t)y * stride + (size_t)x];
    h264_hadamard4(b);
    for (i = with_dc ? 0 : 1; i < 16; ++i)
        s += fabs((double)b[i]);
    return s;
}

/* Residual Hadamard energy of one 4x4 block (all coefficients). */
static double h264_la_res_energy(const uint8_t* cur, size_t cs,
                                 const uint8_t* ref, size_t rs)
{
    int32_t b[16];
    double s = 0.0;
    int x, y, i;
    for (y = 0; y < 4; ++y)
        for (x = 0; x < 4; ++x)
            b[y * 4 + x] =
                (int32_t)cur[(size_t)y * cs + (size_t)x] -
                (int32_t)ref[(size_t)y * rs + (size_t)x];
    h264_hadamard4(b);
    for (i = 0; i < 16; ++i) s += fabs((double)b[i]);
    return s;
}

/* The intra proxy of one frame: the sum of |Hadamard AC| over
 * every 4x4 block of every plane. The planes come with their
 * strides; the lookahead passes its packed queue frames
 * (stride == plane width), the slice-33 startup seed passes
 * the caller's frame as-is. The summation order depends only
 * on the frame dimensions, so both callers see identical
 * values for identical pixels. */
static double h264_la_intra_cost(const RinMediaH264EncoderV1* enc,
                                 const uint8_t* y, size_t sy,
                                 const uint8_t* u, size_t su,
                                 const uint8_t* v, size_t sv)
{
    uint32_t w = enc->width, h = enc->height;
    double s = 0.0;
    uint32_t bx, by;
    int c;
    for (by = 0; by < h; by += 4u)
        for (bx = 0; bx < w; bx += 4u)
            s += h264_la_block_energy(y + (size_t)by * sy + bx,
                                      sy, 0);
    for (c = 0; c < 2; ++c) {
        const uint8_t* p = c == 0 ? u : v;
        size_t sp = c == 0 ? su : sv;
        uint32_t cw = w / 2u, ch = h / 2u;
        for (by = 0; by < ch; by += 4u)
            for (bx = 0; bx < cw; bx += 4u)
                s += h264_la_block_energy(
                    p + (size_t)by * sp + bx, sp, 0);
    }
    return s;
}

static uint32_t h264_la_sad16(const uint8_t* a, size_t as,
                              const uint8_t* b, size_t bs)
{
    uint32_t s = 0;
    int x, y;
    for (y = 0; y < 16; ++y) {
        const uint8_t* ar = a + (size_t)y * as;
        const uint8_t* br = b + (size_t)y * bs;
        for (x = 0; x < 16; ++x) {
            int d = (int)ar[x] - (int)br[x];
            s += (uint32_t)(d < 0 ? -d : d);
        }
    }
    return s;
}

/* Analyse one packed queued frame against its packed
 * predecessor (NULL for the stream's first frame) and record
 * the results in the slot's analysis record. */
static void h264_la_analyse(RinMediaH264EncoderV1* enc,
                            uint32_t slot, const uint8_t* y,
                            const uint8_t* u, const uint8_t* v,
                            const uint8_t* py, const uint8_t* pu,
                            const uint8_t* pv)
{
    uint32_t w = enc->width, h = enc->height;
    double intra = h264_la_intra_cost(enc, y, w, u, w / 2u, v,
                                      w / 2u);
    enc->la_proxy_intra[slot] = intra;
    if (py == NULL) {
        enc->la_proxy_inter[slot] = intra;
        enc->la_cut[slot] = 1u;
        return;
    }
    {
        double inter = 0.0;
        uint64_t zmv_sad = 0;
        uint32_t mbx, mby;
        int c;
        for (mby = 0; mby < enc->mb_height; ++mby) {
            for (mbx = 0; mbx < enc->mb_width; ++mbx) {
                int x0 = (int)mbx * 16, y0 = (int)mby * 16;
                const uint8_t* cur = y + (size_t)y0 * w + (size_t)x0;
                const uint8_t* ref = py + (size_t)y0 * w + (size_t)x0;
                int bdx = 0, bdy = 0;
                uint32_t bsad = h264_la_sad16(cur, w, ref, w);
                double mb_intra = 0.0, mb_res = 0.0;
                int step, d;
                zmv_sad += bsad;
                /* Diamond refinement at steps 8/4/2/1. */
                for (step = 8; step >= 1; step >>= 1) {
                    static const int8_t dirs[4][2] = {
                        {1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                    for (d = 0; d < 4; ++d) {
                        int nx = bdx + dirs[d][0] * step;
                        int ny = bdy + dirs[d][1] * step;
                        uint32_t s;
                        if (x0 + nx < 0 || y0 + ny < 0 ||
                            x0 + nx + 16 > (int)w ||
                            y0 + ny + 16 > (int)h)
                            continue;
                        s = h264_la_sad16(
                            cur, w,
                            py + (size_t)(y0 + ny) * w +
                                (size_t)(x0 + nx),
                            w);
                        if (s < bsad) {
                            bsad = s;
                            bdx = nx;
                            bdy = ny;
                        }
                    }
                }
                {
                    int sx, sy;
                    for (sy = 0; sy < 4; ++sy)
                        for (sx = 0; sx < 4; ++sx) {
                            const uint8_t* cb =
                                cur + (size_t)(sy * 4) * w +
                                (size_t)(sx * 4);
                            const uint8_t* rb =
                                py + (size_t)(y0 + bdy + sy * 4) *
                                         w +
                                (size_t)(x0 + bdx + sx * 4);
                            mb_intra += h264_la_block_energy(
                                cb, w, 0);
                            mb_res += h264_la_res_energy(cb, w, rb,
                                                         w);
                        }
                }
                inter += mb_res < mb_intra ? mb_res : mb_intra;
            }
        }
        /* Chroma at zero motion (chroma follows luma motion in
         * the real coder; zero-motion residual energy is the
         * estimator's stand-in). */
        for (c = 0; c < 2; ++c) {
            const uint8_t* cp = c == 0 ? u : v;
            const uint8_t* pp = c == 0 ? pu : pv;
            uint32_t cw = w / 2u, ch = h / 2u, bx, by;
            for (by = 0; by < ch; by += 4u)
                for (bx = 0; bx < cw; bx += 4u)
                    inter += h264_la_res_energy(
                        cp + (size_t)by * cw + bx, cw,
                        pp + (size_t)by * cw + bx, cw);
        }
        enc->la_proxy_inter[slot] = inter;
        enc->la_cut[slot] =
            zmv_sad > 32ull * (uint64_t)w * (uint64_t)h ? 1u : 0u;
    }
}

/* Emit the oldest queued frame. On success the frame leaves
 * the queue, the calibration learns from it, and it becomes
 * the analysis reference for whatever is queued next after a
 * drain. On failure nothing has moved (the picture encoder is
 * failure-atomic and the queue bookkeeping runs only after
 * it succeeds). */
static int h264_la_emit(RinMediaH264EncoderV1* enc,
                        uint8_t* output, size_t output_capacity,
                        size_t* bytes_written)
{
    uint32_t slots = enc->la_frames + 1u;
    uint32_t slot = enc->la_head;
    size_t y = (size_t)enc->width * enc->height;
    size_t c = y / 4u, fb = y + 2u * c;
    const uint8_t* base = enc->la_ring + (size_t)slot * fb;
    H264Frame frame;
    int rc;
    frame.y = base;
    frame.stride_y = enc->width;
    frame.u = base + y;
    frame.stride_u = enc->width / 2u;
    frame.v = base + y + c;
    frame.stride_v = enc->width / 2u;
    rc = h264_encode_picture(enc, &frame, output, output_capacity,
                             bytes_written);
    if (rc != RIN_MEDIA_H264_ENCODE_OK) return rc;
    {
        int keyframe = enc->last_keyframe != 0u;
        double proxy = keyframe ? enc->la_proxy_intra[slot]
                                : enc->la_proxy_inter[slot];
        if (proxy >= 16.0) {
            double xm = (double)enc->stat_frame_bytes * 8.0 *
                        pow(2.0, (double)enc->stat_frame_qp / 6.0);
            double ratio = xm / proxy;
            double* cal = keyframe ? &enc->la_cal_intra
                                   : &enc->la_cal_inter;
            uint32_t bit = keyframe ? 1u : 2u;
            if (enc->la_cal_valid & bit) {
                if (ratio < *cal * 0.25) ratio = *cal * 0.25;
                if (ratio > *cal * 4.0) ratio = *cal * 4.0;
                *cal = 0.5 * *cal + 0.5 * ratio;
            } else {
                *cal = ratio;
            }
            enc->la_cal_valid |= bit;
        }
    }
    memcpy(enc->la_prev, base, fb);
    enc->la_prev_valid = 1u;
    enc->la_head = (slot + 1u) % slots;
    enc->la_count--;
    return RIN_MEDIA_H264_ENCODE_OK;
}

/* Queue one frame (packed copy + analysis); emit the oldest
 * frame when the queue thereby exceeds the lookahead. A failed
 * emission rolls the queue back to its pre-call state, so the
 * call is failure-atomic as a whole. */
static int h264_la_push(RinMediaH264EncoderV1* enc,
                        const H264Frame* frame, uint8_t* output,
                        size_t output_capacity,
                        size_t* bytes_written)
{
    uint32_t slots = enc->la_frames + 1u;
    uint32_t slot = (enc->la_head + enc->la_count) % slots;
    size_t w = enc->width, h = enc->height;
    size_t y = w * h, c = y / 4u, fb = y + 2u * c;
    uint8_t* dst = enc->la_ring + (size_t)slot * fb;
    const uint8_t *py = NULL, *pu = NULL, *pv = NULL;
    uint32_t row;
    for (row = 0; row < h; ++row)
        memcpy(dst + row * w, frame->y + row * frame->stride_y, w);
    for (row = 0; row < h / 2u; ++row) {
        memcpy(dst + y + row * (w / 2u),
               frame->u + row * frame->stride_u, w / 2u);
        memcpy(dst + y + c + row * (w / 2u),
               frame->v + row * frame->stride_v, w / 2u);
    }
    if (enc->la_count > 0u) {
        uint32_t ps = (enc->la_head + enc->la_count - 1u) % slots;
        const uint8_t* b = enc->la_ring + (size_t)ps * fb;
        py = b;
        pu = b + y;
        pv = b + y + c;
    } else if (enc->la_prev_valid) {
        py = enc->la_prev;
        pu = py + y;
        pv = py + y + c;
    }
    h264_la_analyse(enc, slot, dst, dst + y, dst + y + c, py, pu,
                    pv);
    enc->la_count++;
    if (enc->la_count > enc->la_frames) {
        int rc = h264_la_emit(enc, output, output_capacity,
                              bytes_written);
        if (rc != RIN_MEDIA_H264_ENCODE_OK) {
            enc->la_count--;
            return rc;
        }
        return RIN_MEDIA_H264_ENCODE_OK;
    }
    *bytes_written = 0;
    return RIN_MEDIA_H264_ENCODE_OK;
}

/* The B-picture reorder machine (slice 35)
 *
 * Input arrives in presentation order; pictures leave in decode
 * order, at most one per call. Frames since the last anchor sit
 * untyped in `pending` until their segment is closed -- by the
 * anchor grid (an anchor every max_b + 1 pictures), by the IDR
 * interval landing on a presentation index, by a source-domain
 * scene cut, or by a flush making the last queued frame the
 * final anchor. Closing a segment types it into the `ready`
 * decode-order queue: a P anchor first, then the B pictures in
 * front of it; an IDR anchor instead codes the pictures in front
 * of it as a P chain in presentation order first, so a B picture
 * never straddles an IDR and never references across a cut. Each
 * encode call then codes the head of `ready` when there is one.
 * In steady state an anchor is coded by the call it arrives in
 * and a B picture emerges max_b + 1 calls after it arrived; the
 * only zero-byte calls are the first segment's queueing (and any
 * refill after a full drain). A caller keyframe request marks
 * the next anchor an IDR. The whole queue is one value struct,
 * so a failed call rolls it back by assignment and the
 * failure-atomic contract holds exactly as in the causal path:
 * a too-small output span queues nothing and emits nothing.
 *
 * Scene cuts are detected on SOURCE frames here -- the causal
 * path's mean-absolute-luma threshold of 32, applied against the
 * previous source frame instead of the reference reconstruction
 * -- because the typing decision must precede coding: by the
 * time a reconstruction-based rule could see the cut, the
 * pictures in front of it would already be typed as B pictures
 * referencing across it. */

static uint32_t h264_b_slot_alloc(RinMediaH264EncoderV1* enc)
{
    uint32_t i;
    for (i = 0; i < enc->max_b + 2u; ++i)
        if ((enc->b_queue.slot_used & (1u << i)) == 0u) {
            enc->b_queue.slot_used |= 1u << i;
            return i;
        }
    return 0; /* unreachable: uncoded pictures never exceed
               * max_b + 1 (each call ingests one and codes one
               * whenever work is ready) */
}

static void h264_b_ready_push(RinMediaH264EncoderV1* enc,
                              RinMediaH264BQueueEntryV1 e)
{
    enc->b_queue.ready[enc->b_queue.ready_count++] = e;
}

/* Close the pending segment with `anchor`: type the pending
 * pictures and the anchor into the ready queue in decode order
 * and advance the anchor / IDR bookkeeping. */
static void h264_b_close_segment(RinMediaH264EncoderV1* enc,
                                 RinMediaH264BQueueEntryV1 anchor,
                                 int anchor_type, int scene_cut)
{
    RinMediaH264BQueueV1* q = &enc->b_queue;
    uint32_t i;
    anchor.picture_type = (uint32_t)anchor_type;
    anchor.scene_cut = (uint32_t)scene_cut;
    if (anchor_type == RIN_MEDIA_H264_PICTURE_I) {
        for (i = 0; i < q->pending_count; ++i) {
            RinMediaH264BQueueEntryV1 e = q->pending[i];
            e.picture_type = RIN_MEDIA_H264_PICTURE_P;
            e.poc = 2 * ((int64_t)e.presentation_index -
                         q->last_idr_index);
            h264_b_ready_push(enc, e);
        }
        anchor.poc = 0;
        h264_b_ready_push(enc, anchor);
        q->last_idr_index = (int64_t)anchor.presentation_index;
        q->force_next_idr = 0;
    } else {
        anchor.poc = 2 * ((int64_t)anchor.presentation_index -
                          q->last_idr_index);
        h264_b_ready_push(enc, anchor);
        for (i = 0; i < q->pending_count; ++i) {
            RinMediaH264BQueueEntryV1 e = q->pending[i];
            e.picture_type = RIN_MEDIA_H264_PICTURE_B;
            e.poc = 2 * ((int64_t)e.presentation_index -
                         q->last_idr_index);
            h264_b_ready_push(enc, e);
        }
    }
    q->pending_count = 0;
    q->last_anchor_index = (int64_t)anchor.presentation_index;
}

/* Code the head of the ready queue. On failure the caller
 * restores the queue snapshot, so this only advances state on
 * success. */
static int h264_b_emit(RinMediaH264EncoderV1* enc, uint8_t* output,
                       size_t output_capacity, size_t* bytes_written)
{
    RinMediaH264BQueueV1* q = &enc->b_queue;
    RinMediaH264BQueueEntryV1 e = q->ready[0];
    size_t y = (size_t)enc->width * enc->height;
    size_t c = y / 4u, fb = y + 2u * c;
    const uint8_t* base = enc->b_queue_frames + (size_t)e.slot * fb;
    H264Frame frame;
    int rc;
    uint32_t i;
    frame.y = base;
    frame.stride_y = enc->width;
    frame.u = base + y;
    frame.stride_u = enc->width / 2u;
    frame.v = base + y + c;
    frame.stride_v = enc->width / 2u;
    enc->b_cur_valid = 1;
    enc->b_cur_type = e.picture_type;
    enc->b_cur_scene_cut = e.scene_cut;
    enc->b_cur_presentation = e.presentation_index;
    enc->b_cur_poc = e.poc;
    rc = h264_encode_picture(enc, &frame, output, output_capacity,
                             bytes_written);
    enc->b_cur_valid = 0;
    if (rc != RIN_MEDIA_H264_ENCODE_OK) return rc;
    for (i = 1; i < q->ready_count; ++i) q->ready[i - 1] = q->ready[i];
    q->ready_count--;
    q->slot_used &= ~(1u << e.slot);
    return RIN_MEDIA_H264_ENCODE_OK;
}

static int h264_b_push(RinMediaH264EncoderV1* enc,
                       const H264Frame* frame, uint8_t* output,
                       size_t output_capacity, size_t* bytes_written)
{
    RinMediaH264BQueueV1 saved = enc->b_queue;
    uint32_t saved_force = enc->force_keyframe;
    RinMediaH264BQueueV1* q = &enc->b_queue;
    RinMediaH264BQueueEntryV1 e;
    size_t w = enc->width, h = enc->height;
    size_t y = w * h, c = y / 4u, fb = y + 2u * c;
    uint8_t* dst;
    uint32_t row;
    int cut = 0, rc;
    if (enc->force_keyframe) {
        q->force_next_idr = 1;
        enc->force_keyframe = 0;
    }
    /* The source-domain scene-cut rule, against the previous
     * source frame's luma (kept across queue drains). */
    if (q->prev_valid) {
        uint64_t sad = 0;
        uint32_t x, yy;
        for (yy = 0; yy < enc->height; ++yy)
            for (x = 0; x < enc->width; ++x) {
                int d = (int)frame->y[yy * frame->stride_y + x] -
                        (int)enc->b_prev_luma[yy * w + x];
                sad += (uint64_t)(d < 0 ? -d : d);
            }
        cut = sad > 32ull * (uint64_t)w * (uint64_t)h;
    }
    memset(&e, 0, sizeof(e));
    e.presentation_index = q->input_count;
    e.slot = h264_b_slot_alloc(enc);
    dst = enc->b_queue_frames + (size_t)e.slot * fb;
    for (row = 0; row < h; ++row)
        memcpy(dst + row * w, frame->y + row * frame->stride_y, w);
    for (row = 0; row < h / 2u; ++row) {
        memcpy(dst + y + row * (w / 2u),
               frame->u + row * frame->stride_u, w / 2u);
        memcpy(dst + y + c + row * (w / 2u),
               frame->v + row * frame->stride_v, w / 2u);
    }
    q->input_count++;
    if (e.presentation_index == 0u) {
        e.picture_type = RIN_MEDIA_H264_PICTURE_I;
        e.poc = 0;
        h264_b_ready_push(enc, e);
        q->last_anchor_index = 0;
        q->last_idr_index = 0;
        q->force_next_idr = 0;
    } else if (cut) {
        h264_b_close_segment(enc, e, RIN_MEDIA_H264_PICTURE_I, 1);
    } else if ((int64_t)e.presentation_index - q->last_idr_index >=
               (int64_t)enc->idr_interval) {
        /* The interval applies to presentation index exactly,
         * shortening the segment when it does not land on the
         * anchor grid. */
        h264_b_close_segment(enc, e, RIN_MEDIA_H264_PICTURE_I, 0);
    } else if ((int64_t)e.presentation_index - q->last_anchor_index >=
               (int64_t)enc->max_b + 1) {
        h264_b_close_segment(enc, e,
                             q->force_next_idr
                                 ? RIN_MEDIA_H264_PICTURE_I
                                 : RIN_MEDIA_H264_PICTURE_P,
                             0);
    } else {
        q->pending[q->pending_count++] = e;
    }
    if (q->ready_count != 0u) {
        rc = h264_b_emit(enc, output, output_capacity, bytes_written);
        if (rc != RIN_MEDIA_H264_ENCODE_OK) {
            enc->b_queue = saved;
            enc->force_keyframe = saved_force;
            return rc;
        }
    } else {
        *bytes_written = 0;
    }
    /* The previous-source luma advances only on a successful
     * call, with the frame just ingested (its slot copy is still
     * intact even when this call coded and freed it). */
    memcpy(enc->b_prev_luma, dst, y);
    q->prev_valid = 1;
    return RIN_MEDIA_H264_ENCODE_OK;
}

static int h264_b_flush(RinMediaH264EncoderV1* enc, uint8_t* output,
                        size_t output_capacity, size_t* bytes_written)
{
    RinMediaH264BQueueV1 saved = enc->b_queue;
    uint32_t saved_force = enc->force_keyframe;
    RinMediaH264BQueueV1* q = &enc->b_queue;
    int rc;
    if (enc->force_keyframe) {
        q->force_next_idr = 1;
        enc->force_keyframe = 0;
    }
    if (q->pending_count != 0u) {
        /* The last queued frame becomes the final anchor (an IDR
         * when a keyframe request is pending, with the pictures
         * in front of it a P chain, as for any IDR anchor). */
        RinMediaH264BQueueEntryV1 anchor =
            q->pending[q->pending_count - 1u];
        q->pending_count--;
        h264_b_close_segment(enc, anchor,
                             q->force_next_idr
                                 ? RIN_MEDIA_H264_PICTURE_I
                                 : RIN_MEDIA_H264_PICTURE_P,
                             0);
    }
    if (q->ready_count == 0u) {
        *bytes_written = 0;
        return RIN_MEDIA_H264_ENCODE_OK;
    }
    rc = h264_b_emit(enc, output, output_capacity, bytes_written);
    if (rc != RIN_MEDIA_H264_ENCODE_OK) {
        enc->b_queue = saved;
        enc->force_keyframe = saved_force;
        return rc;
    }
    return RIN_MEDIA_H264_ENCODE_OK;
}

int rin_media_h264_encode_frame(
    RinMediaH264EncoderV1* encoder, const uint8_t* plane_y,
    size_t stride_y, const uint8_t* plane_u, size_t stride_u,
    const uint8_t* plane_v, size_t stride_v, uint8_t* output,
    size_t output_capacity, size_t* bytes_written)
{
    H264Frame frame;
    if (bytes_written != NULL) *bytes_written = 0;
    if (encoder == NULL || encoder->ready == 0u || plane_y == NULL ||
        plane_u == NULL || plane_v == NULL || bytes_written == NULL ||
        stride_y < encoder->width || stride_u < encoder->width / 2u ||
        stride_v < encoder->width / 2u)
        return RIN_MEDIA_H264_ENCODE_INVALID;
    if (output == NULL && output_capacity != 0u)
        return RIN_MEDIA_H264_ENCODE_INVALID;
    frame.y = plane_y;
    frame.stride_y = stride_y;
    frame.u = plane_u;
    frame.stride_u = stride_u;
    frame.v = plane_v;
    frame.stride_v = stride_v;
    if (encoder->max_b != 0u)
        return h264_b_push(encoder, &frame, output, output_capacity,
                           bytes_written);
    if (encoder->la_frames != 0u)
        return h264_la_push(encoder, &frame, output,
                            output_capacity, bytes_written);
    return h264_encode_picture(encoder, &frame, output,
                               output_capacity, bytes_written);
}

int rin_media_h264_encode_flush(RinMediaH264EncoderV1* encoder,
                                uint8_t* output,
                                size_t output_capacity,
                                size_t* bytes_written)
{
    if (bytes_written != NULL) *bytes_written = 0;
    if (encoder == NULL || encoder->ready == 0u ||
        bytes_written == NULL)
        return RIN_MEDIA_H264_ENCODE_INVALID;
    if (output == NULL && output_capacity != 0u)
        return RIN_MEDIA_H264_ENCODE_INVALID;
    if (encoder->max_b != 0u)
        return h264_b_flush(encoder, output, output_capacity,
                            bytes_written);
    if (encoder->la_frames == 0u || encoder->la_count == 0u)
        return RIN_MEDIA_H264_ENCODE_OK;
    return h264_la_emit(encoder, output, output_capacity,
                        bytes_written);
}

int rin_media_h264_encode_last_frame_keyframe(
    const RinMediaH264EncoderV1* encoder)
{
    if (encoder == NULL || encoder->ready == 0u) return 0;
    return encoder->last_keyframe != 0u ? 1 : 0;
}

int rin_media_h264_encode_request_keyframe(
    RinMediaH264EncoderV1* encoder)
{
    if (encoder == NULL || encoder->ready == 0u)
        return RIN_MEDIA_H264_ENCODE_INVALID;
    encoder->force_keyframe = 1u;
    return RIN_MEDIA_H264_ENCODE_OK;
}

int rin_media_h264_encode_stats(const RinMediaH264EncoderV1* encoder,
                                RinMediaH264EncodeStatsV1* stats,
                                size_t stats_size)
{
    if (encoder == NULL || encoder->ready == 0u || stats == NULL ||
        stats_size < sizeof(*stats) ||
        stats->struct_size != sizeof(*stats))
        return RIN_MEDIA_H264_ENCODE_INVALID;
    stats->mb_intra_16x16 = encoder->stat_mb_i16;
    stats->mb_intra_4x4 = encoder->stat_mb_i4;
    stats->mb_inter = encoder->stat_mb_inter;
    stats->mb_skip = encoder->stat_mb_skip;
    stats->keyframe = encoder->last_keyframe;
    stats->last_frame_bytes = encoder->stat_frame_bytes;
    stats->last_frame_qp = encoder->stat_frame_qp;
    stats->rc_enabled = encoder->rc_enabled;
    stats->rc_buffer_level_bits = 0;
    stats->rc_buffer_capacity_bits = 0;
    stats->rc_clamped_bits = 0;
    stats->rc_mode = encoder->rc_mode;
    stats->rc_peak_bitrate = encoder->rc_peak_bitrate;
    stats->rc_avg_error_bits = 0;
    stats->mb_part_16x8 = encoder->stat_mb_p16x8;
    stats->mb_part_8x16 = encoder->stat_mb_p8x16;
    stats->mb_part_8x8 = encoder->stat_mb_p8x8;
    stats->mb_multiref = encoder->stat_mb_multiref;
    stats->mb_part_4x4 = encoder->stat_mb_p4x4;
    stats->last_picture_type = encoder->stat_picture_type;
    stats->last_frame_num = encoder->stat_frame_num;
    stats->mb_b_l0 = encoder->stat_mb_b_l0;
    stats->mb_b_l1 = encoder->stat_mb_b_l1;
    stats->mb_b_bi = encoder->stat_mb_b_bi;
    stats->mb_b_direct = encoder->stat_mb_b_direct;
    stats->last_presentation_index = encoder->stat_presentation_index;
    stats->last_decode_index = encoder->stat_decode_index;
    stats->last_poc = encoder->stat_poc;
    if (encoder->rc_enabled) {
        stats->rc_buffer_level_bits =
            (int32_t)encoder->rc_buffer_level;
        stats->rc_buffer_capacity_bits = encoder->rc_vbv_bits;
        stats->rc_clamped_bits =
            encoder->rc_clamped_bits > 0xffffffffull
                ? 0xffffffffu
                : (uint32_t)encoder->rc_clamped_bits;
        if (encoder->rc_mode == RIN_MEDIA_H264_RC_VBR) {
            double e = encoder->rc_avg_error;
            stats->rc_avg_error_bits =
                e > 2147483647.0 ? INT32_MAX
                                 : e < -2147483647.0
                                       ? INT32_MIN
                                       : (int32_t)e;
        }
    }
    return RIN_MEDIA_H264_ENCODE_OK;
}
