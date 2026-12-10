/* SPDX-License-Identifier: MIT */
/* Original H.264 decoder: see rinmedia_h264_decode.h for the
 * supported subset and the explicit unsupported boundaries. Written
 * from the structure of ITU-T H.264 (bitstream syntax, CAVLC and
 * CABAC entropy coding, inverse quantisation and transforms, intra
 * prediction, motion compensation, reference management and the
 * deblocking filter); the only borrowed material is the standard's
 * normative constant tables (including the CABAC context
 * initialisation and arithmetic tables in rinmedia_h264_cabac.h,
 * shared with the encoder). No third-party decoder code was
 * copied. */
#include "rinmedia_h264_decode.h"
#include "rinmedia_h264_cabac.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* Small helpers (mirrors of the encoder's arithmetic conventions).   */

static int h264_clip_u8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

static int32_t h264_asr(int32_t v, int shift)
{
    if (v >= 0) return v >> shift;
    return (int32_t)(-((-(int64_t)v + ((1 << shift) - 1)) >> shift));
}

static int h264_clip3(int lo, int hi, int v)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Quantisation scaling list V (ITU-T H.264 8.5.11): category A is
 * (even, even) positions, B is (odd, odd), C is the rest. The
 * decoder only needs the inverse direction of the encoder's pair. */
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

static const int8_t h264_zigzag[16] = {0, 1, 4, 8, 5, 2, 3, 6,
                                       9, 12, 13, 10, 7, 11, 14, 15};
static const int8_t h264_inv_zigzag[16] = {0, 1, 5, 6, 2, 4, 7, 12,
                                           3, 8, 11, 13, 9, 10, 14, 15};

/* CodedBlockPattern codeNum mapping (ITU-T H.264 Table 9-4): the
 * ue(v) codeNum read from the bitstream indexes these tables to
 * give CodedBlockPattern (luma bits | chroma << 4). */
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

/* Deblocking thresholds: ITU-T H.264 Tables 8-16 (alpha),
 * 8-17 (beta) and 8-18 (tC0, columns for bS = 1, 2, 3).
 * Normative constants of the standard. */
static const uint8_t h264_alpha[52] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 4, 4, 5, 6, 7, 8, 9, 10, 12, 13,
    15, 17, 20, 22, 25, 28, 32, 36, 40, 45, 50, 56, 63,
    71, 80, 90, 101, 113, 127, 144, 162, 182, 203, 226, 255, 255
};
static const uint8_t h264_beta[52] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4,
    6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12,
    12, 13, 13, 14, 14, 15, 15, 16, 16, 17, 17, 18, 18
};
static const uint8_t h264_tc0[52][3] = {
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 0},
    {0, 0, 1},
    {0, 0, 1},
    {0, 0, 1},
    {0, 0, 1},
    {0, 1, 1},
    {0, 1, 1},
    {1, 1, 1},
    {1, 1, 1},
    {1, 1, 1},
    {1, 1, 1},
    {1, 1, 2},
    {1, 1, 2},
    {1, 1, 2},
    {1, 1, 2},
    {1, 2, 3},
    {1, 2, 3},
    {2, 2, 3},
    {2, 2, 4},
    {2, 3, 4},
    {2, 3, 4},
    {3, 3, 5},
    {3, 4, 6},
    {3, 4, 6},
    {4, 5, 7},
    {4, 5, 8},
    {4, 6, 9},
    {5, 7, 10},
    {6, 8, 11},
    {6, 8, 13},
    {7, 10, 14},
    {8, 11, 16},
    {9, 12, 18},
    {10, 13, 20},
    {11, 15, 23},
    {13, 17, 25},
};

/* ------------------------------------------------------------------ */
/* Bit reader over one NAL unit's payload with on-the-fly emulation
 * prevention removal (a 0x03 byte following two 0x00 bytes is a
 * stuffing byte, never data). All reads are bounded by the NAL
 * span; running past the end sets the overrun flag and yields 0
 * bits, and callers turn any overrun into a CORRUPT result. */

typedef struct H264Bits {
    const uint8_t* data;
    size_t size;
    size_t pos;      /* next raw byte to consume */
    uint32_t bitbuf; /* pending bits, right-aligned */
    int bitcount;    /* number of pending bits (0..24) */
    int zero_run;    /* consecutive emitted 0x00 bytes */
    int overrun;
} H264Bits;

static void hb_init(H264Bits* b, const uint8_t* data, size_t size)
{
    b->data = data;
    b->size = size;
    b->pos = 0;
    b->bitbuf = 0;
    b->bitcount = 0;
    b->zero_run = 0;
    b->overrun = 0;
}

/* Consume one RBSP byte (after emulation prevention removal), or
 * return -1 at the end of the span. */
static int hb_byte(H264Bits* b)
{
    for (;;) {
        uint8_t v;
        if (b->pos >= b->size) return -1;
        v = b->data[b->pos++];
        if (b->zero_run >= 2 && v == 0x03u) {
            b->zero_run = 0;
            continue; /* stuffing byte: skip and read the real byte */
        }
        b->zero_run = v == 0u ? b->zero_run + 1 : 0;
        return v;
    }
}

static uint32_t hb_u(H264Bits* b, int count)
{
    uint32_t v = 0;
    int i;
    for (i = 0; i < count; ++i) {
        int bit;
        if (b->bitcount == 0) {
            int byte = hb_byte(b);
            if (byte < 0) {
                b->overrun = 1;
                return 0;
            }
            b->bitbuf = (uint32_t)byte;
            b->bitcount = 8;
        }
        bit = (int)((b->bitbuf >> (b->bitcount - 1)) & 1u);
        b->bitcount--;
        v = (v << 1) | (uint32_t)bit;
    }
    return v;
}

/* Peek at the next RBSP byte without consuming it (used for the
 * more_rbsp_data check); -1 at the end of the span. */

/* Whether more RBSP data follows: any set bit beyond the next
 * rbsp_stop_one_bit. Implemented by scanning a copy of the reader:
 * the remaining bits are "more data" iff any bit after the first
 * set bit is nonzero or more than one set bit exists. */
static int hb_more_rbsp_data(H264Bits* b)
{
    H264Bits tmp = *b;
    int seen_stop = 0;
    for (;;) {
        int bit;
        if (tmp.bitcount == 0) {
            int byte = hb_byte(&tmp);
            if (byte < 0) return 0;
            tmp.bitbuf = (uint32_t)byte;
            tmp.bitcount = 8;
        }
        bit = (int)((tmp.bitbuf >> (tmp.bitcount - 1)) & 1u);
        tmp.bitcount--;
        if (!seen_stop) {
            if (bit) seen_stop = 1;
        } else if (bit) {
            return 1;
        }
    }
}

static uint32_t hb_ue(H264Bits* b)
{
    int zeros = 0;
    for (;;) {
        uint32_t bit = hb_u(b, 1);
        if (b->overrun) return 0;
        if (bit != 0u) break;
        if (++zeros > 31) {
            b->overrun = 1;
            return 0;
        }
    }
    if (zeros == 0) return 0;
    {
        uint32_t suffix = zeros >= 32 ? 0 : hb_u(b, zeros);
        if (b->overrun) return 0;
        return ((1u << zeros) - 1u) + suffix;
    }
}

static int32_t hb_se(H264Bits* b)
{
    uint32_t code = hb_ue(b);
    if (b->overrun) return 0;
    if ((code & 1u) != 0u) return (int32_t)((code + 1u) / 2u);
    return -(int32_t)(code / 2u);
}

/* ------------------------------------------------------------------ */
/* Scratch layout. All picture storage is MB-aligned at the config's
 * maximum geometry; reference slots and the current picture share
 * the frame-slot array (slot max_ref_frames is the current picture,
 * the others are reference slots). Per-macroblock and per-block
 * context arrays follow. */

#define H264_SLOT_USED 1u
#define H264_SLOT_LONGTERM 2u
#define H264_SLOT_NONEXISTING 4u

typedef struct H264SlotMeta {
    uint32_t frame_num;
    uint32_t picture_id;
    uint32_t flags; /* H264_SLOT_* */
    int32_t longterm_idx;
} H264SlotMeta;

typedef struct H264Layout {
    size_t frame_bytes;   /* one coded picture, max geometry */
    size_t frames_off;
    size_t slots_off;     /* H264SlotMeta[max_ref_frames + 1] */
    size_t mb_refpic_off; /* int32[max_mb] */
    size_t mv_off;        /* int16[max_blk * 2] */
    size_t mb_kind_off;   /* uint8[max_mb] */
    size_t mb_qp_off;     /* uint8[max_mb] */
    size_t nz_luma_off;   /* uint8[max_blk] */
    size_t i4_modes_off;  /* uint8[max_blk] */
    size_t nz_chroma_off; /* uint8[2 * max_cblk] */
    /* CABAC per-macroblock syntax records (clause 9.3.3.1.1
     * neighbour derivations); written for every macroblock of a
     * CABAC picture, unused by the CAVLC path. */
    size_t cab_cbp_off;     /* uint8[max_mb] */
    size_t cab_flags_off;   /* uint8[max_mb] */
    size_t cab_cmode_off;   /* uint8[max_mb] */
    size_t cab_qpdelta_off; /* int8[max_mb] */
    size_t cab_mvd_off;     /* int16[max_mb * 2] */
    /* Slice-34 per-4x4-block inter state for partition-coded P
     * macroblocks: the reference index of every block (-1 for
     * intra) and the coded motion vector differences the CABAC
     * mvd neighbour derivation reads at partition granularity. */
    size_t ref4_off; /* int8[max_blk] */
    size_t mvd4_off; /* int16[max_blk * 2] */
    size_t total;
    uint32_t max_mb;
    uint32_t max_blk;   /* 4x4 luma blocks at max geometry */
    uint32_t max_cblk;  /* 4x4 chroma blocks per component */
} H264Layout;

static size_t h264_align4(size_t v) { return (v + 3u) & ~(size_t)3u; }

static void h264_layout_compute(uint32_t max_width, uint32_t max_height,
                                uint32_t max_refs, H264Layout* l)
{
    uint32_t mbw = max_width / 16u, mbh = max_height / 16u;
    size_t off = 0;
    l->max_mb = mbw * mbh;
    l->max_blk = l->max_mb * 16u;
    l->max_cblk = l->max_mb * 4u;
    l->frame_bytes = (size_t)max_width * max_height * 3u / 2u;
    l->frames_off = off;
    off += l->frame_bytes * (size_t)(max_refs + 1u);
    l->slots_off = off;
    off += sizeof(H264SlotMeta) * (size_t)(max_refs + 1u);
    off = h264_align4(off);
    l->mb_refpic_off = off;
    off += sizeof(int32_t) * l->max_mb;
    l->mv_off = off;
    off += sizeof(int16_t) * 2u * l->max_blk;
    l->mb_kind_off = off;
    off += l->max_mb;
    l->mb_qp_off = off;
    off += l->max_mb;
    l->nz_luma_off = off;
    off += l->max_blk;
    l->i4_modes_off = off;
    off += l->max_blk;
    l->nz_chroma_off = off;
    off += 2u * l->max_cblk;
    l->cab_cbp_off = off;
    off += l->max_mb;
    l->cab_flags_off = off;
    off += l->max_mb;
    l->cab_cmode_off = off;
    off += l->max_mb;
    l->cab_qpdelta_off = off;
    off += l->max_mb;
    off = h264_align4(off);
    l->cab_mvd_off = off;
    off += sizeof(int16_t) * 2u * l->max_mb;
    l->ref4_off = off;
    off += l->max_blk;
    off = h264_align4(off);
    l->mvd4_off = off;
    off += sizeof(int16_t) * 2u * l->max_blk;
    l->total = off;
}

static uint8_t* h264_frame_ptr(const RinMediaH264DecoderV1* dec,
                               const H264Layout* l, uint32_t slot)
{
    return dec->scratch + l->frames_off + (size_t)slot * l->frame_bytes;
}

static H264SlotMeta* h264_slots(const RinMediaH264DecoderV1* dec,
                                const H264Layout* l)
{
    return (H264SlotMeta*)(dec->scratch + l->slots_off);
}

/* ------------------------------------------------------------------ */
/* Config / init. */

int rin_media_h264_decode_config_valid(
    const RinMediaH264DecodeConfigV1* config)
{
    size_t i;
    if (config == NULL || config->struct_size != sizeof(*config) ||
        config->abi_version != RIN_MEDIA_H264_DECODE_ABI_V1 ||
        config->reserved0 != 0u)
        return 0;
    if (config->max_width > RIN_MEDIA_H264_DECODE_MAX_WIDTH ||
        config->max_height > RIN_MEDIA_H264_DECODE_MAX_HEIGHT ||
        config->max_ref_frames > RIN_MEDIA_H264_DECODE_MAX_REF_FRAMES)
        return 0;
    if ((config->max_width % 16u) != 0u ||
        (config->max_height % 16u) != 0u)
        return 0;
    for (i = 0; i < sizeof(config->reserved1) / sizeof(uint32_t); ++i)
        if (config->reserved1[i] != 0u) return 0;
    return 1;
}

static void h264_config_defaults(RinMediaH264DecodeConfigV1* config)
{
    if (config->max_width == 0u)
        config->max_width = RIN_MEDIA_H264_DECODE_MAX_WIDTH;
    if (config->max_height == 0u)
        config->max_height = RIN_MEDIA_H264_DECODE_MAX_HEIGHT;
    if (config->max_ref_frames == 0u) config->max_ref_frames = 4u;
}

size_t rin_media_h264_decode_scratch_size(
    const RinMediaH264DecodeConfigV1* config)
{
    RinMediaH264DecodeConfigV1 cfg;
    H264Layout l;
    if (!rin_media_h264_decode_config_valid(config)) return 0;
    cfg = *config;
    h264_config_defaults(&cfg);
    h264_layout_compute(cfg.max_width, cfg.max_height,
                        cfg.max_ref_frames, &l);
    return l.total;
}

int rin_media_h264_decode_init(
    RinMediaH264DecoderV1* decoder,
    const RinMediaH264DecodeConfigV1* config, uint8_t* scratch,
    size_t scratch_bytes)
{
    RinMediaH264DecodeConfigV1 cfg;
    size_t need;
    if (decoder == NULL || scratch == NULL)
        return RIN_MEDIA_H264_DECODE_INVALID;
    need = rin_media_h264_decode_scratch_size(config);
    if (need == 0u) return RIN_MEDIA_H264_DECODE_INVALID;
    if (scratch_bytes < need) return RIN_MEDIA_H264_DECODE_LIMIT;
    cfg = *config;
    h264_config_defaults(&cfg);
    memset(decoder, 0, sizeof(*decoder));
    decoder->struct_size = sizeof(*decoder);
    decoder->abi_version = RIN_MEDIA_H264_DECODE_ABI_V1;
    decoder->ready = 1u;
    decoder->max_width = cfg.max_width;
    decoder->max_height = cfg.max_height;
    decoder->max_ref_frames = cfg.max_ref_frames;
    decoder->scratch = scratch;
    decoder->scratch_bytes = scratch_bytes;
    decoder->active_sps = -1;
    return RIN_MEDIA_H264_DECODE_OK;
}

/* ------------------------------------------------------------------ */
/* Parameter-set parsing. Each parser consumes one NAL payload
 * (starting after the NAL header byte) and stores the result in the
 * decoder's tables. Range violations of the standard's own value
 * bounds are CORRUPT; features outside the documented subset are
 * UNSUPPORTED. */

static int h264_high_profile(uint8_t profile_idc)
{
    switch (profile_idc) {
    case 100: case 110: case 122: case 244: case 44: case 83:
    case 86: case 118: case 128: case 138: case 139: case 134:
    case 135:
        return 1;
    default:
        return 0;
    }
}

static int h264_parse_sps(RinMediaH264DecoderV1* dec, const uint8_t* data,
                          size_t size)
{
    H264Bits b;
    RinMediaH264SpsV1 sps;
    uint32_t v;
    hb_init(&b, data, size);
    memset(&sps, 0, sizeof(sps));
    sps.profile_idc = (uint8_t)hb_u(&b, 8);
    hb_u(&b, 8); /* constraint flags + reserved */
    sps.level_idc = (uint8_t)hb_u(&b, 8);
    sps.sps_id = hb_ue(&b);
    if (b.overrun || sps.sps_id > 31u) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (h264_high_profile(sps.profile_idc)) {
        uint32_t chroma = hb_ue(&b);
        if (b.overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        if (chroma != 1u) return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
        if (hb_ue(&b) != 0u || hb_ue(&b) != 0u) /* bit depths != 8 */
            return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
        if (hb_u(&b, 1) != 0u) /* qpprime_y_zero_transform_bypass */
            return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
        if (hb_u(&b, 1) != 0u) /* seq_scaling_matrix_present */
            return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
        if (b.overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    v = hb_ue(&b); /* log2_max_frame_num_minus4 */
    if (b.overrun || v > 12u) return RIN_MEDIA_H264_DECODE_CORRUPT;
    sps.log2_max_frame_num = v + 4u;
    sps.pic_order_cnt_type = hb_ue(&b);
    if (b.overrun || sps.pic_order_cnt_type > 2u)
        return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (sps.pic_order_cnt_type == 0u) {
        v = hb_ue(&b); /* log2_max_pic_order_cnt_lsb_minus4 */
        if (b.overrun || v > 12u) return RIN_MEDIA_H264_DECODE_CORRUPT;
        sps.log2_max_pic_order_cnt_lsb = v + 4u;
    } else if (sps.pic_order_cnt_type == 1u) {
        uint32_t n, i;
        hb_u(&b, 1);        /* delta_pic_order_always_zero_flag */
        hb_se(&b);          /* offset_for_non_ref_pic */
        hb_se(&b);          /* offset_for_top_to_bottom_field */
        n = hb_ue(&b);      /* num_ref_frames_in_pic_order_cnt_cycle */
        if (b.overrun || n > 255u) return RIN_MEDIA_H264_DECODE_CORRUPT;
        for (i = 0; i < n; ++i) hb_se(&b); /* offset_for_ref_frame[i] */
        if (b.overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    sps.max_num_ref_frames = hb_ue(&b);
    sps.gaps_in_frame_num_allowed = hb_u(&b, 1);
    {
        uint32_t mw = hb_ue(&b), mh = hb_ue(&b);
        if (b.overrun || mw > 8192u || mh > 8192u)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
        sps.mb_width = mw + 1u;
        sps.mb_height = mh + 1u;
    }
    if (b.overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (hb_u(&b, 1) == 0u) /* frame_mbs_only_flag: field/MBAFF streams */
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
    hb_u(&b, 1); /* direct_8x8_inference_flag */
    if (hb_u(&b, 1) != 0u) { /* frame_cropping_flag */
        sps.crop_left = hb_ue(&b);
        sps.crop_right = hb_ue(&b);
        sps.crop_top = hb_ue(&b);
        sps.crop_bottom = hb_ue(&b);
        if (b.overrun || sps.crop_left > 8192u ||
            sps.crop_right > 8192u || sps.crop_top > 8192u ||
            sps.crop_bottom > 8192u)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    /* vui_parameters_present_flag and any VUI content are not
     * interpreted (presentation metadata only). */
    sps.coded_width = sps.mb_width * 16u;
    sps.coded_height = sps.mb_height * 16u;
    if (sps.coded_width > dec->max_width ||
        sps.coded_height > dec->max_height ||
        sps.max_num_ref_frames > dec->max_ref_frames)
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
    {
        uint32_t vw = sps.coded_width - (sps.crop_left + sps.crop_right) * 2u;
        uint32_t vh = sps.coded_height - (sps.crop_top + sps.crop_bottom) * 2u;
        if (sps.crop_left + sps.crop_right >= sps.mb_width * 8u ||
            sps.crop_top + sps.crop_bottom >= sps.mb_height * 8u ||
            vw == 0u || vh == 0u || (vw & 1u) != 0u || (vh & 1u) != 0u)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
        sps.visible_width = vw;
        sps.visible_height = vh;
    }
    sps.valid = 1u;
    dec->sps[sps.sps_id] = sps;
    return RIN_MEDIA_H264_DECODE_OK;
}

static int h264_parse_pps(RinMediaH264DecoderV1* dec, const uint8_t* data,
                          size_t size)
{
    H264Bits b;
    RinMediaH264PpsV1 pps;
    hb_init(&b, data, size);
    memset(&pps, 0, sizeof(pps));
    pps.pps_id = hb_ue(&b);
    pps.sps_id = hb_ue(&b);
    if (b.overrun || pps.pps_id > 255u || pps.sps_id > 31u)
        return RIN_MEDIA_H264_DECODE_CORRUPT;
    pps.cabac = (uint8_t)hb_u(&b, 1);
    pps.bottom_field_order_in_frame = (uint8_t)hb_u(&b, 1);
    if (hb_ue(&b) != 0u) /* num_slice_groups_minus1: FMO */
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
    pps.num_ref_idx_l0_default_minus1 = hb_ue(&b);
    pps.num_ref_idx_l1_default_minus1 = hb_ue(&b);
    pps.weighted_pred_flag = hb_u(&b, 1);
    pps.weighted_bipred_idc = hb_u(&b, 2);
    pps.pic_init_qp_minus26 = hb_se(&b);
    pps.pic_init_qs_minus26 = hb_se(&b);
    pps.chroma_qp_index_offset = hb_se(&b);
    pps.second_chroma_qp_index_offset = pps.chroma_qp_index_offset;
    pps.deblocking_control_present = (uint8_t)hb_u(&b, 1);
    pps.constrained_intra_pred = (uint8_t)hb_u(&b, 1);
    pps.redundant_pic_cnt_present = (uint8_t)hb_u(&b, 1);
    if (b.overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (pps.pic_init_qp_minus26 < -26 || pps.pic_init_qp_minus26 > 25 ||
        pps.chroma_qp_index_offset < -12 || pps.chroma_qp_index_offset > 12)
        return RIN_MEDIA_H264_DECODE_CORRUPT;
    /* PPS extension fields exist only for the high profiles (gated
     * on the referenced SPS's profile, per the standard's PPS
     * syntax); a scaling matrix there is outside the subset. */
    if (hb_more_rbsp_data(&b) && dec->sps[pps.sps_id].valid &&
        h264_high_profile(dec->sps[pps.sps_id].profile_idc)) {
        pps.transform_8x8_mode = (uint8_t)hb_u(&b, 1);
        if (hb_u(&b, 1) != 0u) /* pic_scaling_matrix_present */
            return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
        pps.second_chroma_qp_index_offset = hb_se(&b);
        if (b.overrun || pps.second_chroma_qp_index_offset < -12 ||
            pps.second_chroma_qp_index_offset > 12)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    pps.valid = 1u;
    dec->pps[pps.pps_id] = pps;
    return RIN_MEDIA_H264_DECODE_OK;
}

/* Install parameter sets from an AVCDecoderConfigurationRecord. */
int rin_media_h264_decode_configure_avcc(
    RinMediaH264DecoderV1* decoder, const uint8_t* avcc,
    size_t avcc_bytes, uint32_t* nal_length_size)
{
    uint32_t length_size, num_sps, num_pps, i;
    size_t pos;
    if (decoder == NULL || decoder->ready == 0u || avcc == NULL)
        return RIN_MEDIA_H264_DECODE_INVALID;
    if (avcc_bytes < 7u) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (avcc[0] != 1u) /* configurationVersion */
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
    length_size = (uint32_t)(avcc[4] & 3u) + 1u;
    if (length_size == 3u) return RIN_MEDIA_H264_DECODE_CORRUPT;
    num_sps = avcc[5] & 31u;
    pos = 6;
    for (i = 0; i < num_sps; ++i) {
        uint32_t n;
        int rc;
        if (pos + 2u > avcc_bytes) return RIN_MEDIA_H264_DECODE_CORRUPT;
        n = ((uint32_t)avcc[pos] << 8) | avcc[pos + 1];
        pos += 2;
        if (pos + n > avcc_bytes || n < 1u)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
        rc = h264_parse_sps(decoder, avcc + pos + 1, n - 1);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        pos += n;
    }
    if (pos + 1u > avcc_bytes) return RIN_MEDIA_H264_DECODE_CORRUPT;
    num_pps = avcc[pos++];
    for (i = 0; i < num_pps; ++i) {
        uint32_t n;
        int rc;
        if (pos + 2u > avcc_bytes) return RIN_MEDIA_H264_DECODE_CORRUPT;
        n = ((uint32_t)avcc[pos] << 8) | avcc[pos + 1];
        pos += 2;
        if (pos + n > avcc_bytes || n < 1u)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
        rc = h264_parse_pps(decoder, avcc + pos + 1, n - 1);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        pos += n;
    }
    if (nal_length_size != NULL) *nal_length_size = length_size;
    return RIN_MEDIA_H264_DECODE_OK;
}

/* ------------------------------------------------------------------ */
/* CAVLC decoding (ITU-T H.264 9.2). Codes are resolved by scanning
 * the packed normative tables bit by bit; the tables are small and
 * this slice values exactness over table-lookup speed. */

static int h264_vlc_match(H264Bits* b, const uint16_t* entries,
                          int entry_count, int* index)
{
    uint32_t code = 0;
    int len, i;
    for (len = 1; len <= 16; ++len) {
        code = (code << 1) | hb_u(b, 1);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        for (i = 0; i < entry_count; ++i) {
            uint16_t packed = entries[i];
            if (packed != 0u && (int)(packed & 31u) == len &&
                (uint32_t)(packed >> 5) == code) {
                *index = i;
                return RIN_MEDIA_H264_DECODE_OK;
            }
        }
    }
    return RIN_MEDIA_H264_DECODE_CORRUPT;
}

static int h264_cavlc_coeff_token(H264Bits* b, int table_class,
                                  int* total_out, int* trailing_out)
{
    uint32_t code = 0;
    int len, t, tr;
    for (len = 1; len <= 16; ++len) {
        code = (code << 1) | hb_u(b, 1);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        for (t = 0; t <= 16; ++t) {
            for (tr = 0; tr <= 3 && tr <= t; ++tr) {
                uint16_t packed = cavlc_coeff_token[table_class][t][tr];
                if (packed != 0u && (int)(packed & 31u) == len &&
                    (uint32_t)(packed >> 5) == code) {
                    *total_out = t;
                    *trailing_out = tr;
                    return RIN_MEDIA_H264_DECODE_OK;
                }
            }
        }
    }
    return RIN_MEDIA_H264_DECODE_CORRUPT;
}

static int h264_cavlc_total_zeros(H264Bits* b, int total, int max_coeffs,
                                  int is_cdc, int* zeros_out)
{
    /* totalZeros is bounded by the block's own coefficient count,
     * not by the table's: a 15-coefficient AC block admits at most
     * 15 - total zeros even though its VLC table is shared with the
     * 16-coefficient blocks. Accepting more would place a
     * coefficient past the end of the block. */
    int max_zeros = max_coeffs - total;
    int idx, rc;
    if (is_cdc) {
        rc = h264_vlc_match(b, cavlc_total_zeros_cdc[total], 4, &idx);
    } else {
        rc = h264_vlc_match(b, cavlc_total_zeros[total], 16, &idx);
    }
    if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    if (idx > max_zeros) return RIN_MEDIA_H264_DECODE_CORRUPT;
    *zeros_out = idx;
    return RIN_MEDIA_H264_DECODE_OK;
}

static int h264_cavlc_run_before(H264Bits* b, int zeros_left, int* run_out)
{
    int idx, rc;
    int zl = zeros_left > 7 ? 7 : zeros_left;
    rc = h264_vlc_match(b, cavlc_run_before[zl], 15, &idx);
    if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    if (idx > zeros_left) return RIN_MEDIA_H264_DECODE_CORRUPT;
    *run_out = idx;
    return RIN_MEDIA_H264_DECODE_OK;
}

/* Read a level_prefix (leading zeros up to the terminating 1). The
 * reference decoder rejects prefixes above 28; the same bound keeps
 * every derived value inside int32 range. */
static int h264_cavlc_level_prefix(H264Bits* b, int* prefix_out)
{
    int zeros = 0;
    for (;;) {
        uint32_t bit = hb_u(b, 1);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        if (bit != 0u) break;
        if (++zeros > 28) return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    *prefix_out = zeros;
    return RIN_MEDIA_H264_DECODE_OK;
}

static int32_t h264_cavlc_code_to_level(int32_t code)
{
    if ((code & 1) == 0) return code / 2 + 1;
    return -((code + 1) / 2);
}

/* Decode one residual block. levels_scan receives the coefficients
 * in scan order at absolute indices [scan_start, scan_start +
 * max_coeffs); entries outside the block's nonzero positions are 0.
 * *total_out receives TotalCoeffs. table_class is the nC class
 * (0..3) or 4 for the chroma DC block (is_cdc then selects the
 * chroma DC total-zeros table as well). */
static int h264_cavlc_block(H264Bits* b, int scan_start, int max_coeffs,
                            int table_class, int is_cdc,
                            int32_t* levels_scan, int* total_out)
{
    int total, trailing, i, rc;
    int32_t level_rev[16];
    int positions[16];
    int zeros_left = 0;
    for (i = 0; i < 16; ++i) levels_scan[i] = 0;
    rc = h264_cavlc_coeff_token(b, table_class, &total, &trailing);
    if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    *total_out = total;
    if (total == 0) return RIN_MEDIA_H264_DECODE_OK;
    if (total > max_coeffs) return RIN_MEDIA_H264_DECODE_CORRUPT;
    for (i = 0; i < trailing; ++i) {
        uint32_t sign = hb_u(b, 1);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        level_rev[i] = sign != 0u ? -1 : 1;
    }
    if (trailing < total) {
        int suffix = (total > 10 && trailing < 3) ? 1 : 0;
        int j;
        for (j = trailing; j < total; ++j) {
            int prefix;
            int32_t code, level;
            rc = h264_cavlc_level_prefix(b, &prefix);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
            if (j == trailing) {
                /* First non-trailing level: the suffix-0 escape
                 * ranges and the magnitude adjustment live here. */
                if (prefix < 14) {
                    code = (prefix << suffix) +
                           (suffix != 0 ? (int32_t)hb_u(b, suffix) : 0);
                } else if (prefix == 14) {
                    code = suffix != 0
                               ? (int32_t)((14 << 1) + (int)hb_u(b, 1))
                               : (int32_t)(14 + (int)hb_u(b, 4));
                } else {
                    code = 30;
                    if (prefix >= 16)
                        code += (int32_t)((1 << (prefix - 3)) - 4096);
                    code += (int32_t)hb_u(b, prefix - 3);
                }
                if (trailing < 3) code += 2;
            } else {
                if (prefix < 15) {
                    code = (prefix << suffix) + (int32_t)hb_u(b, suffix);
                } else {
                    code = 15 << suffix;
                    if (prefix >= 16)
                        code += (int32_t)((1 << (prefix - 3)) - 4096);
                    code += (int32_t)hb_u(b, prefix - 3);
                }
            }
            if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            level = h264_cavlc_code_to_level(code);
            level_rev[j] = level;
            if (suffix == 0) suffix = 1;
            if (suffix < 6) {
                int32_t alevel = level >= 0 ? level : -level;
                if (alevel > (3 << (suffix - 1))) suffix++;
            }
        }
    }
    if (total < max_coeffs) {
        rc = h264_cavlc_total_zeros(b, total, max_coeffs, is_cdc,
                                    &zeros_left);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    }
    positions[total - 1] = (total - 1) + zeros_left;
    {
        int zl = zeros_left;
        for (i = total - 1; i >= 1; --i) {
            if (zl > 0) {
                int run;
                rc = h264_cavlc_run_before(b, zl, &run);
                if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
                zl -= run;
                positions[i - 1] = positions[i] - 1 - run;
            } else {
                positions[i - 1] = positions[i] - 1;
            }
        }
    }
    for (i = 0; i < total; ++i)
        levels_scan[scan_start + positions[i]] = level_rev[total - 1 - i];
    return RIN_MEDIA_H264_DECODE_OK;
}

/* ------------------------------------------------------------------ */
/* Inverse quantisation and transforms (ITU-T H.264 8.5). The
 * arithmetic mirrors the encoder's dequantisation exactly: levels
 * are scaled by V[qp % 6][category] * 2^(qp / 6) with a 64-bit
 * intermediate. */

static int32_t h264_dequant(int32_t level, int qp, int cat)
{
    int32_t v = h264_v[qp % 6][cat];
    return (int32_t)((int64_t)level * v * (1 << (qp / 6)));
}

static void h264_inv_transform(int32_t b[16])
{
    int32_t t[16];
    int x, y;
    /* The standard's inverse transform (8.5.12) applies the 1-D
     * transform to the rows first and to the columns second. The
     * order matters for bit-exactness: the (z >> 1) terms inside
     * the butterfly round intermediate values, so swapping the
     * passes changes some outputs by one. */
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

/* The 4x4 Hadamard used for the Intra_16x16 DC block and (in 2x2
 * form) the chroma DC block is its own inverse up to the caller's
 * final scaling. */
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

/* Dequantise scan-order levels into a raster-order residual block
 * (inverse transform NOT applied). dc_override >= 0 replaces the
 * block's DC coefficient (Intra_16x16 / chroma blocks, whose DC
 * travels in the separate DC block); pass -1 for full blocks. */
static void h264_dq_block(const int32_t* levels_scan, int qp,
                          const int32_t* dc_override, int32_t* dq_raster)
{
    int i;
    for (i = 0; i < 16; ++i) {
        int pos = h264_zigzag[i];
        dq_raster[pos] = h264_dequant(levels_scan[i], qp,
                                      h264_cat(pos & 3, pos >> 2));
    }
    if (dc_override != NULL) dq_raster[0] = *dc_override;
}

/* Add an inverse-transformed residual block to a prediction block
 * and store the clipped reconstruction. */
static void h264_recon_add(const uint8_t* pred, int pred_stride,
                           int32_t* dq_raster, uint8_t* dst,
                           int dst_stride)
{
    int x, y;
    h264_inv_transform(dq_raster);
    for (y = 0; y < 4; ++y)
        for (x = 0; x < 4; ++x)
            dst[y * dst_stride + x] = (uint8_t)h264_clip_u8(
                pred[y * pred_stride + x] + dq_raster[y * 4 + x]);
}

/* ------------------------------------------------------------------ */
/* Picture decode context: the current picture's planes (in its
 * frame slot, strided at the config's maximum width) and the
 * per-macroblock / per-block context arrays. Macroblock kinds
 * mirror the encoder's: 0 = intra, 1 = inter, 2 = skip. */

typedef struct H264Pic {
    RinMediaH264DecoderV1* dec;
    const RinMediaH264SpsV1* sps;
    const RinMediaH264PpsV1* pps;
    uint8_t* cur_y;
    uint8_t* cur_u;
    uint8_t* cur_v;
    const uint8_t* ref_y;
    const uint8_t* ref_u;
    const uint8_t* ref_v;
    int32_t ref_pic_id; /* picture_id of L0[0], -1 when none */
    int stride;         /* max_width */
    int cstride;        /* max_width / 2 */
    int mb_width;
    int mb_height;
    uint8_t* mb_kind;
    uint8_t* mb_qp;
    int32_t* mb_refpic; /* picture_id per MB, -1 for intra */
    int16_t* mv;        /* per 4x4 luma block: x, y (quarter-pel) */
    uint8_t* nz_luma;   /* per 4x4 luma block: TotalCoeffs */
    uint8_t* nz_chroma; /* per component per 4x4 chroma block */
    uint8_t* i4_modes;  /* per 4x4 luma block: mode, 0xff = not I4 */
    /* CABAC syntax records per macroblock (see H264Layout). */
    uint8_t* cab_cbp;     /* CodedBlockPatternLuma | chroma << 4 */
    uint8_t* cab_flags;   /* H264_DCAB_FLAG_* */
    uint8_t* cab_cmode;   /* intra_chroma_pred_mode (intra MBs) */
    int8_t* cab_qpdelta;  /* coded mb_qp_delta, 0 when none */
    int16_t* cab_mvd;     /* per macroblock: mvd_l0 x, y */
    int8_t* ref4;         /* per 4x4 block: list-0 index, -1 intra */
    int16_t* mvd4;        /* per 4x4 block: coded mvd x, y */
    /* Slice-34 reference list 0 for this picture: plane pointers
     * and picture ids per index (num_ref_l0 entries); a NULL
     * plane marks an index with no stored picture, which a
     * ref_idx may not legally select. list 0 is entry 0 and
     * ref_y/u/v above alias it. */
    const uint8_t* list_y[16];
    const uint8_t* list_u[16];
    const uint8_t* list_v[16];
    int32_t list_ids[16];
    int num_ref_l0;
    int qp;               /* current macroblock's luma QP */
} H264Pic;

static int h264_blk_idx(int bx, int by)
{
    return (bx & 1) | ((by & 1) << 1) | ((bx >> 1) << 2) | ((by >> 1) << 3);
}
static int h264_blk_bx(int idx) { return ((idx >> 2 & 1) << 1) | (idx & 1); }
static int h264_blk_by(int idx) { return ((idx >> 3) << 1) | ((idx >> 1) & 1); }

/* nC derivation for a 4x4 block at grid position (gx, gy) of a grid
 * with width grid_w: the average of the left and top neighbours'
 * TotalCoeffs, with the encoder's (and the standard's) availability
 * rules. */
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

static int h264_chroma_qp_of(const H264Pic* p, int mb_qp, int comp)
{
    int32_t offset = comp == 1 ? p->pps->second_chroma_qp_index_offset
                               : p->pps->chroma_qp_index_offset;
    int q = mb_qp + (int)offset;
    q = h264_clip3(0, 51, q);
    return h264_chroma_qp[q];
}

/* Whether the neighbouring macroblock's samples may feed intra
 * prediction of the current macroblock: always, unless the PPS
 * sets constrained_intra_pred and the neighbour is inter. */
static int h264_neighbour_intra_ok(const H264Pic* p, int mbx, int mby)
{
    if (p->pps->constrained_intra_pred == 0u) return 1;
    return p->mb_kind[mby * p->mb_width + mbx] == 0u;
}

/* ------------------------------------------------------------------ */
/* Intra prediction (ITU-T H.264 8.3). The prediction functions read
 * the already-reconstructed samples of the current picture; the
 * arithmetic is the standard's (and the encoder's). */

enum { PRED16_VERTICAL = 0, PRED16_HORIZONTAL = 1, PRED16_DC = 2,
       PRED16_PLANE = 3 };
enum { PREDC_DC = 0, PREDC_HORIZONTAL = 1, PREDC_VERTICAL = 2,
       PREDC_PLANE = 3 };

static void h264_pred16(const uint8_t* recon, int stride, int x0, int y0,
                        int top_ok, int left_ok, int mode, uint8_t* pred)
{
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
    } else { /* DC (also the fallback for an unavailable direction) */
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
                              int y0, int top_ok, int left_ok, int mode,
                              uint8_t* pred)
{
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
         * the 16x16 luma plane: the two plane processes scale their
         * sums differently. */
        b = h264_asr(34 * hsum + 32, 6);
        c = h264_asr(34 * vsum + 32, 6);
        for (y = 0; y < 8; ++y)
            for (x = 0; x < 8; ++x)
                pred[y * 8 + x] = (uint8_t)h264_clip_u8(
                    h264_asr(a + b * (x - 3) + c * (y - 3) + 16, 5));
    } else { /* chroma DC: one mean per 4x4 quadrant, with the
              * standard's quadrant preferences (8.3.4.4) */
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

/* Most probable Intra_4x4 mode for the 4x4 block at grid position
 * (gx, gy): each neighbour contributes its own mode when it was
 * coded Intra_4x4 and DC (2) when it was coded Intra_16x16; a
 * neighbour outside the picture or in an inter macroblock forces
 * DC outright. This is the derivation the encoder uses (and the
 * reference decoder's mode cache implements). */
static int h264_i4_mpm(const H264Pic* p, int gx, int gy)
{
    const int gw = p->mb_width * 4;
    int ma = -1, mb = -1;
    /* Most-probable-mode derivation (8.3.1.1, as the reference
     * decoder's mode cache implements it): a neighbouring block
     * coded Intra_4x4 contributes its own mode; a neighbouring
     * block that exists but is not Intra_4x4 (Intra_16x16, inter,
     * skip) contributes DC (2) to the minimum. Only a neighbour
     * that does not exist (picture edge) -- or an inter neighbour
     * when constrained_intra_pred_flag is set, which the standard
     * treats as unavailable for this derivation -- forces the DC
     * mode outright. */
    if (gx > 0) {
        int m = p->i4_modes[gy * gw + gx - 1];
        if (m != 0xff) {
            ma = m;
        } else if ((gx & 3) == 0 &&
                   p->mb_kind[(gy / 4) * p->mb_width + (gx - 1) / 4] != 0u &&
                   p->pps->constrained_intra_pred != 0u) {
            ma = -1;
        } else {
            ma = 2;
        }
    }
    if (gy > 0) {
        int m = p->i4_modes[(gy - 1) * gw + gx];
        if (m != 0xff) {
            mb = m;
        } else if ((gy & 3) == 0 &&
                   p->mb_kind[((gy - 1) / 4) * p->mb_width + gx / 4] != 0u &&
                   p->pps->constrained_intra_pred != 0u) {
            mb = -1;
        } else {
            mb = 2;
        }
    }
    if (ma < 0 || mb < 0) return 2;
    return ma < mb ? ma : mb;
}

/* Intra_4x4 prediction for the block whose top-left sample is at
 * (X, Y) of the current picture. Neighbour availability follows the
 * standard: the top-right samples are used only when the block
 * carrying them precedes this block in decoding order. */
static void h264_pred4(const H264Pic* p, int X, int Y, int mode,
                       uint8_t* pred)
{
    const uint8_t* recon = p->cur_y;
    const int stride = p->stride;
    const int mbx = X / 16, mby = Y / 16;
    const int bx = (X >> 2) & 3, by = (Y >> 2) & 3;
    int top_avail = Y > 0, left_avail = X > 0;
    int T[9], L[4], PT[9], PL[5], XC = 128;
    int i, x, y;
    if (by == 0 && mby > 0)
        top_avail = h264_neighbour_intra_ok(p, mbx, mby - 1);
    if (bx == 0 && mbx > 0)
        left_avail = h264_neighbour_intra_ok(p, mbx - 1, mby);
    for (i = 0; i < 9; ++i) T[i] = 128;
    for (i = 0; i < 4; ++i) L[i] = 128;
    if (top_avail) {
        int tr_avail = 0;
        for (i = 0; i < 4; ++i) T[i] = recon[(Y - 1) * stride + X + i];
        if (X + 4 < (int)p->sps->coded_width) {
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
    if (top_avail && left_avail) {
        int corner_ok = 1;
        if (p->pps->constrained_intra_pred != 0u && bx == 0 && by == 0 &&
            mbx > 0 && mby > 0)
            corner_ok = h264_neighbour_intra_ok(p, mbx - 1, mby - 1);
        XC = corner_ok ? recon[(Y - 1) * stride + X - 1] : T[0];
    }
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

/* ------------------------------------------------------------------ */
/* Motion vector prediction (ITU-T H.264 8.4.1): the median
 * predictor over the left / top / top-right (or top-left)
 * neighbours with the single-match rule, and the P_Skip derivation.
 * Neighbour state mirrors the encoder's: an intra macroblock counts
 * as reference -1 with a zero vector. */

static void h264_mv_neighbour(const H264Pic* p, int mbx, int mby,
                              int* ref, int* mvx, int* mvy)
{
    int idx = mby * p->mb_width + mbx;
    if (p->mb_kind[idx] == 0u) {
        *ref = -1;
        *mvx = 0;
        *mvy = 0;
    } else {
        int g = (mby * 4) * (p->mb_width * 4) + mbx * 4;
        *ref = 0;
        *mvx = p->mv[g * 2];
        *mvy = p->mv[g * 2 + 1];
    }
}

static int h264_mid3(int a, int b, int c)
{
    if (a > b) { int t = a; a = b; b = t; }
    if (b > c) { int t = b; b = c; c = t; }
    if (a > b) { int t = a; a = b; b = t; }
    return b;
}

static void h264_mvp(const H264Pic* p, int mbx, int mby, int* out_x,
                     int* out_y)
{
    int ra = -1, rb = -1, rc = -1;
    int ax = 0, ay = 0, bx = 0, by = 0, cx = 0, cy = 0;
    int matches;
    if (mbx > 0) h264_mv_neighbour(p, mbx - 1, mby, &ra, &ax, &ay);
    if (mby > 0) h264_mv_neighbour(p, mbx, mby - 1, &rb, &bx, &by);
    if (mby > 0 && mbx + 1 < p->mb_width)
        h264_mv_neighbour(p, mbx + 1, mby - 1, &rc, &cx, &cy);
    else if (mby > 0 && mbx > 0)
        h264_mv_neighbour(p, mbx - 1, mby - 1, &rc, &cx, &cy);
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

static void h264_skip_mv(const H264Pic* p, int mbx, int mby, int* out_x,
                         int* out_y)
{
    int ref, vx, vy;
    *out_x = 0;
    *out_y = 0;
    if (mbx == 0 || mby == 0) return;
    h264_mv_neighbour(p, mbx - 1, mby, &ref, &vx, &vy);
    if (ref == 0 && vx == 0 && vy == 0) return;
    h264_mv_neighbour(p, mbx, mby - 1, &ref, &vx, &vy);
    if (ref == 0 && vx == 0 && vy == 0) return;
    h264_mvp(p, mbx, mby, out_x, out_y);
}

/* ------------------------------------------------------------------ */
/* Motion compensation (ITU-T H.264 8.4.2): quarter-pel luma with
 * the 6-tap half-pel filter (the diagonal half sample is formed
 * from unclipped horizontal tap sums, exactly as the reference
 * process prescribes) and bilinear eighth-pel chroma. Samples
 * outside the reference picture are replicated from the edge. */

static int h264_ref_sample(const uint8_t* ref, int stride, int w, int h,
                           int x, int y)
{
    if (x < 0) x = 0;
    if (y < 0) y = 0;
    if (x > w - 1) x = w - 1;
    if (y > h - 1) y = h - 1;
    return ref[y * stride + x];
}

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

/* Motion-compensated prediction of one macroblock from the L0[0]
 * reference at quarter-pel vector (mvx, mvy). */
static void h264_mc_mb(const H264Pic* p, int mbx, int mby, int mvx,
                       int mvy, uint8_t* pred, uint8_t* pred_u,
                       uint8_t* pred_v)
{
    const int x0 = mbx * 16, y0 = mby * 16;
    const int w = (int)p->sps->coded_width, h = (int)p->sps->coded_height;
    int dx, dy, comp;
    for (dy = 0; dy < 16; ++dy)
        for (dx = 0; dx < 16; ++dx)
            pred[dy * 16 + dx] = (uint8_t)h264_qpel_sample(
                p->ref_y, p->stride, w, h, (x0 + dx) * 4 + mvx,
                (y0 + dy) * 4 + mvy);
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* ref = comp == 0 ? p->ref_u : p->ref_v;
        uint8_t* dst = comp == 0 ? pred_u : pred_v;
        const int cw = w / 2, ch = h / 2;
        for (dy = 0; dy < 8; ++dy) {
            for (dx = 0; dx < 8; ++dx) {
                int ex = (x0 / 2 + dx) * 8 + mvx;
                int ey = (y0 / 2 + dy) * 8 + mvy;
                int ix = ex >> 3, iy = ey >> 3;
                int fx = ex & 7, fy = ey & 7;
                int s00 = h264_ref_sample(ref, p->cstride, cw, ch, ix, iy);
                int s01 = h264_ref_sample(ref, p->cstride, cw, ch, ix + 1, iy);
                int s10 = h264_ref_sample(ref, p->cstride, cw, ch, ix, iy + 1);
                int s11 = h264_ref_sample(ref, p->cstride, cw, ch, ix + 1, iy + 1);
                dst[dy * 8 + dx] = (uint8_t)h264_asr(
                    (8 - fx) * (8 - fy) * s00 + fx * (8 - fy) * s01 +
                        (8 - fx) * fy * s10 + fx * fy * s11 + 32,
                    6);
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Slice 34: partition-granularity motion state. The per-4x4-block
 * reference grid (ref4, -1 for intra blocks) joins the per-block
 * vector grid, and the prediction derivations run on the blocks
 * exactly as clause 8.4.1 prescribes for each partition shape.
 * For the original subset (16x16 partitions, one reference) the
 * derivations reduce to the macroblock versions above; every
 * macroblock path maintains ref4 so the two always agree. */

static int h264_part_neighbour(const H264Pic* p, int gx, int gy,
                               int* ref, int* mvx, int* mvy)
{
    size_t gi;
    if (gx < 0 || gy < 0 || gx >= p->mb_width * 4 ||
        gy >= p->mb_height * 4)
        return 0;
    gi = (size_t)gy * (size_t)(p->mb_width * 4) + (size_t)gx;
    *ref = p->ref4[gi];
    if (*ref < 0) {
        *mvx = 0;
        *mvy = 0;
    } else {
        *mvx = p->mv[gi * 2u];
        *mvy = p->mv[gi * 2u + 1u];
    }
    return 1;
}

/* Motion vector prediction for one partition (clause 8.4.1.3,
 * including the 16x8 / 8x16 directional cases of 8.4.1.3.2);
 * mirrors the encoder's derivation. */
static void h264_part_mvp(const H264Pic* p, int px, int py, int pw,
                          int ph, int ref, int* out_x, int* out_y)
{
    int ra = -1, rb = -1, rc = -1;
    int ax = 0, ay = 0, bx = 0, by = 0, cx = 0, cy = 0;
    int matches;
    {
        int aok = h264_part_neighbour(p, px - 1, py, &ra, &ax, &ay);
        int bok = h264_part_neighbour(p, px, py - 1, &rb, &bx, &by);
        if (!aok) ra = -1;
        if (!bok) rb = -1;
        /* When B is not available (the partition is in the top
         * macroblock row), B takes A's motion vector and
         * reference index (clause 8.4.1.3.1's derivation of the
         * motion vector predictor; verified against x264
         * multi-reference streams, where a top-row partition
         * referencing a frame its left neighbour does not use
         * still predicts from that neighbour). */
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
         * row), or in the same macroblock at a 4x4 scan position
         * not yet decoded (it can point into a later sub-block
         * of this macroblock); D (above left) substitutes
         * (clause 8.4.1.2's neighbour derivation). */
        int ok = h264_part_neighbour(p, px + pw, py - 1, &rc, &cx, &cy);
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
            if (!h264_part_neighbour(p, px - 1, py - 1, &rc, &cx,
                                     &cy)) {
                rc = -1;
                cx = 0;
                cy = 0;
            }
        }
    }
    if (pw == 4 && ph == 2) {
        if ((py & 3) == 0) {
            if (rb == ref) { *out_x = bx; *out_y = by; return; }
        } else {
            if (ra == ref) { *out_x = ax; *out_y = ay; return; }
        }
    } else if (pw == 2 && ph == 4) {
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

/* The P_Skip vector derivation on the block grids (clause
 * 8.4.1.1); mirrors the encoder's. */
static void h264_part_skip_mv(const H264Pic* p, int mbx, int mby,
                              int* out_x, int* out_y)
{
    int ra, rb, ax, ay, bx, by;
    *out_x = 0;
    *out_y = 0;
    if (!h264_part_neighbour(p, mbx * 4 - 1, mby * 4, &ra, &ax, &ay))
        return;
    if (ra == 0 && ax == 0 && ay == 0) return;
    if (!h264_part_neighbour(p, mbx * 4, mby * 4 - 1, &rb, &bx, &by))
        return;
    if (rb == 0 && bx == 0 && by == 0) return;
    h264_part_mvp(p, mbx * 4, mby * 4, 4, 4, 0, out_x, out_y);
}

/* Motion compensation of one rectangular partition from explicit
 * reference planes into the macroblock prediction buffers; the
 * chroma rectangle follows the partition, per clause 8.4.2.2. */
static void h264_mc_rect(const H264Pic* p, const uint8_t* ry,
                         const uint8_t* ru, const uint8_t* rv, int X,
                         int Y, int Wd, int Ht, int mvx, int mvy,
                         uint8_t* pred, uint8_t* pred_u, uint8_t* pred_v)
{
    const int w = (int)p->sps->coded_width, h = (int)p->sps->coded_height;
    const int cw = w / 2, ch = h / 2;
    int dx, dy, comp;
    for (dy = 0; dy < Ht; ++dy)
        for (dx = 0; dx < Wd; ++dx)
            pred[(Y % 16 + dy) * 16 + (X % 16) + dx] =
                (uint8_t)h264_qpel_sample(ry, p->stride, w, h,
                                          (X + dx) * 4 + mvx,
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
                int s00 = h264_ref_sample(ref, p->cstride, cw, ch, ix, iy);
                int s01 = h264_ref_sample(ref, p->cstride, cw, ch, ix + 1,
                                          iy);
                int s10 = h264_ref_sample(ref, p->cstride, cw, ch, ix,
                                          iy + 1);
                int s11 = h264_ref_sample(ref, p->cstride, cw, ch, ix + 1,
                                          iy + 1);
                dst[((Y / 2) % 8 + dy) * 8 + (X / 2) % 8 + dx] =
                    (uint8_t)h264_asr(
                        (8 - fx) * (8 - fy) * s00 + fx * (8 - fy) * s01 +
                            (8 - fx) * fy * s10 + fx * fy * s11 + 32,
                        6);
            }
        }
    }
}

/* Record one partition's motion state (vector grid, reference
 * grid, and the coded differences the CABAC derivation reads). */
static void h264_store_part(H264Pic* p, int px, int py, int pw, int ph,
                            int ref, int mvx, int mvy, int mvdx, int mvdy)
{
    const int gw = p->mb_width * 4;
    int dx, dy;
    for (dy = 0; dy < ph; ++dy)
        for (dx = 0; dx < pw; ++dx) {
            size_t gi = (size_t)(py + dy) * (size_t)gw + (size_t)(px + dx);
            p->mv[gi * 2u] = (int16_t)mvx;
            p->mv[gi * 2u + 1u] = (int16_t)mvy;
            p->ref4[gi] = (int8_t)ref;
            p->mvd4[gi * 2u] = (int16_t)mvdx;
            p->mvd4[gi * 2u + 1u] = (int16_t)mvdy;
        }
}

/* Mark a macroblock's blocks intra in the reference grid. */
static void h264_mark_intra_blocks(H264Pic* p, int mbx, int mby)
{
    h264_store_part(p, mbx * 4, mby * 4, 4, 4, -1, 0, 0, 0, 0);
}

/* Record only a partition's reference index in the grid (the
 * CABAC ref_idx derivation of a later partition of the same
 * macroblock reads earlier partitions' indices before their
 * motion vectors are decoded). */
static void h264_store_ref_only(H264Pic* p, int px, int py, int pw,
                                int ph, int ref)
{
    const int gw = p->mb_width * 4;
    int dx, dy;
    for (dy = 0; dy < ph; ++dy)
        for (dx = 0; dx < pw; ++dx)
            p->ref4[(size_t)(py + dy) * (size_t)gw + (size_t)(px + dx)] =
                (int8_t)ref;
}

/* te(v) for a reference index with cMax = maxv: mirrors the
 * encoder's writer (single inverted bit at maxv 1; ue below the
 * maximum; the truncated prefix at the maximum when maxv + 1 is
 * a power of two). A decoded value above maxv is corruption. */
static int hb_te_ref(H264Bits* b, uint32_t maxv, uint32_t* out)
{
    uint32_t z = 0, bit;
    if (maxv == 1u) {
        bit = hb_u(b, 1);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        *out = bit != 0u ? 0u : 1u;
        return RIN_MEDIA_H264_DECODE_OK;
    }
    for (;;) {
        bit = hb_u(b, 1);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        if (bit != 0u) break;
        if (++z > 31u) return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    {
        /* te(v) for a range above 1 is ue(v) with a range
         * check (verified against x264 streams at four active
         * references: the value maxv is coded with the full
         * Exp-Golomb word, not a truncated prefix). */
        uint32_t vmin = (1u << z) - 1u;
        uint32_t suffix = 0;
        if (z != 0u) {
            suffix = hb_u(b, (int)z);
            if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        }
        *out = vmin + suffix;
        if (*out > maxv) return RIN_MEDIA_H264_DECODE_CORRUPT;
        return RIN_MEDIA_H264_DECODE_OK;
    }
}

/* ------------------------------------------------------------------ */
/* Residual and macroblock decoding. */

typedef struct H264Slice {
    int is_p;
} H264Slice;

/* Decode the four chroma blocks of one macroblock. cbp_chroma:
 * 0 = nothing coded, 1 = DC only, 2 = DC and AC. pred_u / pred_v
 * are the 8x8 prediction blocks (stride 8). */
static int h264_residual_chroma(H264Pic* p, H264Bits* b, int mbx, int mby,
                                int cbp_chroma, const uint8_t* pred_u,
                                const uint8_t* pred_v)
{
    const int gw = p->mb_width * 2;
    int32_t dc_final[2][4];
    int comp, blk;
    if (cbp_chroma == 0) {
        int x, y;
        for (y = 0; y < 8; ++y) {
            memcpy(&p->cur_u[(mby * 8 + y) * p->cstride + mbx * 8],
                   &pred_u[y * 8], 8);
            memcpy(&p->cur_v[(mby * 8 + y) * p->cstride + mbx * 8],
                   &pred_v[y * 8], 8);
        }
        (void)x;
        for (comp = 0; comp < 2; ++comp)
            for (blk = 0; blk < 4; ++blk)
                p->nz_chroma[comp * p->mb_width * 2 * p->mb_height * 2 +
                             (mby * 2 + (blk >> 1)) * gw + mbx * 2 +
                             (blk & 1)] = 0;
        return RIN_MEDIA_H264_DECODE_OK;
    }
    for (comp = 0; comp < 2; ++comp) {
        int32_t scan[16];
        int32_t dcdq[4];
        int total = 0, i, rc;
        int cqp = h264_chroma_qp_of(p, p->qp, comp);
        for (i = 0; i < 16; ++i) scan[i] = 0;
        rc = h264_cavlc_block(b, 0, 4, 4, 1, scan, &total);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        (void)total;
        for (i = 0; i < 4; ++i) dcdq[i] = h264_dequant(scan[i], cqp, 0);
        {
            int32_t a = dcdq[0], bb = dcdq[1], c = dcdq[2], d = dcdq[3];
            dc_final[comp][0] = h264_asr(a + bb + c + d + 1, 1);
            dc_final[comp][1] = h264_asr(a - bb + c - d + 1, 1);
            dc_final[comp][2] = h264_asr(a + bb - c - d + 1, 1);
            dc_final[comp][3] = h264_asr(a - bb - c + d + 1, 1);
        }
    }
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* pred = comp == 0 ? pred_u : pred_v;
        uint8_t* plane = comp == 0 ? p->cur_u : p->cur_v;
        int cqp = h264_chroma_qp_of(p, p->qp, comp);
        for (blk = 0; blk < 4; ++blk) {
            int bx = blk & 1, by = blk >> 1;
            int gx = mbx * 2 + bx, gy = mby * 2 + by;
            int32_t scan[16];
            int32_t dq[16];
            int total = 0, i, rc = RIN_MEDIA_H264_DECODE_OK;
            for (i = 0; i < 16; ++i) scan[i] = 0;
            if (cbp_chroma == 2) {
                int nc = h264_nc(p->nz_chroma +
                                     comp * p->mb_width * 2 *
                                         p->mb_height * 2,
                                 gw, gx, gy);
                rc = h264_cavlc_block(b, 1, 15, h264_nc_class(nc), 0,
                                      scan, &total);
                if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
            }
            for (i = 0; i < 16; ++i) dq[i] = 0;
            for (i = 1; i < 16; ++i) {
                int pos = h264_zigzag[i];
                dq[pos] = h264_dequant(scan[i], cqp,
                                       h264_cat(pos & 3, pos >> 2));
            }
            dq[0] = dc_final[comp][blk];
            h264_recon_add(&pred[by * 4 * 8 + bx * 4], 8, dq,
                           &plane[(mby * 8 + by * 4) * p->cstride +
                                  mbx * 8 + bx * 4],
                           p->cstride);
            p->nz_chroma[comp * p->mb_width * 2 * p->mb_height * 2 +
                         gy * gw + gx] = (uint8_t)total;
        }
    }
    return RIN_MEDIA_H264_DECODE_OK;
}

/* Decode the 16 luma 4x4 blocks of a macroblock whose prediction is
 * the 16x16 block pred (stride 16): used by inter macroblocks (and
 * never for intra ones, whose prediction is per-type). */
static int h264_residual_luma_inter(H264Pic* p, H264Bits* b, int mbx,
                                    int mby, int cbp_luma,
                                    const uint8_t* pred)
{
    const int gw = p->mb_width * 4;
    int blk;
    for (blk = 0; blk < 16; ++blk) {
        int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
        int gx = mbx * 4 + bx, gy = mby * 4 + by;
        int total = 0;
        if ((cbp_luma >> ((by >> 1) * 2 + (bx >> 1))) & 1) {
            int32_t scan[16];
            int32_t dq[16];
            int nc = h264_nc(p->nz_luma, gw, gx, gy);
            int i, rc;
            for (i = 0; i < 16; ++i) scan[i] = 0;
            rc = h264_cavlc_block(b, 0, 16, h264_nc_class(nc), 0, scan,
                                  &total);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
            h264_dq_block(scan, p->qp, NULL, dq);
            h264_recon_add(&pred[by * 4 * 16 + bx * 4], 16, dq,
                           &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                     mbx * 16 + bx * 4],
                           p->stride);
        } else {
            int y;
            for (y = 0; y < 4; ++y)
                memcpy(&p->cur_y[(mby * 16 + by * 4 + y) * p->stride +
                                 mbx * 16 + bx * 4],
                       &pred[(by * 4 + y) * 16 + bx * 4], 4);
        }
        p->nz_luma[gy * gw + gx] = (uint8_t)total;
    }
    return RIN_MEDIA_H264_DECODE_OK;
}

/* Apply an mb_qp_delta and refresh the macroblock's stored QP. */
static int h264_apply_qp_delta(H264Pic* p, H264Bits* b, int mb_idx)
{
    int32_t delta = hb_se(b);
    int q;
    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (delta < -26 || delta > 25) return RIN_MEDIA_H264_DECODE_CORRUPT;
    q = (p->qp + (int)delta + 52) % 52;
    p->qp = q;
    p->mb_qp[mb_idx] = (uint8_t)q;
    return RIN_MEDIA_H264_DECODE_OK;
}

static void h264_store_mv(H264Pic* p, int mbx, int mby, int mvx, int mvy)
{
    const int gw = p->mb_width * 4;
    int bx, by;
    for (by = 0; by < 4; ++by)
        for (bx = 0; bx < 4; ++bx) {
            int g = ((mby * 4 + by) * gw + (mbx * 4 + bx)) * 2;
            p->mv[g] = (int16_t)mvx;
            p->mv[g + 1] = (int16_t)mvy;
        }
}

static void h264_zero_mb_state(H264Pic* p, int mbx, int mby)
{
    const int gw = p->mb_width * 4;
    int bx, by;
    for (by = 0; by < 4; ++by)
        for (bx = 0; bx < 4; ++bx) {
            p->nz_luma[(mby * 4 + by) * gw + mbx * 4 + bx] = 0;
            p->i4_modes[(mby * 4 + by) * gw + mbx * 4 + bx] = 0xff;
        }
    for (by = 0; by < 2; ++by)
        for (bx = 0; bx < 2; ++bx) {
            int comp;
            for (comp = 0; comp < 2; ++comp)
                p->nz_chroma[comp * p->mb_width * 2 * p->mb_height * 2 +
                             (mby * 2 + by) * (p->mb_width * 2) + mbx * 2 +
                                 bx] = 0;
        }
}

/* Decode an intra macroblock body after mb_type: kind selects
 * I_NxN (0) or I_16x16 (1, with the type-derived prediction mode
 * and coded-block patterns). Shared by I slices and intra
 * macroblocks in P slices. */
static int h264_decode_mb_intra(H264Pic* p, H264Bits* b, int mbx, int mby,
                                int is_i16, int i16_pred_mode,
                                int cbp_luma_i16, int cbp_chroma_i16)
{
    const int mb_idx = mby * p->mb_width + mbx;
    const int gw = p->mb_width * 4;
    uint8_t pred[256];
    uint8_t pred_u[64], pred_v[64];
    int cbp_luma, cbp_chroma, chroma_mode, rc;
    int top_ok = mby > 0 && h264_neighbour_intra_ok(p, mbx, mby - 1);
    int left_ok = mbx > 0 && h264_neighbour_intra_ok(p, mbx - 1, mby);
    p->mb_kind[mb_idx] = 0;
    p->mb_refpic[mb_idx] = -1;
    h264_mark_intra_blocks(p, mbx, mby);
    h264_store_mv(p, mbx, mby, 0, 0);
    if (!is_i16) {
        int blk;
        for (blk = 0; blk < 16; ++blk) {
            int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
            int gx = mbx * 4 + bx, gy = mby * 4 + by;
            int flag = (int)hb_u(b, 1);
            int mode;
            if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            {
                int mpm = h264_i4_mpm(p, gx, gy);
                if (flag) {
                    mode = mpm;
                } else {
                    int rem = (int)hb_u(b, 3);
                    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
                    mode = rem < mpm ? rem : rem + 1;
                }
            }
            p->i4_modes[gy * gw + gx] = (uint8_t)mode;
        }
    }
    /* Syntax order (ITU-T H.264 7.3.5): the macroblock prediction
     * data (the Intra_4x4 mode fields, then
     * intra_chroma_pred_mode) precedes coded_block_pattern. */
    chroma_mode = (int)hb_ue(b);
    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (chroma_mode > 3) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (!is_i16) {
        uint32_t code_num = hb_ue(b);
        uint8_t cbp;
        if (b->overrun || code_num > 47u)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
        /* The coded_block_pattern mapping table is chosen by the
         * macroblock's own prediction type, not by the slice type:
         * intra macroblocks use the intra table even in P slices. */
        cbp = h264_golomb_to_intra_cbp[code_num];
        cbp_luma = cbp & 15;
        cbp_chroma = cbp >> 4;
    } else {
        cbp_luma = cbp_luma_i16;
        cbp_chroma = cbp_chroma_i16;
    }
    if (is_i16 || cbp_luma != 0 || cbp_chroma != 0) {
        rc = h264_apply_qp_delta(p, b, mb_idx);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    } else {
        p->mb_qp[mb_idx] = (uint8_t)p->qp;
    }
    h264_pred8_chroma(p->cur_u, p->cstride, mbx * 8, mby * 8, top_ok,
                      left_ok, chroma_mode, pred_u);
    h264_pred8_chroma(p->cur_v, p->cstride, mbx * 8, mby * 8, top_ok,
                      left_ok, chroma_mode, pred_v);
    if (!is_i16) {
        int blk;
        for (blk = 0; blk < 16; ++blk) {
            int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
            int gx = mbx * 4 + bx, gy = mby * 4 + by;
            uint8_t pred4[16];
            int total = 0;
            h264_pred4(p, mbx * 16 + bx * 4, mby * 16 + by * 4,
                       p->i4_modes[gy * gw + gx], pred4);
            if ((cbp_luma >> ((by >> 1) * 2 + (bx >> 1))) & 1) {
                int32_t scan[16];
                int32_t dq[16];
                int nc = h264_nc(p->nz_luma, gw, gx, gy);
                int i;
                for (i = 0; i < 16; ++i) scan[i] = 0;
                rc = h264_cavlc_block(b, 0, 16, h264_nc_class(nc), 0,
                                      scan, &total);
                if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
                h264_dq_block(scan, p->qp, NULL, dq);
                h264_recon_add(pred4, 4, dq,
                               &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                         mbx * 16 + bx * 4],
                               p->stride);
            } else {
                int y;
                for (y = 0; y < 4; ++y)
                    memcpy(&p->cur_y[(mby * 16 + by * 4 + y) * p->stride +
                                     mbx * 16 + bx * 4],
                           &pred4[y * 4], 4);
            }
            p->nz_luma[gy * gw + gx] = (uint8_t)total;
        }
    } else {
        int32_t dc_final[16];
        int blk, i;
        h264_pred16(p->cur_y, p->stride, mbx * 16, mby * 16, top_ok,
                    left_ok, i16_pred_mode, pred);
        /* The Intra_16x16 DC block is coded unconditionally (the
         * coded block pattern gates only the AC blocks). */
        {
            int32_t scan[16];
            int32_t dcdq[16];
            int total = 0;
            /* The DC block's nC comes from the luma neighbour rule
             * at this macroblock's top-left block position. */
            int gx = mbx * 4, gy = mby * 4;
            int nc = h264_nc(p->nz_luma, gw, gx, gy);
            for (i = 0; i < 16; ++i) scan[i] = 0;
            rc = h264_cavlc_block(b, 0, 16, h264_nc_class(nc), 0, scan,
                                  &total);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
            (void)total;
            /* The DC coefficient array is in (bx,by) raster order:
             * the scan maps raster position r to scan slot
             * inv_zigzag[r], mirroring the scan the standard
             * defines over the 4x4 grid of block DC values. */
            for (blk = 0; blk < 16; ++blk) {
                int s = h264_inv_zigzag[blk];
                dcdq[blk] = h264_dequant(scan[s], p->qp, 0);
            }
            h264_hadamard4(dcdq);
            for (blk = 0; blk < 16; ++blk)
                dc_final[blk] = h264_asr(dcdq[blk] + 2, 2);
        }
        for (blk = 0; blk < 16; ++blk) {
            int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
            int gx = mbx * 4 + bx, gy = mby * 4 + by;
            int total = 0;
            if ((cbp_luma >> ((by >> 1) * 2 + (bx >> 1))) & 1) {
                int32_t scan[16];
                int32_t dq[16];
                int nc = h264_nc(p->nz_luma, gw, gx, gy);
                for (i = 0; i < 16; ++i) scan[i] = 0;
                rc = h264_cavlc_block(b, 1, 15, h264_nc_class(nc), 0,
                                      scan, &total);
                if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
                for (i = 0; i < 16; ++i) dq[i] = 0;
                for (i = 1; i < 16; ++i) {
                    int pos = h264_zigzag[i];
                    dq[pos] = h264_dequant(scan[i], p->qp,
                                           h264_cat(pos & 3, pos >> 2));
                }
                dq[0] = dc_final[by * 4 + bx];
                h264_recon_add(&pred[by * 4 * 16 + bx * 4], 16, dq,
                               &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                         mbx * 16 + bx * 4],
                               p->stride);
            } else {
                /* No AC coefficients for this quadrant, but the DC
                 * contribution from the DC block still applies. */
                int32_t dq[16];
                for (i = 0; i < 16; ++i) dq[i] = 0;
                dq[0] = dc_final[by * 4 + bx];
                h264_recon_add(&pred[by * 4 * 16 + bx * 4], 16, dq,
                               &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                         mbx * 16 + bx * 4],
                               p->stride);
            }
            p->nz_luma[gy * gw + gx] = (uint8_t)total;
        }
    }
    return h264_residual_chroma(p, b, mbx, mby, cbp_chroma, pred_u,
                                pred_v);
}

/* Leaf geometry of a P macroblock type, shared by the CAVLC and
 * CABAC walks: fills the leaf arrays (positions and sizes in
 * 4x4-block units, macroblock relative) and the per-sub-block
 * reference slots (sub_ref[s] for mode 3; partition references
 * for modes 0..2 are read per leaf). sub_type is mode 3's
 * sub_mb_type array. Returns the leaf count. */
static int h264_part_leaves_dec(int mode, const int sub_type[4],
                                int* lbx, int* lby, int* lbw, int* lbh,
                                int* lsub)
{
    int n = 0, s, k;
    switch (mode) {
    case 0:
        lbx[0] = 0; lby[0] = 0; lbw[0] = 4; lbh[0] = 4; lsub[0] = 0;
        return 1;
    case 1:
        for (k = 0; k < 2; ++k) {
            lbx[k] = 0; lby[k] = 2 * k; lbw[k] = 4; lbh[k] = 2;
            lsub[k] = k;
        }
        return 2;
    case 2:
        for (k = 0; k < 2; ++k) {
            lbx[k] = 2 * k; lby[k] = 0; lbw[k] = 2; lbh[k] = 4;
            lsub[k] = k;
        }
        return 2;
    default:
        for (s = 0; s < 4; ++s) {
            int sx = 2 * (s & 1), sy = 2 * (s >> 1);
            switch (sub_type[s]) {
            case 0:
                lbx[n] = sx; lby[n] = sy; lbw[n] = 2; lbh[n] = 2;
                lsub[n] = s; ++n;
                break;
            case 1:
                for (k = 0; k < 2; ++k) {
                    lbx[n] = sx; lby[n] = sy + k; lbw[n] = 2; lbh[n] = 1;
                    lsub[n] = s; ++n;
                }
                break;
            case 2:
                for (k = 0; k < 2; ++k) {
                    lbx[n] = sx + k; lby[n] = sy; lbw[n] = 1; lbh[n] = 2;
                    lsub[n] = s; ++n;
                }
                break;
            default:
                for (k = 0; k < 4; ++k) {
                    lbx[n] = sx + (k & 1); lby[n] = sy + (k >> 1);
                    lbw[n] = 1; lbh[n] = 1;
                    lsub[n] = s; ++n;
                }
                break;
            }
        }
        return n;
    }
}

/* Decode one macroblock of a P slice (skip handled by the caller).
 * Inter types 0..4 are the full partition tree of the subset:
 * P_L0_16x16, P_L0_16x8, P_L0_8x16, P_8x8 and P_8x8ref0, with
 * per-partition (per-sub-block for 8x8) reference indices and
 * motion vector differences, predicted per partition by clause
 * 8.4.1.3 and compensated per partition from the indexed list
 * entry. A reference index outside the active list, or naming a
 * list entry with no stored picture, is corruption. */
static int h264_decode_mb_p(H264Pic* p, H264Bits* b, int mbx, int mby,
                            int num_ref_l0)
{
    const int mb_idx = mby * p->mb_width + mbx;
    uint32_t mb_type = hb_ue(b);
    int rc;
    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (mb_type <= 4u) {
        uint8_t pred[256], pred_u[64], pred_v[64];
        int mode = (int)mb_type; /* 0..3 shapes; 4 = 8x8ref0 */
        int sub_type[4] = {0, 0, 0, 0};
        int lbx[16], lby[16], lbw[16], lbh[16], lsub[16];
        int lref[16], nleaf, k, s;
        int cbp_luma, cbp_chroma;
        if (mode == 4) mode = 3;
        if (mode == 3) {
            for (s = 0; s < 4; ++s) {
                uint32_t st = hb_ue(b);
                if (b->overrun || st > 3u)
                    return RIN_MEDIA_H264_DECODE_CORRUPT;
                sub_type[s] = (int)st;
            }
        }
        nleaf = h264_part_leaves_dec(mode, sub_type, lbx, lby, lbw, lbh,
                                     lsub);
        /* Reference indices: per partition for modes 0..2, per
         * 8x8 sub-block for mode 3; P_8x8ref0 and the
         * single-reference case carry none. */
        for (k = 0; k < nleaf; ++k) lref[k] = 0;
        if (num_ref_l0 > 1 && mb_type != 4u) {
            if (mode == 3) {
                int sref[4] = {0, 0, 0, 0};
                for (s = 0; s < 4; ++s) {
                    uint32_t v;
                    rc = hb_te_ref(b, (uint32_t)num_ref_l0 - 1u, &v);
                    if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
                    sref[s] = (int)v;
                }
                for (k = 0; k < nleaf; ++k) lref[k] = sref[lsub[k]];
            } else {
                for (k = 0; k < nleaf; ++k) {
                    uint32_t v;
                    rc = hb_te_ref(b, (uint32_t)num_ref_l0 - 1u, &v);
                    if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
                    lref[k] = (int)v;
                }
            }
        }
        for (k = 0; k < nleaf; ++k) {
            int px = mbx * 4 + lbx[k], py = mby * 4 + lby[k];
            int mvpx, mvpy, mvx, mvy, mvd_x, mvd_y;
            if (lref[k] >= num_ref_l0 ||
                p->list_y[lref[k]] == NULL)
                return RIN_MEDIA_H264_DECODE_CORRUPT;
            mvd_x = hb_se(b);
            mvd_y = hb_se(b);
            if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            h264_part_mvp(p, px, py, lbw[k], lbh[k], lref[k], &mvpx,
                          &mvpy);
            mvx = mvpx + mvd_x;
            mvy = mvpy + mvd_y;
            if (mvx < -(1 << 18) || mvx > (1 << 18) ||
                mvy < -(1 << 18) || mvy > (1 << 18))
                return RIN_MEDIA_H264_DECODE_CORRUPT;
            h264_store_part(p, px, py, lbw[k], lbh[k], lref[k], mvx, mvy,
                            mvd_x, mvd_y);
            h264_mc_rect(p, p->list_y[lref[k]], p->list_u[lref[k]],
                         p->list_v[lref[k]], px * 4, py * 4,
                         lbw[k] * 4, lbh[k] * 4, mvx, mvy, pred, pred_u,
                         pred_v);
        }
        {
            uint32_t code_num = hb_ue(b);
            uint8_t cbp;
            if (b->overrun || code_num > 47u)
                return RIN_MEDIA_H264_DECODE_CORRUPT;
            cbp = h264_golomb_to_inter_cbp[code_num];
            cbp_luma = cbp & 15;
            cbp_chroma = cbp >> 4;
        }
        if (cbp_luma != 0 || cbp_chroma != 0) {
            rc = h264_apply_qp_delta(p, b, mb_idx);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        } else {
            p->mb_qp[mb_idx] = (uint8_t)p->qp;
        }
        p->mb_kind[mb_idx] = 1;
        p->mb_refpic[mb_idx] = p->list_ids[lref[0]];
        rc = h264_residual_luma_inter(p, b, mbx, mby, cbp_luma, pred);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        return h264_residual_chroma(p, b, mbx, mby, cbp_chroma, pred_u,
                                    pred_v);
    }
    if (mb_type == 5u)
        return h264_decode_mb_intra(p, b, mbx, mby, 0, 0, 0, 0);
    if (mb_type >= 6u && mb_type <= 29u) {
        int t = (int)mb_type - 5;
        return h264_decode_mb_intra(p, b, mbx, mby, 1, (t - 1) % 4,
                                    (t - 1) / 12 != 0 ? 15 : 0,
                                    ((t - 1) / 4) % 3);
    }
    if (mb_type == 30u)
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED; /* I_PCM */
    return RIN_MEDIA_H264_DECODE_CORRUPT;
}

/* Decode a P_Skip macroblock: no bits are read; the block is the
 * motion-compensated prediction at the derived skip vector
 * (reference 0, the clause 8.4.1.1 derivation over the block
 * grids -- which reduces to the macroblock derivation above for
 * 16x16-only neighbourhoods). */
static int h264_decode_mb_skip(H264Pic* p, int mbx, int mby)
{
    const int mb_idx = mby * p->mb_width + mbx;
    uint8_t pred[256], pred_u[64], pred_v[64];
    int mvx, mvy, y;
    h264_part_skip_mv(p, mbx, mby, &mvx, &mvy);
    p->mb_kind[mb_idx] = 2;
    p->mb_refpic[mb_idx] = p->ref_pic_id;
    p->mb_qp[mb_idx] = (uint8_t)p->qp;
    h264_store_part(p, mbx * 4, mby * 4, 4, 4, 0, mvx, mvy, 0, 0);
    h264_zero_mb_state(p, mbx, mby);
    h264_mc_rect(p, p->list_y[0], p->list_u[0], p->list_v[0], mbx * 16,
                 mby * 16, 16, 16, mvx, mvy, pred, pred_u, pred_v);
    for (y = 0; y < 16; ++y)
        memcpy(&p->cur_y[(mby * 16 + y) * p->stride + mbx * 16],
               &pred[y * 16], 16);
    for (y = 0; y < 8; ++y) {
        memcpy(&p->cur_u[(mby * 8 + y) * p->cstride + mbx * 8],
               &pred_u[y * 8], 8);
        memcpy(&p->cur_v[(mby * 8 + y) * p->cstride + mbx * 8],
               &pred_v[y * 8], 8);
    }
    return RIN_MEDIA_H264_DECODE_OK;
}

/* Decode an I-slice macroblock. */
static int h264_decode_mb_i(H264Pic* p, H264Bits* b, int mbx, int mby)
{
    uint32_t mb_type = hb_ue(b);
    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (mb_type == 0u)
        return h264_decode_mb_intra(p, b, mbx, mby, 0, 0, 0, 0);
    if (mb_type >= 1u && mb_type <= 24u) {
        int t = (int)mb_type;
        return h264_decode_mb_intra(p, b, mbx, mby, 1, (t - 1) % 4,
                                    (t - 1) / 12 != 0 ? 15 : 0,
                                    ((t - 1) / 4) % 3);
    }
    if (mb_type == 25u)
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED; /* I_PCM */
    return RIN_MEDIA_H264_DECODE_CORRUPT;
}

/* ------------------------------------------------------------------ */
/* CABAC decoding (ITU-T H.264 clause 9.3): the arithmetic engine
 * of clause 9.3.3.2 and the syntax readers for exactly the
 * macroblock subset the CAVLC path accepts (I_NxN, I_16x16,
 * P_L0_16x16, P_Skip; single reference; no 8x8 transform). The
 * prediction, reconstruction, motion compensation and deblocking
 * code is shared with the CAVLC path; only the entropy layer and
 * the macroblock syntax walk are duplicated, so the CAVLC path is
 * untouched. Per-macroblock syntax records in the picture context
 * (cab_cbp / cab_flags / cab_cmode / cab_qpdelta / cab_mvd) feed
 * the clause 9.3.3.1.1 neighbour derivations, mirroring the
 * encoder's records bit for bit in meaning. */

#define H264_DCAB_FLAG_SKIP 0x01u
#define H264_DCAB_FLAG_INTRA 0x02u
#define H264_DCAB_FLAG_I16 0x04u
#define H264_DCAB_FLAG_QPD 0x08u
#define H264_DCAB_FLAG_DC 0x10u
#define H264_DCAB_FLAG_CDC0 0x20u
#define H264_DCAB_FLAG_CDC1 0x40u

typedef struct H264CabacDec {
    const uint8_t* data;
    size_t size;
    size_t pos;     /* next raw byte to consume */
    int zero_run;   /* consecutive emitted 0x00 bytes */
    int overrun;
    uint32_t bitbuf;
    int bitcount;
    uint32_t range;  /* codIRange */
    uint32_t offset; /* codIOffset */
    uint8_t pstate[276];
    uint8_t mps[276];
    int mb_width;
    int mb_height;
    /* The current macroblock's coded block patterns, filled in as
     * its syntax is read (the coded_block_pattern derivation reads
     * the already-read bins of the current macroblock). */
    int cur_cbp_luma;
    int cur_cbp_chroma;
} H264CabacDec;

/* Consume one RBSP byte (emulation prevention removed), mirroring
 * hb_byte; -1 at the end of the span. */
static int cabd_byte(H264CabacDec* d)
{
    for (;;) {
        uint8_t v;
        if (d->pos >= d->size) return -1;
        v = d->data[d->pos++];
        if (d->zero_run >= 2 && v == 0x03u) {
            d->zero_run = 0;
            continue;
        }
        d->zero_run = v == 0u ? d->zero_run + 1 : 0;
        return v;
    }
}

static int cabd_bit(H264CabacDec* d)
{
    int bit;
    if (d->bitcount == 0) {
        int byte = cabd_byte(d);
        if (byte < 0) {
            d->overrun = 1;
            return 0;
        }
        d->bitbuf = (uint32_t)byte;
        d->bitcount = 8;
    }
    bit = (int)((d->bitbuf >> (d->bitcount - 1)) & 1u);
    d->bitcount--;
    return bit;
}

static void cabd_renorm(H264CabacDec* d)
{
    while (d->range < 256u) {
        d->range <<= 1;
        d->offset = (d->offset << 1) | (uint32_t)cabd_bit(d);
    }
}

/* DecodeDecision (clause 9.3.3.2.1) for ctxIdx 0..275. */
static int cabd_bin(H264CabacDec* d, int ctx)
{
    uint32_t lps =
        rin_cabac_range_lps[d->pstate[ctx]][(d->range >> 6) & 3u];
    int bin;
    d->range -= lps;
    if (d->offset >= d->range) {
        bin = 1 - (int)d->mps[ctx];
        d->offset -= d->range;
        d->range = lps;
        if (d->pstate[ctx] == 0u) d->mps[ctx] ^= 1u;
        d->pstate[ctx] = rin_cabac_trans_lps[d->pstate[ctx]];
    } else {
        bin = (int)d->mps[ctx];
        d->pstate[ctx] = rin_cabac_trans_mps[d->pstate[ctx]];
    }
    cabd_renorm(d);
    return bin;
}

/* DecodeBypass (clause 9.3.3.2.3). */
static int cabd_bypass(H264CabacDec* d)
{
    int bin;
    d->offset = (d->offset << 1) | (uint32_t)cabd_bit(d);
    if (d->offset >= d->range) {
        bin = 1;
        d->offset -= d->range;
    } else {
        bin = 0;
    }
    return bin;
}

/* DecodeTerminate (clause 9.3.3.2.4) on the fixed ctxIdx 276. */
static int cabd_terminate(H264CabacDec* d)
{
    d->range -= 2u;
    if (d->offset >= d->range) return 1;
    cabd_renorm(d);
    return 0;
}

/* Initialise the engine from the post-header reader state: the
 * header reader's pending partial byte (if any) is finished by
 * the cabac_alignment_one_bit padding, so the arithmetic data
 * starts at the next byte boundary, which is where the byte
 * reader continues. Contexts initialise per clause 9.3.1.1. */
static void cabd_init_slice(H264CabacDec* d, const H264Bits* b,
                            int is_p, int cabac_init_idc, int slice_qp,
                            int mb_width, int mb_height)
{
    int i;
    memset(d, 0, sizeof(*d));
    d->data = b->data;
    d->size = b->size;
    d->pos = b->pos;
    d->zero_run = b->zero_run;
    d->range = 510u;
    d->offset = 0;
    for (i = 0; i < 9; ++i)
        d->offset = (d->offset << 1) | (uint32_t)cabd_bit(d);
    d->mb_width = mb_width;
    d->mb_height = mb_height;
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
                d->pstate[i] = (uint8_t)(63 - pre);
                d->mps[i] = 0;
            } else {
                d->pstate[i] = (uint8_t)(pre - 64);
                d->mps[i] = 1;
            }
        }
    }
}

/* ---- neighbour derivations (clause 9.3.3.1.1) on the decoder's
 * per-macroblock records ---- */

/* mb_type condition (9.3.3.1.1.3): 0 for an unavailable or I_NxN
 * neighbour, else 1. */
static int cabd_mbtype_cond(const H264Pic* p, int mbx, int mby)
{
    int ca = 0, cb = 0;
    if (mbx > 0) {
        uint8_t f = p->cab_flags[mby * p->mb_width + mbx - 1];
        ca = ((f & H264_DCAB_FLAG_INTRA) != 0u &&
              (f & H264_DCAB_FLAG_I16) == 0u)
                 ? 0
                 : 1;
    }
    if (mby > 0) {
        uint8_t f = p->cab_flags[(mby - 1) * p->mb_width + mbx];
        cb = ((f & H264_DCAB_FLAG_INTRA) != 0u &&
              (f & H264_DCAB_FLAG_I16) == 0u)
                 ? 0
                 : 1;
    }
    return ca + cb;
}

/* mb_skip_flag (9.3.3.1.1.1). */
static int cabd_dec_skip_flag(H264CabacDec* d, const H264Pic* p,
                              int mbx, int mby)
{
    int ca = 0, cb = 0;
    if (mbx > 0)
        ca = (p->cab_flags[mby * p->mb_width + mbx - 1] &
              H264_DCAB_FLAG_SKIP) != 0u
                 ? 0
                 : 1;
    if (mby > 0)
        cb = (p->cab_flags[(mby - 1) * p->mb_width + mbx] &
              H264_DCAB_FLAG_SKIP) != 0u
                 ? 0
                 : 1;
    return cabd_bin(d, 11 + ca + cb);
}

/* mb_type for I slices (Table 9-36). Returns 0 = I_NxN,
 * 1 = I_16x16 (outputs set), 2 = I_PCM. */
static int cabd_dec_mb_type_i(H264CabacDec* d, const H264Pic* p,
                              int mbx, int mby, int* i16_mode,
                              int* cbp_luma15, int* cbp_chroma)
{
    int inc = cabd_mbtype_cond(p, mbx, mby);
    if (cabd_bin(d, 3 + inc) == 0) return 0;
    if (cabd_terminate(d) != 0) return 2;
    *cbp_luma15 = cabd_bin(d, 6);
    if (cabd_bin(d, 7) != 0) {
        *cbp_chroma = cabd_bin(d, 8) != 0 ? 2 : 1;
    } else {
        /* Table 9-41: with bin 3 == 0 the pred-mode bins move to
         * ctxIdx 9 and 10. */
        *cbp_chroma = 0;
    }
    {
        /* The pred-mode bins are most-significant-bit first; the
         * two reads are sequenced explicitly -- combining them in
         * one expression would leave their order unspecified. */
        int hi = cabd_bin(d, 9);
        int lo = cabd_bin(d, 10);
        *i16_mode = (hi << 1) | lo;
    }
    return 1;
}

/* mb_type for P slices (Table 9-37). Returns 0 = P_L0_16x16,
 * 1 = P_L0_16x8, 2 = P_L0_8x16, 3 = P_8x8, 4 = P_8x8ref0,
 * 5 = I_NxN, 6 = I_16x16 (outputs set), 7 = I_PCM
 * (unsupported). Every bin read is its own statement: the
 * arithmetic decoder's state advances per read, so reads must
 * never be combined into one expression. */
static int cabd_dec_mb_type_p(H264CabacDec* d, const H264Pic* p,
                              int mbx, int mby, int* i16_mode,
                              int* cbp_luma15, int* cbp_chroma)
{
    int b0, b1, b2;
    (void)p;
    (void)mbx;
    (void)mby;
    b0 = cabd_bin(d, 14);
    if (b0 == 0) {
        /* Inter prefix (Table 9-37): 000 = 16x16, 011 = 16x8,
         * 010 = 8x16, 001 = P_8x8 (P_8x8ref0 is not a separate
         * CABAC type; with num_ref_l0 == 1 it is this type). */
        b1 = cabd_bin(d, 15);
        /* binIdx 2 sits at ctxIdx 16 when bin1 == 0 and at
         * ctxIdx 17 when bin1 == 1 (Table 9-41). */
        b2 = cabd_bin(d, b1 == 0 ? 16 : 17);
        if (b1 == 0) return b2 != 0 ? 3 : 0;
        return b2 != 0 ? 1 : 2;
    }
    /* Intra: suffix per Table 9-36 at ctxIdxOffset 17. */
    if (cabd_bin(d, 17) == 0) return 5;
    if (cabd_terminate(d) != 0) return 7;
    *cbp_luma15 = cabd_bin(d, 18);
    if (cabd_bin(d, 19) != 0) {
        *cbp_chroma = cabd_bin(d, 19) != 0 ? 2 : 1;
    } else {
        *cbp_chroma = 0;
    }
    {
        /* Sequenced explicitly, as in the I-slice reader: the
         * first bin is the pred mode's high bit. */
        int hi = cabd_bin(d, 20);
        int lo = cabd_bin(d, 20);
        *i16_mode = (hi << 1) | lo;
    }
    return 6;
}

/* sub_mb_type for P slices (Table 9-38): returns 0 = 8x8,
 * 1 = 8x4, 2 = 4x8, 3 = 4x4, from the binarization [1], [0,0],
 * [0,1,1], [0,1,0] on ctxIdxOffset 21. Reads sequenced. */
static int cabd_dec_sub_mb_type(H264CabacDec* d)
{
    int b0 = cabd_bin(d, 21);
    int b1, b2;
    if (b0 != 0) return 0; /* 1 = 8x8 */
    b1 = cabd_bin(d, 22);
    if (b1 == 0) return 1; /* 00 = 8x4 */
    b2 = cabd_bin(d, 23);
    return b2 != 0 ? 2 : 3; /* 011 = 4x8, 010 = 4x4 */
}

/* prev_intra4x4_pred_mode_flag / rem_intra4x4_pred_mode: the flag
 * at ctxIdx 68, the 3-bit remainder at ctxIdx 69 (all three bins,
 * least significant bit first). */
static int cabd_dec_i4_mode(H264CabacDec* d, int mpm)
{
    int rem;
    if (cabd_bin(d, 68) != 0) return mpm;
    /* The three remainder bins are least-significant-bit first
     * and MUST be read in that order: keep the reads in separate
     * statements, because the evaluation order of operands in a
     * single expression is unspecified and each read advances
     * the arithmetic decoder. */
    rem = cabd_bin(d, 69);
    rem |= cabd_bin(d, 69) << 1;
    rem |= cabd_bin(d, 69) << 2;
    return rem < mpm ? rem : rem + 1;
}

/* intra_chroma_pred_mode: TU cMax=3 at ctxIdxOffset 64 (bin 0
 * condition per 9.3.3.1.1.8, bins 1..2 at ctxIdx 67). */
static int cabd_dec_chroma_mode(H264CabacDec* d, const H264Pic* p,
                                int mbx, int mby)
{
    int ca = 0, cb = 0;
    if (mbx > 0) {
        int ni = mby * p->mb_width + mbx - 1;
        if ((p->cab_flags[ni] & H264_DCAB_FLAG_INTRA) != 0u &&
            p->cab_cmode[ni] != 0u)
            ca = 1;
    }
    if (mby > 0) {
        int ni = (mby - 1) * p->mb_width + mbx;
        if ((p->cab_flags[ni] & H264_DCAB_FLAG_INTRA) != 0u &&
            p->cab_cmode[ni] != 0u)
            cb = 1;
    }
    if (cabd_bin(d, 64 + ca + cb) == 0) return 0;
    if (cabd_bin(d, 67) == 0) return 1;
    return cabd_bin(d, 67) == 0 ? 2 : 3;
}

/* coded_block_pattern condition for one luma bin (9.3.3.1.1.4):
 * the neighbours are 8x8 luma blocks (clause 6.4.11.2). */
static int cabd_cbp_luma_cond(H264CabacDec* d, const H264Pic* p,
                              int mbx, int mby, int k, int is_b)
{
    int bx = k & 1, by = k >> 1;
    if (!is_b) { /* A: block (bx-1, by) */
        if (bx == 1) /* the current MB's own prior bin */
            return (d->cur_cbp_luma >> (k - 1)) & 1 ? 0 : 1;
        if (mbx == 0) return 0;
        {
            int ni = mby * p->mb_width + mbx - 1;
            if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) == 0u &&
                ((p->cab_cbp[ni] >> (by * 2 + 1)) & 1) != 0)
                return 0;
            return 1;
        }
    }
    /* B: block (bx, by-1) */
    if (by == 1)
        return (d->cur_cbp_luma >> (k - 2)) & 1 ? 0 : 1;
    if (mby == 0) return 0;
    {
        int ni = (mby - 1) * p->mb_width + mbx;
        if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) == 0u &&
            ((p->cab_cbp[ni] >> (2 + bx)) & 1) != 0)
            return 0;
        return 1;
    }
}

/* coded_block_pattern chroma condition (9.3.3.1.1.4) for bin
 * binidx (0 or 1) of the chroma suffix. */
static int cabd_cbp_chroma_cond(const H264Pic* p, int mbx, int mby,
                                int binidx)
{
    int ca = 0, cb = 0;
    if (mbx > 0) {
        int ni = mby * p->mb_width + mbx - 1;
        int chroma = (p->cab_cbp[ni] >> 4) & 3;
        if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) == 0u &&
            (binidx == 0 ? chroma != 0 : chroma == 2))
            ca = 1;
    }
    if (mby > 0) {
        int ni = (mby - 1) * p->mb_width + mbx;
        int chroma = (p->cab_cbp[ni] >> 4) & 3;
        if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) == 0u &&
            (binidx == 0 ? chroma != 0 : chroma == 2))
            cb = 1;
    }
    return ca + 2 * cb;
}

/* coded_block_pattern (clause 9.3.2.6): the four luma bins at
 * ctxIdxOffset 73 (bin k is bit k of CodedBlockPatternLuma), then
 * the chroma TU at ctxIdxOffset 77. */
static void cabd_dec_cbp(H264CabacDec* d, const H264Pic* p, int mbx,
                         int mby, int* cbp_luma, int* cbp_chroma)
{
    int k, luma = 0;
    d->cur_cbp_luma = 0;
    for (k = 0; k < 4; ++k) {
        int inc = cabd_cbp_luma_cond(d, p, mbx, mby, k, 0) +
                  2 * cabd_cbp_luma_cond(d, p, mbx, mby, k, 1);
        if (cabd_bin(d, 73 + inc) != 0) {
            luma |= 1 << k;
            d->cur_cbp_luma = luma;
        }
    }
    *cbp_luma = luma;
    if (cabd_bin(d, 77 + cabd_cbp_chroma_cond(p, mbx, mby, 0)) == 0) {
        *cbp_chroma = 0;
    } else {
        *cbp_chroma =
            cabd_bin(d, 77 + 4 + cabd_cbp_chroma_cond(p, mbx, mby, 1)) !=
                    0
                ? 2
                : 1;
    }
    d->cur_cbp_chroma = *cbp_chroma;
}

/* mb_qp_delta (clause 9.3.2.7): the U binarization of the
 * se-mapped value at ctxIdxOffset 60; bin 0's condition is
 * 9.3.3.1.1.5. Returns the delta (range-checked by the caller). */
static int cabd_dec_qp_delta(H264CabacDec* d, const H264Pic* p,
                             int mb_idx)
{
    int inc = 0, ones = 0, v;
    if (mb_idx > 0) {
        int pi = mb_idx - 1;
        uint8_t pf = p->cab_flags[pi];
        if ((pf & H264_DCAB_FLAG_SKIP) == 0u &&
            (((pf & H264_DCAB_FLAG_I16) != 0u) ||
             (p->cab_cbp[pi] & 0x3fu) != 0u) &&
            p->cab_qpdelta[pi] != 0)
            inc = 1;
    }
    for (;;) {
        int ctx = ones == 0 ? 60 + inc : (ones == 1 ? 62 : 63);
        if (cabd_bin(d, ctx) == 0) break;
        if (++ones > 51) {
            d->overrun = 1;
            return 0;
        }
    }
    v = ones;
    return (v & 1) != 0 ? (v + 1) / 2 : -(v / 2);
}

/* ref_idx_l0 (TU binarization with cMax = num_ref_l0 - 1,
 * ctxIdxOffset 54). binIdx 0's context increment follows clause
 * 9.3.3.1.1.6 with the real neighbour derivation: the partitions
 * containing the blocks left of and above this partition's first
 * block each contribute 1 when their reference index is greater
 * than 0 (unavailable and intra neighbours contribute 0). The
 * value is bounded by cMax, so at most cMax one-bins precede the
 * terminating zero (which is absent at the maximum itself). */
static int cabd_dec_ref_idx(H264CabacDec* d, const H264Pic* p, int px,
                            int py, int num_ref_l0)
{
    int ra, rb, ax, ay, bx, by, inc, ones = 0;
    int ha = h264_part_neighbour(p, px - 1, py, &ra, &ax, &ay);
    int hb = h264_part_neighbour(p, px, py - 1, &rb, &bx, &by);
    inc = (ha && ra > 0 ? 1 : 0) + (hb && rb > 0 ? 2 : 0);
    (void)ax; (void)ay; (void)bx; (void)by;
    for (;;) {
        int ctx;
        /* ref_idx uses the plain U binarization (Table 9-34):
         * the terminating zero is coded even at the maximum
         * value. */
        ctx = ones == 0 ? 54 + inc : (ones == 1 ? 58 : 59);
        if (cabd_bin(d, ctx) == 0) break;
        ++ones;
        if (ones > 32) {
            d->overrun = 1;
            return 0;
        }
    }
    return ones;
}

/* mvd component (UEG3, clause 9.3.2.3): TU prefix with uCoff 9 at
 * ctxIdxOffset 40 (x) / 47 (y), EG3 suffix and sign in bypass.
 * The prefix bin 0 condition is 9.3.3.1.1.7, evaluated at
 * partition granularity: the neighbours are the partitions
 * containing the blocks left of / above the current partition's
 * first block (px, py), read from the per-block mvd grid; a
 * neighbour contributes 0 when unavailable, intra, or part of a
 * skipped macroblock. For a 16x16 macroblock this reduces to the
 * macroblock derivation (its A/B blocks are the neighbours'
 * top-left blocks, and their mvd entries hold the macroblocks'
 * single differences). */
static int cabd_dec_mvd(H264CabacDec* d, const H264Pic* p, int px,
                        int py, int comp)
{
    const int off = comp == 0 ? 40 : 47;
    const int gw = p->mb_width * 4;
    int aa = 0, ab = 0, inc, ones = 0, a;
    if (px > 0) {
        size_t gi = (size_t)py * (size_t)gw + (size_t)(px - 1);
        int nmb = (py / 4) * p->mb_width + (px - 1) / 4;
        if (p->ref4[gi] >= 0 && p->mb_kind[nmb] == 1u) {
            int v = p->mvd4[gi * 2u + (size_t)comp];
            aa = v < 0 ? -v : v;
        }
    }
    if (py > 0) {
        size_t gi = (size_t)(py - 1) * (size_t)gw + (size_t)px;
        int nmb = ((py - 1) / 4) * p->mb_width + px / 4;
        if (p->ref4[gi] >= 0 && p->mb_kind[nmb] == 1u) {
            int v = p->mvd4[gi * 2u + (size_t)comp];
            ab = v < 0 ? -v : v;
        }
    }
    inc = (aa > 32 || ab > 32 || aa + ab > 32)
              ? 2
              : (aa + ab > 2 ? 1 : 0);
    /* The prefix is the TU binarization of min(9, abs): nine ones
     * are complete in themselves (no terminating zero follows;
     * the EG3 suffix comes next). */
    for (;;) {
        int ctx;
        if (ones == 9) break;
        ctx = off + (ones == 0   ? inc
                     : ones == 1 ? 3
                     : ones == 2 ? 4
                     : ones == 3 ? 5
                                 : 6);
        if (cabd_bin(d, ctx) == 0) break;
        ones++;
    }
    a = ones;
    if (ones == 9) {
        /* EG3 suffix for (abs - 9), bypass bins. */
        int k = 3, s = 0;
        for (;;) {
            if (cabd_bypass(d) != 0) {
                s += 1 << k;
                if (++k > 24) {
                    d->overrun = 1;
                    return 0;
                }
            } else {
                int j, val = 0;
                for (j = 0; j < k; ++j)
                    val = (val << 1) | cabd_bypass(d);
                s += val;
                break;
            }
        }
        a = 9 + s;
    }
    if (a != 0 && cabd_bypass(d) != 0) a = -a;
    return a;
}

/* ---- residual_block_cabac (clause 7.3.5.3.3) ---- */

static const int8_t cabd_cat_off_cbf[5] = {0, 4, 8, 12, 16};
static const int8_t cabd_cat_off_sig[5] = {0, 15, 29, 44, 47};
static const int8_t cabd_cat_off_level[5] = {0, 10, 20, 30, 39};

/* coded_block_flag condition for the macroblock-granularity
 * categories 0 (Intra_16x16 DC) and 3 (chroma DC): the
 * neighbour's stored coded flag for its corresponding DC block,
 * or cur_intra when the neighbour macroblock is unavailable
 * (9.3.3.1.1.9). A neighbour that never had the block (not
 * Intra_16x16 for cat 0, CodedBlockPatternChroma == 0 for cat 3)
 * has the flag clear, which is the unavailable case of the
 * clause. */
static int cabd_cbf_cond_dc(const H264Pic* p, int mbx, int mby,
                            int is_b, int cur_intra, uint8_t flag_bit)
{
    int nx = is_b ? mbx : mbx - 1;
    int ny = is_b ? mby - 1 : mby;
    if (nx < 0 || ny < 0) return cur_intra;
    return (p->cab_flags[ny * p->mb_width + nx] & flag_bit) != 0u
               ? 1
               : 0;
}

/* coded_block_flag context for categories 1/2 (4x4 luma blocks,
 * clause 6.4.11.4 neighbours) and 4 (4x4 chroma blocks, clause
 * 6.4.11.5), per 9.3.3.1.1.9. */
static int cabd_cbf_ctx_blocks(const H264Pic* p, int cat, int mbx,
                               int mby, int bx, int by, int comp,
                               int cur_intra)
{
    int ca, cb;
    if (cat == 4) {
        const int cgw = p->mb_width * 2;
        const size_t plane =
            (size_t)comp * (size_t)(p->mb_width * 2 * p->mb_height * 2);
        const int gx = mbx * 2 + bx, gy = mby * 2 + by;
        if (bx > 0)
            ca = p->nz_chroma[plane + gy * cgw + gx - 1] > 0;
        else if (mbx == 0)
            ca = cur_intra;
        else {
            int ni = mby * p->mb_width + mbx - 1;
            if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) != 0u ||
                ((p->cab_cbp[ni] >> 4) & 3) != 2)
                ca = 0;
            else
                ca = p->nz_chroma[plane + gy * cgw + (mbx - 1) * 2 + 1] >
                     0;
        }
        if (by > 0)
            cb = p->nz_chroma[plane + (gy - 1) * cgw + gx] > 0;
        else if (mby == 0)
            cb = cur_intra;
        else {
            int ni = (mby - 1) * p->mb_width + mbx;
            if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) != 0u ||
                ((p->cab_cbp[ni] >> 4) & 3) != 2)
                cb = 0;
            else
                cb = p->nz_chroma[plane + ((mby - 1) * 2 + 1) * cgw + gx] >
                     0;
        }
    } else {
        const int gw = p->mb_width * 4;
        const int gx = mbx * 4 + bx, gy = mby * 4 + by;
        if (bx > 0)
            ca = p->nz_luma[gy * gw + gx - 1] > 0;
        else if (mbx == 0)
            ca = cur_intra;
        else {
            int ni = mby * p->mb_width + mbx - 1;
            if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) != 0u ||
                ((p->cab_cbp[ni] >> ((by >> 1) * 2 + 1)) & 1) == 0)
                ca = 0;
            else
                ca = p->nz_luma[gy * gw + (mbx - 1) * 4 + 3] > 0;
        }
        if (by > 0)
            cb = p->nz_luma[(gy - 1) * gw + gx] > 0;
        else if (mby == 0)
            cb = cur_intra;
        else {
            int ni = (mby - 1) * p->mb_width + mbx;
            if ((p->cab_flags[ni] & H264_DCAB_FLAG_SKIP) != 0u ||
                ((p->cab_cbp[ni] >> (2 + (bx >> 1))) & 1) == 0)
                cb = 0;
            else
                cb = p->nz_luma[((mby - 1) * 4 + 3) * gw + gx] > 0;
        }
    }
    return 85 + cabd_cat_off_cbf[cat] + ca + 2 * cb;
}

/* Read one residual block in CABAC form, filling scan_out in scan
 * order at scan_start (the same contract as h264_cavlc_block) and
 * reporting the coded_block_flag. (bx, by) is the block position
 * within the macroblock for categories 1/2 (4x4 luma grid) and 4
 * (2x2 chroma grid); comp selects the chroma component for
 * categories 3/4. */
static int cabd_dec_block(H264Pic* p, H264CabacDec* d, int cat,
                          int mbx, int mby, int bx, int by, int comp,
                          int cur_intra, int32_t* scan, int scan_start,
                          int* total, int* coded_flag)
{
    static const int8_t max_coeffs[5] = {16, 15, 16, 4, 15};
    const int maxc = max_coeffs[cat];
    int ctx, flag, i;
    if (cat == 0 || cat == 3) {
        uint8_t bit = cat == 0 ? H264_DCAB_FLAG_DC
                               : (comp == 0 ? H264_DCAB_FLAG_CDC0
                                            : H264_DCAB_FLAG_CDC1);
        int ca = cabd_cbf_cond_dc(p, mbx, mby, 0, cur_intra, bit);
        int cb = cabd_cbf_cond_dc(p, mbx, mby, 1, cur_intra, bit);
        ctx = 85 + cabd_cat_off_cbf[cat] + ca + 2 * cb;
    } else {
        ctx = cabd_cbf_ctx_blocks(p, cat, mbx, mby, bx, by, comp,
                                  cur_intra);
    }
    flag = cabd_bin(d, ctx);
    *coded_flag = flag;
    *total = 0;
    if (flag == 0) return RIN_MEDIA_H264_DECODE_OK;
    {
        int sig_idx[16];
        int nsig = 0, num_coeff = maxc, ngt1 = 0, neq1 = 0, s;
        int hit_last = 0;
        for (i = 0; i < num_coeff - 1; ++i) {
            int inc = cat == 3 ? (i < 2 ? i : 2) : i;
            int sctx = 105 + cabd_cat_off_sig[cat] + inc;
            if (cabd_bin(d, sctx) != 0) {
                int lctx = 166 + cabd_cat_off_sig[cat] + inc;
                sig_idx[nsig++] = i;
                if (cabd_bin(d, lctx) != 0) {
                    num_coeff = i + 1;
                    hit_last = 1;
                    break;
                }
            }
        }
        if (!hit_last)
            sig_idx[nsig++] = num_coeff - 1;
        for (s = nsig - 1; s >= 0; --s) {
            int pos = sig_idx[s];
            int ones = 0, v, coeff;
            for (;;) {
                int lctx;
                if (ones == 14) break;
                if (ones == 0)
                    lctx = 227 + cabd_cat_off_level[cat] +
                           (ngt1 != 0
                                ? 0
                                : (1 + neq1 < 4 ? 1 + neq1 : 4));
                else
                    lctx = 227 + cabd_cat_off_level[cat] + 5 +
                           (ngt1 < 4 - (cat == 3 ? 1 : 0)
                                ? ngt1
                                : 4 - (cat == 3 ? 1 : 0));
                if (cabd_bin(d, lctx) == 0) break;
                ones++;
            }
            v = ones;
            if (ones == 14) {
                int k = 0, acc = 0;
                for (;;) {
                    if (cabd_bypass(d) != 0) {
                        acc += 1 << k;
                        if (++k > 24) {
                            d->overrun = 1;
                            return RIN_MEDIA_H264_DECODE_CORRUPT;
                        }
                    } else {
                        int j, val = 0;
                        for (j = 0; j < k; ++j)
                            val = (val << 1) | cabd_bypass(d);
                        acc += val;
                        break;
                    }
                }
                v = 14 + acc;
            }
            coeff = v + 1;
            if (cabd_bypass(d) != 0) coeff = -coeff;
            scan[scan_start + pos] = coeff;
            if (coeff > 1 || coeff < -1)
                ngt1++;
            else
                neq1++;
            (*total)++;
        }
    }
    return RIN_MEDIA_H264_DECODE_OK;
}

/* Apply a CABAC-read mb_qp_delta: same validation and QP update
 * as h264_apply_qp_delta, plus the syntax record. */
static int cabd_apply_qp_delta(H264Pic* p, H264CabacDec* d, int mb_idx)
{
    int delta = cabd_dec_qp_delta(d, p, mb_idx);
    int q;
    if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (delta < -26 || delta > 25) return RIN_MEDIA_H264_DECODE_CORRUPT;
    q = (p->qp + delta + 52) % 52;
    p->qp = q;
    p->mb_qp[mb_idx] = (uint8_t)q;
    p->cab_qpdelta[mb_idx] = (int8_t)delta;
    p->cab_flags[mb_idx] |= H264_DCAB_FLAG_QPD;
    return RIN_MEDIA_H264_DECODE_OK;
}

/* CABAC form of h264_residual_chroma; also records the chroma DC
 * coded flags. cur_intra is the current macroblock's intra flag
 * for the coded_block_flag derivations. */
static int h264_residual_chroma_cabac(H264Pic* p, H264CabacDec* d,
                                      int mbx, int mby, int cbp_chroma,
                                      int cur_intra,
                                      const uint8_t* pred_u,
                                      const uint8_t* pred_v)
{
    const int gw = p->mb_width * 2;
    const int mb_idx = mby * p->mb_width + mbx;
    int32_t dc_final[2][4];
    int comp, blk;
    if (cbp_chroma == 0) {
        int y;
        for (y = 0; y < 8; ++y) {
            memcpy(&p->cur_u[(mby * 8 + y) * p->cstride + mbx * 8],
                   &pred_u[y * 8], 8);
            memcpy(&p->cur_v[(mby * 8 + y) * p->cstride + mbx * 8],
                   &pred_v[y * 8], 8);
        }
        for (comp = 0; comp < 2; ++comp)
            for (blk = 0; blk < 4; ++blk)
                p->nz_chroma[comp * p->mb_width * 2 * p->mb_height * 2 +
                             (mby * 2 + (blk >> 1)) * gw + mbx * 2 +
                             (blk & 1)] = 0;
        return RIN_MEDIA_H264_DECODE_OK;
    }
    for (comp = 0; comp < 2; ++comp) {
        int32_t scan[16];
        int32_t dcdq[4];
        int total = 0, i, rc, cflag = 0;
        int cqp = h264_chroma_qp_of(p, p->qp, comp);
        for (i = 0; i < 16; ++i) scan[i] = 0;
        rc = cabd_dec_block(p, d, 3, mbx, mby, 0, 0, comp, cur_intra,
                            scan, 0, &total, &cflag);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        if (cflag)
            p->cab_flags[mb_idx] |= comp == 0 ? H264_DCAB_FLAG_CDC0
                                              : H264_DCAB_FLAG_CDC1;
        for (i = 0; i < 4; ++i) dcdq[i] = h264_dequant(scan[i], cqp, 0);
        {
            int32_t a = dcdq[0], bb = dcdq[1], c = dcdq[2], dd = dcdq[3];
            dc_final[comp][0] = h264_asr(a + bb + c + dd + 1, 1);
            dc_final[comp][1] = h264_asr(a - bb + c - dd + 1, 1);
            dc_final[comp][2] = h264_asr(a + bb - c - dd + 1, 1);
            dc_final[comp][3] = h264_asr(a - bb - c + dd + 1, 1);
        }
    }
    for (comp = 0; comp < 2; ++comp) {
        const uint8_t* pred = comp == 0 ? pred_u : pred_v;
        uint8_t* plane = comp == 0 ? p->cur_u : p->cur_v;
        int cqp = h264_chroma_qp_of(p, p->qp, comp);
        for (blk = 0; blk < 4; ++blk) {
            int bx = blk & 1, by = blk >> 1;
            int gx = mbx * 2 + bx, gy = mby * 2 + by;
            int32_t scan[16];
            int32_t dq[16];
            int total = 0, i, rc = RIN_MEDIA_H264_DECODE_OK, cf = 0;
            for (i = 0; i < 16; ++i) scan[i] = 0;
            if (cbp_chroma == 2) {
                rc = cabd_dec_block(p, d, 4, mbx, mby, bx, by, comp,
                                    cur_intra, scan, 1, &total, &cf);
                if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
            }
            for (i = 0; i < 16; ++i) dq[i] = 0;
            for (i = 1; i < 16; ++i) {
                int pos = h264_zigzag[i];
                dq[pos] = h264_dequant(scan[i], cqp,
                                       h264_cat(pos & 3, pos >> 2));
            }
            dq[0] = dc_final[comp][blk];
            h264_recon_add(&pred[by * 4 * 8 + bx * 4], 8, dq,
                           &plane[(mby * 8 + by * 4) * p->cstride +
                                  mbx * 8 + bx * 4],
                           p->cstride);
            p->nz_chroma[comp * p->mb_width * 2 * p->mb_height * 2 +
                         gy * gw + gx] = (uint8_t)total;
        }
    }
    return RIN_MEDIA_H264_DECODE_OK;
}

/* CABAC form of h264_residual_luma_inter. */
static int h264_residual_luma_inter_cabac(H264Pic* p, H264CabacDec* d,
                                          int mbx, int mby, int cbp_luma,
                                          const uint8_t* pred)
{
    const int gw = p->mb_width * 4;
    int blk;
    for (blk = 0; blk < 16; ++blk) {
        int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
        int gx = mbx * 4 + bx, gy = mby * 4 + by;
        int total = 0;
        if ((cbp_luma >> ((by >> 1) * 2 + (bx >> 1))) & 1) {
            int32_t scan[16];
            int32_t dq[16];
            int i, rc, cf = 0;
            for (i = 0; i < 16; ++i) scan[i] = 0;
            rc = cabd_dec_block(p, d, 2, mbx, mby, bx, by, 0, 0, scan,
                                0, &total, &cf);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
            h264_dq_block(scan, p->qp, NULL, dq);
            h264_recon_add(&pred[by * 4 * 16 + bx * 4], 16, dq,
                           &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                     mbx * 16 + bx * 4],
                           p->stride);
        } else {
            int y;
            for (y = 0; y < 4; ++y)
                memcpy(&p->cur_y[(mby * 16 + by * 4 + y) * p->stride +
                                 mbx * 16 + bx * 4],
                       &pred[(by * 4 + y) * 16 + bx * 4], 4);
        }
        p->nz_luma[gy * gw + gx] = (uint8_t)total;
    }
    return RIN_MEDIA_H264_DECODE_OK;
}

/* CABAC form of h264_decode_mb_intra: same prediction and
 * reconstruction flow, CABAC syntax source. */
static int h264_decode_mb_intra_cabac(H264Pic* p, H264CabacDec* d,
                                      int mbx, int mby, int is_i16,
                                      int i16_pred_mode,
                                      int cbp_luma_i16,
                                      int cbp_chroma_i16)
{
    const int mb_idx = mby * p->mb_width + mbx;
    const int gw = p->mb_width * 4;
    uint8_t pred[256];
    uint8_t pred_u[64], pred_v[64];
    int cbp_luma, cbp_chroma, chroma_mode, rc;
    int top_ok = mby > 0 && h264_neighbour_intra_ok(p, mbx, mby - 1);
    int left_ok = mbx > 0 && h264_neighbour_intra_ok(p, mbx - 1, mby);
    p->mb_kind[mb_idx] = 0;
    p->mb_refpic[mb_idx] = -1;
    p->cab_flags[mb_idx] |= H264_DCAB_FLAG_INTRA;
    if (is_i16) p->cab_flags[mb_idx] |= H264_DCAB_FLAG_I16;
    h264_mark_intra_blocks(p, mbx, mby);
    h264_store_mv(p, mbx, mby, 0, 0);
    if (!is_i16) {
        int blk;
        for (blk = 0; blk < 16; ++blk) {
            int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
            int gx = mbx * 4 + bx, gy = mby * 4 + by;
            int mpm = h264_i4_mpm(p, gx, gy);
            int mode = cabd_dec_i4_mode(d, mpm);
            if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            p->i4_modes[gy * gw + gx] = (uint8_t)mode;
        }
    }
    chroma_mode = cabd_dec_chroma_mode(d, p, mbx, mby);
    if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    p->cab_cmode[mb_idx] = (uint8_t)chroma_mode;
    if (!is_i16) {
        cabd_dec_cbp(d, p, mbx, mby, &cbp_luma, &cbp_chroma);
        if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    } else {
        cbp_luma = cbp_luma_i16;
        cbp_chroma = cbp_chroma_i16;
        d->cur_cbp_luma = cbp_luma;
        d->cur_cbp_chroma = cbp_chroma;
    }
    p->cab_cbp[mb_idx] =
        (uint8_t)(cbp_luma | (cbp_chroma << 4));
    if (is_i16 || cbp_luma != 0 || cbp_chroma != 0) {
        rc = cabd_apply_qp_delta(p, d, mb_idx);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    } else {
        p->mb_qp[mb_idx] = (uint8_t)p->qp;
    }
    h264_pred8_chroma(p->cur_u, p->cstride, mbx * 8, mby * 8, top_ok,
                      left_ok, chroma_mode, pred_u);
    h264_pred8_chroma(p->cur_v, p->cstride, mbx * 8, mby * 8, top_ok,
                      left_ok, chroma_mode, pred_v);
    if (!is_i16) {
        int blk;
        for (blk = 0; blk < 16; ++blk) {
            int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
            int gx = mbx * 4 + bx, gy = mby * 4 + by;
            uint8_t pred4[16];
            int total = 0;
            h264_pred4(p, mbx * 16 + bx * 4, mby * 16 + by * 4,
                       p->i4_modes[gy * gw + gx], pred4);
            if ((cbp_luma >> ((by >> 1) * 2 + (bx >> 1))) & 1) {
                int32_t scan[16];
                int32_t dq[16];
                int i, cf = 0;
                for (i = 0; i < 16; ++i) scan[i] = 0;
                rc = cabd_dec_block(p, d, 2, mbx, mby, bx, by, 0, 1,
                                    scan, 0, &total, &cf);
                if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
                h264_dq_block(scan, p->qp, NULL, dq);
                h264_recon_add(pred4, 4, dq,
                               &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                         mbx * 16 + bx * 4],
                               p->stride);
            } else {
                int y;
                for (y = 0; y < 4; ++y)
                    memcpy(&p->cur_y[(mby * 16 + by * 4 + y) * p->stride +
                                     mbx * 16 + bx * 4],
                           &pred4[y * 4], 4);
            }
            p->nz_luma[gy * gw + gx] = (uint8_t)total;
        }
    } else {
        int32_t dc_final[16];
        int blk, i;
        h264_pred16(p->cur_y, p->stride, mbx * 16, mby * 16, top_ok,
                    left_ok, i16_pred_mode, pred);
        {
            int32_t scan[16];
            int32_t dcdq[16];
            int total = 0, cflag = 0;
            for (i = 0; i < 16; ++i) scan[i] = 0;
            rc = cabd_dec_block(p, d, 0, mbx, mby, 0, 0, 0, 1, scan, 0,
                                &total, &cflag);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
            if (cflag) p->cab_flags[mb_idx] |= H264_DCAB_FLAG_DC;
            for (blk = 0; blk < 16; ++blk) {
                int s = h264_inv_zigzag[blk];
                dcdq[blk] = h264_dequant(scan[s], p->qp, 0);
            }
            h264_hadamard4(dcdq);
            for (blk = 0; blk < 16; ++blk)
                dc_final[blk] = h264_asr(dcdq[blk] + 2, 2);
        }
        for (blk = 0; blk < 16; ++blk) {
            int bx = h264_blk_bx(blk), by = h264_blk_by(blk);
            int gx = mbx * 4 + bx, gy = mby * 4 + by;
            int total = 0;
            if ((cbp_luma >> ((by >> 1) * 2 + (bx >> 1))) & 1) {
                int32_t scan[16];
                int32_t dq[16];
                int cf = 0;
                for (i = 0; i < 16; ++i) scan[i] = 0;
                rc = cabd_dec_block(p, d, 1, mbx, mby, bx, by, 0, 1,
                                    scan, 1, &total, &cf);
                if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
                for (i = 0; i < 16; ++i) dq[i] = 0;
                for (i = 1; i < 16; ++i) {
                    int pos = h264_zigzag[i];
                    dq[pos] = h264_dequant(scan[i], p->qp,
                                           h264_cat(pos & 3, pos >> 2));
                }
                dq[0] = dc_final[by * 4 + bx];
                h264_recon_add(&pred[by * 4 * 16 + bx * 4], 16, dq,
                               &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                         mbx * 16 + bx * 4],
                               p->stride);
            } else {
                int32_t dq[16];
                for (i = 0; i < 16; ++i) dq[i] = 0;
                dq[0] = dc_final[by * 4 + bx];
                h264_recon_add(&pred[by * 4 * 16 + bx * 4], 16, dq,
                               &p->cur_y[(mby * 16 + by * 4) * p->stride +
                                         mbx * 16 + bx * 4],
                               p->stride);
            }
            p->nz_luma[gy * gw + gx] = (uint8_t)total;
        }
    }
    return h264_residual_chroma_cabac(p, d, mbx, mby, cbp_chroma, 1,
                                      pred_u, pred_v);
}

/* Decode one macroblock of a CABAC P slice (skip handled by the
 * caller). Inter kinds 0..4 are the full partition tree, walked
 * in the same syntax order as the CAVLC path: sub_mb_types,
 * reference indices (per partition, per sub-block for 8x8), then
 * per-leaf motion vector differences predicted per partition. */
static int h264_decode_mb_p_cabac(H264Pic* p, H264CabacDec* d, int mbx,
                                  int mby, int num_ref_l0)
{
    const int mb_idx = mby * p->mb_width + mbx;
    int i16_mode = 0, cbp15 = 0, cbpc = 0, rc;
    int kind = cabd_dec_mb_type_p(d, p, mbx, mby, &i16_mode, &cbp15,
                                  &cbpc);
    if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (kind <= 4) {
        uint8_t pred[256], pred_u[64], pred_v[64];
        int mode = kind;
        int sub_type[4] = {0, 0, 0, 0};
        int lbx[16], lby[16], lbw[16], lbh[16], lsub[16];
        int lref[16], nleaf, k, s;
        int cbp_luma, cbp_chroma;
        if (mode == 3) {
            for (s = 0; s < 4; ++s) {
                sub_type[s] = cabd_dec_sub_mb_type(d);
                if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            }
        }
        nleaf = h264_part_leaves_dec(mode, sub_type, lbx, lby, lbw, lbh,
                                     lsub);
        for (k = 0; k < nleaf; ++k) lref[k] = 0;
        if (num_ref_l0 > 1) {
            if (mode == 3) {
                int sref[4] = {0, 0, 0, 0};
                for (s = 0; s < 4; ++s) {
                    int px = mbx * 4 + 2 * (s & 1);
                    int py = mby * 4 + 2 * (s >> 1);
                    sref[s] = cabd_dec_ref_idx(d, p, px, py, num_ref_l0);
                    if (d->overrun)
                        return RIN_MEDIA_H264_DECODE_CORRUPT;
                    h264_store_ref_only(p, px, py, 2, 2, sref[s]);
                }
                for (k = 0; k < nleaf; ++k) lref[k] = sref[lsub[k]];
            } else {
                for (k = 0; k < nleaf; ++k) {
                    int px = mbx * 4 + lbx[k], py = mby * 4 + lby[k];
                    lref[k] = cabd_dec_ref_idx(d, p, px, py, num_ref_l0);
                    if (d->overrun)
                        return RIN_MEDIA_H264_DECODE_CORRUPT;
                    h264_store_ref_only(p, px, py, lbw[k], lbh[k],
                                        lref[k]);
                }
            }
        }
        p->mb_kind[mb_idx] = 1;
        for (k = 0; k < nleaf; ++k) {
            int px = mbx * 4 + lbx[k], py = mby * 4 + lby[k];
            int mvpx, mvpy, mvx, mvy, mvd_x, mvd_y;
            if (lref[k] >= num_ref_l0 || p->list_y[lref[k]] == NULL)
                return RIN_MEDIA_H264_DECODE_CORRUPT;
            mvd_x = cabd_dec_mvd(d, p, px, py, 0);
            mvd_y = cabd_dec_mvd(d, p, px, py, 1);
            if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            h264_part_mvp(p, px, py, lbw[k], lbh[k], lref[k], &mvpx,
                          &mvpy);
            mvx = mvpx + mvd_x;
            mvy = mvpy + mvd_y;
            if (mvx < -(1 << 18) || mvx > (1 << 18) ||
                mvy < -(1 << 18) || mvy > (1 << 18))
                return RIN_MEDIA_H264_DECODE_CORRUPT;
            h264_store_part(p, px, py, lbw[k], lbh[k], lref[k], mvx, mvy,
                            mvd_x, mvd_y);
            h264_mc_rect(p, p->list_y[lref[k]], p->list_u[lref[k]],
                         p->list_v[lref[k]], px * 4, py * 4,
                         lbw[k] * 4, lbh[k] * 4, mvx, mvy, pred, pred_u,
                         pred_v);
        }
        cabd_dec_cbp(d, p, mbx, mby, &cbp_luma, &cbp_chroma);
        if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        p->cab_cbp[mb_idx] = (uint8_t)(cbp_luma | (cbp_chroma << 4));
        {
            /* The per-macroblock mvd record keeps the first
             * partition's difference (the partition derivation
             * itself reads the per-block grid). */
            size_t gi = (size_t)(mby * 4) * (size_t)(p->mb_width * 4) +
                        (size_t)(mbx * 4);
            p->cab_mvd[mb_idx * 2] = p->mvd4[gi * 2u];
            p->cab_mvd[mb_idx * 2 + 1] = p->mvd4[gi * 2u + 1u];
        }
        if (cbp_luma != 0 || cbp_chroma != 0) {
            rc = cabd_apply_qp_delta(p, d, mb_idx);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        } else {
            p->mb_qp[mb_idx] = (uint8_t)p->qp;
        }
        p->mb_refpic[mb_idx] = p->list_ids[lref[0]];
        rc = h264_residual_luma_inter_cabac(p, d, mbx, mby, cbp_luma,
                                            pred);
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        return h264_residual_chroma_cabac(p, d, mbx, mby, cbp_chroma, 0,
                                          pred_u, pred_v);
    }
    if (kind == 7) return RIN_MEDIA_H264_DECODE_UNSUPPORTED; /* I_PCM */
    if (kind == 5)
        return h264_decode_mb_intra_cabac(p, d, mbx, mby, 0, 0, 0, 0);
    return h264_decode_mb_intra_cabac(p, d, mbx, mby, 1, i16_mode,
                                      cbp15 ? 15 : 0, cbpc);
}

/* Decode a CABAC I-slice macroblock. */
static int h264_decode_mb_i_cabac(H264Pic* p, H264CabacDec* d, int mbx,
                                  int mby)
{
    int i16_mode = 0, cbp15 = 0, cbpc = 0;
    int kind = cabd_dec_mb_type_i(d, p, mbx, mby, &i16_mode, &cbp15,
                                  &cbpc);
    if (d->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (kind == 2) return RIN_MEDIA_H264_DECODE_UNSUPPORTED; /* I_PCM */
    if (kind == 0)
        return h264_decode_mb_intra_cabac(p, d, mbx, mby, 0, 0, 0, 0);
    return h264_decode_mb_intra_cabac(p, d, mbx, mby, 1, i16_mode,
                                      cbp15 ? 15 : 0, cbpc);
}

/* ------------------------------------------------------------------ */
/* Slice header, decoded picture buffer, and the access-unit
 * driver. */

typedef struct H264Mmco {
    uint32_t op;
    uint32_t a;
} H264Mmco;

typedef struct H264SliceInfo {
    const RinMediaH264SpsV1* sps;
    const RinMediaH264PpsV1* pps;
    int is_idr;
    int nal_ref_idc;
    uint32_t frame_num;
    int is_p;
    int slice_qp;
    int num_ref_l0;
    int disable_deblock;
    int32_t alpha_offset_div2;
    int32_t beta_offset_div2;
    int cabac_init_idc; /* P slices with CABAC; 0 otherwise */
    int idr_long_term;
    int adaptive_marking;
    int mmco_count;
    H264Mmco mmco[16];
} H264SliceInfo;

static int h264_parse_slice_header(RinMediaH264DecoderV1* dec,
                                   H264Bits* b, int nal_type,
                                   int nal_ref_idc, H264SliceInfo* sh)
{
    uint32_t first_mb, slice_type, pps_id;
    const RinMediaH264PpsV1* pps;
    const RinMediaH264SpsV1* sps;
    memset(sh, 0, sizeof(*sh));
    sh->is_idr = nal_type == 5;
    sh->nal_ref_idc = nal_ref_idc;
    first_mb = hb_ue(b);
    slice_type = hb_ue(b);
    pps_id = hb_ue(b);
    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (first_mb != 0u)
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED; /* one slice/picture */
    if (slice_type == 0u || slice_type == 5u) sh->is_p = 1;
    else if (slice_type == 2u || slice_type == 7u) sh->is_p = 0;
    else return RIN_MEDIA_H264_DECODE_UNSUPPORTED; /* B / SP / SI */
    if (pps_id > 255u) return RIN_MEDIA_H264_DECODE_CORRUPT;
    pps = &dec->pps[pps_id];
    if (!pps->valid) return RIN_MEDIA_H264_DECODE_CORRUPT;
    sps = &dec->sps[pps->sps_id];
    if (!sps->valid) return RIN_MEDIA_H264_DECODE_CORRUPT;
    sh->pps = pps;
    sh->sps = sps;
    if (pps->transform_8x8_mode != 0u)
        return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
    sh->frame_num = hb_u(b, (int)sps->log2_max_frame_num);
    if (sh->is_idr) {
        (void)hb_ue(b); /* idr_pic_id */
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    if (sps->pic_order_cnt_type == 0u) {
        (void)hb_u(b, (int)sps->log2_max_pic_order_cnt_lsb);
        if (pps->bottom_field_order_in_frame != 0u)
            (void)hb_se(b);
    } else if (sps->pic_order_cnt_type == 1u) {
        (void)hb_se(b);
        if (pps->bottom_field_order_in_frame != 0u)
            (void)hb_se(b);
    }
    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (pps->redundant_pic_cnt_present != 0u) {
        uint32_t rpc = hb_ue(b);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        if (rpc != 0u)
            return RIN_MEDIA_H264_DECODE_UNSUPPORTED; /* redundant
                                                       * picture */
    }
    sh->num_ref_l0 = (int)pps->num_ref_idx_l0_default_minus1 + 1;
    if (sh->is_p) {
        uint32_t override = hb_u(b, 1);
        if (override != 0u) {
            uint32_t minus1 = hb_ue(b);
            if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            if (minus1 > 31u) return RIN_MEDIA_H264_DECODE_CORRUPT;
            sh->num_ref_l0 = (int)minus1 + 1;
        }
        {
            uint32_t reord = hb_u(b, 1);
            if (reord != 0u) {
                for (;;) {
                    uint32_t cmd = hb_ue(b);
                    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
                    if (cmd == 3u) break;
                    return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
                }
            }
        }
        if (pps->weighted_pred_flag != 0u)
            return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
    }
    if (sh->is_idr) {
        (void)hb_u(b, 1); /* no_output_of_prior_pics_flag */
        sh->idr_long_term = (int)hb_u(b, 1);
    } else if (nal_ref_idc != 0) {
        sh->adaptive_marking = (int)hb_u(b, 1);
        if (sh->adaptive_marking) {
            for (;;) {
                uint32_t op = hb_ue(b);
                H264Mmco* m;
                if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
                if (op == 0u) break;
                if (op == 3u || op == 4u || op == 6u)
                    return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
                if (op > 6u) return RIN_MEDIA_H264_DECODE_CORRUPT;
                if (sh->mmco_count >= 16)
                    return RIN_MEDIA_H264_DECODE_CORRUPT;
                m = &sh->mmco[sh->mmco_count++];
                m->op = op;
                m->a = 0;
                if (op == 1u || op == 3u) m->a = hb_ue(b);
                else if (op == 2u) m->a = hb_ue(b);
                else if (op == 4u) m->a = hb_ue(b);
                else if (op == 6u) m->a = hb_ue(b);
                if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            }
        }
    }
    if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (pps->cabac != 0u && sh->is_p) {
        /* cabac_init_idc sits between dec_ref_pic_marking and
         * slice_qp_delta for non-I CABAC slices (clause 7.3.3). */
        uint32_t idc = hb_ue(b);
        if (b->overrun || idc > 2u) return RIN_MEDIA_H264_DECODE_CORRUPT;
        sh->cabac_init_idc = (int)idc;
    }
    {
        int32_t delta = hb_se(b);
        int qp;
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        qp = 26 + pps->pic_init_qp_minus26 + (int)delta;
        if (qp < 0 || qp > 51) return RIN_MEDIA_H264_DECODE_CORRUPT;
        sh->slice_qp = qp;
    }
    if (pps->deblocking_control_present != 0u) {
        uint32_t idc = hb_ue(b);
        if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
        if (idc > 2u) return RIN_MEDIA_H264_DECODE_CORRUPT;
        sh->disable_deblock = idc == 1u;
        if (idc != 1u) {
            sh->alpha_offset_div2 = hb_se(b);
            sh->beta_offset_div2 = hb_se(b);
            if (b->overrun) return RIN_MEDIA_H264_DECODE_CORRUPT;
            if (sh->alpha_offset_div2 < -6 || sh->alpha_offset_div2 > 6 ||
                sh->beta_offset_div2 < -6 || sh->beta_offset_div2 > 6)
                return RIN_MEDIA_H264_DECODE_CORRUPT;
        }
    }
    return RIN_MEDIA_H264_DECODE_OK;
}

static void h264_flush_refs(RinMediaH264DecoderV1* dec,
                            const H264Layout* layout)
{
    H264SlotMeta* slots = h264_slots(dec, layout);
    uint32_t i;
    for (i = 0; i < dec->max_ref_frames + 1u; ++i) {
        slots[i].flags = 0;
        slots[i].longterm_idx = -1;
    }
}

static int h264_stored_count(H264SlotMeta* slots, uint32_t count)
{
    int n = 0;
    uint32_t i;
    for (i = 0; i < count; ++i)
        if ((slots[i].flags & 1u) != 0u) n++;
    return n;
}

static int h264_free_slot(H264SlotMeta* slots, uint32_t count)
{
    uint32_t i;
    for (i = 0; i < count; ++i)
        if ((slots[i].flags & 1u) == 0u) return (int)i;
    return -1;
}

/* Evict the oldest short-term reference (lowest picture_id). */
static void h264_evict_oldest_short(H264SlotMeta* slots, uint32_t count)
{
    int best = -1;
    uint32_t i;
    for (i = 0; i < count; ++i) {
        if ((slots[i].flags & 1u) != 0u && (slots[i].flags & 2u) == 0u) {
            if (best < 0 ||
                slots[i].picture_id < slots[best].picture_id)
                best = (int)i;
        }
    }
    if (best >= 0) slots[best].flags = 0;
}

/* Insert a "non-existing" frame (grey picture) for a frame_num
 * gap, applying sliding-window eviction against the SPS limit. */
static void h264_insert_nonexisting(RinMediaH264DecoderV1* dec,
                                    const H264Layout* layout,
                                    const RinMediaH264SpsV1* sps,
                                    uint32_t frame_num)
{
    H264SlotMeta* slots = h264_slots(dec, layout);
    int idx;
    uint8_t* base;
    while (h264_stored_count(slots, dec->max_ref_frames + 1u) >=
               (int)sps->max_num_ref_frames &&
           h264_stored_count(slots, dec->max_ref_frames + 1u) > 0) {
        int before = h264_stored_count(slots, dec->max_ref_frames + 1u);
        h264_evict_oldest_short(slots, dec->max_ref_frames + 1u);
        if (h264_stored_count(slots, dec->max_ref_frames + 1u) == before)
            break;
    }
    idx = h264_free_slot(slots, dec->max_ref_frames + 1u);
    if (idx < 0) return;
    base = h264_frame_ptr(dec, layout, (uint32_t)idx);
    memset(base, 128, layout->frame_bytes);
    slots[idx].frame_num = frame_num;
    slots[idx].picture_id = ++dec->picture_id;
    slots[idx].flags = 1u | 4u;
    slots[idx].longterm_idx = -1;
}

/* Pick L0[0]: the short-term reference with the largest PicNum
 * (relative to the current frame_num), else the long-term
 * reference with the smallest index. Returns the slot or -1. */
static int h264_pick_ref(H264SlotMeta* slots, uint32_t count,
                         uint32_t cur_frame_num, uint32_t max_frame_num)
{
    int best = -1;
    int32_t best_picnum = -1;
    uint32_t i;
    for (i = 0; i < count; ++i) {
        int32_t picnum;
        if ((slots[i].flags & 1u) == 0u || (slots[i].flags & 2u) != 0u)
            continue;
        picnum = (int32_t)slots[i].frame_num;
        if ((uint32_t)picnum > cur_frame_num)
            picnum -= (int32_t)max_frame_num;
        if (best < 0 || picnum > best_picnum ||
            (picnum == best_picnum &&
             slots[i].picture_id > slots[best].picture_id)) {
            best = (int)i;
            best_picnum = picnum;
        }
    }
    if (best >= 0) return best;
    for (i = 0; i < count; ++i) {
        if ((slots[i].flags & 1u) != 0u && (slots[i].flags & 2u) != 0u) {
            if (best < 0 ||
                slots[i].longterm_idx < slots[best].longterm_idx)
                best = (int)i;
        }
    }
    return best;
}

static void h264_apply_marking(RinMediaH264DecoderV1* dec,
                               const H264Layout* layout,
                               const H264SliceInfo* sh, int cur_slot)
{
    H264SlotMeta* slots = h264_slots(dec, layout);
    uint32_t max_fn = 1u << sh->sps->log2_max_frame_num;
    int i;
    if (sh->is_idr) {
        uint32_t keep_id = slots[cur_slot].picture_id;
        (void)keep_id;
        for (i = 0; i < (int)(dec->max_ref_frames + 1u); ++i)
            if (i != cur_slot) slots[i].flags = 0;
        if (sh->idr_long_term) {
            slots[cur_slot].flags = 1u | 2u;
            slots[cur_slot].longterm_idx = 0;
        } else {
            slots[cur_slot].flags = 1u;
            slots[cur_slot].longterm_idx = -1;
        }
        return;
    }
    if (sh->adaptive_marking) {
        for (i = 0; i < sh->mmco_count; ++i) {
            uint32_t op = sh->mmco[i].op;
            uint32_t a = sh->mmco[i].a;
            uint32_t j;
            if (op == 5u) {
                for (j = 0; j < dec->max_ref_frames + 1u; ++j)
                    if ((int)j != cur_slot) slots[j].flags = 0;
            } else if (op == 1u) {
                int32_t target = (int32_t)sh->frame_num - (int32_t)(a + 1u);
                for (j = 0; j < dec->max_ref_frames + 1u; ++j) {
                    int32_t picnum;
                    if ((int)j == cur_slot) continue;
                    if ((slots[j].flags & 1u) == 0u ||
                        (slots[j].flags & 2u) != 0u)
                        continue;
                    picnum = (int32_t)slots[j].frame_num;
                    if ((uint32_t)picnum > sh->frame_num)
                        picnum -= (int32_t)max_fn;
                    if (picnum == target) slots[j].flags = 0;
                }
            } else if (op == 2u) {
                for (j = 0; j < dec->max_ref_frames + 1u; ++j) {
                    if ((int)j == cur_slot) continue;
                    if ((slots[j].flags & 1u) != 0u &&
                        (slots[j].flags & 2u) != 0u &&
                        slots[j].longterm_idx == (int32_t)a)
                        slots[j].flags = 0;
                }
            }
        }
        slots[cur_slot].flags = 1u;
        slots[cur_slot].longterm_idx = -1;
        return;
    }
    /* Sliding window: make room against the SPS reference limit. */
    while (h264_stored_count(slots, dec->max_ref_frames + 1u) >=
           (int)sh->sps->max_num_ref_frames) {
        int before = h264_stored_count(slots, dec->max_ref_frames + 1u);
        h264_evict_oldest_short(slots, dec->max_ref_frames + 1u);
        if (h264_stored_count(slots, dec->max_ref_frames + 1u) == before)
            break;
    }
    slots[cur_slot].flags = 1u;
    slots[cur_slot].longterm_idx = -1;
}

/* ------------------------------------------------------------------ */
/* Deblocking (ITU-T H.264 8.7), applied as a post-pass over the
 * completed picture in macroblock raster order: for each
 * macroblock, its vertical edges (left boundary first) then its
 * horizontal edges, exactly the standard's order, so samples
 * filtered by an earlier edge feed later ones identically.
 * Boundary strengths follow 8.7.2.1; the chroma edges of a 4:2:0
 * picture use the same per-segment strengths as the corresponding
 * luma edge with chroma QPs, as the standard prescribes for the
 * coupled luma/chroma edge grid. The sample arithmetic is the
 * standard's filtering process (8.7.2.3 / 8.7.2.4). */

static int h264_bs_segment(const H264Pic* p, int pgx, int pgy, int qgx,
                           int qgy, int mb_edge)
{
    const int gw = p->mb_width * 4;
    int pm = (pgy / 4) * p->mb_width + pgx / 4;
    int qm = (qgy / 4) * p->mb_width + qgx / 4;
    int pmvx, pmvy, qmvx, qmvy;
    if (p->mb_kind[pm] == 0u || p->mb_kind[qm] == 0u)
        return mb_edge ? 4 : 3;
    if (p->nz_luma[pgy * gw + pgx] != 0u ||
        p->nz_luma[qgy * gw + qgx] != 0u)
        return 2;
    {
        /* The reference comparison is per 4x4 block (clause
         * 8.7.2.1 compares the two blocks' own reference
         * pictures): resolve each block's list index through
         * this picture's list to a picture id. For the original
         * subset every inter block has index 0 and this is the
         * per-macroblock comparison it replaces. */
        int pr = p->ref4[pgy * gw + pgx];
        int qr = p->ref4[qgy * gw + qgx];
        int32_t pid = pr < 0 ? -1 : p->list_ids[pr];
        int32_t qid = qr < 0 ? -1 : p->list_ids[qr];
        if (pid != qid) return 1;
    }
    pmvx = p->mv[(pgy * gw + pgx) * 2];
    pmvy = p->mv[(pgy * gw + pgx) * 2 + 1];
    qmvx = p->mv[(qgy * gw + qgx) * 2];
    qmvy = p->mv[(qgy * gw + qgx) * 2 + 1];
    if (pmvx - qmvx >= 4 || qmvx - pmvx >= 4 || pmvy - qmvy >= 4 ||
        qmvy - pmvy >= 4)
        return 1;
    return 0;
}

/* Filter one line of 8 samples across an edge:
 * s = {p3, p2, p1, p0, q0, q1, q2, q3}. */
static void h264_filter_line(int s[8], int alpha, int beta, int tc,
                             int bs, int is_chroma)
{
    int p3 = s[0], p2 = s[1], p1 = s[2], p0 = s[3];
    int q0 = s[4], q1 = s[5], q2 = s[6], q3 = s[7];
    int d_p0q0 = p0 - q0, d_p1p0 = p1 - p0, d_q1q0 = q1 - q0;
    if (d_p0q0 < 0) d_p0q0 = -d_p0q0;
    if (d_p1p0 < 0) d_p1p0 = -d_p1p0;
    if (d_q1q0 < 0) d_q1q0 = -d_q1q0;
    if (d_p0q0 >= alpha || d_p1p0 >= beta || d_q1q0 >= beta) return;
    if (bs == 4) {
        if (!is_chroma && d_p0q0 < ((alpha >> 2) + 2)) {
            int d_p2p0 = p2 - p0, d_q2q0 = q2 - q0;
            if (d_p2p0 < 0) d_p2p0 = -d_p2p0;
            if (d_q2q0 < 0) d_q2q0 = -d_q2q0;
            if (d_p2p0 < beta) {
                s[3] = (p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3;
                s[2] = (p2 + p1 + p0 + q0 + 2) >> 2;
                s[1] = (2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3;
            } else {
                s[3] = (2 * p1 + p0 + q1 + 2) >> 2;
            }
            if (d_q2q0 < beta) {
                s[4] = (p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3;
                s[5] = (p0 + q0 + q1 + q2 + 2) >> 2;
                s[6] = (2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3;
            } else {
                s[4] = (2 * q1 + q0 + p1 + 2) >> 2;
            }
        } else {
            s[3] = (2 * p1 + p0 + q1 + 2) >> 2;
            s[4] = (2 * q1 + q0 + p1 + 2) >> 2;
        }
        return;
    }
    if (!is_chroma) {
        int tc_orig = tc, tc_run = tc;
        int d_p2p0 = p2 - p0, d_q2q0 = q2 - q0;
        if (d_p2p0 < 0) d_p2p0 = -d_p2p0;
        if (d_q2q0 < 0) d_q2q0 = -d_q2q0;
        if (d_p2p0 < beta) {
            if (tc_orig != 0)
                s[2] = p1 + h264_clip3(-tc_orig, tc_orig,
                                       (((p2 + ((p0 + q0 + 1) >> 1)) >> 1) -
                                        p1));
            tc_run++;
        }
        if (d_q2q0 < beta) {
            if (tc_orig != 0)
                s[5] = q1 + h264_clip3(-tc_orig, tc_orig,
                                       (((q2 + ((p0 + q0 + 1) >> 1)) >> 1) -
                                        q1));
            tc_run++;
        }
        {
            int delta = h264_clip3(-tc_run, tc_run,
                                   (((q0 - p0) * 4 + (p1 - q1) + 4) >> 3));
            s[3] = h264_clip_u8(p0 + delta);
            s[4] = h264_clip_u8(q0 - delta);
        }
    } else {
        int delta = h264_clip3(-tc, tc,
                               (((q0 - p0) * 4 + (p1 - q1) + 4) >> 3));
        s[3] = h264_clip_u8(p0 + delta);
        s[4] = h264_clip_u8(q0 - delta);
    }
}

static void h264_filter_v_luma(H264Pic* p, int x, int y0, int alpha,
                               int beta, int index_a, int bs)
{
    int s[8], r, k;
    if (bs == 0) return;
    for (r = 0; r < 4; ++r) {
        uint8_t* row = &p->cur_y[(y0 + r) * p->stride + x];
        for (k = 0; k < 8; ++k) s[k] = row[k - 4];
        h264_filter_line(s, alpha, beta,
                         bs < 4 ? h264_tc0[index_a][bs - 1] : 0, bs, 0);
        for (k = 0; k < 8; ++k) row[k - 4] = (uint8_t)s[k];
    }
}

static void h264_filter_h_luma(H264Pic* p, int y, int x0, int alpha,
                               int beta, int index_a, int bs)
{
    int s[8], c, k;
    if (bs == 0) return;
    for (c = 0; c < 4; ++c) {
        for (k = 0; k < 8; ++k)
            s[k] = p->cur_y[(y + k - 4) * p->stride + x0 + c];
        h264_filter_line(s, alpha, beta,
                         bs < 4 ? h264_tc0[index_a][bs - 1] : 0, bs, 0);
        for (k = 0; k < 8; ++k)
            p->cur_y[(y + k - 4) * p->stride + x0 + c] = (uint8_t)s[k];
    }
}

static void h264_filter_v_chroma(H264Pic* p, int comp, int x, int y0,
                                 int alpha, int beta, int index_a, int bs)
{
    uint8_t* plane = comp == 0 ? p->cur_u : p->cur_v;
    int s[8], r, k;
    if (bs == 0) return;
    for (r = 0; r < 2; ++r) {
        uint8_t* row = &plane[(y0 + r) * p->cstride + x];
        for (k = 0; k < 8; ++k) s[k] = row[k - 4];
        h264_filter_line(s, alpha, beta,
                         bs < 4 ? h264_tc0[index_a][bs - 1] + 1 : 0, bs,
                         1);
        for (k = 0; k < 8; ++k) row[k - 4] = (uint8_t)s[k];
    }
}

static void h264_filter_h_chroma(H264Pic* p, int comp, int y, int x0,
                                 int alpha, int beta, int index_a, int bs)
{
    uint8_t* plane = comp == 0 ? p->cur_u : p->cur_v;
    int s[8], c, k;
    if (bs == 0) return;
    for (c = 0; c < 2; ++c) {
        for (k = 0; k < 8; ++k)
            s[k] = plane[(y + k - 4) * p->cstride + x0 + c];
        h264_filter_line(s, alpha, beta,
                         bs < 4 ? h264_tc0[index_a][bs - 1] + 1 : 0, bs,
                         1);
        for (k = 0; k < 8; ++k)
            plane[(y + k - 4) * p->cstride + x0 + c] = (uint8_t)s[k];
    }
}

static void h264_deblock_picture(H264Pic* p, const H264SliceInfo* sh)
{
    const int off_a = sh->alpha_offset_div2 * 2;
    const int off_b = sh->beta_offset_div2 * 2;
    int mbx, mby, e, seg, comp;
    for (mby = 0; mby < p->mb_height; ++mby) {
        for (mbx = 0; mbx < p->mb_width; ++mbx) {
            int cur = mby * p->mb_width + mbx;
            int qp_cur = p->mb_qp[cur];
            /* Vertical edges. */
            for (e = 0; e < 4; ++e) {
                int x = mbx * 16 + e * 4;
                int mb_edge = e == 0;
                int qp_edge, index_a, index_b, alpha, beta;
                int bs[4];
                if (x == 0) continue;
                qp_edge = mb_edge
                              ? (p->mb_qp[cur - 1] + qp_cur + 1) >> 1
                              : qp_cur;
                index_a = h264_clip3(0, 51, qp_edge + off_a);
                index_b = h264_clip3(0, 51, qp_edge + off_b);
                alpha = h264_alpha[index_a];
                beta = h264_beta[index_b];
                for (seg = 0; seg < 4; ++seg) {
                    int gy = mby * 4 + seg;
                    bs[seg] = h264_bs_segment(p, x / 4 - 1, gy, x / 4,
                                              gy, mb_edge);
                    if (alpha != 0 && beta != 0)
                        h264_filter_v_luma(p, x, mby * 16 + seg * 4,
                                           alpha, beta, index_a,
                                           bs[seg]);
                }
                if ((e & 1) == 0) {
                    int cx = mbx * 8 + e * 2;
                    for (comp = 0; comp < 2; ++comp) {
                        int qpc_edge = mb_edge
                            ? (h264_chroma_qp_of(p, p->mb_qp[cur - 1],
                                                 comp) +
                               h264_chroma_qp_of(p, qp_cur, comp) + 1) >>
                                  1
                            : h264_chroma_qp_of(p, qp_cur, comp);
                        int ia = h264_clip3(0, 51, qpc_edge + off_a);
                        int ib = h264_clip3(0, 51, qpc_edge + off_b);
                        int al = h264_alpha[ia], be = h264_beta[ib];
                        if (al == 0 || be == 0) continue;
                        for (seg = 0; seg < 4; ++seg)
                            h264_filter_v_chroma(p, comp, cx,
                                                 mby * 8 + seg * 2, al,
                                                 be, ia, bs[seg]);
                    }
                }
            }
            /* Horizontal edges. */
            for (e = 0; e < 4; ++e) {
                int y = mby * 16 + e * 4;
                int mb_edge = e == 0;
                int qp_edge, index_a, index_b, alpha, beta;
                int bs[4];
                if (y == 0) continue;
                qp_edge = mb_edge
                              ? (p->mb_qp[cur - p->mb_width] + qp_cur + 1) >>
                                    1
                              : qp_cur;
                index_a = h264_clip3(0, 51, qp_edge + off_a);
                index_b = h264_clip3(0, 51, qp_edge + off_b);
                alpha = h264_alpha[index_a];
                beta = h264_beta[index_b];
                for (seg = 0; seg < 4; ++seg) {
                    int gx = mbx * 4 + seg;
                    bs[seg] = h264_bs_segment(p, gx, y / 4 - 1, gx,
                                              y / 4, mb_edge);
                    if (alpha != 0 && beta != 0)
                        h264_filter_h_luma(p, y, mbx * 16 + seg * 4,
                                           alpha, beta, index_a,
                                           bs[seg]);
                }
                if ((e & 1) == 0) {
                    int cy = mby * 8 + e * 2;
                    for (comp = 0; comp < 2; ++comp) {
                        int qpc_edge = mb_edge
                            ? (h264_chroma_qp_of(
                                   p, p->mb_qp[cur - p->mb_width],
                                   comp) +
                               h264_chroma_qp_of(p, qp_cur, comp) + 1) >>
                                  1
                            : h264_chroma_qp_of(p, qp_cur, comp);
                        int ia = h264_clip3(0, 51, qpc_edge + off_a);
                        int ib = h264_clip3(0, 51, qpc_edge + off_b);
                        int al = h264_alpha[ia], be = h264_beta[ib];
                        if (al == 0 || be == 0) continue;
                        for (seg = 0; seg < 4; ++seg)
                            h264_filter_h_chroma(p, comp, cy,
                                                 mbx * 8 + seg * 2, al,
                                                 be, ia, bs[seg]);
                    }
                }
            }
        }
    }
}

static void h264_deblock_picture(H264Pic* p, const H264SliceInfo* sh);

static int h264_decode_picture(RinMediaH264DecoderV1* dec, H264Bits* b,
                               const H264SliceInfo* sh, uint8_t* out,
                               RinMediaH264DecodedFrameV1* frame)
{
    H264Layout layout;
    H264SlotMeta* slots;
    H264Pic pic;
    const RinMediaH264SpsV1* sps = sh->sps;
    uint32_t max_fn = 1u << sps->log2_max_frame_num;
    int cur_slot, ref_slot = -1, rc = RIN_MEDIA_H264_DECODE_OK;
    int mbx, mby;
    h264_layout_compute(dec->max_width, dec->max_height,
                        dec->max_ref_frames, &layout);
    slots = h264_slots(dec, &layout);
    if (dec->active_sps != (int32_t)sps->sps_id ||
        dec->coded_width != sps->coded_width ||
        dec->coded_height != sps->coded_height) {
        h264_flush_refs(dec, &layout);
        dec->have_prev_ref = 0;
        dec->active_sps = (int32_t)sps->sps_id;
        dec->coded_width = sps->coded_width;
        dec->coded_height = sps->coded_height;
        dec->mb_width = sps->mb_width;
        dec->mb_height = sps->mb_height;
        dec->max_frame_num = max_fn;
    }
    if (dec->refs_broken && !sh->is_idr)
        return RIN_MEDIA_H264_DECODE_CORRUPT;
    if (sh->is_idr) {
        h264_flush_refs(dec, &layout);
        dec->have_prev_ref = 0;
    } else if (dec->have_prev_ref) {
        uint32_t expected =
            (dec->prev_ref_frame_num + 1u) % max_fn;
        if (sh->frame_num == dec->prev_ref_frame_num)
            return RIN_MEDIA_H264_DECODE_CORRUPT;
        if (sh->frame_num != expected) {
            uint32_t gap, g;
            if (sps->gaps_in_frame_num_allowed == 0u)
                return RIN_MEDIA_H264_DECODE_CORRUPT;
            gap = (sh->frame_num + max_fn - expected) % max_fn;
            if (gap == 0u || gap > 64u)
                return RIN_MEDIA_H264_DECODE_CORRUPT;
            for (g = 0; g < gap; ++g)
                h264_insert_nonexisting(dec, &layout, sps,
                                        (expected + g) % max_fn);
        }
    }
    if (sh->is_p) {
        ref_slot = h264_pick_ref(slots, dec->max_ref_frames + 1u,
                                 sh->frame_num, max_fn);
        if (ref_slot < 0) return RIN_MEDIA_H264_DECODE_CORRUPT;
    }
    cur_slot = h264_free_slot(slots, dec->max_ref_frames + 1u);
    if (cur_slot < 0) return RIN_MEDIA_H264_DECODE_LIMIT;
    memset((uint8_t*)dec->scratch + layout.mb_kind_off, 0,
           layout.max_mb);
    memset((uint8_t*)dec->scratch + layout.mb_qp_off, 0, layout.max_mb);
    memset((uint8_t*)dec->scratch + layout.mb_refpic_off, 0xff,
           layout.max_mb * sizeof(int32_t));
    memset((uint8_t*)dec->scratch + layout.mv_off, 0,
           layout.max_blk * 2u * sizeof(int16_t));
    memset((uint8_t*)dec->scratch + layout.nz_luma_off, 0,
           layout.max_blk);
    memset((uint8_t*)dec->scratch + layout.nz_chroma_off, 0,
           2u * layout.max_cblk);
    memset((uint8_t*)dec->scratch + layout.i4_modes_off, 0xff,
           layout.max_blk);
    memset((uint8_t*)dec->scratch + layout.cab_cbp_off, 0,
           layout.max_mb);
    memset((uint8_t*)dec->scratch + layout.cab_flags_off, 0,
           layout.max_mb);
    memset((uint8_t*)dec->scratch + layout.cab_cmode_off, 0,
           layout.max_mb);
    memset((uint8_t*)dec->scratch + layout.cab_qpdelta_off, 0,
           layout.max_mb);
    memset((uint8_t*)dec->scratch + layout.cab_mvd_off, 0,
           layout.max_mb * 2u * sizeof(int16_t));
    memset((uint8_t*)dec->scratch + layout.ref4_off, 0xff,
           layout.max_blk);
    memset((uint8_t*)dec->scratch + layout.mvd4_off, 0,
           layout.max_blk * 2u * sizeof(int16_t));
    memset(&pic, 0, sizeof(pic));
    pic.dec = dec;
    pic.sps = sps;
    pic.pps = sh->pps;
    pic.stride = (int)dec->max_width;
    pic.cstride = (int)dec->max_width / 2;
    pic.mb_width = (int)sps->mb_width;
    pic.mb_height = (int)sps->mb_height;
    {
        size_t y_bytes = (size_t)dec->max_width * dec->max_height;
        pic.cur_y = h264_frame_ptr(dec, &layout, (uint32_t)cur_slot);
        pic.cur_u = pic.cur_y + y_bytes;
        pic.cur_v = pic.cur_u + y_bytes / 4u;
        if (ref_slot >= 0) {
            pic.ref_y = h264_frame_ptr(dec, &layout,
                                       (uint32_t)ref_slot);
            pic.ref_u = pic.ref_y + y_bytes;
            pic.ref_v = pic.ref_u + y_bytes / 4u;
        }
    }
    if (ref_slot >= 0) {
        pic.ref_pic_id = (int32_t)slots[ref_slot].picture_id;
    } else {
        pic.ref_pic_id = -1;
    }
    pic.mb_kind = (uint8_t*)dec->scratch + layout.mb_kind_off;
    pic.mb_qp = (uint8_t*)dec->scratch + layout.mb_qp_off;
    pic.mb_refpic = (int32_t*)((uint8_t*)dec->scratch +
                               layout.mb_refpic_off);
    pic.mv = (int16_t*)((uint8_t*)dec->scratch + layout.mv_off);
    pic.nz_luma = (uint8_t*)dec->scratch + layout.nz_luma_off;
    pic.nz_chroma = (uint8_t*)dec->scratch + layout.nz_chroma_off;
    pic.i4_modes = (uint8_t*)dec->scratch + layout.i4_modes_off;
    pic.cab_cbp = (uint8_t*)dec->scratch + layout.cab_cbp_off;
    pic.cab_flags = (uint8_t*)dec->scratch + layout.cab_flags_off;
    pic.cab_cmode = (uint8_t*)dec->scratch + layout.cab_cmode_off;
    pic.cab_qpdelta = (int8_t*)dec->scratch + layout.cab_qpdelta_off;
    pic.cab_mvd = (int16_t*)((uint8_t*)dec->scratch + layout.cab_mvd_off);
    pic.ref4 = (int8_t*)dec->scratch + layout.ref4_off;
    pic.mvd4 = (int16_t*)((uint8_t*)dec->scratch + layout.mvd4_off);
    pic.qp = sh->slice_qp;
    if (sh->is_p) {
        /* Default list 0 (clause 8.2.4.2, no reordering in this
         * subset): short-term pictures by descending PicNum
         * (the h264_pick_ref ordering, so entry 0 is the slot
         * already chosen as ref_slot), then long-term pictures
         * by ascending index. Entries beyond the stored pictures
         * stay NULL: a ref_idx selecting one is corruption. */
        int order[17];
        int nstored = 0, i, j;
        size_t y_bytes = (size_t)dec->max_width * dec->max_height;
        for (i = 0; i < (int)(dec->max_ref_frames + 1u); ++i) {
            if ((slots[i].flags & H264_SLOT_USED) == 0u) continue;
            if ((slots[i].flags & H264_SLOT_LONGTERM) != 0u) continue;
            order[nstored++] = i;
        }
        for (i = 0; i < nstored; ++i)
            for (j = i + 1; j < nstored; ++j) {
                int32_t pi = (int32_t)slots[order[i]].frame_num;
                int32_t pj = (int32_t)slots[order[j]].frame_num;
                if ((uint32_t)pi > sh->frame_num)
                    pi -= (int32_t)max_fn;
                if ((uint32_t)pj > sh->frame_num)
                    pj -= (int32_t)max_fn;
                if (pj > pi || (pj == pi && slots[order[j]].picture_id >
                                                slots[order[i]].picture_id)) {
                    int t = order[i];
                    order[i] = order[j];
                    order[j] = t;
                }
            }
        {
            int lt[17], nlt = 0;
            for (i = 0; i < (int)(dec->max_ref_frames + 1u); ++i) {
                if ((slots[i].flags & H264_SLOT_USED) == 0u) continue;
                if ((slots[i].flags & H264_SLOT_LONGTERM) == 0u) continue;
                lt[nlt++] = i;
            }
            for (i = 0; i < nlt; ++i)
                for (j = i + 1; j < nlt; ++j)
                    if (slots[lt[j]].longterm_idx <
                        slots[lt[i]].longterm_idx) {
                        int t = lt[i];
                        lt[i] = lt[j];
                        lt[j] = t;
                    }
            for (i = 0; i < nlt; ++i) order[nstored++] = lt[i];
        }
        pic.num_ref_l0 = sh->num_ref_l0;
        for (i = 0; i < sh->num_ref_l0 && i < 16; ++i) {
            if (i < nstored) {
                const uint8_t* base =
                    h264_frame_ptr(dec, &layout, (uint32_t)order[i]);
                pic.list_y[i] = base;
                pic.list_u[i] = base + y_bytes;
                pic.list_v[i] = base + y_bytes + y_bytes / 4u;
                pic.list_ids[i] = (int32_t)slots[order[i]].picture_id;
            } else {
                pic.list_ids[i] = -1;
            }
        }
    }
    if (sh->pps->cabac != 0u) {
        /* CABAC slice data: mb_skip_flag (P slices) replaces
         * mb_skip_run, and end_of_slice_flag is read after every
         * macroblock; the flag must be set exactly at the last
         * macroblock of the picture (this decoder accepts one
         * slice per picture). */
        H264CabacDec cd;
        int total_mbs = pic.mb_width * pic.mb_height;
        int addr;
        cabd_init_slice(&cd, b, sh->is_p, sh->cabac_init_idc,
                        sh->slice_qp, pic.mb_width, pic.mb_height);
        for (addr = 0; addr < total_mbs && rc == RIN_MEDIA_H264_DECODE_OK;
             ++addr) {
            int eos;
            mbx = addr % pic.mb_width;
            mby = addr / pic.mb_width;
            if (sh->is_p &&
                cabd_dec_skip_flag(&cd, &pic, mbx, mby) != 0) {
                pic.cab_flags[addr] |= H264_DCAB_FLAG_SKIP;
                rc = h264_decode_mb_skip(&pic, mbx, mby);
            } else if (sh->is_p) {
                rc = h264_decode_mb_p_cabac(&pic, &cd, mbx, mby,
                                            sh->num_ref_l0);
            } else {
                rc = h264_decode_mb_i_cabac(&pic, &cd, mbx, mby);
            }
            if (rc != RIN_MEDIA_H264_DECODE_OK) break;
            if (cd.overrun) {
                rc = RIN_MEDIA_H264_DECODE_CORRUPT;
                break;
            }
            eos = cabd_terminate(&cd);
            if (cd.overrun ||
                eos != (addr == total_mbs - 1 ? 1 : 0)) {
                rc = RIN_MEDIA_H264_DECODE_CORRUPT;
                break;
            }
        }
        if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    } else {
        int total_mbs = pic.mb_width * pic.mb_height;
        int addr = 0;
        /* mb_skip_run counts the skipped macroblocks that precede
         * the next coded macroblock (ITU-T H.264 7.3.4); a final
         * run may also close the picture. */
        while (addr < total_mbs) {
            if (sh->is_p) {
                uint32_t run = hb_ue(b);
                uint32_t k;
                if (b->overrun ||
                    run > (uint32_t)(total_mbs - addr)) {
                    rc = RIN_MEDIA_H264_DECODE_CORRUPT;
                    break;
                }
                for (k = 0; k < run; ++k, ++addr) {
                    mbx = addr % pic.mb_width;
                    mby = addr / pic.mb_width;
                    rc = h264_decode_mb_skip(&pic, mbx, mby);
                    if (rc != RIN_MEDIA_H264_DECODE_OK) break;
                }
                if (rc != RIN_MEDIA_H264_DECODE_OK) break;
                if (addr >= total_mbs) break;
            }
            mbx = addr % pic.mb_width;
            mby = addr / pic.mb_width;
            if (sh->is_p)
                rc = h264_decode_mb_p(&pic, b, mbx, mby,
                                      sh->num_ref_l0);
            else
                rc = h264_decode_mb_i(&pic, b, mbx, mby);
            ++addr;
            if (rc != RIN_MEDIA_H264_DECODE_OK) break;
        }
    }
    if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
    if (!sh->disable_deblock) h264_deblock_picture(&pic, sh);
    /* Copy the visible (cropped) picture out as packed I420. */
    {
        uint32_t vw = sps->visible_width, vh = sps->visible_height;
        uint32_t ox = sps->crop_left * 2u, oy = sps->crop_top * 2u;
        uint8_t* dst = out;
        uint32_t y;
        for (y = 0; y < vh; ++y) {
            memcpy(dst, pic.cur_y + (oy + y) * (uint32_t)pic.stride + ox,
                   vw);
            dst += vw;
        }
        for (y = 0; y < vh / 2u; ++y) {
            memcpy(dst,
                   pic.cur_u + (oy / 2u + y) * (uint32_t)pic.cstride +
                       ox / 2u,
                   vw / 2u);
            dst += vw / 2u;
        }
        for (y = 0; y < vh / 2u; ++y) {
            memcpy(dst,
                   pic.cur_v + (oy / 2u + y) * (uint32_t)pic.cstride +
                       ox / 2u,
                   vw / 2u);
            dst += vw / 2u;
        }
    }
    slots[cur_slot].frame_num = sh->frame_num;
    slots[cur_slot].picture_id = ++dec->picture_id;
    if (sh->nal_ref_idc != 0) {
        h264_apply_marking(dec, &layout, sh, cur_slot);
        dec->prev_ref_frame_num = sh->frame_num;
        dec->have_prev_ref = 1;
    } else {
        slots[cur_slot].flags = 0;
    }
    dec->refs_broken = 0;
    frame->picture_present = 1;
    frame->width = sps->visible_width;
    frame->height = sps->visible_height;
    frame->coded_width = sps->coded_width;
    frame->coded_height = sps->coded_height;
    frame->keyframe = sh->is_idr ? 1 : 0;
    frame->frame_num = sh->frame_num;
    frame->frame_bytes = sps->visible_width * sps->visible_height * 3u / 2u;
    return RIN_MEDIA_H264_DECODE_OK;
}

/* Find the next Annex B NAL unit in [from, size). On success
 * *start / *end delimit the NAL (header byte included, trailing
 * zero bytes trimmed) and *next is where to resume scanning. */
static int h264_next_nal(const uint8_t* data, uint32_t size,
                         uint32_t from, uint32_t* start, uint32_t* end,
                         uint32_t* next)
{
    uint32_t i = from, j;
    while (i + 2u < size) {
        if (data[i] == 0u && data[i + 1u] == 0u && data[i + 2u] == 1u)
            break;
        i++;
    }
    if (i + 2u >= size) return 0;
    *start = i + 3u;
    j = *start;
    while (j + 2u < size) {
        if (data[j] == 0u && data[j + 1u] == 0u && data[j + 2u] == 1u)
            break;
        j++;
    }
    if (j + 2u >= size) {
        *end = size;
        *next = size;
    } else {
        *end = j;
        *next = j;
    }
    while (*end > *start && data[*end - 1u] == 0u) (*end)--;
    return 1;
}

int rin_media_h264_decode_access_unit(
    RinMediaH264DecoderV1* decoder, const uint8_t* data, size_t size,
    uint8_t* output, size_t output_capacity,
    RinMediaH264DecodedFrameV1* frame, size_t frame_size)
{
    uint32_t total, pos = 0, start, end, next;
    uint32_t slice_start = 0, slice_end = 0;
    int slice_nal_type = 0, slice_ref_idc = 0, have_slice = 0;
    if (decoder == NULL || decoder->ready == 0u || frame == NULL ||
        frame_size < sizeof(*frame))
        return RIN_MEDIA_H264_DECODE_INVALID;
    memset(frame, 0, sizeof(*frame));
    frame->struct_size = (uint32_t)sizeof(*frame);
    if (data == NULL)
        return size == 0u ? RIN_MEDIA_H264_DECODE_OK
                          : RIN_MEDIA_H264_DECODE_INVALID;
    if (size > 0xffffffffu) return RIN_MEDIA_H264_DECODE_INVALID;
    total = (uint32_t)size;
    while (h264_next_nal(data, total, pos, &start, &end, &next)) {
        uint8_t header;
        int type, ref_idc, rc;
        pos = next;
        if (end <= start) continue;
        header = data[start];
        if ((header & 0x80u) != 0u) return RIN_MEDIA_H264_DECODE_CORRUPT;
        type = header & 31;
        ref_idc = (header >> 5) & 3;
        if (type == 7) {
            rc = h264_parse_sps(decoder, data + start + 1u,
                                end - start - 1u);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        } else if (type == 8) {
            rc = h264_parse_pps(decoder, data + start + 1u,
                                end - start - 1u);
            if (rc != RIN_MEDIA_H264_DECODE_OK) return rc;
        } else if (type == 1 || type == 5) {
            if (have_slice) return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
            have_slice = 1;
            slice_start = start;
            slice_end = end;
            slice_nal_type = type;
            slice_ref_idc = ref_idc;
        } else if (type == 2 || type == 3 || type == 4) {
            return RIN_MEDIA_H264_DECODE_UNSUPPORTED;
        }
        /* All other NAL types (AUD, SEI, end-of-sequence/stream,
         * filler, reserved/unspecified) carry no picture data for
         * this subset and are skipped. */
    }
    if (!have_slice) return RIN_MEDIA_H264_DECODE_OK;
    {
        H264Bits b;
        H264SliceInfo sh;
        int rc;
        hb_init(&b, data + slice_start + 1u, slice_end - slice_start - 1u);
        rc = h264_parse_slice_header(decoder, &b, slice_nal_type,
                                     slice_ref_idc, &sh);
        if (rc != RIN_MEDIA_H264_DECODE_OK) {
            H264Layout layout;
            h264_layout_compute(decoder->max_width, decoder->max_height,
                                decoder->max_ref_frames, &layout);
            h264_flush_refs(decoder, &layout);
            decoder->refs_broken = 1;
            decoder->have_prev_ref = 0;
            return rc;
        }
        {
            size_t needed = (size_t)sh.sps->visible_width *
                            sh.sps->visible_height * 3u / 2u;
            if (output == NULL || output_capacity < needed)
                return RIN_MEDIA_H264_DECODE_OUTPUT_TOO_SMALL;
        }
        rc = h264_decode_picture(decoder, &b, &sh, output, frame);
        if (rc != RIN_MEDIA_H264_DECODE_OK) {
            H264Layout layout;
            h264_layout_compute(decoder->max_width, decoder->max_height,
                                decoder->max_ref_frames, &layout);
            h264_flush_refs(decoder, &layout);
            decoder->refs_broken = 1;
            decoder->have_prev_ref = 0;
            return rc;
        }
        return RIN_MEDIA_H264_DECODE_OK;
    }
}
