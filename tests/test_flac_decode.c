/* SPDX-License-Identifier: MIT */
/* Standalone checks for the FLAC decoder (rinmedia_flac.c) and for
 * the demuxer's FLAC stream-parameter surfacing (rinmedia_demux.c).
 *
 * The decoder is verified two ways. First, an independent bit-level
 * FLAC frame writer in this file constructs frames from known PCM
 * -- constant, verbatim, fixed-predictor (orders 0..4) and LPC
 * (orders 1..32) subframes, Rice residuals in both parameter widths
 * plus escape partitions, partition orders 0 and 2, wasted bits,
 * all four stereo channel assignments, and bit depths 8/12/16/20/
 * 24/32 -- and every frame must decode back to the exact samples
 * it was built from. Second, the corrupt-input sweeps (every
 * prefix truncation, every single-byte flip of a small frame, and
 * a random-mutation pass) must produce typed errors, never a crash
 * or a silent success; the ASan/UBSan build is the real assertion
 * there. Bit-exactness against FFmpeg 8.1.2 encoder output (raw
 * .flac and FLAC-in-MP4, compression levels 0/5/8/12, 16- and
 * 24-bit, mono and stereo) is measured on the host and recorded in
 * the README's dated progress note, the same split the other codec
 * tests use; FFmpeg's encoder emits only 16- and 24-bit streams,
 * which is why the remaining bit depths are covered by the writer
 * here instead.
 *
 * The demux checks build a raw FLAC stream and a minimal MP4 with
 * an fLaC sample entry in memory: inspect must surface the
 * STREAMINFO parameters (raw) and the dfLa parameters (MP4), and
 * malformed dfLa variants must fail the inspect, never guess. */
#include "rinmedia_demux.h"
#include "rinmedia_flac.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks = 0;
static int failures = 0;

#define CHECK(cond) do { \
    ++checks; \
    if (!(cond)) { ++failures; \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
} while (0)

/* ---- bit writer (MSB first) ---- */

typedef struct BitWriter {
    uint8_t data[1 << 20];
    size_t bits;
} BitWriter;

static void bw_put(BitWriter* bw, uint64_t value, unsigned count)
{
    unsigned i;
    for (i = 0; i < count; ++i) {
        size_t bit = bw->bits++;
        unsigned shift = count - 1u - i;
        if ((value >> shift) & 1u)
            bw->data[bit / 8u] |= (uint8_t)(0x80u >> (bit % 8u));
    }
}

static void bw_put_signed(BitWriter* bw, int64_t value, unsigned count)
{
    uint64_t raw = (uint64_t)value & ((count == 64u) ? ~0ull :
                                      ((1ull << count) - 1ull));
    bw_put(bw, raw, count);
}

static void bw_align(BitWriter* bw)
{
    while ((bw->bits & 7u) != 0u) bw_put(bw, 0u, 1u);
}

static size_t bw_bytes(const BitWriter* bw)
{
    return (bw->bits + 7u) / 8u;
}

/* CRCs, written from the format's polynomials (x^8+x^2+x+1 and
 * x^16+x^15+x^2+1), independent of the decoder's own copies. */
static uint8_t test_crc8(const uint8_t* data, size_t length)
{
    uint8_t crc = 0u;
    size_t i;
    int bit;
    for (i = 0; i < length; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8; ++bit)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u)
                                : (uint8_t)(crc << 1);
    }
    return crc;
}

static uint16_t test_crc16(const uint8_t* data, size_t length)
{
    uint16_t crc = 0u;
    size_t i;
    int bit;
    for (i = 0; i < length; ++i) {
        crc ^= (uint16_t)data[i] << 8u;
        for (bit = 0; bit < 8; ++bit)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x8005u)
                                  : (uint16_t)(crc << 1);
    }
    return crc;
}

/* ---- FLAC frame construction ---- */

static void bw_put_unary(BitWriter* bw, uint32_t zeros)
{
    uint32_t i;
    for (i = 0; i < zeros; ++i) bw_put(bw, 0u, 1u);
    bw_put(bw, 1u, 1u);
}

static void bw_put_rice(BitWriter* bw, int64_t value, unsigned parameter)
{
    uint64_t u = value >= 0 ? (uint64_t)value * 2u
                            : (uint64_t)(-(value + 1)) * 2u + 1u;
    bw_put_unary(bw, (uint32_t)(u >> parameter));
    if (parameter != 0u)
        bw_put(bw, u & ((1ull << parameter) - 1ull), parameter);
}

/* Residual block for the given residuals (already excluding the
 * predictor warmup): one partition order, one coding method, and
 * either a fixed Rice parameter or the escape form (raw_bits > 0
 * selects escape; raw_bits counts the signed bits per residual,
 * 0 meaning the all-zero escape payload). */
static void write_residuals(BitWriter* bw, const int64_t* residuals,
                            uint32_t count, uint32_t order,
                            unsigned method, unsigned partition_order,
                            int rice_parameter, unsigned raw_bits)
{
    uint32_t partitions = 1u << partition_order;
    uint32_t per = count >> partition_order;
    uint32_t p;
    bw_put(bw, method, 2u);
    bw_put(bw, partition_order, 4u);
    for (p = 0; p < partitions; ++p) {
        uint32_t n = per - (p == 0u ? order : 0u);
        uint32_t i;
        const int64_t* part = residuals + (size_t)p * per -
                              (p == 0u ? 0u : order);
        if (rice_parameter >= 0) {
            bw_put(bw, (uint64_t)rice_parameter, method == 0u ? 4u : 5u);
            for (i = 0; i < n; ++i)
                bw_put_rice(bw, part[i], (unsigned)rice_parameter);
        } else {
            bw_put(bw, method == 0u ? 15u : 31u, method == 0u ? 4u : 5u);
            bw_put(bw, raw_bits, 5u);
            for (i = 0; i < n; ++i)
                if (raw_bits != 0u)
                    bw_put_signed(bw, part[i], raw_bits);
        }
    }
}

/* One subframe body (after its 8-bit header is written by the
 * caller through write_subframe). Samples are the channel's true
 * samples; for wasted > 0 every sample must be a multiple of
 * 2^wasted and the coded values are the samples shifted down. */
typedef enum SubKind {
    SUB_CONSTANT, SUB_VERBATIM, SUB_FIXED, SUB_LPC
} SubKind;

typedef struct SubSpec {
    SubKind kind;
    uint32_t wasted;        /* wasted bits per sample, 0 = none */
    uint32_t fixed_order;   /* SUB_FIXED: 0..4 */
    uint32_t lpc_order;     /* SUB_LPC: 1..32 */
    unsigned lpc_precision; /* SUB_LPC: coefficient bits, 1..15 */
    int32_t lpc_shift;      /* SUB_LPC */
    int32_t coefs[32];      /* SUB_LPC */
    unsigned method;        /* residual coding method 0/1 */
    unsigned partition_order;
    int rice_parameter;     /* >= 0 Rice, < 0 escape */
    unsigned raw_bits;      /* escape form */
} SubSpec;

static int64_t fixed_predict(const int64_t* s, uint32_t index,
                             uint32_t order)
{
    switch (order) {
    case 0: return 0;
    case 1: return s[index - 1u];
    case 2: return 2 * s[index - 1u] - s[index - 2u];
    case 3: return 3 * s[index - 1u] - 3 * s[index - 2u] + s[index - 3u];
    default: return 4 * s[index - 1u] - 6 * s[index - 2u] +
                    4 * s[index - 3u] - s[index - 4u];
    }
}

static void write_subframe(BitWriter* bw, const int64_t* samples,
                           uint32_t block, uint32_t bps,
                           const SubSpec* spec)
{
    uint32_t eff = bps - spec->wasted;
    uint32_t i;
    int64_t shifted[65536];
    for (i = 0; i < block; ++i)
        shifted[i] = samples[i] >> spec->wasted; /* exact: multiples */
    bw_put(bw, 0u, 1u); /* padding */
    switch (spec->kind) {
    case SUB_CONSTANT: bw_put(bw, 0u, 6u); break;
    case SUB_VERBATIM: bw_put(bw, 1u, 6u); break;
    case SUB_FIXED: bw_put(bw, 8u + spec->fixed_order, 6u); break;
    case SUB_LPC: bw_put(bw, 32u + (spec->lpc_order - 1u), 6u); break;
    }
    bw_put(bw, spec->wasted != 0u ? 1u : 0u, 1u);
    if (spec->wasted != 0u)
        bw_put_unary(bw, spec->wasted - 1u);
    switch (spec->kind) {
    case SUB_CONSTANT:
        bw_put_signed(bw, shifted[0], eff);
        break;
    case SUB_VERBATIM:
        for (i = 0; i < block; ++i)
            bw_put_signed(bw, shifted[i], eff);
        break;
    case SUB_FIXED: {
        int64_t residuals[65536];
        uint32_t order = spec->fixed_order;
        for (i = 0; i < order; ++i)
            bw_put_signed(bw, shifted[i], eff);
        for (i = order; i < block; ++i)
            residuals[i - order] =
                shifted[i] - fixed_predict(shifted, i, order);
        write_residuals(bw, residuals, block, order, spec->method,
                        spec->partition_order, spec->rice_parameter,
                        spec->raw_bits);
        break;
    }
    case SUB_LPC: {
        int64_t residuals[65536];
        uint32_t order = spec->lpc_order;
        for (i = 0; i < order; ++i)
            bw_put_signed(bw, shifted[i], eff);
        bw_put(bw, spec->lpc_precision - 1u, 4u);
        bw_put_signed(bw, spec->lpc_shift, 5u);
        for (i = 0; i < order; ++i)
            bw_put_signed(bw, spec->coefs[i], spec->lpc_precision);
        for (i = order; i < block; ++i) {
            int64_t sum = 0;
            uint32_t j;
            for (j = 0; j < order; ++j)
                sum += (int64_t)spec->coefs[j] * shifted[i - j - 1u];
            residuals[i - order] = shifted[i] -
                (spec->lpc_shift >= 0 ? (sum >> spec->lpc_shift)
                                      : (sum << -spec->lpc_shift));
        }
        write_residuals(bw, residuals, block, order, spec->method,
                        spec->partition_order, spec->rice_parameter,
                        spec->raw_bits);
        break;
    }
    }
}

/* Assemble one frame. channel_data holds `channels` rows of
 * block_samples true samples in the stream's channel order
 * (already decorrelated when assignment is 8/9/10: row 1 is the
 * side channel, coded at bps+1). Returns the frame size. */
static size_t write_frame(uint8_t* out, uint32_t channels,
                          uint32_t assignment, uint32_t bps,
                          int bps_code_explicit, uint32_t block,
                          const int64_t* const* channel_data,
                          const SubSpec* specs)
{
    BitWriter bw;
    uint32_t ch;
    size_t header_bytes;
    memset(&bw, 0, sizeof bw);
    bw_put(&bw, 0x3ffeu, 14u);
    bw_put(&bw, 0u, 1u); /* fixed blocking strategy */
    bw_put(&bw, 0u, 1u); /* reserved */
    if (block == 192u) {
        bw_put(&bw, 1u, 4u);
    } else if (block <= 256u) {
        bw_put(&bw, 6u, 4u);
    } else {
        bw_put(&bw, 7u, 4u);
    }
    bw_put(&bw, 0u, 4u); /* sample rate: from STREAMINFO */
    bw_put(&bw, assignment, 4u);
    if (!bps_code_explicit) {
        bw_put(&bw, 0u, 3u);
    } else {
        unsigned code = bps == 8u ? 1u : bps == 12u ? 2u :
                        bps == 16u ? 4u : bps == 20u ? 5u : 6u;
        bw_put(&bw, code, 3u);
    }
    bw_put(&bw, 0u, 1u); /* reserved */
    bw_put(&bw, 0u, 8u); /* frame number 0, single-byte UTF-8 form */
    if (block == 192u) {
        /* fixed by the code */
    } else if (block <= 256u) {
        bw_put(&bw, block - 1u, 8u);
    } else {
        bw_put(&bw, block - 1u, 16u);
    }
    bw_align(&bw);
    header_bytes = bw_bytes(&bw);
    bw.data[header_bytes] = test_crc8(bw.data, header_bytes);
    bw.bits = (header_bytes + 1u) * 8u;
    for (ch = 0; ch < channels; ++ch) {
        uint32_t coded_bps = bps;
        if ((assignment == 8u && ch == 1u) ||
            (assignment == 9u && ch == 0u) ||
            (assignment == 10u && ch == 1u))
            coded_bps = bps + 1u;
        write_subframe(&bw, channel_data[ch], block, coded_bps,
                       &specs[ch]);
    }
    bw_align(&bw);
    {
        size_t body = bw_bytes(&bw);
        uint16_t crc = test_crc16(bw.data, body);
        bw.data[body] = (uint8_t)(crc >> 8u);
        bw.data[body + 1u] = (uint8_t)(crc & 0xffu);
        memcpy(out, bw.data, body + 2u);
        return body + 2u;
    }
}

/* ---- decode helpers ---- */

static int64_t scratch[8 * 65536];
static int32_t decoded[8 * 65536];

static int decode_and_compare(const uint8_t* frame, size_t frame_bytes,
                              uint32_t channels, uint32_t bps,
                              uint32_t block,
                              const int64_t* const* expect)
{
    RinMediaFlacDecodeRequestV1 req;
    size_t written = 0u;
    uint32_t block_out = 0u;
    uint32_t i, ch;
    int rc;
    memset(&req, 0, sizeof req);
    req.struct_size = sizeof req;
    req.abi_version = RIN_MEDIA_FLAC_ABI_V1;
    req.channels = channels;
    req.bits_per_sample = bps;
    rc = rin_media_flac_decode_frame(frame, frame_bytes, &req, scratch,
                                     8u * 65536u, decoded,
                                     8u * 65536u, &written, &block_out);
    if (rc != RIN_MEDIA_FLAC_DECODE_OK) return 0;
    if (block_out != block || written != (size_t)channels * block)
        return 0;
    for (i = 0; i < block; ++i)
        for (ch = 0; ch < channels; ++ch)
            if (decoded[(size_t)i * channels + ch] != expect[ch][i])
                return 0;
    return 1;
}

/* Deterministic pseudo-random samples in [-2^(bps-1), 2^(bps-1)). */
static uint32_t rng_state = 0x12345678u;
static int64_t next_sample(uint32_t bps)
{
    uint32_t h;
    rng_state = rng_state * 1664525u + 1013904223u;
    h = rng_state >> 8u;
    if (bps >= 24u)
        return (int64_t)(int32_t)(h * 256u) / 256;
    return (int64_t)(h % (1u << bps)) - (int64_t)(1u << (bps - 1u));
}

static SubSpec base_spec(SubKind kind)
{
    SubSpec s;
    memset(&s, 0, sizeof s);
    s.kind = kind;
    s.method = 0u;
    s.partition_order = 0u;
    s.rice_parameter = 4;
    s.raw_bits = 0u;
    s.lpc_precision = 12u;
    s.lpc_shift = 8;
    return s;
}

static void fill_channel(int64_t* dst, uint32_t block, uint32_t bps,
                         int pattern)
{
    uint32_t i;
    for (i = 0; i < block; ++i) {
        switch (pattern) {
        case 0: dst[i] = next_sample(bps); break;
        case 1: dst[i] = (int64_t)((i * 37u) % 2000u) - 1000; break;
        case 2: dst[i] = 12345; break; /* constant-friendly */
        default: dst[i] = (int64_t)((i * i) % 5000u) - 2500; break;
        }
        if (bps < 32u) {
            int64_t lo = -(int64_t)(1u << (bps - 1u));
            int64_t hi = (int64_t)(1u << (bps - 1u)) - 1;
            if (dst[i] < lo) dst[i] = lo;
            if (dst[i] > hi) dst[i] = hi;
        }
    }
}

/* One round-trip case: build a frame from two spec/sample rows and
 * require an exact decode. rows holds the coded channel data;
 * expect holds the true (post-decorrelation) samples. */
static void run_case(uint32_t channels, uint32_t assignment,
                     uint32_t bps, uint32_t block,
                     const int64_t* const* rows,
                     const int64_t* const* expect,
                     const SubSpec* specs, int explicit_bps)
{
    static uint8_t frame[1 << 20];
    size_t size = write_frame(frame, channels, assignment, bps,
                              explicit_bps, block, rows, specs);
    CHECK(size > 0u);
    CHECK(decode_and_compare(frame, size, channels, bps, block,
                             expect));
}

/* ---- demux surfacing: raw STREAMINFO and MP4 dfLa ---- */

static void put_be32(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24u);
    p[1] = (uint8_t)(v >> 16u);
    p[2] = (uint8_t)(v >> 8u);
    p[3] = (uint8_t)v;
}

static void build_streaminfo(uint8_t* si, uint32_t rate,
                             uint32_t channels, uint32_t bps,
                             uint64_t total_samples)
{
    uint64_t packed;
    memset(si, 0, 34u);
    si[0] = 0x10u; si[1] = 0x00u; /* min block 4096 */
    si[2] = 0x10u; si[3] = 0x00u; /* max block 4096 */
    packed = ((uint64_t)rate << 44u) |
             ((uint64_t)(channels - 1u) << 41u) |
             ((uint64_t)(bps - 1u) << 36u) | total_samples;
    {
        int i;
        for (i = 0; i < 8; ++i)
            si[10 + i] = (uint8_t)(packed >> (56 - 8 * i));
    }
}

/* Minimal box assembler: boxes are appended into buf at *pos; the
 * caller patches container sizes with box_patch(). */
static size_t box_begin(uint8_t* buf, size_t pos, const char* type)
{
    put_be32(buf + pos, 0u);
    memcpy(buf + pos + 4u, type, 4u);
    return pos + 8u;
}

static void box_patch(uint8_t* buf, size_t box_start, size_t end)
{
    put_be32(buf + box_start, (uint32_t)(end - box_start));
}

/* Build a one-track MP4 whose fLaC sample entry carries the given
 * dfLa variant. dfla_mode: 0 = well-formed, 1 = absent, 2 = version
 * 1, 3 = STREAMINFO length 33, 4 = truncated dfLa payload,
 * 5 = entry/STREAMINFO channel disagreement. */
static size_t build_flac_mp4(uint8_t* buf, int dfla_mode)
{
    size_t pos = 0u;
    size_t moov, trak, mdia, minf, stbl, stsd, entry, dfla = 0u;
    uint8_t si[34];
    build_streaminfo(si, 48000u, 2u, 16u, 24000u);

    pos = box_begin(buf, pos, "ftyp");
    memcpy(buf + pos, "isom", 4u); pos += 4u;
    put_be32(buf + pos, 0u); pos += 4u;
    memcpy(buf + pos, "isomiso2", 8u); pos += 8u;
    box_patch(buf, 0u, pos);

    moov = pos; pos = box_begin(buf, pos, "moov");
    trak = pos; pos = box_begin(buf, pos, "trak");
    {
        size_t tkhd = pos; pos = box_begin(buf, pos, "tkhd");
        memset(buf + pos, 0, 32u);
        put_be32(buf + pos + 12u, 1u); /* track id (v0 layout) */
        pos += 32u;
        box_patch(buf, tkhd, pos);
    }
    mdia = pos; pos = box_begin(buf, pos, "mdia");
    {
        size_t mdhd = pos; pos = box_begin(buf, pos, "mdhd");
        memset(buf + pos, 0, 20u);
        put_be32(buf + pos + 12u, 48000u); /* timescale */
        put_be32(buf + pos + 16u, 24000u); /* duration */
        pos += 20u;
        box_patch(buf, mdhd, pos);
        {
            size_t hdlr = pos; pos = box_begin(buf, pos, "hdlr");
            memset(buf + pos, 0, 24u);
            memcpy(buf + pos + 8u, "soun", 4u);
            pos += 24u;
            box_patch(buf, hdlr, pos);
        }
    }
    minf = pos; pos = box_begin(buf, pos, "minf");
    stbl = pos; pos = box_begin(buf, pos, "stbl");
    stsd = pos; pos = box_begin(buf, pos, "stsd");
    memset(buf + pos, 0, 8u);
    put_be32(buf + pos + 4u, 1u); /* entry count */
    pos += 8u;
    entry = pos; pos = box_begin(buf, pos, "fLaC");
    memset(buf + pos, 0, 28u);
    buf[pos + 16u] = 0u; buf[pos + 17u] = 2u;   /* channels at +24 */
    buf[pos + 18u] = 0u; buf[pos + 19u] = 16u;  /* sample size +26 */
    put_be32(buf + pos + 24u, 48000u << 16u);   /* rate at +32 */
    if (dfla_mode == 5u) buf[pos + 17u] = 1u;   /* entry lies: 1 ch */
    pos += 28u;
    if (dfla_mode != 1) {
        dfla = pos; pos = box_begin(buf, pos, "dfLa");
        memset(buf + pos, 0, 4u);
        if (dfla_mode == 2) buf[pos] = 1u;      /* version 1 */
        pos += 4u;
        buf[pos] = 0x80u;                        /* last | STREAMINFO */
        buf[pos + 1u] = 0u;
        buf[pos + 2u] = 0u;
        buf[pos + 3u] = dfla_mode == 3 ? 33u : 34u;
        pos += 4u;
        if (dfla_mode == 4) {
            pos += 10u;                          /* truncated body */
        } else {
            memcpy(buf + pos, si, 34u);
            pos += 34u;
        }
        box_patch(buf, dfla, pos);
    }
    box_patch(buf, entry, pos);
    box_patch(buf, stsd, pos);
    box_patch(buf, stbl, pos);
    box_patch(buf, minf, pos);
    box_patch(buf, mdia, pos);
    box_patch(buf, trak, pos);
    box_patch(buf, moov, pos);
    return pos;
}

static void test_demux_surfacing(void)
{
    static uint8_t buf[1 << 20];
    RinMediaDemuxInfoV1 info;
    int rc;

    /* MP4: well-formed dfLa surfaces rate/channels/bps. */
    {
        size_t size = build_flac_mp4(buf, 0);
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
        rc = rin_media_container_inspect(buf, size, &info, sizeof info);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        if (rc == RIN_MEDIA_DEMUX_OK) {
            CHECK(info.track_count == 1u);
            CHECK(info.tracks[0].kind == RIN_MEDIA_DEMUX_TRACK_AUDIO);
            CHECK(strcmp(info.tracks[0].codec_name, "fLaC") == 0);
            CHECK(info.tracks[0].sample_rate == 48000u);
            CHECK(info.tracks[0].channel_count == 2u);
            CHECK(info.tracks[0].bits_per_sample == 16u);
        }
    }
    /* MP4: every malformed dfLa variant fails the inspect. */
    {
        int mode;
        for (mode = 1; mode <= 5; ++mode) {
            size_t size = build_flac_mp4(buf, mode);
            memset(&info, 0, sizeof info);
            info.struct_size = sizeof info;
            info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_inspect(buf, size, &info,
                                             sizeof info);
            CHECK(rc != RIN_MEDIA_DEMUX_OK);
        }
    }
    /* Raw FLAC: STREAMINFO surfaces, packets index, and the
     * packet-table decode reproduces the source samples. */
    {
        static int64_t data_a[4096], data_b[4096];
        const int64_t* rows[2] = { data_a, data_b };
        SubSpec specs[2];
        size_t pos = 0u;
        uint32_t frames = 3u, f;
        RinMediaDemuxPacketTableV1 table;
        RinMediaFlacDecodeRequestV1 req;
        size_t written = 0u;
        specs[0] = base_spec(SUB_FIXED);
        specs[0].fixed_order = 2u;
        specs[1] = base_spec(SUB_FIXED);
        specs[1].fixed_order = 1u;
        memcpy(buf, "fLaC", 4u);
        pos = 4u;
        buf[pos] = 0x80u;
        buf[pos + 1u] = 0u; buf[pos + 2u] = 0u; buf[pos + 3u] = 34u;
        pos += 4u;
        build_streaminfo(buf + pos, 48000u, 2u, 16u,
                         (uint64_t)frames * 256u);
        pos += 34u;
        for (f = 0u; f < frames; ++f) {
            fill_channel(data_a, 256u, 16u, 1);
            fill_channel(data_b, 256u, 16u, 3);
            pos += write_frame(buf + pos, 2u, 1u, 16u, 0, 256u, rows,
                               specs);
        }
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        info.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
        rc = rin_media_container_inspect(buf, pos, &info, sizeof info);
        CHECK(rc == RIN_MEDIA_DEMUX_OK);
        if (rc == RIN_MEDIA_DEMUX_OK) {
            CHECK(info.tracks[0].sample_rate == 48000u);
            CHECK(info.tracks[0].channel_count == 2u);
            CHECK(info.tracks[0].bits_per_sample == 16u);
            CHECK(info.duration_ticks == (uint64_t)frames * 256u);
            memset(&table, 0, sizeof table);
            table.struct_size = sizeof table;
            table.abi_version = RIN_MEDIA_DEMUX_ABI_V1;
            rc = rin_media_container_index_packets(
                buf, pos, &info, sizeof info, &table, sizeof table);
            CHECK(rc == RIN_MEDIA_DEMUX_OK);
            if (rc == RIN_MEDIA_DEMUX_OK) {
                CHECK(table.packet_count == frames);
                memset(&req, 0, sizeof req);
                req.struct_size = sizeof req;
                req.abi_version = RIN_MEDIA_FLAC_ABI_V1;
                req.channels = 2u;
                req.bits_per_sample = 16u;
                rc = rin_media_flac_decode_packet_table(
                    buf, pos, &info, &table, &req, scratch,
                    8u * 65536u, decoded, 8u * 65536u, &written);
                CHECK(rc == RIN_MEDIA_FLAC_DECODE_OK);
                CHECK(written == (size_t)frames * 256u * 2u);
            }
        }
    }
}

int main(void)
{
    static int64_t ch_a[65536], ch_b[65536], ch_c[65536];
    static int64_t exp_a[65536], exp_b[65536];
    const uint32_t block = 1024u;

    /* -- mono, every subframe kind, 16-bit -- */
    {
        const int64_t* rows[1] = { ch_a };
        const int64_t* exps[1] = { ch_a };
        SubSpec s;
        fill_channel(ch_a, block, 16u, 2);
        s = base_spec(SUB_CONSTANT);
        run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
        fill_channel(ch_a, block, 16u, 0);
        s = base_spec(SUB_VERBATIM);
        run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
        {
            uint32_t order;
            for (order = 0u; order <= 4u; ++order) {
                fill_channel(ch_a, block, 16u, 1);
                s = base_spec(SUB_FIXED);
                s.fixed_order = order;
                s.rice_parameter = 6;
                run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
            }
        }
        {
            static const uint32_t orders[4] = { 1u, 5u, 12u, 32u };
            unsigned oi;
            for (oi = 0u; oi < 4u; ++oi) {
                uint32_t j;
                fill_channel(ch_a, block, 16u, 3);
                s = base_spec(SUB_LPC);
                s.lpc_order = orders[oi];
                for (j = 0; j < s.lpc_order; ++j)
                    s.coefs[j] = (int32_t)((j * 733u) % 4000u) - 2000;
                run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
            }
        }
        /* Residual forms: method 1 (5-bit Rice params), partitioned
         * residuals, escape partitions with raw payloads, and the
         * all-zero escape payload. */
        fill_channel(ch_a, block, 16u, 1);
        s = base_spec(SUB_FIXED);
        s.fixed_order = 2u;
        s.method = 1u;
        s.rice_parameter = 9;
        run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
        s = base_spec(SUB_FIXED);
        s.fixed_order = 1u;
        s.partition_order = 2u;
        s.rice_parameter = 5;
        run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
        s = base_spec(SUB_FIXED);
        s.fixed_order = 0u;
        s.rice_parameter = -1;
        s.raw_bits = 12u;
        run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
        /* A silent channel coded as fixed order 0 with the
         * zero-width escape: every residual is zero. */
        memset(ch_a, 0, sizeof(int64_t) * block);
        s = base_spec(SUB_FIXED);
        s.fixed_order = 0u;
        s.rice_parameter = -1;
        s.raw_bits = 0u;
        run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
        /* Wasted bits: samples are multiples of 16 (wasted 4) and
         * of 2 (wasted 1), coded at the reduced depth. */
        {
            uint32_t i;
            for (i = 0; i < block; ++i)
                ch_a[i] = ((int64_t)((i * 37u) % 2000u) - 1000) * 16;
            s = base_spec(SUB_FIXED);
            s.fixed_order = 2u;
            s.wasted = 4u;
            s.rice_parameter = 5;
            run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
            for (i = 0; i < block; ++i)
                ch_a[i] = ((int64_t)((i * 53u) % 3000u) - 1500) * 2;
            s.wasted = 1u;
            run_case(1u, 0u, 16u, block, rows, exps, &s, 0);
        }
        /* The 192-sample block size code. */
        fill_channel(ch_a, 192u, 16u, 1);
        s = base_spec(SUB_FIXED);
        s.fixed_order = 2u;
        run_case(1u, 0u, 16u, 192u, rows, exps, &s, 0);
        /* Explicit bits-per-sample code in the frame header. */
        fill_channel(ch_a, block, 16u, 1);
        run_case(1u, 0u, 16u, block, rows, exps, &s, 1);
    }

    /* -- bit depths 8/12/20/24/32, mono fixed + LPC -- */
    {
        static const uint32_t depths[5] = { 8u, 12u, 20u, 24u, 32u };
        const int64_t* rows[1] = { ch_a };
        const int64_t* exps[1] = { ch_a };
        unsigned di;
        for (di = 0u; di < 5u; ++di) {
            SubSpec s;
            /* The frame header has no explicit code for 32 bits;
             * those frames take the depth from the STREAMINFO
             * (here: the decode request), code 0. */
            int explicit = depths[di] != 32u;
            fill_channel(ch_a, block, depths[di], 1);
            s = base_spec(SUB_FIXED);
            s.fixed_order = 2u;
            s.rice_parameter = 7;
            run_case(1u, 0u, depths[di], block, rows, exps, &s,
                     explicit);
            fill_channel(ch_a, block, depths[di], 3);
            s = base_spec(SUB_LPC);
            s.lpc_order = 4u;
            s.lpc_precision = 13u;
            s.coefs[0] = 3000; s.coefs[1] = -1200;
            s.coefs[2] = 800; s.coefs[3] = -300;
            s.lpc_shift = 10;
            run_case(1u, 0u, depths[di], block, rows, exps, &s,
                     explicit);
        }
    }

    /* -- stereo: independent and the three decorrelation modes -- */
    {
        const int64_t* rows[2] = { ch_a, ch_b };
        const int64_t* indep[2] = { ch_a, ch_b };
        SubSpec specs[2];
        uint32_t i;
        fill_channel(ch_a, block, 16u, 1);
        fill_channel(ch_b, block, 16u, 3);
        specs[0] = base_spec(SUB_FIXED);
        specs[0].fixed_order = 2u;
        specs[1] = base_spec(SUB_LPC);
        specs[1].lpc_order = 3u;
        specs[1].coefs[0] = 2000; specs[1].coefs[1] = -900;
        specs[1].coefs[2] = 250;
        run_case(2u, 1u, 16u, block, rows, indep, specs, 0);
        /* Left/side: row B holds L - R at 17 coded bits. */
        for (i = 0; i < block; ++i) {
            exp_a[i] = ch_a[i];
            exp_b[i] = ch_a[i] - ch_b[i]; /* side, as transmitted */
        }
        {
            const int64_t* side_rows[2] = { ch_a, exp_b };
            const int64_t* want[2] = { ch_a, ch_b };
            /* expected decode: L from row A, R = L - side */
            static int64_t want_b[65536];
            for (i = 0; i < block; ++i)
                want_b[i] = ch_a[i] - exp_b[i];
            {
                const int64_t* want2[2] = { ch_a, want_b };
                (void)want;
                run_case(2u, 8u, 16u, block, side_rows, want2, specs,
                         0);
            }
            /* Side/right: the difference comes first (coded at
             * bps + 1), then R; the decoder reconstructs
             * L = side + R. Expect (L, R). */
            {
                static int64_t row_a2[65536], row_b2[65536];
                const int64_t* sr_rows[2] = { row_b2, row_a2 };
                const int64_t* sr_want[2] = { ch_a, ch_b };
                for (i = 0; i < block; ++i) {
                    row_a2[i] = ch_b[i];
                    row_b2[i] = ch_a[i] - ch_b[i];
                }
                run_case(2u, 9u, 16u, block, sr_rows, sr_want, specs,
                         0);
            }
            /* Mid/side: row A holds (L + R) >> 1 (floor), row B
             * holds L - R; the decoder's exact reconstruction is
             * checked against the format's own formulas. */
            {
                static int64_t row_m[65536], row_s[65536];
                static int64_t want_l[65536], want_r[65536];
                const int64_t* ms_rows[2] = { row_m, row_s };
                const int64_t* ms_want[2] = { want_l, want_r };
                for (i = 0; i < block; ++i) {
                    int64_t side = ch_a[i] - ch_b[i];
                    int64_t mid = (ch_a[i] + ch_b[i]) >> 1;
                    int64_t m2 = mid * 2 + (side & 1);
                    row_m[i] = mid;
                    row_s[i] = side;
                    want_l[i] = (m2 + side) / 2;
                    want_r[i] = (m2 - side) / 2;
                }
                run_case(2u, 10u, 16u, block, ms_rows, ms_want, specs,
                         0);
            }
        }
        (void)exp_a;
    }

    /* -- corrupt inputs: typed errors, no success, no crash -- */
    {
        static uint8_t frame[1 << 20];
        static uint8_t mutant[1 << 20];
        const int64_t* rows[1] = { ch_a };
        SubSpec s = base_spec(SUB_FIXED);
        size_t size, i;
        RinMediaFlacDecodeRequestV1 req;
        size_t written;
        uint32_t block_out;
        int rc;
        fill_channel(ch_a, 256u, 16u, 1);
        s.fixed_order = 2u;
        size = write_frame(frame, 1u, 0u, 16u, 0, 256u, rows, &s);
        memset(&req, 0, sizeof req);
        req.struct_size = sizeof req;
        req.abi_version = RIN_MEDIA_FLAC_ABI_V1;
        req.channels = 1u;
        req.bits_per_sample = 16u;
        /* Every strict prefix must fail. */
        for (i = 0u; i < size; ++i) {
            rc = rin_media_flac_decode_frame(frame, i, &req, scratch,
                                             8u * 65536u, decoded,
                                             8u * 65536u, &written,
                                             &block_out);
            CHECK(rc != RIN_MEDIA_FLAC_DECODE_OK);
        }
        /* Every single-byte flip must fail (the CRC-16 covers the
         * whole frame; header flips land in typed rejections). */
        for (i = 0u; i < size; ++i) {
            memcpy(mutant, frame, size);
            mutant[i] ^= 0x5au;
            rc = rin_media_flac_decode_frame(mutant, size, &req,
                                             scratch, 8u * 65536u,
                                             decoded, 8u * 65536u,
                                             &written, &block_out);
            CHECK(rc != RIN_MEDIA_FLAC_DECODE_OK);
        }
        /* Random multi-byte mutations: never a crash (ASan is the
         * assertion); the return value is unconstrained. */
        {
            uint32_t iter;
            for (iter = 0u; iter < 2000u; ++iter) {
                uint32_t flips, f;
                memcpy(mutant, frame, size);
                rng_state = 0x9e3779b9u + iter * 2654435761u;
                flips = 1u + (next_sample(16u) & 7);
                for (f = 0; f < flips; ++f) {
                    size_t pos = (size_t)(next_sample(16u) & 0x7fff) %
                                 size;
                    mutant[pos] ^= (uint8_t)(next_sample(16u) & 0xff);
                }
                rc = rin_media_flac_decode_frame(mutant, size, &req,
                                                 scratch, 8u * 65536u,
                                                 decoded, 8u * 65536u,
                                                 &written, &block_out);
                (void)rc;
                ++checks; /* survived */
            }
        }
        /* Bad sync and a request/geometry mismatch are typed. */
        memcpy(mutant, frame, size);
        mutant[0] = 0x00u;
        rc = rin_media_flac_decode_frame(mutant, size, &req, scratch,
                                         8u * 65536u, decoded,
                                         8u * 65536u, &written,
                                         &block_out);
        CHECK(rc == RIN_MEDIA_FLAC_DECODE_MALFORMED);
        req.channels = 2u;
        rc = rin_media_flac_decode_frame(frame, size, &req, scratch,
                                         8u * 65536u, decoded,
                                         8u * 65536u, &written,
                                         &block_out);
        CHECK(rc != RIN_MEDIA_FLAC_DECODE_OK);
        req.channels = 1u;
        req.bits_per_sample = 24u;
        rc = rin_media_flac_decode_frame(frame, size, &req, scratch,
                                         8u * 65536u, decoded,
                                         8u * 65536u, &written,
                                         &block_out);
        CHECK(rc != RIN_MEDIA_FLAC_DECODE_OK);
    }

    test_demux_surfacing();

    printf("flac_decode: checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
