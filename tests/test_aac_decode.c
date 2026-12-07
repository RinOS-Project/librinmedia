/* SPDX-License-Identifier: MIT */
/* Standalone checks for the AAC-LC decoder (rinmedia_aac_decode.c):
 * config validation, encode -> decode round-trips over the encoder
 * harness's signal classes with SNR floors taken from the encoder's
 * measured fidelity table (README, slices 5-9) minus margin, exact
 * frame geometry, determinism (including the per-AU-seeded PNS
 * realisation), ADTS framing equivalence, PCE-defined and 5.1
 * channel layouts assembled at the bit level, typed error cases,
 * and a robustness sweep (prefix truncations, bit flips, garbage)
 * whose real assertion is that the ASan/UBSan build never trips.
 * Reference-decoder comparison numbers live in the README's dated
 * progress note, the same split the encoder test uses. */
#include "rinmedia_aac.h"
#include "rinmedia_aac_decode.h"
#include "rinmedia_aac_encode.h"

#include <math.h>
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

/* ---- signal generators (same set as the encoder harness) ---- */

static double gen_sample(int kind, int ch, long n, uint32_t rate)
{
    const double t = (double)n / (double)rate;
    switch (kind) {
    case 0:
        return 0.0;
    case 1: /* 1 kHz sine, -6 dBFS */
        return 0.5 * sin(2.0 * 3.141592653589793 * 1000.0 * t);
    case 2: /* stereo pair */
        return ch == 0 ?
            0.5 * sin(2.0 * 3.141592653589793 * 440.0 * t) :
            0.25 * sin(2.0 * 3.141592653589793 * 1760.0 * t);
    case 3: /* log sweep */
        {
            double dur = 16.0 * 1024.0 / (double)rate;
            double ph = 2.0 * 3.141592653589793 * 200.0 *
                (dur / log(60.0)) * (pow(60.0, t / dur) - 1.0);
            return 0.5 * sin(ph);
        }
    case 4: /* click train */
        return (n % 2048) == 0 ? 0.9 : 0.0;
    case 5: /* near full scale */
        return 0.94 * sin(2.0 * 3.141592653589793 * 300.0 * t);
    case 6: /* -60 dBFS */
        return 0.001 * sin(2.0 * 3.141592653589793 * 1000.0 * t);
    case 7: /* sawtooth pattern, anti-phase */
        {
            double v = (double)((n % 2048) - 1024) / 32768.0;
            return ch == 0 ? v : -v;
        }
    case 8: /* dual mono */
        return 0.4 * sin(2.0 * 3.141592653589793 * 700.0 * t) +
               0.3 * sin(2.0 * 3.141592653589793 * 1540.0 * t);
    case 9: /* centre-heavy */
        {
            double common =
                0.45 * sin(2.0 * 3.141592653589793 * 500.0 * t) +
                0.2 * sin(2.0 * 3.141592653589793 * 1500.0 * t);
            double own = 0.05 * sin(2.0 * 3.141592653589793 *
                                    (ch == 0 ? 317.0 : 2917.0) * t);
            return common + own;
        }
    case 10: /* uncorrelated noise (stateless hash) */
        {
            uint32_t h = (uint32_t)(n * 2 + ch) * 2654435761u;
            h ^= h >> 15;
            h *= 2246822519u;
            h ^= h >> 13;
            return ((double)(h >> 8) / 8388608.0 - 1.0) * 0.7;
        }
    default:
        return 0.0;
    }
}

static void fill_pcm(int16_t* pcm, int kind, uint32_t channels,
                     uint32_t rate, long frames)
{
    long i;
    uint32_t ch;
    for (i = 0; i < frames * 1024; ++i) {
        for (ch = 0; ch < channels; ++ch) {
            double v = gen_sample(kind, (int)ch, i, rate);
            long s = lrint(v * 32767.0);
            if (s > 32767) s = 32767;
            if (s < -32768) s = -32768;
            pcm[i * (long)channels + (long)ch] = (int16_t)s;
        }
    }
}

/* ---- encoder / decoder wrappers ---- */

typedef struct Rig {
    RinMediaAacEncoderV1 enc;
    uint8_t* enc_scratch;
    RinMediaAacDecoderV1 dec;
    uint8_t* dec_scratch;
    uint8_t asc[4];
    int asc_len;
} Rig;

static RinMediaAacEncodeConfigV1 make_enc_config(uint32_t rate,
                                                 uint32_t channels,
                                                 uint32_t bitrate)
{
    RinMediaAacEncodeConfigV1 cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.struct_size = sizeof cfg;
    cfg.abi_version = RIN_MEDIA_AAC_ENCODE_ABI_V1;
    cfg.sample_rate = rate;
    cfg.channels = channels;
    cfg.bitrate_per_channel = bitrate;
    return cfg;
}

static int rig_init(Rig* r, const RinMediaAacEncodeConfigV1* ecfg)
{
    size_t need;
    RinMediaAacDecodeConfigV1 dcfg;
    memset(r, 0, sizeof *r);
    need = rin_media_aac_encode_scratch_size(ecfg);
    r->enc_scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (r->enc_scratch == NULL) return -1;
    if (rin_media_aac_encode_init(&r->enc, ecfg, r->enc_scratch,
                                  need) != RIN_MEDIA_AAC_ENCODE_OK)
        return -1;
    r->asc_len = rin_media_aac_encode_audio_specific_config(
        ecfg, r->asc, sizeof r->asc);
    if (r->asc_len <= 0) return -1;
    memset(&dcfg, 0, sizeof dcfg);
    dcfg.struct_size = sizeof dcfg;
    dcfg.abi_version = RIN_MEDIA_AAC_DECODE_ABI_V1;
    need = rin_media_aac_decode_scratch_size(&dcfg);
    r->dec_scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (r->dec_scratch == NULL) return -1;
    if (!rin_media_aac_decode_init(&r->dec, r->dec_scratch, need,
                                   &dcfg))
        return -1;
    return rin_media_aac_decode_configure_asc(&r->dec, r->asc,
                                              (size_t)r->asc_len);
}

static void rig_free(Rig* r)
{
    free(r->enc_scratch);
    free(r->dec_scratch);
    memset(r, 0, sizeof *r);
}

static double snr_db(const int16_t* ref, const int16_t* got, long n)
{
    double sp = 0.0, ep = 0.0;
    long i;
    for (i = 0; i < n; ++i) {
        double d = (double)ref[i];
        double e = (double)ref[i] - (double)got[i];
        sp += d * d;
        ep += e * e;
    }
    if (ep == 0.0) return 999.0;
    if (sp == 0.0) return -999.0;
    return 10.0 * log10(sp / ep);
}

/* Encode `frames` frames of `kind`, decode them all, and return the
 * SNR of the decoded stream against the source, honouring the
 * codec's one-frame delay (decoded frame i+1 carries source frame
 * i). Also verifies the per-frame geometry on every frame. */
static double roundtrip_snr(int kind, uint32_t rate, uint32_t channels,
                            uint32_t bitrate, int frames,
                            uint32_t window_mode, uint32_t tns_mode,
                            uint32_t ms_mode, uint32_t pns_mode)
{
    Rig r;
    RinMediaAacEncodeConfigV1 ecfg =
        make_enc_config(rate, channels, bitrate);
    int16_t* src;
    int16_t* out;
    uint8_t au[8192];
    double snr;
    int f;
    ecfg.window_mode = window_mode;
    ecfg.tns_mode = tns_mode;
    ecfg.ms_mode = ms_mode;
    ecfg.pns_mode = pns_mode;
    if (rig_init(&r, &ecfg) != RIN_MEDIA_AAC_DECODE_OK) {
        rig_free(&r);
        return -999.0;
    }
    src = (int16_t*)malloc(sizeof(int16_t) * (size_t)frames * 1024u *
                           channels);
    out = (int16_t*)malloc(sizeof(int16_t) * (size_t)frames * 1024u *
                           channels);
    if (src == NULL || out == NULL) {
        free(src); free(out); rig_free(&r);
        return -999.0;
    }
    fill_pcm(src, kind, channels, rate, frames);
    for (f = 0; f < frames; ++f) {
        size_t written = 0;
        RinMediaAacDecodedFrameV1 info;
        size_t fsz = 0;
        int rc = rin_media_aac_encode_frame(
            &r.enc, src + (size_t)f * 1024u * channels, au, sizeof au,
            &written);
        CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK && written > 0u);
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        rc = rin_media_aac_decode_frame(
            &r.dec, au, written, out + (size_t)f * 1024u * channels,
            sizeof(int16_t) * 1024u * channels, &info, &fsz);
        CHECK(rc == RIN_MEDIA_AAC_DECODE_OK);
        CHECK(info.sample_rate == rate);
        CHECK(info.channels == channels);
        CHECK(info.samples_per_channel == 1024u);
        CHECK(fsz == sizeof(int16_t) * 1024u * channels);
        if (rc != RIN_MEDIA_AAC_DECODE_OK) break;
    }
    /* decoded frames 1..frames-1 against source frames 0..frames-2 */
    snr = snr_db(src, out + 1024u * channels,
                 (long)(frames - 1) * 1024 * (long)channels);
    free(src);
    free(out);
    rig_free(&r);
    return snr;
}

/* ---- bit-level splice helpers (PCE / 5.1 layout tests) ---- */

typedef struct BitWriter {
    uint8_t buf[16384];
    size_t bitpos;
} BitWriter;

static void bw_bits(BitWriter* bw, uint32_t value, int n)
{
    int i;
    for (i = n - 1; i >= 0; --i) {
        size_t p = bw->bitpos++;
        if ((value >> i) & 1u)
            bw->buf[p >> 3] |= (uint8_t)(0x80u >> (p & 7u));
    }
}

static void bw_stream(BitWriter* bw, const uint8_t* data, size_t nbits)
{
    size_t i;
    for (i = 0; i < nbits; ++i) {
        int bit = (data[i >> 3] >> (7u - (i & 7u))) & 1u;
        bw_bits(bw, (uint32_t)bit, 1);
    }
}

static size_t bw_bytes(const BitWriter* bw)
{
    return (bw->bitpos + 7u) / 8u;
}

/* A standalone decoder over caller-supplied ASC bytes. */
typedef struct TestDecoder {
    RinMediaAacDecoderV1 dec;
    uint8_t* scratch;
} TestDecoder;

static int td_init(TestDecoder* td, const uint8_t* asc, size_t asc_len)
{
    RinMediaAacDecodeConfigV1 dcfg;
    size_t need;
    memset(td, 0, sizeof *td);
    memset(&dcfg, 0, sizeof dcfg);
    dcfg.struct_size = sizeof dcfg;
    dcfg.abi_version = RIN_MEDIA_AAC_DECODE_ABI_V1;
    need = rin_media_aac_decode_scratch_size(&dcfg);
    td->scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (td->scratch == NULL) return -1;
    if (!rin_media_aac_decode_init(&td->dec, td->scratch, need, &dcfg))
        return -1;
    return rin_media_aac_decode_configure_asc(&td->dec, asc, asc_len);
}

static void td_free(TestDecoder* td)
{
    free(td->scratch);
    memset(td, 0, sizeof *td);
}

/* Find how many bits of `au` precede its END element: try trimming
 * 3..11 bits (END id + byte-align padding) and re-terminating; the
 * right trim is the one whose single-element block decodes to
 * exactly `ref_pcm` (the AU decoded on its own from a reset). */
static long find_payload_bits(TestDecoder* td, const uint8_t* au,
                              size_t au_size, const int16_t* ref_pcm,
                              uint32_t channels)
{
    int trim;
    /* Largest trim first: a small trim can spuriously succeed by
     * keeping the AU's own END id bits (111) ahead of the appended
     * terminator, which overstates the payload length. */
    for (trim = 11; trim >= 3; --trim) {
        BitWriter bw;
        int16_t out[1024 * 2];
        RinMediaAacDecodedFrameV1 info;
        int rc;
        memset(&bw, 0, sizeof bw);
        if ((size_t)trim > au_size * 8u) continue;
        bw_stream(&bw, au, au_size * 8u - (size_t)trim);
        bw_bits(&bw, 7u, 3); /* END */
        rin_media_aac_decode_reset(&td->dec);
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        rc = rin_media_aac_decode_frame(&td->dec, bw.buf, bw_bytes(&bw),
                                        out, sizeof out, &info, NULL);
        if (rc == RIN_MEDIA_AAC_DECODE_OK &&
            memcmp(out, ref_pcm,
                   sizeof(int16_t) * 1024u * channels) == 0)
            return (long)(au_size * 8u - (size_t)trim);
    }
    return -1;
}

/* Encode one frame and decode it standalone (from a reset) as the
 * reference for the splice tests. Returns the AU size. */
static size_t encode_one(Rig* r, const int16_t* pcm, uint8_t* au,
                         size_t au_cap, int16_t* ref_pcm,
                         uint32_t channels)
{
    size_t written = 0;
    RinMediaAacDecodedFrameV1 info;
    int rc = rin_media_aac_encode_frame(&r->enc, pcm, au, au_cap,
                                        &written);
    CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK && written > 0u);
    rin_media_aac_decode_reset(&r->dec);
    memset(&info, 0, sizeof info);
    info.struct_size = sizeof info;
    rc = rin_media_aac_decode_frame(&r->dec, au, written, ref_pcm,
                                    sizeof(int16_t) * 1024u * channels,
                                    &info, NULL);
    CHECK(rc == RIN_MEDIA_AAC_DECODE_OK);
    return written;
}

int main(void)
{
    /* ---- config validation ---- */
    {
        RinMediaAacDecodeConfigV1 cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.struct_size = sizeof cfg;
        cfg.abi_version = RIN_MEDIA_AAC_DECODE_ABI_V1;
        CHECK(rin_media_aac_decode_config_valid(&cfg) == 1);
        CHECK(rin_media_aac_decode_scratch_size(&cfg) > 0u);
        cfg.reserved1[0] = 1u;
        CHECK(rin_media_aac_decode_config_valid(&cfg) == 0);
        CHECK(rin_media_aac_decode_scratch_size(&cfg) == 0u);
        cfg.reserved1[0] = 0u;
        cfg.abi_version = 99u;
        CHECK(rin_media_aac_decode_config_valid(&cfg) == 0);
        CHECK(rin_media_aac_decode_config_valid(NULL) == 0);
    }

    /* ---- round-trips over the harness classes ----
     * Floors: the encoder's measured fidelity vs its source
     * (README slices 5-9, reference-decoder numbers) minus a wide
     * margin; my decoder must land in the same family. */
    CHECK(roundtrip_snr(0, 48000, 2, 128000, 8, 0, 0, 0, 0) > 200.0);
    CHECK(roundtrip_snr(1, 48000, 1, 64000, 16, 0, 0, 0, 0) > 45.0);
    CHECK(roundtrip_snr(1, 44100, 1, 64000, 16, 0, 0, 0, 0) > 44.0);
    CHECK(roundtrip_snr(2, 48000, 2, 128000, 16, 0, 0, 0, 0) > 45.0);
    CHECK(roundtrip_snr(3, 48000, 2, 128000, 16, 0, 0, 0, 0) > 48.0);
    CHECK(roundtrip_snr(5, 48000, 2, 128000, 16, 0, 0, 0, 0) > 48.0);
    CHECK(roundtrip_snr(8, 48000, 2, 128000, 16, 0, 0, 0, 0) > 45.0);
    CHECK(roundtrip_snr(9, 48000, 2, 128000, 16, 0, 0, 0, 0) > 41.0);
    /* the dense pattern at three bitrates */
    CHECK(roundtrip_snr(7, 48000, 2, 128000, 16, 0, 0, 0, 0) > 19.0);
    CHECK(roundtrip_snr(7, 48000, 2, 64000, 16, 0, 0, 0, 0) > 16.0);
    CHECK(roundtrip_snr(7, 48000, 2, 288000, 16, 0, 0, 0, 0) > 36.0);
    /* clicks through the short-window machinery (TNS in auto:
     * forcing TNS onto an impulse train is a diagnostic mode
     * whose shaped output the reference decoder also renders at
     * ~1 dB against the source, so it is not a fidelity case) */
    CHECK(roundtrip_snr(4, 48000, 2, 128000, 16,
                        RIN_MEDIA_AAC_WINDOW_FORCE_SHORT,
                        RIN_MEDIA_AAC_TNS_AUTO, 0, 0) > 15.0);
    /* MS forced on dual mono and on the anti-phase pattern */
    CHECK(roundtrip_snr(8, 48000, 2, 128000, 16, 0, 0,
                        RIN_MEDIA_AAC_MS_FORCE, 0) > 45.0);
    CHECK(roundtrip_snr(7, 48000, 2, 128000, 16, 0, 0,
                        RIN_MEDIA_AAC_MS_FORCE, 0) > 15.0);
    /* low sample rates (fidelity there is the encoder's, measured
     * against the reference decoder at 29.1 dB for the 11025 case;
     * floors sit a few dB below the measured family) */
    CHECK(roundtrip_snr(1, 22050, 1, 32000, 16, 0, 0, 0, 0) > 34.0);
    CHECK(roundtrip_snr(2, 16000, 2, 48000, 16, 0, 0, 0, 0) > 32.0);
    CHECK(roundtrip_snr(1, 11025, 1, 24000, 16, 0, 0, 0, 0) > 24.0);
    /* -60 dBFS: relative SNR against the (tiny) source energy */
    CHECK(roundtrip_snr(6, 48000, 1, 64000, 16, 0, 0, 0, 0) > 24.0);

    /* ---- PNS-forced noise: band energy must track; sample SNR is
     * meaningless by construction, so assert RMS agreement ---- */
    {
        Rig r;
        RinMediaAacEncodeConfigV1 ecfg =
            make_enc_config(48000, 2, 128000);
        int16_t src[16 * 1024 * 2];
        int16_t out[16 * 1024 * 2];
        uint8_t au[8192];
        int f, ch;
        ecfg.pns_mode = RIN_MEDIA_AAC_PNS_FORCE;
        CHECK(rig_init(&r, &ecfg) == RIN_MEDIA_AAC_DECODE_OK);
        fill_pcm(src, 10, 2, 48000, 16);
        for (f = 0; f < 16; ++f) {
            size_t written = 0;
            int rc = rin_media_aac_encode_frame(
                &r.enc, src + (size_t)f * 2048, au, sizeof au,
                &written);
            CHECK(rc == RIN_MEDIA_AAC_ENCODE_OK);
            rc = rin_media_aac_decode_frame(
                &r.dec, au, written, out + (size_t)f * 2048,
                sizeof(int16_t) * 2048, NULL, NULL);
            CHECK(rc == RIN_MEDIA_AAC_DECODE_OK);
        }
        for (ch = 0; ch < 2; ++ch) {
            double es = 0.0, ed = 0.0;
            long i;
            /* decoded frame i+1 vs source frame i, steady region */
            for (i = 2048; i < 15 * 1024; ++i) {
                double s = src[i * 2 + ch];
                double d = out[(i + 1024) * 2 + ch];
                es += s * s;
                ed += d * d;
            }
            CHECK(fabs(10.0 * log10(ed / es)) < 1.5);
        }
        rig_free(&r);
    }

    /* ---- determinism + reset equivalence (PNS stream) ---- */
    {
        Rig r;
        RinMediaAacEncodeConfigV1 ecfg =
            make_enc_config(48000, 2, 128000);
        int16_t src[6 * 1024 * 2];
        int16_t pass_a[6 * 1024 * 2];
        int16_t pass_b[6 * 1024 * 2];
        uint8_t aus[6][8192];
        size_t au_len[6];
        int f;
        ecfg.pns_mode = RIN_MEDIA_AAC_PNS_FORCE;
        CHECK(rig_init(&r, &ecfg) == RIN_MEDIA_AAC_DECODE_OK);
        fill_pcm(src, 10, 2, 48000, 6);
        for (f = 0; f < 6; ++f) {
            au_len[f] = 0;
            CHECK(rin_media_aac_encode_frame(
                      &r.enc, src + (size_t)f * 2048, aus[f],
                      sizeof aus[f], &au_len[f]) ==
                  RIN_MEDIA_AAC_ENCODE_OK);
        }
        for (f = 0; f < 6; ++f)
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, aus[f], au_len[f],
                      pass_a + (size_t)f * 2048,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
        rin_media_aac_decode_reset(&r.dec);
        for (f = 0; f < 6; ++f)
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, aus[f], au_len[f],
                      pass_b + (size_t)f * 2048,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
        CHECK(memcmp(pass_a, pass_b, sizeof pass_a) == 0);
        /* mid-stream flush: reset, decode frames 4 and 5; frame 5
         * must be bit-identical to the linear pass (frame 4
         * rebuilds the overlap; PNS is seeded per AU). */
        rin_media_aac_decode_reset(&r.dec);
        {
            int16_t tail[2 * 1024 * 2];
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, aus[4], au_len[4], tail,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, aus[5], au_len[5], tail + 2048,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
            CHECK(memcmp(tail + 2048, pass_a + (size_t)5 * 2048,
                         sizeof(int16_t) * 2048) == 0);
        }
        /* error recovery: a truncated frame errors; the next good
         * frame still decodes (synthesised against the zeroed
         * overlap tail, so it differs from the linear pass), and
         * the frame after that is bit-identical to the linear
         * pass again -- the failure poisons exactly one frame of
         * overlap history. */
        rin_media_aac_decode_reset(&r.dec);
        {
            int16_t rec[4 * 1024 * 2];
            int rc;
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, aus[0], au_len[0], rec,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
            rc = rin_media_aac_decode_frame(
                &r.dec, aus[1], au_len[1] / 2, rec + 2048,
                sizeof(int16_t) * 2048, NULL, NULL);
            CHECK(rc != RIN_MEDIA_AAC_DECODE_OK);
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, aus[2], au_len[2], rec + 2 * 2048,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, aus[3], au_len[3], rec + 3 * 2048,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
            CHECK(memcmp(rec + 3 * 2048,
                         pass_a + (size_t)3 * 2048,
                         sizeof(int16_t) * 2048) == 0);
        }
        rig_free(&r);
    }

    /* ---- ADTS mode: same PCM as raw mode; raw-block count > 0
     * is refused ---- */
    {
        Rig r;
        RinMediaAacEncodeConfigV1 ecfg =
            make_enc_config(48000, 2, 128000);
        TestDecoder ad;
        int16_t src[4 * 1024 * 2];
        int16_t ref[4 * 1024 * 2];
        int16_t got[4 * 1024 * 2];
        uint8_t au[8192];
        int f;
        CHECK(rig_init(&r, &ecfg) == RIN_MEDIA_AAC_DECODE_OK);
        fill_pcm(src, 2, 2, 48000, 4);
        for (f = 0; f < 4; ++f) {
            size_t written = 0;
            CHECK(rin_media_aac_encode_frame(
                      &r.enc, src + (size_t)f * 2048, au, sizeof au,
                      &written) == RIN_MEDIA_AAC_ENCODE_OK);
            CHECK(rin_media_aac_decode_frame(
                      &r.dec, au, written, ref + (size_t)f * 2048,
                      sizeof(int16_t) * 2048, NULL, NULL) ==
                  RIN_MEDIA_AAC_DECODE_OK);
        }
        /* a fresh encoder over the same input produces the same
         * AUs; wrap them in ADTS and decode through the ADTS API */
        {
            Rig r2;
            CHECK(rig_init(&r2, &ecfg) == RIN_MEDIA_AAC_DECODE_OK);
            memset(&ad, 0, sizeof ad);
            {
                RinMediaAacDecodeConfigV1 dcfg;
                size_t need;
                memset(&dcfg, 0, sizeof dcfg);
                dcfg.struct_size = sizeof dcfg;
                dcfg.abi_version = RIN_MEDIA_AAC_DECODE_ABI_V1;
                need = rin_media_aac_decode_scratch_size(&dcfg);
                ad.scratch = (uint8_t*)malloc(need);
                CHECK(ad.scratch != NULL);
                CHECK(rin_media_aac_decode_init(&ad.dec, ad.scratch,
                                                need, &dcfg) == 1);
                CHECK(rin_media_aac_decode_configure_adts(&ad.dec) ==
                      RIN_MEDIA_AAC_DECODE_OK);
            }
            for (f = 0; f < 4; ++f) {
                size_t written = 0;
                RinMediaAacDecodedFrameV1 info;
                CHECK(rin_media_aac_encode_adts_frame(
                          &r2.enc, src + (size_t)f * 2048, au,
                          sizeof au, &written) ==
                      RIN_MEDIA_AAC_ENCODE_OK);
                memset(&info, 0, sizeof info);
                info.struct_size = sizeof info;
                CHECK(rin_media_aac_decode_adts_frame(
                          &ad.dec, au, written,
                          got + (size_t)f * 2048,
                          sizeof(int16_t) * 2048, &info, NULL) ==
                      RIN_MEDIA_AAC_DECODE_OK);
                CHECK(info.channels == 2u);
                CHECK(info.sample_rate == 48000u);
                if (f == 0) {
                    /* num_raw_data_blocks = 1 is outside the
                     * subset (header bytes 5/6 carry it) */
                    uint8_t patched[8192];
                    memcpy(patched, au, written);
                    patched[6] = (uint8_t)((patched[6] & 0xFCu) | 1u);
                    CHECK(rin_media_aac_decode_adts_frame(
                              &ad.dec, patched, written, got,
                              sizeof(int16_t) * 2048, NULL, NULL) ==
                          RIN_MEDIA_AAC_DECODE_UNSUPPORTED);
                }
            }
            CHECK(memcmp(ref, got, sizeof ref) == 0);
            free(ad.scratch);
            rig_free(&r2);
        }
        rig_free(&r);
    }

    /* ---- typed error cases ---- */
    {
        TestDecoder td;
        static const uint8_t asc_aot1[2] = {0x99, 0x00}; /* AOT 1 */
        static const uint8_t asc_lc[2] = {0x11, 0x90};   /* LC 48k 2ch */
        uint8_t garbage[64];
        int16_t out[1024 * 2];
        int rc, i;
        rc = td_init(&td, asc_aot1, sizeof asc_aot1);
        CHECK(rc == RIN_MEDIA_AAC_DECODE_UNSUPPORTED);
        td_free(&td);
        CHECK(td_init(&td, asc_lc, sizeof asc_lc) ==
              RIN_MEDIA_AAC_DECODE_OK);
        for (i = 0; i < (int)sizeof garbage; ++i)
            garbage[i] = 0xFFu;
        rc = rin_media_aac_decode_frame(&td.dec, garbage,
                                        sizeof garbage, out,
                                        sizeof out, NULL, NULL);
        CHECK(rc == RIN_MEDIA_AAC_DECODE_CORRUPT ||
              rc == RIN_MEDIA_AAC_DECODE_UNSUPPORTED);
        rc = rin_media_aac_decode_frame(&td.dec, garbage, 0, out,
                                        sizeof out, NULL, NULL);
        CHECK(rc != RIN_MEDIA_AAC_DECODE_OK);
        /* a coupling channel element is refused, typed */
        {
            BitWriter bw;
            memset(&bw, 0, sizeof bw);
            bw_bits(&bw, 2u, 3); /* CCE id */
            bw_bits(&bw, 0u, 4);
            bw_bits(&bw, 0u, 16);
            rc = rin_media_aac_decode_frame(&td.dec, bw.buf,
                                            bw_bytes(&bw), out,
                                            sizeof out, NULL, NULL);
            CHECK(rc == RIN_MEDIA_AAC_DECODE_UNSUPPORTED);
        }
        td_free(&td);
    }

    /* ---- PCE-defined layout: a stereo stream whose channel
     * configuration comes only from a program config element ---- */
    {
        Rig r;
        RinMediaAacEncodeConfigV1 ecfg =
            make_enc_config(48000, 2, 128000);
        static const uint8_t asc_cfg0[2] = {0x11, 0x80}; /* LC 48k ch0 */
        TestDecoder td;
        int16_t src[1024 * 2];
        int16_t ref[1024 * 2];
        /* a PCE-defined configuration requires capacity for the
         * maximum channel count until the PCE is parsed */
        int16_t got[1024 * 8];
        uint8_t au[8192];
        size_t au_size;
        long payload_bits;
        BitWriter bw;
        RinMediaAacDecodedFrameV1 info;
        int rc;
        CHECK(rig_init(&r, &ecfg) == RIN_MEDIA_AAC_DECODE_OK);
        fill_pcm(src, 2, 2, 48000, 1);
        au_size = encode_one(&r, src, au, sizeof au, ref, 2);
        payload_bits = find_payload_bits(&r.dec, au, au_size, ref, 2);
        CHECK(payload_bits > 0);
        CHECK(td_init(&td, asc_cfg0, sizeof asc_cfg0) ==
              RIN_MEDIA_AAC_DECODE_OK);
        memset(&bw, 0, sizeof bw);
        bw_bits(&bw, 5u, 3);  /* PCE id */
        bw_bits(&bw, 0u, 4);  /* tag */
        bw_bits(&bw, 1u, 2);  /* profile: LC */
        bw_bits(&bw, 3u, 4);  /* sampling index: 48 kHz */
        bw_bits(&bw, 1u, 4);  /* num_front */
        bw_bits(&bw, 1u, 1);  /* front is a CPE */
        bw_bits(&bw, 0u, 4);  /* front tag */
        bw_bits(&bw, 0u, 4);  /* num_side */
        bw_bits(&bw, 0u, 4);  /* num_back */
        bw_bits(&bw, 0u, 4);  /* num_lfe */
        bw_bits(&bw, 0u, 4);  /* num_assoc_data */
        bw_bits(&bw, 0u, 4);  /* num_valid_cc */
        bw_bits(&bw, 0u, 1);  /* mono mixdown present */
        bw_bits(&bw, 0u, 1);  /* stereo mixdown present */
        bw_bits(&bw, 0u, 1);  /* matrix mixdown present */
        bw_bits(&bw, 0u, 8);  /* comment bytes */
        if (payload_bits > 0)
            bw_stream(&bw, au, (size_t)payload_bits);
        bw_bits(&bw, 7u, 3); /* END */
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        rc = rin_media_aac_decode_frame(&td.dec, bw.buf, bw_bytes(&bw),
                                        got, sizeof got, &info, NULL);
        CHECK(rc == RIN_MEDIA_AAC_DECODE_OK);
        CHECK(info.channels == 2u);
        CHECK(memcmp(got, ref, sizeof ref) == 0);
        td_free(&td);
        rig_free(&r);
    }

    /* ---- 5.1 layout: SCE + CPE + CPE + a hand-built silent LFE,
     * assembled at the bit level under a config-6 ASC ---- */
    {
        Rig mono, stereo;
        RinMediaAacEncodeConfigV1 mcfg =
            make_enc_config(48000, 1, 64000);
        RinMediaAacEncodeConfigV1 scfg =
            make_enc_config(48000, 2, 128000);
        static const uint8_t asc_cfg6[2] = {0x11, 0xB0}; /* LC 48k 5.1 */
        TestDecoder td;
        int16_t src_m[1024], ref_m[1024];
        int16_t src_s1[1024 * 2], ref_s1[1024 * 2];
        int16_t src_s2[1024 * 2], ref_s2[1024 * 2];
        uint8_t au_m[8192], au_s1[8192], au_s2[8192];
        size_t sz_m, sz_s1, sz_s2;
        long pb_m, pb_s1, pb_s2;
        BitWriter bw;
        int16_t got[1024 * 6];
        RinMediaAacDecodedFrameV1 info;
        int rc, i;
        CHECK(rig_init(&mono, &mcfg) == RIN_MEDIA_AAC_DECODE_OK);
        CHECK(rig_init(&stereo, &scfg) == RIN_MEDIA_AAC_DECODE_OK);
        fill_pcm(src_m, 1, 1, 48000, 1);
        fill_pcm(src_s1, 2, 2, 48000, 1);
        fill_pcm(src_s2, 8, 2, 48000, 1);
        sz_m = encode_one(&mono, src_m, au_m, sizeof au_m, ref_m, 1);
        sz_s1 = encode_one(&stereo, src_s1, au_s1, sizeof au_s1,
                           ref_s1, 2);
        sz_s2 = encode_one(&stereo, src_s2, au_s2, sizeof au_s2,
                           ref_s2, 2);
        pb_m = find_payload_bits(&mono.dec, au_m, sz_m, ref_m, 1);
        pb_s1 = find_payload_bits(&stereo.dec, au_s1, sz_s1, ref_s1, 2);
        pb_s2 = find_payload_bits(&stereo.dec, au_s2, sz_s2, ref_s2, 2);
        CHECK(pb_m > 0 && pb_s1 > 0 && pb_s2 > 0);
        CHECK(td_init(&td, asc_cfg6, sizeof asc_cfg6) ==
              RIN_MEDIA_AAC_DECODE_OK);
        memset(&bw, 0, sizeof bw);
        if (pb_m > 0) bw_stream(&bw, au_m, (size_t)pb_m);
        if (pb_s1 > 0) bw_stream(&bw, au_s1, (size_t)pb_s1);
        if (pb_s2 > 0) bw_stream(&bw, au_s2, (size_t)pb_s2);
        /* silent LFE element: tag, global gain, ICS with
         * max_sfb 0, then the three tool-present flags clear */
        bw_bits(&bw, 3u, 3);  /* LFE id */
        bw_bits(&bw, 0u, 4);  /* tag */
        bw_bits(&bw, 0u, 8);  /* global gain */
        bw_bits(&bw, 0u, 1);  /* ICS reserved */
        bw_bits(&bw, 0u, 2);  /* window sequence: ONLY_LONG */
        bw_bits(&bw, 0u, 1);  /* window shape: sine */
        bw_bits(&bw, 0u, 6);  /* max_sfb 0 */
        bw_bits(&bw, 0u, 1);  /* predictor present */
        bw_bits(&bw, 0u, 1);  /* pulse present */
        bw_bits(&bw, 0u, 1);  /* TNS present */
        bw_bits(&bw, 0u, 1);  /* gain control present */
        bw_bits(&bw, 7u, 3);  /* END */
        memset(&info, 0, sizeof info);
        info.struct_size = sizeof info;
        memset(got, 0x55, sizeof got);
        rc = rin_media_aac_decode_frame(&td.dec, bw.buf, bw_bytes(&bw),
                                        got, sizeof got, &info, NULL);
        CHECK(rc == RIN_MEDIA_AAC_DECODE_OK);
        CHECK(info.channels == 6u);
        /* element order: SCE, CPE, CPE, LFE -> channels
         * [mono, s1 L, s1 R, s2 L, s2 R, LFE] */
        for (i = 0; i < 1024; ++i) {
            CHECK(got[i * 6 + 0] == ref_m[i]);
            CHECK(got[i * 6 + 1] == ref_s1[i * 2 + 0]);
            CHECK(got[i * 6 + 2] == ref_s1[i * 2 + 1]);
            CHECK(got[i * 6 + 3] == ref_s2[i * 2 + 0]);
            CHECK(got[i * 6 + 4] == ref_s2[i * 2 + 1]);
            CHECK(got[i * 6 + 5] == 0);
        }
        /* output span sized for fewer channels is refused */
        rc = rin_media_aac_decode_frame(&td.dec, bw.buf, bw_bytes(&bw),
                                        got, sizeof(int16_t) * 1024 * 2,
                                        NULL, NULL);
        CHECK(rc == RIN_MEDIA_AAC_DECODE_OUTPUT_TOO_SMALL);
        td_free(&td);
        rig_free(&mono);
        rig_free(&stereo);
    }

    /* ---- robustness sweep: truncations, bit flips, garbage.
     * Every call must return a typed status; the ASan/UBSan build
     * is the real assertion. ---- */
    {
        Rig r;
        RinMediaAacEncodeConfigV1 ecfg =
            make_enc_config(48000, 2, 128000);
        int16_t src[1024 * 2];
        int16_t out[1024 * 2];
        uint8_t au[8192];
        size_t au_size = 0;
        size_t len;
        int i;
        uint32_t rng = 0x12345678u;
        CHECK(rig_init(&r, &ecfg) == RIN_MEDIA_AAC_DECODE_OK);
        fill_pcm(src, 7, 2, 48000, 1);
        CHECK(rin_media_aac_encode_frame(&r.enc, src, au, sizeof au,
                                         &au_size) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        for (len = 0; len < au_size; ++len) {
            int rc = rin_media_aac_decode_frame(
                &r.dec, au, len, out, sizeof out, NULL, NULL);
            CHECK(rc != RIN_MEDIA_AAC_DECODE_OK);
            rin_media_aac_decode_reset(&r.dec);
        }
        for (i = 0; i < 600; ++i) {
            uint8_t mutated[8192];
            size_t bit = (size_t)((i * 37) % (int)(au_size * 8u));
            int rc;
            memcpy(mutated, au, au_size);
            mutated[bit >> 3] ^= (uint8_t)(0x80u >> (bit & 7u));
            rc = rin_media_aac_decode_frame(&r.dec, mutated, au_size,
                                            out, sizeof out, NULL,
                                            NULL);
            CHECK(rc == RIN_MEDIA_AAC_DECODE_OK ||
                  rc == RIN_MEDIA_AAC_DECODE_CORRUPT ||
                  rc == RIN_MEDIA_AAC_DECODE_UNSUPPORTED ||
                  rc == RIN_MEDIA_AAC_DECODE_LIMIT);
            rin_media_aac_decode_reset(&r.dec);
        }
        for (i = 0; i < 256; ++i) {
            uint8_t junk[512];
            size_t j, jlen;
            int rc;
            rng = rng * 1664525u + 1013904223u;
            jlen = (rng >> 16) % (sizeof junk + 1u);
            for (j = 0; j < jlen; ++j) {
                rng = rng * 1664525u + 1013904223u;
                junk[j] = (uint8_t)(rng >> 24);
            }
            rc = rin_media_aac_decode_frame(&r.dec, junk, jlen, out,
                                            sizeof out, NULL, NULL);
            CHECK(rc != RIN_MEDIA_AAC_DECODE_OK ||
                  jlen > au_size); /* garbage may parse by chance;
                                    * it must never crash */
            rin_media_aac_decode_reset(&r.dec);
        }
        rig_free(&r);
    }

    printf("aac_decode checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
