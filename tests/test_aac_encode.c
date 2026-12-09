/* SPDX-License-Identifier: MIT */
/* Standalone checks for the AAC-LC encoder (rinmedia_aac_encode.c):
 * config validation, AudioSpecificConfig round-trip through this
 * library's own ASC inspect, failure-atomic output handling,
 * determinism, per-frame bitrate caps, ADTS header shape, and a set
 * of deterministic test signals written as .adts + source .pcm
 * pairs (argv[1] = output directory). Bitstream conformance and
 * fidelity (reference-decoder SNR per signal) are verified
 * separately against those files with the reference decoder, the
 * same split the MP4 muxer test uses. */
#include "rinmedia_aac.h"
#include "rinmedia_aac_encode.h"
#include "rinmedia_aac_tables.h"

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

static RinMediaAacEncodeConfigV1 make_config(uint32_t rate,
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

typedef struct TestEncoder {
    RinMediaAacEncoderV1 enc;
    uint8_t* scratch;
} TestEncoder;

static int test_encoder_init(TestEncoder* te, uint32_t rate,
                             uint32_t channels, uint32_t bitrate)
{
    RinMediaAacEncodeConfigV1 cfg = make_config(rate, channels, bitrate);
    size_t need = rin_media_aac_encode_scratch_size(&cfg);
    memset(te, 0, sizeof *te);
    te->scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (te->scratch == NULL) return -1;
    return rin_media_aac_encode_init(&te->enc, &cfg, te->scratch, need);
}

/* ---- signal generators (deterministic; normalized double) ---- */

/* Stateless hash noise in [-1, 1), a function of the sample
 * index only (the same construction as kind 10's, but shared
 * between channels so the intensity signals below can build
 * correlated content from it). */
static double hash_noise(long n)
{
    uint32_t h = (uint32_t)n * 2654435761u;
    h ^= h >> 15;
    h *= 2246822519u;
    h ^= h >> 13;
    return (double)(h >> 8) / 8388608.0 - 1.0;
}

/* One-zero highpassed hash noise: the difference of consecutive
 * hash values, which concentrates the energy in the high
 * frequencies the intensity signals exercise. */
static double hf_noise(long n)
{
    return 0.5 * (hash_noise(n) - hash_noise(n - 1));
}

static double gen_sample(int kind, int ch, long n, uint32_t rate)
{
    const double t = (double)n / (double)rate;
    switch (kind) {
    case 0: /* silence */
        return 0.0;
    case 1: /* 1 kHz sine, -6 dBFS */
        return 0.5 * sin(2.0 * 3.141592653589793 * 1000.0 * t);
    case 2: /* stereo: L 440 Hz -6 dB, R 1760 Hz -12 dB */
        return ch == 0 ?
            0.5 * sin(2.0 * 3.141592653589793 * 440.0 * t) :
            0.25 * sin(2.0 * 3.141592653589793 * 1760.0 * t);
    case 3: /* log sweep 200 -> 12000 Hz over the signal, -6 dB */
        {
            double dur = 16.0 * 1024.0 / (double)rate;
            double f = 200.0 * pow(60.0, t / dur);
            double phase = 2.0 * 3.141592653589793 * 200.0 * dur /
                log(60.0) * (pow(60.0, t / dur) - 1.0) /
                (2.0 * 3.141592653589793);
            (void)phase;
            /* instantaneous phase by integrating frequency */
            {
                double ph = 2.0 * 3.141592653589793 * 200.0 *
                    (dur / log(60.0)) * (pow(60.0, t / dur) - 1.0);
                (void)f;
                return 0.5 * sin(ph);
            }
        }
    case 4: /* click train: impulse every 2048 samples */
        return (n % 2048) == 0 ? 0.9 : 0.0;
    case 5: /* 300 Hz sine near full scale */
        return 0.94 * sin(2.0 * 3.141592653589793 * 300.0 * t);
    case 6: /* 1 kHz sine at -60 dBFS */
        return 0.001 * sin(2.0 * 3.141592653589793 * 1000.0 * t);
    case 7: /* sawtooth ramp, period 2048 samples (L up, R down);
             * the dense-spectrum signal of the quality harness */
        {
            double v = (double)((n % 2048) - 1024) / 32768.0;
            return ch == 0 ? v : -v;
        }
    case 8: /* dual mono: identical tonal mix in both channels */
        return 0.4 * sin(2.0 * 3.141592653589793 * 700.0 * t) +
               0.3 * sin(2.0 * 3.141592653589793 * 1540.0 * t);
    case 9: /* centre-heavy: a common mix plus small independent
             * components per channel */
        {
            double common =
                0.45 * sin(2.0 * 3.141592653589793 * 500.0 * t) +
                0.2 * sin(2.0 * 3.141592653589793 * 1500.0 * t);
            double own = 0.05 * sin(2.0 * 3.141592653589793 *
                                    (ch == 0 ? 317.0 : 2917.0) * t);
            return common + own;
        }
    case 10: /* uncorrelated noise, independent per channel
              * (stateless sample hash) */
        {
            uint32_t h = (uint32_t)(n * 2 + ch) * 2654435761u;
            h ^= h >> 15;
            h *= 2246822519u;
            h ^= h >> 13;
            return 0.6 * ((double)(h >> 8) / 8388608.0 - 1.0);
        }
    case 11: /* anti-phase: R = -L */
        {
            double v =
                0.4 * sin(2.0 * 3.141592653589793 * 880.0 * t) +
                0.25 * sin(2.0 * 3.141592653589793 * 2640.0 * t);
            return ch == 0 ? v : -v;
        }
    case 12: /* intensity (a): correlated high-frequency noise
             * bursts panned about -6 dB to the right (R = L / 2),
             * gated 2048 samples on / 2048 at low level */
        {
            double env = ((n / 2048) % 2 == 0) ? 1.0 : 0.15;
            double v = hf_noise(n) * env;
            return ch == 0 ? 0.55 * v : 0.28 * v;
        }
    case 13: /* intensity (b): a tonal sweep 6 -> 14 kHz panned
             * right (R at about -7 dB, same phase) */
        {
            double dur = 16.0 * 1024.0 / (double)rate;
            double ratio = 14000.0 / 6000.0;
            double ph = 2.0 * 3.141592653589793 * 6000.0 *
                (dur / log(ratio)) * (pow(ratio, t / dur) - 1.0);
            return (ch == 0 ? 0.5 : 0.22) * sin(ph);
        }
    case 14: /* intensity (c): music-like mix -- a centred low
             * end (300 + 700 Hz, identical in both channels)
             * under continuous panned high-frequency detail
             * (correlated HF noise at -6 dB right, plus an
             * 8 kHz tone panned the other way) */
        {
            double low =
                0.35 * sin(2.0 * 3.141592653589793 * 300.0 * t) +
                0.25 * sin(2.0 * 3.141592653589793 * 700.0 * t);
            double hf = hf_noise(n);
            double tone = sin(2.0 * 3.141592653589793 * 8000.0 * t);
            if (ch == 0) return low + 0.30 * hf + 0.10 * tone;
            return low + 0.15 * hf + 0.18 * tone;
        }
    case 15: /* intensity (d): out-of-phase HF noise bursts
             * (R = -0.84 * the common source against L's 0.5)
             * over a quiet centred tone: exercises the inverted
             * intensity book */
        {
            double env = ((n / 2048) % 2 == 0) ? 1.0 : 0.15;
            double v = hf_noise(n) * env;
            double low = 0.1 * sin(2.0 * 3.141592653589793 *
                                   500.0 * t);
            return low + (ch == 0 ? 0.50 * v : -0.42 * v);
        }
    default:
        return 0.0;
    }
}

static void fill_pcm(int16_t* pcm, int kind, uint32_t channels,
                     uint32_t rate, long first, int count)
{
    int i;
    uint32_t ch;
    for (i = 0; i < count; ++i) {
        for (ch = 0u; ch < channels; ++ch) {
            double v = gen_sample(kind, (int)ch, first + i, rate);
            long s = lrint(v * 32767.0);
            if (s > 32767) s = 32767;
            if (s < -32768) s = -32768;
            pcm[(size_t)i * channels + ch] = (int16_t)s;
        }
    }
}

static int write_file(const char* dir, const char* name,
                      const void* data, size_t bytes)
{
    char path[1024];
    FILE* f;
    snprintf(path, sizeof path, "%s/%s", dir, name);
    f = fopen(path, "wb");
    if (f == NULL) return -1;
    if (bytes != 0u && fwrite(data, 1u, bytes, f) != bytes) {
        fclose(f);
        return -1;
    }
    fclose(f);
    return 0;
}

/* Encode `frames` frames of a generated signal, appending ADTS
 * packets to adts (capacity-checked by the caller) and the source
 * PCM to pcm_out. Returns 0 or a negative status. */
static int encode_signal(TestEncoder* te, int kind, uint32_t channels,
                         uint32_t rate, int frames,
                         uint8_t* adts, size_t adts_cap, size_t* adts_len,
                         int16_t* pcm_out)
{
    int i;
    *adts_len = 0u;
    for (i = 0; i < frames; ++i) {
        int16_t frame[2048];
        size_t written = 0u;
        int status;
        fill_pcm(frame, kind, channels, rate, (long)i * 1024, 1024);
        memcpy(pcm_out + (size_t)i * 1024 * channels, frame,
               1024u * channels * sizeof(int16_t));
        status = rin_media_aac_encode_adts_frame(
            &te->enc, frame, adts + *adts_len, adts_cap - *adts_len,
            &written);
        if (status != RIN_MEDIA_AAC_ENCODE_OK) return status;
        *adts_len += written;
    }
    return 0;
}

/* ---- window switching (slice 7 step 1) ---- */

/* Extract the window_sequence field from one raw frame: SCE
 * carries ics_info after global_gain; CPE carries it after the
 * common_window bit. */
static int frame_seq(const uint8_t* raw, uint32_t channels)
{
    int pos = channels == 1u ? 3 + 4 + 8 + 1 : 3 + 4 + 1 + 1;
    int byte = pos / 8;
    int shift = 6 - (pos % 8);
    return (raw[byte] >> shift) & 3;
}

static int legal_transition(int prev, int next)
{
    switch (prev) {
    case 0: return next == 0 || next == 1; /* ONLY_LONG */
    case 1: return next == 2;              /* LONG_START -> SHORT */
    case 2: return next == 2 || next == 3; /* SHORT -> SHORT/STOP */
    case 3: return next == 0 || next == 1; /* LONG_STOP */
    }
    return 0;
}

static int test_encoder_init_wm(TestEncoder* te, uint32_t rate,
                                uint32_t channels, uint32_t bitrate,
                                uint32_t wm)
{
    RinMediaAacEncodeConfigV1 cfg = make_config(rate, channels, bitrate);
    size_t need;
    cfg.window_mode = wm;
    need = rin_media_aac_encode_scratch_size(&cfg);
    memset(te, 0, sizeof *te);
    te->scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (te->scratch == NULL) return -1;
    return rin_media_aac_encode_init(&te->enc, &cfg, te->scratch, need);
}

/* Encode `frames` frames of one harness signal kind, collecting
 * the window sequence of each frame. */
static void collect_seqs(int kind, uint32_t rate, uint32_t channels,
                         uint32_t br, uint32_t wm, int frames,
                         int* seqs_out)
{
    TestEncoder te;
    int16_t frame[2048];
    uint8_t out[8192];
    int i;
    CHECK(test_encoder_init_wm(&te, rate, channels, br, wm) == 0);
    for (i = 0; i < frames; ++i) {
        size_t w = 0u;
        fill_pcm(frame, kind, channels, rate, (long)i * 1024, 1024);
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                         sizeof out, &w) == 0);
        CHECK(w > 0u);
        seqs_out[i] = frame_seq(out, channels);
    }
    free(te.scratch);
}

static void test_window_switching(void)
{
    int seqs[20];
    int i, shorts;

    /* Invalid window_mode is rejected. */
    {
        RinMediaAacEncodeConfigV1 cfg = make_config(48000u, 2u, 96000u);
        cfg.window_mode = 3u;
        CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);
        CHECK(rin_media_aac_encode_scratch_size(&cfg) == 0u);
    }

    /* Steady tonal signals stay ONLY_LONG in automatic mode. */
    collect_seqs(1, 48000u, 2u, 96000u, RIN_MEDIA_AAC_WINDOW_AUTO,
                 16, seqs);
    for (i = 0; i < 16; ++i) CHECK(seqs[i] == 0);
    collect_seqs(5, 48000u, 2u, 96000u, RIN_MEDIA_AAC_WINDOW_AUTO,
                 16, seqs);
    for (i = 0; i < 16; ++i) CHECK(seqs[i] == 0);
    collect_seqs(3, 48000u, 1u, 96000u, RIN_MEDIA_AAC_WINDOW_AUTO,
                 16, seqs);
    for (i = 0; i < 16; ++i) CHECK(seqs[i] == 0);

    /* Forced long: even the click train never switches. */
    collect_seqs(4, 48000u, 2u, 96000u,
                 RIN_MEDIA_AAC_WINDOW_FORCE_LONG, 16, seqs);
    for (i = 0; i < 16; ++i) CHECK(seqs[i] == 0);

    /* Forced short: a steady sine cycles LONG_START, then
     * EIGHT_SHORT continuously. */
    collect_seqs(1, 48000u, 2u, 96000u,
                 RIN_MEDIA_AAC_WINDOW_FORCE_SHORT, 6, seqs);
    CHECK(seqs[0] == 1);
    for (i = 1; i < 6; ++i) CHECK(seqs[i] == 2);

    /* Automatic clicks: legal transitions throughout, the first
     * frame is a LONG_START and short frames actually occur. */
    collect_seqs(4, 48000u, 2u, 96000u, RIN_MEDIA_AAC_WINDOW_AUTO,
                 16, seqs);
    CHECK(seqs[0] == 1);
    shorts = 0;
    for (i = 0; i < 16; ++i) {
        if (seqs[i] == 2) ++shorts;
        if (i > 0) CHECK(legal_transition(seqs[i - 1], seqs[i]));
    }
    CHECK(shorts >= 2);

    /* Transient mid-stream: quiet steady tone, clicks added on
     * top for four frames, then tone again. The encoder must
     * leave ONLY_LONG, visit EIGHT_SHORT, and return to
     * ONLY_LONG, with every transition legal. */
    {
        TestEncoder te;
        int16_t frame[2048];
        uint8_t out[8192];
        CHECK(test_encoder_init_wm(&te, 48000u, 2u, 128000u,
                                   RIN_MEDIA_AAC_WINDOW_AUTO) == 0);
        for (i = 0; i < 20; ++i) {
            size_t w = 0u;
            int n;
            for (n = 0; n < 1024; ++n) {
                long g = (long)i * 1024 + n;
                double v = 0.03 * sin(2.0 * 3.141592653589793 *
                                      1000.0 * (double)g / 48000.0);
                if (i >= 8 && i < 12 && (g % 2048) == 0) v += 0.9;
                frame[n * 2] = (int16_t)lrint(v * 32767.0);
                frame[n * 2 + 1] = frame[n * 2];
            }
            CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                             sizeof out, &w) == 0);
            seqs[i] = frame_seq(out, 2u);
        }
        free(te.scratch);
        CHECK(seqs[0] == 0);
        CHECK(seqs[8] == 1);  /* LONG_START on the first click */
        CHECK(seqs[9] == 2);  /* then EIGHT_SHORT */
        shorts = 0;
        for (i = 0; i < 20; ++i) {
            if (seqs[i] == 2) ++shorts;
            if (i > 0) CHECK(legal_transition(seqs[i - 1], seqs[i]));
        }
        CHECK(shorts >= 1);
        CHECK(seqs[19] == 0); /* back to ONLY_LONG */
    }
}

/* ---- bit reservoir (slice 7 step 2) ---- */

static void fill_noise(int16_t* frame, uint32_t channels, uint32_t seed)
{
    uint32_t state = seed;
    int i;
    for (i = 0; i < 1024 * (int)channels; ++i) {
        state = state * 1664525u + 1013904223u;
        frame[i] = (int16_t)(state >> 17);
    }
}

static void test_reservoir(void)
{
    int16_t silence[2048];
    int16_t noise[2048];
    uint8_t out[8192];
    size_t w_fresh = 0u, w_burst = 0u, w_next = 0u, w = 0u;
    int i;

    memset(silence, 0, sizeof silence);
    fill_noise(noise, 2u, 0x12345678u);

    /* The same loud noise frame, encoded by a fresh encoder
     * (empty reservoir) and by an encoder that first banked 32
     * silence frames: the banked bits must make the burst frame
     * strictly larger, without exceeding the 6144 bits/ch cap. */
    {
        TestEncoder te;
        CHECK(test_encoder_init(&te, 48000u, 2u, 128000u) == 0);
        CHECK(rin_media_aac_encode_frame(&te.enc, noise, out,
                                         sizeof out, &w_fresh) == 0);
        free(te.scratch);
    }
    {
        TestEncoder te;
        CHECK(test_encoder_init(&te, 48000u, 2u, 128000u) == 0);
        for (i = 0; i < 32; ++i) {
            CHECK(rin_media_aac_encode_frame(&te.enc, silence, out,
                                             sizeof out, &w) == 0);
            /* Pure silence with a silent history stays tiny even
             * though the reservoir is filling up: the reservoir
             * raises the budget ceiling, not the spend. */
            CHECK(w <= 16u);
        }
        CHECK(rin_media_aac_encode_frame(&te.enc, noise, out,
                                         sizeof out, &w_burst) == 0);
        CHECK(w_burst > w_fresh);
        CHECK(w_burst * 8u <= 6144u * 2u);
        /* The burst drained the reservoir: the next loud frame
         * gets strictly less than the burst frame did. */
        fill_noise(noise, 2u, 0x9abcdef0u);
        CHECK(rin_media_aac_encode_frame(&te.enc, noise, out,
                                         sizeof out, &w_next) == 0);
        CHECK(w_next < w_burst);
        free(te.scratch);
    }

    /* Adversarial alternation at 64 kbit/s per channel: 100
     * frames of silence / full-scale noise. Every frame respects
     * the hard cap, silence frames stay tiny, and the cumulative
     * spend never exceeds frames * average (the reservoir
     * invariant: fullness never goes negative). avg = 2730 bits,
     * reservoir capacity = 12288 - 2730 bits. */
    {
        TestEncoder te;
        size_t cumulative = 0u;
        CHECK(test_encoder_init(&te, 48000u, 2u, 64000u) == 0);
        for (i = 0; i < 100; ++i) {
            if (i % 2 == 0) {
                CHECK(rin_media_aac_encode_frame(
                          &te.enc, silence, out, sizeof out, &w) == 0);
                /* Only the first silence frame has a silent
                 * history; later ones still code the previous
                 * noise frame's MDCT tail, so they are not tiny --
                 * the cap and cumulative checks below are the
                 * invariant for them. */
                if (i == 0) CHECK(w <= 16u);
            } else {
                fill_noise(noise, 2u, 0x12345678u + (uint32_t)i);
                CHECK(rin_media_aac_encode_frame(
                          &te.enc, noise, out, sizeof out, &w) == 0);
            }
            CHECK(w * 8u <= 6144u * 2u + 7u);
            cumulative += w * 8u;
            CHECK(cumulative <= (size_t)(i + 1) * 2730u);
        }
        free(te.scratch);
    }
}

/* ---- TNS (slice 8) ---- */

static int test_encoder_init_tns(TestEncoder* te, uint32_t rate,
                                 uint32_t channels, uint32_t bitrate,
                                 uint32_t wm, uint32_t tns)
{
    RinMediaAacEncodeConfigV1 cfg = make_config(rate, channels, bitrate);
    size_t need;
    cfg.window_mode = wm;
    cfg.tns_mode = tns;
    /* The TNS tests pin the pre-TNS behaviour; M/S stereo and
     * PNS (slice 9) are separate tools with their own tests
     * below, so both are held off here to keep these golden
     * hashes about TNS only. Intensity stereo (slice 20) is
     * held off for the same reason: it engages on the click
     * train's correlated high bands and would move that hash. */
    cfg.ms_mode = RIN_MEDIA_AAC_MS_OFF;
    cfg.pns_mode = RIN_MEDIA_AAC_PNS_OFF;
    cfg.intensity_mode = RIN_MEDIA_AAC_INTENSITY_OFF;
    need = rin_media_aac_encode_scratch_size(&cfg);
    memset(te, 0, sizeof *te);
    te->scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (te->scratch == NULL) return -1;
    return rin_media_aac_encode_init(&te->enc, &cfg, te->scratch, need);
}

/* FNV-1a 64 over the raw frames of one harness signal encoded
 * with the given window/TNS modes; optionally copies the frames
 * out for byte comparison. */
static uint64_t hash_signal(int kind, uint32_t rate, uint32_t channels,
                            uint32_t br, uint32_t wm, uint32_t tns,
                            int frames, uint8_t* out_all,
                            size_t* out_len)
{
    TestEncoder te;
    uint64_t h = 1469598103934665603ull;
    size_t total = 0u;
    int i;
    CHECK(test_encoder_init_tns(&te, rate, channels, br, wm, tns) == 0);
    for (i = 0; i < frames; ++i) {
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u, k;
        fill_pcm(frame, kind, channels, rate, (long)i * 1024, 1024);
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                         sizeof out, &w) == 0);
        CHECK(w > 0u);
        for (k = 0u; k < w; ++k) {
            h ^= out[k];
            h *= 1099511628211ull;
        }
        if (out_all != NULL) {
            memcpy(out_all + total, out, w);
            total += w;
        }
    }
    free(te.scratch);
    if (out_len != NULL) *out_len = total;
    return h;
}

static void test_tns(void)
{
    RinMediaAacEncodeConfigV1 cfg;
    size_t i;

    /* Config validation: tns_mode above FORCE_ON is rejected. */
    cfg = make_config(48000u, 2u, 128000u);
    cfg.tns_mode = 3u;
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);
    CHECK(rin_media_aac_encode_scratch_size(&cfg) == 0u);
    cfg.tns_mode = RIN_MEDIA_AAC_TNS_FORCE_ON;
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 1);

    /* The standard's quantized reflection-coefficient tables
     * must stay inside the stable region: every entry satisfies
     * |k| < 1, so every transmitted filter is stable by
     * construction. */
    CHECK(sizeof rin_aac_tns_coef_3 /
          sizeof rin_aac_tns_coef_3[0] == 8u);
    CHECK(sizeof rin_aac_tns_coef_4 /
          sizeof rin_aac_tns_coef_4[0] == 16u);
    for (i = 0u; i < 8u; ++i)
        CHECK(rin_aac_tns_coef_3[i] > -1.0 && rin_aac_tns_coef_3[i] < 1.0);
    for (i = 0u; i < 16u; ++i)
        CHECK(rin_aac_tns_coef_4[i] > -1.0 && rin_aac_tns_coef_4[i] < 1.0);
    for (i = 0u; i < 13u; ++i) {
        CHECK(rin_aac_tns_max_bands_1024[i] >= 1 &&
              rin_aac_tns_max_bands_1024[i] <= 51);
        CHECK(rin_aac_tns_max_bands_128[i] >= 1 &&
              rin_aac_tns_max_bands_128[i] <= 14);
    }

    /* Forced-off golden hashes over the raw frames of the
     * harness signals. Captured from the slice-7 library and
     * regenerated in slice 15: the allocation refinement moves
     * per-band scalefactors on unshaped frames, so every
     * non-silent TNS-off stream's bytes legitimately change
     * (the silence hash is unchanged -- it has no coded bands
     * to refine). Slice 17 regenerated ONLY the clicks hash:
     * its stream is the one golden configuration whose refined
     * frames drifted under the pre-fix accounting (4 of 16
     * frames, up to 63 bits, measured with the instrumented
     * pre-fix encoder); every other configuration measured zero
     * drift and its hash is unchanged, as the fix requires. */
    CHECK(hash_signal(1, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL) ==
          0x5b71fe00c3032372ull); /* sine1k */
    CHECK(hash_signal(4, 48000u, 2u, 96000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL) ==
          0xdd67e2dd3cf909f0ull); /* clicks */
    CHECK(hash_signal(0, 48000u, 2u, 64000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 8, NULL, NULL) ==
          0x72ba407dcb522da3ull); /* silence */
    CHECK(hash_signal(3, 48000u, 1u, 96000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL) ==
          0xbae604f62109faa5ull); /* sweep */
    CHECK(hash_signal(5, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL) ==
          0xb9a838cbe6616836ull); /* fullscale */
    CHECK(hash_signal(2, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL) ==
          0x5122ea4f4f8010d8ull); /* stereo */
    CHECK(hash_signal(6, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL) ==
          0x1b324f1af05ca731ull); /* lowlevel */
    CHECK(hash_signal(1, 44100u, 1u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL) ==
          0xa4f2c4f3ad0644cbull); /* mono44 */

    /* Auto mode leaves a clean tonal signal byte-identical to
     * off (the gate keeps TNS off non-bit-constrained frames),
     * and silence stays tiny with TNS in auto mode. */
    {
        static uint8_t off_bytes[16 * 8192];
        static uint8_t auto_bytes[16 * 8192];
        size_t off_len = 0u, auto_len = 0u;
        uint64_t h_off = hash_signal(1, 48000u, 2u, 128000u, 0u,
                                     RIN_MEDIA_AAC_TNS_OFF, 16,
                                     off_bytes, &off_len);
        uint64_t h_auto = hash_signal(1, 48000u, 2u, 128000u, 0u,
                                      RIN_MEDIA_AAC_TNS_AUTO, 16,
                                      auto_bytes, &auto_len);
        CHECK(h_auto == h_off);
        CHECK(auto_len == off_len);
        CHECK(memcmp(auto_bytes, off_bytes, off_len) == 0);
    }
    {
        TestEncoder te;
        int16_t silence[2048];
        uint8_t out[8192];
        size_t w = 0u;
        int f;
        memset(silence, 0, sizeof silence);
        CHECK(test_encoder_init_tns(&te, 48000u, 2u, 64000u, 0u,
                                    RIN_MEDIA_AAC_TNS_AUTO) == 0);
        for (f = 0; f < 4; ++f) {
            CHECK(rin_media_aac_encode_frame(&te.enc, silence, out,
                                             sizeof out, &w) == 0);
            CHECK(w <= 16u);
        }
        free(te.scratch);
    }

    /* Auto mode engages on the dense, bit-constrained sawtooth
     * pattern (output differs from off), and force-on emits TNS
     * on long frames (pattern, auto windows) and on short frames
     * (clicks with the window sequence forced short). External
     * conformance of the emitted syntax -- the reference decoder
     * reconstructing forced-on long and short streams with zero
     * errors -- is verified against the harness files, the same
     * split as the rest of this suite. */
    CHECK(hash_signal(7, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_AUTO, 16, NULL, NULL) !=
          hash_signal(7, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL));
    CHECK(hash_signal(7, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_FORCE_ON, 16, NULL, NULL) !=
          hash_signal(7, 48000u, 2u, 128000u, 0u,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL));
    CHECK(hash_signal(4, 48000u, 2u, 96000u,
                      RIN_MEDIA_AAC_WINDOW_FORCE_SHORT,
                      RIN_MEDIA_AAC_TNS_FORCE_ON, 16, NULL, NULL) !=
          hash_signal(4, 48000u, 2u, 96000u,
                      RIN_MEDIA_AAC_WINDOW_FORCE_SHORT,
                      RIN_MEDIA_AAC_TNS_OFF, 16, NULL, NULL));

    /* The reservoir invariants hold with TNS in auto and in
     * force-on mode: the slice-7 adversarial alternation
     * (silence / full-scale noise at 64 kbit/s per channel),
     * per-frame hard cap and cumulative spend. */
    {
        uint32_t modes[2] = { RIN_MEDIA_AAC_TNS_AUTO,
                              RIN_MEDIA_AAC_TNS_FORCE_ON };
        int m;
        for (m = 0; m < 2; ++m) {
            TestEncoder te;
            int16_t silence[2048];
            int16_t noise[2048];
            uint8_t out[8192];
            size_t w = 0u, cumulative = 0u;
            int f;
            memset(silence, 0, sizeof silence);
            CHECK(test_encoder_init_tns(&te, 48000u, 2u, 64000u, 0u,
                                        modes[m]) == 0);
            for (f = 0; f < 100; ++f) {
                if (f % 2 == 0) {
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, silence, out, sizeof out,
                              &w) == 0);
                } else {
                    fill_noise(noise, 2u, 0x12345678u + (uint32_t)f);
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, noise, out, sizeof out,
                              &w) == 0);
                }
                CHECK(w * 8u <= 6144u * 2u + 7u);
                cumulative += w * 8u;
                CHECK(cumulative <= (size_t)(f + 1) * 2730u);
            }
            free(te.scratch);
        }
    }
}

/* ---- M/S stereo (slice 9 step 1) ---- */

static int test_encoder_init_full(TestEncoder* te, uint32_t rate,
                                  uint32_t channels, uint32_t bitrate,
                                  uint32_t wm, uint32_t tns,
                                  uint32_t ms, uint32_t pns)
{
    RinMediaAacEncodeConfigV1 cfg = make_config(rate, channels, bitrate);
    size_t need;
    cfg.window_mode = wm;
    cfg.tns_mode = tns;
    cfg.ms_mode = ms;
    cfg.pns_mode = pns;
    need = rin_media_aac_encode_scratch_size(&cfg);
    memset(te, 0, sizeof *te);
    te->scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (te->scratch == NULL) return -1;
    return rin_media_aac_encode_init(&te->enc, &cfg, te->scratch, need);
}

/* Total raw bytes for `frames` frames of one harness signal. */
static size_t signal_bytes(int kind, uint32_t rate, uint32_t channels,
                           uint32_t br, uint32_t wm, uint32_t tns,
                           uint32_t ms, uint32_t pns, int frames,
                           uint64_t* hash_out)
{
    TestEncoder te;
    size_t total = 0u;
    uint64_t h = 1469598103934665603ull;
    int i;
    CHECK(test_encoder_init_full(&te, rate, channels, br, wm, tns,
                                 ms, pns) == 0);
    for (i = 0; i < frames; ++i) {
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u, k;
        fill_pcm(frame, kind, channels, rate, (long)i * 1024, 1024);
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                         sizeof out, &w) == 0);
        CHECK(w > 0u);
        total += w;
        for (k = 0u; k < w; ++k) {
            h ^= out[k];
            h *= 1099511628211ull;
        }
    }
    free(te.scratch);
    if (hash_out != NULL) *hash_out = h;
    return total;
}

static int bit_at(const uint8_t* raw, int pos)
{
    return (raw[pos / 8] >> (7 - (pos % 8))) & 1;
}

static int bits_at(const uint8_t* raw, int pos, int count)
{
    int v = 0, i;
    for (i = 0; i < count; ++i) v = (v << 1) | bit_at(raw, pos + i);
    return v;
}

static void test_ms(void)
{
    RinMediaAacEncodeConfigV1 cfg;
    size_t off_bytes, auto_bytes;
    uint64_t h_auto = 0u, h_off = 0u;

    /* Config validation: ms_mode above FORCE is rejected. */
    cfg = make_config(48000u, 2u, 128000u);
    cfg.ms_mode = 3u;
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);
    CHECK(rin_media_aac_encode_scratch_size(&cfg) == 0u);
    cfg.ms_mode = RIN_MEDIA_AAC_MS_FORCE;
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 1);

    /* Dual mono: M/S must win big -- the side channel is silent,
     * so the automatic stream is much smaller than L/R at the
     * same bitrate, and different from it. */
    off_bytes = signal_bytes(8, 48000u, 2u, 128000u, 0u,
                             RIN_MEDIA_AAC_TNS_OFF,
                             RIN_MEDIA_AAC_MS_OFF, RIN_MEDIA_AAC_PNS_OFF, 16, &h_off);
    auto_bytes = signal_bytes(8, 48000u, 2u, 128000u, 0u,
                              RIN_MEDIA_AAC_TNS_OFF,
                              RIN_MEDIA_AAC_MS_AUTO, RIN_MEDIA_AAC_PNS_OFF, 16, &h_auto);
    CHECK(auto_bytes < off_bytes);
    CHECK(auto_bytes * 4u < off_bytes * 3u);
    CHECK(h_auto != h_off);

    /* Anti-phase (M ~ 0): M/S wins as well, and the stream
     * decodes (external conformance) without assumptions on M. */
    off_bytes = signal_bytes(11, 48000u, 2u, 128000u, 0u,
                             RIN_MEDIA_AAC_TNS_OFF,
                             RIN_MEDIA_AAC_MS_OFF, RIN_MEDIA_AAC_PNS_OFF, 16, NULL);
    auto_bytes = signal_bytes(11, 48000u, 2u, 128000u, 0u,
                              RIN_MEDIA_AAC_TNS_OFF,
                              RIN_MEDIA_AAC_MS_AUTO, RIN_MEDIA_AAC_PNS_OFF, 16, NULL);
    CHECK(auto_bytes < off_bytes);

    /* Centre-heavy stereo: the common part dominates, so M/S
     * wins clearly. */
    off_bytes = signal_bytes(9, 48000u, 2u, 128000u, 0u,
                             RIN_MEDIA_AAC_TNS_OFF,
                             RIN_MEDIA_AAC_MS_OFF, RIN_MEDIA_AAC_PNS_OFF, 16, NULL);
    auto_bytes = signal_bytes(9, 48000u, 2u, 128000u, 0u,
                              RIN_MEDIA_AAC_TNS_OFF,
                              RIN_MEDIA_AAC_MS_AUTO, RIN_MEDIA_AAC_PNS_OFF, 16, NULL);
    CHECK(auto_bytes < off_bytes);

    /* Uncorrelated stereo: M/S costs match L/R costs, so the
     * automatic decision must stay (near-)neutral in size --
     * the quality comparison is in the external SNR table. */
    off_bytes = signal_bytes(10, 48000u, 2u, 128000u, 0u,
                             RIN_MEDIA_AAC_TNS_OFF,
                             RIN_MEDIA_AAC_MS_OFF, RIN_MEDIA_AAC_PNS_OFF, 16, NULL);
    auto_bytes = signal_bytes(10, 48000u, 2u, 128000u, 0u,
                              RIN_MEDIA_AAC_TNS_OFF,
                              RIN_MEDIA_AAC_MS_AUTO, RIN_MEDIA_AAC_PNS_OFF, 16, NULL);
    CHECK(auto_bytes * 20u <= off_bytes * 21u);

    /* Mono is untouched by M/S: auto and off are identical. */
    {
        uint64_t hm_auto = 0u, hm_off = 0u;
        (void)signal_bytes(1, 44100u, 1u, 128000u, 0u,
                           RIN_MEDIA_AAC_TNS_OFF,
                           RIN_MEDIA_AAC_MS_AUTO, RIN_MEDIA_AAC_PNS_OFF, 16, &hm_auto);
        (void)signal_bytes(1, 44100u, 1u, 128000u, 0u,
                           RIN_MEDIA_AAC_TNS_OFF,
                           RIN_MEDIA_AAC_MS_OFF, RIN_MEDIA_AAC_PNS_OFF, 16, &hm_off);
        CHECK(hm_auto == hm_off);
    }

    /* The mask is really in the bitstream: a dual-mono long
     * frame signals ms_mask_present 1 or 2 after the common
     * ics_info, and with 1 at least one mask bit is set. */
    {
        TestEncoder te;
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u;
        int max_sfb, mask, i, used = 0;
        CHECK(test_encoder_init_full(&te, 48000u, 2u, 128000u, 0u,
                                     RIN_MEDIA_AAC_TNS_OFF,
                                     RIN_MEDIA_AAC_MS_AUTO,
                                     RIN_MEDIA_AAC_PNS_OFF) == 0);
        fill_pcm(frame, 8, 2u, 48000u, 0, 1024);
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                         sizeof out, &w) == 0);
        fill_pcm(frame, 8, 2u, 48000u, 1024, 1024);
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                         sizeof out, &w) == 0);
        free(te.scratch);
        /* CPE: id3 tag4 common1, ics_info from bit 8:
         * reserved1 seq2 shape1 max_sfb6 pred1, then mask2. */
        max_sfb = bits_at(out, 12, 6);
        mask = bits_at(out, 19, 2);
        CHECK(max_sfb >= 1);
        CHECK(mask == 1 || mask == 2);
        if (mask == 1) {
            for (i = 0; i < max_sfb; ++i)
                used += bit_at(out, 21 + i);
            CHECK(used >= 1);
        }
    }

    /* The reservoir invariants hold with M/S in auto and in
     * force mode: the slice-7 adversarial alternation (silence /
     * full-scale noise at 64 kbit/s per channel), per-frame hard
     * cap and cumulative spend. */
    {
        uint32_t modes[2] = { RIN_MEDIA_AAC_MS_AUTO,
                              RIN_MEDIA_AAC_MS_FORCE };
        int m;
        for (m = 0; m < 2; ++m) {
            TestEncoder te;
            int16_t silence[2048];
            int16_t noise[2048];
            uint8_t out[8192];
            size_t w = 0u, cumulative = 0u;
            int f;
            memset(silence, 0, sizeof silence);
            CHECK(test_encoder_init_full(&te, 48000u, 2u, 64000u,
                                         0u, RIN_MEDIA_AAC_TNS_AUTO,
                                         modes[m],
                                         RIN_MEDIA_AAC_PNS_OFF) == 0);
            for (f = 0; f < 100; ++f) {
                if (f % 2 == 0) {
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, silence, out, sizeof out,
                              &w) == 0);
                } else {
                    fill_noise(noise, 2u, 0x12345678u + (uint32_t)f);
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, noise, out, sizeof out,
                              &w) == 0);
                }
                CHECK(w * 8u <= 6144u * 2u + 7u);
                cumulative += w * 8u;
                CHECK(cumulative <= (size_t)(f + 1) * 2730u);
            }
            free(te.scratch);
        }
    }
}


/* Parse one channel's section data from a raw SCE frame and
 * count the bands coded with NOISE_HCB (13). The frame must be
 * a long-window frame: SCE layout is id(3) tag(4) global
 * gain(8), then ics_info(11) with max_sfb at bits 19..24, then
 * section data from bit 26. */
static int sce_noise_bands(const uint8_t* raw, int* max_sfb_out)
{
    int max_sfb = bits_at(raw, 19, 6);
    int pos = 26, b = 0, noise = 0;
    while (b < max_sfb) {
        int cb = bits_at(raw, pos, 4);
        int run = 0;
        pos += 4;
        if (cb == 13) ++noise;
        if (cb != 0 && cb != 12) {
            for (;;) {
                int len = bits_at(raw, pos, 5);
                pos += 5;
                run += len;
                if (len != 31) break;
            }
        } else {
            run = 1;
        }
        b += run;
    }
    *max_sfb_out = max_sfb;
    return noise;
}

/* Encode `frames` frames of one gen_sample kind with the given
 * PNS mode and return the last frame's bytes via last_out. */
static void encode_kind_last(int kind, uint32_t channels,
                             uint32_t pns, int frames,
                             uint8_t* last_out, size_t* last_w)
{
    TestEncoder te;
    int i;
    CHECK(test_encoder_init_full(&te, 48000u, channels, 128000u,
                                 0u, RIN_MEDIA_AAC_TNS_OFF,
                                 RIN_MEDIA_AAC_MS_OFF, pns) == 0);
    for (i = 0; i < frames; ++i) {
        int16_t frame[2048];
        size_t w = 0u;
        fill_pcm(frame, kind, channels, 48000u, (long)i * 1024,
                 1024);
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, last_out,
                                         8192u, &w) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        *last_w = w;
    }
    free(te.scratch);
}

static void test_pns(void)
{
    /* ---- config validation ---- */
    {
        RinMediaAacEncodeConfigV1 cfg =
            make_config(48000u, 2u, 128000u);
        cfg.pns_mode = 3u;
        CHECK(rin_media_aac_encode_scratch_size(&cfg) == 0u);
        cfg.pns_mode = RIN_MEDIA_AAC_PNS_FORCE;
        CHECK(rin_media_aac_encode_scratch_size(&cfg) > 0u);
    }

    /* ---- section data: forced PNS marks noise bands with
     * NOISE_HCB on a noise signal, never when off, and the
     * automatic mode does not substitute a clean sine ---- */
    {
        uint8_t out[8192];
        size_t w = 0u;
        int max_sfb = 0;
        encode_kind_last(10, 1u, RIN_MEDIA_AAC_PNS_FORCE, 4, out,
                         &w);
        CHECK(w > 0u);
        CHECK(sce_noise_bands(out, &max_sfb) >= 1);
        CHECK(max_sfb >= 1);
        encode_kind_last(10, 1u, RIN_MEDIA_AAC_PNS_OFF, 4, out,
                         &w);
        CHECK(sce_noise_bands(out, &max_sfb) == 0);
        encode_kind_last(0, 1u, RIN_MEDIA_AAC_PNS_AUTO, 4, out,
                         &w);
        CHECK(sce_noise_bands(out, &max_sfb) == 0);
    }

    /* ---- silence stays tiny under PNS auto (the peak floor
     * keeps silent bands ineligible) ---- */
    {
        TestEncoder te;
        int16_t silence[2048];
        uint8_t out[8192];
        size_t w = 0u;
        int f;
        memset(silence, 0, sizeof silence);
        CHECK(test_encoder_init_full(&te, 48000u, 2u, 128000u, 0u,
                                     RIN_MEDIA_AAC_TNS_AUTO,
                                     RIN_MEDIA_AAC_MS_AUTO,
                                     RIN_MEDIA_AAC_PNS_AUTO) == 0);
        for (f = 0; f < 8; ++f) {
            CHECK(rin_media_aac_encode_frame(&te.enc, silence,
                                             out, sizeof out,
                                             &w) ==
                  RIN_MEDIA_AAC_ENCODE_OK);
            CHECK(w <= 16u);
        }
        free(te.scratch);
    }

    /* ---- reservoir invariants under PNS auto and force, and
     * with M/S + PNS both automatic: alternating silence and
     * full-scale noise at 64 kbit/s per channel. Per-frame hard
     * cap and cumulative spend, as in the earlier suites. ---- */
    {
        static const uint32_t pmodes[3] = {
            RIN_MEDIA_AAC_PNS_AUTO, RIN_MEDIA_AAC_PNS_FORCE,
            RIN_MEDIA_AAC_PNS_AUTO
        };
        static const uint32_t mmodes[3] = {
            RIN_MEDIA_AAC_MS_OFF, RIN_MEDIA_AAC_MS_OFF,
            RIN_MEDIA_AAC_MS_AUTO
        };
        int m;
        for (m = 0; m < 3; ++m) {
            TestEncoder te;
            int16_t silence[2048];
            int16_t noise[2048];
            uint8_t out[8192];
            size_t w = 0u, cumulative = 0u;
            int f;
            memset(silence, 0, sizeof silence);
            CHECK(test_encoder_init_full(&te, 48000u, 2u, 64000u,
                                         0u,
                                         RIN_MEDIA_AAC_TNS_AUTO,
                                         mmodes[m], pmodes[m]) ==
                  0);
            for (f = 0; f < 100; ++f) {
                if (f % 2 == 0) {
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, silence, out, sizeof out,
                              &w) == RIN_MEDIA_AAC_ENCODE_OK);
                } else {
                    fill_noise(noise, 2u,
                               0x12345678u + (uint32_t)f);
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, noise, out, sizeof out,
                              &w) == RIN_MEDIA_AAC_ENCODE_OK);
                }
                CHECK(w * 8u <= 6144u * 2u + 7u);
                cumulative += w * 8u;
                CHECK(cumulative <= (size_t)(f + 1) * 2730u +
                                    (6144u * 2u - 2730u) + 7u);
            }
            free(te.scratch);
        }
    }
}

/* ---- intensity stereo (slice 20) ---- */

static int test_encoder_init_full_i(TestEncoder* te, uint32_t rate,
                                    uint32_t channels,
                                    uint32_t bitrate, uint32_t wm,
                                    uint32_t tns, uint32_t ms,
                                    uint32_t pns, uint32_t inten)
{
    RinMediaAacEncodeConfigV1 cfg = make_config(rate, channels, bitrate);
    size_t need;
    cfg.window_mode = wm;
    cfg.tns_mode = tns;
    cfg.ms_mode = ms;
    cfg.pns_mode = pns;
    cfg.intensity_mode = inten;
    need = rin_media_aac_encode_scratch_size(&cfg);
    memset(te, 0, sizeof *te);
    te->scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
    if (te->scratch == NULL) return -1;
    return rin_media_aac_encode_init(&te->enc, &cfg, te->scratch, need);
}

/* Total raw bytes and FNV hash of one signal under one
 * intensity mode, all other tools automatic. */
static size_t is_signal_bytes(int kind, uint32_t br, uint32_t inten,
                              int frames, uint64_t* hash_out)
{
    TestEncoder te;
    size_t total = 0u;
    uint64_t h = 1469598103934665603ull;
    int i;
    CHECK(test_encoder_init_full_i(&te, 48000u, 2u, br, 0u,
                                   RIN_MEDIA_AAC_TNS_AUTO,
                                   RIN_MEDIA_AAC_MS_AUTO,
                                   RIN_MEDIA_AAC_PNS_AUTO,
                                   inten) == 0);
    for (i = 0; i < frames; ++i) {
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u, k;
        fill_pcm(frame, kind, 2u, 48000u, (long)i * 1024, 1024);
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                         sizeof out, &w) == 0);
        CHECK(w > 0u);
        total += w;
        for (k = 0u; k < w; ++k) {
            h ^= out[k];
            h *= 1099511628211ull;
        }
    }
    free(te.scratch);
    if (hash_out != NULL) *hash_out = h;
    return total;
}

static void test_intensity(void)
{
    /* ---- config validation ---- */
    {
        RinMediaAacEncodeConfigV1 cfg =
            make_config(48000u, 2u, 128000u);
        cfg.intensity_mode = 3u;
        CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);
        CHECK(rin_media_aac_encode_scratch_size(&cfg) == 0u);
        cfg.intensity_mode = RIN_MEDIA_AAC_INTENSITY_FORCE;
        CHECK(rin_media_aac_encode_config_valid(&cfg) == 1);
        CHECK(rin_media_aac_encode_scratch_size(&cfg) > 0u);
    }

    /* ---- off is the pre-slice encoder: with intensity off the
     * new signals encode exactly as the other tools alone
     * encode them (the golden hashes elsewhere pin those
     * bytes), and engaging the tool changes the streams ---- */
    {
        uint64_t h_off = 0u, h_auto = 0u, h_force = 0u;
        /* Automatic mode engages on the panned HF tonal sweep
         * at 32 kbit/s per channel (the measured win is in the
         * external SNR table), and force mode engages on the
         * panned correlated bursts. On the bursts at this rate
         * automatic mode declines -- the noise detail is
         * already PNS territory and the stage's decoded-error
         * comparison against the refined allocation does not
         * keep it -- which the identical hash asserts. */
        (void)is_signal_bytes(13, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_OFF, 16,
                              &h_off);
        (void)is_signal_bytes(13, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_AUTO, 16,
                              &h_auto);
        CHECK(h_auto != h_off);
        (void)is_signal_bytes(12, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_OFF, 16,
                              &h_off);
        (void)is_signal_bytes(12, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_FORCE, 16,
                              &h_force);
        CHECK(h_force != h_off);
        (void)is_signal_bytes(12, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_AUTO, 16,
                              &h_auto);
        CHECK(h_auto == h_off);
    }

    /* The out-of-phase bursts exercise the inverted book:
     * force mode must change that stream too. */
    {
        uint64_t h_off = 0u, h_force = 0u;
        (void)is_signal_bytes(15, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_OFF, 16,
                              &h_off);
        (void)is_signal_bytes(15, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_FORCE, 16,
                              &h_force);
        CHECK(h_force != h_off);
    }

    /* Uncorrelated noise: the shape gate keeps automatic
     * intensity out (the channels share no shape to keep), so
     * the automatic stream is byte-identical to off. */
    {
        uint64_t h_off = 0u, h_auto = 0u;
        (void)is_signal_bytes(10, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_OFF, 16,
                              &h_off);
        (void)is_signal_bytes(10, 32000u,
                              RIN_MEDIA_AAC_INTENSITY_AUTO, 16,
                              &h_auto);
        CHECK(h_auto == h_off);
    }

    /* Mono is untouched: no pair, no intensity, any mode. */
    {
        TestEncoder te;
        int16_t frame[2048];
        uint8_t out_a[8192], out_b[8192];
        size_t wa = 0u, wb = 0u;
        int i;
        CHECK(test_encoder_init_full_i(&te, 48000u, 1u, 64000u, 0u,
                                       RIN_MEDIA_AAC_TNS_AUTO,
                                       RIN_MEDIA_AAC_MS_AUTO,
                                       RIN_MEDIA_AAC_PNS_AUTO,
                                       RIN_MEDIA_AAC_INTENSITY_FORCE)
              == 0);
        for (i = 0; i < 4; ++i) {
            fill_pcm(frame, 12, 1u, 48000u, (long)i * 1024, 1024);
            CHECK(rin_media_aac_encode_frame(&te.enc, frame, out_a,
                                             sizeof out_a, &wa) == 0);
        }
        free(te.scratch);
        CHECK(test_encoder_init_full_i(&te, 48000u, 1u, 64000u, 0u,
                                       RIN_MEDIA_AAC_TNS_AUTO,
                                       RIN_MEDIA_AAC_MS_AUTO,
                                       RIN_MEDIA_AAC_PNS_AUTO,
                                       RIN_MEDIA_AAC_INTENSITY_OFF)
              == 0);
        for (i = 0; i < 4; ++i) {
            fill_pcm(frame, 12, 1u, 48000u, (long)i * 1024, 1024);
            CHECK(rin_media_aac_encode_frame(&te.enc, frame, out_b,
                                             sizeof out_b, &wb) == 0);
        }
        free(te.scratch);
        CHECK(wa == wb && memcmp(out_a, out_b, wa) == 0);
    }

    /* Reservoir invariants with intensity automatic and forced
     * on the adversarial alternation, as in the earlier
     * suites. */
    {
        uint32_t modes[2] = { RIN_MEDIA_AAC_INTENSITY_AUTO,
                              RIN_MEDIA_AAC_INTENSITY_FORCE };
        int m;
        for (m = 0; m < 2; ++m) {
            TestEncoder te;
            int16_t silence[2048];
            int16_t noise[2048];
            uint8_t out[8192];
            size_t w = 0u, cumulative = 0u;
            int f;
            memset(silence, 0, sizeof silence);
            CHECK(test_encoder_init_full_i(&te, 48000u, 2u, 64000u,
                                           0u,
                                           RIN_MEDIA_AAC_TNS_AUTO,
                                           RIN_MEDIA_AAC_MS_AUTO,
                                           RIN_MEDIA_AAC_PNS_AUTO,
                                           modes[m]) == 0);
            for (f = 0; f < 100; ++f) {
                if (f % 2 == 0) {
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, silence, out, sizeof out,
                              &w) == 0);
                } else {
                    fill_noise(noise, 2u, 0x12345678u + (uint32_t)f);
                    CHECK(rin_media_aac_encode_frame(
                              &te.enc, noise, out, sizeof out,
                              &w) == 0);
                }
                CHECK(w * 8u <= 6144u * 2u + 7u);
                cumulative += w * 8u;
                CHECK(cumulative <= (size_t)(f + 1) * 2730u +
                                    (6144u * 2u - 2730u) + 7u);
            }
            free(te.scratch);
        }
    }
}

/* ---- exact bit accounting (slice 17) ----
 *
 * The allocation refinement's running frame total must be
 * EXACT: after every accepted move it has to equal the size the
 * writer will emit for the resulting plans, bit for bit. Slice
 * 15's descent tracked only the scalefactor-chain and spectral
 * deltas of a move and omitted the section-data delta of a
 * codebook change, so its tracked total drifted from the true
 * size (a few hundred bits either way on dense content) and a
 * refined frame could be emitted over the budget the encoder
 * had granted it -- the reservoir invariant was then only
 * empirical. These runs replay the encoder's own budget
 * arithmetic (per-frame average plus banked reservoir, clamped
 * exactly as encode_raw clamps it) from the emitted sizes and
 * assert, for every frame, that the emitted byte-rounded size
 * fits the budget of that frame, and cumulatively that the
 * spend never exceeds frames * average. Any accounting drift
 * that lets a move overshoot shows up here as an over-budget
 * frame. The matrix covers the configurations the earlier
 * suites did not pin down, including the all-tools-off
 * configuration (TNS/M/S/PNS off) where the drift was first
 * isolated. kind -1 is the slice-7 adversarial alternation
 * (silence / full-scale noise). */
static void budget_run_i(uint32_t rate, uint32_t channels,
                         uint32_t br, uint32_t wm, uint32_t tns,
                         uint32_t ms, uint32_t pns, uint32_t inten,
                         int kind, int frames);

static void budget_run(uint32_t rate, uint32_t channels,
                       uint32_t br, uint32_t wm, uint32_t tns,
                       uint32_t ms, uint32_t pns, int kind,
                       int frames)
{
    budget_run_i(rate, channels, br, wm, tns, ms, pns,
                 RIN_MEDIA_AAC_INTENSITY_AUTO, kind, frames);
}

static void budget_run_i(uint32_t rate, uint32_t channels,
                         uint32_t br, uint32_t wm, uint32_t tns,
                         uint32_t ms, uint32_t pns, uint32_t inten,
                         int kind, int frames)
{
    TestEncoder te;
    size_t avg, hard, rmax, reservoir = 0u, cumulative = 0u;
    int f;
    CHECK(test_encoder_init_full_i(&te, rate, channels, br, wm,
                                   tns, ms, pns, inten) == 0);
    avg = (size_t)br * channels * 1024u / rate;
    hard = 6144u * channels;
    if (avg > hard) avg = hard;
    rmax = hard - avg;
    for (f = 0; f < frames; ++f) {
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u, budget;
        long next;
        if (kind >= 0) {
            fill_pcm(frame, kind, channels, rate, (long)f * 1024,
                     1024);
        } else if (f % 2 == 0) {
            memset(frame, 0, sizeof frame);
        } else {
            fill_noise(frame, channels, 0x12345678u + (uint32_t)f);
        }
        CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                         sizeof out, &w) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        budget = avg + reservoir;
        if (budget > hard) budget = hard;
        CHECK(w * 8u <= budget);
        cumulative += w * 8u;
        CHECK(cumulative <= (size_t)(f + 1) * avg);
        next = (long)reservoir + (long)avg - (long)(w * 8u);
        if (next < 0) next = 0;
        if ((size_t)next > rmax) next = (long)rmax;
        reservoir = (size_t)next;
    }
    free(te.scratch);
}

/* ---- Empty-reservoir TNS choice guard (slice 28) ---- */

/* Encode the first `frames` frames of one harness signal with
 * an already-initialised encoder, capturing the raw bytes and
 * the first frame's length. */
static size_t capture_stream(TestEncoder* te, int kind,
                             uint32_t channels, uint32_t rate,
                             int frames, uint8_t* out_all,
                             size_t* first_len)
{
    size_t total = 0u;
    int i;
    for (i = 0; i < frames; ++i) {
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u;
        fill_pcm(frame, kind, channels, rate, (long)i * 1024, 1024);
        CHECK(rin_media_aac_encode_frame(&te->enc, frame, out,
                                         sizeof out, &w) == 0);
        CHECK(w > 0u);
        if (i == 0 && first_len != NULL) *first_len = w;
        memcpy(out_all + total, out, w);
        total += w;
    }
    return total;
}

static void test_tns_reservoir_guard(void)
{
    static uint8_t auto_bytes[32 * 8192];
    static uint8_t off_bytes[32 * 8192];

    /* The guard's direct effect, under the TNS-test config
     * (M/S, PNS and intensity held off): on the sawtooth
     * pattern at 64 kbit/s per channel stereo, the first frame
     * used to take the shaped candidate (340 bytes against the
     * unshaped candidate's 187, a local decoded-error win of
     * 2.06 against 4.76 that spends the bits the next long
     * frame needs). With the guard the automatic first frame
     * is byte-identical to the TNS-off first frame. (The full
     * streams still differ from frame 2 on: the later choice
     * frames run with a non-empty reservoir and keep their
     * pure decoded-error comparison.) */
    {
        TestEncoder te_auto, te_off;
        size_t fa = 0u, fo = 0u, la, lo;
        CHECK(test_encoder_init_tns(&te_auto, 48000u, 2u, 64000u,
                                    0u, RIN_MEDIA_AAC_TNS_AUTO) == 0);
        CHECK(test_encoder_init_tns(&te_off, 48000u, 2u, 64000u,
                                    0u, RIN_MEDIA_AAC_TNS_OFF) == 0);
        la = capture_stream(&te_auto, 7, 2u, 48000u, 32,
                            auto_bytes, &fa);
        lo = capture_stream(&te_off, 7, 2u, 48000u, 32,
                            off_bytes, &fo);
        CHECK(fa == fo);
        CHECK(fa > 0u && memcmp(auto_bytes, off_bytes, fa) == 0);
        (void)la;
        (void)lo;
        free(te_auto.scratch);
        free(te_off.scratch);
    }

    /* A genuine empty-reservoir shaped win clears the 6 dB
     * bar and is kept: the mono pattern at 128 kbit/s per
     * channel (first-frame decoded errors 0.89 shaped against
     * 8.23 unshaped in the full-pipeline measure) still opens
     * with a shaped frame, so its first frame differs from
     * the TNS-off stream's. */
    {
        TestEncoder te_auto, te_off;
        size_t fa = 0u, fo = 0u;
        CHECK(test_encoder_init_tns(&te_auto, 48000u, 1u, 128000u,
                                    0u, RIN_MEDIA_AAC_TNS_AUTO) == 0);
        CHECK(test_encoder_init_tns(&te_off, 48000u, 1u, 128000u,
                                    0u, RIN_MEDIA_AAC_TNS_OFF) == 0);
        (void)capture_stream(&te_auto, 7, 1u, 48000u, 4,
                             auto_bytes, &fa);
        (void)capture_stream(&te_off, 7, 1u, 48000u, 4,
                             off_bytes, &fo);
        CHECK(fa != fo || memcmp(auto_bytes, off_bytes,
                                 fa < fo ? fa : fo) != 0);
        free(te_auto.scratch);
        free(te_off.scratch);
    }

    /* The headline pin, in the default full-tool config: on
     * the pattern at 64 and at 96 kbit/s per channel stereo
     * the automatic stream is now byte-identical to the
     * TNS-off stream over 32 frames -- the guard removes the
     * one shaped frame the old choice took, and every later
     * frame already chose the unshaped candidate, so the
     * trajectories coincide. This is the in-suite form of the
     * external reference-decoder measurement (delay-compensated
     * SNR, frames 2+ of 32): pattern stereo 64 kbit/s per
     * channel 24.92 -> 25.29 dB and 96 kbit/s per channel
     * 37.94 -> 38.27 dB, in both cases exactly the TNS-off
     * score; 32 kbit/s per channel stereo also improves
     * (18.48 -> 18.53) and its stream still differs from off,
     * as the steady shaped wins there are kept. */
    {
        static const uint32_t rates[2] = { 64000u, 96000u };
        int r;
        for (r = 0; r < 2; ++r) {
            TestEncoder te_auto, te_off;
            size_t la, lo;
            RinMediaAacEncodeConfigV1 cfg =
                make_config(48000u, 2u, rates[r]);
            size_t need;
            cfg.tns_mode = RIN_MEDIA_AAC_TNS_OFF;
            need = rin_media_aac_encode_scratch_size(&cfg);
            memset(&te_off, 0, sizeof te_off);
            te_off.scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
            CHECK(te_off.scratch != NULL);
            CHECK(rin_media_aac_encode_init(&te_off.enc, &cfg,
                                            te_off.scratch,
                                            need) == 0);
            CHECK(test_encoder_init(&te_auto, 48000u, 2u,
                                    rates[r]) == 0);
            la = capture_stream(&te_auto, 7, 2u, 48000u, 32,
                                auto_bytes, NULL);
            lo = capture_stream(&te_off, 7, 2u, 48000u, 32,
                                off_bytes, NULL);
            CHECK(la == lo);
            CHECK(memcmp(auto_bytes, off_bytes, la) == 0);
            free(te_auto.scratch);
            free(te_off.scratch);
        }
    }
}

static void test_tns_pns_choice_pricing(void)
{
    static uint8_t auto_bytes[32 * 8192];
    static uint8_t off_bytes[32 * 8192];

    /* Slice 29: the automatic choice's PNS charge on a shaped
     * candidate. On the sawtooth pattern at 32 kbit/s per
     * channel mono, the shaped candidate substitutes PNS
     * bands inside its TNS region; the old charge priced that
     * noise at twice the bands' original energy, but the
     * decoder generates the noise in the shaped domain and
     * the synthesis filter amplifies it (measured true cost
     * about 2.7 times the charge), so the choice kept the
     * shaped candidate on every admitted frame and lost
     * 1.05 dB to the TNS-off stream (reference-decoder SNR,
     * delay-compensated, frames 2+ of 32: 14.51 against
     * 15.56). With the synthesis-spread charge the automatic
     * stream is byte-identical to the TNS-off stream over
     * 32 frames and scores exactly its 15.56 dB. This test
     * fails against the pre-fix encoder, whose automatic
     * stream differs from the off stream here. */
    {
        TestEncoder te_auto, te_off;
        size_t la, lo;
        RinMediaAacEncodeConfigV1 cfg =
            make_config(48000u, 1u, 32000u);
        size_t need;
        cfg.tns_mode = RIN_MEDIA_AAC_TNS_OFF;
        need = rin_media_aac_encode_scratch_size(&cfg);
        memset(&te_off, 0, sizeof te_off);
        te_off.scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
        CHECK(te_off.scratch != NULL);
        CHECK(rin_media_aac_encode_init(&te_off.enc, &cfg,
                                        te_off.scratch, need) == 0);
        CHECK(test_encoder_init(&te_auto, 48000u, 1u, 32000u) == 0);
        la = capture_stream(&te_auto, 7, 1u, 48000u, 32,
                            auto_bytes, NULL);
        lo = capture_stream(&te_off, 7, 1u, 48000u, 32,
                            off_bytes, NULL);
        CHECK(la == lo);
        CHECK(memcmp(auto_bytes, off_bytes, la) == 0);
        free(te_auto.scratch);
        free(te_off.scratch);
    }

    /* The correction prices the shaped candidate honestly, it
     * does not disable it: at 64 kbit/s per channel mono the
     * shaped candidate's coded-band advantage is genuine and
     * the automatic stream still takes shaped frames (it
     * differs from the TNS-off stream) and still beats it
     * externally (17.87 against 14.78 dB before the fix, and
     * unchanged by it, as the full-table re-measurement in
     * the slice-29 README note records). */
    {
        TestEncoder te_auto, te_off;
        size_t la, lo;
        RinMediaAacEncodeConfigV1 cfg =
            make_config(48000u, 1u, 64000u);
        size_t need;
        cfg.tns_mode = RIN_MEDIA_AAC_TNS_OFF;
        need = rin_media_aac_encode_scratch_size(&cfg);
        memset(&te_off, 0, sizeof te_off);
        te_off.scratch = (uint8_t*)malloc(need != 0u ? need : 1u);
        CHECK(te_off.scratch != NULL);
        CHECK(rin_media_aac_encode_init(&te_off.enc, &cfg,
                                        te_off.scratch, need) == 0);
        CHECK(test_encoder_init(&te_auto, 48000u, 1u, 64000u) == 0);
        la = capture_stream(&te_auto, 7, 1u, 48000u, 32,
                            auto_bytes, NULL);
        lo = capture_stream(&te_off, 7, 1u, 48000u, 32,
                            off_bytes, NULL);
        CHECK(la != lo || memcmp(auto_bytes, off_bytes,
                                 la < lo ? la : lo) != 0);
        free(te_auto.scratch);
        free(te_off.scratch);
    }
}

static void test_bit_exactness(void)
{
    static const int kinds_a[] = { 1, 4, 7, 8, 10, 11 };
    static const uint32_t rates_a[] = { 32000u, 64000u, 128000u,
                                        288000u };
    static const int kinds_b[] = { 1, 4, 7, 10 };
    static const uint32_t rates_b[] = { 64000u, 128000u };
    static const uint32_t tns_modes[] = {
        RIN_MEDIA_AAC_TNS_AUTO, RIN_MEDIA_AAC_TNS_OFF,
        RIN_MEDIA_AAC_TNS_FORCE_ON
    };
    static const uint32_t win_modes[] = {
        RIN_MEDIA_AAC_WINDOW_AUTO, RIN_MEDIA_AAC_WINDOW_FORCE_SHORT
    };
    static const int kinds_m[] = { 1, 3, 7, 10 };
    static const uint32_t adv_combos[5][3] = {
        { RIN_MEDIA_AAC_TNS_AUTO, RIN_MEDIA_AAC_MS_AUTO,
          RIN_MEDIA_AAC_PNS_AUTO },
        { RIN_MEDIA_AAC_TNS_OFF, RIN_MEDIA_AAC_MS_OFF,
          RIN_MEDIA_AAC_PNS_OFF },
        { RIN_MEDIA_AAC_TNS_FORCE_ON, RIN_MEDIA_AAC_MS_AUTO,
          RIN_MEDIA_AAC_PNS_AUTO },
        { RIN_MEDIA_AAC_TNS_AUTO, RIN_MEDIA_AAC_MS_FORCE,
          RIN_MEDIA_AAC_PNS_FORCE },
        { RIN_MEDIA_AAC_TNS_OFF, RIN_MEDIA_AAC_MS_AUTO,
          RIN_MEDIA_AAC_PNS_OFF }
    };
    size_t a, b, c, d;

    /* All tools off -- the configuration no earlier suite
     * exercised end to end, across signals and rates. */
    for (a = 0u; a < sizeof kinds_a / sizeof kinds_a[0]; ++a)
        for (b = 0u; b < sizeof rates_a / sizeof rates_a[0]; ++b)
            budget_run(48000u, 2u, rates_a[b],
                       RIN_MEDIA_AAC_WINDOW_AUTO,
                       RIN_MEDIA_AAC_TNS_OFF, RIN_MEDIA_AAC_MS_OFF,
                       RIN_MEDIA_AAC_PNS_OFF, kinds_a[a], 24);

    /* TNS x window cross with M/S and PNS automatic. */
    for (a = 0u; a < sizeof kinds_b / sizeof kinds_b[0]; ++a)
        for (b = 0u; b < sizeof rates_b / sizeof rates_b[0]; ++b)
            for (c = 0u; c < 3u; ++c)
                for (d = 0u; d < 2u; ++d)
                    budget_run(48000u, 2u, rates_b[b], win_modes[d],
                               tns_modes[c], RIN_MEDIA_AAC_MS_AUTO,
                               RIN_MEDIA_AAC_PNS_AUTO, kinds_b[a],
                               16);

    /* All tools forced on. */
    for (a = 0u; a < 2u; ++a)
        for (b = 0u; b < sizeof rates_b / sizeof rates_b[0]; ++b)
            budget_run(48000u, 2u, rates_b[b],
                       RIN_MEDIA_AAC_WINDOW_AUTO,
                       RIN_MEDIA_AAC_TNS_FORCE_ON,
                       RIN_MEDIA_AAC_MS_FORCE,
                       RIN_MEDIA_AAC_PNS_FORCE, kinds_b[a + 2], 16);

    /* Mono across the TNS modes. */
    for (a = 0u; a < sizeof kinds_m / sizeof kinds_m[0]; ++a)
        for (b = 0u; b < sizeof rates_b / sizeof rates_b[0]; ++b)
            for (c = 0u; c < 3u; ++c)
                budget_run(48000u, 1u, rates_b[b],
                           RIN_MEDIA_AAC_WINDOW_AUTO, tns_modes[c],
                           RIN_MEDIA_AAC_MS_AUTO,
                           RIN_MEDIA_AAC_PNS_AUTO, kinds_m[a], 16);

    /* One off-48k rate so the budget arithmetic itself is
     * exercised at a non-round average. */
    budget_run(44100u, 1u, 128000u, RIN_MEDIA_AAC_WINDOW_AUTO,
               RIN_MEDIA_AAC_TNS_OFF, RIN_MEDIA_AAC_MS_OFF,
               RIN_MEDIA_AAC_PNS_OFF, 1, 16);

    /* Adversarial alternation under five tool combinations:
     * the reservoir invariant in its strict form. */
    for (a = 0u; a < 5u; ++a)
        for (b = 0u; b < sizeof rates_b / sizeof rates_b[0]; ++b)
            budget_run(48000u, 2u, rates_b[b],
                       RIN_MEDIA_AAC_WINDOW_AUTO, adv_combos[a][0],
                       adv_combos[a][1], adv_combos[a][2], -1, 100);

    /* Intensity-engaging signals (slice 20): the exact
     * accounting must hold when the is chain is live, in
     * automatic and in forced mode -- the position chain is
     * part of the same shared chain accounting as the regular
     * and noise chains, and these runs replay it end to end. */
    {
        static const int kinds_i[] = { 12, 13, 14, 15 };
        static const uint32_t rates_i[] = { 32000u, 64000u };
        static const uint32_t imodes[] = {
            RIN_MEDIA_AAC_INTENSITY_AUTO,
            RIN_MEDIA_AAC_INTENSITY_FORCE
        };
        size_t ia, ib, ic;
        for (ia = 0u; ia < sizeof kinds_i / sizeof kinds_i[0]; ++ia)
            for (ib = 0u; ib < sizeof rates_i / sizeof rates_i[0];
                 ++ib)
                for (ic = 0u; ic < 2u; ++ic)
                    budget_run_i(48000u, 2u, rates_i[ib],
                                 RIN_MEDIA_AAC_WINDOW_AUTO,
                                 RIN_MEDIA_AAC_TNS_AUTO,
                                 RIN_MEDIA_AAC_MS_AUTO,
                                 RIN_MEDIA_AAC_PNS_AUTO, imodes[ic],
                                 kinds_i[ia], 24);
        /* Forced-short windows carry the is chain per group. */
        for (ia = 0u; ia < sizeof kinds_i / sizeof kinds_i[0]; ++ia)
            budget_run_i(48000u, 2u, 32000u,
                         RIN_MEDIA_AAC_WINDOW_FORCE_SHORT,
                         RIN_MEDIA_AAC_TNS_AUTO,
                         RIN_MEDIA_AAC_MS_AUTO,
                         RIN_MEDIA_AAC_PNS_AUTO,
                         RIN_MEDIA_AAC_INTENSITY_FORCE,
                         kinds_i[ia], 16);
    }
}

int main(int argc, char** argv)
{
    const char* dir = argc > 1 ? argv[1] : ".";
    RinMediaAacEncodeConfigV1 cfg;
    TestEncoder te;
    uint8_t asc[4];
    RinMediaAacConfigV1 parsed;
    int asc_len;

    /* ---- config validation ---- */
    cfg = make_config(48000u, 2u, 0u);
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 1);
    CHECK(rin_media_aac_encode_scratch_size(&cfg) > 0u);
    cfg = make_config(44100u, 1u, 96000u);
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 1);
    cfg = make_config(12345u, 2u, 0u);
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);
    CHECK(rin_media_aac_encode_scratch_size(&cfg) == 0u);
    cfg = make_config(48000u, 3u, 0u);
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);
    cfg = make_config(48000u, 2u, 100u);
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);
    cfg = make_config(48000u, 2u, 0u);
    cfg.abi_version = 99u;
    CHECK(rin_media_aac_encode_config_valid(&cfg) == 0);

    /* ---- init failure modes ---- */
    cfg = make_config(48000u, 2u, 0u);
    {
        uint8_t tiny[16];
        RinMediaAacEncoderV1 enc;
        CHECK(rin_media_aac_encode_init(&enc, &cfg, tiny,
                                        sizeof tiny) ==
              RIN_MEDIA_AAC_ENCODE_LIMIT);
        CHECK(rin_media_aac_encode_init(&enc, &cfg, NULL, 0u) ==
              RIN_MEDIA_AAC_ENCODE_INVALID);
    }

    /* ---- AudioSpecificConfig round-trip via the ASC inspect ---- */
    asc_len = rin_media_aac_encode_audio_specific_config(
        &cfg, asc, sizeof asc);
    CHECK(asc_len == 2);
    memset(&parsed, 0, sizeof parsed);
    CHECK(rin_media_aac_config_inspect(asc, (size_t)asc_len, &parsed,
                                       sizeof parsed) ==
          RIN_MEDIA_AAC_CONFIG_OK);
    CHECK(parsed.audio_object_type == 2u);
    CHECK(parsed.sample_rate_hz == 48000u);
    CHECK(parsed.channel_configuration == 2u);
    CHECK(parsed.channel_count == 2u);
    cfg = make_config(44100u, 1u, 0u);
    asc_len = rin_media_aac_encode_audio_specific_config(
        &cfg, asc, sizeof asc);
    CHECK(asc_len == 2);
    memset(&parsed, 0, sizeof parsed);
    CHECK(rin_media_aac_config_inspect(asc, (size_t)asc_len, &parsed,
                                       sizeof parsed) ==
          RIN_MEDIA_AAC_CONFIG_OK);
    CHECK(parsed.sample_rate_hz == 44100u);
    CHECK(parsed.channel_count == 1u);

    /* ---- basic encode: silence, determinism, failure atomicity -- */
    CHECK(test_encoder_init(&te, 48000u, 2u, 0u) ==
          RIN_MEDIA_AAC_ENCODE_OK);
    {
        int16_t silence[2048];
        uint8_t out1[4096], out2[4096], tiny[4];
        size_t w1 = 0u, w2 = 0u, wt = 77u;
        TestEncoder te2;
        memset(silence, 0, sizeof silence);
        CHECK(rin_media_aac_encode_frame(&te.enc, silence, out1,
                                         sizeof out1, &w1) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        CHECK(w1 > 0u && w1 <= 64u); /* silent frame stays tiny */
        CHECK(rin_media_aac_encode_frame(&te.enc, silence, tiny,
                                         sizeof tiny, &wt) ==
              RIN_MEDIA_AAC_ENCODE_OUTPUT_TOO_SMALL);
        CHECK(wt == 0u);
        /* State unchanged by the failed call: the next frame from
         * this encoder equals the second frame of a fresh encoder
         * that encoded the same first frame. */
        CHECK(test_encoder_init(&te2, 48000u, 2u, 0u) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        CHECK(rin_media_aac_encode_frame(&te2.enc, silence, out2,
                                         sizeof out2, &w2) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        CHECK(w2 == w1 && memcmp(out1, out2, w1) == 0); /* determinism */
        CHECK(rin_media_aac_encode_frame(&te.enc, silence, out1,
                                         sizeof out1, &w1) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        CHECK(rin_media_aac_encode_frame(&te2.enc, silence, out2,
                                         sizeof out2, &w2) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        CHECK(w1 == w2 && memcmp(out1, out2, w1) == 0);
        free(te2.scratch);
    }

    /* ---- ADTS header shape ---- */
    {
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u;
        fill_pcm(frame, 1, 2u, 48000u, 0, 1024);
        CHECK(rin_media_aac_encode_adts_frame(&te.enc, frame, out,
                                              sizeof out, &w) ==
              RIN_MEDIA_AAC_ENCODE_OK);
        CHECK(w > 7u);
        CHECK(out[0] == 0xffu && (out[1] & 0xf0u) == 0xf0u);
        {
            size_t flen = ((size_t)(out[3] & 0x3u) << 11) |
                          ((size_t)out[4] << 3) |
                          ((size_t)out[5] >> 5);
            CHECK(flen == w);
        }
        CHECK(((out[2] >> 2) & 0xfu) == 3u); /* sampling index 48k */
        CHECK((((out[2] & 1u) << 2) | (out[3] >> 6)) == 2u);
    }
    free(te.scratch);

    /* ---- bitrate caps under noise at minimum bitrate ----
     * With the bit reservoir a single frame may spend the average
     * (6000 * 2ch * 1024 / 48000 = 256 bits) plus whatever earlier
     * cheap frames banked, but never more than the 6144 bits/ch
     * hard maximum, and the cumulative spend stays within
     * frames * average + reservoir capacity. The first frame
     * (empty reservoir) still fits the bare average. */
    CHECK(test_encoder_init(&te, 48000u, 2u, 6000u) ==
          RIN_MEDIA_AAC_ENCODE_OK);
    {
        int16_t frame[2048];
        uint8_t out[8192];
        size_t w = 0u;
        size_t cumulative = 0u;
        uint32_t state = 0x12345678u;
        int i, f;
        for (f = 0; f < 4; ++f) {
            for (i = 0; i < 2048; ++i) {
                state = state * 1664525u + 1013904223u;
                frame[i] = (int16_t)(state >> 17);
            }
            CHECK(rin_media_aac_encode_frame(&te.enc, frame, out,
                                             sizeof out, &w) ==
                  RIN_MEDIA_AAC_ENCODE_OK);
            if (f == 0) CHECK(w * 8u <= 256u + 7u);
            CHECK(w * 8u <= 6144u * 2u + 7u);
            cumulative += w * 8u;
            CHECK(cumulative <= (size_t)(f + 1) * 256u +
                                (6144u * 2u - 256u) + 7u);
        }
    }
    free(te.scratch);

    /* ---- signal files for reference-decoder verification ---- */
    {
        static const struct {
            const char* name;
            int kind;
            uint32_t rate;
            uint32_t channels;
            uint32_t bitrate;
            int frames;
        } signals[] = {
            { "silence",       0, 48000u, 2u, 64000u,  8 },
            { "sine1k",        1, 48000u, 2u, 128000u, 16 },
            { "sine_stereo",   2, 48000u, 2u, 128000u, 16 },
            { "sweep",         3, 48000u, 1u, 96000u,  16 },
            { "clicks",        4, 48000u, 2u, 96000u,  16 },
            { "fullscale",     5, 48000u, 2u, 128000u, 16 },
            { "lowlevel",      6, 48000u, 2u, 128000u, 16 },
            { "mono44",        1, 44100u, 1u, 128000u, 16 },
            { "is_bursts",    12, 48000u, 2u, 32000u,  16 },
            { "is_sweep",     13, 48000u, 2u, 32000u,  16 },
            { "is_music",     14, 48000u, 2u, 32000u,  16 },
            { "is_antiphase", 15, 48000u, 2u, 32000u,  16 },
        };
        size_t s;
        for (s = 0u; s < sizeof signals / sizeof signals[0]; ++s) {
            uint8_t* adts = (uint8_t*)malloc(1u << 20);
            int16_t* pcm = (int16_t*)malloc(
                (size_t)signals[s].frames * 1024u * 2u *
                sizeof(int16_t));
            size_t adts_len = 0u;
            char name[128];
            CHECK(test_encoder_init(&te, signals[s].rate,
                                    signals[s].channels,
                                    signals[s].bitrate) ==
                  RIN_MEDIA_AAC_ENCODE_OK);
            CHECK(encode_signal(&te, signals[s].kind,
                                signals[s].channels, signals[s].rate,
                                signals[s].frames, adts, 1u << 20,
                                &adts_len, pcm) == 0);
            snprintf(name, sizeof name, "aac_%s.adts", signals[s].name);
            CHECK(write_file(dir, name, adts, adts_len) == 0);
            snprintf(name, sizeof name, "aac_%s.pcm", signals[s].name);
            CHECK(write_file(dir, name, pcm,
                             (size_t)signals[s].frames * 1024u *
                             signals[s].channels *
                             sizeof(int16_t)) == 0);
            free(adts);
            free(pcm);
            free(te.scratch);
        }
    }

    /* ---- non-multiple-of-1024 stream: 10000 samples, last frame
     * zero-padded by the caller per the documented contract ---- */
    CHECK(test_encoder_init(&te, 48000u, 2u, 128000u) ==
          RIN_MEDIA_AAC_ENCODE_OK);
    {
        uint8_t* adts = (uint8_t*)malloc(1u << 20);
        int16_t* pcm = (int16_t*)malloc(10000u * 2u * sizeof(int16_t));
        size_t adts_len = 0u;
        int i;
        fill_pcm(pcm, 1, 2u, 48000u, 0, 10000);
        /* 10 content frames (the last zero-padded past sample
         * 10000) plus one all-zero flush frame, so the decoded
         * stream -- delayed by one frame -- carries the whole
         * 10000-sample signal; see the header's delay note. */
        for (i = 0; i < 11; ++i) {
            int16_t frame[2048];
            size_t w = 0u;
            memset(frame, 0, sizeof frame);
            if (i < 9)
                memcpy(frame, pcm + (size_t)i * 1024 * 2,
                       1024u * 2u * sizeof(int16_t));
            else if (i == 9)
                memcpy(frame, pcm + (size_t)i * 1024 * 2,
                       (10000u - 9216u) * 2u * sizeof(int16_t));
            CHECK(rin_media_aac_encode_adts_frame(
                      &te.enc, frame, adts + adts_len,
                      (1u << 20) - adts_len, &w) ==
                  RIN_MEDIA_AAC_ENCODE_OK);
            adts_len += w;
        }
        CHECK(write_file(dir, "aac_odd.adts", adts, adts_len) == 0);
        CHECK(write_file(dir, "aac_odd.pcm", pcm,
                         10000u * 2u * sizeof(int16_t)) == 0);
        free(adts);
        free(pcm);
    }
    free(te.scratch);

    test_window_switching();
    test_reservoir();
    test_tns();
    test_tns_reservoir_guard();
    test_tns_pns_choice_pricing();
    test_ms();
    test_pns();
    test_intensity();
    test_bit_exactness();

    printf("test_aac_encode: checks=%d failures=%d\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
