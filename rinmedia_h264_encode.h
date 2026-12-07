/* SPDX-License-Identifier: MIT */
#ifndef RIN_MEDIA_H264_ENCODE_H
#define RIN_MEDIA_H264_ENCODE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIN_MEDIA_H264_ENCODE_ABI_V1 1u
/* Constrained encoder subset: Baseline profile, 8-bit 4:2:0, frame
 * dimensions that are multiples of 16, CAVLC entropy coding. IDR
 * pictures choose per macroblock between Intra_16x16 and Intra_4x4
 * (see intra_mode below). With idr_interval >= 2, P pictures sit
 * between IDRs (IPPP, no B pictures): one reference (the previous
 * reconstructed picture), P_L0_16x16 and P_Skip macroblocks,
 * quarter-pel luma motion compensation (6-tap half-pel) and
 * eighth-pel chroma compensation, median motion vector prediction,
 * sliding-window reference marking, and a scene-cut rule that
 * forces an IDR when the mean absolute luma difference against the
 * reference exceeds 32. CABAC, multiple references, sub-16x16 inter
 * partitions and interlaced content are explicit unsupported
 * boundaries of this subset, not silently approximated features.
 * Deblocking is disabled in every slice
 * (disable_deblocking_filter_idc = 1), so the decoder output is
 * exactly the encoder's reconstruction. */
#define RIN_MEDIA_H264_ENCODE_MAX_WIDTH 1920u
#define RIN_MEDIA_H264_ENCODE_MAX_HEIGHT 1088u
#define RIN_MEDIA_H264_ENCODE_MAX_QP 51u

enum {
    RIN_MEDIA_H264_ENCODE_OK = 0,
    RIN_MEDIA_H264_ENCODE_INVALID = -1,
    RIN_MEDIA_H264_ENCODE_UNSUPPORTED = -3,
    RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL = -4,
    RIN_MEDIA_H264_ENCODE_LIMIT = -5
};

/* Values for RinMediaH264EncodeConfigV1.intra_mode. */
enum {
    /* Rate-distortion choice per macroblock (SSE + lambda * bits,
     * lambda = 0.85 * 2^((QP-12)/3)); both modes stay reachable. */
    RIN_MEDIA_H264_INTRA_AUTO = 0,
    /* Every macroblock Intra_16x16: the pre-Intra_4x4 behaviour,
     * bit-identical to the original subset. */
    RIN_MEDIA_H264_INTRA_FORCE_16X16 = 1,
    /* Every macroblock Intra_4x4 (chroma still uses the shared 8x8
     * chroma prediction). */
    RIN_MEDIA_H264_INTRA_FORCE_4X4 = 2
};

typedef struct RinMediaH264EncodeConfigV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t reserved0;
    uint32_t width;   /* pixels, multiple of 16 */
    uint32_t height;  /* pixels, multiple of 16 */
    uint32_t qp;      /* 0..51, fixed for the stream */
    /* Formerly reserved1[0]: intra prediction policy for I pictures
     * (and for intra macroblocks inside P pictures); one of the
     * RIN_MEDIA_H264_INTRA_* values. */
    uint32_t intra_mode;
    /* Formerly reserved1[1]: IDR interval in pictures. 0 or 1 keeps
     * the original all-IDR behaviour (and its exact bitstream);
     * N >= 2 makes every Nth picture an IDR with P pictures between,
     * plus an IDR forced by the scene-cut rule documented in
     * rinmedia_h264_encode.c. */
    uint32_t idr_interval;
    uint32_t reserved1[2]; /* must be zero */
} RinMediaH264EncodeConfigV1;

/* Per-stream statistics of the most recent successfully encoded
 * picture, for callers (and tests) that need to know which coding
 * tools the encoder actually chose. */
typedef struct RinMediaH264EncodeStatsV1 {
    uint32_t struct_size;
    uint32_t mb_intra_16x16;
    uint32_t mb_intra_4x4;
    uint32_t mb_inter;  /* P_L0_16x16 macroblocks */
    uint32_t mb_skip;   /* P_Skip macroblocks */
    uint32_t keyframe;  /* the picture was an IDR */
} RinMediaH264EncodeStatsV1;

/* Encoder state. The reconstruction frame and per-block coefficient
 * counts live in caller-owned scratch obtained from
 * rin_media_h264_encode_scratch_size(); the encoder performs no
 * allocation and retains no pointers other than the scratch span and
 * the caller's output buffers passed per call. */
typedef struct RinMediaH264EncoderV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t ready;
    uint32_t width;
    uint32_t height;
    uint32_t qp;
    uint32_t qp_chroma;
    uint32_t mb_width;
    uint32_t mb_height;
    uint32_t idr_pic_id;
    uint8_t* scratch;
    size_t scratch_bytes;
    uint8_t* recon_y;
    uint8_t* recon_u;
    uint8_t* recon_v;
    uint8_t* nz_luma;   /* per 4x4 block TotalCoeffs, current picture */
    uint8_t* nz_chroma; /* per 4x4 block per component */
    uint32_t reserved[4];
    /* Appended state (the struct_size field covers these): GOP /
     * reference bookkeeping and per-picture mode statistics. */
    uint32_t intra_mode;    /* from the config */
    uint32_t idr_interval;  /* from the config */
    uint32_t frame_num;     /* frame_num of the last coded picture */
    uint32_t pic_count;     /* pictures coded since init */
    uint32_t stat_mb_i16;
    uint32_t stat_mb_i4;
    uint32_t stat_mb_inter;
    uint32_t stat_mb_skip;
    uint32_t last_keyframe;
    uint8_t* ref_y;    /* previous reconstructed picture (inter mode) */
    uint8_t* ref_u;
    uint8_t* ref_v;
    uint8_t* i4_modes; /* per 4x4 block: mode 0..8, or 0xff when the
                        * block's macroblock is not Intra_4x4 */
    int16_t* mb_mv;    /* per macroblock: motion vector (quarter-pel)
                        * of inter/skip macroblocks, current picture */
    uint8_t* mb_kind;  /* per macroblock: 0 intra, 1 inter, 2 skip */
    /* Appended: a pending caller-requested keyframe (see
     * rin_media_h264_encode_request_keyframe). Set by the request,
     * consumed by the next successfully encoded picture. */
    uint32_t force_keyframe;
} RinMediaH264EncoderV1;

int rin_media_h264_encode_config_valid(
    const RinMediaH264EncodeConfigV1* config);

/* Bytes of caller-owned scratch the encoder needs for this config, or 0
 * when the config is invalid. */
size_t rin_media_h264_encode_scratch_size(
    const RinMediaH264EncodeConfigV1* config);

int rin_media_h264_encode_init(
    RinMediaH264EncoderV1* encoder,
    const RinMediaH264EncodeConfigV1* config, uint8_t* scratch,
    size_t scratch_bytes);

/* Encode one caller-owned planar 4:2:0 frame (three planes with explicit
 * strides) as one Annex B access unit. With an IDR interval of 0 or 1
 * every access unit is SPS + PPS + one IDR slice and every picture is
 * a keyframe (the original subset, bit-identical). With an interval
 * N >= 2 the first access unit and every Nth are IDR (with SPS/PPS);
 * the others carry one P slice. The output span is failure-atomic: on
 * any error *bytes_written is 0 and the stream-visible encoder state
 * (configuration, IDR id, GOP position, reference picture) is
 * unchanged, so the caller may retry with a larger output span. No
 * filesystem, descriptor, service, or hardware ownership is part of
 * this API. */
int rin_media_h264_encode_frame(
    RinMediaH264EncoderV1* encoder, const uint8_t* plane_y,
    size_t stride_y, const uint8_t* plane_u, size_t stride_u,
    const uint8_t* plane_v, size_t stride_v, uint8_t* output,
    size_t output_capacity, size_t* bytes_written);

/* Whether the most recent successfully encoded picture was an IDR
 * (a keyframe a muxer must flag as a sync sample). 0 before the
 * first successful frame. */
int rin_media_h264_encode_last_frame_keyframe(
    const RinMediaH264EncoderV1* encoder);

/* Request that the next successfully encoded picture be an IDR,
 * regardless of the configured IDR interval and the scene-cut
 * rule (e.g. a muxer aligning a fragment or segment boundary).
 * The request is a flag, not a queue: repeated requests before
 * the next picture collapse into one, and a failed encode (an
 * output span too small) leaves the request pending, so the
 * retried picture is still the IDR. With an IDR interval of 0
 * or 1 every picture is an IDR anyway and the request is a
 * no-op success. Returns RIN_MEDIA_H264_ENCODE_OK, or
 * RIN_MEDIA_H264_ENCODE_INVALID for a NULL / uninitialised
 * encoder. */
int rin_media_h264_encode_request_keyframe(
    RinMediaH264EncoderV1* encoder);

/* Fill *stats (whose struct_size must be set by the caller) with the
 * mode counts of the most recent successfully encoded picture. */
int rin_media_h264_encode_stats(const RinMediaH264EncoderV1* encoder,
                                RinMediaH264EncodeStatsV1* stats,
                                size_t stats_size);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_H264_ENCODE_H */
