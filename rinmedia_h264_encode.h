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
 * dimensions that are multiples of 16, every picture an IDR I picture
 * coded with Intra_16x16 prediction and CAVLC. Inter prediction, B/P
 * pictures, CABAC, and interlaced content are explicit unsupported
 * boundaries of this slice, not silently approximated features. */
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

typedef struct RinMediaH264EncodeConfigV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t reserved0;
    uint32_t width;   /* pixels, multiple of 16 */
    uint32_t height;  /* pixels, multiple of 16 */
    uint32_t qp;      /* 0..51, fixed for the stream */
    uint32_t reserved1[4];
} RinMediaH264EncodeConfigV1;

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
 * strides) as one Annex B access unit: SPS and PPS NAL units followed by
 * one IDR slice NAL unit. Every picture is a keyframe in this subset.
 * The output span is failure-atomic: on any error *bytes_written is 0
 * and the stream-visible encoder state (configuration, IDR id) is
 * unchanged, so the caller may retry with a larger output span. No
 * filesystem, descriptor, service, or hardware ownership is part of
 * this API. */
int rin_media_h264_encode_frame(
    RinMediaH264EncoderV1* encoder, const uint8_t* plane_y,
    size_t stride_y, const uint8_t* plane_u, size_t stride_u,
    const uint8_t* plane_v, size_t stride_v, uint8_t* output,
    size_t output_capacity, size_t* bytes_written);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_H264_ENCODE_H */
