/* SPDX-License-Identifier: MIT */
#ifndef RIN_MEDIA_H264_DECODE_H
#define RIN_MEDIA_H264_DECODE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIN_MEDIA_H264_DECODE_ABI_V1 1u
/* Original H.264 decoder for the subset the RinOS media stack
 * consumes and produces (see rinmedia_h264_encode.h): CAVLC and
 * CABAC entropy coding (any cabac_init_idc), 8-bit 4:2:0, frame
 * pictures only (frame_mbs_only_flag = 1), one slice per picture,
 * I/P/B slices with the full inter partition tree (16x16 down to
 * 4x4 sub-partitions), up to 16 active references per list, spatial
 * and temporal direct modes, and picture-order-count type 0 (types
 * 1 and 2 are ordered by their frame_num derivation; B slices
 * require type 0). Inverse quantisation, the integer transforms,
 * intra prediction, quarter-pel luma / eighth-pel chroma motion
 * compensation and the in-loop deblocking filter follow ITU-T
 * H.264 exactly, so decoded pictures are bit-identical to any
 * conformant decoder's output for streams inside the subset.
 *
 * Output ordering: pictures are emitted in presentation (POC)
 * order, which for streams without B pictures is the decode order
 * and emission stays immediate (one picture per access-unit call,
 * exactly as before B support). Once a sequence carries B
 * pictures, emission lags by the sequence's reorder depth: the
 * SPS VUI max_num_reorder_frames when the bitstream restriction
 * is present, otherwise the SPS reference count latched at the
 * first B slice. rin_media_h264_decode_access_unit() then returns
 * picture_present = 0 while pictures are buffered, and the caller
 * drains the tail with rin_media_h264_decode_flush() until it
 * reports picture_present = 0. The reported delay is therefore
 * the reorder depth in pictures (at most 16; a deeper declared
 * depth is refused typed); no picture is ever lost,
 * duplicated or emitted out of POC order. A sequence change (a
 * new SPS geometry) discards buffered pictures, as it always
 * discarded the reference chain.
 *
 * Explicit unsupported boundaries (a typed
 * RIN_MEDIA_H264_DECODE_UNSUPPORTED, never a silent approximation):
 * SP/SI slices, I_PCM macroblocks, reference-list reordering,
 * weighted prediction (including implicit weighted bipred,
 * weighted_bipred_idc = 2, and weighted_pred_flag on P slices),
 * MMCO operations 3, 4 and 6 (sliding-window and operations 1, 2
 * and 5 are applied), B slices with pic_order_cnt_type other
 * than 0, 8x8 transform (transform_8x8_mode_flag), scaling
 * matrices, slice groups (FMO), redundant pictures, interlaced /
 * field / MBAFF pictures, chroma formats other than 4:2:0, bit
 * depths other than 8, and sequence parameter sets beyond the
 * geometry and reference-count caps of the decode config. A slice
 * that disables the deblocking filter
 * (disable_deblocking_filter_idc = 1, as the librinmedia encoder
 * emits) skips filtering for that picture; any other slice is
 * filtered with the standard's filter.
 *
 * Correctness is the goal of this slice; throughput is not
 * optimised (the CAVLC reader resolves codes by table scan and the
 * motion compensation is a direct per-sample implementation).
 *
 * The decoder is allocation-free: all picture and context storage
 * lives in caller-owned scratch sized by
 * rin_media_h264_decode_scratch_size() for the config's geometry and
 * reference caps. Input is Annex B access units, one picture per
 * call; parameter sets may arrive in-band or be installed ahead of
 * time from an AVCDecoderConfigurationRecord (the avcC payload an
 * MP4 demuxer surfaces) via rin_media_h264_decode_configure_avcc().
 * Output is the visible (cropped) picture packed as I420: the luma
 * plane (width x height), then Cb and Cr (width/2 x height/2 each),
 * with tight strides, written into the caller's output span. */
#define RIN_MEDIA_H264_DECODE_MAX_WIDTH 1920u
#define RIN_MEDIA_H264_DECODE_MAX_HEIGHT 1088u
#define RIN_MEDIA_H264_DECODE_MAX_REF_FRAMES 16u

enum {
    RIN_MEDIA_H264_DECODE_OK = 0,
    RIN_MEDIA_H264_DECODE_INVALID = -1,     /* API misuse / bad config */
    RIN_MEDIA_H264_DECODE_CORRUPT = -2,     /* bitstream violates the
                                             * standard's syntax or
                                             * the decoder's state */
    RIN_MEDIA_H264_DECODE_UNSUPPORTED = -3, /* valid H.264 outside
                                             * the documented subset */
    RIN_MEDIA_H264_DECODE_OUTPUT_TOO_SMALL = -4,
    RIN_MEDIA_H264_DECODE_LIMIT = -5        /* scratch too small */
};

/* Decode caps. The decoder's scratch is sized for pictures up to
 * max_width x max_height (coded, MB-aligned) and up to
 * max_ref_frames stored reference pictures; a sequence parameter
 * set beyond either cap is rejected with
 * RIN_MEDIA_H264_DECODE_UNSUPPORTED. Zero selects the subset
 * defaults (1920x1088, 4 reference pictures). */
typedef struct RinMediaH264DecodeConfigV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t reserved0;
    uint32_t max_width;
    uint32_t max_height;
    uint32_t max_ref_frames;
    uint32_t reserved1[3]; /* must be zero */
} RinMediaH264DecodeConfigV1;

/* Description of the picture produced by one
 * rin_media_h264_decode_access_unit() call. When picture_present is
 * 0 the access unit carried no coded picture (parameter sets and
 * other non-picture NAL units only) and the remaining fields are 0.
 * The picture bytes occupy frame_bytes at the start of the caller's
 * output span, laid out as packed I420 at the visible dimensions. */
typedef struct RinMediaH264DecodedFrameV1 {
    uint32_t struct_size;
    uint32_t picture_present;
    uint32_t width;  /* visible (cropped) picture size */
    uint32_t height;
    uint32_t coded_width;  /* MB-aligned coded size */
    uint32_t coded_height;
    uint32_t keyframe;     /* the picture was an IDR */
    uint32_t frame_num;    /* frame_num of the picture */
    size_t frame_bytes;
    /* Appended with B-picture support: the picture's
     * PicOrderCnt (presentation-order key within its sequence;
     * successive output pictures have strictly increasing poc
     * except across an IDR boundary, where the count restarts). */
    int32_t poc;
    uint32_t reserved2;
} RinMediaH264DecodedFrameV1;

/* Parsed sequence parameter set (the fields the subset's decode
 * process consumes; VUI, when present, is skipped uninterpreted). */
typedef struct RinMediaH264SpsV1 {
    uint8_t valid;
    uint8_t profile_idc;
    uint8_t level_idc;
    uint8_t reserved0;
    uint32_t sps_id;
    uint32_t log2_max_frame_num;       /* 4..16 */
    uint32_t pic_order_cnt_type;       /* 0, 1 or 2 */
    uint32_t log2_max_pic_order_cnt_lsb; /* type 0 only */
    uint32_t max_num_ref_frames;
    uint32_t gaps_in_frame_num_allowed;
    uint32_t mb_width;                 /* picture size in macroblocks */
    uint32_t mb_height;
    uint32_t crop_left;
    uint32_t crop_right;
    uint32_t crop_top;
    uint32_t crop_bottom;
    uint32_t coded_width;              /* MB-aligned pixels */
    uint32_t coded_height;
    uint32_t visible_width;            /* after cropping */
    uint32_t visible_height;
    /* Appended with B-picture support. */
    uint32_t direct_8x8_inference_flag;
    int32_t max_num_reorder_frames;    /* VUI bitstream restriction,
                                        * -1 when absent */
    int32_t max_dec_frame_buffering;   /* VUI, -1 when absent */
    uint32_t delta_pic_order_always_zero; /* pic_order_cnt_type 1 */
} RinMediaH264SpsV1;

/* Parsed picture parameter set. */
typedef struct RinMediaH264PpsV1 {
    uint8_t valid;
    uint8_t cabac;                        /* entropy_coding_mode_flag */
    uint8_t bottom_field_order_in_frame;  /* bottom_field_pic_order_
                                           * in_frame_present_flag */
    uint8_t deblocking_control_present;
    uint8_t constrained_intra_pred;
    uint8_t redundant_pic_cnt_present;
    uint8_t transform_8x8_mode;
    uint8_t reserved0;
    uint32_t pps_id;
    uint32_t sps_id;
    uint32_t num_slice_groups_minus1;
    uint32_t num_ref_idx_l0_default_minus1;
    uint32_t num_ref_idx_l1_default_minus1;
    uint32_t weighted_pred_flag;
    uint32_t weighted_bipred_idc;
    int32_t pic_init_qp_minus26;
    int32_t pic_init_qs_minus26;
    int32_t chroma_qp_index_offset;
    int32_t second_chroma_qp_index_offset; /* == chroma_qp_index_offset
                                            * when the PPS carries no
                                            * extension */
} RinMediaH264PpsV1;

/* Decoder state. Picture planes and per-macroblock context live in
 * caller-owned scratch obtained from
 * rin_media_h264_decode_scratch_size(); the parameter-set tables
 * live in this struct. The decoder retains no pointers other than
 * the scratch span. */
typedef struct RinMediaH264DecoderV1 {
    uint32_t struct_size;
    uint16_t abi_version;
    uint16_t ready;
    uint32_t max_width;
    uint32_t max_height;
    uint32_t max_ref_frames;
    uint8_t* scratch;
    size_t scratch_bytes;
    /* Parameter-set tables, indexed by the standard's id ranges. */
    RinMediaH264SpsV1 sps[32];
    RinMediaH264PpsV1 pps[256];
    /* Stream state for the active sequence. */
    int32_t active_sps;      /* index into sps[], -1 = none */
    uint32_t coded_width;    /* MB-aligned, of the active sequence */
    uint32_t coded_height;
    uint32_t mb_width;
    uint32_t mb_height;
    uint32_t prev_ref_frame_num;
    uint32_t have_prev_ref;  /* a reference picture is stored */
    uint32_t max_frame_num;  /* of the active sequence */
    uint32_t picture_id;     /* monotone id of the last stored ref */
    uint32_t refs_broken;    /* a picture failed mid-decode: the next
                              * picture must be an IDR */
    uint32_t reserved[7];
} RinMediaH264DecoderV1;

int rin_media_h264_decode_config_valid(
    const RinMediaH264DecodeConfigV1* config);

/* Bytes of caller-owned scratch the decoder needs for this config,
 * or 0 when the config is invalid. */
size_t rin_media_h264_decode_scratch_size(
    const RinMediaH264DecodeConfigV1* config);

int rin_media_h264_decode_init(
    RinMediaH264DecoderV1* decoder,
    const RinMediaH264DecodeConfigV1* config, uint8_t* scratch,
    size_t scratch_bytes);

/* Install the parameter sets carried by an
 * AVCDecoderConfigurationRecord (the content of an MP4 avcC box, as
 * surfaced by rin_media_container_inspect) and report the record's
 * NAL length size (1, 2 or 4) through *nal_length_size when it is
 * not NULL, so the caller can convert length-prefixed samples into
 * the Annex B access units rin_media_h264_decode_access_unit()
 * consumes. The record's SPS/PPS are parsed with the same subset
 * rules as in-band parameter sets. */
int rin_media_h264_decode_configure_avcc(
    RinMediaH264DecoderV1* decoder, const uint8_t* avcc,
    size_t avcc_bytes, uint32_t* nal_length_size);

/* Decode one Annex B access unit. The unit may carry parameter
 * sets (installed before any slice of the same unit is decoded),
 * at most one coded slice (the subset is one slice per picture),
 * and any number of ignored non-picture NAL units (AUD, SEI,
 * filler, end-of-sequence/stream). When the unit carries a picture
 * it is decoded into the start of the output span as packed I420
 * at the visible size and *frame describes it; when the span is
 * too small the call fails with
 * RIN_MEDIA_H264_DECODE_OUTPUT_TOO_SMALL before any picture state
 * changes, so the caller may retry with a larger span (parameter
 * sets carried by the unit stay installed).
 *
 * When the sequence carries B pictures the decoded picture may
 * stay in the reorder buffer instead of being emitted by this
 * call (picture_present = 0 in *frame, or an earlier picture is
 * emitted); see the ordering contract at the top of this header
 * and rin_media_h264_decode_flush().
 *
 * Failure handling: on any other error *frame is cleared and no
 * partial picture is emitted. A picture that fails mid-decode also
 * invalidates the stored reference chain (the next picture must be
 * an IDR), because a partially reconstructed picture can never be
 * a conformant reference; parameter sets stay installed. */
int rin_media_h264_decode_access_unit(
    RinMediaH264DecoderV1* decoder, const uint8_t* data,
    size_t size, uint8_t* output, size_t output_capacity,
    RinMediaH264DecodedFrameV1* frame, size_t frame_size);

/* Emit the next buffered picture in presentation (POC) order, if
 * any. This drains the reorder buffer at end of stream: call it
 * after the last access unit until it returns a frame with
 * picture_present = 0, which means the buffer is empty. Each call
 * emits at most one picture. When the output span is too small
 * for the buffered picture the call fails with
 * RIN_MEDIA_H264_DECODE_OUTPUT_TOO_SMALL and the picture stays
 * buffered, so the caller may retry with a larger span. For
 * streams without B pictures the buffer is always empty and this
 * call is a no-op returning picture_present = 0. */
int rin_media_h264_decode_flush(
    RinMediaH264DecoderV1* decoder, uint8_t* output,
    size_t output_capacity, RinMediaH264DecodedFrameV1* frame,
    size_t frame_size);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_H264_DECODE_H */
