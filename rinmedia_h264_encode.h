/* SPDX-License-Identifier: MIT */
#ifndef RIN_MEDIA_H264_ENCODE_H
#define RIN_MEDIA_H264_ENCODE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIN_MEDIA_H264_ENCODE_ABI_V1 1u
/* Constrained encoder subset: 8-bit 4:2:0, frame dimensions
 * that are multiples of 16, CAVLC entropy coding with Baseline
 * profile by default, or CABAC entropy coding with Main profile
 * when entropy_mode selects it (see the RIN_MEDIA_H264_ENTROPY_*
 * values; the coded syntax subset is the same either way). IDR
 * pictures choose per macroblock between Intra_16x16 and Intra_4x4
 * (see intra_mode below). An optional macroblock-level adaptive
 * quantization (see aq_strength below) offsets each macroblock's
 * QP around the picture QP by an activity-derived amount carried
 * in mb_qp_delta; with it disabled every macroblock uses the
 * picture QP exactly. With idr_interval >= 2, P pictures sit
 * between IDRs (IPPP, no B pictures): one reference (the previous
 * reconstructed picture), P_L0_16x16 and P_Skip macroblocks,
 * quarter-pel luma motion compensation (6-tap half-pel) and
 * eighth-pel chroma compensation, median motion vector prediction,
 * sliding-window reference marking, and a scene-cut rule that
 * forces an IDR when the mean absolute luma difference against the
 * reference exceeds 32. Two appended options (slice 34, see
 * sub_partitions and max_ref_frames below) widen the P-slice
 * subset: sub-16x16 inter partitions (P_L0_16x8, P_L0_8x16 and
 * P_8x8 with 8x8 / 8x4 / 4x8 / 4x4 sub-partitions, chosen per
 * macroblock by rate-distortion trials) and up to four reference
 * pictures (the most recent reconstructed pictures, most recent
 * first in list 0). Both default to the original subset, and with
 * both at their defaults the output is bit-identical to the
 * pre-slice-34 encoder in every mode. Interlaced content remains
 * an explicit unsupported boundary of this subset, not a silently
 * approximated feature.
 * Deblocking is disabled in every slice
 * (disable_deblocking_filter_idc = 1), so the decoder output is
 * exactly the encoder's reconstruction. */
#define RIN_MEDIA_H264_ENCODE_MAX_WIDTH 1920u
#define RIN_MEDIA_H264_ENCODE_MAX_HEIGHT 1088u
#define RIN_MEDIA_H264_ENCODE_MAX_QP 51u
/* Largest supported rate-control lookahead, in frames (see
 * lookahead_frames in the config). 60 frames is two seconds at
 * 30 fps; the scratch cost is (lookahead_frames + 2) source
 * frames, so the bound also caps the caller's memory exposure
 * (about 190 MB at 1920x1088 -- callers opt in explicitly). */
#define RIN_MEDIA_H264_ENCODE_MAX_LOOKAHEAD_FRAMES 60u

enum {
    RIN_MEDIA_H264_ENCODE_OK = 0,
    RIN_MEDIA_H264_ENCODE_INVALID = -1,
    RIN_MEDIA_H264_ENCODE_UNSUPPORTED = -3,
    RIN_MEDIA_H264_ENCODE_OUTPUT_TOO_SMALL = -4,
    RIN_MEDIA_H264_ENCODE_LIMIT = -5
};

/* Values for RinMediaH264EncodeConfigV1.entropy_mode. */
enum {
    /* CAVLC entropy coding, Baseline profile: the original
     * subset. Every previously valid config carries this value
     * (the field is appended; see entropy_mode below), and its
     * output is bit-identical to the pre-CABAC encoder in every
     * mode (fixed-QP, CBR, VBR, CRF, with or without AQ). */
    RIN_MEDIA_H264_ENTROPY_CAVLC = 0,
    /* CABAC entropy coding (ITU-T H.264 clause 9.3), Main
     * profile: the SPS carries profile_idc 77 and the PPS
     * entropy_coding_mode_flag 1. The coded syntax is exactly
     * the syntax the CAVLC path emits (same macroblock types,
     * partitions, single reference, no B pictures), entropy-coded
     * with the standard's context modelling: mb_type, mb_skip_flag,
     * coded_block_pattern, mb_qp_delta, mvd, the Intra_4x4 mode
     * fields, intra_chroma_pred_mode and the residual coefficient
     * syntax for the 4x4 luma/chroma blocks and the 16x16 /
     * chroma DC blocks. cabac_init_idc is fixed at 0 for P
     * slices. Rate control and AQ compose unchanged (the
     * controllers read emitted bits; the mb_qp_delta values are
     * the same values, entropy-coded differently). */
    RIN_MEDIA_H264_ENTROPY_CABAC = 1
};

/* Values for RinMediaH264EncodeConfigV1.rc_mode. */
enum {
    /* Legacy behaviour, and the default (the field was a
     * must-be-zero reserved slot before slice 30, so every
     * previously valid config selects this): target_bitrate 0 is
     * fixed-QP coding, nonzero is the slice-21 CBR controller.
     * Output in this mode is bit-identical to the pre-slice-30
     * encoder. */
    RIN_MEDIA_H264_RC_LEGACY = 0,
    /* Constant-quality mode: the picture QP derives from the
     * crf field (below) plus a frame-type offset and a measured
     * complexity adjustment, and the bitrate floats freely --
     * there is no rate target. An optional peak cap rides in
     * max_bitrate. target_bitrate must be 0 in this mode. */
    RIN_MEDIA_H264_RC_CRF = 1,
    /* Variable-bitrate mode: target_bitrate is a long-run
     * AVERAGE (one-second correction horizon), and max_bitrate
     * is a peak cap enforced through the VBV machinery with a
     * buffer of max_bitrate bits by default. Complex segments
     * may burst toward the cap; simple segments bank the
     * difference. */
    RIN_MEDIA_H264_RC_VBR = 2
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
    uint32_t qp;      /* 0..51, fixed for the stream in fixed-QP
                       * mode; ignored (but still range-checked)
                       * when rate control is enabled below */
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
    /* Formerly reserved1[0] of the tail pair: rate-control target
     * bitrate in bits per second. 0 (the default) disables rate
     * control: the stream is encoded at the fixed qp above and the
     * output is bit-identical to the pre-rate-control encoder.
     * Nonzero enables the frame-level rate control documented in
     * rinmedia_h264_encode.c (VBV-style buffer model, per-frame QP
     * carried by slice_qp_delta; frame-level, with the optional
     * multi-frame planning of the lookahead_frames field below.
     * In VBR mode (rc_mode below) this field is the long-run
     * average rather than a per-second target; in CRF mode it
     * must be 0.
     * The aq_strength redistribution below is orthogonal to the
     * controller: it moves quantization between macroblocks of a
     * picture around the picture QP the controller picks). */
    uint32_t target_bitrate;
    /* Formerly reserved1[1] of the tail pair: stream frame rate in
     * pictures per second (1..1000). Required when target_bitrate
     * is nonzero (the rate model works in bits per frame interval);
     * must be 0 when target_bitrate is 0. Callers with a rational
     * rate (e.g. 30000/1001) round to the nearest integer; the
     * induced rate error is far below the controller's tolerance. */
    uint32_t frame_rate;
    /* Appended rate-control parameters (the struct_size field
     * covers these). All are consulted only when target_bitrate
     * is nonzero, and all must be 0 when it is 0. */
    /* VBV buffer capacity in bits. 0 selects the default: one
     * second of target bits (target_bitrate bits). */
    uint32_t vbv_buffer_bits;
    /* Frame QP bounds for rate control. min_qp == max_qp == 0
     * selects the defaults 10 and 45: below 10 this CAVLC subset
     * spends large bit counts for negligible distortion gain, and
     * above 45 the quantiser step (doubling every 6 QP) makes
     * picture quality collapse faster than the buffer can reward.
     * Otherwise 0 <= min_qp <= max_qp <= 51 with max_qp >= 1. */
    uint32_t min_qp;
    uint32_t max_qp;
    /* Appended macroblock-level adaptive quantization strength
     * (the struct_size field covers it), in thousandths of the
     * nominal strength: 0 (the default) disables AQ -- every
     * macroblock is coded at the picture QP, mb_qp_delta is always
     * 0, and the output is bit-identical to the pre-AQ encoder in
     * both fixed-QP and rate-control mode. 1000 is strength 1.0
     * and 2000 (the maximum) is strength 2.0; anything above 2000
     * is invalid. AQ applies in both fixed-QP and rate-control
     * mode: each macroblock's QP is the picture QP plus an
     * activity-derived offset in [-6, +6], clamped to [0, 51]; the
     * rate-control min_qp / max_qp bounds bind the picture QP only
     * and do not clamp the per-macroblock offsets (see the AQ
     * section of rinmedia_h264_encode.c). */
    uint32_t aq_strength;
    /* Formerly reserved2[0]: rate-control mode, one of the
     * RIN_MEDIA_H264_RC_* values. 0 (legacy) is what every
     * pre-slice-30 config carries, because the slot had to be
     * zero; see the mode enum for the semantics. The mode is
     * consulted together with the fields below it; invalid
     * combinations fail config validation (typed, at config
     * time) rather than being silently reinterpreted. */
    uint32_t rc_mode;
    /* Formerly reserved2[1]: CRF quality in milli-QP (the
     * config's fractional knobs are integer per-mille values --
     * see aq_strength -- and a quality factor needs sub-QP
     * resolution): 28000 is quality 28.0, on the same scale as
     * the fixed qp field. Consulted only in CRF mode, where it
     * is required and must lie in [1000, 51000] (1.0..51.0;
     * 0 would be indistinguishable from "unset", and QP-0
     * quality remains reachable through the fixed-QP mode).
     * Must be 0 in legacy and VBR modes. */
    uint32_t crf;
    /* Formerly reserved2[2]: peak bitrate cap in bits per
     * second. Legacy mode: must be 0. CRF mode: 0 leaves the
     * stream uncapped (frame_rate and vbv_buffer_bits must then
     * also be 0 -- there is no time base); nonzero caps the
     * stream through the VBV guard machinery (frame_rate is
     * then required; vbv_buffer_bits 0 selects a capacity of
     * one second of peak bits). VBR mode: 0 selects twice the
     * average target_bitrate; a nonzero value must be at least
     * target_bitrate (a cap below the average is a config
     * error, not a constraint the controller could meet). */
    uint32_t max_bitrate;
    /* Appended entropy-coding selection (the struct_size field
     * covers it): one of the RIN_MEDIA_H264_ENTROPY_* values.
     * Configs written against the pre-CABAC header fail the
     * struct_size check, exactly as with every appended field
     * before this one; callers set the field explicitly. 0
     * (CAVLC) keeps Baseline profile and bit-identical output;
     * 1 (CABAC) switches the stream to Main profile with CABAC
     * entropy coding of the same syntax subset. Any other value
     * is invalid. The selection is orthogonal to rate control,
     * AQ and the intra policy. */
    uint32_t entropy_mode;
    /* Appended rate-control lookahead, in frames (the
     * struct_size field covers it). 0 (the default, and what
     * every pre-slice-32 config carries) disables lookahead:
     * the controllers stay causal and the output is
     * bit-identical to the pre-lookahead encoder in every mode
     * and entropy setting. A value N in [1,
     * RIN_MEDIA_H264_ENCODE_MAX_LOOKAHEAD_FRAMES] makes the
     * encoder queue up to N source frames before emitting: each
     * rin_media_h264_encode_frame call copies its frame into the
     * queue, and once the queue holds N + 1 frames the oldest is
     * encoded with knowledge of the N that follow it (a cheap
     * source-domain analysis estimates each queued frame's cost;
     * see the lookahead section of rinmedia_h264_encode.c).
     * Calls that only queue return success with
     * *bytes_written == 0; rin_media_h264_encode_flush drains
     * the queue at end of stream. The delay is exactly N frames.
     * Lookahead is a rate-control feature: it requires an active
     * controller (legacy CBR, VBR, or CRF -- a fixed-QP config
     * with lookahead_frames != 0 is invalid, because there is no
     * QP decision for the planner to make), and values above
     * the maximum are invalid. The scratch grows by
     * (lookahead_frames + 2) source frames plus a few dozen
     * bytes per queued frame of analysis records. */
    uint32_t lookahead_frames;
    /* Appended sub-16x16 inter partitions (the struct_size field
     * covers it): 0 (the default, and what every pre-slice-34
     * config carries) restricts P slices to P_L0_16x16 and
     * P_Skip macroblocks, bit-identical to the original subset.
     * 1 additionally enables P_L0_16x8, P_L0_8x16 and P_8x8
     * (whose sub-partitions are 8x8, 8x4, 4x8 and 4x4), chosen
     * per macroblock by the same rate-distortion trial machinery
     * as the other macroblock decisions, in both entropy modes.
     * Any other value is invalid. The option is independent of
     * rate control, AQ and the entropy selection. */
    uint32_t sub_partitions;
    /* Appended maximum reference count (the struct_size field
     * covers it): 0 resolves to 1, and 1 (what every pre-slice-34
     * stream effectively used) keeps the single-reference subset:
     * list 0 is the previous reconstructed picture and the output
     * is bit-identical to the original subset whenever
     * sub_partitions is also 0. Values 2..4 keep that many most
     * recent reconstructed pictures as list 0 (most recent
     * first); the SPS then carries max_num_ref_frames equal to
     * the resolved value and the PPS carries it as the default
     * active count, and every inter partition of a P macroblock
     * chooses its reference by rate-distortion-priced search.
     * The bound of 4 matches the decoder's default reference
     * capacity (RinMediaH264DecodeConfigV1.max_ref_frames
     * defaults to 4), so streams stay decodable by a
     * default-configured in-house decoder; values above 4 are
     * invalid. The scratch grows by (resolved - 1) additional
     * frame buffers when the resolved value exceeds 1 or
     * sub_partitions is enabled. */
    uint32_t max_ref_frames;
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
    /* Appended (the struct_size field covers these): the most
     * recent picture's emitted size and the QP it was coded at
     * (the configured fixed QP when rate control is off), and the
     * rate-control buffer state after that picture. The buffer
     * level is the model's decoder-buffer fullness in bits,
     * clamped to [0, rc_buffer_capacity_bits]; rc_clamped_bits is
     * the cumulative number of bits the clamping has discarded
     * (nonzero means actual frames overran the model: an underflow
     * or overflow the QP bounds could not prevent). All rc_*
     * fields are 0 when rate control is off. */
    uint32_t last_frame_bytes;
    uint32_t last_frame_qp;
    int32_t rc_buffer_level_bits;
    uint32_t rc_buffer_capacity_bits;
    uint32_t rc_clamped_bits; /* saturates at UINT32_MAX */
    uint32_t rc_enabled;
    /* Appended (the struct_size field covers these): the
     * rate-control mode in effect (one of the
     * RIN_MEDIA_H264_RC_* values; legacy whenever rc_enabled is
     * 0), the resolved peak cap in bits per second (0 when the
     * stream is uncapped: legacy mode, or CRF without
     * max_bitrate), and the VBR controller's cumulative average
     * error in bits (actual minus target, saturating; 0 outside
     * VBR mode). In CRF mode with a cap and in VBR mode the
     * rc_buffer_* fields describe the peak-rate VBV model; in
     * uncapped CRF mode they are 0 because no buffer model
     * runs. */
    uint32_t rc_mode;
    uint32_t rc_peak_bitrate;
    int32_t rc_avg_error_bits;
    /* Appended (the struct_size field covers these): the most
     * recent picture's sub-16x16 partition counts, nonzero only
     * when the config enables sub_partitions. mb_part_16x8 and
     * mb_part_8x16 count macroblocks coded P_L0_16x8 / P_L0_8x16;
     * mb_part_8x8 counts macroblocks coded P_8x8 or P_8x8ref0
     * (mb_inter above counts every non-skip inter macroblock,
     * these included). mb_multiref counts inter macroblocks at
     * least one of whose partitions referenced a picture other
     * than list entry 0 (nonzero only when max_ref_frames
     * resolves above 1). */
    uint32_t mb_part_16x8;
    uint32_t mb_part_8x16;
    uint32_t mb_part_8x8;
    uint32_t mb_multiref;
    /* Appended with the 4x4 evidence: macroblocks of the most
     * recent picture coded P_8x8 with at least one 4x4
     * sub-partition (a subset of mb_part_8x8). */
    uint32_t mb_part_4x4;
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
    /* Appended: rate-control state (zero when rate control is
     * off). The buffer level and complexity estimates are doubles:
     * the controller's arithmetic is exact integer wherever the
     * bitstream is concerned (emitted bits are counted, never
     * estimated), and the doubles only steer QP choice, which is
     * itself written into the stream, so output bytes are a
     * deterministic function of the input on any IEEE-754 host. */
    uint32_t rc_enabled;
    uint32_t rc_target_bitrate;
    uint32_t rc_frame_rate;
    uint32_t rc_vbv_bits;      /* resolved capacity (never 0 on) */
    uint32_t rc_min_qp;
    uint32_t rc_max_qp;
    uint32_t rc_pic_init_qp;   /* pic_init_qp for the whole stream
                                * in rate-control mode */
    int32_t rc_prev_qp;        /* QP of the last coded picture,
                                * -1 before the first */
    uint32_t rc_x_valid;       /* bit 0: intra estimate, bit 1:
                                * inter estimate */
    uint32_t rc_idr_credit;    /* pictures since the last IDR
                                * (the effective GOP length's
                                * basis for intra pricing) */
    uint32_t stat_frame_bytes; /* last picture's access-unit size */
    uint32_t stat_frame_qp;    /* last picture's QP */
    uint32_t rc_pad;
    double rc_buffer_level;    /* bits, in [0, rc_vbv_bits] */
    double rc_x_intra;         /* complexity: bits * 2^(qp/6) */
    double rc_x_inter;
    uint64_t rc_clamped_bits;  /* cumulative clamping discards */
    /* Appended: adaptive-quantization state (all zero / NULL when
     * AQ is off). aq_strength is the resolved per-mille strength
     * from the config. mb_qp / mb_qp_chroma are the quantisers of
     * the macroblock currently being planned or written; they
     * equal the picture QP for every macroblock when AQ is off,
     * and during a P_Skip trial they hold the slice's running QP
     * (the QP the decoder assigns the skipped macroblock), so the
     * skip legality test and its RD price are evaluated at the QP
     * the skip would actually carry. aq_offsets points into the
     * scratch at one signed offset byte per macroblock for the
     * current picture (recomputed from the source before each
     * picture's two passes); NULL when AQ is off. */
    uint32_t aq_strength;
    int32_t mb_qp;
    int32_t mb_qp_chroma;
    int8_t* aq_offsets;
    /* Appended: slice-30 rate-control mode state (zero in
     * legacy fixed-QP operation). rc_mode is one of the
     * RIN_MEDIA_H264_RC_* values; rc_enabled above is set for
     * every mode except legacy-with-target-0. rc_peak_bitrate
     * is the resolved peak cap (VBR default applied; 0 when
     * uncapped). In VBR and capped-CRF operation rc_vbv_bits /
     * rc_buffer_level describe the PEAK-rate buffer (filled at
     * rc_peak_bitrate), while the VBR average is enforced by
     * rc_avg_error, the cumulative (actual - target) bits the
     * one-second-horizon correction repays. rc_x_slow_intra /
     * rc_x_slow_inter are the CRF controller's per-type slow
     * blends (0.05/0.95 per picture) of the base-QP bit cost
     * defined in rinmedia_h264_encode.c -- the long-run
     * anchors the CRF complexity adjustment measures each
     * picture type's predicted cost against (per type, because
     * an IDR costs 6-10x an inter picture at their base QPs,
     * so no single anchor can serve both). */
    uint32_t rc_mode;
    uint32_t rc_crf_milli;
    uint32_t rc_peak_bitrate;
    uint32_t rc_pad30;
    double rc_x_slow_intra;
    double rc_x_slow_inter;
    double rc_avg_error;
    /* Appended: CABAC state (all zero / NULL when CAVLC is
     * selected). entropy_mode is the resolved selection from the
     * config. The remaining pointers address the per-macroblock
     * CABAC neighbour-context arrays in the scratch, present only
     * in CABAC mode (see the scratch layout in
     * rinmedia_h264_encode.c): the coded block patterns, the
     * per-macroblock syntax flags the context derivation reads
     * (skip / intra / Intra_16x16 / qp-delta presence / DC coded
     * flags), the intra chroma prediction modes, the carried
     * mb_qp_delta values and the motion vector differences of
     * the macroblocks already committed in the current picture.
     * Like the other per-picture arrays they are rewritten by
     * every committed macroblock and read only for neighbours. */
    uint32_t entropy_mode;
    uint8_t* cab_cbp;     /* per MB: luma bits 0..3, chroma 4..5 */
    uint8_t* cab_flags;   /* per MB: H264_CAB_FLAG_* bits */
    uint8_t* cab_cmode;   /* per MB: intra_chroma_pred_mode */
    int8_t* cab_qpdelta;  /* per MB: mb_qp_delta when present */
    int16_t* cab_mvd;     /* per MB: mvd x, y (quarter-pel) */
    /* Appended: rate-control lookahead state (all zero / NULL
     * when lookahead_frames is 0). The ring holds
     * la_frames + 1 packed source frames awaiting emission,
     * oldest first from la_head; la_count are queued. la_prev
     * is the most recently emitted source frame, kept so the
     * analysis of the next queued frame can chain against it
     * after a full drain. The per-slot analysis records
     * (la_proxy_intra / la_proxy_inter / la_cut) are the
     * estimator's raw costs and predicted scene cut for each
     * queued frame. la_cal_intra / la_cal_inter calibrate the
     * raw costs into the controllers' complexity units from
     * measured pictures (per type, la_cal_valid bits); until a
     * type is calibrated the planner falls back to the causal
     * complexity estimate for that type. */
    uint32_t la_frames;     /* configured lookahead (0 = off) */
    uint32_t la_head;       /* ring slot of the oldest queued */
    uint32_t la_count;      /* frames queued, not yet emitted */
    uint32_t la_prev_valid; /* la_prev holds a real frame */
    uint8_t* la_ring;       /* (la_frames + 1) packed frames */
    uint8_t* la_prev;       /* last emitted source frame */
    double* la_proxy_intra; /* per slot: intra cost estimate */
    double* la_proxy_inter; /* per slot: inter cost estimate */
    uint8_t* la_cut;        /* per slot: predicted scene cut */
    double la_cal_intra;    /* X units per intra proxy unit */
    double la_cal_inter;    /* X units per inter proxy unit */
    uint32_t la_cal_valid;  /* bit 0: intra, bit 1: inter */
    uint32_t la_pad;
    /* Appended: slice-33 startup seed. Before the first intra
     * picture has been measured, the intra complexity estimate
     * is seeded from the first picture's own source-domain
     * intra cost (the lookahead estimator's intra proxy, times
     * a fixed calibration) instead of the flat ~1 bit/pixel
     * constant the controller originally used; rc_x_seed_intra
     * holds that seeded X (0 = no seed: no picture seen yet, or
     * the first intra measurement has landed and replaced it).
     * It steers only the first picture's QP choice (and, via
     * the inter seed at intra / 6, the second picture's);
     * rc_x_valid stays clear until a real measurement exists,
     * so the update rules (first measurement replaces, CRF
     * anchor seeding) are untouched. */
    double rc_x_seed_intra;
    /* Appended: slice-34 sub-16x16 partitions and multiple
     * references (all zero / NULL when both config options are
     * at their defaults, in which case the original code paths
     * run unchanged and the scratch layout is the pre-slice-34
     * one). part_enabled is the resolved sub_partitions option;
     * max_refs the resolved max_ref_frames (1..4). When either
     * feature is on, the reference pictures live in a ring of
     * max_refs + 1 frame buffers in the scratch: ring_slot is
     * the slot the current picture reconstructs into, and
     * dpb_slot[0..dpb_count) are the ring slots of list 0, most
     * recent first (dpb_y/u/v[i] point at dpb_slot[i]'s planes).
     * The per-4x4-block motion state the partition-aware
     * prediction derivation reads lives in part_mv (quarter-pel
     * vectors), part_ref (list index, -1 for intra blocks) and
     * -- for the CABAC mvd neighbour derivation -- part_mvd
     * (the coded motion vector differences); all three are
     * per-4x4-block grids over the picture, written by the
     * partition plan in coding order and rolled back with the
     * macroblock snapshot on trial encodes. The per-picture
     * statistics count the partition shapes and multi-reference
     * macroblocks of the most recent picture. */
    uint32_t part_enabled;
    uint32_t max_refs;
    uint32_t ring_slot;
    uint32_t dpb_count;
    uint32_t dpb_slot[4];
    const uint8_t* dpb_y[4];
    const uint8_t* dpb_u[4];
    const uint8_t* dpb_v[4];
    uint8_t* ring_base;
    int16_t* part_mv;  /* per 4x4 block: mv x, y */
    int8_t* part_ref;  /* per 4x4 block: list index or -1 */
    int16_t* part_mvd; /* per 4x4 block: mvd x, y (CABAC ctx) */
    uint32_t stat_mb_p16x8;
    uint32_t stat_mb_p8x16;
    uint32_t stat_mb_p8x8;
    uint32_t stat_mb_multiref;
    uint32_t stat_mb_p4x4;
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
 * strides) as one Annex B access unit. When lookahead is enabled
 * (config lookahead_frames > 0) the call instead queues a copy of
 * the frame and returns success with *bytes_written == 0 until the
 * queue holds lookahead_frames + 1 frames; from then on each call
 * emits the oldest queued frame's access unit, so output lags
 * input by exactly lookahead_frames frames and the queued tail
 * must be drained with rin_media_h264_encode_flush. The output
 * span is failure-atomic in both paths: a too-small span queues
 * nothing and emits nothing, and the caller may retry the same
 * call with a larger span. With an IDR interval of 0 or 1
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

/* Emit one queued picture when lookahead is enabled. Each call
 * encodes the oldest queued frame into the output span (the same
 * failure-atomic contract as rin_media_h264_encode_frame: a
 * too-small span emits nothing and the frame stays queued) and
 * returns success with *bytes_written > 0; when nothing is
 * queued -- the stream is drained, or lookahead is disabled and
 * nothing is ever queued -- it returns success with
 * *bytes_written == 0. Callers drain at end of stream by calling
 * until *bytes_written == 0; pictures come out in input order,
 * exactly one per call, so the drained tail is the input's last
 * lookahead_frames frames in order. Flushing a partially drained
 * encoder and then feeding more frames is legal: the queue just
 * refills. */
int rin_media_h264_encode_flush(RinMediaH264EncoderV1* encoder,
                                uint8_t* output,
                                size_t output_capacity,
                                size_t* bytes_written);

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
