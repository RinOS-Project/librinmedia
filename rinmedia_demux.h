/* SPDX-License-Identifier: MIT */
#ifndef RIN_MEDIA_DEMUX_H
#define RIN_MEDIA_DEMUX_H

#include "rinmedia_capabilities.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RIN_MEDIA_DEMUX_ABI_V1 1u
#define RIN_MEDIA_DEMUX_MAX_TRACKS 32u
#define RIN_MEDIA_DEMUX_MAX_PACKETS 256u
/* Per-track sample ceiling for the MP4 stbl indexer (slice 25).
 * The packet TABLE above stays a 256-entry window — that is its
 * ABI — but since slice 25 the stbl indexer itself grows its
 * sample storage dynamically and pages over files of any length
 * up to this ceiling: 2^20 samples per track is 4096x the old
 * total cap, ~9.7 hours of 30 fps video or ~6.2 hours of
 * 1024-sample AAC frames per track, and bounds the indexer's
 * transient memory to roughly 25 bytes per sample (~26 MiB at the
 * ceiling) for a source span that is itself capped at
 * RIN_MEDIA_CONTAINER_PROBE_MAX_BYTES. A table declaring more
 * samples than this — or more than the source has bytes for —
 * fails the index call with RIN_MEDIA_DEMUX_UNSUPPORTED; counts
 * are never trusted into an allocation before both bounds and the
 * box's own byte length have been checked. */
#define RIN_MEDIA_DEMUX_MAX_INDEXED_PACKETS 1048576u
#define RIN_MEDIA_DEMUX_MAX_PACKET_BYTES (1024u * 1024u)
#define RIN_MEDIA_DEMUX_PACKET_READ_CHUNK_BYTES (64u * 1024u)
#define RIN_MEDIA_DEMUX_CODEC_NAME_MAX 32u
/* Cap on the codec configuration bytes copied into a track record
 * (an avcC or esds payload). Records larger than the cap are
 * reported by size only; see RinMediaDemuxTrackV1.extradata_size. */
#define RIN_MEDIA_DEMUX_MAX_EXTRADATA_BYTES 512u

enum {
    RIN_MEDIA_DEMUX_OK = 0,
    RIN_MEDIA_DEMUX_INVALID = -1,
    RIN_MEDIA_DEMUX_UNSUPPORTED = -2,
    RIN_MEDIA_DEMUX_OUTPUT_TOO_SMALL = -3,
    RIN_MEDIA_DEMUX_SOURCE_FAILED = -4,
    RIN_MEDIA_DEMUX_SOURCE_STALLED = -5,
    RIN_MEDIA_DEMUX_CANCELLED = -6
};

enum {
    RIN_MEDIA_DEMUX_PACKET_KEYFRAME = 1u
};

enum {
    RIN_MEDIA_DEMUX_TRACK_UNKNOWN = 0u,
    RIN_MEDIA_DEMUX_TRACK_AUDIO = 1u,
    RIN_MEDIA_DEMUX_TRACK_VIDEO = 2u,
    RIN_MEDIA_DEMUX_TRACK_SUBTITLE = 3u
};

/* ISO-BMFF codec_id is the big-endian fourcc.  EBML codec_id is the stable
 * FNV-1a hash of the UTF-8 CodecID string; codec_name always carries the
 * bounded spelling for callers that do not use a numeric dispatch table. */
typedef struct RinMediaDemuxTrackV1 {
    uint32_t track_id;
    uint32_t kind;
    uint32_t codec_id;
    uint32_t time_scale;
    uint64_t duration_ticks;
    char codec_name[RIN_MEDIA_DEMUX_CODEC_NAME_MAX];
    /* Appended fields (the info struct's struct_size covers them):
     * for an MP4 audio track these carry the sample entry's channel
     * count and sample rate in Hz (the rate is also the track
     * time_scale by MP4 convention). Both stay 0 for tracks whose
     * container reader does not surface them. */
    uint32_t sample_rate;
    uint32_t channel_count;
    /* Appended: for an MP4 track with an edit list, the first
     * non-empty edit's media_time in track timescale ticks -- the
     * offset into the media at which presentation starts (e.g. AAC
     * priming compensation). 0 when the track has no edit list or
     * its first edit starts at the media beginning. Packet
     * timestamps are NOT shifted by this value; it is reported so
     * callers can align decoded output themselves. */
    uint32_t initial_offset_ticks;
    /* Appended: for an MP4 video track, the visual sample entry's
     * width and height in pixels. Both stay 0 for audio tracks and
     * for tracks whose container reader does not surface them. */
    uint32_t width;
    uint32_t height;
    /* Appended: the codec configuration record carried by the
     * sample entry -- the avcC payload for an avc1 video track,
     * the esds payload for an mp4a audio track. extradata_size is
     * the record's true size in bytes (0 when the entry carries no
     * such box); the bytes are copied into extradata only when the
     * size fits RIN_MEDIA_DEMUX_MAX_EXTRADATA_BYTES, otherwise
     * extradata stays zeroed and the size alone is reported, so a
     * caller can see the requirement without a silent truncation. */
    uint32_t extradata_size;
    uint8_t extradata[RIN_MEDIA_DEMUX_MAX_EXTRADATA_BYTES];
    /* Appended: bits per sample for an audio track whose stream
     * parameters the container carries explicitly -- a FLAC
     * STREAMINFO, either bare (raw FLAC) or inside an MP4 fLaC
     * sample entry's dfLa box. 0 when the container reader does
     * not surface it; callers must treat 0 as "not reported",
     * never as a value to guess from. */
    uint32_t bits_per_sample;
} RinMediaDemuxTrackV1;

typedef struct RinMediaDemuxInfoV1 {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t container_id;
    uint32_t track_count;
    uint32_t time_scale;
    uint32_t reserved0;
    uint64_t duration_ticks;
    RinMediaDemuxTrackV1 tracks[RIN_MEDIA_DEMUX_MAX_TRACKS];
} RinMediaDemuxInfoV1;

/* A packet is a bounded view into the caller-owned source.  The demuxer never
 * allocates or owns packet bytes; byte_offset/byte_size must be resolved
 * against the same source span supplied to the indexing call. */
typedef struct RinMediaDemuxPacketV1 {
    uint64_t byte_offset;
    uint32_t byte_size;
    uint32_t track_id;
    uint64_t timestamp_ticks;
    uint32_t duration_ticks;
    uint32_t flags;
    /* Appended (slice 35; the packet table's struct_size covers
     * it, and the indexing calls require the full current table
     * size): the sample's composition offset, CTS - DTS, in the
     * track's timescale ticks.
     *
     * For MP4, timestamp_ticks is the DECODE time (DTS: the stts
     * cumulative, or the tfdt base plus trun durations in a
     * fragmented file) and this field is the stored offset —
     * ctts version 0 (unsigned) or version 1 (signed), or the
     * trun composition offset (version 0 unsigned, version 1
     * signed) — so CTS = timestamp_ticks +
     * composition_offset_ticks exactly, in the media timeline.
     * It is int64 because a version-0 offset is a full u32 and a
     * version-1 offset is a signed i32; neither is truncated.
     * Before slice 35 the MP4 reader folded the offset INTO
     * timestamp_ticks (it reported CTS and the DTS was
     * unrecoverable); packets from MP4 files without offsets —
     * and from every other container, which reports 0 here and
     * keeps its container timestamp in timestamp_ticks — are
     * unchanged. A ctts/trun whose composition time would be
     * negative or overflow the u64 timeline is malformed and
     * fails the index call, as before; ctts versions above 1 and
     * trun versions above 1 are likewise refused
     * (RIN_MEDIA_DEMUX_UNSUPPORTED), never guessed at.
     *
     * The media timeline is reported as stored: an edit list is
     * NOT applied to packet times. A reordered MP4 whose muxer
     * shifted presentation by the reorder deficit therefore has
     * its first CTS at the track's initial_offset_ticks (the
     * edit's media_time), and a caller that wants presentation
     * from zero subtracts that value — the same alignment
     * contract as AAC priming. */
    int64_t composition_offset_ticks;
} RinMediaDemuxPacketV1;

typedef struct RinMediaDemuxPacketTableV1 {
    uint32_t struct_size;
    uint32_t abi_version;
    uint32_t packet_count;
    uint32_t reserved0;
    RinMediaDemuxPacketV1 packets[RIN_MEDIA_DEMUX_MAX_PACKETS];
} RinMediaDemuxPacketTableV1;

/* A source owner supplies bytes for one bounded packet read.  It may return
 * fewer bytes than requested, but must return zero bytes only at end/error
 * and must never write beyond capacity.  The owner retains all source
 * authority; this callback receives only an opaque context and byte extent. */
typedef int (*RinMediaDemuxPacketReadV1)(
    void* context, uint64_t byte_offset, uint8_t* output, size_t capacity,
    size_t* bytes_read);

/* An optional cancellation owner returns zero to continue, one to cancel,
 * and any other non-zero value for an owner failure.  The demuxer never
 * retains this callback or its context. */
typedef int (*RinMediaDemuxPacketCancelledV1)(void* context);

/* Inspect bounded container metadata only.  Packet bytes, filesystem paths,
 * codec state, and backend-specific ownership are not part of this API. */
int rin_media_container_inspect(const uint8_t* data, size_t source_bytes,
                                RinMediaDemuxInfoV1* output,
                                size_t output_size);

/* Index bounded packet extents after a successful metadata inspect.  The
 * output is failure-atomic and ordered by source byte offset.  MP4 stbl
 * sample tables are indexed into grown storage bounded by
 * RIN_MEDIA_DEMUX_MAX_INDEXED_PACKETS per track (slice 25); a file whose
 * total exceeds this call's 256-entry table fails here — page it with
 * rin_media_container_index_packets_from() instead. EBML supports fixed, Xiph, and EBML-laced
 * SimpleBlock entries plus one bounded Block per Matroska BlockGroup;
 * ReferenceBlock marks BlockGroup packets as non-keyframes and a bounded
 * single-frame BlockDuration is exposed as packet duration.  Laced blocks
 * carrying a duration are rejected because the public table has no per-lace
 * duration field.  Fragmented MP4 (mvex in the moov) is indexed from
 * its fragments; because this table is bounded, a fragmented stream
 * with more packets than the table holds fails here — use
 * rin_media_container_index_packets_from() to page through it.
 * Legacy AVI uses its bounded idx1 entries and WAV uses
 * bounded data blocks.  FLAC exposes
 * bounded STREAMINFO metadata and CRC
 * checked frame extents; Ogg exposes bounded Opus/Vorbis identification
 * metadata, a single-page bounded Opus packet extent subset with C=0/1/2/3
 * frames (including bounded C=3 padding) of known 2.5--60 ms duration, and a
 * one-audio-packet-per-page Vorbis extent subset; ADTS exposes
 * bounded AAC frame metadata and extents.  Subframe decoding, filesystem
 * access, and backend ownership remain outside this public contract.  Code-2
 * Opus first-frame lengths use the RFC 6716 one/two-byte
 * form and each frame is bounded to 1275 bytes. */
int rin_media_container_index_packets(
    const uint8_t* data, size_t source_bytes,
    const RinMediaDemuxInfoV1* info, size_t info_size,
    RinMediaDemuxPacketTableV1* output, size_t output_size);

/* Windowed form of the packet index: fills the table with the
 * packets whose index in the full (byte-offset-ordered) packet
 * sequence starts at first_packet, and reports the total packet
 * count through total_packets (which may be NULL). Callers page
 * through a long stream by advancing first_packet by each window's
 * packet_count until it reaches the total.
 *
 * For fragmented MP4 (a moov carrying mvex; samples live in
 * moof/trun fragments) the walk is a true streaming walk with no
 * total packet limit: fragments are visited in file order, tfdt
 * bases and trun/tfhd/trex defaults are honoured, and a file
 * truncated mid-fragment — the crash case — indexes successfully
 * with exactly the complete fragments' packets (a partial trailing
 * fragment contributes nothing; the API has no separate truncation
 * flag, the packet stream simply ends). Structurally malformed
 * fragment headers fail the whole call with
 * RIN_MEDIA_DEMUX_UNSUPPORTED, as do the plain call's other
 * malformed inputs. On a fragmented file the plain
 * rin_media_container_index_packets() above keeps its contract: it
 * fails with RIN_MEDIA_DEMUX_UNSUPPORTED when the total exceeds
 * the table bound.
 *
 * For a non-fragmented MP4 (stbl sample tables) the walk is the
 * same kind of streaming walk since slice 25: the sample tables
 * are parsed into dynamically grown storage (bounded by
 * RIN_MEDIA_DEMUX_MAX_INDEXED_PACKETS per track and by the source
 * size), every sample is validated, and the window selects from
 * the full packet sequence — a regular MP4 of any practical
 * length pages completely. The plain call above keeps the shared
 * contract: a total above the table bound fails with
 * RIN_MEDIA_DEMUX_UNSUPPORTED.
 *
 * For every other container this runs the existing indexing and
 * slices the resulting table, so those containers keep their
 * current whole-file bound (a total above RIN_MEDIA_DEMUX_MAX_PACKETS
 * fails exactly as before); the window only ever pages within one
 * successfully indexed table there. */
int rin_media_container_index_packets_from(
    const uint8_t* data, size_t source_bytes,
    const RinMediaDemuxInfoV1* info, size_t info_size,
    uint32_t first_packet,
    RinMediaDemuxPacketTableV1* output, size_t output_size,
    uint32_t* total_packets);

/* Copy one indexed packet into a caller-owned buffer.  This is a memory
 * consumer only: it validates the extent against the same bounded source
 * span used for indexing and never opens paths, descriptors, or services.
 * Output and bytes_copied are failure-atomic. */
int rin_media_container_copy_packet(
    const uint8_t* data, size_t source_bytes,
    const RinMediaDemuxPacketV1* packet, size_t packet_size,
    uint8_t* output, size_t output_capacity, size_t* bytes_copied);

/* Read one indexed packet through a caller-owned source callback.  Reads are
 * capped at 64 KiB per callback and 1 MiB per packet.  The API never retains
 * the callback or context and never opens a path, descriptor, or service. */
int rin_media_container_read_packet(
    const RinMediaDemuxPacketV1* packet, size_t packet_size,
    RinMediaDemuxPacketReadV1 read_source, void* context,
    uint8_t* output, size_t output_capacity, size_t* bytes_read);

/* Cancellation-enabled form of the same public source adapter.  The
 * caller-owned cancellation callback is sampled before and after each source
 * read; cancellation and owner failure clear the whole packet output. */
int rin_media_container_read_packet_with_cancellation(
    const RinMediaDemuxPacketV1* packet, size_t packet_size,
    RinMediaDemuxPacketReadV1 read_source, void* context,
    RinMediaDemuxPacketCancelledV1 cancelled, void* cancellation_context,
    uint8_t* output, size_t output_capacity, size_t* bytes_read);

#ifdef __cplusplus
}
#endif

#endif /* RIN_MEDIA_DEMUX_H */
