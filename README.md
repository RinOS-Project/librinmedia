# RinMedia

RinMedia provides media-container parsing, audio/video decoding interfaces, and playback/session support for RinOS.

The public `AudioDecoderClient` and `MediaSessionClient` keep their local
service authority and descriptor ownership private, while their POSIX socket
waits use the public `RinRuntime::PollEventLoopBackend` userspace adapter.
They do not expose the private RinOS wait-set backend or kernel readiness
producer, and an unavailable media service is still reported as failure.

`AudioDecoderClient::openBytes()` supports a synchronous caller-owned byte
span without retaining its pointer: it rejects empty or over-1-GiB inputs,
copies the bytes in bounded 64-KiB writes to an unlinked `tmpfile`, duplicates
the original descriptor with close-on-exec set before copying and duplicates it
with close-on-exec for transfer, closes the temporary stream, and sends only
the duplicate through the existing authenticated `SCM_RIGHTS` OPEN path. It
rejects pointer-range overflow. Configured cancellation is sampled before the
snapshot and between writes.
The descriptor is consumed on every result. This provides a bounded source
snapshot for clients that already use `AudioDecoderClient`; it is not yet wired
to the public SDK `rin_media_open_v1()` kernel object route.

`AudioDecoderClient::openMediaRequestV1()` accepts a copied public
`RinMediaOpenV1` record for `RIN_MEDIA_TYPE_AUDIO`, validates its version,
reserved fields, MIME/source ranges, flags, and the shared 1 GiB source bound,
then passes only the source bytes through `openBytes()`. IMAGE and VIDEO are
rejected by this audio-only adapter. The current MDC1 OPEN protocol has no MIME
payload, so the MIME bytes are range-checked but not forwarded; this adapter
does not connect `rin_media_open_v1()` to a kernel `RinMediaObject`.

The public `RinMedia::AudioDecoder` descriptor path also bounds FFmpeg codec
extradata to 1 MiB before `AVCodecContext` admission and rejects malformed
stream time bases or saturated seek timestamps. AAC/Opus/Vorbis/FLAC decode
still uses the configured FFmpeg profile; this boundary does not grant a
caller filesystem, media-service, keyring, or hardware authority.

The authenticated `mediad` VIDEO owner retains the bounded AVI MJPEG/RAW path
and adds a custom-AVIO FFmpeg fallback for its configured AVI,
Matroska/WebM, MOV/MP4, and MPEG-TS demuxers. It admits the configured H.264,
HEVC, AV1, VP8, VP9, Theora, and MJPEG decoders with one codec thread and uses
`libswscale` to produce packed ARGB8888 frames. Source, stream, probe, index,
packet, extradata, dimensions, pixels, and frame bytes are bounded. Cancellation
is checked around FFmpeg input/decode stages but cannot interrupt a CPU codec
call in progress; broad format compatibility and product acceptance are not
claimed.

The same admission path rejects an invalid selected stream index or codec
sample-rate/channel shape before allocating and populating `AVCodecContext`.
The descriptor I/O adapter also rejects `AVSEEK_SIZE` and ordinary seek
positions beyond the 1 GiB public input limit before returning them to FFmpeg.

`rinmedia_pcm.h` also exposes an allocation-free public PCM packet decoder.
It converts bounded interleaved U8/S8/S16LE/S24LE/S32LE/F32LE packets into
caller-owned S16 samples, rejects partial frames and non-finite float values,
and clears the output on every failure. This packet helper is independent of
filesystem, service, device, and hardware ownership.

`rin_media_pcm_decode_packet_table_s16()` connects that decoder to a
caller-owned public WAV packet table. It validates the WAV audio track,
packet bounds/order/timestamps, per-packet frame duration, aggregate duration,
and bounded output capacity before appending each U8/S8/S16LE/S24LE/S32LE or
F32LE packet to one interleaved S16 span. The adapter remains independent of
filesystem, descriptor, media-service, and hardware ownership; ADPCM and
other non-PCM WAV codecs remain explicit unsupported boundaries.

The public PCM packet decoder is connected to the root common sanitizer target
(`python scripts/run_common_sanitizers.py --target rinmedia --smoke`), which
uses only caller-owned input/output and the public C implementation. This
coverage does not publish or exercise the private media-service or hardware
decoder backends.

The same public sanitizer target exercises `rinvideo.h` through caller-owned
pixel/audio buffers, including malformed AVI rejection, bounded RAW frame
decode, PCM audio chunk/time queries, playback state transitions, and
seek/update arithmetic. Its deterministic AVI seeds cover one-frame RAW video
alone and one-frame RAW video plus PCM audio; JPEG payloads, full codec
coverage, private service ownership, and device/hardware backends remain
outside this target.

The public demux packet table remains a caller-owned source view. When a
consumer needs owned packet bytes, `rin_media_container_copy_packet()` copies
one validated extent into a caller-owned buffer with a 1 MiB bound and a
failure-atomic output/size contract. It does not open paths or descriptors and
does not grant filesystem, File Portal, codec, or service authority.

The public demux inspect and packet-index entry points clear only the caller's
reported output span before validation. An undersized `output_size` therefore
cannot make a failure path write the full private structure past the caller's
buffer; valid full-size outputs remain failure-atomic.

`rin_media_container_read_packet()` provides the same contract for a caller's
opaque source callback. Each callback request is capped at 64 KiB, short reads
are retried, and callback failure, stall, or an oversized report clears the
packet output. After a successful short read it also clears the unreported
tail of that request, so a buggy source cannot leave bytes visible in a
caller-reused buffer. The callback is not retained and is not a filesystem or
caller-reused buffer. The cancellation-enabled form samples an optional
caller-owned cancellation callback before and after each source read and
clears the whole packet on cancellation or owner failure. The callback is not
retained and is not a filesystem or service owner.

The public `rvid_update()` playback clock saturates its millisecond counter at
`UINT32_MAX` and rejects empty or non-positive-fps metadata before computing a
target frame. The public seek and frame-advance paths use the same bounded
conversion, so malformed or extreme frame rates cannot turn a floating-point
infinity into an out-of-range integer or wrap the frame counter. This prevents
long-running pure playback state from wrapping backward; decoder, filesystem,
device, and hardware ownership remain outside the model.

`rvid_close()` clears the complete borrowed player context, including the AVI
metadata, callbacks, playback state, and frame-buffer pointer. A caller can
therefore reuse the context after close without stale media bytes or owner
state remaining visible.

The legacy public PCM time query saturates its time-to-sample conversion,
rejects audio chunk-size and sample-count overflow, and reads 16-bit PCM as
little-endian bytes instead of relying on caller-buffer alignment. Its output
remains caller-owned and the query does not acquire filesystem, device, or
codec authority; malformed or unavailable AVI audio chunks remain errors
instead of being reported as end-of-file.

After valid PCM metadata admission, `rvid_get_audio_for_time()` clears the
caller-provided frame span before scanning AVI chunks. A malformed or missing
chunk therefore cannot leave stale PCM visible on failure; successful reads
publish only the reported frame count and leave the remainder zeroed.

`rvid_update()` also saturates its `int` decode-count result at `INT32_MAX`
instead of narrowing large `uint32_t` frame deltas before subtraction.

The public legacy WAV duration query saturates at `UINT32_MAX` and validates
its metadata before calculating duration. `rwav_read_s16()` rejects a sample
request that cannot be represented by its `int` return value before touching
the caller's output.

The allocation-free container capability probe uses subtraction-based
`size_t` bounds for ISO-BMFF extended-size headers, so a caller-provided size
near the platform maximum cannot wrap the probe's header check. It still only
recognizes the bounded envelope and does not grant packet, filesystem, or
codec authority.

## Public API contract

| Requirement | Contract |
| --- | --- |
| Purpose | RinMedia provides media-container parsing, audio/video decoding interfaces, and playback/session support for RinOS. |
| Supported API | C headers include `rinavi.h`, `rinwav.h`, `rinvideo.h`, `rinmedia_demux.h`, `rinmedia_pcm.h`, and `rinmedia_flac.h`; C++ media interfaces include the audio decoder and backend-independent media framework headers, whose `MediaContainer::Flac`/`Ogg`/`Adts` values match the C container ABI. The modern pipeline accepts authenticated File Portal descriptors and bounded packets; the demux contract provides failure-atomic MP4/WebM/Matroska/AVI/WAV/FLAC/Ogg/ADTS track metadata inspection plus a fixed packet extent index without exposing packet or filesystem ownership. MP4 sample tables, standard MP4 metadata containers including edit lists, EBML SimpleBlock entries with fixed, Xiph, or EBML lacing, one bounded Matroska `Block` per `BlockGroup` with `ReferenceBlock` keyframe semantics and single-frame `BlockDuration` duration, AVI `idx1` entries, bounded PCM/IMA-ADPCM WAV data blocks, CRC-checked FLAC frame extents, CRC-checked Ogg Opus/Vorbis identification headers, a single-page bounded Opus packet extent subset with C=0/1/2/3 frames of known 2.5--60 ms duration (C=2/C=3 VBR lengths and C=3 padding use the RFC 6716 one/two-byte form), and a one-audio-packet-per-page Vorbis packet extent subset are supported. `rinmedia_pcm.h` converts bounded interleaved PCM packets to caller-owned S16 samples; `rinmedia_flac.h` additionally decodes one bounded FLAC frame into caller-owned interleaved signed samples, covering constant, verbatim, fixed, and LPC subframes, Rice residuals, channel decorrelation, header/frame CRCs, and failure-atomic output. Malformed lacing, any `BlockDuration`-bearing laced Block including an explicit zero duration, malformed RIFF/index/Ogg page ranges or checksums, malformed C=3 padding/lengths, other unsupported Opus TOCs, page-spanning or multi-audio-packet Vorbis pages, partial WAV blocks (rejected by `rwav_open()` before a context is published), malformed extensible subtype GUIDs, malformed FLAC metadata/frames, unsupported Ogg codecs, AAC payload decode, and backend publication remain explicit failure boundaries. Legacy AVI/WAV functions expose container and decode operations. |
| Unsupported API | The legacy AVI/WAV APIs are not general media compatibility promises. Supported codecs and containers depend on the documented implementation and linked FFmpeg/build profile. This library does not grant access to arbitrary paths or descriptors. |
| ownership | Legacy parser contexts borrow their source bytes. `RinMedia::AudioDecoder::openDescriptor` takes ownership of its File Portal descriptor; packet/frame buffers and callbacks otherwise follow the declared caller-owned lifetime. Close or destroy objects through their owning API. |
| thread-safety | Decoder, playback, and session instances hold mutable state and must not be used concurrently unless a declaration explicitly says otherwise. Synchronize shared callbacks, descriptors, and output buffers. |
| limits | Container inspection and packet indexing are capped at 4 MiB, 32 tracks, and 256 packet extents per call (MP4 — fragmented or stbl — may be paged past the total with `rin_media_container_index_packets_from`, the stbl indexer bounded by RIN_MEDIA_DEMUX_MAX_INDEXED_PACKETS samples per track since slice 25); ISO-BMFF/EBML nesting and all variable-length fields are bounded by the caller-owned input. Individual packet extents, `rin_media_container_copy_packet()` output, and decoded FLAC frames are capped at 1 MiB; FLAC blocks are capped at 65,536 samples and 8 channels. AVI parsing is capped at 16 streams. The public PCM packet decoder caps input at 1 MiB, frames at 65,536, sample rate at 384 kHz, and channels at 32. The shared framework caps packets at 1 MiB, tracks at 32, and channels at 32; audio output rate is capped at 384 kHz and channels at 32. Other bounds depend on the selected backend and build. |
| errors | Legacy APIs return status constants such as OK, data error, unsupported, and end-of-file. C++ methods return booleans or frame counts and expose last-error/cancellation state where declared. Callers must check results and stop use after failure. |
| ABI stability | C headers provide source-level C interfaces with packed structures; C++ classes follow compiler and standard-library ABI. No general cross-version binary ABI promise is published. |
| security | Treat media as untrusted. Use authenticated File Portal descriptors for the modern pipeline, enforce service authorization at the boundary, bound decode output, and do not pass arbitrary paths or shared-memory names as authority. |
| build | The C++ session/service layer is built through the owning RinOS media targets and their configured FFmpeg dependencies. The allocation-free C surface (container inspect, PCM, FLAC, AAC inspect, capabilities, H.264 encode, H.264 decode, AAC encode, MP4 mux) also builds standalone with the top-level `CMakeLists.txt` (`cmake -S . -B build && cmake --build build`), producing the `rinmedia` static library with no dependency beyond libc/libm. |
| test | The standalone C build runs its checks with CTest (`ctest --test-dir build`). The C++ layer is validated through the media, audio, and session targets in the consuming RinOS build. |

`rinmedia_aac.h` provides a public, allocation-free MPEG-4 AudioSpecificConfig
inspect for AAC owners. It accepts at most 32 bytes, resolves the bounded
sampling-frequency and channel-configuration fields, and reports SBR/PS
extension metadata, including bounded LC sync extensions, without decoding
payloads or taking filesystem/service ownership. Conflicting or malformed
extension metadata is rejected failure-atomically. Invalid, truncated,
oversized, or unsupported configuration input is rejected failure-atomically.

`rinmedia_flac.h` provides an allocation-free single-frame decoder. The
caller supplies a bounded `int64_t` scratch arena and an `int32_t` interleaved
output span; the decoder verifies the frame header and frame CRC, supports
constant/verbatim/fixed/LPC subframes with Rice residuals and stereo channel
decorrelation (including arithmetic right-shift semantics for negative odd
side samples), checks every fixed/LPC prediction, decorrelation, and wasted-bit
intermediate for signed `int64_t` overflow, and clears the output before
publishing any failure. Frames, scratch, and output remain caller-owned.

`rin_media_flac_decode_packet_table()` connects that decoder to the public
`rinmedia_demux` packet-table contract. It consumes a caller-owned,
CRC-indexed FLAC extent table, checks packet bounds, track identity, packet
duration, and aggregate output limits, then appends each decoded frame to one
caller-owned interleaved output span. The operation is failure-atomic and
does not open paths, descriptors, services, or codec backends; it is a
bounded indexed-track helper rather than a private playback owner.

The common public `rinmedia` sanitizer corpus includes a deterministic
one-frame constant FLAC stream, so metadata inspection, packet indexing, and
the successful constant-subframe decode path are exercised without a service,
filesystem, or hardware owner.

The packet-table FLAC helper accepts at most the public 256 packet extents and
publishes at most `RIN_MEDIA_FLAC_MAX_OUTPUT_SAMPLES` interleaved samples.
Each extent and decoded frame remains bounded by the limits above, and a
duration mismatch or output shortage clears the complete destination before
returning failure.

Slice 15 (2026-12-07) put this decoder under real-encoder test for the
first time and surfaced the stream parameters its callers need. The
demux track record now carries `bits_per_sample` (appended after the
extradata span) and reports sample rate, channel count and bits per
sample for FLAC tracks from both sources that carry them: the
STREAMINFO of a raw FLAC stream, and the `dfLa` box of an MP4 `fLaC`
sample entry. The two paths share one STREAMINFO parser (block-size
range, sample rate up to 384 kHz, 1-8 channels, 4-32 bits per sample);
in an MP4 the STREAMINFO is authoritative, the sample entry's own
channel/sample-size/rate fields are cross-checked whenever non-zero,
and a missing, duplicated, truncated or disagreeing `dfLa` fails the
entry -- and with it the inspection -- with a typed error rather than
a guess. Testing against FFmpeg-produced streams found and fixed
three real decoder/demux bugs: the LPC subframe reader took the
coefficients before the shift (the format order is precision, shift,
coefficients), the wasted-bits count missed the unary terminator bit
(so the common wasted=1 case desynchronised the frame), the
side/right channel assignment credited its extra coded bit to the
wrong channel, and the raw-FLAC frame indexer rejected the mid/side
channel assignments outright. A new self-contained suite
(`test_flac_decode`, 2938 checks, ASan/UBSan clean) writes frames
bit-by-bit with an independent writer -- constant/verbatim/fixed
orders 0-4/LPC orders 1-32, both Rice parameter forms and escape
partitions, wasted bits, 8-32 bits per sample, all channel
assignments -- and a corrupt-input suite (every prefix truncation
and single-byte flip of a small frame must fail, plus 2000 random
multi-byte mutations). Against FFmpeg 8.1.2 the decoder is bit-exact
on the full reference matrix: 7 harness signals x mono/stereo x
compression levels 0/5/8/12 x raw and MP4 containers at 16 and 24
bits per sample, 224 of 224 streams sample-for-sample equal to the
source PCM. FFmpeg's own encoder emits only 16- and 24-bit FLAC, so
the 8/12/20/32-bit paths are covered by the bit-level writer suite
instead.

`rinmedia_h264_encode.h` provides an original, allocation-free H.264
encoder for the subset RinOS needs where the configured FFmpeg profile
cannot provide one for license reasons. It emits Baseline-profile
(level 3.0) Annex B access units — SPS, PPS, and one IDR slice per
picture — for 8-bit 4:2:0 frames whose dimensions are multiples of 16,
up to 1920x1088, at a fixed QP. Every picture is an IDR I picture;
each macroblock is coded Intra_16x16 or Intra_4x4 (all nine 4x4
directional modes, chosen per block by SATD plus mode-signalling
cost, and per macroblock between the two shapes by SSE + lambda *
bits; `intra_mode` can also force either shape, and forcing
Intra_16x16 reproduces the original bitstream exactly). With
`idr_interval >= 2` the encoder also codes P pictures between IDRs:
one reference (the previous reconstructed picture), P_L0_16x16 and
P_Skip macroblocks, a three-step integer/half/quarter-pel motion
search over +/-16 pixels, median motion vector prediction, and a
scene-cut rule (mean absolute luma difference against the
reference above 32) that forces an IDR; intra macroblocks remain
available inside P pictures and win the same rate-distortion
comparison when inter prediction is poor. Slice 34 (below) adds
two opt-in extensions, both off by default and bit-identical when
off: sub-16x16 partitions (P_L0_16x8, P_L0_8x16, and P_8x8 with
8x8/8x4/4x8/4x4 sub-partitions, chosen by exact-entropy RD among
partition sizes) and up to four reference frames (most-recent-first
default list, sliding-window marking, per-partition ref_idx).
Interlaced content remains outside this subset and is not
approximated. Entropy coding is
CAVLC by default; slice 31 (below) adds an optional CABAC mode. Measured at QP 28 on
a 128x96 smooth fractional-pan sequence: a 6-picture GOP totals
2876 bytes against 10869 bytes all-IDR (26%) at 42.2 dB luma PSNR
(all-IDR: 41.7 dB), a 30-picture GOP shows no drift (first P
picture 42.3 dB, last 42.1 dB; the encoder reconstruction is
bit-identical to the reference decoder's output), and a static
sequence collapses to 9-byte all-skip P pictures.
`rin_media_h264_encode_request_keyframe()` asks for the next
picture to be an IDR regardless of the interval and scene-cut
rules (e.g. a muxer aligning a fragment boundary): the request
is a flag consumed by the next SUCCESSFUL encode, so a failed
encode (output too small) leaves it pending for the retry, and
output is bit-identical when the request is never made.
State lives in caller-owned scratch sized by
`rin_media_h264_encode_scratch_size()`, output spans are
failure-atomic, and the encoder takes no filesystem, descriptor,
service, or hardware ownership. Conformance of the emitted streams
was validated against a reference H.264 decoder on this host
(2026-12-06): flat, gradient, checkerboard, textured, text-like,
diagonal and mixed frames at QP 0–51 decode without error
concealment, in all three intra policies. Measured at QP 28 on a
128x96 text-like frame, the automatic policy reaches 41.8 dB luma
PSNR at 1202 bytes/frame, against 41.9 dB at 1674 bytes for forced
Intra_16x16 and 41.6 dB at 1209 bytes for forced Intra_4x4; on a
diagonal-ramp frame Intra_16x16 still wins (plane prediction fits
ramps), which the automatic policy reflects (43.5 dB, between the
two forced results).

Three encoder conformance deviations diagnosed during the
decoder's slice-11 verification were fixed on 2026-12-07, one
commit each: (1) the Intra_4x4 most-probable-mode derivation
forced DC outright when a cross-macroblock neighbour was
inter-coded; the standard (8.3.1.1, with this encoder's
constrained_intra_pred_flag = 0) has a non-Intra_4x4 neighbour
contribute DC (2) to the minimum instead, and the derivation now
matches the decoder's. On a constructed P picture with 66 blocks
in the diverging configuration the decoded picture previously
differed from the encoder's reconstruction on 7412 luma samples
(15.2 dB against the source); it is now bit-identical (36.1 dB).
(2) The 8x8 chroma plane mode used the 16x16 luma plane slope
(5*H + 32) >> 6; the chroma process (8.3.4.4) uses
(34*H + 32) >> 6, which the encoder now matches -- on a smooth
chroma-ramp picture the decoded chroma previously differed from
the reconstruction on 8510 samples (15.8 dB U against the
source); it is now bit-identical (47.4 dB U). (3) The inverse
4x4 transform ran columns-first; the standard (8.5.12) is
rows-first, and the encoder's reconstruction now mirrors the
decoder's transform exactly. The orders diverge only where
dequantised coefficients are odd -- routinely the case for
QP <= 5, whose dequant scale carries no factor of 2 -- where the
reconstruction previously differed from both standard decoders
by one on hundreds of samples per picture at QP 0 (decoded
63.6 dB, now 66.7 dB against the source). After the three fixes,
a 26-case matrix (the slice-11 stream classes plus one
constructed corner per deviation) shows the encoder
reconstruction, this decoder, and the FFmpeg 8.1.2 reference
decoder in bit-for-bit agreement on every frame; the shipped
QP 28 forced-Intra_16x16 golden hashes are unchanged, as expected
at a QP whose dequantised values are all even.

`rinmedia_h264_decode.h` provides an original, allocation-free H.264
decoder for the same subset the encoder emits, widened to the
Baseline-family streams other encoders produce inside that subset:
CAVLC and (since slice 31) CABAC entropy coding, 8-bit 4:2:0,
frame pictures, one slice per
picture, macroblocks I_16x16, I_4x4, the full P_L0 partition tree
(16x16, 16x8, 8x16, and 8x8 with 8x8/8x4/4x8/4x4 sub-partitions)
and P_Skip with up to sixteen active L0 references (the DPB
capacity), and the standard's in-loop deblocking
filter (streams that disable it, as the encoder emits, skip
filtering; any other stream is filtered). SPS/PPS arrive in-band in
Annex B access units or ahead of time from an avcC record via
`rin_media_h264_decode_configure_avcc()`. Output is the visible
(cropped) picture as packed I420 in a caller-owned span; all state
lives in caller-owned scratch. B/SP/SI slices, I_PCM,
reference
reordering, weighted prediction, 8x8 transform, scaling matrices,
FMO, redundant pictures, interlaced/field/MBAFF content, non-4:2:0
chroma and non-8-bit depths are rejected with a typed UNSUPPORTED
status rather than approximated. Correctness is the goal;
throughput is not optimised. Conformance was validated on this host
(2026-12-07) against the FFmpeg 8.1.2 reference decoder: every
stream class the encoder test matrix produces (all-IDR at QP
0/12/28/40/51 across five sizes, forced Intra_16x16 and Intra_4x4,
mixed RD, GOP streams including GOP 30, static/skip and scene-cut)
decodes byte-identically, frame by frame, as do two externally
produced libx264 Baseline/CAVLC streams with deblocking enabled
(one near-static, one high-motion);
libx264 streams using sub-16x16 inter partitions stop at the
documented UNSUPPORTED boundary. A fuzz-lite sweep (every prefix
truncation of a reference stream, 600 single-bit flips, garbage
buffers) under ASan/UBSan returns typed errors only. The same
release extends `rinmedia_demux.h` MP4 track info with the visual
sample entry's width/height and a bounded copy of the codec
configuration record (avcC for avc1, esds for mp4a; larger records
are reported by size only).

`rinmedia_aac_encode.h` provides an original, allocation-free
AAC-LC encoder, written from the ISO/IEC 14496-3 structure for the
same license-driven reason as the H.264 encoder (the configured
FFmpeg profile carries no AAC encoder). It takes interleaved S16
PCM, 1024 sample frames per channel per call, at the MPEG-4 sample
rates with mono or stereo, and emits raw AAC frames
(`raw_data_block`) or ADTS-framed output, plus the
AudioSpecificConfig (which `rinmedia_aac.h`'s inspect parses back).
The documented subset is deliberately constrained: no
PNS/pulse/gain control, no mid/side or intensity stereo (the
pair is coded as a common-window CPE with independent channels),
and no full psychoacoustic model (a deterministic band-energy
masking model steers the scalefactors; see below). Window switching is implemented
(added 2026-12-06): the full window-sequence machinery with
128-line short windows grouped in pairs, driven by an energy-surge
transient detector with a decay condition (documented in the
header), plus config flags to force long-only or short-cycling
behaviour for tests. Measured the same day with the same method:
the click train improves to 12.2 dB SNR (was 9.2 dB) with the
pre-click error energy roughly halved, while every steady tonal
signal encodes bit-identically to the long-only revision (the
detector never fires on steady content); forced-short frames
decode with zero errors (click train 17.9 dB, sine 42.9 dB).
Spectral data uses all eleven spectral
Huffman codebooks (whose tables are the standard's normative
constants, like the other tables in `rinmedia_aac_tables.h`):
each scalefactor band picks the legal book with the lowest actual
bit cost for its quantized values. Decoded output lags the input by one frame
(1024 samples), the usual MDCT framing delay; the header states
the flush rule for non-multiple-of-1024 streams. Validated on this
host (2026-12-06) against the FFmpeg 8.1.2 reference decoder: nine
deterministic signals (silence, sines at several rates/levels,
stereo pair, sweep, click train, full-scale, -60 dBFS, a
non-multiple-of-1024 stream) all decode with zero errors and exact
frame counts; per-channel SNR is 51.7 dB (1 kHz sine, 48 kHz
stereo, 128 kbit/s per channel), 53.2 dB (stereo sine pair),
44.8 dB (log sweep), 54.3 dB (full-scale), 33.6 dB (-60 dBFS
sine, relative). Dense spectra improved substantially when the
small-value codebooks landed (measured 2026-12-06, same method):
the -30 dBFS 23 Hz sawtooth pattern measures 10.6 dB SNR at
128 kbit/s per channel (was about 0 dB with book 11 only;
24.9 dB at the 288 kbit/s maximum; at 64 kbit/s per channel the
frame budget still starves it to about 0 dB), white noise
10.3 dB at 128 kbit/s (was 1.2 dB), and the click
train 9.2 dB (was -0.4 dB with book 11 only). The tonal signals
above decode bit-identically to the book-11-only revision.
A bit reservoir and masking-threshold allocation landed later
the same day (2026-12-06, same measurement method). The
reservoir banks the per-frame average minus the actual frame
size (capacity: the 6144 bits-per-channel hard maximum minus
the average; a frame never exceeds the hard maximum and the
cumulative spend never exceeds frames * average), and the
allocation raises each band's scalefactor by its discounted,
share-weighted energy-to-mask ratio (spreading decay 0.30 per
band, 2% self-masking, absolute floor; the mask never drops a
band -- tonal MDCT leakage sits below the masking curve yet
carries real signal). Measured results: the sawtooth pattern
improves to 18.6 dB at 128 kbit/s per channel and 9.3 dB at
64 kbit/s (from 10.6 dB and about 0 dB), white noise to 10.4 dB
and 1.0 dB (from 10.3 / 0.7 dB -- the reservoir alone measures
slightly higher on stationary noise, 10.7 dB; the masking
discount trades a little stationary-noise performance for the
transient gains), the click train to 17.2 dB with pre-click
error energy down about 80% from the long-only revision, the
log sweep to 55.3 dB, and every steady tonal signal is
unchanged (51.1 dB sine, 54.2 dB full-scale, 31.3 dB at
-60 dBFS). Saturating content tracks the target bitrate
closely (white noise averages 99.9% of target at 128 kbit/s
per channel, 99.7% at 64 kbit/s); cheap content underspends by
design, since the bitrate is a ceiling, not a quota. A loud
burst after 32 silence frames spends 1467 bytes on its first
frame against 654 for the same content from a fresh encoder,
inside the 1536-byte hard cap. One limit of that revision: a
hard mid-signal truncation smears over the final frame before
the cut. ASan/UBSan runs of the standalone
test suite are clean.
Temporal noise shaping landed later the same day (2026-12-06,
same measurement method). One filter per window spans the
scalefactor bands from 2 kHz up to the standard's per-rate TNS
band limit; it is derived by Levinson-Durbin analysis of the
MDCT spectrum, quantized with the standard's 4-bit reflection
coefficient table (every table entry satisfies |k| < 1, so
transmitted filters are stable by construction), and applied
to the spectrum before allocation, with its bits charged to
the frame budget and reservoir like any other bits. Two
measurement-derived gates keep it off content it hurts: a
frame-level gate considers shaping only for bit-constrained
frames (whose unshaped allocation cannot reach the nominal
quality target within budget), and a per-window gate rejects
filters whose realized prediction gain is too small to pay
for their bits or that amount to a lone resonator. Measured:
the sawtooth pattern improves to 22.3 dB at 128 kbit/s per
channel (from 18.6 dB) and 17.3 dB at 64 kbit/s (from 9.3 dB),
the mixed stream to 45.2 dB and 43.6 dB (from 44.6 / 38.3 dB),
and a 1 kHz sine at starved bitrates to 39.7 dB at 32 kbit/s
per channel (from 22.1 dB) and 29.7 dB at 24 kbit/s (from
16.5 dB). Every steady tonal signal, the sweep, the noise
signals, the transient test, and the pattern at 288 kbit/s
per channel (26.6 dB, where shaping measures worse and the
frame gate correctly stays off) are unchanged. The click
train is also unchanged (17.2 dB): an impulse's MDCT spectrum
is a single cosine ripple, which LPC fits with an order 1-2
resonator at very high gain, and forcing those filters on
measures 2.7 dB -- the decoder's inverse filter rings across
the frame -- so the gate rejects them by construction; short
windows remain the click train's tool. Forced-off output is
bit-identical to the pre-TNS encoder (golden hashes in the
test suite), forced-on streams for long and short windows
decode with zero errors, and the reservoir invariants were
re-verified under TNS in both auto and force-on modes.
Mid/side stereo landed later the same day (2026-12-06, same
measurement method). The channel pair always shares one
window sequence (the common window), so M/S is structurally
legal on every band of every stereo frame; the automatic
decision compares, per band, the actual L/R spectral cost at
the working allocation against the cost of analysing the M
and S spectra with the same allocation, and takes M/S only
when strictly cheaper (plus the mask bit). The decision runs
on the TNS-shaped spectra -- the decoder reconstructs L/R
from M/S before its TNS synthesis filtering -- and the final
allocation runs on the hybrid spectra with both channels
gated against the pair's shared spectral peak, so a
near-silent side channel's leakage floor is not coded as if
it were content (without that gate the hybrid frames
measured *larger* than L/R on dual-mono content). Measured:
a dual-mono tonal mix improves from 46.6 dB to 52.4 dB SNR
at 128 kbit/s per channel while its average raw frame shrinks
from 257 to 145 bytes, an anti-phase mix from 43.5 dB to
51.1 dB (306 to 170 bytes per frame), and the anti-phase
sawtooth pattern from 22.3 dB to 24.9 dB at 128 kbit/s per
channel and from 26.6 dB to 43.8 dB at 288 kbit/s. The
dual-mono click train improves from 17.2 dB to 28.0 dB and
the mixed stream from 45.2/45.0 dB to 48.2/48.2 dB.
Uncorrelated stereo is unchanged (10.3/10.4 dB before and
after at 128 kbit/s per channel, frame size within 0.1%),
because its M/S costs match its L/R costs and the decision
stays off; forcing M/S on everything measures worse than
the automatic decision on the independent stereo pair
(49.1/46.8 dB against 52.6/51.1 dB), which is the cost
comparison doing its job. Forced-off output is bit-identical
to the pre-MS encoder (the TNS golden hashes, now taken with
M/S held off, are unchanged), forced-short frames with M/S
in auto and force modes decode with zero errors, and the
reservoir invariants were re-verified under M/S in both
modes. One implementation note: landing the M/S mask in the
bit accounting exposed that the offset bisection's
monotonicity assumption is only empirical around discrete
bit costs (section runs, the mask form, byte alignment), so
the search now verifies its chosen offset against the exact
byte-rounded frame size and steps up until the frame truly
fits its budget; the reservoir invariant is guaranteed, not
empirical.
Perceptual noise substitution landed later the same day
(2026-12-06, same measurement method). A scalefactor band
whose MDCT lines measure noise-like (spectral flatness at
least 0.5; energy-bearing tonal bands measure at most about
0.35, white-noise bands about 0.70) may be transmitted as
NOISE_HCB with a noise value in place of spectral data; the
decoder synthesises the band at exactly the transmitted
energy (verified against the reference decoder: with PNS
forced, white noise's per-octave band energies land within
0.05 dB of the source at both 128 and 64 kbit/s per
channel, against +3 dB hot per band for the spectral coding
at 64 kbit/s). The automatic decision is two measured zones
on the band's coded form at the working allocation: the
waveform already worse than the substitution itself (band
SNR below the -3.01 dB break-even of a substituted band's
exact 2E sample error), or a poor waveform (SNR at most
+1 dB) whose energy is also wrong by more than 2 dB; the
substitution must additionally free more spectral bits
than its noise chain costs, a dropped band is substituted
only out of unspent frame headroom, and a short-window
stationarity guard keeps clicks (flat-spectred but
concentrated in one window of a group) from being smeared
across the group by its shared noise value. Measured: at
64 kbit/s per channel, white noise's mean per-octave band
energy deviation improves from 3.1 dB to 0.9 dB (uncorre-
lated stereo noise from 3.0 dB to 0.5 dB) while its sample
SNR moves from 1.1 dB to -0.5 dB -- for noise the waveform
is random either way, so the energy accuracy is the honest
metric and the sample-SNR cost is stated, not hidden. At
128 kbit/s per channel the spectral coding's band energies
are already accurate (0.3 dB) and the automatic decision
does not engage; no tonal, transient, or joint-stereo
signal changes at either rate (the click train stays
28.0 dB, the transient test 50.8 dB). Three interactions
are worth recording. PNS is decided before M/S and the two
are mutually exclusive per band. Flatness-eligible bands
are excluded from the TNS analysis fit only while they
carry at most half the region's energy: beyond that the
fit, steered by the remaining sliver, measured as TNS
silently switching itself off on the pattern's onset
frame. And because a substituted band's cost is offset-
independent, PNS can push the offset search over an
allocation cliff it would otherwise land inside (the
pattern's first frame at 64 kbit/s collapsed from 331 to
92 bytes in an early version); an automatic-mode fallback
now compares the PNS path's measured distortion against a
no-PNS re-run whenever the PNS frame both underspends its
budget badly and spends less than the pre-PNS frame, and
keeps the better one, while a starved-budget repair
un-substitutes bands from the top until the frame fits
its budget exactly. Forced-off output is bit-identical to
the pre-PNS encoder, forced-short frames with PNS in auto
and force modes decode with zero errors, and the reservoir
invariants were re-verified under PNS in auto and force
modes and with M/S and PNS both automatic.
Remaining known limits: no intensity stereo and only the
simple masking model above, so the pattern still sits
below a full encoder's 41.2 dB; the remaining gap is the
allocation model (a per-band peak rule with a single global
offset search), not bit starvation.

Slice 15 (2026-12-07) added a local-descent refinement after
the offset search: on the final allocation it repeatedly
applies the single-band scalefactor step (one step finer)
with the best measured spectral-distortion gain per added
bit until the frame budget is spent (phase A), then pairs
the best refinement with the cheapest coarsening step and
keeps the swap only when the pair's measured distortion
improves (phase B). Moves never add or drop a band, the
scalefactor chain is revalidated with the writer's own walk
after every step, and the byte-rounded frame total is
rechecked against the frame budget, so the reservoir
invariant is preserved exactly. The descent is skipped on
TNS-shaped frames: its distortion is measured in the
transmitted (shaped) domain, but the decoder's inverse TNS
filter re-weights each band's error by its own synthesis
gain, and refining the shaped pattern allocation measurably
cost output SNR (below). Delay-compensated SNR against the
reference decoder (this host, 48 kHz stereo, frames 2+ of 32;
the same harness before and after):

  signal        64k/ch before -> after    128k/ch before -> after
  sine 1k       51.73 -> 53.77            51.73 -> 53.77
  tone pair     53.04 -> 54.21            53.04 -> 54.21
  full-scale    54.27 -> 55.98            54.27 -> 55.98
  dual mono     52.61 -> 54.15            52.61 -> 54.15
  centre image  52.04 -> 53.93            52.04 -> 53.93
  sweep         55.97 -> 57.56            55.97 -> 57.56
  clicks        28.87 -> 29.32            51.06 -> 52.62
  noise         -0.58 -> -0.59            10.19 -> 11.06
  pattern       22.35 -> 22.34            25.23 -> 25.24
  pattern at 288k/ch: 43.82 -> 44.82; sine at 32k/ch: 51.73 -> 53.77

Encode time on a 1200-frame mixed corpus at equal (-O0)
flags: 38.3 s -> 40.4 s (about 1.05x). The TNS-off golden
hashes in the encoder suite changed for every non-silent
signal (the refinement's legitimate footprint; silence has
no coded bands and is unchanged), and RinStudio's AAC
import round-trip SNR moved 25.21 -> 25.22 dB.

The pattern result needs an honest reading: in automatic
mode the refinement does not move it, because the pattern's
bit-constrained frames are TNS-shaped and therefore gated
out -- and the measurements say the gate is right. With TNS
forced off, the pre-refinement encoder scores 40.76 dB on
the pattern at 128k/ch and the refined one 42.69 dB (at
64k/ch: 20.32 -> 25.31 dB): the search itself closes the
gap to the reference encoder's 41.2 dB when it is allowed
to run. The binding constraint in automatic mode is thus
the TNS engagement on this signal -- worth about -15 dB at
128k/ch against its own unshaped allocation -- not the
allocation search. Revisiting the TNS gate (or weighting
the descent's distortion by the inverse-filter band gains
so it can run on shaped frames) is the identified next
step for the pattern; the search half of the problem is
done.

Slice 16 (2026-12-07) revisited the gate, and the diagnosis
corrected the slice-15 reading. Per-frame instrumentation
on the pattern (48 kHz stereo, 128k/ch, steady frames): the
gate engages with a genuine prediction gain of 18.07 dB
(order 5, region lines 88-672), and at the decision point
the shaped and unshaped candidates' spectral SNRs are
nearly tied (21.39 vs 20.57). The damage is downstream and
allocation-side, not shaping-side: whitening lowers the
TNS region's band peaks by roughly the prediction gain,
while the allocation's audibility gate stays anchored to
the frame peak in the unshaped low bands -- so in the
shaped allocation bands 17-39 (most of the region) are all
dropped, and a dropped band costs its full original energy
after the decoder's synthesis filter (a zero residual
synthesises to zero), about 95% of the shaped path's
decoded error. The shaped-domain error understates the
decoded error by about 22 dB on these frames, which is
also why the slice-15 descent stays skipped on shaped
frames. Meanwhile the unshaped path's dominant error sits
in coded low bands, which the M/S stage and the descent do
repair (the pattern's headline win is in fact M/S: the
signal is anti-phase stereo, and TNS-off with M/S off
scores only 24.96 dB where TNS-off with M/S auto scores
43.37). No decision-point statistic separates the cases --
at 64k/ch stereo the shaped path's decision-point margin
is +9.8 dB yet it loses end to end -- so in automatic mode
the gate is now only an admission test for long frames:
both candidates run the full allocation pipeline and the
frame keeps the one with the lower decoded-domain error,
measured by dequantising, undoing the M/S rotation and
running the decoder's own all-pole inverse TNS. Each
candidate is byte-identical to what the encoder emits on
that path alone; short frames, TNS off and force-on are
untouched (off-mode golden hashes unchanged). One
consequence surfaced by the new path: the descent's
incremental bit accounting does not track section-bit
changes when a scalefactor step changes a band's codebook,
so a refined candidate can measure a few tens of bits over
its frame budget in exact accounting (tracked 5392 vs true
5437 on a 5396 budget; drift within about 190 bits either
way across the diagnosis corpus). The unshaped candidate
therefore re-runs at a budget reduced by the overflow plus
slack when it measures over, with the shaped candidate --
whose stages account exactly -- as the fallback, keeping
the reservoir invariant exact. Delay-compensated SNR
against the reference decoder (48 kHz, frames 2+ of 32;
automatic mode, slice 15 -> slice 16):

  pattern stereo  32k: 18.48 -> 18.48    48k: 21.85 -> 21.85
                  64k: 22.34 -> 24.93   96k: 22.35 -> 37.94
                 128k: 25.24 -> 43.37  192k: 44.82 -> 44.82
                 288k: 44.82 -> 44.82
  pattern mono    32k: 14.51 -> 14.51    48k: 13.29 -> 15.62
                  64k: 17.94 -> 17.87    96k: 21.76 -> 21.85
                 128k: 22.38 -> 24.94 (TNS-off score at
                  every stereo rate: 16.24 / 17.83 / 25.31 /
                  38.27 / 43.37)

The rest of the standard table is unchanged (sine 53.77,
tone pair 54.21, full-scale 55.98, dual mono 54.15, centre
53.93, sweep 57.56, clicks 29.32 / 52.62, noise -0.59 /
11.06), the starved-sine configurations adopted from the
slice-8 harness are bit-identical in automatic mode, and
the new outputs decode identically through the reference
decoder and this library's own decoder. Encode time on the
same 1200-frame mixed corpus at -O0 is unchanged within
measurement noise (about 1.0-1.05x the slice-15 encoder;
the choice path runs only on gate-admitted long frames).
Two honest residuals: at 64k/ch stereo the automatic score
(24.93) sits 0.38 dB under the TNS-off score (25.31) --
the price of the budget-reduced re-runs on repaired
frames -- and the slice-8 starved-sine TNS benefit could
not be reproduced on the current encoder (the unshaped
allocation has improved past it: a starved sine at 32k/ch
now scores 53.2-53.8 dB unshaped, where slice 8 measured
22.10 dB; force-on TNS measures 1.5-5.5 dB worse than off
on pure tones today). The protected starved-sine
configurations are therefore pinned as bit-identical
automatic-mode outputs rather than as a TNS win.

Slice 17 (2026-12-07) fixed the accounting at the root and
removed the slice-16 workaround. `refine_try` now folds the
exact section-data delta of a codebook change into the
descent's running total -- recomputed from the affected
channel's whole codebook array at the frame's max_sfb, and
only when the move actually changes the band's book -- so the
tracked total equals `frame_bits()` of the resulting plans
bit for bit, in every configuration (the M/S mask, TNS data
and max_sfb are the only other frame-size inputs, and all
three are fixed while the descent runs). An instrumented
build confirms it directly: pre-fix, the tracked total
drifted on most refined frames of dense content (noise at
128 kbit/s per channel: 24 of 25 frames, up to 207 bits;
the silence/noise adversarial alternation at 128 kbit/s:
163 of 170 frames, up to 234 bits; the all-off configuration
up to 260 bits), and a parallel total carrying only the
section term matched the exact size on every frame; post-fix
the tracked total matches on every refined frame of the same
corpus (0 drifted, max drift 0). The encoder suite gained a
budget-exactness matrix (test_bit_exactness: the harness
signals across rates 32-288 kbit/s per channel, TNS modes,
window modes, mono and stereo, the all-off and all-force
configurations, and the adversarial alternation under five
tool combinations) asserting per frame that the emitted
byte-rounded size fits the exact budget the encoder granted
itself, replayed through the reservoir arithmetic, and
cumulatively that the spend never exceeds frames * average.
Against the pre-fix encoder that matrix fails 995 checks
(all in the new assertions; every pre-existing check still
passes); post-fix it passes in full, as does a 7,912-frame
external budget probe that found 876 over-budget frames
pre-fix and none post-fix. With exact accounting the
automatic-TNS choice is again a clean decoded-error
comparison: the slice-16 reduced-budget re-run of the
unshaped candidate and its shaped-fallback guard are gone.
Quality (reference decoder, delay-compensated, the slice-15
harness at 48 kHz): the standard table is unchanged within
0.16 dB everywhere -- sine 53.77, tone pair 54.21,
full-scale 55.98, dual mono 54.15, centre 53.93, sweep
57.56, clicks 29.20 / 52.62, noise -0.62 / 11.14, pattern
stereo 18.48 / 21.74 / 24.92 / 37.94 / 43.37 at
32 / 48 / 64 / 96 / 128 kbit/s per channel, pattern at
288 kbit/s 44.82, pattern mono 14.51 / 15.62 / 17.87 /
21.69 / 24.94. The own decoder reproduces the same numbers
on the new streams. Two honest notes: the pattern at
64 kbit/s stereo did NOT recover toward its TNS-off score
(24.92 against off's 25.31) -- with the re-runs gone the gap
that remains is the greedy per-frame choice and reservoir
coupling slice 16 already named at 32 kbit/s mono, not
accounting; and through RinStudio's export path, whose
round-trip test encodes this same pattern family, the
removal of the re-runs was worth much more (its aligned
round-trip SNR moved 25.22 -> 42.09 dB, out of the top of
the bracket that test pins -- a RinStudio-side expectation
update, not a librinmedia change). The starved-sine (lb)
configurations adopted as protected in slice 16 are
byte-identical in automatic mode at 48 kHz (53.33 / 53.33 /
53.20 / 46.61 dB stand); a wider lb scan (44.1-96 kHz,
24-32 kbit/s per channel) shows mixed second-order movements
on the most starved mono configurations (+2.28 dB at
88.2 kHz auto, -1.11 dB at 96 kHz), where a few hundred bits
per frame is the whole budget. One golden hash changed: the
TNS-off clicks stream, the only golden configuration whose
frames drifted pre-fix (4 of 16 frames, up to 63 bits); the
other seven measured zero drift and are unchanged, as the
fix requires. Encode time on the 1200-frame mixed corpus at
-O0 is unchanged to slightly better (about 0.96x the pre-fix
encoder): the section recomputation runs only on
book-changing moves, and the removed choice-path re-runs
more than pay for it.

Slice 20 (2026-12-08) added intensity stereo, the last
AAC-LC tool the encoder did not emit (the decoder has
implemented it since slice 12). In an intensity band the
right channel transmits no spectrum; the decoder rebuilds
it from the left channel's dequantised spectrum as
R = -/+ L * 2^(-pos/4) -- INTENSITY_HCB (14) negates,
INTENSITY_HCB2 (15) does not, the convention the decoder
pinned against the reference decoder in slice 12. The
position rides the right channel's third differential
chain (the is chain, anchored at 0), now part of the same
shared chain accounting as the regular and noise chains,
so the slice-17 exactness (tracked == emitted, bit for
bit) covers intensity frames too; the budget-exactness
matrix asserts it on the new signals in auto and force
modes, long and forced-short windows. The transmitted
reference is the plain left spectrum (no compromise
rescaling: the decoder derives both channels from it, and
the position is fitted to the pair). Eligibility: band
lower edge at or above 6 kHz, not M/S, not PNS in either
channel, left band coded spectrally, and in automatic
mode a shape correlation |rho| >= 0.75 between the
channels' band spectra (the shape intensity discards
costs E_R * (1 - rho^2) before quantisation). The
position is the quantised scalar minimising the band's
decoded-domain reconstruction error against the working
allocation's dequantised left spectrum, clamped to the
chain code's reach (+-60, and +-60 from the previous
position). The stage runs after PNS, M/S and the
allocation refinement, re-runs the offset search with the
intensity plan (the freed right-channel bits are respent
across the frame), and keeps the result only when the
finished frame's measured decoded error -- the decoder's
own reconstruction, intensity bands included -- beats the
refined allocation it replaces; restoring that allocation
exactly otherwise. (An earlier placement before the
refinement measured a candidate that had silently
forfeited the refinement against one that had not, and
cost the music-like signal below about 1.5 dB at
32 kbit/s per channel; the stage now runs last.) Intensity
never combines with TNS on a frame (the decoder applies
the right channel's TNS synthesis to the rebuilt
spectrum, a composition the per-channel shaping model
does not price). The encoder gained four harness signals
designed for the tool -- correlated HF noise bursts
panned -6 dB, a panned HF tonal sweep, a music-like mix
(centred low end, panned HF detail), and out-of-phase HF
bursts for the inverted book. Results (reference decoder,
delay-compensated, per-channel SNR, 48 kHz, automatic
mode, pre-slice -> slice 20):

  signal            rate    L before -> after   R before -> after
  HF bursts         32k     -2.38 -> -2.38      -2.32 -> -2.32
                    64k     -1.20 -> -1.17      -1.39 -> -1.27
  HF tonal sweep    32k     24.07 -> 24.96      20.39 -> 21.57
                    64k     41.41 -> 41.41      38.14 -> 38.14
  music-like        32k      1.71 ->  1.71       2.24 ->  2.24
                    64k      6.76 ->  6.78       9.84 ->  9.90
  anti-phase bursts 32k     -1.42 -> -1.42      -1.20 -> -1.20
                    64k      0.03 -> -0.02       0.10 ->  0.16

Per-band L/R energy-ratio error above 6 kHz (what the
tool exists to preserve) is unchanged within 0.1 dB on
every row (0.01-5.55 dB before and after; the music-like
signal's 5.55 dB is its PNS-substituted noise detail,
which intensity correctly leaves alone). The honest
verdict: the win is real but narrow. On tonal panned
high-frequency content at low bitrate -- the sweep --
intensity is worth about +0.9 / +1.2 dB; noise-like HF
detail is already PNS territory and the decoded-error
discipline declines intensity there (identical streams);
at 64 kbit/s per channel the right channel codes well
enough that the tool mostly stays out. The standard table
is unchanged on every signal (sine 53.77, tone pair
54.21, full-scale 55.98, dual mono 54.15, centre 53.93,
sweep 57.56, clicks 29.20 / 52.62, noise -0.62 / 11.14,
pattern 24.92 / 43.37, pattern at 288k 44.82) -- intensity
never survives its keep/revert test there -- and
intensity-off output is byte-identical to the pre-slice
encoder on every new signal, so no golden changed (the
TNS suite's helper now also pins intensity off alongside
M/S and PNS, keeping its hashes about TNS only).
Cross-decoder agreement on forced intensity streams
(PNS off, so the two decoders' noise synthesis does not
confound the comparison): 107-110 dB mutual SNR on both
the in-phase and the inverted book, the slice-12 standard.
Encode time is unchanged where the tool does not engage
and about 1.09x on the engaging sweep (the extra offset
search on engaging frames). With this slice the encoder
emits the full AAC-LC toolset; what remains is quality
work (the pattern's residual gap is the allocation model,
as slice 15 already concluded), not missing tools.

Slice 28 (2026-12-09) closed the pattern's 64 kbit/s per
channel stereo residual, and the diagnosis refined the
slice-17 story. Per-frame instrumentation of the automatic
encode (48 kHz stereo, 64 kbit/s per channel) shows the
steady state is not the problem: from frame 5 on, the
automatic and TNS-off streams are byte-identical, and every
steady choice frame already picks the unshaped candidate.
The whole gap is a startup transient. Frame 1's shaped
candidate wins locally (decoded error 2.06 against 4.76)
but spends 2647 bits where the unshaped candidate spends
1473 -- the unshaped first frame cannot spend more at any
budget, its allocation is offset-floored, so the 1174-bit
difference is exactly the bank the reservoir would have
carried. The next long frame is then funded at 5070 bits
instead of 6238, and that frame's decoded error rises
6.8-fold (time-domain error energy 6.41M against 0.94M:
its allocation sits on a band-dropping cliff). Per-frame
error attribution over the measured window: frame 3
+5.47M, frame 1 -3.08M (the shaped win is real), frame 2
+0.26M, zero beyond frame 5 -- and the standard harness
window (frames 2+ of 32) excludes frame 1, so the win does
not even count in the headline number while its cost does.
Forcing only the first choice to the unshaped candidate
(an oracle build, not shipped) recovers the full gap at
both 64 and 96 kbit/s per channel. Frame-local rate-
distortion pricing cannot make this call: the same
exchange rate is a good trade where the shaped win repeats
every frame (32/48 kbit/s per channel, where the automatic
stream beats TNS-off by 2.2-3.9 dB) and a bad one at the
first frame, and no margin or lambda fitted to the frame's
own numbers separates the two without also flipping a
protected win.

The shipped fix is a guard at the choice point, not a
pricing change: when the reservoir is empty, a shaped
candidate that costs more bits than the unshaped candidate
is kept only if its decoded error is at least 6 dB lower
(err_s * 4 < err_u). An empty reservoir is the encoder's
bit-poorest state -- the frame is funded by its average
share alone and unspent bits are the only funding later
frames can bank -- so that is where an overspending win
must be overwhelming. Genuine shaped wins clear the bar
(the mono pattern at 128 kbit/s per channel: 0.89 against
8.23); steady-state wins run with a non-empty reservoir
and keep the pure decoded-error comparison, and TNS off /
force-on never reach the choice, so their output is
bit-identical. No public config change. Delay-compensated
SNR against the reference decoder (48 kHz, frames 2+ of
32, automatic mode, before -> after):

  pattern stereo  32k: 18.48 -> 18.53    48k: 21.74 -> 21.74
                  64k: 24.92 -> 25.29    96k: 37.94 -> 38.27
                 128k: 43.37 -> 43.37   288k: 44.82 -> 44.82
  pattern mono    32k: 14.51 -> 14.51    48k: 15.62 -> 15.62
                  64k: 17.87 -> 17.87    96k: 21.69 -> 21.69
                 128k: 24.94 -> 24.94

At 64 and 96 kbit/s per channel stereo the automatic
stream is now byte-identical to the TNS-off stream over
the 32 harness frames (the guard removes the one shaped
frame; every later frame already chose unshaped), so both
reach exactly the TNS-off scores (25.31 / 38.27 in the
slice-17 harness run; 25.29 in this slice's rerun, a
harness-window rounding difference, with the automatic
and off streams measured through the same window here).
The rest of the standard table is unchanged and, except
for the three pattern stereo streams above, every
standard-set stream is byte-identical to the pre-slice
encoder (sine 53.77, tone pair 54.21, full-scale 55.98,
dual mono 54.15, centre 53.93, sweep 57.56, clicks 29.20 /
52.62, noise -0.62 / 11.14). No golden hash changed: the
suite's pinned hashes are all TNS-off configurations. The
encoder suite gained test_tns_reservoir_guard, pinning
the first frame's byte equality with TNS-off at
64 kbit/s per channel stereo (340 -> 187 bytes), the
survival of the genuine mono win, and the full-stream
byte identity with TNS-off at 64 and 96 kbit/s per
channel in the default config; it fails 5 checks against
the pre-fix encoder. The bit-exactness matrix and the
7,912-frame external budget probe both stay clean (0
over-budget frames), and encode time is unchanged within
noise (the guard costs one frame_bits call on
empty-reservoir choice frames). One residual stands,
with a corrected diagnosis: the mono pattern at
32 kbit/s per channel still trails its TNS-off score
(14.51 against 15.56), but NOT by this mechanism -- the
automatic and off streams there spend near-identical
bytes per frame throughout, so there is no reservoir
story; the shaped frames themselves decode worse in the
time domain despite lower spectral decoded error, and
the pattern's short frames bypass the choice entirely
(the gate decides). That is a choice-metric problem
(spectral decoded error against time-domain error at
starved mono rates), a different slice from this one.

Slice 29 (2026-12-09) closed that mono residual, and the
diagnosis corrected the slice-28 framing of it: the
metric's failure is not the spectral-to-time-domain
mapping. Per-frame instrumentation of the pattern at
32 kbit/s per channel mono (in-house decoder spectra
dumped pre/post TNS synthesis, compared against the
encoder's model reconstruction coefficient by
coefficient) decomposes the 1.05 dB as follows. Short
frames contribute nothing: the gate admits none on this
signal (every short frame's gate offset is -30; zero
short-frame TNS engagements in the encode). Allocation
contributes nothing separable: both candidates are the
allocations their own paths emit (forcing every choice
frame unshaped in an oracle build reproduces the TNS-off
stream byte-for-byte), and the shaped candidate's coded
bands are in fact excellent (actual decoded error energy
0.002 against the unshaped candidate's 0.017 on a steady
frame). The whole loss is the choice metric's PNS charge
on the 16 admitted long frames. On every one the old
metric prefers the shaped candidate (spectral decoded
error 7.83 against 9.51), but the shaped candidate
substitutes PNS bands inside its TNS region, and
decoded_error_long priced a PNS band at twice its
original energy -- as if the decoder generated the noise
in the original domain at the original energy. It does
not: the decoder generates the band's noise in the
transmitted (shaped) domain, at the transmitted noise
value's energy 2^((nrg - 64) / 2) spread over the band,
and the all-pole synthesis filter then amplifies it by
its own power gain and rings it over the rest of the
region. Measured on a steady frame against the in-house
decoder's actual post-synthesis spectrum: total spectral
error 17.87 where the metric said 7.83, decomposed as
0.002 on coded bands, 5.92 on the PNS bands' own
coefficients and 11.95 of synthesis ringing into the
rest of the region, against PNS original energy of 2.94
(a flat charge of 5.87 for a true PNS-attributable cost
of about 15.9, 2.7 times the charge). The unshaped
candidate's charge is honest (no filter; measured 10.28
against the metric's 9.51). For coded bands the spectral
metric tracks the time domain exactly as Parseval says
it should; it was the noise term that lied. (Single-
frame swaps do not isolate any of this: a swapped frame
re-rolls every later frame's noise realisation, the
decoder seeding its PNS noise from each access unit.)

The fix prices the noise exactly, inside
decoded_error_long only: on a channel carrying a TNS
filter, a PNS band now charges the base error against
the synthesised reconstruction over the band, plus, per
coefficient, the transmitted noise energy per
coefficient times the synthesis filter's impulse-
response tail energy from that coefficient to the
region end (1 outside the region, where the decoder
applies no filter). The unshaped branch of the charge
is untouched, so the unshaped candidate's error is
bit-identical to before and every slice-28 outcome is
preserved by construction; the intensity stage never
sees a shaped candidate (it refuses TNS frames), so it
is unaffected, and frame_error is deliberately not
changed (it prices same-shaping comparisons inside
candidate construction and is shared with the force-on
path, whose output stays bit-identical). The corrected
metric reads 12.56 against the unshaped 9.51 on the
steady choice frames (frame 0: 3.16 against 2.60) and
rejects the shaped candidate on all 16. Delay-
compensated SNR against the reference decoder (48 kHz,
frames 2+ of 32, automatic mode, before -> after):

  pattern mono    32k: 14.51 -> 15.56   48k: 15.62 -> 15.84
                  64k: 17.87 -> 17.87   96k: 21.69 -> 21.69
                 128k: 24.94 -> 24.94
  pattern stereo  48k: 21.74 -> 21.85; every other
  standard-set value unchanged (pattern stereo 18.53 /
  25.29 / 38.27 / 43.37 / 44.82 at 32k-288k, sine
  53.77, pair 54.21, full-scale 55.98, dual mono 54.15,
  centre 53.93, sweep 57.56, clicks 29.20 / 52.62,
  noise -0.62 / 11.14).

At 32 kbit/s per channel mono the automatic stream is
byte-identical to the TNS-off stream, so it scores
exactly its 15.56 dB and the residual is closed, not
narrowed. Only three standard-set streams change bytes
at all (pattern mono 32k and 48k, pattern stereo 48k;
all improved); every other measured stream is byte-
identical to the pre-slice encoder, and no golden hash
changed. The encoder suite gained
test_tns_pns_choice_pricing (15116 -> 15381 checks),
pinning the mono 32k byte identity with TNS-off and the
survival of the genuine shaped win at mono 64k; it
fails 1 check against the pre-fix encoder. The
bit-exactness matrix and the 7,912-frame external
budget probe stay clean (0 over-budget frames), the
AAC suites are ASan/UBSan clean, and repeated encodes
are byte-identical. Encode time is unchanged on the
standard corpus (0.998x) and within 1.02-1.08x on
choice-heavy pattern encodes (3000 frames, CPU time):
the added work is one impulse-response computation
(region length x filter order) per shaped-candidate
measurement. Two honest residuals remain. The corrected
charge is the expectation over the decoder's noise
realisation; a single decoder's draw scatters around it
(the in-house decoder's steady-frame draw measured
17.87 against the metric's 12.56 -- an unfavourable
draw; the reference decoder's draw is the one the
harness scores, and the corrected ranking holds with
margin under both). And short frames still receive no
finished-candidate comparison: on this corpus that
costs nothing measurable (the gate admits no short
frame on the pattern, and the click train's numbers
are pinned to the gate, slice 16), so extending the
comparison there remains unbuilt future work rather
than a known loss. With this slice no known AAC
quality residual remains on the standard set.

Slice 21 (2026-12-08) added frame-level rate control to
the H.264 encoder, its last fixed-parameter mode:
`target_bitrate` (with `frame_rate`) in the encode config
switches from fixed QP to a VBV-style controller, and
with `target_bitrate` 0 the output is bit-identical to
the pre-slice encoder on the whole existing matrix (all
goldens unchanged). The model: a decoder buffer (default
capacity one second of target bits; `vbv_buffer_bits`
overrides) tracked with the actual emitted bits of every
picture, the level clamped to [0, capacity] with the
discarded bits accumulated in a counter the stats surface
reports (`rc_clamped_bits`), so a stream that overruns
the model is visible rather than silently absorbed. QP
choice is made in the QP domain, not by per-picture bit
budgets (a budget-first controller was implemented first
and measured 0.5-1.4 dB worse than fixed QP at the same
total rate, because forcing each picture to a budget
starves intra pictures): an equilibrium QP is solved from
per-type complexity estimates X = bits * 2^(qp/6) --
measured, exponentially blended, replaced after a scene
cut -- at the constant-QP point where the GOP's average
picture cost equals a buffer-corrected target average
(the level's deviation from half capacity repaid at 35%
per picture), with inter pictures priced 2 QP coarser
than intra pictures and the intra side using the
effective GOP length (pictures since the last IDR), so a
scene-cut storm is priced as the all-intra stream it is.
Buffer guards (predicted picture must fit the buffer;
predicted remainder must not exceed capacity) override a
+-3/+-6/+-10 (inter/IDR/scene-cut) step clamp, and the
frame QP reaches the stream as slice_qp_delta against a
stream-fixed pic_init_qp (the initial estimate). QP
bounds default to [10, 45] (`min_qp`/`max_qp` override).
The stats surface reports each picture's bytes, QP and
the buffer state, and the new test_h264_ratectl suite
asserts the model per picture. Measured (90 pictures,
30 fps, in-house decode, luma PSNR vs the fixed-QP encode
at matched total bytes): low-motion 100 kbit/s -2.3%
(PSNR -0.51 dB vs matched), pan 100 kbit/s -1.1%
(+0.40 dB), scene change across a hard cut 200 kbit/s
-1.2% with the per-second trace within 3% of target in
every second (-0.58 dB), noise 800 kbit/s -0.0%
(-1.41 dB: per-picture complexity of noise is nearly
uncorrelated, so a causal estimate chases it -- the known
weak case), pan at 320x240 / 625 kbit/s -1.3%. Degradation
at the bounds is graceful and reported, never silent:
noise at 400 kbit/s with max_qp 51 lands +3.5% with
27 kbit of clamp discards (the QP ceiling binding), and
low-motion content at 320x240 cannot spend 625 kbit/s at
min_qp 10 at all (-41.9%, the floor binding, discards
recorded). Rate-controlled streams decode byte-identical
between the in-house decoder and FFmpeg 8.1.2 (pan,
scene-change and noise streams compared raw). There is
no lookahead and no MB-level adaptive QP; the model is
CBR only.

Slice 25 (2026-12-08) lifted the regular MP4 256-packet
caps on both sides. Muxer: the regular mode's per-track
sample storage was fixed 256-entry caller scratch; entries
past 256 per track now live in a muxer-owned heap block
that grows by doubling (9 bytes per video sample, 8 per
audio sample; `rin_media_mp4_mux_dispose()` or re-init
releases it), so the only remaining ceiling is
RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT (2^24 samples per track,
reported as LIMIT, never truncated). Output at or under
the old cap is byte-identical to the pre-slice muxer
(verified by byte-comparing the test_mp4_mux /
test_mp4_frag outputs against a pre-change build). Chunk
offsets are written as `stco` while they fit 32 bits and
`co64` past that (`rin_media_mp4_mux_chunk_needs_co64()`
is the exact rule, unit-tested at the boundary; a >4 GiB
end-to-end file is not part of the evidence). The regular
muxer still assembles the whole file in memory — payload
blobs plus the output span plus per-sample metadata — and
fragmented mode remains the long-form/streaming choice.
Demuxer: the stbl sample tables are parsed into
dynamically grown storage instead of fixed 256-entry
stack arrays, and `rin_media_container_index_packets_from`
pages a regular MP4 completely (the plain call keeps its
256-entry table contract and fails when the total exceeds
it, exactly as it already did for fragmented files).
Declared counts are admitted only after being bounded by
RIN_MEDIA_DEMUX_MAX_INDEXED_PACKETS (2^20 per track), by
the source byte size, and by the declaring box's own
length; the other containers' indexing behaviour is
unchanged. Evidence (new test_mp4_long suite, 188,043
checks): 1,000 real H.264 frames muxed and paged back
packet-for-packet (payloads, sizes, durations, timestamps,
keyframe flags), ffprobe counts 1,000 packets and ffmpeg
decodes the file cleanly; a structural 10,000-video +
20,000-PCM-audio file round-trips the same way with
ffprobe counts in exact agreement (its video payloads are
hand-made filler, so no decode claim is made for it).

Slice 26 (2026-12-08) added macroblock-level adaptive
quantization to the H.264 encoder, the layer slice 21's
note listed as missing. The config gains `aq_strength`,
a per-mille strength in [0, 2000] (1000 = strength 1.0)
under the same struct_size discipline; 0 is off, and with
it off the output is bit-identical to the pre-slice
encoder in both fixed-QP and rate-control modes (all
goldens and the ratectl suite's expectations unchanged;
AQ on adds exactly one scratch byte per macroblock, AQ
off sizes the scratch exactly as before). Per picture,
each macroblock's activity is the mean of its four 8x8
sub-block SOURCE luma variances, plus 1 (the sub-block
mean, so one strong edge does not mark a whole smooth
macroblock busy); the raw offset is strength *
log2(activity / picture-mean activity), recentred by
subtracting 6 * log2(mean of 2^(raw/6)) so the offsets
are neutral in the 2^(QP/6) quantiser-step domain the
rate controller's complexity model works in, then
rounded and clamped to +-6. The macroblock QP is the
picture QP plus its offset, clamped to [0, 51]. The
rate-control min_qp / max_qp bounds bind the picture QP
only: they are documented frame-QP bounds, and clamping
the offsets into them would silently disable AQ exactly
when the controller rides a bound; the buffer model
stays honest because the offsets are step-neutral on
average and the controller tracks actual emitted bits.

The correctness core is the mb_qp_delta chain. The
slice's running QP is threaded by value through the
macroblock loop (never through encoder state, so trial
encodes cannot advance it): a macroblock emits
mb_qp_delta = its QP minus the running QP exactly where
the pre-slice encoder emitted the element with value 0
(always for Intra_16x16; for Intra_4x4 and P_L0_16x16
exactly when the coded block pattern is nonzero), and
the chain moves to the macroblock's QP exactly when a
delta is emitted. P_Skip emits nothing and is assigned
the running QP by the decoder, so the encoder plans the
skip candidate AT the running QP -- both its legality
test (the residual must vanish at the QP the skip would
actually carry) and its RD price (lambda at the running
QP) -- while the coded candidates are planned and priced
at the macroblock's own target QP, lambda included
(the Intra_16x16/4x4 choice, motion estimation, and the
skip comparison all follow the per-macroblock QP; chroma
follows the standard luma-to-chroma mapping per
macroblock). Deblocking has no part in any of this for
this encoder's own streams: every slice it writes sets
disable_deblocking_filter_idc = 1, so neither its
reconstruction nor a decoder's output of these streams
depends on per-macroblock QP through the filter (the
companion decoder does implement the filter with
per-macroblock QPs, for external streams that enable
it). With AQ off every target QP equals the picture QP,
every delta is 0, and the chain never moves -- which is
why the off mode is bit-identical by construction, not
just by measurement.

Measured (new test_h264_aq suite, 65 checks; 128x96;
per-region PSNR is luma PSNR over the flat / busy pixel
masks, matched-bits figures interpolated on the AQ-off
RD curve in log2(bytes)): mixed gradient/texture
content, single intra pictures at QP 28 -- AQ 3,336
bytes vs 3,924 AQ-off at the same QP (net -588 bytes);
at matched bits the flat region gains +3.72 dB, the
busy region gives back -0.19 dB, overall -0.14 dB, and
the flat-region mean absolute error improves 0.538 ->
0.517. Flat-foreground-over-texture intra at QP 28 --
AQ 6,455 vs 6,755 bytes; matched bits: flat +2.28 dB,
busy +0.06 dB, overall +0.06 dB; the foreground's MAE
moved 0.406 -> 0.417 against AQ off (a mode-choice
artefact on the ramp, reported rather than hidden,
against the >2 dB PSNR gain). Panning mixed content,
30 pictures at QP 28 -- totals 117,880 -> 100,029
bytes (-15.1%) at the same QP; against the AQ-off
encode at QP 32 (99,064 bytes, within 1% of the AQ
total): flat +3.76 dB, busy 0.00 dB, overall +0.05 dB.
The mb_qp_delta syntax cost is bounded by construction
-- offsets within +-6 put every delta within +-12,
which is at most 9 bits against 1 bit for the zero
delta, i.e. at most 8 extra bits per delta-carrying
macroblock (48 bytes per 128x96 picture) -- and the
measured NET byte delta at identical picture QP is
negative on all measured content, because the
redistribution saves more residual than the deltas
cost. Rate control with AQ on (strength 1000, 90
pictures): pan -1.3%, scene change -0.9%, noise -0.0%
of target, buffer level inside [0, capacity] on every
picture and no clamped bits -- inside slice 21's
tolerances with no change to the controller's model.
Conformance: a chain-stress GOP (strength 2000, 16
pictures, two GOPs) engineered so each raster row runs
coded +6 macroblocks, then static-texture macroblocks
that skip inheriting QP 34, then a coded -6 macroblock
(a -12 delta after the skips), then a constant
macroblock that skips inheriting QP 22 -- its last P
picture holds 30 skips and 18 coded macroblocks -- and
the encoder's reconstruction equals the in-house
decoder's output bit-for-bit on every frame of every
AQ run in the suite; FFmpeg 8.1.2 decodes the AQ
streams (all-intra at strength 2000, the chain-stress
GOP, and a 90-picture rate-controlled stream)
byte-identical to the in-house decoder. AQ encoding is
deterministic (same input, same bytes). AQ is
luma-activity only -- chroma follows the standard
mapping from each macroblock's luma QP -- and offsets
are picture-local: there is still no lookahead, and
the controller remains CBR only.

Slice 30 (2026-12-09) added the two rate-control modes
slice 21's note listed as missing, selected by a new
`rc_mode` config field (the former reserved2 slots, so every
previously valid config -- which had to carry zeros there --
selects the legacy mode and stays bit-identical):
`RIN_MEDIA_H264_RC_CRF` (constant quality) and
`RIN_MEDIA_H264_RC_VBR` (variable bitrate), with `crf` in
milli-QP (28000 = quality 28.0, the config's per-mille
convention for fractional knobs) and `max_bitrate` as the
peak cap. Invalid combinations fail config validation at
config time -- CRF with a bitrate target, CRF without a
quality in [1000, 51000], VBR without an average, a peak
below the average -- rather than being silently
reinterpreted. The stats surface reports the mode in
effect, the resolved peak, and (VBR) the cumulative
average error in bits. Legacy output is bit-identical to
the pre-slice encoder on the whole corpus: stream hashes
for fixed-QP and CBR, with and without AQ, across six
contents were compared before and after (24 streams,
identical), and the goldens and the ratectl suite's
expectations did not move.

CRF has no rate target: the picture QP is the crf value,
plus the CBR controller's +2 inter pricing, plus a
complexity adjustment -6 * log2(b_pred / b_slow) clamped
to +-6, where b is a picture's bit cost translated to its
type's base QP and b_slow is that type's slow blend
(0.05/0.95 per picture) of it -- a per-type long-run
anchor. Two designs failed on measurement before this
landed (a fixed 2^(2/6) type normalisation, and a single
mixed anchor for both types): an IDR costs 6-10x an inter
picture at their base QPs, so anything but per-type
anchors oscillates the picture QP (+-5 on pan, -1.0 to
-4.1 dB). The response exponent was likewise measured
(QCOMP 0 / 0.5 / 1.0 at crf 28: pan 40.77 / 41.15 /
41.53 dB, two-scene stream 37.33 / 39.25 / 40.44 dB) and
landed at 1.0. Measured at crf 28 (90 pictures, 128x96,
in-house decode; fixed-QP 28 alongside): low-motion
20,163 bit/s at 41.87 dB (fixed 42.10), pan 28,891 at
41.53 (42.16), scene change 37,285 at 41.09 (41.34),
noise 1,854,477 at 33.77 (33.77), mixed 41,093 at 39.40
(40.20) -- an 8.10 dB spread dominated by noise's
intrinsic distortion floor (it sits at 33.77 dB even at
1.85 Mbit/s, in every mode), while the rate floats over
a 92x range with content complexity. On stationary
content CRF sits within 0.8 dB of flat fixed-QP at the
crf value -- the +2 inter pricing is the same trade the
CBR equilibrium makes. The within-stream claim is the
two-scene stream (low-motion, a 30-picture noise burst,
low-motion): per-second PSNR [41.70, 38.08, 43.22] for
CRF against fixed-QP's [42.14, 33.78, 42.07] and
CBR-at-200k's [52.61, 17.14, 35.60] -- the burst second
holds at 38.08 dB because the adjustment codes the
harder scene finer against the stream's history, where
CBR's budget collapses it to 17.14. One corpus caveat,
true in every mode: at crf/QP 36 the pan stream costs
more than at 28 (degraded references trip the scene-cut
rule), so byte counts are not monotone in the quality
value across that cliff; CRF 36 tracks fixed 36
(17,110 B / 33.68 dB against 15,810 B / 34.38 dB).
An optional CRF peak cap rides in max_bitrate through
the same underflow guard as VBR's (frame_rate is then
required; vbv_buffer_bits defaults to one second of
peak bits): a non-binding cap is a byte-identical no-op
(a 200 kbit/s cap on the 96 kbit/s crf-16 pan stream),
and a binding 60 kbit/s cap held the leaky-bucket bound
(max one-second window 81,352 bits against the
peak-plus-capacity bound of 120,000) with 3,032 bits of
counted underflow discards and 45.97 dB against the
uncapped 48.68 dB; its 3-second average ran 70,936
bit/s, the excess over the cap being the initial
half-buffer credit plus prediction overshoot -- the
sustained rate converges to the cap, the window bound
is the guarantee.

VBR makes target_bitrate a long-run AVERAGE on a
one-second horizon: the controller solves the same GOP
equilibrium as CBR against avg = tpf - (cumulative
actual-minus-target bits) / frame_rate, so an overspent
second is repaid over the next one. The peak is a VBV
model filled at the peak rate (max_bitrate, default
twice the average; capacity defaults to one second of
peak bits). It is deliberately ONE-SIDED -- only the
underflow guard runs, and only underflow discards count
as clamped: with the overflow guard also active (the
first design), the permanently near-full peak buffer
forced spending up and the scene-change stream landed
+35% over its average. The cap is therefore a
leaky-bucket bound (any one-second window <= peak +
capacity), not an HRD model -- as with CBR, the VBV
machinery here is a controller model and no buffering-period
or pic-timing SEI is emitted, so no HRD conformance is
claimed in any mode. Measured (average 150 kbit/s, peak
300 kbit/s, against CBR retargeted at each VBR run's
achieved size): scene change 139,448 bit/s (-7.0%),
49.37 dB against CBR's 48.72, worst second 48.96 against
48.36, max window 166,296 bits; mixed 132,832 (-11.4%),
51.33 against 50.81, worst second 49.39 against 48.74,
max window 147,440. The suite asserts the average within
+-12.5% on these contents -- the shared GOP equilibrium
undershoots this corpus (legacy CBR at 200 kbit/s on
mixed lands -24% the same way). The floor case is
reported, not hidden: mixed at a 200 kbit/s average
cannot be spent at min_qp 10 (the whole GOP costs less),
lands at 151,011 bit/s (-24.5%) with the cumulative
average error at -146,968 bits in the stats -- the same
QP-floor behaviour slice 21 documented for CBR.
AQ composes with both modes unchanged (CRF+AQ pan
41.52 dB against 41.53 without; VBR+AQ scene change
-7.1% at 49.29 dB), and CRF, VBR and capped-CRF-with-AQ
streams decode byte-identical between FFmpeg 8.1.2 and
the in-house decoder. Both modes are deterministic and
failure-atomic, asserted in the new test_h264_rcmodes
suite (106 checks) alongside the validation matrix.
There is still no lookahead in any mode.

Slice 31 (2026-12-09) added CABAC entropy coding to both
the encoder and the decoder, selected by a new appended
`entropy_mode` config field (`RIN_MEDIA_H264_ENTROPY_CAVLC`
= 0, the default, and `RIN_MEDIA_H264_ENTROPY_CABAC` = 1;
values above 1 fail config validation). Because the field
is appended under the struct_size rule, a config built
against a pre-slice-31 header is rejected by size rather
than silently re-interpreted; every previously valid
config selects CAVLC and its output is bit-identical --
the shipped goldens and the ratectl / aq / rcmodes suites
did not move. In CABAC mode the PPS carries
entropy_coding_mode_flag = 1 and the SPS signals Main
profile (profile_idc 77; CAVLC keeps Baseline 66); level
and the remaining parameter-set fields are unchanged. The
MP4 muxer carries CABAC streams unchanged (the avcC
record is built from the new SPS/PPS; the mux test below
verifies profile byte 77 and sample-exact decode of the
muxed stream).

The encoder engine is an original binary arithmetic coder
with the standard's context modelling for exactly the
syntax this encoder emits: mb_type (I and P slices,
including the fixed context 276 bin), mb_skip_flag,
coded_block_pattern, mb_qp_delta, ref_idx (single
reference: the value is always 0, its context derivation
still runs), mvd, the intra prediction mode syntax, and
the residual syntax (coded_block_flag,
significant_coeff_flag, last_significant_coeff_flag,
coeff_abs_level_minus1 with its UEG0 prefix in contexts
and bypass suffix, bypass coeff_sign_flag) for the
block categories the CAVLC writer structures: Intra16x16
DC and AC, luma 4x4, chroma DC, chroma AC. Contexts are
initialised from slice type, cabac_init_idc (the encoder
writes 0 in P slices; I slices carry none) and SliceQPY
per the standard's tables; the tables are shared with the
decoder through `rinmedia_h264_cabac.h`. P_Skip remains
implicit. Rate-distortion trials run the CABAC engine
against a counting writer and clone the engine state, so
mode decisions price CABAC bits exactly, and the
two-pass frame writer replays the same decisions
byte-exactly. Slice data ends with the standard's
terminate bin and arithmetic flush; no trailing-bits
helper runs in CABAC mode.

Measured gains at matched fixed QP (30 pictures, 128x96,
in-house decode; scene-change runs 60 pictures so the cut
is inside the span): at QP 28, low-motion 17.4%, pan
22.2%, scene-change 23.1%, noise 8.1%, all-intra 32.8%;
at QP 36, low-motion 4.9%, pan 25.9%, scene-change
28.7%, noise 11.4%, all-intra 27.4%. The ordering is the
expected one: intra-heavy content gains most (headers and
prediction modes dominate), noise least (its coefficient
bits are already near-incompressible). At matched bits on
pan (CABAC QP 28, 3,688 bytes, 42.36 dB; the closest CAVLC
encode 3,593 bytes), the CAVLC stream reaches only
31.42 dB. The rate controllers compose unchanged -- they
read emitted bits: CBR in CABAC mode lands -1.3% /
-1.3% / -1.5% on the slice-21 feasible targets (the CAVLC
bar was -2.3% worst) and the infeasible noise target
degrades with the clamped-bits counter as evidence
(947,627 bits), VBR lands -5.3% on the scene-change
stream, and CRF keeps its content spread (noise costs
78x the low-motion stream at crf 28). AQ composes too:
the mb_qp_delta values are the same syntax chain, only
entropy-coded differently, and the suite asserts
decoder-output == encoder-reconstruction on every frame
of the AQ runs, including the slice-26 chain-stress
content at full strength.

The decoder accepts Main profile with
entropy_coding_mode_flag = 1 for the same feature subset
as CAVLC: its CABAC engine mirrors the encoder's context
model (all three cabac_init_idc tables, since external
streams may use any), and the macroblock walk duplicates
the CAVLC walk so the CAVLC code path is literally
untouched. Conformance, all on this host against FFmpeg
8.1.2: (a) in-house CABAC streams across QP 20-44, GOP
structures, forced intra modes, all-intra, AQ on/off and
CBR/VBR/CRF modes decode three-way identical (encoder
reconstruction == in-house decode == FFmpeg decode) --
17 streams in the development matrix plus every stream
the new suite writes out; (b) libx264 CABAC streams
constrained to the subset (Main, cabac=1, ref=1, no
B-frames, partitions i16x16/i4x4/p16x16, deblocking on)
decode byte-identical in-house vs FFmpeg, 8/8 across four
contents and two QPs; (c) truncations of a small CABAC
stream at every byte fail with typed errors only, and a
single-bit-flip sweep over a slice NAL (328 flips, 16
legitimately still decodable -- flush/padding and benign
coefficient bits) returns defined statuses only, ASan/
UBSan clean. The sanitizer run earned its keep: its first
pass showed reconstruction mismatches no plain build
produced, traced to three decoder spots that combined
several arithmetic-bin reads in one expression
(rem_intra4x4_pred_mode and the Intra_16x16 pred-mode
bins of mb_type in I and P slices) -- the C standard
leaves operand evaluation order unspecified, and the
instrumented build read the bins in a different order,
permuting the bits while consuming the same number of
them. The reads are now sequenced in separate statements,
and the sanitizer build agrees with the plain builds and
FFmpeg on every stream above. The refusals that remain are the decoder's
pre-existing subset boundaries, unchanged: B/SP/SI
slices, I_PCM, sub-16x16 inter partitions, multiple
active references or a nonzero ref_idx, reference
reordering, weighted prediction, 8x8 transform / High
profile field extensions, scaling matrices, FMO,
redundant pictures, interlaced/field/MBAFF content,
non-4:2:0 chroma, non-8-bit depths, and more than one
slice per picture all stop with typed UNSUPPORTED (a
CABAC stream using any of them is refused at the same
point a CAVLC one is). One arithmetic-decoding caveat is
documented rather than hidden: a truncation that happens
to leave an in-range garbage picture within the bit
budget is indistinguishable from a valid stream for any
arithmetic decoder (FFmpeg behaves the same); the
end_of_slice discipline still rejects every truncation
that cuts the arithmetic code word itself. The new
test_h264_cabac suite (549 checks) covers the validation
matrix, signalling, the round-trip matrix with per-frame
reconstruction equality, the gain table, the RC
composition, the MP4 path, and the fuzz-lite sweep.

Slice 32 (2026-12-09) added opt-in rate-control lookahead
(the config's appended lookahead_frames field; 0, the
default, keeps every mode and entropy setting
bit-identical). With lookahead_frames = N > 0 the encoder
queues source frames and emits each picture N frames late:
encode_frame returns success with zero bytes while the
queue fills, and the new rin_media_h264_encode_flush()
drains the tail at end of stream, one picture per call, in
order. Lookahead requires an active controller -- CBR,
VBR, or CRF; with a fixed QP it fails config validation --
and is bounded at 60 frames.

The planner runs on a cheap source-domain estimator, no
trial encodes: for each queued frame, an intra proxy (the
sum of Hadamard AC energy over every 4x4 block of every
plane) and an inter proxy (an integer-pel diamond motion
search against the previous source frame, pricing each
macroblock at the cheaper of its best-motion residual
SATD and its intra cost, chroma at zero motion). Each
proxy is calibrated online into the controllers'
complexity units (X = bits * 2^(qp/6)) by a per-type
factor seeded from the first measured picture of the type
and blended 50/50 with every later measurement, so the
estimates live on the same scale the causal anchors use.
Pearson correlation between the proxies and the actual X
at fixed QP 28, per content: low-motion +0.99, pan +0.98,
scene-change +0.94, mixed +0.99, two-scene +1.00. On
noise the inter proxy is +0.04 -- honestly content-blind,
because per-picture noise cost is near-uncorrelated frame
to frame; the planner's response is the right one anyway:
equal estimates get equal budget, which is exactly what
the causal controller fails to do when it chases the
previous picture's cost.

The planner itself solves the window in closed form. For
CBR and VBR it picks the base QP q* whose predicted
window spend (sum of X_j * 2^(-(q*+off_j)/6), off = 0
for IDR, +2 for inter) equals the window's pictures times
exactly the per-picture average the causal controller
would have used -- the CBR buffer-corrected average or
the VBR 1-second-horizon average -- then runs the head
picture through the same finish path as the causal modes,
so the VBV/peak guards, the step clamps, and the
clamped-bits accounting stay authoritative and a guard
override is visible in the stats as before. A scene cut
detected in the window (the encoder's own mean-difference
rule, run on the sources) is planned as what it is: the
cut picture gets its IDR share of the window budget and
the pre-cut pictures tighten by their share of the same
solve instead of the controller discovering the cut after
paying for it. For CRF the head picture is priced at its
own calibrated estimate instead of the previous
pictures' blended complexity, with the slow anchors,
QCOMP, and the +/-6 clamp unchanged. AQ offsets and both
entropy modes compose unchanged (the planner only ever
chooses the picture QP).

Measured on the standard corpus (128x96, 90 frames,
lookahead 10): the slice-21 noise weak case narrows from
-1.41 dB to -0.97 dB against matched fixed-QP at CBR
800 kbit/s (rate error -0.1% on both sides) -- about a
third of the gap; the rest is a startup transient both
controllers share (the seed complexity underestimates
noise, the first IDR is coded far too fine, and both
spend frames pinned at the max_qp ceiling recovering),
not something the window can see around. On the
scene-change stream at CBR 200 kbit/s the per-second
PSNRs move [50.69, 50.40, 50.15] -> [50.49, 50.64,
50.48]: the pre-cut second pays 0.20 dB of banking, the
cut and recovery seconds gain it back. On the two-scene
stream (a 30-frame noise burst between low-motion
scenes) the burst second itself does not move (17.14 ->
17.18 dB -- a noise second at 200 kbit/s is
target-infeasible and no 10-20 frame window can fund it),
but the recovery second after the burst improves
35.60 -> 42.11 dB and the total overshoot falls from
+59% to +49%. VBR average accuracy improves on both
measured streams (scene-change -7.0% -> -2.3%, mixed
-11.4% -> -9.5% of the 150 kbit/s average, peak guard
untouched). CRF earns its place in scope: at crf 28 the
lookahead variant gains +0.44 dB (low-motion), +0.58
(pan), +0.66 (scene-change), +0.50 (mixed) and +0.12
(two-scene) at comparable rates, and is byte-identical
on noise (all-IDR content leaves it nothing to price
differently).

Costs: latency is exactly N frames by construction.
Runtime is within noise at 128x96 and x1.02 at 320x240
(CPU time, pan, CBR) -- the estimator is a fraction of
one encode. Scratch grows by one frame copy plus 17
bytes of records per queued frame, plus one extra frame
for the previous-source reference: at 1920x1088 and the
60-frame maximum that is roughly 190 MB, which is why
the maximum is a config-time constant rather than a
suggestion. What lookahead does not fix: the
target-infeasible burst second above, the startup seed
transient, and anything about the VBV model not being
HRD conformance (unchanged in every mode). Lookahead
streams decode byte-identical between the in-house
decoder and FFmpeg 8.1.2 in both entropy modes
(scene-change CAVLC and CABAC, two-scene CABAC,
90 frames each). The new test_h264_lookahead suite
covers the validation matrix, the delay/drain arithmetic
(including a mid-window flush, a short stream, and
failure-atomic retries that reproduce the uninterrupted
stream byte-for-byte), determinism, and the measured
claims above with regression margins.

Slice 33 (2026-12-10) replaced the rate controllers'
startup seed. All three controllers (and the lookahead
planner's causal fallback) originally priced the first
picture from a flat seed of ~1.0 bit/pixel at QP 28,
whatever the content. Per-frame traces on the slice-21
weak case (noise at CBR 800 kbit/s) decompose what that
cost: the seed underestimates noise's intra complexity
~5x at the QP-28 reference (and ~12x at its QP-44
operating point), so frame 0 was coded at the QP floor
(10; 126 kbit against a 26.7 kbit frame budget), frames
1-3 climbed the +10 scene-cut step clamp (20/30/40), and
frames 4-32 -- 29 pictures -- sat pinned at the max_qp
45 ceiling while the buffer, drained to 205k of its
800k capacity, refilled at ~6.4 kbit per picture and the
buffer-corrected average stayed on its 0.25x floor. The
pin was therefore not an adaptation lag (on an all-cut
stream the complexity estimate is replaced outright by
the first measurement) but the recovery tail of the
frame-0 overspend. The flat seed was also wrong in the
other direction on easy content (~2.5x overestimate:
low-motion's first IDR was coded at QP 23 into a stream
running at ~52 dB).

The fix prices the first picture from the picture
itself: before it is coded, the encoder computes the
source-domain intra cost of its own frame -- the
lookahead estimator's intra proxy (sum of |Hadamard AC|
over every 4x4 block), generalised to strided planes --
and seeds the intra complexity at 0.9x that proxy. The
factor is the measured X/proxy ratio at the model's
QP-28 reference for the structured corpus contents
(0.90 low-motion, 0.91 pan, 0.91 scene-change, 0.95
mixed; noise 0.57, two-scene 0.90); a sweep at 1.4
bought +0.10 dB more on causal noise but cost
low-motion 0.7 dB of first-second PSNR, so 0.9 stands.
The seed steers only the first picture (and, through
the inter seed at intra/6, the second); rc_x_valid
stays clear until a real measurement lands, so the
update rules -- first measurement replaces, CRF anchor
seeding, the lookahead calibration -- are untouched,
and the flat seed survives only as the fallback for a
zero-cost frame. No config changes; the fixed-QP path
is bit-identical (goldens unmoved).

Measured (128x96, 90 frames): noise at CBR 800 kbit/s
closes from -1.41 dB to -0.90 dB (causal) and -0.97 to
-0.65 dB (lookahead 10) against matched fixed-QP, at
-0.1% rate error on both sides. The startup trace after
the fix: frame 0 at QP 23 (75 kbit), the pin shrinks to
frames 3-11 (9 pictures), and the QP is in its steady
43..44 band from frame 12, with the buffer bottoming at
329k instead of 205k. Easy content improves at the same
time: low-motion frame 0 QP 23 -> 15 with first-second
PSNR 50.17 -> 52.05 dB (total 52.05 -> 52.90), pan
QP 23 -> 17 (first second 47.93 -> 48.61 dB). CBR
accuracy over the corpus stays inside +/-2%; the CRF
table is digit-for-digit unchanged (uncapped CRF never
consulted the seed: its first picture is coded at the
crf value and its anchors seed from measurements); VBR
and the scene-change / two-scene per-second series move
only in their first seconds, all upward. One
expectation changed character: noise at the infeasible
400 kbit/s ceiling (max_qp 51) no longer trips the
clamp counter, because the discards were the startup
overspend leaving the model buffer -- with the seed
fixed the model is never overrun and the infeasibility
shows only as the ceiling binding and a +0.1% rate
error; the ratectl suite pins the new behaviour. What
remains of the noise gap (-0.90 / -0.65 dB) is the
frame-0 GOP amortisation itself: the first picture is
priced as one IDR among 29 inter pictures, and on an
all-cut stream that assumption is wrong in a way no
seed can know at frame 0 -- the second picture onward
is priced as the all-intra stream it is. Seeded
streams (causal and lookahead, CAVLC and CABAC) decode
byte-identical between the in-house decoder and
FFmpeg 8.1.2. The ratectl suite gained a startup block
pinning the new traces (first-picture QP and bytes,
pin duration, settle frame, easy-content first-second
floors), every one of which fails against the pre-fix
encoder.

Slice 34 (2026-12-10) added sub-16x16 P partitions and
multiple reference frames to the encoder and removed the
decoder's two corresponding typed refusals. The config gains
two appended fields: sub_partitions (0/1) enables the partition
tree -- P_L0_16x8, P_L0_8x16, and P_8x8 whose sub_mb_types are
8x8, 8x4, 4x8 and 4x4, each with its own motion vector -- and
max_ref_frames (0 resolves to 1; the bound is 4, against the
encoder's ring of max_ref_frames + 1 reconstruction buffers;
the decoder's DPB already held 16) enables reference selection
per partition (per 8x8 sub-block for P_8x8). With both at their
defaults the encoder output is bit-identical to the pre-slice
encoder in every mode (the feature-off path is the legacy code
path unchanged; a generalised path handles the new syntax and
reduces to it). Motion-vector prediction follows clause
8.4.1.3 per partition, including the 16x8/8x16 single-neighbour
special cases and the same-macroblock / later-macroblock
availability rules for the C neighbour; P_Skip stays a 16x16
single-vector decision. The encoder picks the partition size
by true RD: every candidate size is motion-estimated
(predictor-seeded diamond searches for sub-partitions; the
16x16 winner seeds the rest), planned, and priced with the
exact entropy writer (counting writer; cloned CABAC engine) at
the target QP. Sub-partition splitting inside an 8x8 block is
the one stated simplification: the split is chosen by a
heuristic RD (region SSE plus a syntax estimate) at the
sub-block's single shared reference, and only the size
decision among {16x16, 16x8, 8x16, 8x8} is exact. Multi-ref
search runs the full search on the nearest reference and
predictor-centred searches on older ones; the reference list
is the default most-recent-first order, marking is the
sliding window, and ref_pic_list_reordering stays absent (and
refused by the decoder), as do B pictures, the 8x8 transform
and weighted prediction. Signalling: SPS max_num_ref_frames
and the PPS default active count carry the configured bound;
no per-slice override is written.

Measured on the suite corpus (128x96, 30 frames, fixed QP):
partitions at QP 28 cut the locally-moving content by 21.0%
(CAVLC) / 11.9% (CABAC) and the pan by 2.8% / 1.4%; at QP 36
the figures are 10.0% / 4.7% and 1.2% / -0.8% (the one
regression is QP-chain drift on the content 16x16 already
serves). The RD histogram at QP 28 (CAVLC, per-run totals)
shows the tree in use: locally-moving 54x 16x8, 25x 8x16,
22x 8x8; pan 101 / 93 / 3; crossing blocks 91 / 88 / 36; and
on a designed fine-motion content (sixteen 4x4 cells of one
macroblock translating independently) 14x P_8x8 of which 11
use at least one 4x4 sub-partition. Multi-reference gains
depend on the content's memory: an alternating-texture block
(predicted exactly from two frames back, badly from one) drops
45.7% (CAVLC) / 50.5% (CABAC) in bytes with 96 macroblocks
selecting an older reference; a 16-frame-periodic block gains
2.1% / 6.0% (36 macroblocks); crossing blocks are flat
(+0.1% / -2.9%, 31 / 27 macroblocks). Encode time on the pan
sequence grows ~6.5x with partitions on and ~2.5x again from
one to four references (the RD trials dominate; stated
plainly, this is the encoder's most expensive mode).

Conformance: the expanded x264 matrix -- four contents x
CAVLC/CABAC x ref 1/2/3/4, partitions=all, Main/Baseline, no
B pictures, no 8x8 transform -- decodes byte-identical to
FFmpeg 8.1.2 in all 32 cases, inverting the slice-31 refusal
cases (default partitions, ref=4); the encoder's own streams
match FFmpeg and the in-house decoder three-way over the same
feature matrix (32/32). Three CABAC defects surfaced and were
fixed on the way, all in syntax the earlier slices could not
reach: the mb_type and sub_mb_type binarizations now follow
Tables 9-37/9-38 exactly (16x8 is 011, 8x16 is 010, P_8x8 is
001 with no separate P_8x8ref0 type, sub_mb_type 8x8 is a
single 1 bin), the third mb_type bin sits at ctxIdx 17 when
the second bin is 1 (Table 9-41), ref_idx is plain unary with
first-bin increment A + 2B (9.3.3.1.1.6), and the encoder's
CABAC writer no longer skips the sub-block ref_idx of an
all-reference-0 P_8x8 macroblock (a CAVLC P_8x8ref0 shortcut
that does not exist in CABAC). The new test_h264_partitions
suite (2458 checks) covers config discipline, defaults
bit-identity, the decode-equals-reconstruction matrix, the
histogram and gain bounds, CRF/CBR/AQ/lookahead composition
with the features on, and a truncation sweep plus bit flips
over a partitions-on stream.


Slice 35 (2026-12-10) added B pictures to the H.264 decoder
and encoder and composition time to MP4, in three tested
stages.

The decoder accepts B slices in both entropy modes: the full
Table 7-11 macroblock set (direct, L0/L1/Bi 16x16, the mixed
16x8/8x16 pairs, B_8x8 with Table 7-13 sub-types including
B_Direct_8x8), two reference lists built by the standard's
default POC ordering (including the identical-list swap),
L0/L1/bi-predictive compensation at every partition size, and
both direct modes. Spatial direct is derived once per
macroblock from its A/B/C neighbours with the co-located zero
flag evaluated per 8x8 region; temporal direct scales the
co-located L1[0] motion by POC distance. With
direct_8x8_inference_flag set, an 8x8 direct region reads the
macroblock-corner 4x4 co-located block of its quadrant, not
its own top-left -- getting that wrong is invisible on smooth
content and wrong everywhere else. Deblocking boundary
strength uses the standard's straight-or-swapped list pairing
agreement. POC type 0 is implemented fully (LSB wrap,
frame_num/POC separation); output is presentation order:
streams without B pictures emit immediately exactly as before,
otherwise emission lags by the VUI max_num_reorder_frames
(or the SPS reference count latched at the first B slice, at
most 16) and rin_media_h264_decode_flush() drains the tail,
one picture per call. Still refused typed: reference-list
reordering commands, weighted prediction including implicit
weighted bipred, 8x8 transform, B slices with POC type other
than 0, MMCO 3/4/6, interlaced/FMO, scaling matrices.
Conformance: 12 x264 cases (bframes 2/3, direct spatial/
temporal/auto, CAVLC/CABAC, refs 2-3, full partitions without
8x8 transform, deblocking on, QP 18-36, mid-stream IDR, scene
cut, slower preset) decode byte-identical to FFmpeg 8.1.2,
as does a 200-frame single GOP with a 5-bit POC LSB.
b-pyramid=normal/strict was attempted: reference B pictures
decode and are used, but x264's pyramid P slices carry
ref_pic_list_modification commands, so those streams refuse
typed at that slice, by the stated boundary. The new
test_h264_bframes suite (147 checks) pins two embedded x264
fixtures against FFmpeg CRCs, the emission delay and drain,
orphan-B and truncation behaviour.

The encoder gains an appended max_b_frames (0..3; 0 is
bit-identical everywhere, pinned by pre-slice stream hashes
and every existing suite unmoved). Anchors (I/P) carry B runs
between them; B pictures are never references (no pyramid),
never straddle a scene cut or IDR (preceding pictures drain
as a P-chain first; the IDR interval lands exactly on its
presentation index), and emerge max_b_frames+1 calls after
arrival in steady state, anchors with no added delay. Scene
cuts in B mode are detected on source frames, because the
decision precedes coding. Per macroblock, exact RD trials in
both entropy modes choose among B_Skip, B_Direct_16x16,
16x16 L0/L1/Bi and, with sub_partitions, the 16x8/8x16 pairs
and B_8x8 including direct sub-blocks; direct is emitted
because the encoder derivation mirrors the decoder exactly
(reconstruction == own decode == FFmpeg across the matrix is
the check), and B_Skip only when the derived prediction
zeroes the residual at the running QP. L1 is the following
anchor only; L0 holds the past anchors still in the DPB.
B-on streams signal POC type 0 (8-bit LSB),
max_num_reorder_frames = 1 (without a pyramid only the
following anchor precedes a B picture in decoding order and
follows it in output order), Main profile, and non-reference
B pictures carry the next reference's frame_num. Each emitted
access unit's stats carry last_decode_index and
last_presentation_index (global, 0-based), last_poc and
last_picture_type, which is everything a muxer needs. Rate
control treats B as its own complexity class at inter +2 QP
(never referenced, so distortion does not propagate), with
the GOP average counting every picture; B-on CBR measured
-1.3%..+0.1% on the standard contents, CRF spread across a
cut 1.60 dB vs 1.96 dB without B. Lookahead + B is refused
typed: the planner prices a presentation-order I/P window
with a P proxy, and a correct version needs typed window
records and a bi-predictive calibration. Measured at fixed
QP 28 (B at 30), 128x96: pan -16.7% bytes at b3 (CABAC
-17.2%), scene-change -11.1%, matched-bits +1.18/+0.72 dB;
on mostly-static-with-fast-block and hash-noise content the
anchors' longer prediction distance costs more than B saves
(+3.8%/+4.0%) -- no pyramid and no adaptive B placement is
the stated price, and the suite asserts the win only where
it exists. The B macroblock histogram (4176 macroblocks):
48.4% skip, 8.1% direct, 13.9% L0, 20.5% L1, 9.1%
bi/mixed/direct-sub. test_h264_bencode (191 checks) covers
bit-identity, delay/flush, cuts, POC wrap over a 140-picture
GOP, AQ, determinism, failure atomicity and the RC bars; 9
own streams decode byte-identical in FFmpeg.

MP4 composition time: rin_media_mp4_mux_add_access_unit_cts
takes a per-sample composition offset (CTS - DTS) for
decode-order video; ctts version 0 is written only when some
offset is nonzero, an automatic video edit list removes the
initial shift so presentation starts at 0 aligned with audio,
and fragmented mode carries trun sample composition offsets
(all-zero fragments keep the pre-slice trun byte for byte;
offset-free files are byte-identical to the pre-slice muxer,
verified against it). Negative offsets and samples presenting
before the first sample's CTS are refused typed; the header
documents the caller shift with a worked example (constant
duration, non-pyramid B: shift by exactly one duration). The
demuxer appends composition_offset_ticks to each packet and
now reports MP4 timestamp_ticks as DTS (CTS = DTS + offset,
edit list not applied) -- consumers that treated it as PTS
for ctts files must add the offset; offset-free files and
other containers are unchanged. ctts/trun versions 0 and 1
are read. Evidence: an x264 B stream muxed by this library,
regular and fragmented, probes with exact PTS order in
ffprobe and decodes in FFmpeg byte-identical to the raw
stream; FFmpeg-produced B MP4s demux with offsets matching
ffprobe 48/48. test_mp4_cts: 2277 checks.

`rinmedia_mp4_mux.h` provides an original MP4
(ISO-BMFF) writer for a single H.264 video track, pairing with the
encoders above. MP4 was chosen over Matroska because this library's
reader is table-driven for MP4 (stsz/stts/stsc/stco/stss), so the
writer's output round-trips through `rin_media_container_inspect` /
`rin_media_container_index_packets` unchanged. Access units are
converted from Annex B to AVCC samples (parameter sets move into the
avcC record and are stripped from samples; a `colr` nclc box records
BT.709 colour), samples are appended by the caller to its own media
blob, and `rin_media_mp4_mux_finish()` assembles ftyp + mdat + moov
failure-atomically into a caller-owned span. Scope: one video track,
DTS-order samples with PTS == DTS and caller-supplied durations, at
at most RIN_MEDIA_MP4_MUX_SAMPLE_LIMIT samples per track
(slice 25; the first 256 entries per track live in the caller's
scratch, the rest in grown muxer-owned storage). Composition offsets
arrived in slice 35 (see above); without them the output is
byte-identical to the pre-slice muxer. Fragmented MP4 output is
supported through the separate fragmented mode described below.
Validated on
this host (2026-12-06): a 30-frame 64x64 sequence round-trips
through the library's own inspect/index with exact sizes,
timestamps, and keyframe flags, and ffprobe/ffmpeg 8.1.2 probe and
decode the file with zero errors.

The muxer optionally carries one audio track
(`rin_media_mp4_mux_init_audio` / `rin_media_mp4_mux_add_audio_sample`
/ `rin_media_mp4_mux_finish_av`): interleaved S16LE PCM stored as a
QuickTime `sowt` sample entry, the PCM-in-MP4 form the reference
tools decode losslessly. The audio timescale
is the sample rate, one duration tick is one sample frame per
channel, and a payload whose frame count disagrees with its declared
duration is rejected rather than padded or trimmed. The mdat holds
one chunk per track (video first, then audio); sync is carried by
the per-track timestamps. The demux track report now also surfaces
an MP4 audio entry's sample rate and channel count
(`RinMediaDemuxTrackV1.sample_rate` / `channel_count`). Validated on
this host (2026-12-06): a 30-frame video + 47-sample (48000-frame)
48 kHz stereo file round-trips through inspect/index with exact
per-packet sizes, timestamps, and bit-exact PCM payloads, and
ffprobe/ffmpeg 8.1.2 report both streams (1.000 s each) and decode
the audio bit-exactly.

With the AAC encoder above, the muxer alternatively carries AAC
audio (`rin_media_mp4_mux_init_aac` /
`rin_media_mp4_mux_add_aac_sample`): raw AAC frames in an `mp4a`
sample entry whose `esds` box carries the caller's
AudioSpecificConfig and track bitrate. One sample is one
raw_data_block; its duration is in sample frames per channel (1024
for a full LC frame) and the payload size is independent of it.
Priming compensation (added 2026-12-06): the AAC config's
caller-supplied `priming_samples` (the encoder delay in sample
frames per channel; this library's encoder delays by exactly
1024, but the muxer does not hardcode it) makes the muxer write a
version-0 `edts`/`elst` on the audio track (media_time =
priming_samples, segment duration = the presented track duration
in the movie timescale, rate 1.0) and use presented durations
(media minus priming) in tkhd/mvhd; the demux reader surfaces the
offset as `RinMediaDemuxTrackV1.initial_offset_ticks`. PCM tracks
never get an edit list. Callers that want the presented duration
to equal the source duration should append one flush frame of
silence after the last source frame, as with any priming-carrying
AAC workflow. Validated on this host (2026-12-06): the mux test's
47-frame file with priming 1024 round-trips through inspect/index
(offset 1024 reported, media duration and packets unchanged);
ffprobe reports format duration 1.000000 s (vs 1.002667 s
unprimed) and ffmpeg decoding a silence-then-noise-burst file
presents the burst exactly 1024 samples earlier than the unprimed
file, with the presented length reduced by the priming amount.
Validated on this host (2026-12-06): a 30-frame video + 47-frame
48 kHz stereo AAC file round-trips through inspect/index with
exact per-packet sizes, timestamps, durations, and payloads;
ffprobe reports the audio stream as AAC 48 kHz stereo and ffmpeg
decodes it with zero errors (48.6 dB SNR on the mux test's stepped
tone, one-frame delay accounted).

Fragmented MP4 output (added 2026-12-07): the `init_frag` family
creates a muxer that streams a fragmented MP4 (ISO 14496-12 movie
fragments) through caller write/sync callbacks instead of
assembling the file at finish — `frag_write_header` emits ftyp +
a moov with empty sample tables and `mvex`/`trex` defaults, and
each `frag_write_fragment` call emits one (moof, mdat) pair
carrying the samples buffered since the previous fragment, then
invokes the caller's sync hook once. The mode exists for crash
resilience: at any moment the emitted bytes form a valid
fragmented MP4 ending at the last complete fragment. Fragments
that carry video must start with a keyframe (enforced at add time
by the muxer's standing first-sample rule, applied per fragment,
and re-checked at fragment write); `tfdt` bases are the running
per-track duration sums, so decode times are continuous across
fragments; `trun` entries carry explicit durations, sizes and
sync flags with moof-relative data offsets. AAC priming uses the
same `elst` mechanism as the regular mode, with the segment
duration written as 0xFFFFFFFF (the presented duration is unknown
while the recording is open); the demuxer reports the same
`initial_offset_ticks`. The muxer itself performs no I/O and no
fsync: durability is exactly what the caller's callbacks provide.
The regular API and its outputs are unchanged (the existing mux
test suite passes byte-identically). Validated on this host
(2026-12-07): a 30-frame video + 47-frame AAC file in 3 fragments
is parsed box-by-box in the test (mfhd sequence, tfdt bases, trun
offsets landing on the exact payload bytes); ffprobe reports
h264 1.000000 s / AAC 1.002667 s and ffmpeg decodes all 30 frames
and the priming-compensated audio (47104 of 48128 samples
presented) with zero errors.

Fragmented MP4 reading (added 2026-12-07): the demuxer opens
fragmented files through the same public API — inspect reports
the moov tracks with durations accumulated from the fragments
(decode ends, matching mdhd semantics), and packet indexing
walks moof/trun fragments honouring tfdt bases, per-sample
trun fields, tfhd defaults and trex defaults, including
composition offsets. A file truncated mid-fragment — the crash
case — opens and yields exactly the complete fragments'
packets; the packet stream simply ends (the API has no separate
truncation flag). Structurally malformed fragments (sequence
gaps, zero/unresolved sample sizes or durations, overlapping or
backwards data ranges, extents inside the moof) fail the call
with a typed error. The new
`rin_media_container_index_packets_from` pages the packet index
in table-sized windows with a reported total: for fragmented
files the walk is a true streaming walk with no total packet
limit, while every other container keeps its whole-file bound
(the window slices its indexed table), and the plain
`rin_media_container_index_packets` keeps its contract,
refusing a fragmented stream whose total exceeds the table.
Validated on this host (2026-12-07): the mux test's fragmented
file demuxes packet-for-packet identically to the same content
as a regular MP4; truncation at fragment boundaries and
mid-fragment yields exactly the complete fragments (26/52 of 77
packets); a 200-iteration byte-flip sweep over the fragment
region produces only typed results (ASan/UBSan clean); and
FFmpeg-produced fragmented files (a `-movflags
frag_keyframe+empty_moov+default_base_moof` remux of this
library's own A/V file, a libx264 encode, and a 517-packet 5 s
libx264 stream paged in windows) demux with payloads identical
to the regular-MP4 demux of the same content — video timing
exact, audio timing exact up to the constant start shift
FFmpeg's fragmented muxer folds into the first audio sample's
duration for its own encodes (measured +446 ticks at 44.1 kHz),
which is a property of those files, not of the reader.

An original AAC-LC decoder (`rinmedia_aac_decode.h`, added
2026-12-07) completes the pair: raw_data_block and ADTS input,
SCE/CPE/LFE elements, PCE-defined channel layouts, section and
scalefactor data, spectral data for Huffman books 1-11 (sign bits
and the book-11 escape), pulse data, TNS all-pole synthesis
(region clamped by max_sfb and by the per-rate TNS band limit),
MS and intensity stereo, PNS (deterministic per-access-unit
seeded realisation; the standard leaves the noise sequence
implementation-defined), and sine/KBD IMDCT synthesis with
overlap-add across every window-sequence transition -- the
transmitted window shape governs the frame's right half and the
next frame's left half. CCE, gain control, predictor data,
non-LC object types and explicit sample rates are refused with a
typed UNSUPPORTED; the header documents the subset and the
error-recovery rule (a failed frame poisons exactly one frame of
overlap history). Measured on this host (2026-12-07) against the
FFmpeg 8.1.2 reference decoder, sample SNR of this decoder vs
the reference on this library's own encoder output: silence,
clicks and the -60 dBFS stream bit-identical; sine 1 kHz
110.1 dB, stereo pair 110.7 dB, sweep 110.4 dB, full-scale
111.8 dB, 44.1 kHz mono 112.0 dB; the dense anti-phase pattern
92.5 dB at 128 kbit/s per channel and bit-identical with the
tools forced individually. Self-consistency (this decoder vs the
encoder's source, one-frame delay accounted) reproduces the
encoder's reference-decoder fidelity table exactly: sine
51.5 dB, stereo pair 52.3 dB, sweep 55.3 dB, full-scale 54.2 dB,
44.1 kHz mono 50.8 dB, clicks 28.0 dB, -60 dBFS 31.3 dB
relative. External reference-encoder streams: a 5.1 stream
decodes on all six channels (silent channels bit-identical; the
content channels carry the source's PNS/intensity load); stereo
streams at 40-128 kbit/s land at 52-71 dB overall, bounded by
their PNS frames (per-frame ceilings match the noise-band energy
fraction; one PNS-heavy frame measured 71.7 dB against a 71.9 dB
ceiling) and by a steady-state KBD plateau of 86-88 dB on dense
spectra (a sparse reference-encoded tone reaches 96.7 dB; the
plateau is attributed to the reference's float32 IMDCT rounding
-- the recovered effective window matches this decoder's to
~1e-5). Known limitation: intensity stereo as the reference
encoder applies it to uncorrelated noise bands at low bitrate
does not follow the implemented phase rule (nor any
sign/MS-participation variant tried); the affected stream class
measures ~5 dB sample SNR in the right channel while correlated
content (dual-mono, anti-phase and scaled pairs, tonal
intensity) matches at 96+ dB. The decoder's test suite covers
encode->decode round-trips over the harness signal classes,
bit-level PCE and 5.1 layout assembly, ADTS equivalence,
determinism and flush/recovery behaviour, and a truncation /
bit-flip / garbage robustness sweep; the whole suite is clean
under ASan/UBSan.

The legacy `rinwav.h` S16 reader sign-extends 24-bit PCM before its bounded
8-bit downshift and rejects non-finite IEEE float samples before conversion;
the latter clears the requested output span and leaves the read position
unchanged on failure. IMA-ADPCM blocks are decoded into interleaved stereo
frames and retain bounded in-block state across partial reads instead of
discarding the unread suffix.

The EBML demux accepts unknown-size only for the bounded Segment/Cluster
masters used by the packet path. TrackEntry, Info, Timecode, and SimpleBlock
elements must carry a finite size; an unknown-size leaf is rejected before
metadata or packet output is published.
The top-level WebM/Matroska inspect consumes exactly one Segment and rejects
trailing bytes or a second Segment instead of silently ignoring them.
TrackNumber values above `UINT32_MAX` are also rejected instead of being
truncated into a colliding public track ID.
Duplicate MP4 `track_ID` and WebM/Matroska `TrackNumber` values are rejected
before a colliding track table is published.

WebM/Matroska track metadata inherits the validated Segment `TimecodeScale`
(default 1,000,000) into each public track's `time_scale`; no guessed track
duration is published when the bounded input does not provide one.
The scale is a positive 1- to 4-byte EBML integer and repeated Info scale
elements are rejected rather than silently last-wins.
When an Info `Duration` element is present, its IEEE-754 value must be a
non-negative finite 32-bit or 64-bit value; NaN and infinity are rejected
before metadata is published.
