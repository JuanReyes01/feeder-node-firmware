/* COBS (Consistent Overhead Byte Stuffing) framing for the byte stream a
 * USB-serial link delivers.
 *
 * link_frame.h's wire frame has no delimiter and no checksum: fine over
 * ESP-NOW, which hands the receiver a whole packet, but not over USB-CDC,
 * which hands the OS an unbounded byte stream with no packet boundaries.
 * COBS removes every 0x00 byte from an encoded block, so a single 0x00 can
 * serve as an unambiguous frame delimiter -- and, the reason it is used
 * here rather than a simpler escaping scheme, a reader that loses
 * synchronisation to a corrupted or truncated block can always recover by
 * scanning forward to the next 0x00 without needing to understand the
 * bytes in between.
 *
 * This is the C twin of the station's
 * feeder_station.domain.serial_framing -- the two must agree on every
 * byte, so match that module before changing this one.
 *
 * Two independent things live here, exactly as the Python module splits
 * them:
 *
 *   - cobs_encode / cobs_decode: the block codec. It operates on one
 *     already-delimited block -- the caller appends the wire delimiter
 *     (one 0x00) after cobs_encode's output, and strips it before handing
 *     a block to cobs_decode.
 *   - cobs_stream_t / cobs_stream_feed: the byte-in/frame-out state
 *     machine, the C equivalent of the Python side's FrameStream.
 *
 * COBS proves the framing is intact; it is not a checksum. A corrupted
 * block that still happens to satisfy COBS's own length-code bookkeeping
 * decodes without complaint.
 *
 * Plain C, no ESP-IDF, no malloc: this runs and is tested on the host, the
 * same as rfid_frame and link_frame.
 */
#ifndef COBS_H
#define COBS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "link_frame.h"

#define COBS_DELIMITER 0x00

/* The largest raw frame link_frame.h can ever produce: a 9-byte header plus
 * a 200-byte payload. COBS adds at most one overhead byte per 254 bytes of
 * input, so an encoded block carrying a frame this size never needs more
 * than one byte over COBS_MAX_FRAME_BYTES. Derived from link_frame.h, not
 * hardcoded -- a constant that has to match another file by hand is exactly
 * the kind of thing that silently drifts. */
#define COBS_MAX_FRAME_BYTES (LINK_HEADER_BYTES + LINK_PAYLOAD_MAX)
#define COBS_MAX_ENCODED_BLOCK_BYTES \
    (COBS_MAX_FRAME_BYTES + (COBS_MAX_FRAME_BYTES / 0xFE) + 1)

/* Encodes data into a COBS block containing no 0x00 byte, writing at most
 * out_cap bytes into out. Returns the number of bytes written, or 0 if the
 * block does not fit out_cap. The caller appends the wire delimiter after
 * this; COBS only guarantees the block's own bytes never collide with it. */
size_t cobs_encode(const uint8_t *data, size_t len, uint8_t *out, size_t out_cap);

/* Decodes one COBS block back into its original bytes, writing at most
 * out_cap bytes into out and the decoded length into *out_len. Returns
 * false when a length code claims more bytes than remain, is itself 0x00,
 * or the decoded output does not fit out_cap -- any of which means data is
 * not well-formed COBS output, whether from corruption or from being
 * handed a block fragment. */
bool cobs_decode(const uint8_t *data, size_t len, uint8_t *out, size_t out_cap, size_t *out_len);

/* Byte-in/frame-out state machine: turns an unbounded, arbitrarily-chunked
 * stream into decoded frames. Sized for exactly one block at
 * COBS_MAX_ENCODED_BLOCK_BYTES -- the same fixed-buffer-in-a-caller-owned-
 * struct shape rfid_frame_parser_t already uses. */
typedef struct {
    uint8_t buf[COBS_MAX_ENCODED_BLOCK_BYTES];
    size_t len;
    bool discarding;
    size_t decode_errors;
} cobs_stream_t;

void cobs_stream_init(cobs_stream_t *stream);

/* Feeds one received byte. Returns true exactly once per well-formed
 * frame, with the decoded bytes copied into frame_out (caller-owned, must
 * hold at least COBS_MAX_FRAME_BYTES bytes) and the length in *frame_len.
 *
 * The invariant this holds, and the entire reason COBS is used instead of
 * a plain length-prefixed frame: a block that fails -- corrupted,
 * truncated, or grown past COBS_MAX_ENCODED_BLOCK_BYTES without a
 * delimiter ever arriving -- is dropped and counted in
 * stream->decode_errors, never surfaced as an error, and never prevents
 * the next delimiter-bounded block from decoding correctly. A bare
 * delimiter (two 0x00 in a row) is inter-frame padding, not an error. */
bool cobs_stream_feed(cobs_stream_t *stream, uint8_t byte,
                      uint8_t *frame_out, size_t frame_out_cap, size_t *frame_len);

#endif /* COBS_H */
