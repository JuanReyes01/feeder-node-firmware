/* The raw per-read record device 1 keeps on its own SD card.
 *
 * docs/design.md 3.3: "the radio carries events, never raw readings ... the
 * raw record stays on the SD card, which remains the source of truth." Every
 * tag the RFID module reports gets one line here -- not only target matches,
 * and not collapsed into a visit the way the station-facing summary will be
 * (that collapsing is a later piece; see apps/reader/main.c's header
 * comment). This is the file that is still true when the radio is not.
 *
 * CSV, three columns: `tag,epoch_utc,clock_trusted`. Argued in full where
 * this header is used (apps/reader/main.c), briefly here:
 *   - CSV because the station already exports CSV and a biologist can open
 *     this file with nothing more than a spreadsheet.
 *   - tag as 14 uppercase hex characters, matching this codebase's own
 *     log_tag() rendering, so the same physical tag reads identically
 *     wherever it is printed.
 *   - epoch_utc and clock_trusted as two separate columns, deliberately not
 *     one: folding "is this timestamp real" into the epoch's own value (0
 *     meaning "unset", any other value meaning "trust it") is exactly
 *     docs/pending.md's named defect -- "a default standing in for a fact
 *     the system does not have" -- wearing a new hat. A reader of this file
 *     six months from now must be able to tell "no clock yet" apart from
 *     "the clock said 1970-01-01" without guessing, and a column whose only
 *     job is that answer is what makes the distinction impossible to miss.
 *
 * Pure C, no ESP-IDF, no filesystem: this is the format only. Whatever
 * mounts the card, opens the file and calls fwrite() is apps/reader/main.c's
 * job, same split as components/pcf8523's BCD arithmetic versus its own
 * I2C half -- that component's own header comment explains why.
 */
#ifndef SD_RECORD_H
#define SD_RECORD_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SD_RECORD_TAG_BYTES 7

/* The CSV header line, written once when the file is created and never
 * again -- see apps/reader/main.c's comment on why this is a single
 * ever-growing file rather than one per day. Includes the trailing newline. */
#define SD_RECORD_HEADER "tag,epoch_utc,clock_trusted\n"

/* Every byte this format can produce, with room to spare: 14 hex characters
 * (7 tag bytes) + ',' + up to 10 digits (a uint32_t epoch) + ',' + 1 trust
 * digit + '\n' + NUL = 29 bytes at the absolute worst case
 * (test_the_worst_case_line_fits_exactly_in_sd_record_line_max proves this
 * exact bound), rounded up rather than shaved to the byte -- the same style
 * FAULT_DETAIL_MAX uses in apps/reader/main.c. */
#define SD_RECORD_LINE_MAX 32

/* Formats one raw tag read as a single CSV line, "tag,epoch_utc,
 * clock_trusted\n". out must be at least SD_RECORD_LINE_MAX bytes for any
 * input this format can produce; a smaller out_len is accepted whenever this
 * particular line happens to fit (see the exact-fit test in
 * test_sd_record.c), the same "the caller may pass a tighter bound, sized
 * for what it actually needs" contract cobs_encode() already uses.
 *
 * epoch_utc is written as-is only when clock_trusted is true. Whenever
 * clock_trusted is false, the line reports epoch_utc as 0 regardless of
 * what was passed in -- a read taken while the node's clock is unset must
 * never carry a plausible-looking timestamp; see this header's own comment
 * for the defect that guards against. clock_trusted is written as its own
 * '1' or '0' column, never folded into the epoch's value.
 *
 * Returns the number of characters written, excluding the NUL terminator,
 * or 0 if out_len is too small to hold this line and its NUL -- the same
 * "too small, fail outright rather than truncate silently" contract
 * link_frame_encode() and station_encode_heartbeat() already use elsewhere
 * in this codebase. *out's content is unspecified on that path. */
size_t sd_record_format_line(const uint8_t tag[SD_RECORD_TAG_BYTES], uint32_t epoch_utc,
                              bool clock_trusted, char *out, size_t out_len);

#ifdef __cplusplus
}
#endif

#endif /* SD_RECORD_H */
