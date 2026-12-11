/* The raw per-read record the trap keeps on its own SD card.
 *
 * docs/design.md 3.3: "the radio carries events, never raw readings ... the
 * raw record stays on the SD card, which remains the source of truth." Every
 * tag the RFID module reports gets one line here -- not only target matches,
 * and not collapsed into a visit the way the station-facing summary will be
 * (that collapsing is a later piece; see apps/reader/main.c's header
 * comment). This is the file that is still true when the radio is not.
 *
 * CSV, three columns: `tag,timestamp_utc,clock_trusted`. Argued in full where
 * this header is used (apps/reader/main.c), briefly here:
 *   - CSV because the station already exports CSV and a biologist can open
 *     this file with nothing more than a spreadsheet.
 *   - tag as 14 uppercase hex characters, matching this codebase's own
 *     log_tag() rendering, so the same physical tag reads identically
 *     wherever it is printed.
 *   - timestamp_utc, not epoch_utc: this column used to hold a raw Unix
 *     epoch, which is unreadable to the person who actually opens this file
 *     -- a biologist, months later, with a spreadsheet -- and does not sort
 *     any more usefully than the ISO-8601 string below does. It now holds
 *     ISO-8601 with an explicit trailing 'Z' ("2026-09-26T01:47:56Z"):
 *     readable immediately, sorts lexicographically in the same order it
 *     sorts chronologically (which a slash-separated or locale-dependent
 *     format would not), and the 'Z' makes "this is UTC, not somebody's
 *     local clock" a property of the value itself rather than something the
 *     reader has to already know. Converting to local time is analysis'
 *     job, not this record's -- this file stays in the one zone that never
 *     needs a `pip install` to be applied honestly.
 *   - The column is renamed, not merely reformatted, precisely so a reader
 *     of the header can tell at a glance that this file no longer holds a
 *     raw epoch -- an old parser hard-coded to a numeric epoch_utc column
 *     will visibly fail to find that name rather than silently misreading
 *     an ISO-8601 string as if it were still a number.
 *   - timestamp_utc and clock_trusted as two separate columns, deliberately
 *     not one: folding "is this timestamp real" into the timestamp's own
 *     value is exactly docs/pending.md's named defect -- "a default
 *     standing in for a fact the system does not have" -- wearing a new hat.
 *     An untrusted read now gets an EMPTY timestamp_utc field, not a
 *     rendered date of any kind: writing "1970-01-01T00:00:00Z" for a read
 *     with no clock would be the exact same defect (0 rendered as a
 *     plausible-looking date) carried into the new format. An empty cell is
 *     the honest rendering of "this happened, and nobody knows when". A
 *     reader of this file six months from now must be able to tell "no clock
 *     yet" apart from "the clock said 1970-01-01" without guessing, and a
 *     column whose only job is that answer is what makes the distinction
 *     impossible to miss.
 *   - The header row is fixed and stable: this file is appended to across
 *     reboots, and a mid-file header change would leave whoever parses it
 *     unable to tell which rows use which column meaning without also
 *     scanning every line for a second header. What happens to a card
 *     already holding old-format (`epoch_utc`) rows is apps/reader/main.c's
 *     decision, not this format's -- see that file's own comment on
 *     SD_RECORD_PATH.
 *   - One more column (a decimal BIOMARK/FDX-B rendering) is a deliberately
 *     open, not yet added, fourth field -- see this header's own note on
 *     SD_RECORD_LINE_MAX for how this format leaves room for it.
 *
 * The ISO-8601 rendering reuses components/pcf8523's own
 * pcf8523_epoch_to_civil() for the epoch-to-calendar arithmetic (added to
 * that component for exactly this) rather than a second date algorithm --
 * two date conversions in one firmware would be two chances to be wrong in
 * two different ways. This file only turns the resulting calendar fields
 * into text.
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
#define SD_RECORD_HEADER "tag,timestamp_utc,clock_trusted\n"

/* Every byte this format can produce, with room to spare: 14 hex characters
 * (7 tag bytes) + ',' + a fixed 20-character ISO-8601 timestamp
 * ("YYYY-MM-DDTHH:MM:SSZ" -- always exactly this width for any epoch a
 * uint32_t can hold, 1970-01-01 through 2106-02-07, see
 * pcf8523_epoch_to_civil()'s own comment) + ',' + 1 trust digit + '\n' + NUL
 * = 39 bytes at the absolute worst case
 * (test_the_worst_case_line_fits_exactly_in_sd_record_line_max proves this
 * exact bound; an untrusted read's empty timestamp field is always shorter,
 * never the worst case), rounded up rather than shaved to the byte -- the
 * same style FAULT_DETAIL_MAX uses in apps/reader/main.c. The 3 bytes of
 * slack are exactly enough for one more single-character column (",X") to
 * arrive later without shrinking this margin to zero -- not a promise that a
 * wider future column (e.g. a decimal BIOMARK/FDX-B rendering, deliberately
 * not added by this change -- see this component's CMakeLists.txt-adjacent
 * header comment) fits for free. */
#define SD_RECORD_LINE_MAX 42

/* Formats one raw tag read as a single CSV line, "tag,timestamp_utc,
 * clock_trusted\n". out must be at least SD_RECORD_LINE_MAX bytes for any
 * input this format can produce; a smaller out_len is accepted whenever this
 * particular line happens to fit (see the exact-fit test in
 * test_sd_record.c), the same "the caller may pass a tighter bound, sized
 * for what it actually needs" contract cobs_encode() already uses.
 *
 * epoch_utc is rendered as ISO-8601 UTC ("YYYY-MM-DDTHH:MM:SSZ") only when
 * clock_trusted is true. Whenever clock_trusted is false, the timestamp
 * field is written EMPTY regardless of what epoch_utc was passed in -- a
 * read taken while the node's clock is unset must never carry a
 * plausible-looking timestamp, rendered or raw; see this header's own
 * comment for the defect that guards against. clock_trusted is written as
 * its own '1' or '0' column, never folded into the timestamp's presence or
 * absence.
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
