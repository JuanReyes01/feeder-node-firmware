/* Reads batch: decides when a set of raw tag reads is ready to become one
 * READS (0x06) uplink frame -- not whether it should be sent (that is
 * apps/reader/main.c, over send_station_frame()) and not how it looks on
 * the wire (that is components/station_proto's station_encode_reads()).
 * This file only ever owns the buffer and the flush rule, the same split
 * pending_capture.h draws between "is this fire resolved yet" and what
 * apps/reader/main.c does once it is.
 *
 * Why this exists at all: docs/design.md 3.2's 2026-09-26 amendment reverses
 * this codebase's own earlier plan to collapse reads into visits on the
 * node. "The node reports every read" now means every read reaches the
 * uplink, not only the ones that match the (hardcoded) target list and
 * fire -- see this component's own test file for the direct regression
 * test against that gap. But a feeding animal produces dozens of reads in
 * seconds, and messages.md's own reasoning is blunt about the cost of one
 * frame per read: a 9-byte link_frame header spent on 11 bytes of content.
 * A batch spends that header once on up to 17. Batching is transport, not
 * interpretation -- every read keeps its own tag and its own epoch inside
 * the batch; nothing here computes a visit, a duration, or a count of
 * anything. That computation belongs to the analysis application, on data
 * this component never touches.
 *
 * Pure state on a caller-supplied clock -- no GPIO, no radio, no ESP-IDF,
 * no malloc -- host-tested the same way as pending_capture and
 * peer_liveness. Microseconds throughout, the same unit apps/reader/main.c
 * already uses for tag_seen_us and every other timing decision on this
 * path -- see pending_capture.h's own header comment for why that, not
 * milliseconds, is the right domain here.
 *
 * ---- The flush rule, in full -----------------------------------------------
 *
 * messages.md: "Flush on 17 reads or 3 seconds, whichever comes first, and
 * also whenever clock_trusted would change mid-batch, so the flag always
 * describes every read it covers." Three separate triggers, and this file
 * gives each one a distinct, observable outcome through reads_batch_add()'s
 * return value and reads_batch_poll_timeout():
 *
 *   - COUNT: the read that reaches READS_BATCH_MAX_READS is stored, and the
 *     batch -- now including that read -- is reported ready to flush. The
 *     read that filled the batch to its cap belongs under the same
 *     clock_trusted flag as everything already in it (nothing about this
 *     trigger implies a trust disagreement), so there is no reason to hold
 *     it back for a fresh batch.
 *
 *   - TIMER: reads_batch_poll_timeout(), polled once per main-loop pass the
 *     same way pending_capture_poll_timeout() and
 *     check_release_liveness()'s own peer_liveness_is_alive() already are,
 *     reports the batch due once READS_BATCH_WINDOW_US has elapsed since it
 *     opened -- since the FIRST read added to it, not the most recent one.
 *     This is what closes the case a count- or trust-triggered flush cannot:
 *     a single stray read, then silence. Without a poll, that one read would
 *     sit in the batch forever, waiting for a 17th read or a trust change
 *     that may never come.
 *
 *   - TRUST CHANGE: unlike the other two, this trigger REJECTS the read that
 *     revealed the conflict rather than storing it. Storing it would mean
 *     the batch's single clock_trusted byte no longer honestly describes
 *     every read inside it -- the exact defect this whole flag exists to
 *     prevent (see station_reads_t's own doc comment on why clock_trusted
 *     cannot be inferred from any entry's epoch instead). The caller's
 *     required response is: harvest the batch as it stands (still holding
 *     only reads that agree with its own flag), reads_batch_clear() it, and
 *     call reads_batch_add() again with the same read -- which now succeeds,
 *     since an empty batch has no flag yet to disagree with. See
 *     reads_batch_add_result_t's own doc comment for the exact contract.
 *
 * ---- Three edges worth naming explicitly -----------------------------------
 *
 *   - A batch reaching 17 reads at the same instant the 3-second timer would
 *     also have expired: not a real race in this firmware. add() and
 *     poll_timeout() are two separate calls from one single-threaded loop
 *     (apps/reader/main.c has exactly one task driving both the tag-read
 *     path and the once-per-pass checks), so there is no instant where both
 *     literally run at once. Whichever the caller's code happens to reach
 *     first decides the outcome, and it cannot matter which: a COUNT flush
 *     clears the batch (count back to 0) before poll_timeout() is ever
 *     called on it again, so a timer that "also" expired at that exact
 *     now_us simply finds nothing left to flush a second time. See
 *     test_a_count_flush_and_an_expired_timer_at_the_same_instant_do_not_
 *     double_flush.
 *
 *   - A read arriving while the previous batch's frame is still being sent:
 *     also not a real race here, for the same single-task reason. The
 *     caller is expected to harvest and reads_batch_clear() a flushed batch
 *     -- including the synchronous UART write that puts it on the wire --
 *     before the next byte of the next read is even parsed off the RFID
 *     module's UART. There is no window where a read could be added to a
 *     batch that is simultaneously being encoded and sent; the two never
 *     overlap because nothing in this firmware runs them concurrently.
 *
 *   - A reboot with a partly-filled batch: this struct lives in RAM only,
 *     same as pending_capture_t and peer_liveness_t -- reads_batch_init()
 *     always yields an empty batch regardless of what memory held before
 *     (see this component's own init test, "even over stale memory"). The
 *     reads already inside that lost batch are NOT lost from the record:
 *     sd_record_append() writes and fsync's every read independently and
 *     immediately, strictly before this component is ever consulted (see
 *     this file's own header note on why the two paths do not share
 *     state), so a card collected later still holds them. What is lost is
 *     only the pending TRANSMISSION of that batch -- the station never
 *     receives those specific reads over the uplink and has no way to know
 *     they briefly existed in RAM. This is accepted, not solved, here, the
 *     same conservative choice pending_capture.h documents for its own
 *     "board rebooting mid-flight" case: understating what the station has
 *     seen, never overstating it, and the SD card remains the honest,
 *     complete record for whoever eventually collects it.
 */
#ifndef READS_BATCH_H
#define READS_BATCH_H

#include <stdbool.h>
#include <stdint.h>

/* messages.md: READS carries `tag[7]`, the same width every other tag on
 * this wire uses (STATION_TAG_BYTES, RFID_TAG_BYTES, PENDING_CAPTURE_TAG_
 * BYTES, SD_RECORD_TAG_BYTES). Not #include'd from any of those components
 * -- this file does not otherwise depend on rfid_frame, station_proto,
 * pending_capture or sd_record, and a bare width is one line, not a new
 * component dependency -- the same reasoning pending_capture.h's own header
 * comment gives for its own copy of this same number. */
#define READS_BATCH_TAG_BYTES 7

/* messages.md: "Flush on 17 reads ... whichever comes first". Also the
 * largest count station_proto's STATION_READS_MAX_COUNT will ever be asked
 * to encode -- see that component's own doc comment for the 200-byte-frame
 * arithmetic this number was chosen to fit. */
#define READS_BATCH_MAX_READS 17

/* messages.md: "Flush on 17 reads or 3 seconds, whichever comes first".
 * Microseconds, matching this whole file's own timing domain (see the
 * header comment above). */
#define READS_BATCH_WINDOW_US ((int64_t)3 * 1000 * 1000)

typedef struct {
    uint8_t  tag[READS_BATCH_TAG_BYTES];
    uint32_t epoch;
} reads_batch_entry_t;

/* Caller-owned, no malloc: one instance per reader (this firmware only ever
 * has one station uplink in flight at a time). Fields are read directly by
 * the caller once a flush is signalled -- count, clock_trusted and entries
 * are what apps/reader/main.c hands to station_encode_reads() -- the same
 * "the struct itself is the reading" style station_node_state_t's own
 * `state` field already uses in this codebase, rather than a getter per
 * field. Valid to read at any time; only meaningful (count > 0) once at
 * least one read has been added since init() or the last reads_batch_clear(). */
typedef struct {
    reads_batch_entry_t entries[READS_BATCH_MAX_READS];
    uint8_t  count;         /* 0: nothing open. Also the number of valid
                              * entries[] slots. */
    bool     clock_trusted; /* the open batch's one trust flag; meaningless
                              * while count == 0 */
    int64_t  opened_at_us;  /* now_us of the add() that started this batch
                              * (i.e. entries[0]); meaningless while
                              * count == 0 */
} reads_batch_t;

void reads_batch_init(reads_batch_t *b);

typedef enum {
    /* The read was stored. The batch is still open (count < MAX_READS) and
     * nothing needs to happen yet. */
    READS_BATCH_ADDED = 0,
    /* The read was stored, and doing so brought count to READS_BATCH_MAX_
     * READS. The batch -- including this read -- must be harvested (count,
     * clock_trusted, entries) and reads_batch_clear()'d now. */
    READS_BATCH_FLUSH_COUNT,
    /* The read was NOT stored: its clock_trusted disagrees with the flag
     * already open on this batch, and storing it would make that flag
     * describe a read it does not actually cover -- see this file's header
     * comment for the full argument. The EXISTING batch (unchanged by this
     * call) must be harvested and reads_batch_clear()'d, and then this same
     * read handed to reads_batch_add() again -- it will succeed against the
     * now-empty batch, whatever its own clock_trusted is. */
    READS_BATCH_REJECTED_TRUST_CHANGE,
} reads_batch_add_result_t;

/* Adds one read. See reads_batch_add_result_t above for what each return
 * value requires of the caller. now_us is the same clock domain as every
 * other caller-supplied timestamp in this file (esp_timer_get_time() in
 * apps/reader/main.c) -- typically tag_seen_us, the same instant
 * sd_record_append() and the fire-gate check already use for this read.
 *
 * Defensively refuses (reporting FLUSH_COUNT again, storing nothing) when
 * called again on an already-full batch that the caller has not yet
 * reads_batch_clear()'d -- a caller bug this component's own fixed-size
 * entries[] array cannot otherwise survive without silently corrupting its
 * own count/clock_trusted/opened_at_us fields. See this component's test
 * file for the exact corruption this guard closes. */
reads_batch_add_result_t reads_batch_add(reads_batch_t *b,
                                          const uint8_t tag[READS_BATCH_TAG_BYTES],
                                          uint32_t epoch, bool clock_trusted, int64_t now_us);

/* Polled once per loop pass, the same "ask on every pass, act on true" shape
 * as pending_capture_poll_timeout() and peer_liveness_is_alive(). Returns
 * true once READS_BATCH_WINDOW_US has elapsed since the batch currently
 * open (count > 0) was started -- always false while count == 0, the same
 * "nothing to be due yet" guard peer_liveness_is_alive() applies to a peer
 * never contacted.
 *
 * Deliberately does NOT clear the batch itself, unlike
 * pending_capture_poll_timeout()'s self-resetting one-shot contract: that
 * component only ever needs to hand back a single tag field, which stays
 * valid regardless of its own state flip. This component's "payload" is the
 * whole entries[] array plus count and clock_trusted together, and the
 * caller needs all three still intact to build a station_reads_t and call
 * station_encode_reads() -- clearing count here, before the caller has read
 * it, would erase the very count the caller is about to harvest. The caller
 * is expected to reads_batch_clear() immediately after acting on a true
 * return, in the same scope, before anything else touches b -- and until it
 * does, calling this again with a now_us past the window keeps returning
 * true, which is correct: the batch really is still due until cleared. */
bool reads_batch_poll_timeout(reads_batch_t *b, int64_t now_us);

/* Resets the batch to empty (count = 0) after its contents have been
 * harvested -- by station_encode_reads() and send_station_frame(), or (on
 * a READS_BATCH_REJECTED_TRUST_CHANGE) by whatever the caller does with a
 * flush the trust change forced. Safe to call on an already-empty batch. */
void reads_batch_clear(reads_batch_t *b);

#endif /* READS_BATCH_H */
