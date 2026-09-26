/* See reads_batch.h for the contract this implements. */
#include "reads_batch.h"

#include <string.h>

void reads_batch_init(reads_batch_t *b)
{
    memset(b, 0, sizeof(*b));
    /* count = 0 (from the memset above) is the only field that actually
     * matters here: clock_trusted and opened_at_us are documented as
     * meaningless while count == 0, and entries[] is only ever read up to
     * count entries. Zeroing all of it anyway is simplicity, not a second
     * requirement -- the same "memset is fine, only the meaningful field is
     * contractual" style trap_cycle_init() uses for its own struct. */
}

reads_batch_add_result_t reads_batch_add(reads_batch_t *b,
                                          const uint8_t tag[READS_BATCH_TAG_BYTES],
                                          uint32_t epoch, bool clock_trusted, int64_t now_us)
{
    if (b->count >= READS_BATCH_MAX_READS) {
        /* Defensive, not expected in practice: the documented contract
         * (reads_batch_add_result_t's own doc comment) is that the caller
         * reads_batch_clear()s immediately on a FLUSH_COUNT return, before
         * calling add() again -- apps/reader/main.c's send_reads() always
         * does. But entries[] is a fixed READS_BATCH_MAX_READS-element
         * array and b->count is the very index the write below would use;
         * without this guard, a caller that violates that contract (calls
         * add() again on an already-full, uncleared batch) would write to
         * entries[READS_BATCH_MAX_READS] -- one past the array's last valid
         * slot. That does not reliably crash: it silently overwrites
         * whatever sits next in this struct's own memory (count,
         * clock_trusted, opened_at_us), which is a worse failure than a
         * crash precisely because nothing announces it -- see this
         * component's own test for the exact corruption this produces
         * (count wrapping to 0 through an unrelated field's own ++, not
         * through anything resembling a bounds violation) when this guard
         * is removed. Refusing here, and reporting FLUSH_COUNT again
         * without storing anything or reading clock_trusted, keeps that
         * impossible regardless of caller discipline. */
        return READS_BATCH_FLUSH_COUNT;
    }

    if (b->count > 0 && b->clock_trusted != clock_trusted) {
        /* The flag already open on this batch would stop describing every
         * read inside it -- see reads_batch_add_result_t's own doc comment.
         * Nothing is stored; the caller must flush what is already here
         * first. */
        return READS_BATCH_REJECTED_TRUST_CHANGE;
    }

    if (b->count == 0) {
        /* Opening a fresh batch: this read's own clock_trusted and now_us
         * become the batch's flag and its flush-timer origin. */
        b->clock_trusted = clock_trusted;
        b->opened_at_us = now_us;
    }

    memcpy(b->entries[b->count].tag, tag, READS_BATCH_TAG_BYTES);
    b->entries[b->count].epoch = epoch;
    b->count++;

    if (b->count >= READS_BATCH_MAX_READS) {
        return READS_BATCH_FLUSH_COUNT;
    }
    return READS_BATCH_ADDED;
}

bool reads_batch_poll_timeout(reads_batch_t *b, int64_t now_us)
{
    if (b->count == 0) {
        return false;
    }
    return (now_us - b->opened_at_us) >= READS_BATCH_WINDOW_US;
}

void reads_batch_clear(reads_batch_t *b)
{
    b->count = 0;
    /* clock_trusted and opened_at_us are left as-is: both are documented as
     * meaningless while count == 0, and the next reads_batch_add() call
     * that opens a fresh batch overwrites both unconditionally before
     * either is read again. */
}
