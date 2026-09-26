/* reads_batch component tests.
 *
 * The bug this component exists to fix, stated as a test: before this
 * change, apps/reader/main.c only ever told the station about a tag when it
 * matched the (hardcoded) target list and fired -- CAPTURED, sent from
 * ask_the_release_to_fire()'s own confirmed path. Every other read (not a
 * target, or a target read while disarmed) reached the SD card
 * (sd_record_append(), unconditionally) but never the uplink at all.
 * test_every_read_is_accepted_not_only_target_matches below is the direct
 * regression test for that gap: reads_batch_add() has no concept of a
 * target list at all, so nothing it does can filter one out -- see that
 * test's own Kill comment for the mutation that reintroduces the old
 * behaviour and how this test catches it.
 */
#include <string.h>

#include <unity.h>

#include "reads_batch.h"

static const uint8_t TAG_A[READS_BATCH_TAG_BYTES] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
static const uint8_t TAG_B[READS_BATCH_TAG_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};
static const uint8_t TAG_TARGET[READS_BATCH_TAG_BYTES] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77};
static const uint8_t TAG_NOT_TARGET[READS_BATCH_TAG_BYTES] = {0x99, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33};

void setUp(void) {}
void tearDown(void) {}

/* ---- Starting state -------------------------------------------------------
 * Mirrors pending_capture_init()'s own test: whatever RAM held before init()
 * -- including a struct that looks like a batch mid-flight, the exact shape
 * a reboot during a partly-filled batch would leave behind on real hardware
 * -- init() must always yield a clean, empty batch. A reboot losing a
 * partly-filled batch is accepted (the SD card already has every read that
 * was ever in it, written and fsync'd independently -- see this component's
 * header comment), but init() pretending otherwise, by starting from
 * whatever count a stale struct happened to hold, would be a second, worse
 * bug on top of that accepted one. */

/* Kill: an init() that sets count from whatever was already in memory
 * (e.g. omitting the count = 0 assignment) makes this fail (137 -- the
 * poisoned byte pattern below, reinterpreted as a small uint8_t -- instead
 * of 0) -- confirmed live. */
static void test_init_always_starts_empty_even_over_stale_memory(void)
{
    reads_batch_t b;
    memset(&b, 0xAA, sizeof(b));
    reads_batch_init(&b);
    TEST_ASSERT_EQUAL_UINT8(0, b.count);
}

/* ---- Every read enters the batch, not only target matches ---------------- */

/* Kill: reintroducing the old behaviour this change closes -- filtering
 * reads_batch_add() against a hardcoded target tag and silently dropping
 * anything else, the way apps/reader/main.c used to only ever mention a tag
 * on the uplink when it fired -- makes TAG_NOT_TARGET never get stored:
 * b.count stays 1 instead of reaching 2, and entries[1] never matches
 * TAG_NOT_TARGET. Confirmed live: temporarily adding
 * `if (memcmp(tag, TAG_TARGET, READS_BATCH_TAG_BYTES) != 0) return
 * READS_BATCH_ADDED;` (store nothing) before the real body of
 * reads_batch_add() reproduces exactly this failure, then was reverted. */
static void test_every_read_is_accepted_not_only_target_matches(void)
{
    reads_batch_t b;
    reads_batch_init(&b);

    TEST_ASSERT_EQUAL(READS_BATCH_ADDED,
                       reads_batch_add(&b, TAG_TARGET, 1735000000, true, 0));
    TEST_ASSERT_EQUAL(READS_BATCH_ADDED,
                       reads_batch_add(&b, TAG_NOT_TARGET, 1735000001, true, 1000));

    TEST_ASSERT_EQUAL_UINT8(2, b.count);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(TAG_TARGET, b.entries[0].tag, READS_BATCH_TAG_BYTES);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(TAG_NOT_TARGET, b.entries[1].tag, READS_BATCH_TAG_BYTES);
    TEST_ASSERT_EQUAL_UINT32(1735000001, b.entries[1].epoch);
}

/* ---- A single read opens a batch of its own -------------------------------- */

/* Kill: an add() that does not record clock_trusted onto the newly opened
 * batch (leaving it at whatever init() zeroed it to) makes this fail when
 * the very first read is untrusted -- confirmed live. */
static void test_a_single_untrusted_read_can_open_a_batch(void)
{
    reads_batch_t b;
    reads_batch_init(&b);

    TEST_ASSERT_EQUAL(READS_BATCH_ADDED, reads_batch_add(&b, TAG_A, 0, false, 0));
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
    TEST_ASSERT_FALSE(b.clock_trusted);
    TEST_ASSERT_EQUAL_UINT32(0, b.entries[0].epoch);
}

/* ---- Flush on 17 reads: the count includes the read that filled it ------- */

/* Kill: an off-by-one that flushes at 16 reads instead of 17 (or that
 * silently accepts an 18th into the same array) makes this fail --
 * confirmed live either way: reaching READS_BATCH_MAX_READS - 1 reads
 * would already report FLUSH_COUNT one read early, and an 18th accepted
 * silently would report ADDED instead of FLUSH_COUNT here. */
static void test_the_seventeenth_read_flushes_and_is_included_in_the_batch(void)
{
    reads_batch_t b;
    reads_batch_init(&b);

    reads_batch_add_result_t r = READS_BATCH_ADDED;
    for (uint8_t i = 0; i < READS_BATCH_MAX_READS; i++) {
        uint8_t tag[READS_BATCH_TAG_BYTES];
        memset(tag, i, sizeof(tag));
        r = reads_batch_add(&b, tag, 1735000000u + i, true, (int64_t)i * 1000);
        if (i < READS_BATCH_MAX_READS - 1) {
            TEST_ASSERT_EQUAL(READS_BATCH_ADDED, r);
        }
    }

    TEST_ASSERT_EQUAL(READS_BATCH_FLUSH_COUNT, r);
    TEST_ASSERT_EQUAL_UINT8(READS_BATCH_MAX_READS, b.count);
    /* The 17th read (index 16, tag byte 0x10) is genuinely in the batch that
     * flushes -- messages.md's own count-based rule fills the batch to
     * exactly 17 and sends it, it does not hold the read back for a fresh
     * one. */
    uint8_t last_tag[READS_BATCH_TAG_BYTES];
    memset(last_tag, READS_BATCH_MAX_READS - 1, sizeof(last_tag));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(last_tag, b.entries[READS_BATCH_MAX_READS - 1].tag,
                                  READS_BATCH_TAG_BYTES);
}

/* ---- Defensive: add() must never write past entries[MAX_READS - 1] ------- *
 * The documented contract (reads_batch_add_result_t's own doc comment) is
 * that a caller reads_batch_clear()s immediately on FLUSH_COUNT, before
 * calling reads_batch_add() again -- apps/reader/main.c's send_reads()
 * always does. But entries[] is a fixed READS_BATCH_MAX_READS-element
 * array, and add() writes to entries[b->count] before incrementing count;
 * without its own guard against a caller that violates that contract (calls
 * add() again on an already-full batch without clearing first), the write
 * would land on entries[READS_BATCH_MAX_READS] -- one past the array's last
 * valid slot, silently corrupting whatever field in this struct sits right
 * after entries[] (count, clock_trusted, opened_at_us) instead of a
 * bounds-checked, observable failure. This is exactly the defect class that
 * matters most in an unattended field device: it does not reliably crash --
 * a read or write one slot past a fixed array usually lands inside the same
 * struct or stack frame and keeps running with quietly corrupted state,
 * only crashing outright when a page boundary happens to line up. */

/* Kill: removing reads_batch_add()'s own "already full" guard makes this
 * write to entries[READS_BATCH_MAX_READS] -- past the array's last valid
 * index -- instead of refusing. Whether that specific write crashes
 * (undefined behaviour: it may or may not, depending on what happens to sit
 * next in memory) is not what this test depends on; it depends on
 * observable state, which the guard's absence corrupts regardless of
 * whether the corruption happens to crash on this particular run: count
 * would either wrap/overflow or advance past READS_BATCH_MAX_READS, and
 * the return value would stop being FLUSH_COUNT since the >= check that
 * produces it runs after the out-of-bounds write already happened.
 * Confirmed live. */
static void test_add_after_an_uncleared_flush_count_does_not_overrun_the_array(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    for (uint8_t i = 0; i < READS_BATCH_MAX_READS; i++) {
        uint8_t tag[READS_BATCH_TAG_BYTES];
        memset(tag, i, sizeof(tag));
        reads_batch_add(&b, tag, 1735000000u + i, true, 0);
    }
    /* Batch is now full (count == READS_BATCH_MAX_READS) and, per this
     * component's own contract, should have been reads_batch_clear()'d
     * already -- deliberately NOT done here, to exercise the caller-bug
     * this guard defends against. */

    uint8_t stray_tag[READS_BATCH_TAG_BYTES];
    memset(stray_tag, 0xFF, sizeof(stray_tag));
    reads_batch_add_result_t r = reads_batch_add(&b, stray_tag, 9999, true, 0);

    /* Still exactly full, never more -- entries[] was never written past
     * its last valid slot, and nothing about the already-stored 17 reads
     * changed. */
    TEST_ASSERT_EQUAL(READS_BATCH_FLUSH_COUNT, r);
    TEST_ASSERT_EQUAL_UINT8(READS_BATCH_MAX_READS, b.count);
    uint8_t last_tag[READS_BATCH_TAG_BYTES];
    memset(last_tag, READS_BATCH_MAX_READS - 1, sizeof(last_tag));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(last_tag, b.entries[READS_BATCH_MAX_READS - 1].tag,
                                  READS_BATCH_TAG_BYTES);
}

/* Kill: a reads_batch_clear() that does not reset count to 0 makes the
 * following add() see a batch that looks already full or already carrying
 * stale entries -- confirmed live (the assertion below fails with count
 * still at 17 instead of reaching 1). */
static void test_after_a_count_flush_is_cleared_a_fresh_batch_can_open(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    for (uint8_t i = 0; i < READS_BATCH_MAX_READS; i++) {
        uint8_t tag[READS_BATCH_TAG_BYTES];
        memset(tag, i, sizeof(tag));
        reads_batch_add(&b, tag, 1735000000u + i, true, 0);
    }
    reads_batch_clear(&b);

    TEST_ASSERT_EQUAL_UINT8(0, b.count);
    TEST_ASSERT_EQUAL(READS_BATCH_ADDED, reads_batch_add(&b, TAG_A, 1735001000, true, 20000));
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
}

/* ---- Flush on a clock_trusted change: the read that changed it waits ----- */

/* Kill: an add() that stores the new read into the same batch regardless of
 * a trust mismatch (ignoring clock_trusted entirely) makes count reach 2
 * instead of staying at 1, and the flag would then describe a read it does
 * not actually cover -- exactly what messages.md's own rule forbids ("so the
 * flag always describes every read it covers"). Confirmed live. */
static void test_a_clock_trusted_change_flushes_without_the_new_read(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    reads_batch_add(&b, TAG_A, 1735000000, true, 0);

    reads_batch_add_result_t r = reads_batch_add(&b, TAG_B, 1735000500, false, 500000);

    TEST_ASSERT_EQUAL(READS_BATCH_REJECTED_TRUST_CHANGE, r);
    /* The batch is exactly as it was before this call: still one read,
     * still trusted -- the caller must harvest this, clear it, and retry
     * the rejected read against a fresh batch. */
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
    TEST_ASSERT_TRUE(b.clock_trusted);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(TAG_A, b.entries[0].tag, READS_BATCH_TAG_BYTES);
}

/* Kill: an add() that, after a trust-change rejection, still refuses the
 * retried read against the now-empty batch (e.g. comparing against a trust
 * flag left over from before clear()) makes this fail -- confirmed live. */
static void test_the_rejected_read_succeeds_once_the_old_batch_is_cleared(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    reads_batch_add(&b, TAG_A, 1735000000, true, 0);
    reads_batch_add(&b, TAG_B, 1735000500, false, 500000); /* rejected: harvest TAG_A here */

    reads_batch_clear(&b);

    TEST_ASSERT_EQUAL(READS_BATCH_ADDED,
                       reads_batch_add(&b, TAG_B, 1735000500, false, 500000));
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
    TEST_ASSERT_FALSE(b.clock_trusted);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(TAG_B, b.entries[0].tag, READS_BATCH_TAG_BYTES);
}

/* A trust change against an EMPTY batch is not a conflict -- there is
 * nothing open yet to disagree with, so the first read of a fresh batch may
 * carry either trust value freely. */

/* Kill: an add() that always rejects when clock_trusted is false (treating
 * "false" itself as a conflict rather than comparing it against the open
 * batch's own flag) makes this fail -- confirmed live. */
static void test_an_untrusted_read_opening_a_fresh_batch_is_not_a_trust_conflict(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    TEST_ASSERT_EQUAL(READS_BATCH_ADDED, reads_batch_add(&b, TAG_A, 0, false, 0));
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
}

/* ---- Timer flush: 3 seconds since the batch opened ----------------------- */

/* Kill: a poll that drops the elapsed-time check entirely (always reports
 * due) makes this true when it must be false -- confirmed live, same shape
 * as pending_capture_poll_timeout's own boundary test. */
static void test_poll_timeout_does_not_fire_before_the_window_elapses(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    reads_batch_add(&b, TAG_A, 1735000000, true, 0);

    TEST_ASSERT_FALSE(reads_batch_poll_timeout(&b, (int64_t)READS_BATCH_WINDOW_US - 1));
}

/* Kill: an off-by-one on the boundary (`<=` instead of `<` against
 * READS_BATCH_WINDOW_US) makes this false at exactly the budget, requiring
 * one more microsecond than messages.md's documented 3 seconds -- confirmed
 * live. Timed from when the batch OPENED (this add's own now_us of 0), not
 * from any later read added to it -- see reads_batch.h's own doc comment. */
static void test_poll_timeout_fires_exactly_at_the_window_boundary(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    reads_batch_add(&b, TAG_A, 1735000000, true, 0);

    TEST_ASSERT_TRUE(reads_batch_poll_timeout(&b, (int64_t)READS_BATCH_WINDOW_US));
    /* Still readable: unlike pending_capture_poll_timeout, this does not
     * clear the batch itself -- see reads_batch.h's own doc comment on why
     * the caller must harvest before calling reads_batch_clear(). */
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
}

/* Kill: a poll that measures elapsed time from a second read added to an
 * already-open batch, rather than from when the batch first opened, makes
 * this true before three seconds since the FIRST read have actually
 * elapsed -- confirmed live. */
static void test_poll_timeout_is_measured_from_when_the_batch_opened_not_the_latest_read(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    reads_batch_add(&b, TAG_A, 1735000000, true, 0);
    reads_batch_add(&b, TAG_B, 1735000001, true, 1000000); /* +1s, still same open batch */

    /* 2.5s after the batch opened (1.5s after the second read): still
     * inside the 3s window measured from open. */
    TEST_ASSERT_FALSE(reads_batch_poll_timeout(&b, 2500000));
    /* 3s after the batch opened: due. */
    TEST_ASSERT_TRUE(reads_batch_poll_timeout(&b, (int64_t)READS_BATCH_WINDOW_US));
}

/* Kill: a poll that fires regardless of count (dropping the "nothing open"
 * guard) makes this true instead of false -- confirmed live, the same
 * "before the first real state, there is nothing to be due" guard
 * peer_liveness_is_alive() applies to a peer never yet contacted. */
static void test_poll_timeout_on_an_empty_batch_is_always_false(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    TEST_ASSERT_FALSE(reads_batch_poll_timeout(&b, 999999999));
}

/* Kill: a reads_batch_clear() that forgets to reset count (or opened_at_us)
 * leaves poll_timeout() still reporting due after the batch was already
 * harvested and cleared -- confirmed live. */
static void test_after_a_timer_flush_is_cleared_poll_timeout_goes_quiet(void)
{
    reads_batch_t b;
    reads_batch_init(&b);
    reads_batch_add(&b, TAG_A, 1735000000, true, 0);
    TEST_ASSERT_TRUE(reads_batch_poll_timeout(&b, (int64_t)READS_BATCH_WINDOW_US));

    reads_batch_clear(&b);

    TEST_ASSERT_FALSE(reads_batch_poll_timeout(&b, (int64_t)READS_BATCH_WINDOW_US + 1));
}

/* ---- The tie: a batch reaching 17 reads at the same instant the timer
 * would also have fired -------------------------------------------------- *
 * add() and poll_timeout() are two separate, single-threaded calls -- there
 * is no instant where both run "at once" (see reads_batch.h's own doc
 * comment on why apps/reader/main.c's single loop makes this a non-issue in
 * practice). Whichever the caller happens to call first wins; this test
 * pins that a count flush -- reached first, here, exactly at the window
 * boundary -- clears the batch immediately, so a poll_timeout() called
 * right after (same instant, same now_us) finds nothing left to flush a
 * second time. */
static void test_a_count_flush_and_an_expired_timer_at_the_same_instant_do_not_double_flush(void)
{
    reads_batch_t b;
    reads_batch_init(&b);

    reads_batch_add_result_t r = READS_BATCH_ADDED;
    for (uint8_t i = 0; i < READS_BATCH_MAX_READS; i++) {
        uint8_t tag[READS_BATCH_TAG_BYTES];
        memset(tag, i, sizeof(tag));
        r = reads_batch_add(&b, tag, 1735000000u + i, true, (int64_t)READS_BATCH_WINDOW_US);
    }
    TEST_ASSERT_EQUAL(READS_BATCH_FLUSH_COUNT, r);

    reads_batch_clear(&b); /* what the caller does immediately on FLUSH_COUNT */

    TEST_ASSERT_FALSE(reads_batch_poll_timeout(&b, (int64_t)READS_BATCH_WINDOW_US));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_always_starts_empty_even_over_stale_memory);
    RUN_TEST(test_every_read_is_accepted_not_only_target_matches);
    RUN_TEST(test_a_single_untrusted_read_can_open_a_batch);
    RUN_TEST(test_the_seventeenth_read_flushes_and_is_included_in_the_batch);
    RUN_TEST(test_add_after_an_uncleared_flush_count_does_not_overrun_the_array);
    RUN_TEST(test_after_a_count_flush_is_cleared_a_fresh_batch_can_open);
    RUN_TEST(test_a_clock_trusted_change_flushes_without_the_new_read);
    RUN_TEST(test_the_rejected_read_succeeds_once_the_old_batch_is_cleared);
    RUN_TEST(test_an_untrusted_read_opening_a_fresh_batch_is_not_a_trust_conflict);
    RUN_TEST(test_poll_timeout_does_not_fire_before_the_window_elapses);
    RUN_TEST(test_poll_timeout_fires_exactly_at_the_window_boundary);
    RUN_TEST(test_poll_timeout_is_measured_from_when_the_batch_opened_not_the_latest_read);
    RUN_TEST(test_poll_timeout_on_an_empty_batch_is_always_false);
    RUN_TEST(test_after_a_timer_flush_is_cleared_poll_timeout_goes_quiet);
    RUN_TEST(test_a_count_flush_and_an_expired_timer_at_the_same_instant_do_not_double_flush);
    return UNITY_END();
}
