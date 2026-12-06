/* hello_announce component tests.
 *
 * Three groups, matching the component's own three concerns (see
 * hello_announce.h's own header comment): the retry state machine, boot_count's
 * next value, and fw_version parsed from ESP-IDF's own version string.
 */
#include <string.h>
#include <unity.h>

#include "hello_announce.h"

void setUp(void) {}
void tearDown(void) {}

/* ---- Before any attempt: not yet sent, but ready to try -------------------
 * Mirrors station_link_state's own "never contacted, ready to try" shape. */

/* Kill: an init() that leaves sent_once true (or a first_attempt_sent() that
 * reads the wrong field) reports HELLO already sent before send_station_frame()
 * was ever called for it -- confirmed live. This is the exact guard
 * apps/reader/main.c's main loop uses to keep the first HEARTBEAT from going
 * out before the first HELLO does; a wrong answer here is "sends HELLO after
 * the first heartbeat instead of before it" one level down, in the one place
 * that is host-testable. */
static void test_first_attempt_sent_is_false_before_any_send(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    TEST_ASSERT_FALSE(hello_announce_first_attempt_sent(&st));
}

/* Kill: an init() that sets next_send_us to anything greater than zero, or
 * leaves acknowledged true, makes this false instead of true -- confirmed
 * live. A node that has never sent HELLO must not wait out a backoff window
 * it never earned. */
static void test_a_freshly_initialised_hello_is_due_to_send_immediately(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, 0));
}

/* Kill: a note_sent() that forgets to set sent_once (or an
 * hello_announce_first_attempt_sent() that reads a different field) leaves
 * this false after the very call that is supposed to make it true --
 * confirmed live. */
static void test_note_sent_marks_the_first_attempt_as_sent(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    hello_announce_note_sent(&st, 1, 0);
    TEST_ASSERT_TRUE(hello_announce_first_attempt_sent(&st));
}

/* ---- THE required mutation: an unacknowledged HELLO must be retried, not
 * dropped ------------------------------------------------------------------
 *
 * Kill: an implementation that fires once and never again -- e.g.
 * should_send() returning `!st->sent_once` instead of consulting the backoff
 * deadline and the acknowledged latch -- makes the second assertion false
 * instead of true: the retry that is this whole fix's point never happens,
 * and a lost HELLO leaves the node exactly as invisible as before this
 * change. Confirmed live against that exact mutation. */
static void test_an_unacknowledged_hello_is_retried_not_dropped(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    hello_announce_note_sent(&st, 1, 0);

    TEST_ASSERT_FALSE(hello_announce_should_send(&st, 999999)); /* still inside the 1 s backoff */
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, 1000000)); /* backoff elapsed: retry due */
}

/* ---- Backoff escalates 1, 2, 4, 8, then 5 s repeating, never resetting on
 * its own (there is no "success" here short of an ACK) ---------------------
 *
 * Kill: a backoff step that keeps escalating past the last entry, or one
 * that never escalates at all (flat 1 s every retry), makes one of the
 * boundaries below wrong. The last entry was 30 s until 2026-12-05. */
static void test_backoff_escalates_one_two_four_eight_then_five_repeating(void)
{
    hello_announce_t st;
    hello_announce_init(&st);

    int64_t t = 0;
    hello_announce_note_sent(&st, 1, t); /* step 0: waits 1 s */
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t + 999999));
    t += 1000000;
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t));

    hello_announce_note_sent(&st, 2, t); /* step 1: waits 2 s */
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t + 1999999));
    t += 2000000;
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t));

    hello_announce_note_sent(&st, 3, t); /* step 2: waits 4 s */
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t + 3999999));
    t += 4000000;
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t));

    hello_announce_note_sent(&st, 4, t); /* step 3: waits 8 s */
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t + 7999999));
    t += 8000000;
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t));

    hello_announce_note_sent(&st, 5, t); /* step 4: waits 5 s */
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t + 4999999));
    t += 5000000;
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t));

    hello_announce_note_sent(&st, 6, t); /* step 5: still 5 s, capped */
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t + 4999999));
    t += 5000000;
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t));
}

/* ---- send_now(): the way to the station just opened -------------------- */

static void test_send_now_makes_a_waiting_hello_due_and_restarts_the_backoff(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    int64_t t = 0;
    for (uint16_t id = 1; id <= 5; id++) {
        hello_announce_note_sent(&st, id, t); /* climbs to the last step */
        t += 1000;
    }
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t));
    hello_announce_send_now(&st);
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t));
    hello_announce_note_sent(&st, 6, t); /* back to step 0: 1 s */
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, t + 999999));
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, t + 1000000));
}

static void test_send_now_after_the_ack_changes_nothing(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    hello_announce_note_sent(&st, 7, 0);
    TEST_ASSERT_TRUE(hello_announce_on_ack(&st, 7));
    hello_announce_send_now(&st);
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, 0));
}

/* ---- Acknowledgement: closes the retry loop, exactly, and only, on match - */

/* Kill: an on_ack() that ignores acked_msg_id (acknowledges on any ACK)
 * would also pass this one on its own, so it is paired with the mismatch
 * test below -- together they pin exact matching, not merely "some ACK
 * arrived". */
static void test_on_ack_with_matching_msg_id_acknowledges_and_stops_retrying(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    hello_announce_note_sent(&st, 7, 0);

    TEST_ASSERT_TRUE(hello_announce_on_ack(&st, 7));
    TEST_ASSERT_TRUE(hello_announce_is_acknowledged(&st));
    TEST_ASSERT_FALSE(hello_announce_should_send(&st, 999999999));
}

/* Kill: an on_ack() that acknowledges regardless of which msg_id is passed
 * (e.g. treating any incoming ACK as resolving whatever HELLO is pending)
 * makes this true instead of false -- confirmed live. An ACK for a
 * different message (a future ack_required frame this firmware does not
 * send yet, or a stale ACK for an already-superseded msg_id) must not
 * falsely close this out. */
static void test_on_ack_with_a_mismatched_msg_id_does_not_acknowledge(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    hello_announce_note_sent(&st, 7, 0);

    TEST_ASSERT_FALSE(hello_announce_on_ack(&st, 3));
    TEST_ASSERT_FALSE(hello_announce_is_acknowledged(&st));
    TEST_ASSERT_TRUE(hello_announce_should_send(&st, 1000000)); /* still retried */
}

/* Kill: an on_ack() that re-validates acked_msg_id even once already
 * acknowledged (rather than short-circuiting true first) could report false
 * for a legitimate duplicate or a late ACK arriving after pending_msg_id has
 * moved on in a caller's own mind -- confirmed live against an
 * implementation that removes the "already acknowledged" fast path. */
static void test_on_ack_is_safe_to_call_twice_for_the_same_hello(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    hello_announce_note_sent(&st, 7, 0);

    TEST_ASSERT_TRUE(hello_announce_on_ack(&st, 7));
    TEST_ASSERT_TRUE(hello_announce_on_ack(&st, 7));
    TEST_ASSERT_TRUE(hello_announce_is_acknowledged(&st));
}

/* Answers "a HELLO acknowledged, then the link dropping -- does it resend?":
 * no. Kill: a should_send() that only checks the backoff deadline and never
 * consults the acknowledged latch resends anyway once next_send_us is
 * passed again -- confirmed live at a horizon far past any real backoff
 * step. */
static void test_once_acknowledged_no_resend_no_matter_how_much_time_passes(void)
{
    hello_announce_t st;
    hello_announce_init(&st);
    hello_announce_note_sent(&st, 1, 0);
    TEST_ASSERT_TRUE(hello_announce_on_ack(&st, 1));

    TEST_ASSERT_FALSE(hello_announce_should_send(&st, 999999999999LL));
}

/* ---- boot_count's own next value ------------------------------------------ */

/* Kill: a next() that returns 0 (or the raw stored_value unmodified) for a
 * fresh part reports this node's very first boot the same way messages.md's
 * own boot_count=0 would read on the wire as "unset" -- confirmed live. A
 * fresh part must report boot 1. */
static void test_boot_count_next_with_nothing_stored_is_boot_one(void)
{
    TEST_ASSERT_EQUAL_UINT16(1, hello_boot_count_next(false, 0));
}

/* Kill: a next() that ignores stored_value when have_stored_value is true
 * (always returning 1) never lets the counter grow past the first boot --
 * confirmed live. */
static void test_boot_count_next_increments_a_real_stored_value(void)
{
    TEST_ASSERT_EQUAL_UINT16(42, hello_boot_count_next(true, 41));
}

/* Kill: a next() that saturates at 0xFFFF instead of wrapping (or refuses to
 * return 0) disagrees with this project's own precedent
 * (station_msg_id_seq_next(): "wraps like any uint16_t") -- confirmed live. */
static void test_boot_count_next_wraps_like_any_uint16(void)
{
    TEST_ASSERT_EQUAL_UINT16(0, hello_boot_count_next(true, 0xFFFF));
}

/* ---- fw_version parsed from ESP-IDF's own version string ------------------ */

/* Kill: an implementation that reads the wrong number of digits per byte, or
 * the wrong byte order, disagrees with this exact string -- the real
 * PROJECT_VER this repository's own build produces, `git describe --always
 * --tags --dirty` run against this repository the day this fix was written
 * -- confirmed live. */
static void test_fw_version_from_string_takes_the_first_six_hex_digits(void)
{
    uint8_t out[3];
    hello_fw_version_from_string("27847e6-dirty", out);
    TEST_ASSERT_EQUAL_HEX8(0x27, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0x84, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x7e, out[2]);
}

/* Kill: an implementation that keeps scanning past a non-hex character
 * (treating '-' as some numeric value, or skipping it and continuing) reads
 * digits from "dirty" into out[2] instead of leaving it zero -- confirmed
 * live. A version string this short (e.g. this project's own before its
 * very first commit was long enough to abbreviate to six digits) must
 * report what it has, never invent the rest. */
static void test_fw_version_from_string_stops_at_the_first_non_hex_character(void)
{
    uint8_t out[3];
    hello_fw_version_from_string("ab-dirty", out);
    TEST_ASSERT_EQUAL_HEX8(0xab, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[2]);
}

/* Kill: an implementation that reads past the string's own NUL terminator
 * looking for a second nibble (undefined behaviour) or that guesses a
 * trailing zero nibble belongs to the byte anyway instead of leaving it
 * unset disagrees here -- confirmed live by inspection of out[0], which must
 * stay zero: "a" alone is not a complete byte. */
static void test_fw_version_from_string_with_a_single_trailing_hex_digit_reports_nothing_for_that_byte(void)
{
    uint8_t out[3];
    hello_fw_version_from_string("a", out);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[2]);
}

/* Kill: an implementation that dereferences version_string before checking
 * for NULL crashes instead of reporting all-zero -- confirmed live. This can
 * only happen from a caller passing NULL directly (esp_app_get_description()
 * itself never returns one), but the function must not depend on that. */
static void test_fw_version_from_string_of_null_is_all_zero(void)
{
    uint8_t out[3] = {0xAA, 0xAA, 0xAA};
    hello_fw_version_from_string(NULL, out);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00, out[2]);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_first_attempt_sent_is_false_before_any_send);
    RUN_TEST(test_a_freshly_initialised_hello_is_due_to_send_immediately);
    RUN_TEST(test_note_sent_marks_the_first_attempt_as_sent);
    RUN_TEST(test_an_unacknowledged_hello_is_retried_not_dropped);
    RUN_TEST(test_backoff_escalates_one_two_four_eight_then_five_repeating);
    RUN_TEST(test_send_now_makes_a_waiting_hello_due_and_restarts_the_backoff);
    RUN_TEST(test_send_now_after_the_ack_changes_nothing);
    RUN_TEST(test_on_ack_with_matching_msg_id_acknowledges_and_stops_retrying);
    RUN_TEST(test_on_ack_with_a_mismatched_msg_id_does_not_acknowledge);
    RUN_TEST(test_on_ack_is_safe_to_call_twice_for_the_same_hello);
    RUN_TEST(test_once_acknowledged_no_resend_no_matter_how_much_time_passes);
    RUN_TEST(test_boot_count_next_with_nothing_stored_is_boot_one);
    RUN_TEST(test_boot_count_next_increments_a_real_stored_value);
    RUN_TEST(test_boot_count_next_wraps_like_any_uint16);
    RUN_TEST(test_fw_version_from_string_takes_the_first_six_hex_digits);
    RUN_TEST(test_fw_version_from_string_stops_at_the_first_non_hex_character);
    RUN_TEST(test_fw_version_from_string_with_a_single_trailing_hex_digit_reports_nothing_for_that_byte);
    RUN_TEST(test_fw_version_from_string_of_null_is_all_zero);
    return UNITY_END();
}
