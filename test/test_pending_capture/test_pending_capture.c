/* pending_capture component tests.
 *
 * The bug this component exists to fix, stated as a test: before this fix,
 * apps/reader/main.c reported a capture the instant FIRE was handed to
 * ESP-NOW, not when the release confirmed it.
 * test_fired_after_begin_confirms_the_capture below is that fix's positive
 * case -- a capture only exists once on_fired() says so -- and its own Kill
 * comment names the exact mutation that reproduces the original bug.
 */
#include <string.h>

#include <unity.h>

#include "pending_capture.h"

static const uint8_t TAG_A[PENDING_CAPTURE_TAG_BYTES] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
static const uint8_t TAG_B[PENDING_CAPTURE_TAG_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};

void setUp(void) {}
void tearDown(void) {}

/* ---- Starting state -------------------------------------------------------
 * Mirrors button_debounce_init()'s own doc comment: whatever was in RAM
 * before init() -- including a struct that looks mid-flight, the shape a
 * reboot during an unconfirmed fire would actually leave behind on real
 * hardware (see this component's header comment, "board rebooting
 * mid-flight") -- init() must always yield a clean IDLE. A stale AWAITING
 * that survived a reboot is exactly the shape of bug a fresh CAPTURED/FAULT
 * report must never be built from. */

/* Kill: an init() that sets state to AWAITING instead of IDLE (e.g. a
 * copy-paste from the wrong constant) makes the following
 * pending_capture_begin() call spuriously return false -- confirmed live. */
static void test_init_always_starts_idle_even_over_stale_memory(void)
{
    pending_capture_t pc;
    memset(&pc, 0xAA, sizeof(pc));
    pending_capture_init(&pc);

    TEST_ASSERT_TRUE(pending_capture_begin(&pc, TAG_A, 0));
}

/* ---- The fix itself: confirmed only on FIRED, never on send -------------- */

/* Kill: swapping pending_capture_on_fired()'s return from CONFIRMED to
 * IGNORED (e.g. forgetting to check `state == AWAITING` and always
 * returning IGNORED) makes this fail -- confirmed live. This is also the
 * direct regression test for the reported bug: ask_the_release_to_fire()
 * used to report a capture on trigger_link_send() succeeding, not on this
 * outcome; a mutation that makes on_fired() irrelevant to the outcome (or
 * makes begin() itself return CONFIRMED) reproduces that exact bug and
 * this test catches it. */
static void test_fired_after_begin_confirms_the_capture(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 1000);

    TEST_ASSERT_EQUAL(PENDING_CAPTURE_CONFIRMED, pending_capture_on_fired(&pc));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(TAG_A, pending_capture_tag(&pc), PENDING_CAPTURE_TAG_BYTES);
}

/* Kill: a version of on_fired() that does not reset state back to IDLE
 * makes the second begin() below return false (still "busy") -- confirmed
 * live. A resolved fire must free the slot for the next one. */
static void test_after_a_confirmed_fire_a_new_one_can_begin(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 1000);
    pending_capture_on_fired(&pc);

    TEST_ASSERT_TRUE(pending_capture_begin(&pc, TAG_B, 2000));
}

/* Kill: an on_fired() that reports CONFIRMED regardless of state (dropping
 * the AWAITING check) makes this fail (CONFIRMED instead of IGNORED) --
 * confirmed live. A FIRED with nothing pending must be inert, the same
 * "safe to apply twice" discipline messages.md asks of every receiver. */
static void test_a_fired_with_nothing_pending_is_ignored(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    TEST_ASSERT_EQUAL(PENDING_CAPTURE_IGNORED, pending_capture_on_fired(&pc));
}

/* ---- FIRE_FAILED: the release said it could not fire --------------------- */

/* Kill: on_fire_failed() returning CONFIRMED instead of FAILED (a copy-paste
 * of on_fired()'s body) makes this fail -- confirmed live. Mixing these two
 * up would report a capture for an animal that was never released. */
static void test_fire_failed_after_begin_is_a_failure_not_a_capture(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 1000);

    TEST_ASSERT_EQUAL(PENDING_CAPTURE_FAILED, pending_capture_on_fire_failed(&pc));
}

/* Kill: an on_fire_failed() that drops the `state == AWAITING` guard
 * (reports FAILED unconditionally) makes this fail (FAILED instead of
 * IGNORED) -- confirmed live. */
static void test_a_fire_failed_with_nothing_pending_is_ignored(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    TEST_ASSERT_EQUAL(PENDING_CAPTURE_IGNORED, pending_capture_on_fire_failed(&pc));
}

/* ---- Timeout: no confirmation at all -------------------------------------- */

/* Kill: a poll that drops the elapsed-time check entirely (fires as soon as
 * AWAITING, regardless of now_us) makes this true when it must be false --
 * confirmed live. */
static void test_poll_timeout_does_not_fire_before_the_budget_elapses(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 0);

    TEST_ASSERT_FALSE(
        pending_capture_poll_timeout(&pc, (int64_t)PENDING_CAPTURE_TIMEOUT_US - 1));
}

/* Kill: an off-by-one on the boundary (`<=` instead of `<` against
 * PENDING_CAPTURE_TIMEOUT_US) makes this false at exactly the budget,
 * requiring one more microsecond than documented -- confirmed live. */
static void test_poll_timeout_fires_exactly_at_the_budget(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 0);

    TEST_ASSERT_TRUE(
        pending_capture_poll_timeout(&pc, (int64_t)PENDING_CAPTURE_TIMEOUT_US));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(TAG_A, pending_capture_tag(&pc), PENDING_CAPTURE_TAG_BYTES);
}

/* Kill: a poll that does not reset state to IDLE after firing once makes
 * this true a second time, sending a second FAULT for the same fire --
 * confirmed live. Same one-shot-edge contract as
 * button_debounce_update()'s own press detection. */
static void test_poll_timeout_fires_only_once(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 0);

    TEST_ASSERT_TRUE(pending_capture_poll_timeout(&pc, (int64_t)PENDING_CAPTURE_TIMEOUT_US));
    TEST_ASSERT_FALSE(pending_capture_poll_timeout(&pc, (int64_t)PENDING_CAPTURE_TIMEOUT_US + 1));
    TEST_ASSERT_FALSE(pending_capture_poll_timeout(&pc, 999999999));
}

/* ---- Edge case: a FIRED arriving after a FAULT already fired ------------- *
 * A late confirmation must not retroactively contradict a fault already
 * reported -- messages.md's own dedup discipline ("every message must be
 * safe to apply twice") extended to "a stale one must be safe to ignore
 * entirely". Without fire_id on the wire (this codebase's trigger link does
 * not carry one yet -- see this fix's report), this component cannot tell
 * a late reply to *this* fire apart from a reply to some other one by
 * identity; it tells them apart by *state* instead: once timed out, nothing
 * is AWAITING, so nothing this function sees next can un-happen the FAULT
 * already sent. apps/reader/main.c's own FIRE_COOLDOWN_MS (5 s) is what
 * keeps a *second* real fire from starting inside the same window this
 * late reply could still arrive in -- see this component's header comment. */

/* Kill: an on_fired() that does not check `state == AWAITING` before
 * reporting CONFIRMED makes this fail (CONFIRMED instead of IGNORED) --
 * confirmed live. This is the exact scenario named in this fix's task: "a
 * FIRED arriving after the timeout already fired a FAULT". */
static void test_a_fired_after_the_timeout_already_faulted_is_ignored(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 0);
    TEST_ASSERT_TRUE(pending_capture_poll_timeout(&pc, (int64_t)PENDING_CAPTURE_TIMEOUT_US));

    TEST_ASSERT_EQUAL(PENDING_CAPTURE_IGNORED, pending_capture_on_fired(&pc));
}

/* Same edge case, the FIRE_FAILED side. */
static void test_a_fire_failed_after_the_timeout_already_faulted_is_ignored(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    pending_capture_begin(&pc, TAG_A, 0);
    pending_capture_poll_timeout(&pc, (int64_t)PENDING_CAPTURE_TIMEOUT_US);

    TEST_ASSERT_EQUAL(PENDING_CAPTURE_IGNORED, pending_capture_on_fire_failed(&pc));
}

/* ---- Edge case: a second tag read while a fire is still unconfirmed ------ */

/* Kill: a begin() that does not check `state == IDLE` before starting a new
 * fire (e.g. always returns true, always overwrites tag/fire_sent_us) makes
 * this fail -- confirmed live. Two overlapping fires would leave this
 * component unable to say which tag a later FIRED belongs to, since (as the
 * comment above explains) there is no fire_id to ask instead. */
static void test_a_second_tag_while_one_is_awaiting_is_refused(void)
{
    pending_capture_t pc;
    pending_capture_init(&pc);
    TEST_ASSERT_TRUE(pending_capture_begin(&pc, TAG_A, 0));

    TEST_ASSERT_FALSE(pending_capture_begin(&pc, TAG_B, 10));

    /* The original fire is still the one that gets confirmed -- the second
     * tag read left no trace. */
    TEST_ASSERT_EQUAL(PENDING_CAPTURE_CONFIRMED, pending_capture_on_fired(&pc));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(TAG_A, pending_capture_tag(&pc), PENDING_CAPTURE_TAG_BYTES);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_always_starts_idle_even_over_stale_memory);
    RUN_TEST(test_fired_after_begin_confirms_the_capture);
    RUN_TEST(test_after_a_confirmed_fire_a_new_one_can_begin);
    RUN_TEST(test_a_fired_with_nothing_pending_is_ignored);
    RUN_TEST(test_fire_failed_after_begin_is_a_failure_not_a_capture);
    RUN_TEST(test_a_fire_failed_with_nothing_pending_is_ignored);
    RUN_TEST(test_poll_timeout_does_not_fire_before_the_budget_elapses);
    RUN_TEST(test_poll_timeout_fires_exactly_at_the_budget);
    RUN_TEST(test_poll_timeout_fires_only_once);
    RUN_TEST(test_a_fired_after_the_timeout_already_faulted_is_ignored);
    RUN_TEST(test_a_fire_failed_after_the_timeout_already_faulted_is_ignored);
    RUN_TEST(test_a_second_tag_while_one_is_awaiting_is_refused);
    return UNITY_END();
}
