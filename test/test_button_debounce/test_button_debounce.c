/* button_debounce component tests.
 *
 * Two failure modes this file exists to rule out, named directly in the
 * task that created this component: a button that fires a burst of events
 * while it bounces, and a button that fires again and again for as long as
 * it is held down. Every test below is one of those two shapes, or the
 * supporting cases (release-then-press-again, millisecond wraparound) that
 * a correct fix for either must not break.
 */
#include <unity.h>

#include "button_debounce.h"

void setUp(void) {}
void tearDown(void) {}

/* ---- Starting state: released, no event on a quiet pin ------------------ */

static void test_a_pin_that_stays_unpressed_never_reports_a_press(void)
{
    button_debounce_t btn;
    button_debounce_init(&btn);

    TEST_ASSERT_FALSE(button_debounce_update(&btn, false, 0));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, false, 1000));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, false, 1000000));
}

/* ---- A stable press: exactly one event, at the debounce boundary -------- */

/* Kill: a mutation that removes the debounce entirely (fires on the very
 * first pressed sample) makes the assertion at t=0 TEST_ASSERT_FALSE fail,
 * because it would return true immediately instead of waiting for
 * BUTTON_DEBOUNCE_STABLE_MS to elapse. */
static void test_a_press_is_not_reported_until_the_debounce_window_elapses(void)
{
    button_debounce_t btn;
    button_debounce_init(&btn);

    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 0));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, BUTTON_DEBOUNCE_STABLE_MS - 1));
}

/* Kill: the same removed-debounce mutation makes this fail too, but for the
 * opposite reason -- a version that never fires (e.g. always returns false)
 * fails this test's TEST_ASSERT_TRUE, which the test above cannot catch on
 * its own since it only asserts false. Together they pin both edges of the
 * window: not before, definitely at. */
static void test_a_press_fires_exactly_at_the_debounce_boundary(void)
{
    button_debounce_t btn;
    button_debounce_init(&btn);

    button_debounce_update(&btn, true, 0);
    TEST_ASSERT_TRUE(button_debounce_update(&btn, true, BUTTON_DEBOUNCE_STABLE_MS));
}

/* ---- Held down: exactly one event, never a second one while held -------- */

/* Kill: a mutation that lets a held button fire repeatedly (e.g. reporting
 * true whenever raw_pressed is true and stable, instead of only on the
 * released -> pressed edge) makes every one of these TEST_ASSERT_FALSE
 * calls fail, because each would also return true. */
static void test_holding_the_button_down_never_fires_a_second_event(void)
{
    button_debounce_t btn;
    button_debounce_init(&btn);

    button_debounce_update(&btn, true, 0);
    TEST_ASSERT_TRUE(button_debounce_update(&btn, true, BUTTON_DEBOUNCE_STABLE_MS));

    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, BUTTON_DEBOUNCE_STABLE_MS + 1));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 5000));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 60000)); /* a full minute held */
}

/* ---- Bounce: rapid flips that never hold steady report nothing ---------- */

/* Kill: a mutation that removes the debounce entirely (reports a press on
 * any raw_pressed=true sample, stable or not) makes several of these
 * TEST_ASSERT_FALSE calls fail, since raw_pressed goes true more than
 * once during the simulated bounce below. */
static void test_a_bounce_shorter_than_the_debounce_window_never_fires(void)
{
    button_debounce_t btn;
    button_debounce_init(&btn);

    /* A contact chattering faster than BUTTON_DEBOUNCE_STABLE_MS: every
     * flip restarts the stability clock, so it can never accumulate enough
     * steady time to be trusted. */
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 0));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, false, 5));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 11));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, false, 18));
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 25));
    /* Even sampled well past where a real press would have settled, the
     * chatter above never gave any single level BUTTON_DEBOUNCE_STABLE_MS
     * of uninterrupted time, so this must still read as no event. */
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 25 + BUTTON_DEBOUNCE_STABLE_MS - 1));
}

/* ---- Release, then press again: a second, independent event ------------- */

/* Proves "never a second [event] until released" from the other direction:
 * a full release-and-settle must re-arm the detector. Kill: a mutation that
 * latches debounced_pressed permanently true after the first press (or
 * never lets it settle back to released) makes the final
 * TEST_ASSERT_TRUE fail, since no second edge could ever be produced. */
static void test_a_full_release_then_a_new_press_fires_a_second_event(void)
{
    button_debounce_t btn;
    button_debounce_init(&btn);

    button_debounce_update(&btn, true, 0);
    TEST_ASSERT_TRUE(button_debounce_update(&btn, true, BUTTON_DEBOUNCE_STABLE_MS));

    /* Release, and let the release itself settle -- a release is reported
     * as false (see button_debounce_update()'s doc comment: only a press
     * edge is ever true), not as an event. */
    button_debounce_update(&btn, false, BUTTON_DEBOUNCE_STABLE_MS + 10);
    TEST_ASSERT_FALSE(
        button_debounce_update(&btn, false, BUTTON_DEBOUNCE_STABLE_MS + 10 + BUTTON_DEBOUNCE_STABLE_MS));

    uint32_t second_press_start = BUTTON_DEBOUNCE_STABLE_MS + 10 + BUTTON_DEBOUNCE_STABLE_MS + 100;
    button_debounce_update(&btn, true, second_press_start);
    TEST_ASSERT_TRUE(
        button_debounce_update(&btn, true, second_press_start + BUTTON_DEBOUNCE_STABLE_MS));
}

/* ---- Millisecond counter wraparound -------------------------------------- */

/* Kill: a mutation that compares now_ms and last_change_ms with signed
 * arithmetic, or drops the (uint32_t) cast on the subtraction, breaks the
 * elapsed-time math the instant now_ms wraps past 0 -- this test fails
 * because the press would either never be recognised or be recognised too
 * early, unlike the plain (non-wrapping) boundary test above which cannot
 * tell correct wraparound handling apart from correct ordinary handling. */
static void test_debounce_survives_a_millisecond_counter_wraparound(void)
{
    button_debounce_t btn;
    button_debounce_init(&btn);

    uint32_t near_the_top = 0xFFFFFFF0u; /* 16 ms before the counter wraps to 0 */
    button_debounce_update(&btn, true, near_the_top);

    /* 13 ms after the wrap = 16 + 13 = 29 ms of real elapsed time: still one
     * short of BUTTON_DEBOUNCE_STABLE_MS (30). */
    TEST_ASSERT_FALSE(button_debounce_update(&btn, true, 13));

    /* 14 ms after the wrap = 16 + 14 = 30 ms: exactly the boundary. */
    TEST_ASSERT_TRUE(button_debounce_update(&btn, true, 14));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_pin_that_stays_unpressed_never_reports_a_press);
    RUN_TEST(test_a_press_is_not_reported_until_the_debounce_window_elapses);
    RUN_TEST(test_a_press_fires_exactly_at_the_debounce_boundary);
    RUN_TEST(test_holding_the_button_down_never_fires_a_second_event);
    RUN_TEST(test_a_bounce_shorter_than_the_debounce_window_never_fires);
    RUN_TEST(test_a_full_release_then_a_new_press_fires_a_second_event);
    RUN_TEST(test_debounce_survives_a_millisecond_counter_wraparound);
    return UNITY_END();
}
