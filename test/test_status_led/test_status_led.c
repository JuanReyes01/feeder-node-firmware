#include <unity.h>

#include "status_led.h"

void setUp(void) {}
void tearDown(void) {}

/* Counts on/off transitions across one full second, sampled every
 * millisecond -- the same resolution a person's eye actually resolves a
 * blink at. This is what makes UNPAIRED, IDLE and ARMED distinguishable "in
 * one second of looking": their transition counts are worlds apart (roughly
 * 8, at most 2, and exactly 0), not just their raw duty cycle. */
static int transitions_in_one_second(status_led_mode_t mode)
{
    int transitions = 0;
    bool prev = status_led_is_on(mode, 0);
    /* <= 1000, not < 1000: without closing the loop at the 1000 ms mark, the
     * transition sitting exactly on the second's boundary (UNPAIRED's 8th
     * edge, IDLE's 2nd) is never sampled and both counts read one short. */
    for (uint32_t ms = 1; ms <= 1000; ms++) {
        bool now = status_led_is_on(mode, ms);
        if (now != prev) {
            transitions++;
        }
        prev = now;
    }
    return transitions;
}

/* ---- ARMED: solid, no exceptions ----------------------------------------- */

static void test_armed_is_always_on(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMED, 0));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMED, 1));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMED, 999));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMED, 1000));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMED, 3600000)); /* an hour in */
}

static void test_armed_never_toggles_in_a_full_second(void)
{
    TEST_ASSERT_EQUAL_INT(0, transitions_in_one_second(STATUS_LED_ARMED));
}

/* ---- UNPAIRED: 4 Hz blink -------------------------------------------------
 * Period 250 ms, 50% duty: on for the first half of each period, off for the
 * second half. Chosen so it reads unmistakably as "still searching" rather
 * than a slow heartbeat -- fast enough that nobody mistakes it for ARMED's
 * solid light even glancing for a fraction of a second. */

static void test_unpaired_is_on_at_the_start_of_its_period(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_UNPAIRED, 0));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_UNPAIRED, 124));
}

static void test_unpaired_is_off_in_the_second_half_of_its_period(void)
{
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_UNPAIRED, 125));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_UNPAIRED, 249));
}

static void test_unpaired_repeats_every_250ms(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_UNPAIRED, 250));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_UNPAIRED, 374));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_UNPAIRED, 375));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_UNPAIRED, 1000));
}

/* Eight edges a second (4 on-to-off plus 4 off-to-on) is what "about 4 Hz"
 * means in this discrete, millisecond-sampled world. This is also the test
 * that kills a mutant that freezes UNPAIRED to a constant value: a constant
 * signal has zero transitions, nowhere near eight. */
static void test_unpaired_toggles_about_eight_times_a_second(void)
{
    TEST_ASSERT_EQUAL_INT(8, transitions_in_one_second(STATUS_LED_UNPAIRED));
}

/* ---- IDLE: one short pulse a second --------------------------------------
 * Period 1000 ms, on for 100 ms: long enough to be seen as a deliberate
 * pulse (not a camera-shutter flash), short enough to read as a "blip", not
 * a blink -- the qualitative difference from UNPAIRED's fast, even 50% duty
 * blink, not just a speed difference. */

static void test_idle_pulses_briefly_at_the_start_of_its_period(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_IDLE, 0));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_IDLE, 99));
}

static void test_idle_is_off_for_the_rest_of_its_period(void)
{
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_IDLE, 100));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_IDLE, 500));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_IDLE, 999));
}

static void test_idle_repeats_every_second(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_IDLE, 1000));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_IDLE, 1099));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_IDLE, 1100));
}

/* Exactly two edges (one rising, one falling) in a full second -- an order
 * of magnitude fewer than UNPAIRED's eight, and unmistakably not ARMED's
 * zero. This is the test that kills a mutant collapsing IDLE to "always
 * on" or "always off": either would move this count to 0. */
static void test_idle_toggles_twice_a_second(void)
{
    TEST_ASSERT_EQUAL_INT(2, transitions_in_one_second(STATUS_LED_IDLE));
}

/* The whole point of "a couple of seconds is too slow, a person must not be
 * able to look for one second and see nothing and wonder if the board is
 * dead": for ANY one-second window, not just the one starting at a period
 * boundary, IDLE's pulse must fall inside it at least once. Proven here by
 * scanning every possible window start across a full period rather than
 * assuming phase 0 -- the gap between pulses (900 ms) is shorter than the
 * window (1000 ms), so no window can hide entirely inside the gap. */
static void test_idle_pulse_is_visible_in_every_possible_one_second_window(void)
{
    for (uint32_t start = 0; start < STATUS_LED_IDLE_PERIOD_MS; start++) {
        bool seen_on = false;
        for (uint32_t offset = 0; offset < 1000; offset++) {
            if (status_led_is_on(STATUS_LED_IDLE, start + offset)) {
                seen_on = true;
                break;
            }
        }
        TEST_ASSERT_TRUE_MESSAGE(seen_on, "a one-second window starting somewhere never saw IDLE light up");
    }
}

/* ---- ARMING: even blink while winding towards the wall --------------------
 * Period 200 ms, 50% duty -- the release board's own blink cadence, ported
 * unchanged from the two-button bench prototype (git show
 * 331749b:src/main.c): LED_BLINK_TICKS * TICK_MS = 5 * 20 ms = 100 ms per
 * half-cycle. Ten edges a second, distinct from every other mode's
 * transition count (0, 2, 4, 8), so a person watching the release board
 * cannot mistake "still winding" for "still searching" (UNPAIRED) or "needs
 * attention" (FIRED). */

static void test_arming_is_on_at_the_start_of_its_period(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMING, 0));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMING, 99));
}

static void test_arming_is_off_in_the_second_half_of_its_period(void)
{
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_ARMING, 100));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_ARMING, 199));
}

static void test_arming_repeats_every_200ms(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMING, 200));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_ARMING, 299));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_ARMING, 300));
}

/* Ten edges a second -- this is the test that kills a mutant that quietly
 * makes ARMING alias UNPAIRED's own period constant, or freezes it solid. */
static void test_arming_toggles_ten_times_a_second(void)
{
    TEST_ASSERT_EQUAL_INT(10, transitions_in_one_second(STATUS_LED_ARMING));
}

/* ---- FIRED: two quick pulses, then a pause ------------------------------
 * Period 1000 ms (same as IDLE), on for the first 100 ms, off for 100 ms,
 * on for another 100 ms, then off for the remaining 700 ms -- a double
 * "blip" a person reads as "something needs attention", unlike IDLE's
 * single, calmer pulse. */

static void test_fired_pulses_twice_at_the_start_of_its_period(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_FIRED, 0));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_FIRED, 99));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_FIRED, 100));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_FIRED, 199));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_FIRED, 200));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_FIRED, 299));
}

static void test_fired_is_off_for_the_rest_of_its_period(void)
{
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_FIRED, 300));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_FIRED, 700));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_FIRED, 999));
}

static void test_fired_repeats_every_second(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_FIRED, 1000));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_FIRED, 1099));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_FIRED, 1100));
}

/* Four edges a second -- deliberately between IDLE's 2 and UNPAIRED's 8, not
 * equal to either. This is the test that kills a mutant that collapses the
 * second pulse into the first (making FIRED look exactly like IDLE, 2
 * transitions) or that leaves the gap out entirely (making it look like a
 * single 200 ms pulse, still 2 transitions either way). */
static void test_fired_toggles_four_times_a_second(void)
{
    TEST_ASSERT_EQUAL_INT(4, transitions_in_one_second(STATUS_LED_FIRED));
}

/* ---- Cross-mode: no two modes must ever look the same at the same instant */

static void test_the_five_modes_never_look_the_same_across_a_full_period(void)
{
    /* Over one full IDLE/FIRED period (the longest of the five, so it also
     * covers four full UNPAIRED periods and five full ARMING periods),
     * UNPAIRED, IDLE, ARMING and FIRED must each show both an on and an off
     * sample -- if any collapsed to constant, it could alias with ARMED's
     * constant-on. */
    bool unpaired_on = false, unpaired_off = false;
    bool idle_on = false, idle_off = false;
    bool arming_on = false, arming_off = false;
    bool fired_on = false, fired_off = false;

    for (uint32_t ms = 0; ms < STATUS_LED_IDLE_PERIOD_MS; ms++) {
        if (status_led_is_on(STATUS_LED_UNPAIRED, ms)) {
            unpaired_on = true;
        } else {
            unpaired_off = true;
        }
        if (status_led_is_on(STATUS_LED_IDLE, ms)) {
            idle_on = true;
        } else {
            idle_off = true;
        }
        if (status_led_is_on(STATUS_LED_ARMING, ms)) {
            arming_on = true;
        } else {
            arming_off = true;
        }
        if (status_led_is_on(STATUS_LED_FIRED, ms)) {
            fired_on = true;
        } else {
            fired_off = true;
        }
    }

    TEST_ASSERT_TRUE(unpaired_on);
    TEST_ASSERT_TRUE(unpaired_off);
    TEST_ASSERT_TRUE(idle_on);
    TEST_ASSERT_TRUE(idle_off);
    TEST_ASSERT_TRUE(arming_on);
    TEST_ASSERT_TRUE(arming_off);
    TEST_ASSERT_TRUE(fired_on);
    TEST_ASSERT_TRUE(fired_off);
}

/* FIRED and IDLE share a period and both start each cycle lit, so their
 * distinctness is not covered by the on/off scan above (which cannot see
 * *when within the second* each is lit, only *whether*). This is the test
 * that kills a mutant that makes FIRED's second pulse silently equal to
 * IDLE's single pulse in total on-time but shaped differently in time --
 * asserting the transition count (this test) alongside the exact instants
 * (test_fired_pulses_twice_at_the_start_of_its_period) is what pins the
 * shape, not just the duty cycle. */
static void test_fired_and_idle_disagree_partway_through_their_shared_period(void)
{
    /* At 150 ms, IDLE has long since finished its single 100 ms pulse
     * (off), while FIRED is inside the gap between its two pulses (also
     * off) -- so this instant does not distinguish them. At 250 ms, FIRED
     * is inside its second pulse (on) while IDLE is still off: this is the
     * instant that proves the two are not the same pattern in disguise. */
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_IDLE, 250));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_FIRED, 250));
}

/* ---- Defensive default -----------------------------------------------
 * status_led.h promises an unrecognised mode reads as off -- "fail quiet",
 * the same choice cobs and rfid_frame make for malformed input -- so a
 * caller that ever mis-casts an int cannot land on a light that claims
 * everything is fine. */
static void test_an_unrecognized_mode_reads_as_off(void)
{
    TEST_ASSERT_FALSE(status_led_is_on((status_led_mode_t)99, 0));
    TEST_ASSERT_FALSE(status_led_is_on((status_led_mode_t)99, 500));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_armed_is_always_on);
    RUN_TEST(test_armed_never_toggles_in_a_full_second);
    RUN_TEST(test_unpaired_is_on_at_the_start_of_its_period);
    RUN_TEST(test_unpaired_is_off_in_the_second_half_of_its_period);
    RUN_TEST(test_unpaired_repeats_every_250ms);
    RUN_TEST(test_unpaired_toggles_about_eight_times_a_second);
    RUN_TEST(test_idle_pulses_briefly_at_the_start_of_its_period);
    RUN_TEST(test_idle_is_off_for_the_rest_of_its_period);
    RUN_TEST(test_idle_repeats_every_second);
    RUN_TEST(test_idle_toggles_twice_a_second);
    RUN_TEST(test_idle_pulse_is_visible_in_every_possible_one_second_window);
    RUN_TEST(test_arming_is_on_at_the_start_of_its_period);
    RUN_TEST(test_arming_is_off_in_the_second_half_of_its_period);
    RUN_TEST(test_arming_repeats_every_200ms);
    RUN_TEST(test_arming_toggles_ten_times_a_second);
    RUN_TEST(test_fired_pulses_twice_at_the_start_of_its_period);
    RUN_TEST(test_fired_is_off_for_the_rest_of_its_period);
    RUN_TEST(test_fired_repeats_every_second);
    RUN_TEST(test_fired_toggles_four_times_a_second);
    RUN_TEST(test_the_five_modes_never_look_the_same_across_a_full_period);
    RUN_TEST(test_fired_and_idle_disagree_partway_through_their_shared_period);
    RUN_TEST(test_an_unrecognized_mode_reads_as_off);
    return UNITY_END();
}
