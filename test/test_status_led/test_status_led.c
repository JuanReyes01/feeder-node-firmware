#include <unity.h>

#include "status_led.h"

void setUp(void) {}
void tearDown(void) {}

/* Counts on/off transitions across one full second, sampled every
 * millisecond -- the same resolution a person's eye actually resolves a
 * blink at. This is what makes UNPAIRED, ARMING and FIRED distinguishable "in
 * one second of looking": their transition counts are worlds apart, not just
 * their raw duty cycle. */
static int transitions_in_one_second(status_led_mode_t mode)
{
    int transitions = 0;
    bool prev = status_led_is_on(mode, 0);
    /* <= 1000, not < 1000: without closing the loop at the 1000 ms mark, the
     * transition sitting exactly on the second's boundary (UNPAIRED's 8th
     * edge) is never sampled and the count reads one short. */
    for (uint32_t ms = 1; ms <= 1000; ms++) {
        bool now = status_led_is_on(mode, ms);
        if (now != prev) {
            transitions++;
        }
        prev = now;
    }
    return transitions;
}

/* True if the two modes disagree at some instant within a full second --
 * the raw "a person could tell these apart" test, used below to check every
 * pair in each board's own vocabulary rather than one-off spot checks. */
static bool modes_ever_differ_within_one_second(status_led_mode_t a, status_led_mode_t b)
{
    for (uint32_t ms = 0; ms <= 1000; ms++) {
        if (status_led_is_on(a, ms) != status_led_is_on(b, ms)) {
            return true;
        }
    }
    return false;
}

static void assert_vocabulary_is_pairwise_distinguishable(const status_led_mode_t *modes, size_t count)
{
    for (size_t i = 0; i < count; i++) {
        for (size_t j = i + 1; j < count; j++) {
            TEST_ASSERT_TRUE_MESSAGE(
                modes_ever_differ_within_one_second(modes[i], modes[j]),
                "two modes in the same board's own vocabulary never differ across a full "
                "second -- a person watching that board's LED could not tell them apart");
        }
    }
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

/* ---- CONNECTED: the reader's solid ----------------------------------------
 * The reader carries the antenna and has no armed state of its own to
 * report -- see STATUS_LED_ARMED's own doc comment in status_led.h for the
 * full argument. CONNECTED reuses ARMED's exact solid-on arithmetic, on
 * purpose: reader code asking for STATUS_LED_CONNECTED reads honestly at its
 * own call site, instead of writing `mode = STATUS_LED_ARMED` for a concept
 * this board does not have. The two enumerators are deliberately NOT required
 * to be distinguishable from each other -- they are never lit by the same
 * board, let alone at the same time -- so there is no pairwise test between
 * them the way there is between modes that share a single board's
 * vocabulary (see the pairwise-distinguishability tests further down). */

static void test_connected_is_always_on(void)
{
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_CONNECTED, 0));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_CONNECTED, 1));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_CONNECTED, 999));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_CONNECTED, 1000));
    TEST_ASSERT_TRUE(status_led_is_on(STATUS_LED_CONNECTED, 3600000));
}

static void test_connected_never_toggles_in_a_full_second(void)
{
    TEST_ASSERT_EQUAL_INT(0, transitions_in_one_second(STATUS_LED_CONNECTED));
}

/* Pins the deliberate aliasing itself as a property, not just an implication
 * of the two tests above: if a future change ever "fixes" CONNECTED to look
 * different from ARMED without reading the comment explaining why they are
 * the same on purpose, this is the test that stops it and points back here. */
static void test_connected_and_armed_share_the_identical_solid_pattern_by_design(void)
{
    for (uint32_t ms = 0; ms <= 1000; ms++) {
        TEST_ASSERT_EQUAL_INT(status_led_is_on(STATUS_LED_ARMED, ms),
                               status_led_is_on(STATUS_LED_CONNECTED, ms));
    }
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

/* ---- OFF: connected and idle, genuinely dark ------------------------------
 * Replaces this component's original once-a-second IDLE pulse. That pulse
 * existed so "alive and idle" could not be mistaken for "off or dead" -- but
 * it had the opposite problem in the field: an operator standing at the trap
 * reads ANY blinking as "something is happening", and a connected, resting
 * trap is not. OFF is this project's own earlier bench prototype's answer
 * (git show 331749b:src/main.c: "Off while idle, blinking while the trap
 * arms, solid once armed"), and it is what frees ARMED's solid light to mean
 * only "armed" on the release board -- see STATUS_LED_ARMED's own doc
 * comment in status_led.h. UNPAIRED's fast blink already owns "something is
 * wrong, still searching", so a dark, connected-idle release and a
 * still-hunting-for-its-peer one stay tellable apart the same way every
 * other pair in this vocabulary does -- proven generically by
 * test_release_vocabulary_is_pairwise_distinguishable below, not by a
 * one-off comparison here. */

static void test_off_is_always_off(void)
{
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_OFF, 0));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_OFF, 1));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_OFF, 999));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_OFF, 1000));
    TEST_ASSERT_FALSE(status_led_is_on(STATUS_LED_OFF, 3600000));
}

static void test_off_never_toggles_in_a_full_second(void)
{
    TEST_ASSERT_EQUAL_INT(0, transitions_in_one_second(STATUS_LED_OFF));
}

/* This is the test the whole vocabulary rework exists to enforce: a release
 * board that is connected and idle asks for STATUS_LED_OFF, and if that
 * mode's arithmetic ever drifted towards STATUS_LED_ARMED's solid-on --
 * whether by a copy-paste case fallthrough or a flipped boolean -- a resting,
 * unarmed trap would look primed to fire from across a clearing. Sampling
 * across a full second (not one spot check) is what catches a mutant that
 * only breaks a single boundary sample while passing everywhere else. The
 * mutation this kills concretely: changing status_led.c's
 * `case STATUS_LED_OFF: return false;` to fall through into
 * `case STATUS_LED_ARMED:` (or any change that makes OFF return true at any
 * instant). */
static void test_connected_idle_never_reads_as_solid_as_armed(void)
{
    for (uint32_t ms = 0; ms <= 1000; ms++) {
        TEST_ASSERT_FALSE_MESSAGE(status_led_is_on(STATUS_LED_OFF, ms),
            "STATUS_LED_OFF lit up -- a connected, idle trap must never look armed");
    }
}

/* ---- ARMING: even blink while winding towards the wall --------------------
 * Period 200 ms, 50% duty -- the release board's own blink cadence, ported
 * unchanged from the two-button bench prototype (git show
 * 331749b:src/main.c): LED_BLINK_TICKS * TICK_MS = 5 * 20 ms = 100 ms per
 * half-cycle. Ten edges a second, distinct from every other mode's
 * transition count, so a person watching the release board cannot mistake
 * "still winding" for "still searching" (UNPAIRED) or "needs attention"
 * (FIRED). */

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

/* ---- FIRED: two quick pulses, then a pause (release only) -----------------
 * Period 1000 ms, on for the first 100 ms, off for 100 ms, on for another
 * 100 ms, then off for the remaining 700 ms -- a double "blip" a person
 * reads as "something needs attention". This mode now belongs to the
 * release board alone: the reader's own LED no longer mirrors the trap
 * cycle at all (it shows link health only -- see STATUS_LED_CONNECTED), so
 * FIRED is requested by exactly one call site, apps/release/main.c's own
 * update_status_led(). */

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

/* Four edges a second -- deliberately between OFF/ARMED's 0 and UNPAIRED's 8,
 * not equal to either. This is the test that kills a mutant that collapses
 * the second pulse into the first (making FIRED look like a single 100 ms
 * blip) or that leaves the gap out entirely (a single 200 ms pulse, still 2
 * transitions either way). */
static void test_fired_toggles_four_times_a_second(void)
{
    TEST_ASSERT_EQUAL_INT(4, transitions_in_one_second(STATUS_LED_FIRED));
}

/* ---- Cross-mode: no two modes in the same board's vocabulary may look
 * the same -----------------------------------------------------------------
 * Each board only ever asks for modes from its own vocabulary, never the
 * other's, so distinguishability only needs to hold WITHIN a vocabulary, not
 * across the full enum (STATUS_LED_ARMED and STATUS_LED_CONNECTED are
 * exempt from this by design -- see their own tests above). This extends
 * the property the previous version of this file checked ad hoc (each
 * blinking mode shows both an on and an off sample, so none could silently
 * freeze and alias ARMED's constant-on) into a real pairwise check across
 * every mode a given board can actually display -- catching, among other
 * things, the exact "connected-idle looks armed" mutation
 * test_connected_idle_never_reads_as_solid_as_armed already names, from a
 * different angle. */

static void test_release_vocabulary_is_pairwise_distinguishable(void)
{
    const status_led_mode_t release_modes[] = {
        STATUS_LED_UNPAIRED,
        STATUS_LED_OFF,
        STATUS_LED_ARMING,
        STATUS_LED_ARMED,
        STATUS_LED_FIRED,
    };
    assert_vocabulary_is_pairwise_distinguishable(release_modes, sizeof(release_modes) / sizeof(release_modes[0]));
}

static void test_reader_vocabulary_is_pairwise_distinguishable(void)
{
    const status_led_mode_t reader_modes[] = {
        STATUS_LED_UNPAIRED,
        STATUS_LED_CONNECTED,
    };
    assert_vocabulary_is_pairwise_distinguishable(reader_modes, sizeof(reader_modes) / sizeof(reader_modes[0]));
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
    RUN_TEST(test_connected_is_always_on);
    RUN_TEST(test_connected_never_toggles_in_a_full_second);
    RUN_TEST(test_connected_and_armed_share_the_identical_solid_pattern_by_design);
    RUN_TEST(test_unpaired_is_on_at_the_start_of_its_period);
    RUN_TEST(test_unpaired_is_off_in_the_second_half_of_its_period);
    RUN_TEST(test_unpaired_repeats_every_250ms);
    RUN_TEST(test_unpaired_toggles_about_eight_times_a_second);
    RUN_TEST(test_off_is_always_off);
    RUN_TEST(test_off_never_toggles_in_a_full_second);
    RUN_TEST(test_connected_idle_never_reads_as_solid_as_armed);
    RUN_TEST(test_arming_is_on_at_the_start_of_its_period);
    RUN_TEST(test_arming_is_off_in_the_second_half_of_its_period);
    RUN_TEST(test_arming_repeats_every_200ms);
    RUN_TEST(test_arming_toggles_ten_times_a_second);
    RUN_TEST(test_fired_pulses_twice_at_the_start_of_its_period);
    RUN_TEST(test_fired_is_off_for_the_rest_of_its_period);
    RUN_TEST(test_fired_repeats_every_second);
    RUN_TEST(test_fired_toggles_four_times_a_second);
    RUN_TEST(test_release_vocabulary_is_pairwise_distinguishable);
    RUN_TEST(test_reader_vocabulary_is_pairwise_distinguishable);
    RUN_TEST(test_an_unrecognized_mode_reads_as_off);
    return UNITY_END();
}
