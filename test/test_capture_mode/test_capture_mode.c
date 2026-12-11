/* capture_mode component tests.
 *
 * Times are UTC. PAUSE_AT is 22:00 UTC = 17:00 in Colombia (UTC-5), the
 * CICG's default, so the cases below read as a day at the finca: 16:59 local
 * is 21:59 UTC, the next local morning is the next UTC day.
 */
#include <unity.h>

#include "capture_mode.h"

void setUp(void) {}
void tearDown(void) {}

#define DAY0 1796601600u /* 2026-12-07 00:00:00 UTC, day 20794 */
#define DAY0_NUMBER 20794u
#define AT(day, h, m) ((uint32_t)(DAY0 + (uint32_t)(day) * 86400u + (uint32_t)(h) * 3600u + (uint32_t)(m) * 60u))
#define PAUSE_AT (22u * 60u)

static capture_mode_t capturing_with_pause(void)
{
    capture_mode_t cm;
    capture_mode_init(&cm);
    /* Resumed in the morning (10:00 local = 15:00 UTC), before the pause. */
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_ON, PAUSE_AT, true, AT(0, 15, 0)));
    return cm;
}

/* ---- init / restore ----------------------------------------------------- */

static void test_a_new_trap_starts_paused_with_no_automatic_pause(void)
{
    capture_mode_t cm;
    capture_mode_init(&cm);
    TEST_ASSERT_FALSE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_EQUAL_UINT16(CAPTURE_MODE_NO_PAUSE, cm.pause_at_min);
    TEST_ASSERT_EQUAL_UINT32(0, cm.handled_day);
}

static void test_restore_keeps_what_was_stored(void)
{
    capture_mode_t cm;
    capture_mode_restore(&cm, true, PAUSE_AT, DAY0_NUMBER);
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_EQUAL_UINT16(PAUSE_AT, cm.pause_at_min);
    TEST_ASSERT_EQUAL_UINT32(DAY0_NUMBER, cm.handled_day);
}

static void test_restore_reads_a_corrupt_pause_time_as_none(void)
{
    capture_mode_t cm;
    capture_mode_restore(&cm, true, 1440, 0);
    TEST_ASSERT_EQUAL_UINT16(CAPTURE_MODE_NO_PAUSE, cm.pause_at_min);
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
}

/* ---- apply -------------------------------------------------------------- */

static void test_resume_and_pause_change_only_capturing(void)
{
    capture_mode_t cm;
    capture_mode_init(&cm);
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_ON, CAPTURE_MODE_NO_PAUSE, false, 0));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_PAUSE, CAPTURE_MODE_NO_PAUSE, false, 0));
    TEST_ASSERT_FALSE(capture_mode_is_capturing(&cm));
}

static void test_the_same_command_twice_is_unchanged(void)
{
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_UNCHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_ON, PAUSE_AT, true, AT(0, 15, 5)));
}

static void test_keep_changes_the_schedule_and_not_capturing(void)
{
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_KEEP, 23u * 60u, true, AT(0, 15, 5)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_EQUAL_UINT16(23u * 60u, cm.pause_at_min);
}

static void test_invalid_values_change_nothing(void)
{
    capture_mode_t cm = capturing_with_pause();
    const capture_mode_t before = cm;
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_INVALID,
                          capture_mode_apply(&cm, 2, PAUSE_AT, true, AT(0, 15, 5)));
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_INVALID,
                          capture_mode_apply(&cm, CAPTURE_MODE_PAUSE, 1440, true, AT(0, 15, 5)));
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_INVALID,
                          capture_mode_apply(&cm, CAPTURE_MODE_PAUSE, 0xFFFE, true, AT(0, 15, 5)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_EQUAL_UINT16(before.pause_at_min, cm.pause_at_min);
    TEST_ASSERT_EQUAL_UINT32(before.handled_day, cm.handled_day);
}

static void test_minute_1439_and_zero_are_valid_pause_times(void)
{
    capture_mode_t cm;
    capture_mode_init(&cm);
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_KEEP, 1439, false, 0));
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_KEEP, 0, false, 0));
}

/* ---- the daily pause ---------------------------------------------------- */

static void test_pauses_at_the_pause_time_and_not_a_minute_before(void)
{
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, true, AT(0, 21, 59)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(0, 22, 0)));
    TEST_ASSERT_FALSE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_EQUAL_UINT32(DAY0_NUMBER, cm.handled_day);
}

static void test_pauses_only_once_a_day(void)
{
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(0, 22, 0)));
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, true, AT(0, 22, 1)));
}

static void test_a_resume_after_the_pause_holds_for_the_rest_of_the_day(void)
{
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(0, 22, 0)));
    /* The operator resumes at 18:00 local (23:00 UTC). */
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_ON, PAUSE_AT, true, AT(0, 23, 0)));
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, true, AT(0, 23, 30)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    /* Next local morning (next UTC day) it still captures; it pauses again
     * at that day's pause time. */
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, true, AT(1, 13, 0)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(1, 22, 0)));
}

static void test_a_resume_after_the_pause_survives_a_reboot(void)
{
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(0, 22, 0)));
    capture_mode_apply(&cm, CAPTURE_MODE_ON, PAUSE_AT, true, AT(0, 23, 0));

    capture_mode_t rebooted;
    capture_mode_restore(&rebooted, cm.capturing, cm.pause_at_min, cm.handled_day);
    TEST_ASSERT_FALSE(capture_mode_tick(&rebooted, true, AT(0, 23, 10)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&rebooted));
}

static void test_a_resume_before_the_pause_still_pauses_that_day(void)
{
    capture_mode_t cm;
    capture_mode_init(&cm);
    capture_mode_apply(&cm, CAPTURE_MODE_ON, PAUSE_AT, true, AT(0, 21, 30));
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(0, 22, 0)));
}

static void test_a_trap_that_was_off_at_the_pause_time_pauses_when_it_is_back(void)
{
    capture_mode_t cm = capturing_with_pause();
    capture_mode_t rebooted;
    capture_mode_restore(&rebooted, cm.capturing, cm.pause_at_min, cm.handled_day);
    TEST_ASSERT_TRUE(capture_mode_tick(&rebooted, true, AT(0, 23, 45)));
    TEST_ASSERT_FALSE(capture_mode_is_capturing(&rebooted));
}

static void test_nothing_happens_without_a_trusted_clock(void)
{
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, false, AT(0, 22, 30)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
}

static void test_no_pause_time_never_pauses(void)
{
    capture_mode_t cm;
    capture_mode_init(&cm);
    capture_mode_apply(&cm, CAPTURE_MODE_ON, CAPTURE_MODE_NO_PAUSE, true, AT(0, 15, 0));
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, true, AT(0, 23, 59)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
}

static void test_a_paused_trap_is_left_alone(void)
{
    capture_mode_t cm;
    capture_mode_init(&cm);
    capture_mode_apply(&cm, CAPTURE_MODE_KEEP, PAUSE_AT, true, AT(0, 15, 0));
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, true, AT(0, 22, 30)));
}

static void test_a_schedule_resend_after_the_pause_time_does_not_cancel_the_pause(void)
{
    /* The station re-syncs the schedule (KEEP, same time) at 17:30 local,
     * before the trap's own tick saw 22:00 UTC: today's pause still runs. */
    capture_mode_t cm = capturing_with_pause();
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_UNCHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_KEEP, PAUSE_AT, true, AT(0, 22, 30)));
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(0, 22, 30)));
}

static void test_a_new_pause_time_set_after_it_has_passed_does_not_pause_today(void)
{
    /* Setting "17:00" at 18:00 must not pause a capturing trap on the spot. */
    capture_mode_t cm;
    capture_mode_init(&cm);
    capture_mode_apply(&cm, CAPTURE_MODE_ON, CAPTURE_MODE_NO_PAUSE, true, AT(0, 15, 0));
    TEST_ASSERT_EQUAL_INT(CAPTURE_MODE_CHANGED,
                          capture_mode_apply(&cm, CAPTURE_MODE_KEEP, PAUSE_AT, true, AT(0, 23, 0)));
    TEST_ASSERT_FALSE(capture_mode_tick(&cm, true, AT(0, 23, 1)));
    TEST_ASSERT_TRUE(capture_mode_is_capturing(&cm));
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(1, 22, 0)));
}

static void test_a_clock_that_jumped_back_pauses_again_rather_than_never(void)
{
    capture_mode_t cm;
    /* handled_day was set while the clock read a day far in the future. */
    capture_mode_restore(&cm, true, PAUSE_AT, DAY0_NUMBER + 400);
    TEST_ASSERT_TRUE(capture_mode_tick(&cm, true, AT(0, 22, 0)));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_new_trap_starts_paused_with_no_automatic_pause);
    RUN_TEST(test_restore_keeps_what_was_stored);
    RUN_TEST(test_restore_reads_a_corrupt_pause_time_as_none);
    RUN_TEST(test_resume_and_pause_change_only_capturing);
    RUN_TEST(test_the_same_command_twice_is_unchanged);
    RUN_TEST(test_keep_changes_the_schedule_and_not_capturing);
    RUN_TEST(test_invalid_values_change_nothing);
    RUN_TEST(test_minute_1439_and_zero_are_valid_pause_times);
    RUN_TEST(test_pauses_at_the_pause_time_and_not_a_minute_before);
    RUN_TEST(test_pauses_only_once_a_day);
    RUN_TEST(test_a_resume_after_the_pause_holds_for_the_rest_of_the_day);
    RUN_TEST(test_a_resume_after_the_pause_survives_a_reboot);
    RUN_TEST(test_a_resume_before_the_pause_still_pauses_that_day);
    RUN_TEST(test_a_trap_that_was_off_at_the_pause_time_pauses_when_it_is_back);
    RUN_TEST(test_nothing_happens_without_a_trusted_clock);
    RUN_TEST(test_no_pause_time_never_pauses);
    RUN_TEST(test_a_paused_trap_is_left_alone);
    RUN_TEST(test_a_schedule_resend_after_the_pause_time_does_not_cancel_the_pause);
    RUN_TEST(test_a_new_pause_time_set_after_it_has_passed_does_not_pause_today);
    RUN_TEST(test_a_clock_that_jumped_back_pauses_again_rather_than_never);
    return UNITY_END();
}
