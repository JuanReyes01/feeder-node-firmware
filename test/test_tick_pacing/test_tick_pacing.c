/* tick_pacing component tests.
 *
 * See tick_pacing.h's own header comment for the incident this file
 * exists to pin: apps/gateway/main.c's real, on-hardware watchdog panic,
 * traced to a 5 ms delay that silently rounded down to zero ticks at this
 * project's 100 Hz FreeRTOS tick rate.
 */
#include <unity.h>

#include "tick_pacing.h"

void setUp(void) {}
void tearDown(void) {}

/* ---- The incident itself, pinned exactly ----------------------------------
 * Kill: any rounding other than plain truncating integer division (e.g.
 * rounding to nearest, or rounding up) makes this return something other
 * than 0 -- confirmed live. This is the literal arithmetic that broke a
 * real gateway on real hardware; it must never silently start rounding up
 * and hiding the same mistake at some OTHER millisecond value instead. */
static void test_five_ms_at_100_hz_is_the_exact_incident_zero_ticks(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, tick_pacing_ms_to_ticks(5, 100));
}

/* Kill: an implementation that special-cases "0 ticks is fine" (e.g.
 * always returns true) makes this true instead of false -- confirmed
 * live. This is the actual bug, expressed as the yes/no question a caller
 * choosing a constant needs answered. */
static void test_the_incident_value_does_not_yield_a_real_tick(void)
{
    TEST_ASSERT_FALSE(tick_pacing_yields_at_least_one_tick(5, 100));
}

/* ---- The fixed value: apps/gateway/main.c's own GATEWAY_LOOP_IDLE_MS ------ */

/* Kill: an off-by-one in the truncation (e.g. `+ 1` tacked onto the
 * division) makes this something other than 2 -- confirmed live. */
static void test_twenty_ms_at_100_hz_is_two_ticks(void)
{
    TEST_ASSERT_EQUAL_UINT32(2, tick_pacing_ms_to_ticks(20, 100));
}

static void test_the_chosen_fix_value_yields_a_real_tick(void)
{
    TEST_ASSERT_TRUE(tick_pacing_yields_at_least_one_tick(20, 100));
}

/* ---- The exact floor: one full tick's worth of milliseconds, and one
 * millisecond short of it ----------------------------------------------- */

/* Kill: a `>` instead of `>=` (or an off-by-one elsewhere in the
 * comparison this predicate is built on) makes this false instead of
 * true -- confirmed live. 10 ms at 100 Hz is EXACTLY one tick
 * (portTICK_PERIOD_MS), the smallest value that must still count as
 * "yields". */
static void test_exactly_one_ticks_worth_of_ms_still_yields(void)
{
    TEST_ASSERT_EQUAL_UINT32(1, tick_pacing_ms_to_ticks(10, 100));
    TEST_ASSERT_TRUE(tick_pacing_yields_at_least_one_tick(10, 100));
}

/* Kill: truncation implemented as rounding (nearest or up) makes this
 * wrongly yield a real tick -- confirmed live. One millisecond short of a
 * full tick must still truncate down to zero, not round up to it. */
static void test_one_ms_short_of_a_full_tick_does_not_yield(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, tick_pacing_ms_to_ticks(9, 100));
    TEST_ASSERT_FALSE(tick_pacing_yields_at_least_one_tick(9, 100));
}

/* ---- Zero is always zero, at any tick rate -------------------------------- */

/* Kill: a division-by-zero guard or a default that treats ms == 0 as
 * "immediate, so it must yield" makes either assertion below fail --
 * confirmed live. A zero-length delay is never a real wait, at any tick
 * rate. */
static void test_zero_ms_is_always_zero_ticks_regardless_of_tick_rate(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, tick_pacing_ms_to_ticks(0, 100));
    TEST_ASSERT_EQUAL_UINT32(0, tick_pacing_ms_to_ticks(0, 1000));
    TEST_ASSERT_FALSE(tick_pacing_yields_at_least_one_tick(0, 100));
}

/* ---- Genuinely parameterized on tick_hz, not hardcoded to 100 ------------- */

/* Kill: an implementation that hardcodes 100 (or configTICK_RATE_HZ's
 * default) instead of actually using its own tick_hz parameter makes this
 * fail, since 1 ms at 1000 Hz is exactly one tick even though the SAME
 * 1 ms at 100 Hz (this project's real tick rate) is zero -- confirmed
 * live. A higher tick rate genuinely lowers the floor; this component
 * must reflect that, not assume this project's own current configuration
 * forever. */
static void test_a_higher_tick_rate_lowers_the_floor(void)
{
    TEST_ASSERT_EQUAL_UINT32(0, tick_pacing_ms_to_ticks(1, 100));
    TEST_ASSERT_EQUAL_UINT32(1, tick_pacing_ms_to_ticks(1, 1000));
    TEST_ASSERT_FALSE(tick_pacing_yields_at_least_one_tick(1, 100));
    TEST_ASSERT_TRUE(tick_pacing_yields_at_least_one_tick(1, 1000));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_five_ms_at_100_hz_is_the_exact_incident_zero_ticks);
    RUN_TEST(test_the_incident_value_does_not_yield_a_real_tick);
    RUN_TEST(test_twenty_ms_at_100_hz_is_two_ticks);
    RUN_TEST(test_the_chosen_fix_value_yields_a_real_tick);
    RUN_TEST(test_exactly_one_ticks_worth_of_ms_still_yields);
    RUN_TEST(test_one_ms_short_of_a_full_tick_does_not_yield);
    RUN_TEST(test_zero_ms_is_always_zero_ticks_regardless_of_tick_rate);
    RUN_TEST(test_a_higher_tick_rate_lowers_the_floor);
    return UNITY_END();
}
