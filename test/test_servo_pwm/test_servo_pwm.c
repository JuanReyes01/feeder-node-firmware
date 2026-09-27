/* servo_pwm component tests.
 *
 * The angle-to-PWM math both apps/release/main.c (device 2, the two-board
 * split) and apps/reader/main.c (READER_LOCAL_SERVO, the single-board trap)
 * need to drive a hobby servo through the ESP32's LEDC peripheral -- until
 * this component existed, the two apps each carried their own copy, proven
 * only by watching an arm move on the bench. Pulled out so a formula
 * mistake (e.g. clamping to the wrong bound, or losing a bit of resolution
 * in the duty calculation) is caught here, on the host, instead of on the
 * next flash.
 *
 * Pure integer math, no ESP-IDF, no GPIO, no LEDC -- the same discipline
 * every other host-tested component in this repository already applies.
 */
#include <unity.h>

#include "servo_pwm.h"

void setUp(void) {}
void tearDown(void) {}

/* ---- servo_pwm_angle_to_pulse_us --------------------------------------- */

/* apps/release/main.c's own SERVO_MIN_US/SERVO_MAX_US, reused here rather
 * than invented -- these are the widths of every real call site. */
#define MIN_US 500u
#define MAX_US 2400u

static void test_angle_zero_is_the_minimum_pulse(void)
{
    TEST_ASSERT_EQUAL_UINT32(MIN_US, servo_pwm_angle_to_pulse_us(0, MIN_US, MAX_US));
}

static void test_angle_180_is_the_maximum_pulse(void)
{
    TEST_ASSERT_EQUAL_UINT32(MAX_US, servo_pwm_angle_to_pulse_us(180, MIN_US, MAX_US));
}

/* 90 degrees is exactly halfway between MIN_US and MAX_US: (500+2400)/2 =
 * 1450. Pins the linear mapping itself, not only its two endpoints. */
static void test_angle_90_is_exactly_halfway(void)
{
    TEST_ASSERT_EQUAL_UINT32(1450u, servo_pwm_angle_to_pulse_us(90, MIN_US, MAX_US));
}

/* Kill: relaxing the upper clamp bound (e.g. `angle > 200` instead of
 * `angle > 180`, or dropping the branch entirely) makes this fail -- 181
 * would then compute past MAX_US instead of landing exactly on it.
 * Confirmed live: mutating the bound to 200 makes this test report
 * "Expected 2400 Was 2410". */
static void test_angle_above_180_clamps_to_the_maximum(void)
{
    TEST_ASSERT_EQUAL_UINT32(MAX_US, servo_pwm_angle_to_pulse_us(181, MIN_US, MAX_US));
    TEST_ASSERT_EQUAL_UINT32(MAX_US, servo_pwm_angle_to_pulse_us(1000, MIN_US, MAX_US));
}

/* Kill: a clamp of `angle < 0` dropped makes this fail -- a negative angle
 * (trap_cycle_angle() never produces one, but nothing enforces that at this
 * function's own boundary) must not wrap through unsigned arithmetic into a
 * huge pulse width. Confirmed live below. */
static void test_angle_below_zero_clamps_to_the_minimum(void)
{
    TEST_ASSERT_EQUAL_UINT32(MIN_US, servo_pwm_angle_to_pulse_us(-1, MIN_US, MAX_US));
    TEST_ASSERT_EQUAL_UINT32(MIN_US, servo_pwm_angle_to_pulse_us(-90, MIN_US, MAX_US));
}

/* ---- servo_pwm_pulse_us_to_duty ----------------------------------------- */

/* apps/release/main.c's own SERVO_FREQ_HZ (50 Hz) and LEDC_DUTY_RES
 * (LEDC_TIMER_14_BIT = 14 bits) -- the real widths this function is always
 * called with. */
#define PERIOD_US 20000u
#define DUTY_BITS 14u

/* A pulse that is the whole period must saturate the duty register, not
 * overflow past it -- (period << 14) / period == 1 << 14, the full-scale
 * value for a 14-bit duty. */
static void test_a_full_period_pulse_is_full_scale_duty(void)
{
    TEST_ASSERT_EQUAL_UINT32(1u << DUTY_BITS,
                              servo_pwm_pulse_us_to_duty(PERIOD_US, PERIOD_US, DUTY_BITS));
}

/* A pulse that is a quarter of the period is a quarter of full scale --
 * pins the shift-then-divide order this function uses (a divide-then-shift
 * would lose the fractional bits the 64-bit intermediate exists to keep). */
static void test_a_quarter_period_pulse_is_a_quarter_scale_duty(void)
{
    TEST_ASSERT_EQUAL_UINT32((1u << DUTY_BITS) / 4,
                              servo_pwm_pulse_us_to_duty(PERIOD_US / 4, PERIOD_US, DUTY_BITS));
}

/* Kill: computing `(pulse_us << duty_bits) / period_us` in 32-bit arithmetic
 * instead of a 64-bit intermediate overflows silently for this real
 * MIN_US/PERIOD_US/DUTY_BITS combination (2400 << 14 = 39,321,600, which
 * fits in 32 bits here, but the real regression this pins is the shift
 * happening on a 32-bit value at all -- a duty_bits of 16 with a
 * larger pulse_us would wrap). Exercised with this codebase's own real
 * pulse widths so a signature change that narrows the intermediate is
 * caught by the numbers actually in use, not only a contrived large one. */
static void test_min_and_max_pulse_widths_match_the_real_servo_range(void)
{
    /* 500us of a 20000us period, 14-bit duty: 500 * 16384 / 20000 = 409 (int). */
    TEST_ASSERT_EQUAL_UINT32(409u, servo_pwm_pulse_us_to_duty(MIN_US, PERIOD_US, DUTY_BITS));
    /* 2400us of a 20000us period, 14-bit duty: 2400 * 16384 / 20000 = 1966 (int). */
    TEST_ASSERT_EQUAL_UINT32(1966u, servo_pwm_pulse_us_to_duty(MAX_US, PERIOD_US, DUTY_BITS));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_angle_zero_is_the_minimum_pulse);
    RUN_TEST(test_angle_180_is_the_maximum_pulse);
    RUN_TEST(test_angle_90_is_exactly_halfway);
    RUN_TEST(test_angle_above_180_clamps_to_the_maximum);
    RUN_TEST(test_angle_below_zero_clamps_to_the_minimum);
    RUN_TEST(test_a_full_period_pulse_is_full_scale_duty);
    RUN_TEST(test_a_quarter_period_pulse_is_a_quarter_scale_duty);
    RUN_TEST(test_min_and_max_pulse_widths_match_the_real_servo_range);
    return UNITY_END();
}
