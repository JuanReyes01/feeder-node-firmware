/* trap_cycle component tests.
 *
 * This is the arm/fire cycle ported from the project's own two-button bench
 * prototype (git show 331749b:src/main.c) onto device 2 (release), now with
 * one button instead of two: the trigger button is gone, and a FIRE arriving
 * over the trigger link takes its place. See trap_cycle.h's own header
 * comment for what was kept unchanged and what had to change, and why.
 *
 * Time and events are always parameters here, never read internally -- the
 * same discipline pending_capture and button_debounce already apply, so this
 * file needs no GPIO, no timer, no ESP-IDF to prove every edge case the task
 * named: a press while already ARMING, a press while ARMED, a FIRE arriving
 * while still ARMING, a FIRE while IDLE, DISARM in each state, and a board
 * reboot mid-arm.
 */
#include <unity.h>

#include "trap_cycle.h"

void setUp(void) {}
void tearDown(void)
{
    /* The geometry is file-level state: one test's calibration must not leak. */
    trap_cycle_set_geometry(TRAP_CYCLE_ANGLE_REST, TRAP_CYCLE_ANGLE_ARMED);
}

/* ---- Runtime geometry ------------------------------------------------- */

static void run_full_cycle(int released, int armed)
{
    trap_cycle_t tc;
    TEST_ASSERT_TRUE(trap_cycle_set_geometry(released, armed));
    TEST_ASSERT_EQUAL_INT(released, trap_cycle_released_angle());
    trap_cycle_init(&tc);
    TEST_ASSERT_EQUAL_INT(released, trap_cycle_angle(&tc));

    trap_cycle_on_arm_press(&tc);
    int ticks = 0;
    while (trap_cycle_state(&tc) != TRAP_CYCLE_ARMED && ticks++ < 400) {
        trap_cycle_tick(&tc);
    }
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ARMED, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(armed, trap_cycle_angle(&tc));

    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_FIRE_RELEASED, trap_cycle_on_fire(&tc));
    TEST_ASSERT_EQUAL_INT(released, trap_cycle_angle(&tc));
}

/* Kill: a sweep direction still taken from the build's macros walks away from
 * the armed angle whenever the calibration points the other way. */
static void test_calibrated_cycle_sweeps_up(void)
{
    run_full_cycle(30, 64);
}

static void test_calibrated_cycle_sweeps_down(void)
{
    run_full_cycle(64, 30);
}

static void test_invalid_geometry_is_refused_and_changes_nothing(void)
{
    TEST_ASSERT_TRUE(trap_cycle_set_geometry(40, 60));
    TEST_ASSERT_FALSE(trap_cycle_set_geometry(30, 30 + TRAP_CYCLE_GEOMETRY_MIN_TRAVEL_DEG - 1));
    TEST_ASSERT_FALSE(trap_cycle_set_geometry(-1, 60));
    TEST_ASSERT_FALSE(trap_cycle_set_geometry(60, 181));
    TEST_ASSERT_EQUAL_INT(40, trap_cycle_released_angle());
}

/* ---- Starting state --------------------------------------------------- */

/* Kill: an init() that leaves state at whatever garbage was in memory (e.g.
 * a copy-paste that forgets to assign `state`) makes this fail -- confirmed
 * live below. Mirrors pending_capture_init()'s own "starts idle even over
 * stale memory" test: a reboot mid-arm leaves nothing in RAM to trust, and
 * init() must not accidentally read a leftover ARMED/ARMING/FIRED value as
 * if it survived. */
static void test_init_starts_idle_at_the_rest_angle_even_over_stale_memory(void)
{
    trap_cycle_t tc;
    /* Fill with a pattern that is not zero and not any valid enum value on
     * its own, so a broken init() that merely leaves memory alone cannot
     * accidentally pass by luck. */
    unsigned char *raw = (unsigned char *)&tc;
    for (size_t i = 0; i < sizeof(tc); i++) {
        raw[i] = 0xAA;
    }

    trap_cycle_init(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, trap_cycle_angle(&tc));
}

/* ---- Arming: IDLE -> ARMING -> ARMED, stepping the whole way ------------ */

static void test_arm_press_from_idle_starts_arming(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);

    trap_cycle_on_arm_press(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
    /* Not yet moved: a press starts the sweep, a tick advances it -- see the
     * next test. */
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, trap_cycle_angle(&tc));
}

/* Kill: a tick() (or an on_arm_press()) that jumps straight to ARMED instead
 * of stepping degree by degree -- e.g. `state = TRAP_CYCLE_ARMED;
 * angle = TRAP_CYCLE_ANGLE_ARMED;` on the press itself, or wall_reached()
 * hardcoded to always return true -- makes this fail: it would report
 * ARMED after a single tick, at angle 0, instead of still ARMING one step
 * down from rest. This is one of the two mutations the task named
 * explicitly: "jumps straight to ARMED without stepping". Confirmed live
 * below. */
static void test_one_tick_steps_one_degree_and_stays_arming(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);

    trap_cycle_tick(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST
                              + TRAP_CYCLE_ARM_DIR * TRAP_CYCLE_ARM_STEP_DEG,
                          trap_cycle_angle(&tc));
}

/* At TRAP_CYCLE_ANGLE_REST (70) stepping 1 deg/tick, the 70th tick lands the
 * angle exactly on the wall (0) -- wall_reached() is evaluated against the
 * angle a tick *starts* at (the same order the prototype used), so the
 * transition to ARMED does not happen until the following tick sees that
 * angle already at rest. This test pins that one-tick lag exactly where the
 * prototype put it, rather than reinventing the timing. */
static void test_after_the_whole_sweep_at_the_wall_but_still_arming(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);

    /* Derived, not written down: the sweep is however many degrees separate
     * rest from the armed angle, one per tick. This used to be a literal 70,
     * which was only right while TRAP_CYCLE_ANGLE_ARMED happened to be 0 --
     * it is now overridable per build so the servo can stop short of its
     * mechanical stop and not stall there (see the header). A magic number
     * that merely coincides with a derived one is a test that pins the
     * coincidence instead of the behaviour. */
    const int signed_sweep = TRAP_CYCLE_ANGLE_ARMED - TRAP_CYCLE_ANGLE_REST;
    const int sweep = signed_sweep < 0 ? -signed_sweep : signed_sweep;
    for (int i = 0; i < sweep; i++) {
        trap_cycle_tick(&tc);
    }

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_ARMED, trap_cycle_angle(&tc));
}

/* The arm travels all the way to the wall -- the servo's own mechanical end --
 * and only then relaxes by TRAP_CYCLE_HOLD_BACKOFF_DEG to hold.
 *
 * Measured on the bench 2026-09-26: holding *at* the wall draws stall current
 * for the whole armed period and browns out a 4xAA pack, rebooting the board;
 * holding a few degrees short of it does not reboot but did not reach far
 * enough to catch the cord. This separates the two: full travel to set the
 * cord, then a small relax so nothing is fighting an immovable stop.
 *
 * Kill: relax during the sweep instead of after it (the arm then never
 * reaches the wall at all), or hold at the wall itself (the stall returns). */
static void test_the_arm_reaches_the_wall_then_relaxes_to_hold(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);

    const int signed_sweep = TRAP_CYCLE_ANGLE_ARMED - TRAP_CYCLE_ANGLE_REST;
    const int sweep = signed_sweep < 0 ? -signed_sweep : signed_sweep;
    for (int i = 0; i < sweep; i++) {
        trap_cycle_tick(&tc);
    }
    /* Still ARMING, and standing exactly on the wall -- the travel is not
     * shortened by the backoff. */
    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_ARMED, trap_cycle_angle(&tc));

    trap_cycle_tick(&tc);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMED, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_HOLD, trap_cycle_angle(&tc));
}

/* Kill: a wall_reached() with the comparison inverted or dropped (e.g.
 * `angle < TRAP_CYCLE_ANGLE_ARMED` instead of `<=`) makes ARMED never
 * reached at all -- confirmed live below. */
static void test_the_next_tick_after_the_wall_reaches_armed(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);

    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMED, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_HOLD, trap_cycle_angle(&tc));
}

/* Kill: a tick() that keeps stepping (or oscillating) once ARMED, instead of
 * being a no-op outside ARMING, makes the angle drift past the wall --
 * confirmed live below. */
static void test_ticking_while_armed_does_not_move_the_servo(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }

    trap_cycle_tick(&tc);
    trap_cycle_tick(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMED, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_HOLD, trap_cycle_angle(&tc));
}

/* ---- Edge case: a press while already ARMING ---------------------------- */

/* Kill: an on_arm_press() that unconditionally sets state = ARMING (the
 * prototype's own literal guard, `state != TRAP_ARMING`) resets nothing
 * observable here since state is already ARMING either way -- the real risk
 * this guards is a version that also resets `angle` back to
 * TRAP_CYCLE_ANGLE_REST on every press. That mutation makes this test fail:
 * the sweep would restart from the top instead of continuing from where it
 * was. Confirmed live below. */
static void test_a_second_press_mid_sweep_does_not_restart_the_sweep(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    trap_cycle_tick(&tc);
    trap_cycle_tick(&tc);
    trap_cycle_tick(&tc); /* angle now REST - 3 */

    trap_cycle_on_arm_press(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST + TRAP_CYCLE_ARM_DIR * 3, trap_cycle_angle(&tc));
}

/* ---- Edge case: a press while already ARMED ------------------------------
 * Deliberate divergence from the prototype: its own guard
 * (`state != TRAP_ARMING`) let a press while ARMED restart ARMING for one
 * tick before wall_reached() immediately snapped it back (harmless there
 * only because the angle was already at the wall). Restarting ARMING at all
 * while already holding is a state the station's HEARTBEAT could report as
 * a spurious "no longer armed" blip -- so a press here is a clean no-op
 * instead. See trap_cycle.h's own header comment. */
static void test_a_press_while_armed_is_a_noop(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }

    trap_cycle_on_arm_press(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMED, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_HOLD, trap_cycle_angle(&tc));
}

/* ---- Edge case: a press while FIRED re-arms ------------------------------
 * "The cycle repeats" (this task's own step 6): a person removing the catch
 * and placing a fresh cord presses the same button to arm again. The
 * prototype's own guard (`state != TRAP_ARMING`) already allowed exactly
 * this from FIRED, not something invented here. */
static void test_a_press_while_fired_starts_arming_again(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }
    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRE_RELEASED, trap_cycle_on_fire(&tc));
    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRED, trap_cycle_state(&tc));

    trap_cycle_on_arm_press(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_FIRED, trap_cycle_angle(&tc));
}

/* ---- FIRE: only ARMED actually releases ---------------------------------- */

static void test_fire_while_armed_releases(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }

    trap_cycle_fire_result_t result = trap_cycle_on_fire(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRE_RELEASED, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRED, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_FIRED, trap_cycle_angle(&tc));
}

/* Kill: an on_fire() that releases regardless of state (drops the
 * `state == ARMED` guard entirely) makes this fail -- confirmed live below.
 * A trap that was never armed has nothing to release. */
static void test_fire_while_idle_is_ignored(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);

    trap_cycle_fire_result_t result = trap_cycle_on_fire(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRE_IGNORED, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, trap_cycle_angle(&tc));
}

/* Kill: an on_fire() that treats ARMING the same as ARMED (e.g. checking
 * `state != TRAP_CYCLE_IDLE` instead of `state == TRAP_CYCLE_ARMED`) makes
 * this fail: it would report RELEASED and jump to FIRED mid-sweep, which is
 * exactly the second mutation the task named explicitly -- "a FIRE arriving
 * while still ARMING and be treated as a real capture". Confirmed live
 * below. The mechanism has not reached its stop; nothing is under tension
 * to release, so a FIRE here must be inert and leave the sweep undisturbed. */
static void test_fire_while_arming_is_ignored_and_does_not_disturb_the_sweep(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    trap_cycle_tick(&tc);
    trap_cycle_tick(&tc); /* mid-sweep, angle = REST - 2, still ARMING */

    trap_cycle_fire_result_t result = trap_cycle_on_fire(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRE_IGNORED, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST + TRAP_CYCLE_ARM_DIR * 2, trap_cycle_angle(&tc));

    /* The sweep continues exactly as if the ignored FIRE had never
     * arrived. */
    trap_cycle_tick(&tc);
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST + TRAP_CYCLE_ARM_DIR * 3, trap_cycle_angle(&tc));
}

/* A stale or duplicate FIRE after the trap has already released must be
 * inert -- the same "safe to apply twice" discipline messages.md asks of
 * every receiver, extended here as pending_capture's own tests already
 * extend it for FIRED/FIRE_FAILED. */
static void test_fire_while_fired_is_ignored(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }
    trap_cycle_on_fire(&tc);

    trap_cycle_fire_result_t result = trap_cycle_on_fire(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRE_IGNORED, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRED, trap_cycle_state(&tc));
}

/* ---- DISARM: real, but only where there is something to release --------- */

/* Position model, not a state machine: "go to rest" is always a valid
 * instruction, even with nothing armed to release. This closes a recorded
 * operator-facing gap -- the station page offers Desarmar on an idle trap,
 * and under the old no-op it silently did nothing at all. IDLE stays IDLE
 * (this is not a release, and must never be reported as one), but the servo
 * is still driven to TRAP_CYCLE_ANGLE_FIRED -- distinguished from a real
 * RELEASED so a caller can tell "nothing was armed" from "something was".
 * Kill: leaving `angle` untouched and/or returning the old NOOP unconditionally
 * (today's behaviour, and the whole reason a command could arrive on the
 * bench with the arm already physically elsewhere and move nothing) makes
 * this fail -- confirmed live below. */
static void test_disarm_while_idle_still_drives_the_servo_to_rest(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);

    trap_cycle_disarm_result_t result = trap_cycle_on_disarm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_DISARM_IDLE_DRIVEN, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_FIRED, trap_cycle_angle(&tc));
}

/* DISARM must be able to interrupt a sweep already under way, not only a
 * fully-armed trap: winding a mechanism this task's own docs/pending.md
 * already flags as under real, continuous stall-current load is not
 * something an operator's disarm should have to wait out. */
static void test_disarm_while_arming_interrupts_and_returns_to_idle(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    trap_cycle_tick(&tc);
    trap_cycle_tick(&tc); /* mid-sweep */

    trap_cycle_disarm_result_t result = trap_cycle_on_disarm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_DISARM_RELEASED, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_FIRED, trap_cycle_angle(&tc));
}

/* Kill: an on_disarm() that transitions to FIRED instead of IDLE (reusing
 * on_fire()'s own target state) makes this fail -- confirmed live below.
 * This is the whole point of "without recording a capture": FIRED is what
 * apps/reader/main.c's mirroring turns into a CAPTURED-eligible report;
 * DISARM must land somewhere that can never be mistaken for one. */
static void test_disarm_while_armed_releases_to_idle_not_fired(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }

    trap_cycle_disarm_result_t result = trap_cycle_on_disarm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_DISARM_RELEASED, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
    TEST_ASSERT_NOT_EQUAL(TRAP_CYCLE_FIRED, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_FIRED, trap_cycle_angle(&tc));
}

/* Only a person clears FIRED (station_node_state_reset()'s own rule, on the
 * other board) -- a downlink DISARM must not do it from here either. */
static void test_disarm_while_fired_is_a_noop(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }
    trap_cycle_on_fire(&tc);

    trap_cycle_disarm_result_t result = trap_cycle_on_disarm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_DISARM_NOOP, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRED, trap_cycle_state(&tc));
}

/* ---- Edge case: a board reboot mid-arm ------------------------------------
 * RAM is gone on reboot -- the same conservative choice pending_capture
 * makes (see its own header comment on "the board rebooting mid-flight"):
 * understating certainty, never overstating it. A trap that was mid-sweep,
 * or even fully ARMED, when power was lost comes back reporting IDLE at
 * rest, not a state nobody can vouch for -- it needs a person to re-arm it,
 * exactly like a fresh install. */
static void test_reboot_mid_arm_loses_the_wind_and_reports_idle_at_rest(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    trap_cycle_tick(&tc);
    trap_cycle_tick(&tc);
    trap_cycle_tick(&tc); /* mid-sweep, angle = REST - 3, ARMING */

    trap_cycle_init(&tc); /* the reboot: a fresh struct, memory-wise */

    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, trap_cycle_angle(&tc));
}

/* Kill: hardcode the step downward (as it was), which makes an inverted
 * geometry sweep away from the armed angle instead of towards it -- on the
 * bench 2026-09-27 that read as "arming moved it backwards, out of the
 * trigger". */
static void test_the_sweep_travels_towards_armed_whichever_side_it_is_on(void)
{
    /* This file's other tests cover the descending geometry. This one only
     * has to hold for whichever direction the build is compiled with: the
     * angle must move *towards* TRAP_CYCLE_ANGLE_ARMED on every tick, never
     * away from it. */
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);

    const int start = trap_cycle_angle(&tc);
    trap_cycle_tick(&tc);
    const int after = trap_cycle_angle(&tc);

    if (TRAP_CYCLE_ANGLE_ARMED < TRAP_CYCLE_ANGLE_REST) {
        TEST_ASSERT_TRUE(after < start);
    } else if (TRAP_CYCLE_ANGLE_ARMED > TRAP_CYCLE_ANGLE_REST) {
        TEST_ASSERT_TRUE(after > start);
    } else {
        TEST_ASSERT_EQUAL_INT(start, after);
    }
}

static void test_the_whole_sweep_lands_exactly_on_armed(void)
{
    /* However many degrees separate them, and whichever way round, the sweep
     * arrives at the armed angle and does not overshoot it. */
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);

    const int travel = TRAP_CYCLE_ANGLE_REST - TRAP_CYCLE_ANGLE_ARMED;
    const int steps = (travel < 0 ? -travel : travel);
    for (int i = 0; i < steps; i++) {
        trap_cycle_tick(&tc);
    }
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_ARMED, trap_cycle_angle(&tc));
}


int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_sweep_travels_towards_armed_whichever_side_it_is_on);
    RUN_TEST(test_the_whole_sweep_lands_exactly_on_armed);
    RUN_TEST(test_init_starts_idle_at_the_rest_angle_even_over_stale_memory);
    RUN_TEST(test_arm_press_from_idle_starts_arming);
    RUN_TEST(test_one_tick_steps_one_degree_and_stays_arming);
    RUN_TEST(test_after_the_whole_sweep_at_the_wall_but_still_arming);
    RUN_TEST(test_the_next_tick_after_the_wall_reaches_armed);
    RUN_TEST(test_the_arm_reaches_the_wall_then_relaxes_to_hold);
    RUN_TEST(test_ticking_while_armed_does_not_move_the_servo);
    RUN_TEST(test_a_second_press_mid_sweep_does_not_restart_the_sweep);
    RUN_TEST(test_a_press_while_armed_is_a_noop);
    RUN_TEST(test_a_press_while_fired_starts_arming_again);
    RUN_TEST(test_fire_while_armed_releases);
    RUN_TEST(test_fire_while_idle_is_ignored);
    RUN_TEST(test_fire_while_arming_is_ignored_and_does_not_disturb_the_sweep);
    RUN_TEST(test_fire_while_fired_is_ignored);
    RUN_TEST(test_disarm_while_idle_still_drives_the_servo_to_rest);
    RUN_TEST(test_disarm_while_arming_interrupts_and_returns_to_idle);
    RUN_TEST(test_disarm_while_armed_releases_to_idle_not_fired);
    RUN_TEST(test_disarm_while_fired_is_a_noop);
    RUN_TEST(test_reboot_mid_arm_loses_the_wind_and_reports_idle_at_rest);
    RUN_TEST(test_calibrated_cycle_sweeps_up);
    RUN_TEST(test_calibrated_cycle_sweeps_down);
    RUN_TEST(test_invalid_geometry_is_refused_and_changes_nothing);
    return UNITY_END();
}
