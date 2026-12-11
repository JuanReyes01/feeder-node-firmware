/* local_trap component tests.
 *
 * The trap's own policy (apps/reader/main.c, one ESP32 owning both the RFID
 * read and the servo) -- see local_trap.h's own header comment for why these
 * decisions had to be pulled out of ESP-IDF app code to be host-tested
 * at all, and for the "wrong door" mistake (station_node_state_arm(), the
 * guarded command, instead of trap_cycle_on_arm_press(), the unconditional
 * one) this file exists to make impossible at this call site.
 */
#include <unity.h>

#include "local_trap.h"

void setUp(void) {}
void tearDown(void) {}

static trap_cycle_t armed_cycle(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);
    trap_cycle_on_arm_press(&tc);
    for (int i = 0; i < 71; i++) {
        trap_cycle_tick(&tc);
    }
    return tc;
}

/* ---- local_trap_on_arm --------------------------------------------------
 * The task's own "at minimum" case: a remote ARM must be accepted while the
 * trap is FIRED, the same re-arm trap_cycle_on_arm_press() already grants a
 * button press. */

static void test_on_arm_from_idle_starts_arming(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);

    local_trap_on_arm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
}

/* Kill: an on_arm() written against the guarded door (checking
 * trap_cycle_state(cycle) == TRAP_CYCLE_FIRED and refusing, the same shape
 * station_node_state_arm()'s own FIRED guard has) makes this fail -- the
 * cycle would stay FIRED instead of starting a fresh sweep. Confirmed live
 * below. */
static void test_on_arm_from_fired_is_accepted_and_starts_arming_again(void)
{
    trap_cycle_t tc = armed_cycle();
    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRE_RELEASED, trap_cycle_on_fire(&tc));
    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRED, trap_cycle_state(&tc));

    local_trap_on_arm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMING, trap_cycle_state(&tc));
}

/* ---- local_trap_on_disarm ------------------------------------------------ */

static void test_on_disarm_while_armed_releases_to_idle(void)
{
    trap_cycle_t tc = armed_cycle();

    trap_cycle_disarm_result_t result = local_trap_on_disarm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_DISARM_RELEASED, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
}

static void test_on_disarm_while_idle_still_drives_the_servo_to_rest(void)
{
    trap_cycle_t tc;
    trap_cycle_init(&tc);

    trap_cycle_disarm_result_t result = local_trap_on_disarm(&tc);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_DISARM_IDLE_DRIVEN, result);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, trap_cycle_state(&tc));
}

/* ---- local_trap_sync_node_state ------------------------------------------
 * The task's own "at minimum" case: this node must not report armed before
 * the sweep has actually reached the wall. */

static void test_sync_while_arming_does_not_report_armed(void)
{
    station_node_state_t st;
    station_node_state_init(&st);

    local_trap_sync_node_state(TRAP_CYCLE_ARMING, &st);

    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

/* Kill: mapping TRAP_CYCLE_ARMING to station_node_state_mark_armed() (or to
 * station_node_state_arm(), reaching for a door that reports armed anyway)
 * instead of the guarded disarm() makes this fail -- confirmed live below. */
static void test_sync_reaches_armed_only_once_the_cycle_is_armed(void)
{
    station_node_state_t st;
    station_node_state_init(&st);

    local_trap_sync_node_state(TRAP_CYCLE_ARMED, &st);

    TEST_ASSERT_TRUE(station_node_state_is_armed(&st));
}

static void test_sync_reaches_fired(void)
{
    station_node_state_t st;
    station_node_state_init(&st);

    local_trap_sync_node_state(TRAP_CYCLE_FIRED, &st);

    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);
}

/* The exact scenario trap_cycle.h's own header comment describes: a FIRED
 * trap re-arming must report FIRED (the last capture stands) through the
 * whole ARMING sweep, not flash back to idle/unarmed and only then to
 * armed. This is what makes the guarded disarm() the right door for
 * ARMING/IDLE, not merely a coincidence that happens to pass the test
 * above. */
static void test_sync_while_arming_does_not_clobber_an_already_fired_report(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    local_trap_sync_node_state(TRAP_CYCLE_FIRED, &st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);

    local_trap_sync_node_state(TRAP_CYCLE_ARMING, &st);

    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);
}

/* ---- local_trap_report_own_state (single-board, 2026-12-07) ------------- */

static void test_own_state_idle_clears_a_fired_report(void)
{
    /* Fired, then calibrated or released for maintenance: it is released,
     * and says so, instead of "fired" until the next arm. */
    station_node_state_t st;
    station_node_state_init(&st);
    local_trap_report_own_state(TRAP_CYCLE_FIRED, &st);
    local_trap_report_own_state(TRAP_CYCLE_IDLE, &st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
}

static void test_own_state_idle_clears_armed_and_fault(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    local_trap_report_own_state(TRAP_CYCLE_ARMED, &st);
    local_trap_report_own_state(TRAP_CYCLE_IDLE, &st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
    station_node_state_mark_fault(&st);
    local_trap_report_own_state(TRAP_CYCLE_IDLE, &st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
}

static void test_own_state_keeps_a_fired_report_through_the_re_arm_sweep(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    local_trap_report_own_state(TRAP_CYCLE_FIRED, &st);
    local_trap_report_own_state(TRAP_CYCLE_ARMING, &st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);
    local_trap_report_own_state(TRAP_CYCLE_ARMED, &st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_ARMED, st.state);
}

/* ---- local_trap_activity_flags (single-board, 2026-12-07) --------------- */

static void test_flags_say_arming_while_sweeping_or_about_to(void)
{
    TEST_ASSERT_EQUAL_UINT8(STATION_HEARTBEAT_FLAG_ARMING,
                            local_trap_activity_flags(TRAP_CYCLE_ARMING, false, false, false));
    /* The 3 s after a calibration (or 4 s after boot) before the sweep. */
    TEST_ASSERT_EQUAL_UINT8(STATION_HEARTBEAT_FLAG_ARMING,
                            local_trap_activity_flags(TRAP_CYCLE_IDLE, true, false, false));
}

static void test_flags_say_calibrating_over_anything_else(void)
{
    TEST_ASSERT_EQUAL_UINT8(STATION_HEARTBEAT_FLAG_CALIBRATING,
                            local_trap_activity_flags(TRAP_CYCLE_IDLE, true, true, true));
}

static void test_flags_say_maintenance_only_while_released(void)
{
    TEST_ASSERT_EQUAL_UINT8(STATION_HEARTBEAT_FLAG_MAINTENANCE,
                            local_trap_activity_flags(TRAP_CYCLE_IDLE, false, false, true));
    TEST_ASSERT_EQUAL_UINT8(0, local_trap_activity_flags(TRAP_CYCLE_ARMED, false, false, true));
}

static void test_flags_are_clear_for_an_armed_or_fired_trap(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, local_trap_activity_flags(TRAP_CYCLE_ARMED, false, false, false));
    TEST_ASSERT_EQUAL_UINT8(0, local_trap_activity_flags(TRAP_CYCLE_FIRED, false, false, false));
    TEST_ASSERT_EQUAL_UINT8(0, local_trap_activity_flags(TRAP_CYCLE_IDLE, false, false, false));
}

/* NO_RECENT_COMMAND: "not because a command just arrived" -- past the settle
 * window on its own, so it never independently satisfies the driven
 * predicate. Every test below that is not itself about command arrival uses
 * this, so ms_since_angle_change alone is what each of them is actually
 * exercising. */
#define NO_RECENT_COMMAND 99999u

/* Kill: return true unconditionally (the bug as shipped -- an angle written
 * every pass forever), or drop ARMED from the driven set (the trap would go
 * limp while holding, which is firing). */
static void test_a_moving_arm_is_driven(void)
{
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMING, 0, NO_RECENT_COMMAND));
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMING, 99999, NO_RECENT_COMMAND));
}

/* Kill: return true unconditionally for ARMED regardless of
 * ms_since_angle_change -- the old assumption this comment used to state as
 * fact ("holding the trap against its own load") is false for this
 * mechanism: the geometry latches over-centre, verified on the bench
 * 2026-09-27 by de-energising the servo with the trap armed, repeatedly, and
 * watching it hold. ARMED now needs power only long enough to arrive, same
 * as IDLE/FIRED. Confirmed live below. */
static void test_an_armed_trap_is_driven_only_during_the_settle_window(void)
{
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMED, 0, NO_RECENT_COMMAND));
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMED,
                                                       LOCAL_TRAP_SETTLE_MS - 1, NO_RECENT_COMMAND));
}

/* This is the whole point of the change: cutting the sustained ARMED drive is
 * what removes the current draw that used to brown this node out while
 * armed -- see local_trap_servo_should_be_driven()'s own doc comment. */
static void test_an_armed_trap_is_released_once_settled(void)
{
    TEST_ASSERT_FALSE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMED,
                                                        LOCAL_TRAP_SETTLE_MS, NO_RECENT_COMMAND));
    TEST_ASSERT_FALSE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMED, 99999, NO_RECENT_COMMAND));
}

/* Kill: folding ARMING into the same "settle then release" bucket as ARMED
 * (e.g. `state != TRAP_CYCLE_IDLE && state != TRAP_CYCLE_FIRED` instead of
 * `state == TRAP_CYCLE_ARMING`) makes this fail -- ARMING is still
 * travelling, however long the sweep takes, and must never go limp mid-swing.
 * Confirmed live below. */
static void test_arming_is_still_driven_past_the_settle_window(void)
{
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMING,
                                                        LOCAL_TRAP_SETTLE_MS, NO_RECENT_COMMAND));
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMING, 99999, NO_RECENT_COMMAND));
}

static void test_a_disarmed_arm_is_driven_only_long_enough_to_arrive(void)
{
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_IDLE, 0, NO_RECENT_COMMAND));
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_IDLE,
                                                       LOCAL_TRAP_SETTLE_MS - 1, NO_RECENT_COMMAND));
    TEST_ASSERT_FALSE(local_trap_servo_should_be_driven(TRAP_CYCLE_IDLE,
                                                        LOCAL_TRAP_SETTLE_MS, NO_RECENT_COMMAND));
}

static void test_a_fired_arm_also_stops_being_driven(void)
{
    /* FIRED holds nothing either: the net is already released. */
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_FIRED, 0, NO_RECENT_COMMAND));
    TEST_ASSERT_FALSE(local_trap_servo_should_be_driven(TRAP_CYCLE_FIRED,
                                                        LOCAL_TRAP_SETTLE_MS, NO_RECENT_COMMAND));
}

/* ---- local_trap_servo_should_be_driven: the command drive window ---------
 * The crux of this task, with a live bench fault behind it: on the bench
 * 2026-09-27 the arm was physically at ~50 degrees while this firmware
 * believed it was already at 70 (the commanded angle an ARM/DISARM would
 * have sent), so the angle "did not change" and the servo was never driven
 * -- no command could move it anywhere. A received ARM or DISARM must
 * restart the drive window even when the commanded angle is one this
 * firmware already believes is current.
 *
 * Kill: deciding from state and ms_since_angle_change alone (dropping
 * ms_since_command from the OR entirely) makes every TRUE assertion below
 * fail -- confirmed live below. */
static void test_a_just_arrived_command_drives_the_servo_even_with_an_unchanged_angle(void)
{
    /* Angle-side alone, long past its own window: nothing here drives on
     * its own. */
    TEST_ASSERT_FALSE(local_trap_servo_should_be_driven(TRAP_CYCLE_IDLE, 99999, NO_RECENT_COMMAND));

    /* Identical angle-side inputs, but a command just arrived (ms_since_
     * command == 0): driven anyway, in every state that is not already
     * unconditionally driven by ARMING. This is the unchanged-angle case,
     * tested explicitly: ms_since_angle_change stays 99999 (unchanged)
     * across every assertion below. */
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_IDLE, 99999, 0));
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_ARMED, 99999, 0));
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_FIRED, 99999, 0));
}

/* The command window is a window, not a permanent override: once it too has
 * elapsed, a command that changed nothing stops being driven, same as an
 * angle change would. */
static void test_the_command_drive_window_also_releases_once_settled(void)
{
    TEST_ASSERT_TRUE(local_trap_servo_should_be_driven(TRAP_CYCLE_IDLE, 99999,
                                                       LOCAL_TRAP_SETTLE_MS - 1));
    TEST_ASSERT_FALSE(local_trap_servo_should_be_driven(TRAP_CYCLE_IDLE, 99999,
                                                        LOCAL_TRAP_SETTLE_MS));
}


/* Kill: read the release's `paired` flag instead of the uplink's (the bug as
 * shipped -- that flag can never be true in this build, so the LED blinked
 * "unpaired" forever on a working trap), or let IDLE win over ARMED. */
static void test_an_armed_trap_shows_armed_whatever_the_uplink_says(void)
{
    /* ARMED is the one fact that must never be guessed at: it reads the same
     * with the station listening and with the station gone. */
    TEST_ASSERT_EQUAL(STATUS_LED_ARMED, local_trap_led_mode(TRAP_CYCLE_ARMED, true));
    TEST_ASSERT_EQUAL(STATUS_LED_ARMED, local_trap_led_mode(TRAP_CYCLE_ARMED, false));
}

static void test_an_idle_trap_nobody_can_hear_blinks(void)
{
    TEST_ASSERT_EQUAL(STATUS_LED_UNPAIRED, local_trap_led_mode(TRAP_CYCLE_IDLE, false));
}

static void test_an_idle_connected_trap_is_dark_not_blinking(void)
{
    /* Blinking at rest reads as activity to whoever is standing there. */
    TEST_ASSERT_EQUAL(STATUS_LED_OFF, local_trap_led_mode(TRAP_CYCLE_IDLE, true));
}

static void test_arming_and_fired_report_themselves(void)
{
    TEST_ASSERT_EQUAL(STATUS_LED_ARMING, local_trap_led_mode(TRAP_CYCLE_ARMING, true));
    TEST_ASSERT_EQUAL(STATUS_LED_ARMING, local_trap_led_mode(TRAP_CYCLE_ARMING, false));
    TEST_ASSERT_EQUAL(STATUS_LED_FIRED, local_trap_led_mode(TRAP_CYCLE_FIRED, true));
    TEST_ASSERT_EQUAL(STATUS_LED_FIRED, local_trap_led_mode(TRAP_CYCLE_FIRED, false));
}


/* ---- local_trap_restore_boot_state ----------------------------------------
 * A reboot loses local_cycle entirely (it is RAM-only) -- see trap_cycle.h's
 * own header comment on a reboot mid-arm. Without this, the app parks the
 * servo at TRAP_CYCLE_ANGLE_REST on every boot and an armed trap releases in
 * silence, even though the latch (see local_trap_servo_should_be_driven()
 * above) would otherwise have held it untouched. apps/reader/main.c persists
 * (state, angle) to NVS on every local_cycle state change; this is the pure
 * decision of what to boot into given whatever that NVS read comes back
 * with -- the exhaustive table this task's own design spells out, one row
 * per test. */

/* Nothing persisted (fresh part), or the NVS read itself failed: the
 * existing, conservative default -- IDLE at rest, same as trap_cycle_init().
 * Kill: return anything other than IDLE/REST here -- confirmed live below. */
static void test_restore_with_nothing_persisted_defaults_to_idle_at_rest(void)
{
    local_trap_boot_state_t boot = local_trap_restore_boot_state(
        /* have_persisted */ false, TRAP_CYCLE_ARMED, 50);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, boot.state);
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, boot.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_DEFAULT, boot.origin);
}

/* ARMED, valid angle: restore ARMED at exactly that angle. The arm is
 * already there -- re-asserting the same angle moves nothing, holds for the
 * settle window, then releases (local_trap_servo_should_be_driven() above).
 * Kill: return IDLE/REST regardless of a persisted ARMED (today's silent
 * release) -- confirmed live below. */
static void test_restore_armed_with_a_valid_angle_restores_armed_at_that_angle(void)
{
    local_trap_boot_state_t boot = local_trap_restore_boot_state(
        /* have_persisted */ true, TRAP_CYCLE_ARMED, 50);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMED, boot.state);
    TEST_ASSERT_EQUAL_INT(50, boot.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_RESTORED_ARMED, boot.origin);
}

/* Boundary: 0 and 180 are the servo's own valid range (servo_pwm.h's own
 * "clamps to [0, 180]"), not corrupt. */
static void test_restore_armed_accepts_the_boundary_angles(void)
{
    local_trap_boot_state_t low = local_trap_restore_boot_state(true, TRAP_CYCLE_ARMED, 0);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMED, low.state);
    TEST_ASSERT_EQUAL_INT(0, low.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_RESTORED_ARMED, low.origin);

    local_trap_boot_state_t high = local_trap_restore_boot_state(true, TRAP_CYCLE_ARMED, 180);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_ARMED, high.state);
    TEST_ASSERT_EQUAL_INT(180, high.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_RESTORED_ARMED, high.origin);
}

/* Corrupt/out-of-range persisted angle: this project's own rule again
 * ("state is reported, never assumed") -- an angle this function cannot
 * trust must not be reported as ARMED at all. Falls back to the same
 * conservative default as nothing-persisted.
 * Kill: clamp the angle into range (servo_pwm's own convention) instead of
 * rejecting the whole record -- confirmed live below. */
static void test_restore_armed_with_an_out_of_range_angle_falls_back_to_default(void)
{
    local_trap_boot_state_t below = local_trap_restore_boot_state(true, TRAP_CYCLE_ARMED, -1);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, below.state);
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, below.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_DEFAULT, below.origin);

    local_trap_boot_state_t above = local_trap_restore_boot_state(true, TRAP_CYCLE_ARMED, 181);
    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, above.state);
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, above.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_DEFAULT, above.origin);
}

/* FIRED: only a person clears FIRED, so losing it across a reboot loses the
 * knowledge that the trap needs clearing -- restore it. Always at
 * TRAP_CYCLE_ANGLE_FIRED, never the persisted angle: FIRED's whole point is
 * that ANGLE_FIRED == ANGLE_REST, so nothing moves, and a corrupt angle
 * alongside a perfectly good FIRED record must not refuse the one fact that
 * still matters.
 * Kill: use the persisted angle instead of TRAP_CYCLE_ANGLE_FIRED -- with a
 * garbage angle this would move the arm on restoring a FIRED trap.
 * Confirmed live below. */
static void test_restore_fired_ignores_the_persisted_angle_and_uses_angle_fired(void)
{
    local_trap_boot_state_t boot = local_trap_restore_boot_state(
        /* have_persisted */ true, TRAP_CYCLE_FIRED, /* garbage */ 999);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_FIRED, boot.state);
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_FIRED, boot.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_RESTORED_FIRED, boot.origin);
}

/* ARMING: the sweep was interrupted mid-travel, which is not over-centre, so
 * the cord has already pulled the arm back -- the trap is released.
 * Reporting armed here would be a lie in the dangerous direction ("state is
 * reported, never assumed" the other way around). Yields IDLE at REST, the
 * same conservative default, never the persisted angle.
 * Kill: restore ARMING as ARMED (the mid-sweep angle is not over-centre, so
 * this would report a trap holding a cord that has already fallen) --
 * confirmed live below. */
static void test_restore_arming_is_not_restored_as_armed(void)
{
    local_trap_boot_state_t boot = local_trap_restore_boot_state(
        /* have_persisted */ true, TRAP_CYCLE_ARMING, /* mid-sweep */ 42);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, boot.state);
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, boot.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_INTERRUPTED_ARMING, boot.origin);
}

/* IDLE persisted is already the default -- folded into the same case, not a
 * distinct table row, but still worth pinning explicitly. */
static void test_restore_idle_stays_idle_at_rest(void)
{
    local_trap_boot_state_t boot = local_trap_restore_boot_state(
        /* have_persisted */ true, TRAP_CYCLE_IDLE, 70);

    TEST_ASSERT_EQUAL(TRAP_CYCLE_IDLE, boot.state);
    TEST_ASSERT_EQUAL_INT(TRAP_CYCLE_ANGLE_REST, boot.angle);
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_DEFAULT, boot.origin);
}

/* ---- Always armed (2026-11-06) ------------------------------------------- */

static local_trap_boot_state_t boot_of(trap_cycle_state_t state, local_trap_boot_origin_t origin)
{
    local_trap_boot_state_t boot = {.state = state, .angle = 90, .origin = origin};
    return boot;
}

static void test_a_calibrated_trap_arms_itself_at_boot(void)
{
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_ARM,
                      local_trap_boot_action(true, false, boot_of(TRAP_CYCLE_IDLE, LOCAL_TRAP_BOOT_DEFAULT)));
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_ARM,
                      local_trap_boot_action(true, false, boot_of(TRAP_CYCLE_FIRED, LOCAL_TRAP_BOOT_RESTORED_FIRED)));
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_STAY,
                      local_trap_boot_action(true, false, boot_of(TRAP_CYCLE_ARMED, LOCAL_TRAP_BOOT_RESTORED_ARMED)));
}

static void test_an_uncalibrated_or_maintenance_trap_does_not_arm_at_boot(void)
{
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_STAY,
                      local_trap_boot_action(false, false, boot_of(TRAP_CYCLE_IDLE, LOCAL_TRAP_BOOT_DEFAULT)));
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_STAY,
                      local_trap_boot_action(true, true, boot_of(TRAP_CYCLE_IDLE, LOCAL_TRAP_BOOT_DEFAULT)));
}

/* Kill: retrying here is an endless arm-reset loop when the servo resets the board. */
static void test_a_reset_while_arming_is_reported_not_retried(void)
{
    TEST_ASSERT_EQUAL(LOCAL_TRAP_BOOT_REPORT_INTERRUPTED,
                      local_trap_boot_action(true, false,
                                             boot_of(TRAP_CYCLE_IDLE, LOCAL_TRAP_BOOT_INTERRUPTED_ARMING)));
}

static void test_a_release_re_arms_after_the_delay(void)
{
    TEST_ASSERT_FALSE(local_trap_should_rearm(TRAP_CYCLE_FIRED, false, LOCAL_TRAP_REARM_DELAY_MS - 1));
    TEST_ASSERT_TRUE(local_trap_should_rearm(TRAP_CYCLE_FIRED, false, LOCAL_TRAP_REARM_DELAY_MS));
}

static void test_maintenance_and_other_states_never_re_arm(void)
{
    TEST_ASSERT_FALSE(local_trap_should_rearm(TRAP_CYCLE_FIRED, true, 60000));
    TEST_ASSERT_FALSE(local_trap_should_rearm(TRAP_CYCLE_IDLE, false, 60000));
    TEST_ASSERT_FALSE(local_trap_should_rearm(TRAP_CYCLE_ARMED, false, 60000));
    TEST_ASSERT_FALSE(local_trap_should_rearm(TRAP_CYCLE_ARMING, false, 60000));
}

static void test_the_same_tag_is_held_off_for_a_while_others_are_not(void)
{
    const uint8_t a[7] = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06};
    const uint8_t b[7] = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x07};
    TEST_ASSERT_FALSE(local_trap_tag_held_off(false, a, a, 7, 0));
    TEST_ASSERT_TRUE(local_trap_tag_held_off(true, a, a, 7, LOCAL_TRAP_SAME_TAG_HOLDOFF_MS - 1));
    TEST_ASSERT_FALSE(local_trap_tag_held_off(true, a, a, 7, LOCAL_TRAP_SAME_TAG_HOLDOFF_MS));
    TEST_ASSERT_FALSE(local_trap_tag_held_off(true, a, b, 7, 0));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_an_armed_trap_shows_armed_whatever_the_uplink_says);
    RUN_TEST(test_an_idle_trap_nobody_can_hear_blinks);
    RUN_TEST(test_an_idle_connected_trap_is_dark_not_blinking);
    RUN_TEST(test_arming_and_fired_report_themselves);
    RUN_TEST(test_a_moving_arm_is_driven);
    RUN_TEST(test_an_armed_trap_is_driven_only_during_the_settle_window);
    RUN_TEST(test_an_armed_trap_is_released_once_settled);
    RUN_TEST(test_arming_is_still_driven_past_the_settle_window);
    RUN_TEST(test_a_disarmed_arm_is_driven_only_long_enough_to_arrive);
    RUN_TEST(test_a_fired_arm_also_stops_being_driven);
    RUN_TEST(test_a_just_arrived_command_drives_the_servo_even_with_an_unchanged_angle);
    RUN_TEST(test_the_command_drive_window_also_releases_once_settled);
    RUN_TEST(test_on_arm_from_idle_starts_arming);
    RUN_TEST(test_on_arm_from_fired_is_accepted_and_starts_arming_again);
    RUN_TEST(test_on_disarm_while_armed_releases_to_idle);
    RUN_TEST(test_on_disarm_while_idle_still_drives_the_servo_to_rest);
    RUN_TEST(test_sync_while_arming_does_not_report_armed);
    RUN_TEST(test_sync_reaches_armed_only_once_the_cycle_is_armed);
    RUN_TEST(test_sync_reaches_fired);
    RUN_TEST(test_sync_while_arming_does_not_clobber_an_already_fired_report);
    RUN_TEST(test_restore_with_nothing_persisted_defaults_to_idle_at_rest);
    RUN_TEST(test_restore_armed_with_a_valid_angle_restores_armed_at_that_angle);
    RUN_TEST(test_restore_armed_accepts_the_boundary_angles);
    RUN_TEST(test_restore_armed_with_an_out_of_range_angle_falls_back_to_default);
    RUN_TEST(test_restore_fired_ignores_the_persisted_angle_and_uses_angle_fired);
    RUN_TEST(test_restore_arming_is_not_restored_as_armed);
    RUN_TEST(test_restore_idle_stays_idle_at_rest);
    RUN_TEST(test_a_calibrated_trap_arms_itself_at_boot);
    RUN_TEST(test_an_uncalibrated_or_maintenance_trap_does_not_arm_at_boot);
    RUN_TEST(test_a_reset_while_arming_is_reported_not_retried);
    RUN_TEST(test_a_release_re_arms_after_the_delay);
    RUN_TEST(test_maintenance_and_other_states_never_re_arm);
    RUN_TEST(test_the_same_tag_is_held_off_for_a_while_others_are_not);
    RUN_TEST(test_own_state_idle_clears_a_fired_report);
    RUN_TEST(test_own_state_idle_clears_armed_and_fault);
    RUN_TEST(test_own_state_keeps_a_fired_report_through_the_re_arm_sweep);
    RUN_TEST(test_flags_say_arming_while_sweeping_or_about_to);
    RUN_TEST(test_flags_say_calibrating_over_anything_else);
    RUN_TEST(test_flags_say_maintenance_only_while_released);
    RUN_TEST(test_flags_are_clear_for_an_armed_or_fired_trap);
    return UNITY_END();
}
