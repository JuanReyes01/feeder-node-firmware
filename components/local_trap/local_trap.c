#include "local_trap.h"

#include <string.h>
#include "status_led.h"

void local_trap_on_arm(trap_cycle_t *cycle)
{
    trap_cycle_on_arm_press(cycle);
}

trap_cycle_disarm_result_t local_trap_on_disarm(trap_cycle_t *cycle)
{
    return trap_cycle_on_disarm(cycle);
}

/* ARMED/FIRED use the unconditional mark_*() report (a live fact about the
 * mechanism) and IDLE/ARMING the guarded disarm(), so a sweep in progress is
 * never reported as ARMED and cannot clobber a FIRED or FAULT already
 * latched -- see station_node_state_mark_armed()'s own doc comment. */
void local_trap_sync_node_state(trap_cycle_state_t cycle_state, station_node_state_t *node_state)
{
    switch (cycle_state) {
    case TRAP_CYCLE_ARMED:
        station_node_state_mark_armed(node_state);
        break;
    case TRAP_CYCLE_FIRED:
        station_node_state_mark_fired(node_state);
        break;
    case TRAP_CYCLE_IDLE:
    case TRAP_CYCLE_ARMING:
    default:
        station_node_state_disarm(node_state);
        break;
    }
}

void local_trap_report_own_state(trap_cycle_state_t cycle_state, station_node_state_t *node_state)
{
    if (cycle_state == TRAP_CYCLE_IDLE) {
        /* reset() clears FIRED/FAULT, disarm() clears ARMED: IDLE from any. */
        station_node_state_reset(node_state);
        station_node_state_disarm(node_state);
        return;
    }
    local_trap_sync_node_state(cycle_state, node_state);
}

uint8_t local_trap_activity_flags(trap_cycle_state_t cycle_state, bool self_arm_scheduled,
                                  bool calibrating, bool maintenance)
{
    if (calibrating) {
        return STATION_HEARTBEAT_FLAG_CALIBRATING;
    }
    if (cycle_state == TRAP_CYCLE_ARMING ||
        (cycle_state == TRAP_CYCLE_IDLE && self_arm_scheduled)) {
        return STATION_HEARTBEAT_FLAG_ARMING;
    }
    if (cycle_state == TRAP_CYCLE_IDLE && maintenance) {
        return STATION_HEARTBEAT_FLAG_MAINTENANCE;
    }
    return 0;
}

/* [0, 180]: the servo's own valid range (servo_pwm.h's own "clamps angle to
 * [0, 180]" convention) -- anything outside it did not come from a real
 * servo_write() this board issued, so it cannot be trusted. */
static bool angle_in_valid_range(int angle)
{
    return angle >= 0 && angle <= 180;
}

local_trap_boot_state_t local_trap_restore_boot_state(bool have_persisted,
                                                       trap_cycle_state_t persisted_state,
                                                       int persisted_angle)
{
    local_trap_boot_state_t boot = {
        .state = TRAP_CYCLE_IDLE,
        .angle = trap_cycle_released_angle(),
        .origin = LOCAL_TRAP_BOOT_DEFAULT,
    };

    if (!have_persisted) {
        return boot;
    }

    switch (persisted_state) {
    case TRAP_CYCLE_ARMED:
        if (!angle_in_valid_range(persisted_angle)) {
            /* Corrupt or out-of-range: cannot trust this record at all --
             * fall back to the same conservative default as nothing
             * persisted, rather than clamping into a position nobody
             * chose. */
            return boot;
        }
        boot.state = TRAP_CYCLE_ARMED;
        boot.angle = persisted_angle;
        boot.origin = LOCAL_TRAP_BOOT_RESTORED_ARMED;
        return boot;

    case TRAP_CYCLE_FIRED:
        /* The persisted angle is never used here, corrupt or not: FIRED
         * always parks at ANGLE_FIRED. */
        boot.state = TRAP_CYCLE_FIRED;
        boot.angle = trap_cycle_released_angle();
        boot.origin = LOCAL_TRAP_BOOT_RESTORED_FIRED;
        return boot;

    case TRAP_CYCLE_ARMING:
        /* Not over-centre mid-sweep -- the cord has already fallen. Boot
         * default (IDLE at REST) applies as-is; only the origin differs, so
         * the caller can log this distinctly from "nothing persisted". */
        boot.origin = LOCAL_TRAP_BOOT_INTERRUPTED_ARMING;
        return boot;

    case TRAP_CYCLE_IDLE:
    default:
        /* IDLE is already the default; an unrecognised persisted_state
         * (a corrupt enum byte) gets the same safe fallback. */
        return boot;
    }
}

bool local_trap_servo_should_be_driven(trap_cycle_state_t state,
                                       uint32_t ms_since_angle_change,
                                       uint32_t ms_since_command)
{
    if (state == TRAP_CYCLE_ARMING) {
        /* Still travelling towards the wall. Nothing to hold yet, so this
         * always needs power. */
        return true;
    }
    /* A just-arrived ARM/DISARM restarts the window on its own, regardless
     * of whether the angle moved -- see this function's own doc comment for
     * why an unchanged angle must not be able to swallow a command. */
    if (ms_since_command < LOCAL_TRAP_SETTLE_MS) {
        return true;
    }
    /* IDLE, ARMED, or FIRED: nothing needs sustained power to hold. The
     * mechanism latches over-centre once armed -- verified on the bench
     * 2026-09-27 by de-energising the servo with the trap armed, repeatedly,
     * and watching it stay put. Driving ARMED forever, as this used to, was
     * commanding a stop the servo cannot quite reach for the entire armed
     * period: stall current, sustained, for as long as the trap sat armed --
     * cutting it is what removes the sustained hold that used to brown this
     * node out. Drive only long enough to arrive, same as IDLE/FIRED already
     * did.
     *
     * This depends on a mechanical property of THIS mechanism, not on
     * anything this firmware can verify -- a different latch, or none at
     * all, would need this revisited. */
    return ms_since_angle_change < LOCAL_TRAP_SETTLE_MS;
}

status_led_mode_t local_trap_led_mode(trap_cycle_state_t state, bool uplink_paired)
{
    switch (state) {
    case TRAP_CYCLE_ARMING:
        return STATUS_LED_ARMING;
    case TRAP_CYCLE_ARMED:
        return STATUS_LED_ARMED;
    case TRAP_CYCLE_FIRED:
        return STATUS_LED_FIRED;
    case TRAP_CYCLE_IDLE:
    default:
        /* Nothing is happening, so the LED's one job is to say whether anyone
         * is listening. Dark when they are -- a connected idle trap should not
         * blink, because blinking reads as activity to whoever is standing
         * there (status_led.h on STATUS_LED_OFF). */
        return uplink_paired ? STATUS_LED_OFF : STATUS_LED_UNPAIRED;
    }
}

local_trap_boot_action_t local_trap_boot_action(bool calibrated, bool maintenance,
                                                local_trap_boot_state_t boot)
{
    if (!calibrated || maintenance) {
        return LOCAL_TRAP_BOOT_STAY;
    }
    if (boot.origin == LOCAL_TRAP_BOOT_INTERRUPTED_ARMING) {
        return LOCAL_TRAP_BOOT_REPORT_INTERRUPTED;
    }
    if (boot.state == TRAP_CYCLE_IDLE || boot.state == TRAP_CYCLE_FIRED) {
        return LOCAL_TRAP_BOOT_ARM;
    }
    return LOCAL_TRAP_BOOT_STAY;
}

bool local_trap_should_rearm(trap_cycle_state_t state, bool maintenance,
                             uint32_t ms_since_release)
{
    return state == TRAP_CYCLE_FIRED && !maintenance &&
           ms_since_release >= LOCAL_TRAP_REARM_DELAY_MS;
}

bool local_trap_tag_held_off(bool have_last, const uint8_t *last_tag, const uint8_t *tag,
                             size_t tag_len, uint32_t ms_since_last_fire)
{
    return have_last && ms_since_last_fire < LOCAL_TRAP_SAME_TAG_HOLDOFF_MS &&
           memcmp(last_tag, tag, tag_len) == 0;
}
