#include "local_trap.h"
#include "status_led.h"

void local_trap_on_arm(trap_cycle_t *cycle)
{
    trap_cycle_on_arm_press(cycle);
}

trap_cycle_disarm_result_t local_trap_on_disarm(trap_cycle_t *cycle)
{
    return trap_cycle_on_disarm(cycle);
}

/* Identical to apps/reader/main.c's own apply_release_state(), which called
 * this same mapping against a wire byte from a separate release board -- see
 * that function's own (still accurate) doc comment for the full argument on
 * why ARMED/FIRED use the unconditional mark_*() report and IDLE/ARMING use
 * the guarded disarm(). Reused verbatim here against the LOCAL cycle. */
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

bool local_trap_release_should_report_unreachable(bool has_remote_release, bool paired,
                                                    bool peer_alive)
{
    return has_remote_release && paired && !peer_alive;
}

bool local_trap_servo_should_be_driven(trap_cycle_state_t state,
                                       uint32_t ms_since_angle_change)
{
    if (state == TRAP_CYCLE_ARMING) {
        /* Still travelling towards the wall. Nothing to hold yet, so this
         * always needs power. */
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

local_trap_arm_verdict_t local_trap_arm_expiry_verdict(uint32_t expires_epoch,
                                                       uint32_t now_epoch,
                                                       bool clock_trusted)
{
    if (expires_epoch == 0) {
        /* messages.md: "0 = until disarmed". Not a deadline at all, so no
         * clock is needed to honour it. */
        return LOCAL_TRAP_ARM_ACCEPT;
    }
    if (!clock_trusted) {
        return LOCAL_TRAP_ARM_ACCEPT_UNVERIFIED;
    }
    return (now_epoch > expires_epoch) ? LOCAL_TRAP_ARM_REFUSE_EXPIRED
                                       : LOCAL_TRAP_ARM_ACCEPT;
}
