#include "trap_cycle.h"

/* Placeholder for a real end-stop. With no feedback the servo simply
 * travels to its mechanical end; wire a limit switch here to stop the
 * arming sweep the moment the arm reaches the wall.
 *
 * Carried over unchanged from the two-button bench prototype (git show
 * 331749b:src/main.c) -- see docs/pending.md's "Nothing knows whether the
 * arm actually reached the wall" for the fix this stands in for. This
 * function is the single seam that fix lands in: a limit switch, once
 * wired, replaces the angle comparison below with a caller-resolved
 * reading, the same way button_debounce.h already keeps GPIO reads out of
 * its own component and lets the caller hand it an already-resolved
 * boolean instead. */
static int wall_reached(int angle)
{
    /* "At or past the armed angle", in whichever direction this build sweeps.
     * See TRAP_CYCLE_ARM_DIR for why the direction is not fixed. */
    return (TRAP_CYCLE_ARM_DIR > 0) ? (angle >= TRAP_CYCLE_ANGLE_ARMED)
                                    : (angle <= TRAP_CYCLE_ANGLE_ARMED);
}

void trap_cycle_init(trap_cycle_t *tc)
{
    tc->state = TRAP_CYCLE_IDLE;
    tc->angle = TRAP_CYCLE_ANGLE_REST;
}

void trap_cycle_on_arm_press(trap_cycle_t *tc)
{
    if (tc->state == TRAP_CYCLE_ARMING || tc->state == TRAP_CYCLE_ARMED) {
        /* Already under way, or already holding -- see this file's header
         * comment for why ARMED diverges from the prototype's own guard
         * here. */
        return;
    }
    /* IDLE or FIRED: a person is physically at the trap right now, per this
     * task's own step 1 (arming) and step 6 (the cycle repeats). */
    tc->state = TRAP_CYCLE_ARMING;
}

void trap_cycle_tick(trap_cycle_t *tc)
{
    if (tc->state != TRAP_CYCLE_ARMING) {
        return;
    }

    if (wall_reached(tc->angle)) {
        /* Arrived. Relax off the stop before holding: the travel above was
         * the full reach, and what follows is a position the servo can hold
         * without fighting. See TRAP_CYCLE_HOLD_BACKOFF_DEG's own comment. */
        tc->angle = TRAP_CYCLE_ANGLE_HOLD;
        tc->state = TRAP_CYCLE_ARMED;
        return;
    }

    tc->angle += TRAP_CYCLE_ARM_DIR * TRAP_CYCLE_ARM_STEP_DEG;
    if (wall_reached(tc->angle)) {
        /* Never overshoot the armed angle, whichever way we came at it. */
        tc->angle = TRAP_CYCLE_ANGLE_ARMED;
    }
}

trap_cycle_fire_result_t trap_cycle_on_fire(trap_cycle_t *tc)
{
    if (tc->state != TRAP_CYCLE_ARMED) {
        return TRAP_CYCLE_FIRE_IGNORED;
    }
    tc->angle = TRAP_CYCLE_ANGLE_FIRED;
    tc->state = TRAP_CYCLE_FIRED;
    return TRAP_CYCLE_FIRE_RELEASED;
}

trap_cycle_disarm_result_t trap_cycle_on_disarm(trap_cycle_t *tc)
{
    if (tc->state == TRAP_CYCLE_FIRED) {
        /* Only a person clears FIRED -- see this file's header comment. */
        return TRAP_CYCLE_DISARM_NOOP;
    }
    if (tc->state == TRAP_CYCLE_IDLE) {
        /* Nothing armed to release, but the position model says "go to
         * rest" is still a valid instruction -- see this function's own doc
         * comment. Same target angle a real release uses; state was already
         * IDLE and stays IDLE. */
        tc->angle = TRAP_CYCLE_ANGLE_FIRED;
        return TRAP_CYCLE_DISARM_IDLE_DRIVEN;
    }
    /* ARMING or ARMED: same physical motion as a real release, deliberately
     * a different resulting state -- see this file's header comment. */
    tc->angle = TRAP_CYCLE_ANGLE_FIRED;
    tc->state = TRAP_CYCLE_IDLE;
    return TRAP_CYCLE_DISARM_RELEASED;
}

trap_cycle_state_t trap_cycle_state(const trap_cycle_t *tc)
{
    return tc->state;
}

int trap_cycle_angle(const trap_cycle_t *tc)
{
    return tc->angle;
}
