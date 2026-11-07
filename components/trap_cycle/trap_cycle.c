#include "trap_cycle.h"

static int geometry_rest = TRAP_CYCLE_ANGLE_REST;
static int geometry_fired = TRAP_CYCLE_ANGLE_FIRED;
static int geometry_armed = TRAP_CYCLE_ANGLE_ARMED;

static int arm_dir(void)
{
    return (geometry_armed >= geometry_rest) ? 1 : -1;
}

bool trap_cycle_geometry_valid(int released, int armed)
{
    int travel = (armed > released) ? (armed - released) : (released - armed);
    return released >= 0 && released <= 180 && armed >= 0 && armed <= 180 &&
           travel >= TRAP_CYCLE_GEOMETRY_MIN_TRAVEL_DEG;
}

bool trap_cycle_set_geometry(int released, int armed)
{
    if (!trap_cycle_geometry_valid(released, armed)) {
        return false;
    }
    geometry_rest = released;
    geometry_fired = released;
    geometry_armed = armed;
    return true;
}

int trap_cycle_released_angle(void)
{
    return geometry_rest;
}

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
    return (arm_dir() > 0) ? (angle >= geometry_armed) : (angle <= geometry_armed);
}

void trap_cycle_init(trap_cycle_t *tc)
{
    tc->state = TRAP_CYCLE_IDLE;
    tc->angle = geometry_rest;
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
        tc->angle = geometry_armed - arm_dir() * TRAP_CYCLE_HOLD_BACKOFF_DEG;
        tc->state = TRAP_CYCLE_ARMED;
        return;
    }

    tc->angle += arm_dir() * TRAP_CYCLE_ARM_STEP_DEG;
    if (wall_reached(tc->angle)) {
        /* Never overshoot the armed angle, whichever way we came at it. */
        tc->angle = geometry_armed;
    }
}

trap_cycle_fire_result_t trap_cycle_on_fire(trap_cycle_t *tc)
{
    if (tc->state != TRAP_CYCLE_ARMED) {
        return TRAP_CYCLE_FIRE_IGNORED;
    }
    tc->angle = geometry_fired;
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
        tc->angle = geometry_fired;
        return TRAP_CYCLE_DISARM_IDLE_DRIVEN;
    }
    /* ARMING or ARMED: same physical motion as a real release, deliberately
     * a different resulting state -- see this file's header comment. */
    tc->angle = geometry_fired;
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
