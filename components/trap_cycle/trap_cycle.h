/* The trap's arm/fire cycle: four states, a gentle stepped sweep towards a
 * mechanical stop, and what a FIRE or a DISARM does in each one.
 *
 * Ported from the project's own two-button bench prototype (git show
 * 331749b:src/main.c), which already had the whole cycle working on a
 * single board with two physical buttons -- one to arm, one to trigger.
 * This is that same cycle, moved onto device 2 (release) in the two-board
 * split (docs/design.md's "Split the feeder into two radio-linked
 * devices"). What changed getting here, and why:
 *
 *   - The trigger button is gone. Firing now comes from device 1 (reader)
 *     over the trigger link, once it sees a target tag while armed --
 *     trap_cycle_on_fire() replaces a second button_debounce_update() call.
 *   - A press while already ARMED is now a no-op, not a restart of ARMING.
 *     The prototype's own guard (`state != TRAP_ARMING`) let a press while
 *     ARMED briefly re-enter ARMING before wall_reached() immediately
 *     snapped it back -- harmless there only because the angle was already
 *     at the wall, but a state this board reports upstream (see
 *     components/status_led and apps/reader/main.c's RELEASE_STATE
 *     mirroring) must not blip "no longer armed" for even one tick over a
 *     stray press.
 *   - A press while FIRED still starts ARMING again -- the prototype's own
 *     guard already allowed this (FIRED != ARMING), not something invented
 *     here. It is what makes the cycle in this task's own description
 *     actually repeat: a person removes the catch, places a fresh cord, and
 *     presses the same button.
 *   - DISARM is new. The prototype never needed it -- a bench rig with the
 *     operator standing right there has no remote command to refuse. Here,
 *     a station operator can ask the trap to stand down without a person
 *     travelling to the site; trap_cycle_on_disarm() lands the trap at
 *     TRAP_CYCLE_ANGLE_FIRED (the same physical release motion FIRE uses)
 *     but reports IDLE, never FIRED -- so nothing this board says can ever
 *     be mistaken for a capture that did not happen. See its own doc
 *     comment.
 *   - Everything else -- the three angles, ARM_STEP_DEG, the stepped sweep,
 *     and wall_reached() itself, including its comment -- is unchanged.
 *
 * Pure state on caller-supplied events and ticks -- no GPIO, no timer, no
 * ESP-IDF -- so it is plain C and host-tested, exactly like pending_capture
 * and button_debounce. The caller (apps/release/main.c) owns the one
 * button_debounce_update() call, the one servo_write() per state change,
 * and calling trap_cycle_tick() once every TRAP_CYCLE_TICK_MS; this file
 * only ever decides what should happen.
 */
#ifndef TRAP_CYCLE_H
#define TRAP_CYCLE_H

#include <stdbool.h>
#include <stdint.h>

/* Trap geometry, in degrees.
 *
 * Both are overridable per build, and the reason is physical: which angle
 * corresponds to which real position depends on how the servo horn is mounted
 * on its spline. Replace a servo and remount the horn a few teeth over, and
 * the same number points somewhere else -- on the bench 2026-09-27 a new servo
 * made the arming sweep travel *away* first, because servo_init() parks at
 * REST and that number was no longer where rest was.
 *
 * Remounting the horn is the right fix when the mechanism has not changed,
 * since these numbers came from the client's own prototype. Swapping them is
 * the right fix when the mechanism is genuinely mirrored. Neither should
 * require editing this file, so neither does.
 *
 * FIRED equals REST because firing *is* returning to rest -- a single sweep
 * back. Keep them equal unless the mechanism gains a distinct released
 * position; RELEASE_SERVO_SELFTEST once swept between them and therefore
 * could not move the arm at all. */
#ifndef TRAP_CYCLE_ANGLE_REST
#define TRAP_CYCLE_ANGLE_REST  70 /* held on boot, before arming            */
#endif
#ifndef TRAP_CYCLE_ANGLE_FIRED
#define TRAP_CYCLE_ANGLE_FIRED TRAP_CYCLE_ANGLE_REST /* release: back to rest */
#endif

/* The angle the arm holds once armed. The prototype used 0 -- the servo's
 * own mechanical end -- and `apps/release/main.c` drives one servo_write()
 * per loop pass unconditionally, so at 0 the servo spends the whole armed
 * period pushing against a stop that will not move. That is stall current,
 * sustained, and it is the first hardware item in docs/pending.md.
 *
 * Measured on the bench 2026-09-26: on a 4xAA pack with the servo wired
 * directly to it, the release board browns out and reboots at the end of the
 * arming sweep -- exactly when the arm meets the stop and the draw goes from
 * "moving" to "stalled". Reducing the *travel* does not help, because a
 * motor's peak is at start-up and is the same over 5 degrees or 70; what
 * helps is not arriving at the wall at all.
 *
 * So this is overridable per build (-DTRAP_CYCLE_ANGLE_ARMED=N) and wants to
 * be the smallest angle that still holds the cord, found by trying. A few
 * degrees short of the stop lets the servo hold position against a small
 * error instead of fighting an immovable object.
 *
 * None of this is the real fix. A mechanical latch holds the arm with no
 * power at all, which is what lets the firmware stop driving PWM entirely --
 * see docs/pending.md. This only buys a bench that survives being armed. */
#ifndef TRAP_CYCLE_ANGLE_ARMED
#define TRAP_CYCLE_ANGLE_ARMED 0
#endif

/* How far the arm relaxes once it has reached the wall, in degrees.
 *
 * The sweep still travels all the way to TRAP_CYCLE_ANGLE_ARMED -- the full
 * reach is what sets the cord, and shortening it was tried on the bench and
 * did not catch. What this removes is the *holding*: a servo commanded to a
 * stop it cannot quite reach draws stall current for as long as the trap is
 * armed, which browns out a 4xAA pack and reboots the release board
 * (measured 2026-09-26). Relaxing a couple of degrees after arriving lets the
 * servo hold a position it can actually reach.
 *
 * Whether the cord stays caught while the arm backs off is a property of the
 * mechanism, not of this code, so this is overridable per build
 * (-DTRAP_CYCLE_HOLD_BACKOFF_DEG=N) and 0 -- hold at the wall, the prototype's
 * own behaviour -- stays the default. Nothing changes for a build that does
 * not ask for it.
 *
 * Still not the fix. A mechanical latch holds with no power at all and is
 * docs/pending.md's first hardware item. */
#ifndef TRAP_CYCLE_HOLD_BACKOFF_DEG
#define TRAP_CYCLE_HOLD_BACKOFF_DEG 0
#endif

/* The angle the arm actually holds while ARMED: the wall, relaxed by the
 * backoff. Derived once here so the implementation and its tests cannot
 * disagree about it -- three tests previously asserted TRAP_CYCLE_ANGLE_ARMED
 * directly, which was only right while the backoff happened to be 0. */
/* Which way the sweep travels: +1 when the armed angle sits above rest, -1
 * when below. Which of those a mechanism needs depends on how the servo horn
 * is mounted and which way the linkage pulls -- on the bench 2026-09-27 a
 * hardcoded downward sweep moved the arm *out* of the trigger on arm, because
 * this mechanism needs the other direction. */
#define TRAP_CYCLE_ARM_DIR \
    ((TRAP_CYCLE_ANGLE_ARMED >= TRAP_CYCLE_ANGLE_REST) ? 1 : -1)

/* The angle actually held while ARMED: the wall, relaxed *away* from it by the
 * backoff -- which means subtracting in the direction of travel, not adding a
 * fixed sign. */
#define TRAP_CYCLE_ANGLE_HOLD \
    (TRAP_CYCLE_ANGLE_ARMED - TRAP_CYCLE_ARM_DIR * TRAP_CYCLE_HOLD_BACKOFF_DEG)

/* Arming speed: degrees advanced per tick. 1 deg / TRAP_CYCLE_TICK_MS keeps
 * the load gentle so the arm does not slam into the wall. Unchanged from
 * the prototype. */
#define TRAP_CYCLE_ARM_STEP_DEG 1

/* The tick period trap_cycle_tick() assumes. This component keeps no clock
 * of its own -- see this file's own header comment on why time is always a
 * parameter -- so this is documentation for the caller, not something this
 * file enforces. Unchanged from the prototype. */
#define TRAP_CYCLE_TICK_MS 20

/* Runtime geometry: a calibrated trap's measured angles (components/
 * trap_calibration) replace the build defaults above for the whole cycle. The
 * sweep direction follows from the two angles. Until this is called, the
 * cycle uses the build defaults. One servo per board, so this is file-level
 * state in trap_cycle.c rather than a field every caller has to carry. */
#define TRAP_CYCLE_GEOMETRY_MIN_TRAVEL_DEG 5

/* Both in [0, 180] and at least TRAP_CYCLE_GEOMETRY_MIN_TRAVEL_DEG apart. */
bool trap_cycle_geometry_valid(int released, int armed);

/* Returns false and changes nothing if the pair is not valid. Call before
 * trap_cycle_init(). */
bool trap_cycle_set_geometry(int released, int armed);

/* The angle IDLE and FIRED rest at under the current geometry. */
int trap_cycle_released_angle(void);

typedef enum {
    TRAP_CYCLE_IDLE = 0, /* resting, not armed                          */
    TRAP_CYCLE_ARMING,   /* travelling towards TRAP_CYCLE_ANGLE_ARMED   */
    TRAP_CYCLE_ARMED,    /* holding against the mechanical end          */
    TRAP_CYCLE_FIRED,    /* released                                    */
} trap_cycle_state_t;

/* Caller-owned, no malloc: one instance per release board. */
typedef struct {
    trap_cycle_state_t state;
    int angle; /* current commanded servo angle, degrees */
} trap_cycle_t;

/* Always yields IDLE at TRAP_CYCLE_ANGLE_REST, regardless of whatever was in
 * memory before -- see this file's header comment on a reboot mid-arm. The
 * caller is responsible for actually commanding the servo there (see
 * trap_cycle_angle()); this call only decides what the state ought to be. */
void trap_cycle_init(trap_cycle_t *tc);

/* A debounced arm-button press edge arrived (see button_debounce.h -- this
 * component does not debounce on its own). Starts arming from IDLE or
 * re-arms from FIRED; a no-op while ARMING (already under way, and must not
 * restart the sweep from the top) or ARMED (already holding -- see this
 * file's header comment for why this diverges from the prototype). */
void trap_cycle_on_arm_press(trap_cycle_t *tc);

/* One tick of TRAP_CYCLE_TICK_MS. A no-op outside ARMING. While ARMING,
 * checks wall_reached() against the angle this tick started at -- the same
 * order the prototype used, which is why reaching the wall and reporting
 * ARMED are one tick apart rather than the same tick; see trap_cycle.c's
 * own comment on wall_reached() for the placeholder it stands in for. */
void trap_cycle_tick(trap_cycle_t *tc);

typedef enum {
    TRAP_CYCLE_FIRE_IGNORED = 0, /* not ARMED: nothing to release */
    TRAP_CYCLE_FIRE_RELEASED,    /* was ARMED: released, now FIRED */
} trap_cycle_fire_result_t;

/* A FIRE arrived over the trigger link. Only ARMED actually releases -- a
 * FIRE that arrives mid-ARMING (the mechanism has not reached its stop) or
 * while IDLE or already FIRED is IGNORED and leaves state and angle
 * completely undisturbed, the same "safe to apply twice" discipline
 * messages.md asks of every receiver. */
trap_cycle_fire_result_t trap_cycle_on_fire(trap_cycle_t *tc);

typedef enum {
    TRAP_CYCLE_DISARM_NOOP = 0,   /* FIRED: untouched -- only a person clears it */
    TRAP_CYCLE_DISARM_RELEASED,   /* was ARMING or ARMED: released, without recording a capture */
    TRAP_CYCLE_DISARM_IDLE_DRIVEN, /* was already IDLE: nothing to release, but
                                     * the servo is driven to rest anyway --
                                     * see this function's own doc comment */
} trap_cycle_disarm_result_t;

/* DISARM arrived (forwarded from the station, by way of the reader -- see
 * apps/reader/main.c's own header comment on why this must be real). Both
 * ARMING and ARMED release to TRAP_CYCLE_ANGLE_FIRED -- interrupting a
 * sweep already under way, not only a fully-armed trap, since a mechanism
 * under continuous stall-current load (docs/pending.md) should not have to
 * finish winding before an operator's disarm takes effect. The resulting
 * state is always IDLE, never FIRED: that is the whole point of "without
 * recording a capture" -- FIRED is what apps/reader/main.c's mirroring
 * turns into a CAPTURED-eligible report, and DISARM must never be
 * mistakable for one.
 *
 * IDLE is no longer a plain no-op: under the position model "go to rest" is
 * always a valid instruction the node obeys, even with nothing armed to
 * release -- this is what closes a recorded operator-facing gap (the
 * station page offers Desarmar on an idle trap, and it used to silently do
 * nothing). The angle is (re)written to TRAP_CYCLE_ANGLE_FIRED and the
 * result is TRAP_CYCLE_DISARM_IDLE_DRIVEN, distinguished from RELEASED so a
 * caller never reports a release that did not happen. Only FIRED stays a
 * true no-op: only a person clears FIRED, the same rule
 * station_node_state_reset() already applies on the other board. */
trap_cycle_disarm_result_t trap_cycle_on_disarm(trap_cycle_t *tc);

trap_cycle_state_t trap_cycle_state(const trap_cycle_t *tc);

/* The angle the caller should have the servo hold right now. Valid after
 * every call above -- this component never leaves an intermediate value
 * uncommitted between calls. */
int trap_cycle_angle(const trap_cycle_t *tc);

#endif /* TRAP_CYCLE_H */
