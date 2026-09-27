/* The single-board trap's own policy: apps/reader/main.c's READER_LOCAL_SERVO
 * build owns components/trap_cycle directly (the servo is this board's own
 * GPIO26 now, not a message to a separate release board) -- see
 * apps/reader/main.c's own header comment for the full architecture change.
 * This component holds the three decisions that used to live implicitly in
 * the two-board split, pulled out and host-tested the same reason
 * station_proto.h's station_should_attempt_fire() already was: "this exact
 * decision is host-tested, including against the station link this file now
 * also carries", where "this file" there meant apps/reader/main.c, ESP-IDF
 * app code that cannot run on the host.
 *
 * local_trap_on_arm() / local_trap_on_disarm() -- the ARM/DISARM downlink's
 * call site, in this configuration. Deliberately thin wrappers around
 * trap_cycle's own on_arm_press()/on_disarm(): the entire point of naming
 * them is that apps/reader/main.c's dispatch_station_frame() calls THESE,
 * never station_node_state_arm()/disarm() directly, so the "wrong door"
 * mistake this codebase has already made once (see
 * station_node_state_mark_armed()'s own doc comment in station_proto.h,
 * "the bug this function used to have") cannot recur at this call site: a
 * caller reaching for the guarded command would find no station_node_state_t
 * parameter here to reach for. station_node_state_arm()'s FIRED/FAULT guard
 * exists for a remote command with nobody at the trap to have checked it --
 * true of the two-board split's ARM downlink, no longer true here, since ARM
 * now IS the physical action a person's button press used to be.
 *
 * local_trap_sync_node_state() -- mirrors this board's own trap_cycle state
 * into its station-facing node_state, every tick, the same mapping
 * apps/reader/main.c's apply_release_state() already used for a REPORT
 * arriving over the wire from a separate release board. Reused verbatim
 * here against the LOCAL cycle instead: the mapping (mark_armed() only from
 * ARMED, mark_fired() from FIRED, the guarded disarm() from IDLE/ARMING so a
 * sweep in progress cannot be reported as ARMED, and cannot clobber a FIRED
 * or FAULT this node already latched) does not change depending on where
 * the state came from -- only whether it arrived over ESP-NOW or was read
 * straight out of RAM.
 *
 * local_trap_release_should_report_unreachable() -- the pure form of
 * apps/reader/main.c's check_release_liveness() guard. That function needs
 * UART, RFID and a timer to run and cannot be tested on the host; this is
 * the exact boolean it collapses to, with has_remote_release standing in
 * for the #ifdef READER_LOCAL_SERVO that decides which build even calls it.
 * A trap that works while reporting a fault is as wrong as one that fails
 * while reporting health -- this is the one place that invariant is
 * host-tested rather than merely inspected.
 */
#ifndef LOCAL_TRAP_H
#define LOCAL_TRAP_H

#include <stdbool.h>
#include <stdint.h>

#include "station_proto.h"
#include "trap_cycle.h"
#include "status_led.h"

/* ARM downlink, in this configuration: starts the sweep, the same act a
 * button press at the trap used to be -- see apps/reader/main.c's own
 * header comment for why a remote command can stand in for that press now.
 * Allowed from FIRED (re-arms) exactly as trap_cycle_on_arm_press() already
 * allows: this answers messages.md's open question #3 ("can a fired trap
 * be re-armed remotely, or does it always need a person") for this
 * configuration -- yes, remotely, because the servo IS the mechanism this
 * board owns, and re-arming it needs nothing a station operator cannot
 * already see and decide from the trap's own reported state. */
void local_trap_on_arm(trap_cycle_t *cycle);

/* DISARM downlink, in this configuration: releases without recording a
 * capture, same physical motion FIRE uses -- see trap_cycle_on_disarm()'s
 * own doc comment. Returns the result so the caller can log it, the same
 * way apps/release/main.c already does for its own button-driven disarm. */
trap_cycle_disarm_result_t local_trap_on_disarm(trap_cycle_t *cycle);

/* Mirrors cycle_state into node_state -- call once per tick (or once per
 * transition; both are safe, see this file's header comment on why every
 * branch here is idempotent). */
void local_trap_sync_node_state(trap_cycle_state_t cycle_state, station_node_state_t *node_state);

/* Whether check_release_liveness() (apps/reader/main.c) should ever raise
 * STATION_FAULT_RELEASE_UNREACHABLE: only when this configuration genuinely
 * has a remote release board (has_remote_release) that was paired (paired)
 * and has since gone quiet (!peer_alive). has_remote_release short-circuits
 * the other two in the single-board build, where there is no peer to lose in
 * the first place -- see this file's own header comment. */
/* What to do with an ARM's expires_epoch. */
typedef enum {
    LOCAL_TRAP_ARM_ACCEPT,            /* in date, or no expiry at all        */
    LOCAL_TRAP_ARM_ACCEPT_UNVERIFIED, /* cannot judge: obey, but report it   */
    LOCAL_TRAP_ARM_REFUSE_EXPIRED,    /* judged, and it has passed           */
} local_trap_arm_verdict_t;

/* Should this ARM still be obeyed?
 *
 * messages.md: `expires_epoch` of 0 means "until disarmed", so it is never
 * stale. Anything else is a real deadline, and judging it needs a clock the
 * node can trust -- which it does not always have: the RTC takes a moment to
 * sync after a cold boot, and a dead backup cell means never.
 *
 * When it cannot judge, it obeys and says so. Refusing would be the safer
 * half of the trade in isolation, but a trap that cannot be armed until its
 * clock syncs is a trap that cannot be used, and with a dead RTC it would
 * never arm again. Arming still requires a person to place the cord, and the
 * station already shows that nothing verified the mechanism. The client made
 * this call on 2026-09-27. */
local_trap_arm_verdict_t local_trap_arm_expiry_verdict(uint32_t expires_epoch,
                                                       uint32_t now_epoch,
                                                       bool clock_trusted);

/* Which LED mode a single-board trap should show.
 *
 * The two-board design splits this deliberately: the reader's LED reports the
 * link and the release's reports the trap, and an operator reads both at once
 * as one composite answer (apps/reader/main.c's own comment on
 * update_status_led()). A single-board trap has one LED for both facts, so it
 * has to compose them itself.
 *
 * The rule: while the trap is doing something -- ARMING, ARMED, FIRED -- that
 * state wins, because it is what matters to whoever is standing at the trap,
 * and ARMED in particular is the one fact that must never be guessed at. Only
 * when the trap is IDLE does the LED fall back to reporting the uplink, since
 * an idle trap nobody can hear is the failure that otherwise looks identical
 * to an idle trap working perfectly.
 *
 * Fixed on the bench 2026-09-27: the reader's LED read `paired`, the *release*
 * pairing flag, which `discover_release()` being compiled out of this build
 * means can never become true. It blinked "unpaired" forever, on a trap that
 * was working. */
status_led_mode_t local_trap_led_mode(trap_cycle_state_t state, bool uplink_paired);

/* How long the servo keeps being driven after it last had somewhere to go.
 * Long enough for the arm to actually arrive; short enough that a trap at
 * rest is not burning current.
 *
 * 700 ms was a guess and it was wrong: on the bench 2026-09-27 a disarm
 * appeared not to work at all, because the arm needs longer than that to
 * travel back through a mechanism with real friction, and the drive was being
 * cut partway. The servo stopped wherever it had got to.
 *
 * It is a property of the mechanism, not of this code, so it is overridable
 * and generous by default. Erring long costs some current on an idle trap;
 * erring short leaves the arm somewhere nobody chose. */
#ifndef LOCAL_TRAP_SETTLE_MS
#define LOCAL_TRAP_SETTLE_MS 3000u
#endif

/* Should the servo still be driven this pass?
 *
 * A servo commanded to a position it cannot quite reach hunts for it forever:
 * it buzzes, it heats, and it draws current the whole time. Reported on the
 * bench 2026-09-26 -- "el desarme deja sonando el servo" -- because the main
 * loop wrote an angle every pass unconditionally, including while IDLE, when
 * the trap is holding nothing at all.
 *
 * ARMING is the only state that must always be driven: the arm is still
 * moving and has nowhere to hold yet. IDLE, ARMED, and FIRED all hold
 * nothing that needs sustained power: the mechanism latches over-centre once
 * armed, verified on the bench 2026-09-27 by de-energising the servo with
 * the trap armed -- repeatedly -- and watching it stay put with no signal at
 * all. That is what makes ARMED safe to release the same way IDLE/FIRED
 * already were: once the arm has had LOCAL_TRAP_SETTLE_MS to finish
 * travelling, the signal stops and the servo goes limp and silent. This is
 * also the fix for the sustained ARMED hold that used to brown this node's
 * pack out -- driving a stop the servo could not quite reach for the whole
 * armed period was stall current, sustained, for as long as the trap sat
 * armed.
 *
 * This is a property of THIS mechanism's geometry, not of this code: a
 * mechanism that does not latch over-centre would need ARMED added back to
 * the always-driven case above, or it will not actually hold anything.
 *
 * `ms_since_angle_change` is the caller's own clock; this function keeps
 * none, like every other pure component here. */
bool local_trap_servo_should_be_driven(trap_cycle_state_t state,
                                       uint32_t ms_since_angle_change);

bool local_trap_release_should_report_unreachable(bool has_remote_release, bool paired,
                                                    bool peer_alive);

/* Reboots are frequent on this bench (the operator disconnects the cell
 * between tests), and local_cycle is RAM-only -- trap_cycle_init() always
 * yields IDLE at TRAP_CYCLE_ANGLE_REST "regardless of whatever was in memory
 * before" (trap_cycle.h's own header comment). Before this, the app parked
 * the servo there on every boot -- so an ARMED trap's own arm physically
 * moved on reboot and the trap released, in silence, even though the latch
 * (local_trap_servo_should_be_driven() above) would otherwise have held it
 * completely untouched. apps/reader/main.c now persists local_cycle's own
 * (state, angle) to NVS on every state change; this is the pure decision of
 * what to boot into given whatever that NVS read comes back with.
 *
 * The table, exactly:
 *
 *   persisted            | on boot                    | why
 *   --------------------- ----------------------------- --------------------
 *   ARMED, valid angle    | ARMED, at that angle        | the arm is already
 *                         |                              there; re-asserting
 *                         |                              it moves nothing
 *   FIRED                 | FIRED, at ANGLE_FIRED        | only a person
 *                         |                              clears FIRED; the
 *                         |                              persisted angle is
 *                         |                              ignored, since
 *                         |                              ANGLE_FIRED ==
 *                         |                              ANGLE_REST anyway
 *   ARMING                | IDLE, at REST                | interrupted
 *                         |                              mid-travel, not
 *                         |                              over-centre: the
 *                         |                              cord has already
 *                         |                              fallen
 *   nothing / unreadable /| IDLE, at REST                | today's
 *   IDLE / a corrupt or   |                              conservative
 *   out-of-range angle    |                              default
 *
 * A restored ARMED is an ASSUMPTION, not an observation -- this project's own
 * rule is "state is reported, never assumed" (docs/protocol/messages.md),
 * and this is the one place that rule has to bend: NVS says armed, but
 * nothing this boot has actually looked at the mechanism. If someone moved
 * the arm by hand while the board was off, this will report armed about a
 * trap that is not. That is still strictly better than the alternative this
 * replaces -- silently releasing an armed trap on every reboot -- so it
 * ships, but the caller MUST log a restored ARMED distinctly from an
 * observed one (see local_trap_boot_origin_t below and its call site's own
 * comment in apps/reader/main.c) and must NOT put "restored vs observed" on
 * the wire: that is a separate decision, not made here.
 *
 * `have_persisted` is false for a fresh part or a failed NVS read -- the
 * caller's own two nvs_get calls, not this function's concern, the same
 * boundary hello_boot_count_next()'s own `bool found` argument already
 * draws. `persisted_angle` is validated against the servo's own valid range
 * (servo_pwm.h's own "clamps to [0, 180]" convention -- this function
 * rejects instead of clamping, since a clamp would silently move the arm to
 * a boundary nobody chose). */
typedef enum {
    LOCAL_TRAP_BOOT_DEFAULT = 0,          /* nothing to restore: IDLE at REST */
    LOCAL_TRAP_BOOT_RESTORED_ARMED,       /* ARMED restored -- an ASSUMPTION  */
    LOCAL_TRAP_BOOT_RESTORED_FIRED,       /* FIRED restored, at ANGLE_FIRED   */
    LOCAL_TRAP_BOOT_INTERRUPTED_ARMING,   /* mid-sweep, released -> IDLE      */
} local_trap_boot_origin_t;

typedef struct {
    trap_cycle_state_t state;
    int angle;
    local_trap_boot_origin_t origin; /* which table row applied -- for the
                                       * caller's own distinct log line */
} local_trap_boot_state_t;

local_trap_boot_state_t local_trap_restore_boot_state(bool have_persisted,
                                                       trap_cycle_state_t persisted_state,
                                                       int persisted_angle);

#endif /* LOCAL_TRAP_H */
