/* Status LED policy: given a mode and a monotonic clock reading, decides
 * whether the LED should be lit right now.
 *
 * This exists because a full day of bring-up was lost to a state -- paired,
 * armed, reading -- that existed only in a serial log the station link was
 * already using. A person standing at the trap had no way to see what the
 * node thought it was doing, and the node had no way to say so.
 *
 * It doubles as the live diagnostic for the "fires a couple of times, then
 * stops" bug: watching this LED shows instantly whether a node that stopped
 * firing is still armed or quietly fell out of it, which the serial log
 * alone could not show without a cable at the trap.
 *
 * Deciding "on or off" is pure arithmetic on a millisecond counter -- no
 * GPIO, no timer, no ESP-IDF -- so it is plain C and host-tested, exactly
 * like rfid_frame takes bytes instead of reading a UART. The caller (an app
 * under apps/) owns the one gpio_set_level() call and the one clock read
 * per loop iteration; nothing here blocks or sleeps.
 *
 * Which mode the trap shows is components/local_trap's
 * local_trap_led_mode(): while the trap's cycle is ARMING, ARMED or FIRED,
 * that state; while IDLE, the link to the station (UNPAIRED until it reaches
 * the gateway, CONNECTED once it does). The modes were designed when the trap
 * was two boards, a reader showing the link and a release board showing the
 * cycle (retired December 2026); the per-mode comments below still name the
 * board each mode was first drawn for, and their reasoning about telling the
 * modes apart holds unchanged on the one board that shows them all now.
 */
#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    /* Not paired yet (reader) or no PING heard yet (release): fast, even
     * blink so "still searching" is obvious from across a room. */
    STATUS_LED_UNPAIRED = 0,
    /* Connected and not doing anything the mechanism needs watched (release
     * only): dark. Replaces this component's original once-a-second IDLE
     * pulse, which existed so "alive and idle" would not be mistaken for
     * "off or dead" -- but a person standing at the trap reads ANY blinking
     * as "something is happening", and a connected, resting trap is not.
     * This is this project's own earlier bench prototype's answer (git show
     * 331749b:src/main.c: "Off while idle, blinking while the trap arms,
     * solid once armed"), and it is what frees STATUS_LED_ARMED's solid
     * light to mean only "armed" below. UNPAIRED's fast blink already owns
     * "something is wrong, still searching", so a dark, connected-idle
     * release and a still-hunting-for-its-peer one stay tellable apart --
     * see test_release_vocabulary_is_pairwise_distinguishable in
     * test_status_led.c for the property this depends on, checked against
     * every other mode this board can show, not just UNPAIRED. */
    STATUS_LED_OFF,
    /* Winding towards the mechanical stop (release only -- see
     * components/trap_cycle): an even blink, gentler than UNPAIRED's fast
     * search pattern but unmistakably not OFF's dark or ARMED's solid
     * light. Ported from the two-button bench prototype's own arming blink
     * (git show 331749b:src/main.c). */
    STATUS_LED_ARMING,
    /* Armed and holding against the mechanical end (release): solid on.
     * This is the one fact worth seeing from across a clearing on the
     * board that owns the trap cycle -- a wound net must never look like a
     * slack one.
     *
     * A previous change argued solid should mean exactly this, and only
     * this, on every board that shows it ("the trap is primed to fire"),
     * so that a solid light would never need a second look to know which
     * board you were reading. This header now breaks that promise:
     * STATUS_LED_CONNECTED, below, reuses this exact solid-on arithmetic to
     * mean something else entirely on the reader.
     *
     * Why it is still right to break: the reader carries the antenna, not
     * the servo, and has no armed state of its own to report -- "armed" was
     * never a reading its LED could honestly have, so there was nothing for
     * the old shared meaning to protect there in the first place. What the
     * operator actually wants, standing at one trap and looking at both
     * boards' LEDs, is answered by two solids at once: "the link is up, and
     * the net is armed" -- one glance, two facts, rather than one fact whose
     * meaning depends on remembering which board you are looking at.
     *
     * What it costs: "solid" is no longer a single, board-independent fact
     * -- it is a per-board word again, the same way UNPAIRED's blink was
     * already one meaning on the reader (no peer answered yet) and a
     * different one on the release (no PING heard yet). Someone who has
     * only ever watched one board must learn the other board's own meaning
     * before trusting its solid light. That relearning is cheap here
     * specifically because the two boards are always read together at the
     * same trap -- see STATUS_LED_CONNECTED below for the other half of
     * this argument. */
    STATUS_LED_ARMED,
    /* Fired and waiting for the physical reset (release only -- see
     * STATUS_LED_CONNECTED below for why the reader no longer shows this):
     * two quick pulses, then a pause, repeating once a second. A fired trap
     * is not "idle, ready to arm" -- it needs a person -- and rendering it
     * as plain OFF would hide exactly that difference from whoever glanced
     * at it. The double pulse reads as a "look at me" attention pattern,
     * distinct from every other mode this board can show -- see
     * status_led.c for the exact numbers and status_test_led.c's pairwise
     * check for the proof none of them can be confused inside one second of
     * watching. */
    STATUS_LED_FIRED,
    /* Connected (reader only): solid on, the identical pattern ARMED uses
     * above -- by design, not by accident. See ARMED's own comment for the
     * full argument this settles; the short version is that the reader has
     * no armed state to protect, so its LED has only ever had one useful
     * fact to show once paired: the link is up. Giving that fact its own
     * name, rather than having reader code write `mode = STATUS_LED_ARMED`
     * for a concept this board does not have, is the whole reason this is a
     * separate enumerator instead of the reader simply reusing
     * STATUS_LED_ARMED directly -- each board's vocabulary stays locally
     * honest even though the two render identically. See
     * test_connected_and_armed_share_the_identical_solid_pattern_by_design
     * in test_status_led.c for the property this depends on staying true,
     * and its own comment for why that pairing is deliberately exempt from
     * the "every mode must be distinguishable" rule that governs every
     * other pair in a single board's own vocabulary. */
    STATUS_LED_CONNECTED,
} status_led_mode_t;

/* UNPAIRED: 4 Hz, 50% duty. Fast enough that even a fraction of a second of
 * looking cannot confuse it with ARMED/CONNECTED's solid light or OFF's dark
 * -- see status_led.c for the exact numbers this trades off. */
#define STATUS_LED_UNPAIRED_PERIOD_MS 250u
#define STATUS_LED_UNPAIRED_ON_MS     125u

/* OFF has no timing constants of its own: it is unconditionally dark (see
 * status_led.c), the same "nothing to compute" shape as ARMED's
 * unconditionally-lit case. The once-a-second-pulse constants this mode used
 * to need (STATUS_LED_IDLE_PERIOD_MS / STATUS_LED_IDLE_ON_MS) are gone along
 * with the pulse itself -- see STATUS_LED_OFF's own comment above. */

/* ARMING: even 50% duty blink, period 200 ms -- the release board's own
 * cadence, ported unchanged from the two-button prototype: LED_BLINK_TICKS
 * (5) * TICK_MS (20 ms) = 100 ms per half-cycle. 10 transitions a second,
 * deliberately not equal to UNPAIRED's 8 or FIRED's 4 -- see status_led.c
 * for the exact numbers this trades off. */
#define STATUS_LED_ARMING_PERIOD_MS 200u
#define STATUS_LED_ARMING_ON_MS     100u

/* FIRED: two 100 ms pulses separated by a 100 ms gap, then off for the rest
 * of a 1000 ms period -- 4 transitions a second, deliberately between OFF's
 * 0 and UNPAIRED's 8 rather than reusing either, so a mis-timed glance
 * cannot land on a count that also belongs to another mode this board can
 * show. Sharing a 1000 ms period with UNPAIRED is incidental, not load-
 * bearing the way it was when IDLE shared it too (that pairing is what the
 * removed test_fired_and_idle_disagree_partway_through_their_shared_period
 * used to guard; FIRED and OFF need no equivalent test, since OFF has no
 * "on" instant at all to collide with FIRED's two). */
#define STATUS_LED_FIRED_PERIOD_MS 1000u
#define STATUS_LED_FIRED_PULSE_MS  100u
#define STATUS_LED_FIRED_GAP_MS    100u

/* Decides whether the LED is lit at now_ms, a caller-supplied monotonic
 * milliseconds reading (e.g. esp_timer_get_time() / 1000). No state is kept
 * here and no wall-clock or mode-change instant is needed: the same
 * (mode, now_ms) pair always yields the same answer, because every pattern
 * below is a plain repeating cycle addressed by now_ms modulo its period,
 * not by "time since the mode last changed". An unrecognised mode reads as
 * off, the same "fail quiet, not fail convincing" choice rfid_frame and cobs
 * make for malformed input. */
bool status_led_is_on(status_led_mode_t mode, uint32_t now_ms);

#endif /* STATUS_LED_H */
