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
 */
#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    /* Not paired yet (reader) or no PING heard yet (release): fast, even
     * blink so "still searching" is obvious from across a room. */
    STATUS_LED_UNPAIRED = 0,
    /* Paired but not armed: a brief pulse once a second, so "alive and
     * idle" is not mistaken for "off" or "dead" at a glance. */
    STATUS_LED_IDLE,
    /* Winding towards the mechanical stop (release only -- see
     * components/trap_cycle): an even blink, gentler than UNPAIRED's fast
     * search pattern but unmistakably not IDLE's occasional blip or
     * ARMED's solid light. Ported from the two-button bench prototype's
     * own arming blink (git show 331749b:src/main.c). */
    STATUS_LED_ARMING,
    /* Armed and holding against the mechanical end: solid on. Once meant
     * "the reader thinks it commanded ARMED"; now it is only ever lit by
     * the board that actually holds the servo there (see
     * components/trap_cycle), so solid-on finally means the same physical
     * fact everywhere it appears. */
    STATUS_LED_ARMED,
    /* Fired and waiting for the physical reset (reader only): two quick
     * pulses, then a pause, repeating once a second. A fired trap is not
     * "idle, ready to arm" -- it needs a person -- and rendering it as
     * plain IDLE (this firmware's behaviour before this mode existed) hid
     * exactly that difference from whoever glanced at it. The double pulse
     * reads as a "look at me" attention pattern, distinct from IDLE's
     * single, calmer blip -- see status_led.c for the exact numbers and
     * the transition count that proves the two cannot be confused inside
     * one second of watching. */
    STATUS_LED_FIRED,
} status_led_mode_t;

/* UNPAIRED: 4 Hz, 50% duty. Fast enough that even a fraction of a second of
 * looking cannot confuse it with ARMED's solid light or IDLE's slow pulse --
 * see status_led.c for the exact numbers this trades off. */
#define STATUS_LED_UNPAIRED_PERIOD_MS 250u
#define STATUS_LED_UNPAIRED_ON_MS     125u

/* IDLE: one short pulse per second. The gap between pulses (900 ms) is
 * shorter than a one-second observation window (1000 ms), so the pulse is
 * guaranteed to fall inside any full second of watching -- the requirement
 * that ruled out the more relaxed "every couple of seconds" this was first
 * sketched as. */
#define STATUS_LED_IDLE_PERIOD_MS 1000u
#define STATUS_LED_IDLE_ON_MS     100u

/* ARMING: even 50% duty blink, period 200 ms -- the release board's own
 * cadence, ported unchanged from the two-button prototype: LED_BLINK_TICKS
 * (5) * TICK_MS (20 ms) = 100 ms per half-cycle. 10 transitions a second,
 * deliberately not equal to UNPAIRED's 8 or FIRED's 4 -- see status_led.c
 * for the exact numbers this trades off. */
#define STATUS_LED_ARMING_PERIOD_MS 200u
#define STATUS_LED_ARMING_ON_MS     100u

/* FIRED: two 100 ms pulses separated by a 100 ms gap, then off for the rest
 * of a 1000 ms period -- 4 transitions a second, deliberately between
 * IDLE's 2 and UNPAIRED's 8 rather than reusing either, so a mis-timed
 * glance cannot land on a count that also belongs to another mode. Same
 * period as IDLE on purpose: this is the mode most likely to be watched
 * back-to-back with IDLE (a trap goes IDLE -> ARMED -> FIRED), and sharing
 * a period makes "two blips instead of one" the only thing that changes. */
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
