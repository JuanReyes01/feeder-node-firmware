/* Button debounce and press-edge detection: given a raw pin level and a
 * monotonic time in milliseconds, decides whether a genuine *press* just
 * happened.
 *
 * This exists for the physical reset button a person presses at the trap
 * after removing the animal (docs/protocol/messages.md open question #3:
 * a fired trap needs a person, not a command). A mechanical switch bounces
 * for single-digit-to-tens of milliseconds when it makes or breaks contact,
 * and a person's finger holds it down for hundreds of milliseconds or more.
 * Reading the raw pin directly would turn one press into a burst of
 * spurious edges during the bounce, and reading it on every loop pass would
 * fire again and again for as long as the button stays held -- neither is
 * "one press, one event".
 *
 * Deciding this is pure arithmetic on a caller-supplied millisecond counter
 * -- no GPIO, no timer, no ESP-IDF -- so it is plain C and host-tested,
 * exactly like status_led_is_on() takes a mode and a clock reading instead
 * of reading a pin itself. The caller (an app under apps/) owns the one
 * gpio_get_level() call and the one clock read per loop iteration, and is
 * also the one that knows the wiring's active level (pull-up vs pull-down):
 * this component only ever sees "pressed" or "not pressed", already
 * resolved.
 */
#ifndef BUTTON_DEBOUNCE_H
#define BUTTON_DEBOUNCE_H

#include <stdbool.h>
#include <stdint.h>

/* How long a raw level must hold steady before it is trusted. Chosen to sit
 * comfortably between the two durations this file's header comment
 * describes: a cheap tactile switch's bounce settles within single-digit
 * to ~20 ms, and messages.md's own "hundreds of ms" is the shortest a
 * person's press is expected to last. 30 ms gives roughly 1.5-3x margin
 * over the bounce and stays more than 3x under the shortest real press, so
 * neither end of that gap is cut close. */
#define BUTTON_DEBOUNCE_STABLE_MS 30u

/* Caller-owned, no malloc: one instance per physical button, initialised
 * once and updated every time the caller samples its pin. */
typedef struct {
    bool debounced_pressed;  /* last settled (debounced) state */
    bool last_raw_pressed;   /* most recent raw sample seen */
    uint32_t last_change_ms; /* when last_raw_pressed last flipped */
} button_debounce_t;

/* Starts a button as released. A button already physically held down at
 * power-on is not a case this firmware needs to special-case: the first
 * raw sample that reads pressed is treated the same as any other level
 * change (see button_debounce_update()) and still has to hold steady for
 * BUTTON_DEBOUNCE_STABLE_MS before it counts, so init is correct either
 * way, not just in the common case. */
void button_debounce_init(button_debounce_t *btn);

/* Feeds one raw sample (already resolved to "pressed" or "not pressed" by
 * the caller -- see this file's header comment) and the current monotonic
 * millisecond reading. Returns true exactly once per genuine press: the
 * instant the debounced state settles from released to pressed. Returns
 * false in every other case, including:
 *   - the raw level is bouncing (has not held steady for
 *     BUTTON_DEBOUNCE_STABLE_MS yet)
 *   - the button is being held down (already debounced-pressed)
 *   - the button has settled into released (a release is not a press)
 * so one physical press produces exactly one true, and holding the button
 * down never produces a second one until it is released and pressed again.
 *
 * now_ms is treated as it wraps: (now_ms - last_change_ms) is computed with
 * unsigned arithmetic, the same wraparound reasoning
 * station_msg_id_seq_next() relies on for its own uint16_t counter, so a
 * button held across a millisecond-counter rollover still debounces
 * correctly. */
bool button_debounce_update(button_debounce_t *btn, bool raw_pressed, uint32_t now_ms);

#endif /* BUTTON_DEBOUNCE_H */
