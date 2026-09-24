/* Pending capture: tracks a fire request from the moment FIRE is sent until
 * the release confirms it (LINK_MSG_FIRED), reports it could not fire
 * (LINK_MSG_FIRE_FAILED), or enough time passes that neither arrives.
 *
 * This is the fix for the bug this repository's own bench found:
 * apps/reader/main.c's ask_the_release_to_fire() used to return true --
 * and its caller went on to report a capture -- the instant FIRE was
 * handed to trigger_link_send(), before anyone had heard back. ESP-NOW
 * send is not delivery, and delivery is not proof the servo moved;
 * LINK_MSG_FIRED is. A capture is only real once that arrives.
 *
 * Pure state on a caller-supplied clock -- no GPIO, no radio, no ESP-IDF --
 * so it is plain C and host-tested, the same shape as button_debounce and
 * status_led before it: the caller (apps/reader/main.c) owns the one
 * trigger_link_send() call and the one esp_timer_get_time() read; this file
 * only ever decides what the outcome means.
 *
 * Microseconds, not milliseconds: unlike button_debounce/status_led (whose
 * callers deliberately downsample esp_timer_get_time() to milliseconds for
 * human-scale GPIO polling and blink timing), this component sits directly
 * in the same microsecond domain apps/reader/main.c already uses for every
 * other trigger-link latency number (tag_seen_us, last_fire_us, and the
 * "CONFIRMED: %lld us from tag to confirmation" log line this fix's own
 * bench numbers came from). Converting to milliseconds here would lose
 * exactly the precision that log line depends on for nothing gained.
 *
 * Documented edge cases, and why each is handled the way it is:
 *
 *   - A second tag read while a fire is still AWAITING: refused by
 *     pending_capture_begin() returning false and leaving the first fire's
 *     state untouched. See that function's own doc comment for why a
 *     second, overlapping story is worse than losing one tag read that a
 *     bird is, in practice, likely to present again seconds later.
 *
 *   - A FIRED (or FIRE_FAILED) arriving after a timeout already reported a
 *     FAULT: on_fired()/on_fire_failed() report IGNORED once state is back
 *     to IDLE, so a stale confirmation can never contradict a fault already
 *     sent. This component has no fire_id to check identity with -- this
 *     codebase's trigger link does not put one on the wire yet, unlike
 *     messages.md's own FIRE/FIRED catalogue, which names one -- so
 *     "nothing is AWAITING" is the only signal available. What makes that
 *     enough in practice: apps/reader/main.c's FIRE_COOLDOWN_MS (5000 ms)
 *     already blocks a *second real* fire from starting until long after
 *     PENDING_CAPTURE_TIMEOUT_US (250 ms) has resolved the first one, so a
 *     late reply arriving inside that gap has nothing else in flight to be
 *     mistaken for. A future slice that adds fire_id to the wire could
 *     check identity directly instead of relying on that numeric gap; this
 *     fix does not, since neither FIRE nor FIRED/FIRE_FAILED carry one in
 *     this codebase today and adding that is a larger, separate change.
 *
 *   - The board rebooting mid-flight: RAM is gone, so whatever this struct
 *     held is gone with it -- pending_capture_init() always yields IDLE
 *     (see its own test, which starts from memory deliberately filled with
 *     garbage first). The real-world consequence is accepted, not solved,
 *     here: a servo that genuinely moved right before a reboot is never
 *     reported, and the trap silently stays ARMED (never marked FIRED)
 *     rather than falsely claiming FIRED with no evidence. That is the same
 *     conservative failure this whole fix chooses everywhere else --
 *     understating certainty, never overstating it -- and closing it for
 *     real needs the SD record apps/reader/main.c's own header comment
 *     already lists as "not here yet", not a change to this component.
 */
#ifndef PENDING_CAPTURE_H
#define PENDING_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

/* messages.md: FIRE/FIRED both carry `tag[7]`; RFID_TAG_BYTES and
 * STATION_TAG_BYTES are the same 7 for the same reason. Not `#include`d
 * from either component here -- this file does not otherwise depend on
 * rfid_frame or station_proto, and a bare width is one line, not a new
 * component dependency. */
#define PENDING_CAPTURE_TAG_BYTES 7

/* Chosen from this fix's own bench measurements: a confirmed fire took
 * 3.6 ms with the trigger link alone and 10.7 ms with the station link's
 * UART/COBS work also sharing the core -- see this fix's report for the
 * bench that produced these. That is not the whole story apps/reader/
 * main.c's loop adds on top: service_the_link() drains the trigger link's
 * queue at the *top* of each loop pass, but the same pass can then block
 * inside a single RFID UART read for up to READER_IDLE_MS (50 ms) before
 * looping back around to drain again. A FIRED that physically arrived
 * during that block sits safely queued (trigger_link's own FreeRTOS queue,
 * filled from the ESP-NOW receive callback, is not affected by what the
 * main loop is doing) and is still the *first* thing service_the_link()
 * sees next pass -- so a real, on-time confirmation can never lose a race
 * to this timeout, whatever this value is. What that 50 ms budget changes
 * is worst-case *detection* latency for a genuine confirmation: up to
 * ~10.7 + 50 = ~61 ms before apps/reader/main.c's own code even asks this
 * component about it. 250 ms gives roughly 4x margin over that combined
 * worst case, and >20x over the raw radio number alone -- clear of both
 * without being so long that a genuinely stalled servo leaves an animal
 * waiting long to be told about it. */
#define PENDING_CAPTURE_TIMEOUT_US ((int64_t)250 * 1000)

typedef enum {
    PENDING_CAPTURE_IDLE = 0, /* nothing in flight */
    PENDING_CAPTURE_AWAITING, /* FIRE sent, waiting for FIRED / FIRE_FAILED / timeout */
} pending_capture_state_t;

/* Caller-owned, no malloc: one instance per reader (this firmware only
 * ever has one fire path in flight at a time by design -- see
 * pending_capture_begin()). */
typedef struct {
    pending_capture_state_t state;
    uint8_t tag[PENDING_CAPTURE_TAG_BYTES];
    int64_t fire_sent_us;
} pending_capture_t;

void pending_capture_init(pending_capture_t *pc);

/* Starts tracking a newly-sent FIRE. Returns false -- and leaves an
 * existing pending fire completely untouched -- when one is already
 * AWAITING: a second matching tag read while the trap has not yet heard
 * back from the first FIRE must not start a second, overlapping story this
 * state machine (with no fire_id to tell the two apart -- see this file's
 * header comment) could not then untangle. The caller must not send a
 * second FIRE when this returns false; apps/reader/main.c's own
 * FIRE_COOLDOWN_MS already makes this the uncommon path in practice, but
 * this component enforces it on its own terms, independent of whatever
 * cooldown value the app chooses. */
bool pending_capture_begin(pending_capture_t *pc, const uint8_t tag[PENDING_CAPTURE_TAG_BYTES],
                           int64_t now_us);

typedef enum {
    /* Nothing was AWAITING: a stale or duplicate confirmation, safe to
     * ignore -- the same "every message must be safe to apply twice"
     * discipline messages.md already asks of every receiver, extended here
     * to "a confirmation for a fire nothing remembers is safe to ignore
     * entirely". */
    PENDING_CAPTURE_IGNORED = 0,
    PENDING_CAPTURE_CONFIRMED, /* was AWAITING: this is a genuine capture */
    PENDING_CAPTURE_FAILED,    /* was AWAITING: the release reported it could not fire */
} pending_capture_outcome_t;

/* LINK_MSG_FIRED arrived. Resolves an AWAITING fire to CONFIRMED and
 * returns the state machine to IDLE; call pending_capture_tag() in the
 * same scope, before anything else touches pc, to get the tag it was for. */
pending_capture_outcome_t pending_capture_on_fired(pending_capture_t *pc);

/* LINK_MSG_FIRE_FAILED arrived. Same shape as on_fired(), a different,
 * definitive outcome: the release itself said it could not fire. */
pending_capture_outcome_t pending_capture_on_fire_failed(pending_capture_t *pc);

/* Polled once per loop pass. Returns true exactly once, the instant the
 * timeout elapses while still AWAITING, and returns the state machine to
 * IDLE at that instant -- the same one-shot-edge contract
 * button_debounce_update() gives its own caller for a press, so polling
 * this every pass sends exactly one FAULT, not one per pass, for as long
 * as nothing else moves the state on first. A FIRED or FIRE_FAILED that
 * arrives after this has already fired is simply IGNORED by the functions
 * above (state is back to IDLE by then) -- see this component's test for
 * that exact ordering. */
bool pending_capture_poll_timeout(pending_capture_t *pc, int64_t now_us);

/* The tag of the fire that is (or, this call, just was) pending. Valid
 * immediately after pending_capture_begin() returns true, or immediately
 * after pending_capture_on_fired()/on_fire_failed()/poll_timeout() returns
 * something other than IGNORED/false -- call it in that same scope, before
 * anything else touches pc, the same transient-use pattern
 * trigger_link_rx_t's own fields already follow at their call sites. */
const uint8_t *pending_capture_tag(const pending_capture_t *pc);

#endif /* PENDING_CAPTURE_H */
