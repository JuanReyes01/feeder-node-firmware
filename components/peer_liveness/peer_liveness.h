/* Peer liveness: is the other end of the trigger link still answering, or
 * has it simply gone quiet?
 *
 * Both apps/reader and apps/release ask this about each other, and both
 * had the same bug before this fix. apps/reader/main.c's `paired` was set
 * once, by discover_release() or a late RELEASE_STATE reply, and never
 * cleared again -- a reader kept firing FIRE at a MAC that had stopped
 * answering, forever. apps/release/main.c's `paired` was set on the first
 * PING and never cleared either, so its own status LED reported "paired"
 * indefinitely, which its own doc comment already admitted meant "heard a
 * reader once", not "in contact now". One component, one contract, asked
 * from both directions, so "alive" cannot mean something different on each
 * board -- messages.md: "The reader pings its release on a heartbeat. A
 * release that stops answering makes the trap report Fault upstream"; and
 * docs/design.md 3.6: "a silent release makes the trap report Fault rather
 * than pretend it can still catch something."
 *
 * Pure state on a caller-supplied clock -- no GPIO, no radio, no ESP-IDF --
 * host-tested the same way as button_debounce and status_led. Microseconds
 * throughout, matching pending_capture and the rest of apps/reader/main.c's
 * own trigger-link timing domain -- see pending_capture.h's header comment
 * for why that, rather than milliseconds, is the right unit here.
 */
#ifndef PEER_LIVENESS_H
#define PEER_LIVENESS_H

#include <stdbool.h>
#include <stdint.h>

/* How often a reader pings a release it is already paired with, once
 * maybe_ping_for_release() (apps/reader/main.c) is no longer only trying to
 * find one. This is this fix's answer to the problem its own task names
 * directly: "a healthy paired link carries no traffic at all until a fire.
 * There is nothing to infer liveness from." Without traffic, there is
 * nothing for peer_liveness_is_alive() below to be alive *from*.
 * messages.md's own open question #4 leaves the station-link heartbeat
 * interval unset for a reason that does not apply here -- that is a
 * shared, budgeted LoRa channel; this is a local, metres-apart ESP-NOW
 * link with no airtime budget to protect. 30 s is frequent enough that a
 * release going silent surfaces well within a person's patience for
 * noticing a trap doing nothing, and, in the task's own words, "costs
 * almost nothing on this local ESP-NOW link". */
#define PEER_LIVENESS_KEEPALIVE_PERIOD_MS 30000u

/* How long without a single frame from the peer before it is declared not
 * alive. "A single lost packet should not drop the pairing": one entire
 * missed keepalive round trip -- a lost PING, or a lost reply; this
 * component only ever observes the round trip as a whole, not which half
 * of it failed -- covers one period's worth of silence since the last
 * contact and must not, on its own, cross this threshold.
 *
 * The bare floor for "tolerate exactly one miss, catch a second" is 2x the
 * period: contact at t=0, the reply due at t=T lost, the one due at t=2T
 * also lost, dead at t=2T. This component uses 3x (90 s) instead, a full
 * extra period above that floor: at 2x, a reply that is merely running
 * late -- not lost at all -- by even a fraction of a period could race the
 * boundary and flap the pairing state on a link with no real loss. 3x
 * tolerates up to two full missed round trips of continuous silence and
 * only declares the peer not alive once a *third* consecutive one also
 * produces nothing -- one extra period of patience, spent on not flapping,
 * in exchange for noticing a genuinely dead peer one period later than the
 * bare floor would. See test_a_single_missed_keepalive_cycle_does_not_
 * drop_liveness, test_two_missed_keepalive_cycles_still_does_not_drop_
 * liveness and test_three_missed_keepalive_cycles_declares_the_peer_dead
 * for exactly where each line falls. */
#define PEER_LIVENESS_TIMEOUT_MS (3u * PEER_LIVENESS_KEEPALIVE_PERIOD_MS)
#define PEER_LIVENESS_TIMEOUT_US ((int64_t)PEER_LIVENESS_TIMEOUT_MS * 1000)

/* Caller-owned, no malloc: one instance per peer being tracked (a reader
 * tracks its one release; a release tracks its one reader). */
typedef struct {
    bool    have_contact;   /* false until the first frame this boot has
                              * ever been marked -- see mark_contact()'s
                              * doc comment for why this cannot be a
                              * sentinel timestamp instead */
    int64_t last_contact_us;
} peer_liveness_t;

void peer_liveness_init(peer_liveness_t *pl);

/* Call whenever any frame arrives from the peer being tracked -- not only
 * a reply to a keepalive ping. Any received frame (a PING, a FIRE, a
 * FIRED, a RELEASE_STATE reply) is equally proof of the same fact: the
 * peer is here, now. Safe, and expected, to call again and again -- that
 * is what a keepalive is for; each call pushes the liveness deadline back
 * out from whenever it is called. */
void peer_liveness_mark_contact(peer_liveness_t *pl, int64_t now_us);

/* True until PEER_LIVENESS_TIMEOUT_US has passed with no contact. Before
 * the first ever contact (have_contact still false), always false: a peer
 * that has never answered is not "alive since time zero" merely because
 * esp_timer_get_time() itself starts near zero at boot, which comparing
 * against a last_contact_us left at its zero-initialised default would
 * wrongly read as a real, very early contact. */
bool peer_liveness_is_alive(const peer_liveness_t *pl, int64_t now_us);

#endif /* PEER_LIVENESS_H */
