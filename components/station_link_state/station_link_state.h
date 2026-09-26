/* Station link connection state: when to (re)dial the station, and whether
 * the link is actually usable right now.
 *
 * The station link now has a second transport (Wi-Fi + TCP, apps/reader/
 * main.c's STATION_LINK_WIFI build) alongside the USB-serial one, and unlike
 * a serial port, association, DHCP and a TCP handshake can each fail or hang
 * on their own. This component is the answer to two questions that failure
 * mode raises, kept as pure decisions on a caller-supplied clock -- no
 * Wi-Fi, no sockets, no ESP-IDF -- the same shape as peer_liveness and
 * pending_capture, and for the same reason: "ask on every pass, act on a
 * timeout" is easy to get backwards (an off-by-one, a phase left at the
 * wrong default) and cheap to get right once, on the host, before it ever
 * touches a radio.
 *
 * 1. station_link_state_should_attempt_connect() -- is it time to try
 *    dialing again? The brief this fixes is explicit: "the node must not
 *    spin on a network that is not there." Every failed attempt backs off
 *    along messages.md's own retry schedule -- "1 s, 2 s, 4 s, 8 s, then
 *    every 30 s" -- reused here rather than invented afresh: it is this
 *    project's one already-agreed answer to "how long before trying again",
 *    for an ack retry there and a reconnect attempt here.
 *
 * 2. station_link_state_is_connected() -- can the caller actually send
 *    right now? A freshly created phase enum defaulting to the wrong value,
 *    or an init() that forgets to set it, would silently report a link
 *    connected before anything has ever succeeded -- see
 *    test_a_freshly_initialised_link_is_not_connected's own comment for
 *    exactly that mutation.
 *
 * 3. station_link_state_is_usable() -- is a CONNECTED link still good, right
 *    now? Added after a real bug: the reader's TCP socket to the station was
 *    being closed and redialled every ~15 s even though data was flowing
 *    (heartbeats landing, no decode errors) -- churn on a link that was, in
 *    fact, working. "Do we have an IP" is a one-time gate before the first
 *    connect attempt; "is the socket still good" is a continuous question
 *    that has to be answered from a completely different kind of evidence,
 *    and conflating the two -- or worse, answering the second one from
 *    elapsed time alone -- is exactly what produced that churn. This
 *    function is deliberately NOT "has phase been CONNECTED for a while":
 *    the only time-based judgement it makes is staleness since the last
 *    *observed activity* (station_link_state_mark_activity()), which the
 *    caller reports only for a send() or a recv() that actually moved
 *    bytes -- never for a bare poll timeout, which proves nothing either
 *    way. Every OTHER reason a link stops being usable
 *    (station_link_state_note_disconnected()) is driven by a real socket
 *    signal the caller observed -- a failed send, a recv() returning 0 or a
 *    real error -- never inferred from a clock on its own. See
 *    test_a_long_connected_link_with_steady_activity_stays_usable_for_a_
 *    long_time for the mutation this distinction exists to catch: a link
 *    that keeps producing real activity must never be declared dead just
 *    because it has been open for a while.
 *
 * What this component deliberately does NOT decide: whether a fire is safe
 * to attempt. messages.md's reliability section is explicit -- "if the link
 * is down, an armed trap stays armed and keeps working" -- so nothing here
 * is ever consulted by the fire path; see station_proto.h's
 * station_should_attempt_fire() for the one function that gates a fire, and
 * its own header comment for why a station-link parameter is deliberately
 * absent from that signature, not merely unused.
 */
#ifndef STATION_LINK_STATE_H
#define STATION_LINK_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STATION_LINK_DISCONNECTED = 0, /* no attempt in flight, may be backing off */
    STATION_LINK_CONNECTING,       /* an attempt (Wi-Fi assoc, DHCP or TCP connect) is in flight */
    STATION_LINK_CONNECTED,        /* the TCP socket is up and framed traffic can flow */
} station_link_phase_t;

/* How long a CONNECTED link may go with no observed activity before
 * station_link_state_is_usable() calls it dead on its own. Generous on
 * purpose relative to the link's own traffic: HEARTBEAT alone means a
 * healthy link is never actually silent for more than
 * STATION_HEARTBEAT_PERIOD_MS (apps/reader/main.c, 5 s) at a time, so this
 * is twelve heartbeat periods of margin, not a tight budget -- it exists to
 * catch the one failure class neither a socket error nor TCP keepalive is
 * guaranteed to surface promptly: a socket that reports no error at all and
 * simply never delivers anything again. */
#define STATION_LINK_STALE_TIMEOUT_US (60LL * 1000000) /* 60 s */

/* Caller-owned, no malloc: apps/reader/main.c holds exactly one of these for
 * its one station link. */
typedef struct {
    station_link_phase_t phase;
    int64_t  next_attempt_us;
    uint8_t  backoff_step;    /* index into the schedule station_link_state.c holds */
    bool     have_activity;   /* false until mark_activity() has ever been called --
                                * see is_usable()'s own comment for why this cannot be
                                * a sentinel timestamp instead, same reasoning as
                                * peer_liveness's own have_contact. */
    int64_t  last_activity_us;
} station_link_state_t;

void station_link_state_init(station_link_state_t *st);

/* True while phase is DISCONNECTED and now_us has reached next_attempt_us.
 * False while an attempt is already in flight (CONNECTING) or already
 * succeeded (CONNECTED) -- there is nothing to (re)start in either case. */
bool station_link_state_should_attempt_connect(const station_link_state_t *st, int64_t now_us);

/* Call right before starting a connection attempt (Wi-Fi connect, or the
 * TCP socket connect once an IP is held). Marks the attempt in flight so a
 * second pass of the caller's own loop cannot start a second one on top of
 * it before this one has even failed or succeeded. */
void station_link_state_note_connecting(station_link_state_t *st);

/* Call once the TCP socket is actually connected. Resets the backoff
 * schedule to its first step: a link that just proved it can reach the
 * station should retry quickly if it drops again shortly after, not
 * continue from wherever a much earlier, unrelated run of failures left
 * off. */
void station_link_state_note_connected(station_link_state_t *st);

/* Call on any failure or drop -- a failed connect, a socket error, an EOF,
 * or a Wi-Fi disconnect event -- from any phase. Moves to DISCONNECTED and
 * advances the backoff schedule one step (capped at its last, repeating
 * entry), setting next_attempt_us from now_us. */
void station_link_state_note_disconnected(station_link_state_t *st, int64_t now_us);

/* True only once note_connected() has been called and nothing has since
 * called note_disconnected(). Answers "is the phase CONNECTED", nothing
 * more -- callers on the hot path that need to know whether the link is
 * actually safe to keep using want station_link_state_is_usable() below,
 * not this. */
bool station_link_state_is_connected(const station_link_state_t *st);

/* Call whenever a send() or a recv() on the connected socket actually moved
 * bytes -- never for a bare recv() timeout, which is not evidence of
 * anything. Also worth calling once, right after
 * station_link_state_note_connected(): the TCP handshake succeeding is
 * itself real evidence the peer is there, and without it a freshly
 * connected link would read as immediately stale (see is_usable()'s own
 * "never contacted" reasoning) until its first real traffic, seconds
 * later. Safe to call at any time; has no effect on a link that is not
 * CONNECTED. */
void station_link_state_mark_activity(station_link_state_t *st, int64_t now_us);

/* True only while phase is CONNECTED, at least one activity has ever been
 * marked, and now_us is within STATION_LINK_STALE_TIMEOUT_US of the last
 * one. This is the ONLY time-based way this component ever calls a link
 * dead; every other route to "not connected" here
 * (station_link_state_note_disconnected()) is the caller reporting a real
 * socket signal, never elapsed time alone deciding on its own. */
bool station_link_state_is_usable(const station_link_state_t *st, int64_t now_us);

#endif /* STATION_LINK_STATE_H */
