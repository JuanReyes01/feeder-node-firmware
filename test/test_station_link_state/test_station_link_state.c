/* station_link_state component tests.
 *
 * The station link now dials out over Wi-Fi + TCP as well as USB-serial
 * (apps/reader/main.c's STATION_LINK_WIFI build), and unlike a serial port,
 * "try again" needs an actual decision: association, DHCP and a TCP
 * handshake can each fail independently, and the task this component
 * answers is explicit -- "the node must not spin on a network that is not
 * there." Every test below is either the backoff schedule itself
 * (messages.md's own "1 s, 2 s, 4 s, 8 s, then every 30 s", reused rather
 * than invented afresh) or the "report connected" half this component's own
 * header comment calls out as the easy way to get this backwards.
 */
#include <unity.h>

#include "station_link_state.h"

void setUp(void) {}
void tearDown(void) {}

/* ---- Before any attempt: not connected, but ready to try -----------------
 * Mirrors peer_liveness's own "never contacted is not alive" shape, applied
 * to a phase enum instead of a time window. */

/* Kill: an init() that leaves `phase` at whatever STATION_LINK_CONNECTED
 * happens to be numbered (or an is_connected() that reads the wrong field)
 * reports a link connected before a single attempt has ever been made --
 * confirmed live. This is "a link report itself connected when it has had
 * no contact", the minimum this task's own brief calls for. */
static void test_a_freshly_initialised_link_is_not_connected(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    TEST_ASSERT_FALSE(station_link_state_is_connected(&st));
}

/* Kill: an init() that sets next_attempt_us to anything greater than zero,
 * or leaves phase at CONNECTING, makes this false instead of true --
 * confirmed live. A node that has never dialed out must not wait out a
 * backoff window it never earned. */
static void test_a_freshly_initialised_link_attempts_to_connect_immediately(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, 0));
}

/* ---- An attempt already in flight or already succeeded: never re-enter --- */

/* Kill: a should_attempt_connect() that only checks next_attempt_us and
 * ignores phase would return true here too, and the caller's loop would
 * start a second connection attempt on top of one already running --
 * confirmed live. */
static void test_an_attempt_already_in_flight_is_not_reattempted(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, 999999999));
}

/* Kill: the same missing phase check as above, on the other phase that must
 * also refuse a fresh attempt -- a connected link has nothing to retry. */
static void test_a_connected_link_is_not_reattempted(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    TEST_ASSERT_TRUE(station_link_state_is_connected(&st));
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, 999999999));
}

/* ---- Backoff: the first failure waits exactly messages.md's first step -- */

/* Kill: a note_disconnected() that sets next_attempt_us using the wrong
 * schedule entry (e.g. the 2 s step instead of 1 s), or a
 * should_attempt_connect() with the boundary the wrong way round (`<=`
 * instead of `<`), makes one of these two assertions fail -- confirmed
 * live for each mutation in turn. */
static void test_first_disconnect_backs_off_exactly_one_second(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, 0);

    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, 999999));
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, 1000000));
}

/* Kill: a note_disconnected() that fails to move phase back to DISCONNECTED
 * (leaves it at CONNECTING) makes should_attempt_connect() false even past
 * the boundary above -- confirmed live. */
static void test_disconnected_after_backoff_phase_is_disconnected_not_stuck_connecting(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, 0);
    TEST_ASSERT_FALSE(station_link_state_is_connected(&st));
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, 1000000));
}

/* ---- Backoff escalates 1, 2, 4, 8, then 30 s repeating, never further ---- */

/* Kill: a backoff step that keeps escalating past the 30 s entry (e.g. 60 s
 * on a sixth consecutive failure), or one that never escalates at all (flat
 * 1 s every time), makes one of the boundaries checked at each step below
 * wrong -- confirmed live for both directions. Each step's own
 * next_attempt_us is carried forward explicitly rather than recomputed from
 * a single elapsed-time base, matching how the caller's own loop actually
 * calls this component: one note_disconnected() per failed attempt, each at
 * whatever now_us that attempt happened to fail at. */
static void test_backoff_escalates_one_two_four_eight_then_thirty_repeating(void)
{
    station_link_state_t st;
    station_link_state_init(&st);

    int64_t t = 0;
    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, t); /* step 0: waits 1 s */
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, t + 999999));
    t += 1000000;
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, t));

    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, t); /* step 1: waits 2 s */
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, t + 1999999));
    t += 2000000;
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, t));

    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, t); /* step 2: waits 4 s */
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, t + 3999999));
    t += 4000000;
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, t));

    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, t); /* step 3: waits 8 s */
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, t + 7999999));
    t += 8000000;
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, t));

    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, t); /* step 4: waits 30 s */
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, t + 29999999));
    t += 30000000;
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, t));

    station_link_state_note_connecting(&st);
    station_link_state_note_disconnected(&st, t); /* step 5: still 30 s, capped */
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, t + 29999999));
    t += 30000000;
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, t));
}

/* ---- A real success resets the schedule, so the next drop is treated as a
 * fresh failure, not "one more of the same run" -------------------------- */

/* Kill: a note_connected() that leaves backoff_step untouched makes a
 * disconnect right after a real, successful connection wait 30 s before
 * retrying -- exactly the "must not spin" rule taken too far, punishing a
 * link that just proved the station is reachable -- confirmed live. */
static void test_a_successful_connect_resets_the_backoff_schedule(void)
{
    station_link_state_t st;
    station_link_state_init(&st);

    /* Escalate to the 30 s step first. */
    int64_t t = 0;
    for (int i = 0; i < 5; i++) {
        station_link_state_note_connecting(&st);
        station_link_state_note_disconnected(&st, t);
        t += 30000000; /* far enough that should_attempt_connect is true regardless of step */
    }

    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    TEST_ASSERT_TRUE(station_link_state_is_connected(&st));

    /* Drop right after: this must be treated as step 0 again (1 s), not a
     * continuation of the escalated run above. */
    station_link_state_note_disconnected(&st, t);
    TEST_ASSERT_FALSE(station_link_state_should_attempt_connect(&st, t + 999999));
    TEST_ASSERT_TRUE(station_link_state_should_attempt_connect(&st, t + 1000000));
}

/* ---- is_usable(): a continuous question, answered from activity, never
 * from elapsed connected-time alone ----------------------------------------
 *
 * The bug this fixes: the reader's TCP socket to the station was being
 * closed and redialled roughly every 15 s even while heartbeats were
 * landing cleanly -- a link that was, in fact, working. is_usable() is the
 * fix's actual decision; every test below is either the "never contacted"
 * shape peer_liveness already established, or the one mutation this task's
 * own brief calls out by name: a healthy, actively-used link declared dead
 * on a timer. */

/* Kill: an is_usable() that only checks `phase == STATION_LINK_CONNECTED`
 * (ignoring have_activity) reports a link usable the instant the TCP
 * handshake completes, before this test ever calls mark_activity() --
 * confirmed live. Mirrors peer_liveness's own "never contacted is not
 * alive" test, applied to activity instead of a time window. */
static void test_a_connected_link_with_no_activity_marked_is_not_usable(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    TEST_ASSERT_FALSE(station_link_state_is_usable(&st, 0));
}

/* Kill: an is_usable() that forgets to check `phase` at all (only tracks
 * have_activity/last_activity_us) reports usable even though this link was
 * never marked connected -- confirmed live. */
static void test_activity_marked_on_a_never_connected_link_is_not_usable(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_mark_activity(&st, 0);
    TEST_ASSERT_FALSE(station_link_state_is_usable(&st, 0));
}

/* Kill: an off-by-one in the staleness boundary (`<=` instead of `<`, or
 * comparing against the wrong constant) makes one of these two fail --
 * confirmed live for each. */
static void test_usable_just_under_the_stale_timeout_is_usable(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    station_link_state_mark_activity(&st, 0);
    TEST_ASSERT_TRUE(station_link_state_is_usable(&st, STATION_LINK_STALE_TIMEOUT_US - 1));
}

static void test_usable_at_the_stale_timeout_boundary_is_not_usable(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    station_link_state_mark_activity(&st, 0);
    TEST_ASSERT_FALSE(station_link_state_is_usable(&st, STATION_LINK_STALE_TIMEOUT_US));
}

/* Kill: a mark_activity() that only sets have_activity once and ignores
 * later calls (never updates last_activity_us) makes the final assertion
 * fail -- confirmed live. This is what a real heartbeat cadence is for:
 * every send pushes the staleness deadline back out. */
static void test_repeated_activity_resets_the_staleness_clock(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    station_link_state_mark_activity(&st, 0);

    int64_t just_before_the_first_timeout = STATION_LINK_STALE_TIMEOUT_US - 1;
    station_link_state_mark_activity(&st, just_before_the_first_timeout);

    TEST_ASSERT_TRUE(station_link_state_is_usable(
        &st, just_before_the_first_timeout + STATION_LINK_STALE_TIMEOUT_US - 1));
}

/* THE mutation this task's brief names explicitly: a healthy, continuously
 * active link must never be declared dead just because it has been
 * connected for a while.
 *
 * Kill: an is_usable() implementation that (wrongly) measures staleness
 * from when the link connected -- e.g. tracking a `connected_at_us` set
 * once in note_connected() and computing `now - connected_at_us` instead of
 * `now - last_activity_us` -- passes the two boundary tests above (which
 * only ever check shortly after a single mark_activity() call, indistinguishable
 * from "shortly after connecting" there) but fails this one: activity
 * keeps arriving every 5 s, exactly a real HEARTBEAT cadence
 * (apps/reader/main.c's STATION_HEARTBEAT_PERIOD_MS), for ten minutes --
 * twelve times STATION_LINK_STALE_TIMEOUT_US past when a connect-time-based
 * clock would have expired. A implementation keyed off connect time alone
 * reports this link dead the first time `now - connected_at_us` crosses
 * the timeout, at 60 s; this test runs to 600 s and must stay true
 * throughout -- confirmed this mutation is caught by constructing exactly
 * that (a hardcoded `connected_at_us = 0` compared directly against `now`)
 * in place of the real implementation and observing this test fail at the
 * 65 s mark_activity() call, the same run that leaves the two boundary
 * tests above passing. */
static void test_a_long_connected_link_with_steady_activity_stays_usable_for_a_long_time(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    station_link_state_mark_activity(&st, 0);

    const int64_t heartbeat_period_us = 5LL * 1000000; /* matches STATION_HEARTBEAT_PERIOD_MS */
    int64_t t = 0;
    for (int i = 0; i < 120; i++) { /* 120 * 5 s = 600 s, 10x STATION_LINK_STALE_TIMEOUT_US */
        t += heartbeat_period_us;
        station_link_state_mark_activity(&st, t);
        TEST_ASSERT_TRUE_MESSAGE(station_link_state_is_usable(&st, t),
                                  "a link with steady activity every 5 s must stay usable, "
                                  "no matter how long it has been connected");
    }
}

/* The safety net still has teeth once activity genuinely stops. */

/* Kill: an is_usable() that never actually becomes false once have_activity
 * is true (e.g. the staleness check itself was removed, or compares
 * against an always-true condition) makes this true instead of false --
 * confirmed live. */
static void test_a_link_gone_truly_silent_past_the_stale_timeout_is_not_usable(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    station_link_state_mark_activity(&st, 0);

    TEST_ASSERT_FALSE(station_link_state_is_usable(&st, STATION_LINK_STALE_TIMEOUT_US + 1));
}

/* Kill: an is_usable() that keeps reading have_activity/last_activity_us
 * from before note_disconnected() ran (i.e. note_disconnected() forgets to
 * clear have_activity) reports a freshly-dropped-and-reconnecting link
 * usable before it has ever proven itself on the new connection --
 * confirmed live. A fresh connection needs its own fresh activity, not a
 * leftover flag from the one before it. */
static void test_a_reconnected_link_is_not_usable_until_activity_is_marked_again(void)
{
    station_link_state_t st;
    station_link_state_init(&st);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    station_link_state_mark_activity(&st, 0);
    TEST_ASSERT_TRUE(station_link_state_is_usable(&st, 0));

    station_link_state_note_disconnected(&st, 1000000);
    station_link_state_note_connecting(&st);
    station_link_state_note_connected(&st);
    TEST_ASSERT_FALSE(station_link_state_is_usable(&st, 1000000));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_freshly_initialised_link_is_not_connected);
    RUN_TEST(test_a_freshly_initialised_link_attempts_to_connect_immediately);
    RUN_TEST(test_an_attempt_already_in_flight_is_not_reattempted);
    RUN_TEST(test_a_connected_link_is_not_reattempted);
    RUN_TEST(test_first_disconnect_backs_off_exactly_one_second);
    RUN_TEST(test_disconnected_after_backoff_phase_is_disconnected_not_stuck_connecting);
    RUN_TEST(test_backoff_escalates_one_two_four_eight_then_thirty_repeating);
    RUN_TEST(test_a_successful_connect_resets_the_backoff_schedule);
    RUN_TEST(test_a_connected_link_with_no_activity_marked_is_not_usable);
    RUN_TEST(test_activity_marked_on_a_never_connected_link_is_not_usable);
    RUN_TEST(test_usable_just_under_the_stale_timeout_is_usable);
    RUN_TEST(test_usable_at_the_stale_timeout_boundary_is_not_usable);
    RUN_TEST(test_repeated_activity_resets_the_staleness_clock);
    RUN_TEST(test_a_long_connected_link_with_steady_activity_stays_usable_for_a_long_time);
    RUN_TEST(test_a_link_gone_truly_silent_past_the_stale_timeout_is_not_usable);
    RUN_TEST(test_a_reconnected_link_is_not_usable_until_activity_is_marked_again);
    return UNITY_END();
}
