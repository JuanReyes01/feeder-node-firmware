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
    return UNITY_END();
}
