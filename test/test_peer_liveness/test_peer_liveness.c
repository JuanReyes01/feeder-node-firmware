/* peer_liveness component tests.
 *
 * The bug this fixes, on both boards: apps/reader/main.c's `paired` was
 * only ever set, never cleared, so a reader kept firing at a MAC that had
 * stopped answering; apps/release/main.c's `paired` was set on the first
 * PING and never cleared either, so its status LED claimed "paired"
 * indefinitely -- "heard a reader once", not "in contact now". Every test
 * below is either the positive case (contact keeps a peer alive) or the
 * negative one (silence, eventually, does not) that a shared, symmetric
 * notion of "alive" needs to get right on both boards.
 */
#include <unity.h>

#include "peer_liveness.h"

void setUp(void) {}
void tearDown(void) {}

/* ---- Before any contact ---------------------------------------------------
 * A peer that has never answered is not "alive since time zero" merely
 * because esp_timer_get_time() itself starts near zero at boot -- see this
 * component's header comment for why a 0-as-"never" sentinel would get this
 * wrong and `have_contact` is a separate bool instead. */

/* Kill: an is_alive() that reads a freshly-init'd last_contact_us of 0 as a
 * real, very-early contact (dropping the have_contact check) makes this
 * true instead of false -- confirmed live. */
static void test_a_peer_never_contacted_is_not_alive(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    TEST_ASSERT_FALSE(peer_liveness_is_alive(&pl, 0));
    TEST_ASSERT_FALSE(peer_liveness_is_alive(&pl, 999999999));
}

/* ---- After contact: alive until the timeout, not after -------------------- */

/* Kill: a mark_contact() that forgets to set have_contact (only records the
 * timestamp) makes this fail the same way as the test above -- confirmed
 * live. */
static void test_a_contacted_peer_is_alive_immediately(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 1000);
    TEST_ASSERT_TRUE(peer_liveness_is_alive(&pl, 1000));
}

/* Kill: an is_alive() that compares elapsed time against the wrong constant
 * (e.g. PEER_LIVENESS_KEEPALIVE_PERIOD_MS instead of
 * PEER_LIVENESS_TIMEOUT_MS) makes this false well before it should be --
 * confirmed live. */
static void test_is_alive_just_under_the_timeout_is_alive(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 0);
    TEST_ASSERT_TRUE(peer_liveness_is_alive(&pl, PEER_LIVENESS_TIMEOUT_US - 1));
}

/* Kill: an off-by-one (`<=` instead of `<` against the timeout) makes this
 * true instead of false -- confirmed live. */
static void test_is_alive_at_the_timeout_boundary_is_not_alive(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 0);
    TEST_ASSERT_FALSE(peer_liveness_is_alive(&pl, PEER_LIVENESS_TIMEOUT_US));
}

/* ---- The rule this fix argues for: two full missed cycles tolerated, a
 * third is not -- see peer_liveness.h's own comment on
 * PEER_LIVENESS_TIMEOUT_MS for the reasoning. Every assertion below uses a
 * hardcoded multiple of PEER_LIVENESS_KEEPALIVE_PERIOD_MS, deliberately not
 * PEER_LIVENESS_TIMEOUT_US itself: a test that measured the boundary in
 * terms of the very constant it is trying to pin cannot catch a mutation
 * that changes that constant's relationship to the period (confirmed live
 * below -- this is the one mutation in this file that a first, less
 * careful version of these tests did not catch, before they were rewritten
 * to hardcode the period multiple instead). ---- */

/* Kill: a PEER_LIVENESS_TIMEOUT_MS defined as exactly 2x the keepalive
 * period instead of 3x makes this false instead of true -- confirmed live.
 * This is "a single lost packet should not drop the pairing", stated as a
 * test: one entire missed keepalive round trip (a lost PING or a lost
 * reply -- this component only ever observes the round trip) must not, by
 * itself, cross the liveness threshold. */
static void test_a_single_missed_keepalive_cycle_does_not_drop_liveness(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 0);

    /* The instant the *second* keepalive cycle's reply would have landed,
     * had the first one not been lost -- one full period of silence. */
    int64_t after_one_missed_cycle = (int64_t)PEER_LIVENESS_KEEPALIVE_PERIOD_MS * 1000 * 2;
    TEST_ASSERT_TRUE(peer_liveness_is_alive(&pl, after_one_missed_cycle));
}

/* Kill: a PEER_LIVENESS_TIMEOUT_MS defined as 2x the keepalive period
 * (the bare "tolerate exactly one miss" floor, with none of the extra
 * margin this fix argues for) makes this false instead of true --
 * confirmed live. This is the margin itself: silence spanning nearly three
 * full periods -- two complete misses -- must still not flap the pairing
 * state. */
static void test_two_missed_keepalive_cycles_still_does_not_drop_liveness(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 0);

    int64_t just_under_three_periods =
        (int64_t)PEER_LIVENESS_KEEPALIVE_PERIOD_MS * 1000 * 3 - 1;
    TEST_ASSERT_TRUE(peer_liveness_is_alive(&pl, just_under_three_periods));
}

/* Kill: a PEER_LIVENESS_TIMEOUT_MS defined as 4x the keepalive period (one
 * period too generous) makes this true instead of false -- confirmed live.
 * Hardcoding "3 periods" here, rather than reusing PEER_LIVENESS_TIMEOUT_US,
 * is what makes this test able to catch that mutation at all: see the
 * section comment above. Three consecutive missed round trips is what this
 * fix's own report argues should, finally, be treated as "not alive". */
static void test_three_missed_keepalive_cycles_declares_the_peer_dead(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 0);

    int64_t three_full_periods = (int64_t)PEER_LIVENESS_KEEPALIVE_PERIOD_MS * 1000 * 3;
    TEST_ASSERT_FALSE(peer_liveness_is_alive(&pl, three_full_periods));
}

/* ---- Repeated contact: the keepalive's whole point ------------------------ */

/* Kill: a mark_contact() that only sets have_contact once and ignores later
 * calls (never updates last_contact_us) makes the final assertion fail --
 * confirmed live. This is what a periodic keepalive ping is actually for:
 * every reply pushes the deadline back out, the same way a station-link
 * HEARTBEAT keeps CAPTURED's state = fired current in every beat. */
static void test_repeated_contact_resets_the_clock(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 0);

    int64_t just_before_the_first_timeout = PEER_LIVENESS_TIMEOUT_US - 1;
    peer_liveness_mark_contact(&pl, just_before_the_first_timeout);

    /* Past where the *first* contact's own timeout would have expired, but
     * well inside the window the renewed contact just opened. */
    TEST_ASSERT_TRUE(
        peer_liveness_is_alive(&pl, just_before_the_first_timeout + PEER_LIVENESS_TIMEOUT_US - 1));
}

/* ---- Coming back: a peer can be alive again after being declared dead --- */

/* Kill: the same "mark_contact never updates last_contact_us on a repeat
 * call" mutation from test_repeated_contact_resets_the_clock above also
 * kills this one (the reconnecting mark_contact() call would be a no-op,
 * leaving the peer stuck at "not alive" forever) -- confirmed live. This is
 * "the release must be able to go back to [alive]" from this fix's own
 * task, at the unit level: peer_liveness carries no separate "declared
 * dead" flag to latch in the first place -- it is purely a time-window
 * check with no memory of having failed before -- so apps/reader/main.c's
 * and apps/release/main.c's own `paired` booleans are safe to set back to
 * true purely from whether contact has been seen recently. */
static void test_contact_after_being_declared_dead_revives_liveness(void)
{
    peer_liveness_t pl;
    peer_liveness_init(&pl);
    peer_liveness_mark_contact(&pl, 0);
    TEST_ASSERT_FALSE(peer_liveness_is_alive(&pl, PEER_LIVENESS_TIMEOUT_US));

    int64_t reconnected_at = PEER_LIVENESS_TIMEOUT_US + 1000000; /* well past dead */
    peer_liveness_mark_contact(&pl, reconnected_at);
    TEST_ASSERT_TRUE(peer_liveness_is_alive(&pl, reconnected_at));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_peer_never_contacted_is_not_alive);
    RUN_TEST(test_a_contacted_peer_is_alive_immediately);
    RUN_TEST(test_is_alive_just_under_the_timeout_is_alive);
    RUN_TEST(test_is_alive_at_the_timeout_boundary_is_not_alive);
    RUN_TEST(test_a_single_missed_keepalive_cycle_does_not_drop_liveness);
    RUN_TEST(test_two_missed_keepalive_cycles_still_does_not_drop_liveness);
    RUN_TEST(test_three_missed_keepalive_cycles_declares_the_peer_dead);
    RUN_TEST(test_repeated_contact_resets_the_clock);
    RUN_TEST(test_contact_after_being_declared_dead_revives_liveness);
    return UNITY_END();
}
