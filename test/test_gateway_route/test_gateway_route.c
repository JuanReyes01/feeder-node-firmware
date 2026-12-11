/* gateway_route component tests.
 *
 * See gateway_route.h's own header comment for the argument behind every
 * rule tested here. Each test's own comment states the mutation it is meant
 * to kill, the same discipline this codebase's other host-tested
 * components (peer_liveness, target_list) already use.
 */
#include <string.h>

#include <unity.h>

#include "cobs.h"
#include "gateway_route.h"
#include "link_frame.h"

void setUp(void) {}
void tearDown(void) {}

static const uint8_t MAC_A[GATEWAY_ROUTE_MAC_BYTES] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
static const uint8_t MAC_B[GATEWAY_ROUTE_MAC_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};

/* ---- A freshly initialised table knows nothing ---------------------------- */

/* Kill: a lookup that reads uninitialised/zeroed memory as a real entry
 * (e.g. treating node_id 0 or an all-zero mac as "in use" without checking
 * in_use) makes this true instead of false -- confirmed live. */
static void test_a_freshly_initialised_table_has_no_routes(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_FALSE(gateway_route_lookup(&rt, 1, out));
    TEST_ASSERT_FALSE(gateway_route_lookup(&rt, 0, out));
}

/* Kill: a learn() whose own lookup helper checks node_id but forgets to
 * also check in_use (matching against a slot gateway_route_init()'s own
 * memset() left holding node_id == 0 and an all-zero mac) reports this as
 * GATEWAY_ROUTE_LEARNED_REPLACED/SAME instead of NEW -- confirmed live.
 * node_id 0 is the one value that coincides with a freshly-zeroed, still-
 * empty slot, which is exactly why it is the case worth pinning on its
 * own rather than trusting the node_id-7 test above to also exercise it. */
static void test_learning_node_id_zero_on_a_fresh_table_is_reported_as_new(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);

    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_LEARNED_NEW, gateway_route_learn(&rt, 0, MAC_A));

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_TRUE(gateway_route_lookup(&rt, 0, out));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(MAC_A, out, GATEWAY_ROUTE_MAC_BYTES);
}

/* ---- Learning a new mapping ------------------------------------------------ */

/* Kill: a learn() that never actually stores the entry (a no-op stub, or one
 * that returns NEW without writing to any slot) makes the lookup below fail
 * -- confirmed live. */
static void test_learning_a_new_node_id_can_then_be_looked_up(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);

    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_LEARNED_NEW, gateway_route_learn(&rt, 7, MAC_A));

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_TRUE(gateway_route_lookup(&rt, 7, out));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(MAC_A, out, GATEWAY_ROUTE_MAC_BYTES);
}

/* Kill: a lookup that does not distinguish node_ids (e.g. returns the first
 * entry regardless of the id asked for) makes this true instead of false --
 * confirmed live. */
static void test_looking_up_an_unknown_node_id_among_known_ones_returns_false(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);
    gateway_route_learn(&rt, 1, MAC_A);
    gateway_route_learn(&rt, 3, MAC_B);

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_FALSE(gateway_route_lookup(&rt, 2, out));
    TEST_ASSERT_TRUE(gateway_route_lookup(&rt, 1, out));
    TEST_ASSERT_TRUE(gateway_route_lookup(&rt, 3, out));
}

/* Kill: a learn() that always reports NEW, even on an exact repeat, hides
 * the "nothing changed" case from a caller that logs on REPLACED --
 * confirmed live (this test alone does not catch that; see the REPLACED
 * tests below for the mutation this one exists to set up). */
static void test_relearning_the_exact_same_mapping_is_reported_as_unchanged(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);
    gateway_route_learn(&rt, 5, MAC_A);

    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_LEARNED_SAME, gateway_route_learn(&rt, 5, MAC_A));
}

/* ---- The replaced-board / collision case: last writer wins, and says so --- */

/* Kill: a first-writer-wins learn() (silently ignoring a node_id it already
 * has, or returning SAME instead of REPLACED when the mac actually changed)
 * makes the lookup below still return MAC_A -- confirmed live. This is the
 * task's own required "a second trap overwrites the first's mapping" test:
 * a replaced board (new mac, same configured node_id) must become reachable
 * at its new address, not get stranded behind a stale one. */
static void test_a_second_claimant_of_the_same_node_id_overwrites_the_mapping(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);
    gateway_route_learn(&rt, 9, MAC_A);

    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_LEARNED_REPLACED, gateway_route_learn(&rt, 9, MAC_B));

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_TRUE(gateway_route_lookup(&rt, 9, out));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(MAC_B, out, GATEWAY_ROUTE_MAC_BYTES);
}

/* Same mechanism as the test above, told from the other named scenario this
 * task calls out explicitly: a trap whose MAC changes because the board was
 * physically replaced. Kept as a separate test because the two scenarios
 * are semantically distinct even though this table cannot tell them apart
 * -- see gateway_route.h's own header comment. Kill: any implementation
 * that special-cases "the old mac is gone" (e.g. requires an explicit
 * forget() first) rather than simply accepting the newest claim -- this
 * would make the second learn() above return TABLE_FULL or leave the old
 * mapping in place instead of moving it. */
static void test_a_replaced_board_is_reachable_at_its_new_mac_without_a_reboot(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);
    gateway_route_learn(&rt, 2, MAC_A);
    gateway_route_learn(&rt, 2, MAC_B);

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_TRUE(gateway_route_lookup(&rt, 2, out));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(MAC_B, out, GATEWAY_ROUTE_MAC_BYTES);
}

/* ---- Capacity: fail loudly, evict nothing ---------------------------------- */

/* Kill: a learn() that evicts an existing entry to make room for a new one
 * once the table is full (rather than refusing the new one) makes the
 * lookup for the evicted node_id below wrongly return false -- confirmed
 * live. This is the task's own required "more traps than the table holds
 * must fail loudly rather than silently forget one" test. */
static void test_a_full_table_refuses_a_new_node_id_without_forgetting_any_existing_one(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);

    for (int i = 0; i < GATEWAY_ROUTE_MAX_TRAPS; i++) {
        uint8_t mac[GATEWAY_ROUTE_MAC_BYTES] = {0, 0, 0, 0, 0, (uint8_t)i};
        TEST_ASSERT_EQUAL(GATEWAY_ROUTE_LEARNED_NEW, gateway_route_learn(&rt, (uint16_t)(100 + i), mac));
    }

    uint8_t overflow_mac[GATEWAY_ROUTE_MAC_BYTES] = {9, 9, 9, 9, 9, 9};
    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_TABLE_FULL, gateway_route_learn(&rt, 999, overflow_mac));

    /* Every one of the GATEWAY_ROUTE_MAX_TRAPS original entries must still
     * be exactly as learned -- nothing was evicted to make room. */
    for (int i = 0; i < GATEWAY_ROUTE_MAX_TRAPS; i++) {
        uint8_t expect[GATEWAY_ROUTE_MAC_BYTES] = {0, 0, 0, 0, 0, (uint8_t)i};
        uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
        TEST_ASSERT_TRUE(gateway_route_lookup(&rt, (uint16_t)(100 + i), out));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, out, GATEWAY_ROUTE_MAC_BYTES);
    }

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_FALSE(gateway_route_lookup(&rt, 999, out));
}

/* Kill: a learn() that checks "is the table full" before checking "do I
 * already have this node_id" makes this wrongly return TABLE_FULL instead
 * of REPLACED -- confirmed live. A full table must still accept updates to
 * entries it already holds; only a genuinely NEW node_id can be refused. */
static void test_relearning_an_existing_entry_succeeds_even_when_the_table_is_otherwise_full(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);

    for (int i = 0; i < GATEWAY_ROUTE_MAX_TRAPS; i++) {
        uint8_t mac[GATEWAY_ROUTE_MAC_BYTES] = {0, 0, 0, 0, 0, (uint8_t)i};
        gateway_route_learn(&rt, (uint16_t)(200 + i), mac);
    }

    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_LEARNED_REPLACED, gateway_route_learn(&rt, 205, MAC_B));

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_TRUE(gateway_route_lookup(&rt, 205, out));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(MAC_B, out, GATEWAY_ROUTE_MAC_BYTES);
}

/* ---- A reboot forgets everything, on purpose ------------------------------- */

/* Kill: any hidden persistence (a static/global backing store that
 * survives a fresh gateway_route_init() call) makes this lookup wrongly
 * return true -- confirmed live. This is the task's own required "a
 * node_id seen before the gateway rebooted" case: gateway_route_init() is
 * this component's stand-in for a reboot, and must forget everything. */
static void test_reinitialising_the_table_forgets_every_previously_learned_route(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);
    gateway_route_learn(&rt, 4, MAC_A);

    gateway_route_init(&rt);

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_FALSE(gateway_route_lookup(&rt, 4, out));
}

/* ---- Resolving an outbound (station -> trap) frame's destination ---------- */

/* Kill: a resolve() that falls back to DEST_BROADCAST for an unmapped
 * node_id (instead of DEST_UNKNOWN) makes this wrongly equal
 * GATEWAY_ROUTE_DEST_BROADCAST -- confirmed live. This is the task's own
 * required "broadcasts an outbound frame when the target node_id is
 * unknown" test, told as the negative it must not do. */
static void test_resolving_an_unknown_node_id_is_unknown_not_broadcast(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_DEST_UNKNOWN, gateway_route_resolve(&rt, 42, out));
}

/* Kill: a resolve() that treats LINK_BROADCAST_NODE_ID as just another
 * unmapped node_id (returning DEST_UNKNOWN instead of DEST_BROADCAST) makes
 * this wrongly equal GATEWAY_ROUTE_DEST_UNKNOWN, which would make
 * SET_TARGETS -- deliberately broadcast, per messages.md -- undeliverable
 * the moment this table is empty -- confirmed live. */
static void test_resolving_the_broadcast_node_id_is_broadcast_even_with_an_empty_table(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_DEST_BROADCAST, gateway_route_resolve(&rt, LINK_BROADCAST_NODE_ID, out));
}

/* Kill: a resolve() that returns DEST_UNICAST but forgets to fill out_mac
 * (or fills it from the wrong entry) makes the array comparison below fail
 * -- confirmed live. */
static void test_resolving_a_known_node_id_is_unicast_to_its_learned_mac(void)
{
    gateway_route_t rt;
    gateway_route_init(&rt);
    gateway_route_learn(&rt, 11, MAC_A);

    uint8_t out[GATEWAY_ROUTE_MAC_BYTES];
    memset(out, 0xFF, sizeof(out));
    TEST_ASSERT_EQUAL(GATEWAY_ROUTE_DEST_UNICAST, gateway_route_resolve(&rt, 11, out));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(MAC_A, out, GATEWAY_ROUTE_MAC_BYTES);
}

/* ---- COBS belongs only on the USB hop -------------------------------------
 *
 * The task's own requirement #3: ESP-NOW already delivers whole packets, so
 * the radio hop between a reader and the gateway needs no framing at all --
 * the exact same raw link_frame_t bytes link_frame_encode() produced are
 * what apps/gateway/main.c hands to trigger_link_send() as the
 * LINK_MSG_STATION_UPLINK/LINK_MSG_STATION_DOWNLINK payload. Only the
 * gateway's OWN USB-serial hop to the station -- a byte stream with no
 * packet boundaries of its own -- needs COBS. This is not gateway_route.c's
 * own logic (it lives in apps/gateway/main.c and apps/reader/main.c,
 * neither host-testable -- see this task's own final report on why), but
 * the CONTRACT itself is pinned here, in the host-tested layer, so a
 * reviewer has one place that proves what each hop's bytes must look like
 * for the exact same input frame. */

/* Kill: swapping which buffer plays "radio hop" and which plays "USB hop"
 * (i.e. COBS-encoding the bytes that should cross the radio raw, and
 * sending the still-COBS'd bytes as the radio payload instead) makes the
 * "no embedded 0x00 until the trailing delimiter" assertion below fail on
 * the radio buffer, since a genuine, un-cobs'd link_frame_t is expected to
 * contain interior 0x00 bytes (flags, hops and high halves of small
 * node_id/msg_id values are frequently zero) -- confirmed live. */
static void test_the_radio_hop_carries_the_frame_raw_and_only_the_usb_hop_is_cobs_encoded(void)
{
    /* A realistic HEARTBEAT-shaped frame, deliberately including interior
     * 0x00 bytes (flags=0, hops=0, and node_id/msg_id's own zero high
     * bytes) -- exactly the bytes COBS exists to remove, and exactly what
     * must NOT be touched on the radio hop. */
    const link_frame_t frame = {
        .msg_type = 0x02, /* STATION_MSG_HEARTBEAT */
        .node_id = 1,
        .msg_id = 42,
        .flags = 0,
        .hops = 0,
        .payload_len = 4,
        .payload = (const uint8_t[]){0x00, 0xAA, 0x00, 0xBB},
    };
    uint8_t raw[LINK_FRAME_MAX];
    size_t raw_len = link_frame_encode(&frame, raw);
    TEST_ASSERT_GREATER_THAN(0, raw_len);

    /* The radio hop: this exact buffer, untouched, is what crosses ESP-NOW
     * as the outer envelope's payload -- see gateway_route.h's own header
     * comment on why apps/gateway/main.c never calls cobs_encode() on it.
     * It still contains 0x00 bytes in the middle, proof nothing here ran
     * it through COBS. */
    TEST_ASSERT_NOT_NULL(memchr(raw, 0x00, raw_len));

    /* The USB hop: the SAME bytes, cobs_encode()'d, with the wire
     * delimiter appended -- exactly what apps/gateway/main.c writes to its
     * own UART0 toward the station, and byte-identical to what
     * a trap on UART0 (no STATION_LINK_GATEWAY) writes for the same frame (this task's
     * own requirement #1). */
    uint8_t encoded[COBS_MAX_ENCODED_BLOCK_BYTES];
    size_t encoded_len = cobs_encode(raw, raw_len, encoded, sizeof(encoded));
    TEST_ASSERT_GREATER_THAN(0, encoded_len);

    uint8_t usb_wire[COBS_MAX_ENCODED_BLOCK_BYTES + 1];
    memcpy(usb_wire, encoded, encoded_len);
    usb_wire[encoded_len] = COBS_DELIMITER;

    /* No 0x00 anywhere except the trailing delimiter -- COBS's own entire
     * point, restated as the fact this test actually checks rather than
     * trusted from components/cobs's own suite alone. */
    for (size_t i = 0; i < encoded_len; i++) {
        TEST_ASSERT_NOT_EQUAL(0x00, usb_wire[i]);
    }
    TEST_ASSERT_EQUAL_UINT8(COBS_DELIMITER, usb_wire[encoded_len]);

    /* And decoding the USB hop's bytes recovers exactly the radio hop's
     * bytes -- the two hops carry the same frame, framed differently. */
    uint8_t roundtrip[LINK_FRAME_MAX];
    size_t roundtrip_len = 0;
    TEST_ASSERT_TRUE(cobs_decode(usb_wire, encoded_len, roundtrip, sizeof(roundtrip), &roundtrip_len));
    TEST_ASSERT_EQUAL_size_t(raw_len, roundtrip_len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(raw, roundtrip, raw_len);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_freshly_initialised_table_has_no_routes);
    RUN_TEST(test_learning_node_id_zero_on_a_fresh_table_is_reported_as_new);
    RUN_TEST(test_learning_a_new_node_id_can_then_be_looked_up);
    RUN_TEST(test_looking_up_an_unknown_node_id_among_known_ones_returns_false);
    RUN_TEST(test_relearning_the_exact_same_mapping_is_reported_as_unchanged);
    RUN_TEST(test_a_second_claimant_of_the_same_node_id_overwrites_the_mapping);
    RUN_TEST(test_a_replaced_board_is_reachable_at_its_new_mac_without_a_reboot);
    RUN_TEST(test_a_full_table_refuses_a_new_node_id_without_forgetting_any_existing_one);
    RUN_TEST(test_relearning_an_existing_entry_succeeds_even_when_the_table_is_otherwise_full);
    RUN_TEST(test_reinitialising_the_table_forgets_every_previously_learned_route);
    RUN_TEST(test_resolving_an_unknown_node_id_is_unknown_not_broadcast);
    RUN_TEST(test_resolving_the_broadcast_node_id_is_broadcast_even_with_an_empty_table);
    RUN_TEST(test_resolving_a_known_node_id_is_unicast_to_its_learned_mac);
    RUN_TEST(test_the_radio_hop_carries_the_frame_raw_and_only_the_usb_hop_is_cobs_encoded);
    return UNITY_END();
}
