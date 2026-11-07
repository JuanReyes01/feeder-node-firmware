#include <unity.h>

#include "node_identity.h"

void setUp(void) {}
void tearDown(void) {}

static uint16_t id_of(uint8_t b3, uint8_t b4, uint8_t b5)
{
    const uint8_t mac[NODE_IDENTITY_MAC_BYTES] = {0x24, 0x6F, 0x28, b3, b4, b5};
    return node_identity_from_mac(mac);
}

/* What the station shows and what gets written on the box. */
static void test_the_id_is_the_macs_last_two_bytes(void)
{
    TEST_ASSERT_EQUAL_HEX16(0x9C1E, id_of(0xA1, 0x9C, 0x1E));
}

/* 0 is the gateway, 2 the two-board release, 0xFFFF broadcast. */
static void test_a_reserved_value_is_folded_into_the_usable_range(void)
{
    TEST_ASSERT_EQUAL_HEX16(0xA102, id_of(0xA1, 0x00, 0x02));
    TEST_ASSERT_EQUAL_HEX16(0x30FF, id_of(0x30, 0xFF, 0xFF));
}

static void test_every_mac_gets_a_usable_id(void)
{
    const uint8_t edges[] = {0x00, 0x01, 0x0F, 0x10, 0xFE, 0xFF};
    for (unsigned a = 0; a < sizeof(edges); a++) {
        for (unsigned b = 0; b < sizeof(edges); b++) {
            for (unsigned c = 0; c < sizeof(edges); c++) {
                TEST_ASSERT_TRUE(node_identity_is_usable(id_of(edges[a], edges[b], edges[c])));
            }
        }
    }
}

static void test_the_same_board_always_gets_the_same_id(void)
{
    TEST_ASSERT_EQUAL_HEX16(id_of(0x00, 0x00, 0x05), id_of(0x00, 0x00, 0x05));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_id_is_the_macs_last_two_bytes);
    RUN_TEST(test_a_reserved_value_is_folded_into_the_usable_range);
    RUN_TEST(test_every_mac_gets_a_usable_id);
    RUN_TEST(test_the_same_board_always_gets_the_same_id);
    return UNITY_END();
}
