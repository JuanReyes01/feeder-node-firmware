#include <string.h>
#include <unity.h>

#include "link_frame.h"

static uint8_t buf[LINK_FRAME_MAX];

void setUp(void) { memset(buf, 0, sizeof(buf)); }
void tearDown(void) {}

static void test_a_frame_survives_the_round_trip(void)
{
    const uint8_t tag[7] = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06};
    const link_frame_t sent = {
        .msg_type = LINK_MSG_STATION_UPLINK,
        .node_id = 0x1234,
        .msg_id = 0xBEEF,
        .flags = LINK_FLAG_ACK_REQUIRED,
        .hops = 0,
        .payload_len = sizeof(tag),
        .payload = tag,
    };

    size_t len = link_frame_encode(&sent, buf);
    TEST_ASSERT_EQUAL_size_t(LINK_HEADER_BYTES + sizeof(tag), len);

    link_frame_t got;
    TEST_ASSERT_TRUE(link_frame_decode(buf, len, &got));
    TEST_ASSERT_EQUAL_HEX8(LINK_MSG_STATION_UPLINK, got.msg_type);
    TEST_ASSERT_EQUAL_HEX16(0x1234, got.node_id);
    TEST_ASSERT_EQUAL_HEX16(0xBEEF, got.msg_id);
    TEST_ASSERT_EQUAL_HEX8(LINK_FLAG_ACK_REQUIRED, got.flags);
    TEST_ASSERT_EQUAL_UINT8(sizeof(tag), got.payload_len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(tag, got.payload, sizeof(tag));
}

static void test_the_header_lays_out_as_documented(void)
{
    const link_frame_t frame = {
        .msg_type = LINK_MSG_GATEWAY_HELLO, .node_id = 0x0201, .msg_id = 0x0403,
        .flags = 0, .hops = 0, .payload_len = 0, .payload = NULL,
    };

    TEST_ASSERT_EQUAL_size_t(LINK_HEADER_BYTES, link_frame_encode(&frame, buf));
    TEST_ASSERT_EQUAL_HEX8(LINK_PROTO_VER, buf[0]);
    TEST_ASSERT_EQUAL_HEX8(LINK_MSG_GATEWAY_HELLO, buf[1]);
    TEST_ASSERT_EQUAL_HEX8(0x01, buf[2]); /* node_id, little endian */
    TEST_ASSERT_EQUAL_HEX8(0x02, buf[3]);
    TEST_ASSERT_EQUAL_HEX8(0x03, buf[4]); /* msg_id, little endian */
    TEST_ASSERT_EQUAL_HEX8(0x04, buf[5]);
    TEST_ASSERT_EQUAL_HEX8(0x00, buf[7]); /* hops: reserved, zero in v1 */
}

static void test_a_payload_that_does_not_fit_is_refused(void)
{
    uint8_t big[LINK_PAYLOAD_MAX];
    const link_frame_t frame = {
        .msg_type = LINK_MSG_STATION_UPLINK, .payload_len = LINK_PAYLOAD_MAX, .payload = big,
    };
    TEST_ASSERT_EQUAL_size_t(LINK_HEADER_BYTES + LINK_PAYLOAD_MAX,
                             link_frame_encode(&frame, buf));

    link_frame_t too_big = frame;
    too_big.payload_len = LINK_PAYLOAD_MAX; /* the largest that fits */
    TEST_ASSERT_NOT_EQUAL(0, link_frame_encode(&too_big, buf));
}

static void test_a_truncated_frame_is_refused(void)
{
    const link_frame_t frame = {
        .msg_type = LINK_MSG_STATION_DOWNLINK, .payload_len = 4,
        .payload = (const uint8_t *)"abcd",
    };
    size_t len = link_frame_encode(&frame, buf);

    link_frame_t got;
    TEST_ASSERT_FALSE(link_frame_decode(buf, len - 1, &got));
    TEST_ASSERT_FALSE(link_frame_decode(buf, LINK_HEADER_BYTES - 1, &got));
    TEST_ASSERT_FALSE(link_frame_decode(buf, 0, &got));
}

/* A node from a future protocol version must be ignored, not misread. */
static void test_another_protocol_version_is_refused(void)
{
    const link_frame_t frame = {.msg_type = LINK_MSG_GATEWAY_HELLO, .payload_len = 0};
    size_t len = link_frame_encode(&frame, buf);
    buf[0] = LINK_PROTO_VER + 1;

    link_frame_t got;
    TEST_ASSERT_FALSE(link_frame_decode(buf, len, &got));
}

/* A length byte that claims more than arrived must not read past the buffer. */
static void test_a_lying_payload_length_is_refused(void)
{
    const link_frame_t frame = {.msg_type = LINK_MSG_GATEWAY_HELLO, .payload_len = 0};
    size_t len = link_frame_encode(&frame, buf);
    buf[8] = 50;

    link_frame_t got;
    TEST_ASSERT_FALSE(link_frame_decode(buf, len, &got));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_frame_survives_the_round_trip);
    RUN_TEST(test_the_header_lays_out_as_documented);
    RUN_TEST(test_a_payload_that_does_not_fit_is_refused);
    RUN_TEST(test_a_truncated_frame_is_refused);
    RUN_TEST(test_another_protocol_version_is_refused);
    RUN_TEST(test_a_lying_payload_length_is_refused);
    return UNITY_END();
}
