#include <string.h>
#include <unity.h>

#include "rfid_frame.h"

/* A real tag from the corpus: 03843D3C807F39 becomes BioMark 900_219001047209. */
static const uint8_t TAG[RFID_TAG_BYTES] = {0x03, 0x84, 0x3D, 0x3C, 0x80, 0x7F, 0x39};

static rfid_frame_parser_t parser;
static uint8_t tag_out[RFID_TAG_BYTES];

void setUp(void)
{
    rfid_frame_init(&parser, RFID_DEFAULT_DEVICE_ID);
    memset(tag_out, 0, sizeof(tag_out));
}

void tearDown(void) {}

/* Builds the 12-byte frame the module emits for a 7-byte tag. The CRC goes out
 * low byte first, which is how the original firmware reads it back. */
static size_t build_frame(uint8_t *out, const uint8_t *tag)
{
    out[0] = RFID_DEFAULT_DEVICE_ID;
    out[1] = 0x03;
    out[2] = RFID_TAG_BYTES;
    memcpy(&out[3], tag, RFID_TAG_BYTES);

    uint16_t crc = rfid_crc16_modbus(out, 10);
    out[10] = (uint8_t)(crc & 0xFF);
    out[11] = (uint8_t)(crc >> 8);
    return 12;
}

/* Feeds a buffer and reports how many tags came out. */
static int feed_all(const uint8_t *bytes, size_t len)
{
    int tags = 0;
    for (size_t i = 0; i < len; i++) {
        if (rfid_frame_feed(&parser, bytes[i], tag_out)) {
            tags++;
        }
    }
    return tags;
}

/* The published CRC16/MODBUS check value: "123456789" gives 0x4B37. */
static void test_crc16_matches_the_published_check_value(void)
{
    const uint8_t input[] = "123456789";
    TEST_ASSERT_EQUAL_HEX16(0x4B37, rfid_crc16_modbus(input, 9));
}

static void test_valid_frame_yields_the_tag(void)
{
    uint8_t frame[RFID_FRAME_MAX];
    size_t len = build_frame(frame, TAG);

    TEST_ASSERT_EQUAL_INT(1, feed_all(frame, len));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(TAG, tag_out, RFID_TAG_BYTES);
}

static void test_a_corrupt_crc_is_dropped(void)
{
    uint8_t frame[RFID_FRAME_MAX];
    size_t len = build_frame(frame, TAG);
    frame[len - 1] ^= 0xFF;

    TEST_ASSERT_EQUAL_INT(0, feed_all(frame, len));
}

static void test_a_corrupt_tag_byte_is_dropped(void)
{
    uint8_t frame[RFID_FRAME_MAX];
    size_t len = build_frame(frame, TAG);
    frame[5] ^= 0x01; /* the CRC no longer matches the data */

    TEST_ASSERT_EQUAL_INT(0, feed_all(frame, len));
}

static void test_another_device_is_ignored(void)
{
    uint8_t frame[RFID_FRAME_MAX];
    size_t len = build_frame(frame, TAG);
    frame[0] = 9; /* not our reader */

    TEST_ASSERT_EQUAL_INT(0, feed_all(frame, len));
}

static void test_noise_before_a_frame_is_skipped(void)
{
    uint8_t stream[RFID_FRAME_MAX + 8];
    const uint8_t noise[] = {0x00, 0xFF, 0x03, 0x99, 0x03, 0x03};
    memcpy(stream, noise, sizeof(noise));
    size_t len = sizeof(noise) + build_frame(stream + sizeof(noise), TAG);

    TEST_ASSERT_EQUAL_INT(1, feed_all(stream, len));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(TAG, tag_out, RFID_TAG_BYTES);
}

/* A bird sitting on the feeder produces the same tag many times in a row. */
static void test_frames_back_to_back(void)
{
    uint8_t stream[RFID_FRAME_MAX * 3];
    size_t len = 0;
    for (int i = 0; i < 3; i++) {
        len += build_frame(stream + len, TAG);
    }

    TEST_ASSERT_EQUAL_INT(3, feed_all(stream, len));
}

/* Without the silence between frames a truncation is invisible: the parser goes
 * on filling and swallows the frame that follows. It costs exactly one, and
 * then the parser finds its feet again. */
static void test_a_truncated_frame_costs_one_and_then_recovers(void)
{
    uint8_t stream[RFID_FRAME_MAX * 3];
    uint8_t frame[RFID_FRAME_MAX];
    size_t len = build_frame(frame, TAG);

    memcpy(stream, frame, 6); /* cut mid-tag */
    memcpy(stream + 6, frame, len);
    memcpy(stream + 6 + len, frame, len);

    TEST_ASSERT_EQUAL_INT(1, feed_all(stream, 6 + len * 2));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(TAG, tag_out, RFID_TAG_BYTES);
}

/* Given the gap — which the UART driver reports as a receive timeout — nothing
 * is lost at all. */
static void test_silence_after_a_truncated_frame_saves_the_next(void)
{
    uint8_t frame[RFID_FRAME_MAX];
    size_t len = build_frame(frame, TAG);

    TEST_ASSERT_EQUAL_INT(0, feed_all(frame, 6)); /* cut mid-tag */
    rfid_frame_reset(&parser);                    /* the line goes quiet */

    TEST_ASSERT_EQUAL_INT(1, feed_all(frame, len));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(TAG, tag_out, RFID_TAG_BYTES);
}

/* Captured from the real module on the bench, 2026-09-23. It carries TWELVE
 * data bytes, not seven: the tag first, then five the module pads with. The
 * original firmware accepted any length and read the first seven bytes, which
 * is exactly why it worked and why narrowing it to seven was a mistake. */
static void test_the_real_frame_from_the_bench(void)
{
    const uint8_t captured[] = {
        0x03, 0x03, 0x0C,                                     /* id, function, 12 bytes */
        0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06,             /* the tag */
        0x00, 0x00, 0x00, 0x00, 0x00,                         /* padding */
        0xE5, 0x15,                                           /* CRC16, low byte first */
    };
    const uint8_t expected[RFID_TAG_BYTES] = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06};

    TEST_ASSERT_EQUAL_INT(1, feed_all(captured, sizeof(captured)));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, tag_out, RFID_TAG_BYTES);
}

/* A count too small to hold a tag is not a frame we can use. */
static void test_a_frame_shorter_than_a_tag_is_rejected(void)
{
    uint8_t stream[] = {RFID_DEFAULT_DEVICE_ID, 0x03, 0x04, 0, 0, 0, 0, 0, 0};

    TEST_ASSERT_EQUAL_INT(0, feed_all(stream, sizeof(stream)));
}

/* A corrupt count byte must never walk past the buffer. */
static void test_an_impossible_length_is_rejected(void)
{
    const uint8_t stream[] = {RFID_DEFAULT_DEVICE_ID, 0x03, 0xFF, 0x00, 0x00};

    TEST_ASSERT_EQUAL_INT(0, feed_all(stream, sizeof(stream)));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_crc16_matches_the_published_check_value);
    RUN_TEST(test_valid_frame_yields_the_tag);
    RUN_TEST(test_a_corrupt_crc_is_dropped);
    RUN_TEST(test_a_corrupt_tag_byte_is_dropped);
    RUN_TEST(test_another_device_is_ignored);
    RUN_TEST(test_noise_before_a_frame_is_skipped);
    RUN_TEST(test_frames_back_to_back);
    RUN_TEST(test_a_truncated_frame_costs_one_and_then_recovers);
    RUN_TEST(test_silence_after_a_truncated_frame_saves_the_next);
    RUN_TEST(test_the_real_frame_from_the_bench);
    RUN_TEST(test_a_frame_shorter_than_a_tag_is_rejected);
    RUN_TEST(test_an_impossible_length_is_rejected);
    return UNITY_END();
}
