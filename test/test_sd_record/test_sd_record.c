/* sd_record component tests: the raw-record CSV line, in isolation from any
 * SD card, FAT filesystem or SPI bus. Those live in apps/reader/main.c and
 * are not host-testable (see that file's own comment on why); everything
 * that decides WHAT the line says, rather than how it reaches the card, is
 * here and pure -- same split as components/pcf8523.
 *
 * ---- The defect this whole task exists to prevent ---------------------
 *
 * The node's clock can be `unset` (before the station's first TIME_SYNC, and
 * again after any battery change). A read taken during that window has no
 * honest timestamp -- and docs/pending.md names this project's signature
 * defect precisely: "a default standing in for a fact the system does not
 * have". test_an_untrusted_read_zeroes_the_epoch_even_though_a_plausible_one_
 * was_given is the single test that exists to catch exactly that mistake,
 * the same way test_pcf8523.c's own
 * test_unset_rtc_year_2000_reading_is_reported_as_implausible is the one
 * test that component exists for.
 */
#include <string.h>
#include <unity.h>

#include "sd_record.h"

void setUp(void) {}
void tearDown(void) {}

/* A fixed, easy-to-eyeball tag reused across most tests below -- 14 hex
 * characters, exercising every nibble 0-F at least once. */
static const uint8_t SAMPLE_TAG[SD_RECORD_TAG_BYTES] = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06};

/* Mutation this kills: swapping the tag/epoch/trust field order, dropping a
 * comma, using lowercase hex (%02x instead of %02X), or omitting the
 * trailing newline the file format needs to append cleanly line-by-line. */
static void test_a_trusted_read_writes_the_tag_epoch_and_a_trust_flag_of_one(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 1790274645U, true, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,1790274645,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* THE test. clock_trusted is false, but the epoch handed in is a real,
 * plausible-looking 2026 timestamp (the same literal test_pcf8523.c's own
 * vectors use for 2026-09-24T18:30:45Z) -- exactly the shape of value an
 * unset-but-still-ticking extrapolation could produce. The line must show 0,
 * not that number: a plausible-looking epoch written for an untrustworthy
 * read is precisely docs/pending.md's named defect.
 *
 * Mutation this kills: dropping the `clock_trusted ? epoch_utc : 0U` ternary
 * and always writing the epoch verbatim regardless of trust. */
static void test_an_untrusted_read_zeroes_the_epoch_even_though_a_plausible_one_was_given(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 1790274645U, false, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,0,0\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* Triangulates the trust flag independently of the epoch's own value: 0 is
 * both a genuinely-passed epoch AND what an untrusted read is forced to.
 * Passing trusted=true with epoch_utc=0 must still report trust as 1 -- so
 * the flag really is its own field, not inferred from "is the epoch zero".
 *
 * Mutation this kills: deriving clock_trusted's column from
 * `epoch_utc != 0` instead of from the caller's own flag. */
static void test_trust_flag_is_independent_of_the_epoch_value(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 0U, true, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,0,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* A different tag, a small single-digit epoch: proves the epoch column is
 * genuinely printed at whatever width the value needs, not hardcoded to ten
 * digits or to this file's other test's specific epoch.
 *
 * Mutation this kills: a fixed-width %010u-style format that pads or
 * miscounts a short epoch. */
static void test_a_different_tag_and_a_small_epoch_format_correctly(void)
{
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0x00, 0x01, 0x0A, 0xFF, 0x10, 0x2B, 0x00};
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(tag, 5U, true, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("00010AFF102B00,5,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* The worst-case line this format can produce: every tag byte 0xFF and the
 * largest possible uint32_t epoch. Proves SD_RECORD_LINE_MAX (the size this
 * header tells every caller to allocate) is actually sufficient -- if a
 * future edit shrinks that macro without checking, this is the test that
 * catches it.
 *
 * Mutation this kills: SD_RECORD_LINE_MAX set too small for a 10-digit
 * epoch plus the 14-hex-character tag. */
static void test_the_worst_case_line_fits_exactly_in_sd_record_line_max(void)
{
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(tag, 4294967295U, true, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("FFFFFFFFFFFFFF,4294967295,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* A buffer exactly one byte too small for the line (room for every
 * character but the NUL terminator) must fail rather than hand back a
 * silently truncated line -- the same "too small, fail outright" contract
 * link_frame_encode() and station_encode_heartbeat() already use elsewhere
 * in this codebase. *out's content on this path is unspecified and not
 * asserted, matching those callers' own contract.
 *
 * Mutation this kills: an off-by-one in the overflow check (`>` instead of
 * `>=` against snprintf's return), which would accept a buffer with no room
 * for the NUL. */
static void test_a_buffer_one_byte_too_small_fails_rather_than_truncating(void)
{
    /* "AABBCCDDEEFF00,0,0\n" is exactly 19 characters; trusted=false forces
     * the epoch to the single digit "0" regardless of the implausible value
     * passed in, keeping this vector's length easy to compute by hand. */
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};
    char out[32];
    memset(out, 0x55, sizeof(out));

    size_t len = sd_record_format_line(tag, 123456789U, false, out, 19);

    TEST_ASSERT_EQUAL_UINT32(0, len);
}

/* The exact fit for that same vector -- 19 characters plus the NUL -- must
 * succeed. Paired with the test above, this proves the boundary is exact
 * rather than the overflow check simply always failing. */
static void test_a_buffer_exactly_the_right_size_succeeds(void)
{
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};
    char out[20];

    size_t len = sd_record_format_line(tag, 123456789U, false, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("AABBCCDDEEFF00,0,0\n", out);
    TEST_ASSERT_EQUAL_UINT32(19, len);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_trusted_read_writes_the_tag_epoch_and_a_trust_flag_of_one);
    RUN_TEST(test_an_untrusted_read_zeroes_the_epoch_even_though_a_plausible_one_was_given);
    RUN_TEST(test_trust_flag_is_independent_of_the_epoch_value);
    RUN_TEST(test_a_different_tag_and_a_small_epoch_format_correctly);
    RUN_TEST(test_the_worst_case_line_fits_exactly_in_sd_record_line_max);
    RUN_TEST(test_a_buffer_one_byte_too_small_fails_rather_than_truncating);
    RUN_TEST(test_a_buffer_exactly_the_right_size_succeeds);
    return UNITY_END();
}
