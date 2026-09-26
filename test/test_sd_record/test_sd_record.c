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
 * have". Before this format used ISO-8601, that defect meant writing a
 * literal 0 for an untrusted read, which every spreadsheet renders as
 * 1970-01-01 -- a plausible-looking date for a reading that has no date at
 * all. Rendering an epoch of 0 as "1970-01-01T00:00:00Z" would be the exact
 * same defect wearing the new format's clothes, so an untrusted read now
 * gets an EMPTY timestamp field instead -- the honest rendering of "this
 * happened, and nobody knows when".
 * test_an_untrusted_read_writes_an_empty_timestamp_even_though_a_plausible_one_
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

/* The epoch this reader's own bench actually produced once its RTC was
 * TIME_SYNC'd (test_pcf8523.c's own vectors use this identical literal for
 * 2026-09-24T18:30:45Z) -- not a hand-picked round number.
 *
 * Before: asserted "0384199C87EC06,1790274645,1\n" -- the raw epoch printed
 * as a decimal integer.
 * After: asserts the ISO-8601 rendering of that same epoch. This is the
 * format change itself: a biologist opening this file six months from now
 * gets "2026-09-24T18:30:45Z", not a ten-digit number they would have to run
 * back through a converter to read.
 *
 * Mutation this kills: swapping the tag/timestamp/trust field order,
 * dropping a comma, using lowercase hex (%02x instead of %02X), an
 * unpadded/short ISO rendering (see the zero-padding test below for that one
 * specifically), or omitting the trailing newline the file format needs to
 * append cleanly line-by-line. */
static void test_a_trusted_read_writes_the_tag_timestamp_and_a_trust_flag_of_one(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 1790274645U, true, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,2026-09-24T18:30:45Z,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* THE test. clock_trusted is false, but the epoch handed in is a real,
 * plausible-looking 2026 timestamp -- exactly the shape of value an
 * unset-but-still-ticking extrapolation could produce. The line must show an
 * empty timestamp field, not a rendered date of any kind: a plausible-
 * looking timestamp written for an untrustworthy read is precisely
 * docs/pending.md's named defect.
 *
 * Before: asserted "0384199C87EC06,0,0\n" -- the epoch forced to the literal
 * digit 0.
 * After: asserts "0384199C87EC06,,0\n" -- an empty field between the two
 * commas. This is the change docs/pending.md's defect actually demands: 0
 * itself was already the bug (it renders as 1970-01-01 in a spreadsheet),
 * carrying it forward into ISO-8601 as "1970-01-01T00:00:00Z" would just be
 * the same defect in a new format. See this file's own top comment.
 *
 * Mutation this kills: formatting the given (or zeroed) epoch into an
 * ISO-8601 string regardless of clock_trusted -- e.g. reintroducing
 * `epoch_utc = clock_trusted ? epoch_utc : 0U` and then unconditionally
 * calling the ISO formatter on that value, which would render this exact
 * case as "0384199C87EC06,1970-01-01T00:00:00Z,0\n" instead of the required
 * empty field. That mutation is the literal defect this file exists to
 * prevent, ported into the new format. */
static void test_an_untrusted_read_writes_an_empty_timestamp_even_though_a_plausible_one_was_given(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 1790274645U, false, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,,0\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* Triangulates the trust flag independently of the epoch's own value, using
 * the one epoch that is genuinely ambiguous between "unset" and "real": 0,
 * which is ALSO a real instant (1970-01-01T00:00:00Z, midnight, the Unix
 * epoch itself). Passing trusted=true with epoch_utc=0 must render that real
 * midnight honestly, not treat 0 as a sentinel for "no data" the way the
 * untrusted path does -- so the empty-field behaviour above really is keyed
 * off clock_trusted, not off "is the epoch zero".
 *
 * Before: asserted "0384199C87EC06,0,1\n" -- the raw epoch 0, trust flag 1.
 * After: asserts "0384199C87EC06,1970-01-01T00:00:00Z,1\n" -- the same
 * epoch, honestly rendered as the real calendar date it is, because this
 * read is trusted.
 *
 * Mutation this kills: treating epoch_utc == 0 as "no timestamp" and
 * emitting an empty field regardless of clock_trusted, instead of gating
 * strictly on the trust flag. */
static void test_trust_flag_is_independent_of_the_epoch_value(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 0U, true, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,1970-01-01T00:00:00Z,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* Every ISO-8601 field is fixed-width and zero-padded -- year always 4
 * digits, everything else always 2 -- because that fixed width is exactly
 * what makes this format sort lexicographically in the same order it sorts
 * chronologically (this format's whole reason for existing over, say,
 * slash-separated dates). A different tag than the other tests', and an
 * epoch whose month, day, hour, minute and second are ALL single-digit
 * values, so every padded field is exercised at once.
 *
 * Before: this test ("test_a_different_tag_and_a_small_epoch_format_
 * correctly") asserted "00010AFF102B00,5,1\n" -- proving the raw epoch
 * printed at whatever decimal width it needed, not padded to ten digits.
 * After: that concern no longer exists (the ISO-8601 rendering is always
 * fixed-width by construction), so this test is repurposed to guard the
 * property that actually matters now: every field padded to its fixed
 * width, none of them printed "naturally" narrow.
 *
 * Mutation this kills: using %d/%u instead of %02u for month, day, hour,
 * minute or second, which would produce "1970-2-3T4:5:6Z" instead of
 * "1970-02-03T04:05:06Z" -- shorter, and no longer lexicographically
 * sortable against a later double-digit month. */
static void test_every_field_is_zero_padded_to_its_fixed_width(void)
{
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0x00, 0x01, 0x0A, 0xFF, 0x10, 0x2B, 0x00};
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(tag, 2865906U, true, out, sizeof(out)); /* 1970-02-03T04:05:06Z */

    TEST_ASSERT_EQUAL_STRING("00010AFF102B00,1970-02-03T04:05:06Z,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* A leap day landing on the century boundary that IS a leap year (2000 is
 * divisible by 400, unlike 1900 or 2100) -- the exception-to-the-exception
 * that a naive "divisible by 4" leap rule gets wrong, and a real calendar
 * date rather than a hand-picked round number.
 *
 * Mutation this kills: a Feb 29 that only exists for div-4 years, dropping
 * the div-400 century exception this date specifically exercises. */
static void test_a_leap_day_formats_correctly(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 951825600U, true, out, sizeof(out)); /* 2000-02-29T12:00:00Z */

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,2000-02-29T12:00:00Z,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* A year boundary: the last representable second of one year rolling into
 * the first of the next is exactly the kind of carry (day -> month -> year,
 * all three at once) that a field-by-field formatter could get wrong.
 *
 * Mutation this kills: a year that fails to increment when month/day roll
 * over from December 31 to January 1. */
static void test_a_year_boundary_formats_correctly(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 1735689600U, true, out, sizeof(out)); /* 2025-01-01T00:00:00Z */

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,2025-01-01T00:00:00Z,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* An ordinary midnight -- not a year boundary, not a leap day, just
 * 00:00:00 on an unremarkable date -- so midnight's own "HH:MM:SS" =
 * "00:00:00" rendering is checked on its own, independently of whichever
 * other boundary a date happens to also sit on.
 *
 * Mutation this kills: an hour/minute/second split that mishandles a
 * time-of-day of exactly 0 (e.g. treating it as "no time component" and
 * omitting the T-separated clock half of the string). */
static void test_midnight_formats_correctly(void)
{
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(SAMPLE_TAG, 1790208000U, true, out, sizeof(out)); /* 2026-09-24T00:00:00Z */

    TEST_ASSERT_EQUAL_STRING("0384199C87EC06,2026-09-24T00:00:00Z,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* The worst-case line this format can produce: every tag byte 0xFF, a
 * trusted read (the untrusted path is always shorter -- an empty field), and
 * the largest epoch a uint32_t can hold at all, 4294967295
 * (2106-02-07T06:28:15Z -- still a 4-digit year, same as any other epoch
 * this type can represent, which is exactly what makes the ISO-8601 field's
 * width fixed at 20 characters rather than merely usually 20). Proves
 * SD_RECORD_LINE_MAX (the size this header tells every caller to allocate)
 * is actually sufficient -- if a future edit shrinks that macro without
 * checking, this is the test that catches it.
 *
 * Before: asserted "FFFFFFFFFFFFFF,4294967295,1\n" -- the raw 10-digit
 * epoch.
 * After: asserts the same epoch's ISO-8601 rendering, which is what now
 * determines the worst-case line length instead of the epoch's own decimal
 * digit count.
 *
 * Mutation this kills: SD_RECORD_LINE_MAX set too small for the fixed
 * 20-character ISO-8601 field plus the 14-hex-character tag. */
static void test_the_worst_case_line_fits_exactly_in_sd_record_line_max(void)
{
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    char out[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(tag, 4294967295U, true, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("FFFFFFFFFFFFFF,2106-02-07T06:28:15Z,1\n", out);
    TEST_ASSERT_EQUAL_UINT32(strlen(out), len);
}

/* A buffer exactly one byte too small for the line (room for every
 * character but the NUL terminator) must fail rather than hand back a
 * silently truncated line -- the same "too small, fail outright" contract
 * link_frame_encode() and station_encode_heartbeat() already use elsewhere
 * in this codebase. *out's content on this path is unspecified and not
 * asserted, matching those callers' own contract.
 *
 * Before: sized against "AABBCCDDEEFF00,0,0\n" (19 characters), an untrusted
 * line whose epoch field was the forced literal "0".
 * After: sized against "AABBCCDDEEFF00,,0\n" (18 characters) -- the same
 * vector, but the untrusted timestamp field is now empty rather than "0", so
 * the exact byte count this boundary test depends on changes with it.
 *
 * Mutation this kills: an off-by-one in the overflow check (`>` instead of
 * `>=` against snprintf's return), which would accept a buffer with no room
 * for the NUL. */
static void test_a_buffer_one_byte_too_small_fails_rather_than_truncating(void)
{
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};
    char out[32];
    memset(out, 0x55, sizeof(out));

    size_t len = sd_record_format_line(tag, 123456789U, false, out, 18);

    TEST_ASSERT_EQUAL_UINT32(0, len);
}

/* The exact fit for that same vector -- 18 characters plus the NUL -- must
 * succeed. Paired with the test above, this proves the boundary is exact
 * rather than the overflow check simply always failing.
 *
 * Before: asserted "AABBCCDDEEFF00,0,0\n" (length 19).
 * After: asserts "AABBCCDDEEFF00,,0\n" (length 18) -- same reasoning as the
 * test above. */
static void test_a_buffer_exactly_the_right_size_succeeds(void)
{
    static const uint8_t tag[SD_RECORD_TAG_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};
    char out[19];

    size_t len = sd_record_format_line(tag, 123456789U, false, out, sizeof(out));

    TEST_ASSERT_EQUAL_STRING("AABBCCDDEEFF00,,0\n", out);
    TEST_ASSERT_EQUAL_UINT32(18, len);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_a_trusted_read_writes_the_tag_timestamp_and_a_trust_flag_of_one);
    RUN_TEST(test_an_untrusted_read_writes_an_empty_timestamp_even_though_a_plausible_one_was_given);
    RUN_TEST(test_trust_flag_is_independent_of_the_epoch_value);
    RUN_TEST(test_every_field_is_zero_padded_to_its_fixed_width);
    RUN_TEST(test_a_leap_day_formats_correctly);
    RUN_TEST(test_a_year_boundary_formats_correctly);
    RUN_TEST(test_midnight_formats_correctly);
    RUN_TEST(test_the_worst_case_line_fits_exactly_in_sd_record_line_max);
    RUN_TEST(test_a_buffer_one_byte_too_small_fails_rather_than_truncating);
    RUN_TEST(test_a_buffer_exactly_the_right_size_succeeds);
    return UNITY_END();
}
