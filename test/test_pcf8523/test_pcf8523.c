/* PCF8523 component tests.
 *
 * Two independent sources of truth back these assertions, deliberately not
 * one:
 *
 *   1. Literal reference vectors, computed independently of this
 *      component's own algorithm with `date -u -d '<iso>' +%s` /
 *      `date -u -d '<iso>' +%w` (a wholly separate implementation --
 *      glibc's calendar code, not this file's). A BCD byte's hex digits
 *      are, by construction, the decimal field written in hex notation
 *      (e.g. 45 seconds -> 0x45), which makes every expected byte below
 *      checkable by eye against the ISO string in its test name.
 *   2. reference_epoch() below: a second, independently-written
 *      days-since-epoch calculation (a plain year-by-year and
 *      month-by-month loop) used to sweep pcf8523_epoch_to_regs() /
 *      pcf8523_regs_to_epoch() as a round trip across a wide span of
 *      years, not the three hand-picked dates a narrower suite would
 *      settle for. It is cross-checked against the literal vectors first
 *      (test_reference_epoch_matches_the_independent_date_command_oracle),
 *      so a bug in the reference itself cannot silently pass the sweep.
 *
 * Neither the production code's own days_from_civil/civil_from_days pair
 * (Howard Hinnant's chrono-compatible algorithm) nor reference_epoch()'s
 * simpler loop shares a formula with the other, so a bug in one is not
 * masked by an identical bug in the other -- the sweep is a real
 * cross-check, not a tautological round trip through a single algorithm.
 */
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include "pcf8523.h"

void setUp(void) {}
void tearDown(void) {}

/* ---- Literal reference vectors -------------------------------------- */

typedef struct {
    const char *iso;
    uint32_t epoch;
    pcf8523_regs_t regs;
} vector_t;

/* clang-format off */
static const vector_t VECTORS[] = {
    /* iso                        epoch        seconds minutes hours days weekdays months years */
    {"2000-01-01T00:00:00Z", 946684800U,  {0x00, 0x00, 0x00, 0x01, 6, 0x01, 0x00}},
    {"2000-02-29T12:00:00Z", 951825600U,  {0x00, 0x00, 0x12, 0x29, 2, 0x02, 0x00}},
    {"2000-02-29T23:59:59Z", 951868799U,  {0x59, 0x59, 0x23, 0x29, 2, 0x02, 0x00}},
    {"2001-03-01T00:00:00Z", 983404800U,  {0x00, 0x00, 0x00, 0x01, 4, 0x03, 0x01}},
    {"2004-02-29T06:07:08Z", 1078034828U, {0x08, 0x07, 0x06, 0x29, 0, 0x02, 0x04}},
    {"2024-02-29T23:59:59Z", 1709251199U, {0x59, 0x59, 0x23, 0x29, 4, 0x02, 0x24}},
    {"2025-01-01T00:00:00Z", 1735689600U, {0x00, 0x00, 0x00, 0x01, 3, 0x01, 0x25}},
    {"2026-09-24T18:30:45Z", 1790274645U, {0x45, 0x30, 0x18, 0x24, 4, 0x09, 0x26}},
    {"2028-02-29T00:00:00Z", 1835395200U, {0x00, 0x00, 0x00, 0x29, 2, 0x02, 0x28}},
    {"2050-07-15T09:20:30Z", 2541489630U, {0x30, 0x20, 0x09, 0x15, 5, 0x07, 0x50}},
    {"2075-11-30T23:59:59Z", 3342383999U, {0x59, 0x59, 0x23, 0x30, 6, 0x11, 0x75}},
    {"2099-12-31T23:59:59Z", 4102444799U, {0x59, 0x59, 0x23, 0x31, 4, 0x12, 0x99}},
};
/* clang-format on */
#define VECTOR_COUNT (sizeof(VECTORS) / sizeof(VECTORS[0]))

static void assert_regs_equal(const char *iso, const pcf8523_regs_t *expected,
                              const pcf8523_regs_t *actual)
{
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(expected->seconds, actual->seconds, iso);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(expected->minutes, actual->minutes, iso);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(expected->hours, actual->hours, iso);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(expected->days, actual->days, iso);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(expected->weekdays, actual->weekdays, iso);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(expected->months, actual->months, iso);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(expected->years, actual->years, iso);
}

/* Mutation this kills: swapping a BCD encoder's nibble order (tens/ones),
 * an off-by-one in the weekday epoch offset, or a wrong leap-day day count
 * -- any of these changes at least one byte in at least one row above. */
static void test_epoch_to_regs_matches_independent_reference_vectors(void)
{
    for (size_t i = 0; i < VECTOR_COUNT; i++) {
        pcf8523_regs_t regs;
        memset(&regs, 0xAA, sizeof(regs));
        TEST_ASSERT_TRUE_MESSAGE(pcf8523_epoch_to_regs(VECTORS[i].epoch, &regs), VECTORS[i].iso);
        assert_regs_equal(VECTORS[i].iso, &VECTORS[i].regs, &regs);
    }
}

/* Mutation this kills: a decode that reads the wrong nibble as tens vs.
 * ones, or drops PCF8523_YEAR_BASE when reconstructing the year. */
static void test_regs_to_epoch_matches_independent_reference_vectors(void)
{
    for (size_t i = 0; i < VECTOR_COUNT; i++) {
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(VECTORS[i].epoch, pcf8523_regs_to_epoch(&VECTORS[i].regs),
                                        VECTORS[i].iso);
    }
}

/* ---- The century boundary and the floor below 2000 ------------------ */

/* 2100-01-01T00:00:00Z, computed the same way as the vectors above. A
 * two-digit BCD year cannot hold "100". Mutation this kills: an off-by-one
 * on the upper bound (e.g. `year > 2100` instead of `year >= 2100`). */
static void test_year_2100_is_outside_the_representable_range(void)
{
    pcf8523_regs_t regs;
    memset(&regs, 0xAA, sizeof(regs));
    TEST_ASSERT_FALSE(pcf8523_epoch_to_regs(4102444800U, &regs));
}

/* 1999-12-31T23:59:59Z, one second before the chip's own reset default.
 * Mutation this kills: a missing or backwards lower-bound check. */
static void test_year_1999_is_outside_the_representable_range(void)
{
    pcf8523_regs_t regs;
    memset(&regs, 0xAA, sizeof(regs));
    TEST_ASSERT_FALSE(pcf8523_epoch_to_regs(946684799U, &regs));
}

/* The last representable instant, one second before the rejected boundary
 * above, must still succeed -- proves the rejection is an exact boundary,
 * not an overly broad range cut that also swallows valid late dates. */
static void test_the_last_second_of_2099_is_representable(void)
{
    pcf8523_regs_t regs;
    TEST_ASSERT_TRUE(pcf8523_epoch_to_regs(4102444799U, &regs));
    TEST_ASSERT_EQUAL_HEX8(0x99, regs.years);
    TEST_ASSERT_EQUAL_HEX8(0x12, regs.months);
    TEST_ASSERT_EQUAL_HEX8(0x31, regs.days);
}

/* ---- The oscillator-stop flag ---------------------------------------- */

/* Mutation this kills: checking the wrong bit (e.g. bit6 instead of bit7). */
static void test_oscillator_stopped_reads_bit_7_of_seconds(void)
{
    pcf8523_regs_t regs = {0};
    regs.seconds = 0x80; /* OS set, seconds BCD 00 */
    TEST_ASSERT_TRUE(pcf8523_oscillator_stopped(&regs));

    regs.seconds = 0x59; /* OS clear, seconds BCD 59 -- high bit of BCD 59 (0x59) is still 0 */
    TEST_ASSERT_FALSE(pcf8523_oscillator_stopped(&regs));
}

/* Mutation this kills: forgetting to clear the OS flag when a real time is
 * written -- setting the clock is precisely the act that must clear it. */
static void test_epoch_to_regs_always_clears_the_os_flag(void)
{
    pcf8523_regs_t regs;
    memset(&regs, 0xFF, sizeof(regs)); /* every bit set beforehand, including OS */
    TEST_ASSERT_TRUE(pcf8523_epoch_to_regs(1790274645U, &regs));
    TEST_ASSERT_FALSE(pcf8523_oscillator_stopped(&regs));
}

/* ---- The defect this whole task exists to prevent -------------------- */

/* An unset PCF8523 always reads back exactly 2000-01-01T00:00:00Z. This is
 * the single test the task exists for: a stub or a broken plausibility
 * rule that reports this as a real timestamp must fail here.
 *
 * Mutation this kills: `node_clock_epoch_is_plausible()` returning `true`
 * unconditionally (the stub this file started against), or using the
 * chip's own default epoch as the floor instead of NODE_CLOCK_EPOCH_FLOOR
 * (which would make this exact reading pass as "plausible"). */
static void test_unset_rtc_year_2000_reading_is_reported_as_implausible(void)
{
    TEST_ASSERT_FALSE(node_clock_epoch_is_plausible(946684800U));
}

/* Triangulates the floor: exactly on it is plausible, one second below is
 * not. Mutation this kills: an off-by-one (`>` instead of `>=`), or a
 * hardcoded `false`. */
static void test_plausibility_floor_is_inclusive_of_2025_01_01(void)
{
    TEST_ASSERT_TRUE(node_clock_epoch_is_plausible(NODE_CLOCK_EPOCH_FLOOR));
    TEST_ASSERT_FALSE(node_clock_epoch_is_plausible(NODE_CLOCK_EPOCH_FLOOR - 1));
}

/* A second, unrelated real-world reading passes -- the discriminator is
 * the floor, not merely "is this exactly 946684800". Mutation this kills:
 * a plausibility check that only special-cases the one literal unset
 * value instead of a real floor comparison. */
static void test_a_real_2026_reading_is_plausible(void)
{
    TEST_ASSERT_TRUE(node_clock_epoch_is_plausible(1790274645U)); /* 2026-09-24T18:30:45Z */
}

/* ---- Wide-range round trip, cross-checked against an independent calendar ---- */

static bool reference_is_leap_year(int year)
{
    return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}

static const int REFERENCE_MONTH_DAYS[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

/* A plain year-by-year, month-by-month day count -- deliberately not the
 * era/day-of-era algebra pcf8523.c's own days_from_civil() uses, so the two
 * do not share a formula (and therefore not a shared bug) to cross-check
 * against. year >= 1970, 1 <= month <= 12, 1 <= day <= days in that month. */
static uint32_t reference_epoch(int year, int month, int day, int hour, int minute, int second)
{
    uint32_t days = 0;
    for (int y = 1970; y < year; y++) {
        days += reference_is_leap_year(y) ? 366U : 365U;
    }
    for (int m = 1; m < month; m++) {
        days += (uint32_t)REFERENCE_MONTH_DAYS[m - 1];
        if (m == 2 && reference_is_leap_year(year)) {
            days += 1U;
        }
    }
    days += (uint32_t)(day - 1);
    return days * 86400U + (uint32_t)hour * 3600U + (uint32_t)minute * 60U + (uint32_t)second;
}

/* Proves the reference model itself is correct before trusting it to grade
 * the sweep below: if reference_epoch() disagreed with the independently
 * `date`-sourced vectors, the sweep would only be checking one buggy
 * algorithm against another. */
static void test_reference_epoch_matches_the_independent_date_command_oracle(void)
{
    TEST_ASSERT_EQUAL_UINT32(946684800U, reference_epoch(2000, 1, 1, 0, 0, 0));
    TEST_ASSERT_EQUAL_UINT32(951868799U, reference_epoch(2000, 2, 29, 23, 59, 59));
    TEST_ASSERT_EQUAL_UINT32(1709251199U, reference_epoch(2024, 2, 29, 23, 59, 59));
    TEST_ASSERT_EQUAL_UINT32(1790274645U, reference_epoch(2026, 9, 24, 18, 30, 45));
    TEST_ASSERT_EQUAL_UINT32(4102444799U, reference_epoch(2099, 12, 31, 23, 59, 59));
}

/* Sweeps every month of a representative span of years -- common years,
 * every flavour of leap year (div-4, div-100-exception moot in-range since
 * 2000 is the only century year this chip can represent and it is also
 * div-400, but div-4 leap years like 2004/2024/2096 exercise the leap-day
 * path), the first/middle/last day of each month, and a handful of
 * distinct times of day. Mutation this kills: any month-length table
 * error, an off-by-one in day-of-year math, or a leap-day handled only for
 * one specific hardcoded year instead of generally. */
static void test_round_trip_across_a_wide_span_of_years_and_months(void)
{
    static const int YEARS[] = {2000, 2001, 2004, 2020, 2023, 2024, 2028, 2050, 2096, 2099};
    static const int HOURS[] = {0, 6, 12, 18, 23};

    for (size_t yi = 0; yi < sizeof(YEARS) / sizeof(YEARS[0]); yi++) {
        int year = YEARS[yi];
        for (int month = 1; month <= 12; month++) {
            int days_in_month = REFERENCE_MONTH_DAYS[month - 1];
            if (month == 2 && reference_is_leap_year(year)) {
                days_in_month += 1;
            }
            int sample_days[3] = {1, days_in_month / 2, days_in_month};
            for (int di = 0; di < 3; di++) {
                int day = sample_days[di];
                int hour = HOURS[(yi + (size_t)month + (size_t)di) % (sizeof(HOURS) / sizeof(HOURS[0]))];
                int minute = (month * 7 + day) % 60;
                int second = (year + month * 3 + day) % 60;

                uint32_t epoch = reference_epoch(year, month, day, hour, minute, second);

                pcf8523_regs_t regs;
                char msg[64];
                snprintf(msg, sizeof(msg), "%04d-%02d-%02d %02d:%02d:%02d", year, month, day, hour,
                        minute, second);
                TEST_ASSERT_TRUE_MESSAGE(pcf8523_epoch_to_regs(epoch, &regs), msg);
                TEST_ASSERT_EQUAL_UINT32_MESSAGE(epoch, pcf8523_regs_to_epoch(&regs), msg);
            }
        }
    }
}

/* ---- pcf8523_epoch_to_civil(): calendar decomposition for components/sd_record ---- */

/* Parses one of VECTORS[]'s own "YYYY-MM-DDTHH:MM:SSZ" strings into plain
 * integers -- the same literals already used above, re-read rather than
 * re-typed, so this test does not introduce a third set of hand-copied
 * numbers to keep in sync with the other two. */
static void parse_iso(const char *iso, int64_t *year, unsigned *month, unsigned *day, unsigned *hour,
                      unsigned *minute, unsigned *second)
{
    int y, mo, d, h, mi, s;
    int fields = sscanf(iso, "%4d-%2d-%2dT%2d:%2d:%2dZ", &y, &mo, &d, &h, &mi, &s);
    TEST_ASSERT_EQUAL_INT_MESSAGE(6, fields, iso);
    *year = y;
    *month = (unsigned)mo;
    *day = (unsigned)d;
    *hour = (unsigned)h;
    *minute = (unsigned)mi;
    *second = (unsigned)s;
}

/* Mutation this kills: swapping which civil_from_days() output lands in
 * which field (e.g. month and day transposed), or an off-by-one in the
 * hour/minute/second split from time-of-day. Cross-checked against the same
 * `date -u -d` derived vectors the BCD-register tests above already use, so
 * this is not a tautological check against pcf8523_epoch_to_civil()'s own
 * arithmetic. */
static void test_epoch_to_civil_matches_independent_reference_vectors(void)
{
    for (size_t i = 0; i < VECTOR_COUNT; i++) {
        int64_t expected_year;
        unsigned expected_month, expected_day, expected_hour, expected_minute, expected_second;
        parse_iso(VECTORS[i].iso, &expected_year, &expected_month, &expected_day, &expected_hour,
                  &expected_minute, &expected_second);

        pcf8523_civil_time_t civil;
        memset(&civil, 0xAA, sizeof(civil));
        pcf8523_epoch_to_civil(VECTORS[i].epoch, &civil);

        TEST_ASSERT_EQUAL_INT64_MESSAGE(expected_year, civil.year, VECTORS[i].iso);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(expected_month, civil.month, VECTORS[i].iso);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(expected_day, civil.day, VECTORS[i].iso);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(expected_hour, civil.hour, VECTORS[i].iso);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(expected_minute, civil.minute, VECTORS[i].iso);
        TEST_ASSERT_EQUAL_UINT_MESSAGE(expected_second, civil.second, VECTORS[i].iso);
    }
}

/* The whole reason this function exists separately from
 * pcf8523_epoch_to_regs()/pcf8523_regs_to_epoch(): epoch 0
 * (1970-01-01T00:00:00Z) and epoch 4294967295 (2106-02-07T06:28:15Z, the
 * largest value a uint32_t epoch can hold) both fall OUTSIDE
 * [2000-01-01T00:00:00Z, 2100-01-01T00:00:00Z) -- pcf8523_epoch_to_regs()
 * rejects both (see test_year_1999_is_outside_the_representable_range and
 * test_year_2100_is_outside_the_representable_range above). If
 * components/sd_record reused a BCD-bounded conversion for its ISO-8601
 * rendering, either value would be unrepresentable and it would have to
 * invent its own second date algorithm to cover them -- exactly what this
 * task's own instructions rule out. Mutation this kills: reintroducing the
 * PCF8523_MIN_EPOCH/PCF8523_MAX_EPOCH bound check into this function. */
static void test_epoch_to_civil_is_not_bounded_to_the_rtcs_representable_range(void)
{
    pcf8523_civil_time_t civil;

    pcf8523_epoch_to_civil(0U, &civil);
    TEST_ASSERT_EQUAL_INT64(1970, civil.year);
    TEST_ASSERT_EQUAL_UINT(1, civil.month);
    TEST_ASSERT_EQUAL_UINT(1, civil.day);
    TEST_ASSERT_EQUAL_UINT(0, civil.hour);
    TEST_ASSERT_EQUAL_UINT(0, civil.minute);
    TEST_ASSERT_EQUAL_UINT(0, civil.second);

    pcf8523_epoch_to_civil(4294967295U, &civil);
    TEST_ASSERT_EQUAL_INT64(2106, civil.year);
    TEST_ASSERT_EQUAL_UINT(2, civil.month);
    TEST_ASSERT_EQUAL_UINT(7, civil.day);
    TEST_ASSERT_EQUAL_UINT(6, civil.hour);
    TEST_ASSERT_EQUAL_UINT(28, civil.minute);
    TEST_ASSERT_EQUAL_UINT(15, civil.second);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_epoch_to_regs_matches_independent_reference_vectors);
    RUN_TEST(test_regs_to_epoch_matches_independent_reference_vectors);
    RUN_TEST(test_year_2100_is_outside_the_representable_range);
    RUN_TEST(test_year_1999_is_outside_the_representable_range);
    RUN_TEST(test_the_last_second_of_2099_is_representable);
    RUN_TEST(test_oscillator_stopped_reads_bit_7_of_seconds);
    RUN_TEST(test_epoch_to_regs_always_clears_the_os_flag);
    RUN_TEST(test_unset_rtc_year_2000_reading_is_reported_as_implausible);
    RUN_TEST(test_plausibility_floor_is_inclusive_of_2025_01_01);
    RUN_TEST(test_a_real_2026_reading_is_plausible);
    RUN_TEST(test_reference_epoch_matches_the_independent_date_command_oracle);
    RUN_TEST(test_round_trip_across_a_wide_span_of_years_and_months);
    RUN_TEST(test_epoch_to_civil_matches_independent_reference_vectors);
    RUN_TEST(test_epoch_to_civil_is_not_bounded_to_the_rtcs_representable_range);
    return UNITY_END();
}
