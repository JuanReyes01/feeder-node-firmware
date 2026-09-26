/* PCF8523 real-time clock: BCD register packing, and the plausibility rule
 * that tells an honestly-unset chip apart from one that has actually been
 * told the time.
 *
 * Pure arithmetic, no I2C, no ESP-IDF: this runs and is tested on the host,
 * the same shape as cobs/link_frame/rfid_frame. The I2C burst read/write
 * that moves these seven bytes to and from the real chip over SDA/SCL, and
 * the decision of what to do with the result (fill HEARTBEAT's clock
 * fields, apply an incoming TIME_SYNC), live in apps/reader/main.c -- see
 * its own comments for that half.
 *
 * The PCF8523 has no century register (unlike, say, a DS3231's month
 * register bit 7, which the station's own RTC happens to use --
 * design.md's S15). Its Years register is two BCD digits, 00-99, full
 * stop. Every conversion here therefore fixes the missing century at 2000
 * -- PCF8523_YEAR_BASE below -- which the chip's own power-up default
 * (2000-01-01T00:00:00Z, see node_clock_epoch_is_plausible()'s comment)
 * already implies is the intended reading anyway. This bounds what this
 * driver can represent to [2000-01-01T00:00:00Z, 2100-01-01T00:00:00Z).
 */
#ifndef PCF8523_H
#define PCF8523_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Registers 0x03-0x09 of the real chip, in that order -- the seven bytes
 * one burst I2C transaction moves. Every field is BCD-packed except the
 * flag bit and the raw weekday, documented per field below; encoding and
 * decoding a nibble by hand is exactly what this component exists to keep
 * out of the app. */
typedef struct {
    uint8_t seconds;  /* bit7: OS, oscillator-stopped flag; bits6:0 BCD 00-59 */
    uint8_t minutes;  /* bits6:0 BCD 00-59 */
    uint8_t hours;    /* bits5:0 BCD 00-23 -- this driver only ever writes 24-hour mode */
    uint8_t days;     /* bits5:0 BCD 01-31 */
    uint8_t weekdays; /* bits2:0, raw (not BCD): 0=Sunday .. 6=Saturday */
    uint8_t months;   /* bits4:0 BCD 01-12 */
    uint8_t years;    /* BCD 00-99 -- see PCF8523_YEAR_BASE's comment above */
} pcf8523_regs_t;

#define PCF8523_YEAR_BASE 2000

/* True when bit7 of the seconds register (OS, "oscillator stop") is set --
 * the chip's own hardware flag for "I lost power and my count is not
 * trustworthy". This is independent of, and checked before,
 * node_clock_epoch_is_plausible() below: a chip can have OS clear and
 * still read back 2000-01-01 (the backup cell held the oscillator running
 * through a reset that re-zeroed the counters), so neither check alone
 * covers both failure shapes -- the app checks both. */
bool pcf8523_oscillator_stopped(const pcf8523_regs_t *regs);

/* Encodes epoch (UTC seconds since 1970-01-01T00:00:00Z) into regs,
 * including clearing the seconds register's OS flag -- writing a real time
 * is precisely the act that clears it (the datasheet's own rule). Returns
 * false, leaving *regs untouched, when epoch falls outside
 * [2000-01-01T00:00:00Z, 2100-01-01T00:00:00Z): a two-digit BCD year
 * cannot represent anything before 2000 or at/after 2100. */
bool pcf8523_epoch_to_regs(uint32_t epoch, pcf8523_regs_t *regs);

/* Decodes regs back into a UTC epoch. Never fails: every byte the chip can
 * report -- each field's BCD nibbles independently 0-9, which is what the
 * chip always produces and what pcf8523_epoch_to_regs() always writes --
 * decodes to some epoch in [2000-01-01, 2100-01-01). Whether that epoch is
 * trustworthy is a separate question: see pcf8523_oscillator_stopped() and
 * node_clock_epoch_is_plausible(). */
uint32_t pcf8523_regs_to_epoch(const pcf8523_regs_t *regs);

/* The wire values for HEARTBEAT's clock_source (docs/protocol/messages.md:
 * "clock_source: 0 unset, 1 RTC" -- both pinned there; 2 is not). This
 * driver reserves 2 to mirror the station's own three-state ClockTrust
 * (unset/rtc/ntp -- feeder-field-station's
 * domain/clock_trust.py::ClockTrust), in case this node ever gains a
 * disciplined time source beyond its bare RTC. Unused by this firmware
 * today: there is no NTP on a trap in the field, so nothing ever produces
 * NODE_CLOCK_SOURCE_NTP_RESERVED. */
typedef enum {
    NODE_CLOCK_SOURCE_UNSET = 0,
    NODE_CLOCK_SOURCE_RTC = 1,
    NODE_CLOCK_SOURCE_NTP_RESERVED = 2,
} node_clock_source_t;

/* Ported from clock_trust.py's own floor, verbatim reasoning: "a time
 * before this software existed cannot be real, and 2000-01-01 [is] exactly
 * what an unset RTC reports" (that module's comment). The station fixes
 * its own floor at 2025-01-01T00:00:00Z (RELEASE_EPOCH_FLOOR, chosen "at
 * the start of the year this change shipped" and never moved with the
 * wall clock); this firmware uses the identical value so a node and the
 * station agree on what "plausible" means without either having to ask
 * the other. If clock_trust.py's floor ever moves, this one must move
 * with it. */
#define NODE_CLOCK_EPOCH_FLOOR 1735689600U /* 2025-01-01T00:00:00Z */

/* Calendar civil time decomposed from a UTC epoch: proleptic Gregorian
 * year/month/day plus time-of-day. Unlike pcf8523_regs_t, year here is a
 * plain calendar year (e.g. 2026) -- it carries none of the RTC's own BCD
 * packing or PCF8523_YEAR_BASE offset, because there is no chip register
 * behind it, just the calendar itself. */
typedef struct {
    int64_t year;    /* proleptic Gregorian, e.g. 2026 */
    unsigned month;  /* 1-12 */
    unsigned day;    /* 1-31 */
    unsigned hour;   /* 0-23 */
    unsigned minute; /* 0-59 */
    unsigned second; /* 0-59 */
} pcf8523_civil_time_t;

/* Decomposes epoch (UTC seconds since 1970-01-01T00:00:00Z) into calendar
 * civil time, reusing the same days_from_civil()/civil_from_days() pair
 * pcf8523_epoch_to_regs() and pcf8523_regs_to_epoch() already use for
 * exactly this arithmetic -- see this header's own top comment for why one
 * date algorithm beats two. Unlike those two functions, this is NOT bounded
 * to [2000-01-01T00:00:00Z, 2100-01-01T00:00:00Z): there is no two-digit
 * BCD year register to overflow here, so every epoch a uint32_t can hold
 * (1970-01-01T00:00:00Z through 2106-02-07T06:28:15Z) decodes to a real
 * calendar date. Added for components/sd_record, which renders epoch_utc as
 * ISO-8601 and must not duplicate this arithmetic to do it -- see that
 * component's own header comment. Never fails. */
void pcf8523_epoch_to_civil(uint32_t epoch, pcf8523_civil_time_t *civil);

/* Whether epoch is plausibly real rather than an unset PCF8523's own
 * hardware default -- the one rule this whole driver exists to get right.
 * An unset PCF8523 always reads back exactly 2000-01-01T00:00:00Z (epoch
 * 946684800), comfortably below this floor; this checks the floor rather
 * than that one specific value so a chip that failed some other way (a
 * corrupted read that still lands somewhere below 2025) is caught too. */
bool node_clock_epoch_is_plausible(uint32_t epoch);

#ifdef __cplusplus
}
#endif

#endif /* PCF8523_H */
