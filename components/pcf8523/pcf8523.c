/* See pcf8523.h for the contract this implements. */
#include "pcf8523.h"

/* Packs 0-99 into one BCD byte: tens in the high nibble, ones in the low
 * one. Every field this driver ever encodes (seconds, minutes, hours,
 * days, months, the two-digit year) fits this shape. */
static uint8_t bcd_encode(unsigned value)
{
    return (uint8_t)(((value / 10) << 4) | (value % 10));
}

/* Inverse of bcd_encode(). Masked by each call site to the field's real
 * bit width first (see pcf8523_regs_to_epoch()), so a reserved high bit
 * the chip leaves at 0 never perturbs the decoded value. */
static unsigned bcd_decode(uint8_t byte)
{
    return (unsigned)((byte >> 4) * 10 + (byte & 0x0F));
}

/* Howard Hinnant's "chrono-Compatible Low-Level Date Algorithms"
 * (public domain): days_from_civil()/civil_from_days() are a matched,
 * well-known-correct pair for the proleptic Gregorian calendar, including
 * the /100 and /400 leap-year exceptions and the era/day-of-era trick that
 * avoids negative-modulo pitfalls. Used here instead of a hand-rolled
 * year-by-year loop (which test_pcf8523.c's own reference_epoch() is, on
 * purpose -- an independent second implementation to cross-check this one
 * against, not the algorithm this file also uses). */
static int64_t days_from_civil(int64_t y, unsigned m, unsigned d)
{
    y -= (int64_t)(m <= 2);
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);                          /* [0, 399] */
    unsigned doy = (153 * (m + (m > 2 ? (unsigned)-3 : 9)) + 2) / 5 + d - 1; /* [0, 365] */
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;              /* [0, 146096] */
    return era * 146097 + (int64_t)doe - 719468;
}

static void civil_from_days(int64_t z, int64_t *y, unsigned *m, unsigned *d)
{
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    unsigned doe = (unsigned)(z - era * 146097);                                  /* [0, 146096] */
    unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;         /* [0, 399] */
    int64_t yy = (int64_t)yoe + era * 400;
    unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);                       /* [0, 365] */
    unsigned mp = (5 * doy + 2) / 153;                                            /* [0, 11] */
    *d = doy - (153 * mp + 2) / 5 + 1;                                            /* [1, 31] */
    *m = mp + (mp < 10 ? 3 : (unsigned)-9);                                       /* [1, 12] */
    *y = yy + (int64_t)(*m <= 2);
}

/* [2000-01-01T00:00:00Z, 2100-01-01T00:00:00Z) as epochs -- the exact
 * bound pcf8523_epoch_to_regs() enforces, computed the same way rather
 * than hand-typed twice. */
#define PCF8523_MIN_EPOCH 946684800U  /* 2000-01-01T00:00:00Z */
#define PCF8523_MAX_EPOCH 4102444800U /* 2100-01-01T00:00:00Z, exclusive */

bool pcf8523_oscillator_stopped(const pcf8523_regs_t *regs)
{
    return (regs->seconds & 0x80) != 0;
}

void pcf8523_epoch_to_civil(uint32_t epoch, pcf8523_civil_time_t *civil)
{
    uint32_t days = epoch / 86400U;
    uint32_t time_of_day = epoch % 86400U;

    civil_from_days((int64_t)days, &civil->year, &civil->month, &civil->day);

    civil->hour = time_of_day / 3600U;
    civil->minute = (time_of_day % 3600U) / 60U;
    civil->second = time_of_day % 60U;
}

bool pcf8523_epoch_to_regs(uint32_t epoch, pcf8523_regs_t *regs)
{
    if (epoch < PCF8523_MIN_EPOCH || epoch >= PCF8523_MAX_EPOCH) {
        return false;
    }

    /* Same days_from_civil()/civil_from_days() split pcf8523_epoch_to_civil()
     * uses -- one call here instead of a second copy of the days/
     * time-of-day arithmetic, now that both need it. */
    pcf8523_civil_time_t civil;
    pcf8523_epoch_to_civil(epoch, &civil);

    /* 1970-01-01 (epoch 0, whole days since epoch == 0) was a Thursday:
     * weekday 4 in the 0=Sunday..6=Saturday scheme messages.md and this chip
     * both use. epoch/86400 is never negative here (epoch is unsigned and
     * already floor-checked above), so a plain modulo is exact -- no
     * negative-remainder trap to dodge, unlike civil_from_days()'s own era
     * arithmetic. */
    unsigned weekday = (unsigned)(((epoch / 86400U) + 4U) % 7U);

    /* Bit7 (OS) cleared: writing a real time is precisely the act that
     * clears it (the datasheet's own rule) -- see pcf8523.h's comment. */
    regs->seconds = bcd_encode(civil.second);
    regs->minutes = bcd_encode(civil.minute);
    regs->hours = bcd_encode(civil.hour);
    regs->days = bcd_encode(civil.day);
    regs->weekdays = (uint8_t)weekday;
    regs->months = bcd_encode(civil.month);
    regs->years = bcd_encode((unsigned)(civil.year - PCF8523_YEAR_BASE));

    return true;
}

uint32_t pcf8523_regs_to_epoch(const pcf8523_regs_t *regs)
{
    unsigned second = bcd_decode(regs->seconds & 0x7F);
    unsigned minute = bcd_decode(regs->minutes & 0x7F);
    unsigned hour = bcd_decode(regs->hours & 0x3F);
    unsigned day = bcd_decode(regs->days & 0x3F);
    unsigned month = bcd_decode(regs->months & 0x1F);
    unsigned year = (unsigned)PCF8523_YEAR_BASE + bcd_decode(regs->years);

    int64_t days = days_from_civil((int64_t)year, month, day);
    uint32_t epoch = (uint32_t)days * 86400U + hour * 3600U + minute * 60U + second;
    return epoch;
}

bool node_clock_epoch_is_plausible(uint32_t epoch)
{
    return epoch >= NODE_CLOCK_EPOCH_FLOOR;
}
