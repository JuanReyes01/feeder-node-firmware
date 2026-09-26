/* See sd_record.h for the contract this implements. */
#include "sd_record.h"

#include <stdio.h>

#include "pcf8523.h"

size_t sd_record_format_line(const uint8_t tag[SD_RECORD_TAG_BYTES], uint32_t epoch_utc,
                              bool clock_trusted, char *out, size_t out_len)
{
    /* Same construction as log_tag()'s hex rendering in apps/reader/main.c:
     * each %02X call's own NUL terminator is overwritten by the next
     * iteration's write, except the last one, which is what actually
     * terminates the string. */
    char hex[SD_RECORD_TAG_BYTES * 2 + 1];
    for (int i = 0; i < SD_RECORD_TAG_BYTES; i++) {
        snprintf(&hex[i * 2], 3, "%02X", tag[i]);
    }

    /* The one rule this whole file exists to enforce: an untrustworthy read
     * never carries a plausible-looking timestamp, whatever epoch the caller
     * happened to pass in -- rendered as an empty field, not as
     * "1970-01-01T00:00:00Z" (which epoch 0 would otherwise produce below).
     * See sd_record.h's own comment. */
    char timestamp[21]; /* "YYYY-MM-DDTHH:MM:SSZ" = 20 characters + NUL */
    if (clock_trusted) {
        pcf8523_civil_time_t civil;
        pcf8523_epoch_to_civil(epoch_utc, &civil);
        snprintf(timestamp, sizeof(timestamp), "%04lld-%02u-%02uT%02u:%02u:%02uZ",
                 (long long)civil.year, civil.month, civil.day, civil.hour, civil.minute,
                 civil.second);
    } else {
        timestamp[0] = '\0';
    }

    int n = snprintf(out, out_len, "%s,%s,%d\n", hex, timestamp, clock_trusted ? 1 : 0);

    if (n < 0 || (size_t)n >= out_len) {
        return 0;
    }
    return (size_t)n;
}
