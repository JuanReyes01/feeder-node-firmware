/* See sd_record.h for the contract this implements. */
#include "sd_record.h"

#include <inttypes.h>
#include <stdio.h>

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
     * never carries a plausible epoch, whatever value the caller happened to
     * pass in. See sd_record.h's own comment. */
    uint32_t recorded_epoch = clock_trusted ? epoch_utc : 0U;

    int n = snprintf(out, out_len, "%s,%" PRIu32 ",%d\n", hex, recorded_epoch,
                      clock_trusted ? 1 : 0);

    if (n < 0 || (size_t)n >= out_len) {
        return 0;
    }
    return (size_t)n;
}
