#include "cobs.h"

#include <string.h>

size_t cobs_encode(const uint8_t *data, size_t len, uint8_t *out, size_t out_cap)
{
    if (out_cap < 1) {
        return 0;
    }

    size_t out_len = 0;
    size_t code_index = 0;
    uint8_t code = 1;

    out[out_len++] = 0; /* placeholder for the first block's length code */

    for (size_t i = 0; i < len; i++) {
        if (data[i] != COBS_DELIMITER) {
            if (out_len >= out_cap) {
                return 0;
            }
            out[out_len++] = data[i];
            code++;
        } else {
            out[code_index] = code;
            code_index = out_len;
            if (out_len >= out_cap) {
                return 0;
            }
            out[out_len++] = 0; /* placeholder for the next block's length code */
            code = 1;
        }

        if (code == 0xFF) {
            out[code_index] = code;
            code_index = out_len;
            if (out_len >= out_cap) {
                return 0;
            }
            out[out_len++] = 0;
            code = 1;
        }
    }

    out[code_index] = code;
    return out_len;
}

bool cobs_decode(const uint8_t *data, size_t len, uint8_t *out, size_t out_cap, size_t *out_len)
{
    size_t i = 0;
    size_t o = 0;

    while (i < len) {
        uint8_t code = data[i];
        if (code == COBS_DELIMITER) {
            /* a length code of 0x00 cannot appear inside a COBS block */
            return false;
        }
        i++;

        size_t end = i + code - 1;
        if (end > len) {
            /* code claims more bytes than the block actually has left */
            return false;
        }

        size_t run = end - i;
        if (o + run > out_cap) {
            return false;
        }
        memcpy(&out[o], &data[i], run);
        o += run;
        i = end;

        if (code < 0xFF && i != len) {
            if (o >= out_cap) {
                return false;
            }
            out[o++] = COBS_DELIMITER;
        }
    }

    *out_len = o;
    return true;
}

void cobs_stream_init(cobs_stream_t *stream)
{
    stream->len = 0;
    stream->discarding = false;
    stream->decode_errors = 0;
}

bool cobs_stream_feed(cobs_stream_t *stream, uint8_t byte,
                      uint8_t *frame_out, size_t frame_out_cap, size_t *frame_len)
{
    if (byte == COBS_DELIMITER) {
        size_t block_len = stream->len;
        stream->len = 0;

        if (stream->discarding) {
            stream->discarding = false;
            return false;
        }
        if (block_len == 0) {
            return false; /* a bare delimiter: inter-frame padding, not an error */
        }
        if (cobs_decode(stream->buf, block_len, frame_out, frame_out_cap, frame_len)) {
            return true;
        }
        stream->decode_errors++;
        return false;
    }

    if (stream->discarding) {
        return false;
    }

    if (stream->len >= COBS_MAX_ENCODED_BLOCK_BYTES) {
        /* Grown past the maximum without a delimiter ever arriving: drop
         * it and resynchronise on whatever 0x00 comes next, the same as a
         * truncated block. */
        stream->decode_errors++;
        stream->len = 0;
        stream->discarding = true;
        return false;
    }

    stream->buf[stream->len++] = byte;
    return false;
}
