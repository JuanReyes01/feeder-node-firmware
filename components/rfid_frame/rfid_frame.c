#include "rfid_frame.h"

#include <string.h>

/* Modbus read-holding-registers, the only function the reader ever sends. */
#define RFID_FUNCTION 0x03

/* Address, function and count, then the CRC after the data. */
#define RFID_OVERHEAD 5

void rfid_frame_init(rfid_frame_parser_t *parser, uint8_t device_id)
{
    memset(parser, 0, sizeof(*parser));
    parser->device_id = device_id;
}

void rfid_frame_reset(rfid_frame_parser_t *parser)
{
    parser->pos = 0;
    parser->expected = 0;
}

uint16_t rfid_crc16_modbus(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

bool rfid_frame_feed(rfid_frame_parser_t *parser, uint8_t byte,
                     uint8_t tag_out[RFID_TAG_BYTES])
{
    /* The loop exists so a byte that fails one check can immediately be tried
     * as the start of the next frame. Dropping it instead would lose the first
     * byte of a frame that follows noise. */
    for (;;) {
        switch (parser->pos) {
        case 0:
            if (byte != parser->device_id) {
                return false;
            }
            parser->buf[0] = byte;
            parser->pos = 1;
            return false;

        case 1:
            if (byte != RFID_FUNCTION) {
                parser->pos = 0;
                continue;
            }
            parser->buf[1] = byte;
            parser->pos = 2;
            return false;

        case 2: {
            /* The module sends twelve data bytes, not seven: the tag first and
             * then padding. Accept any count that can hold a tag and still fit
             * the buffer, exactly as the original firmware did — narrowing this
             * to seven is what kept the bench silent for an afternoon. */
            uint16_t total = (uint16_t)byte + RFID_OVERHEAD;
            if (byte < RFID_TAG_BYTES || total > RFID_FRAME_MAX) {
                parser->pos = 0;
                continue;
            }
            parser->buf[2] = byte;
            parser->expected = (uint8_t)total;
            parser->pos = 3;
            return false;
        }

        default: {
            parser->buf[parser->pos++] = byte;
            if (parser->pos < parser->expected) {
                return false;
            }

            uint8_t len = parser->expected;
            uint16_t computed = rfid_crc16_modbus(parser->buf, (size_t)(len - 2));
            uint16_t received = (uint16_t)((uint16_t)parser->buf[len - 1] << 8) | parser->buf[len - 2];

            parser->pos = 0;
            parser->expected = 0;

            if (computed != received) {
                return false;
            }
            memcpy(tag_out, &parser->buf[3], RFID_TAG_BYTES);
            return true;
        }
        }
    }
}
