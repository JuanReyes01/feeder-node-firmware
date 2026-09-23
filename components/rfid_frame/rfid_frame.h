/* Frame parser for the RFID reader module.
 *
 * The module is never polled: it pushes a Modbus-style frame whenever it reads
 * a tag (the original firmware's rfid.cpp contains no write). A frame is
 *
 *     [device_id][0x03][byte_count][ ... data ... ][crc_lo][crc_hi]
 *
 * with a CRC16/MODBUS over everything before it. The data begins with the
 * 7-byte tag; the module observed on the bench sends twelve bytes, padding the
 * rest with zeros, so the count is read from the frame and never assumed.
 *
 * This file is plain C on purpose: no ESP-IDF, no hardware, so the parser runs
 * and is tested on the host.
 */
#ifndef RFID_FRAME_H
#define RFID_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RFID_TAG_BYTES 7

/* Longest frame we are willing to hold: header + tag + CRC, with room to spare
 * so a corrupt length byte cannot walk off the buffer. */
#define RFID_FRAME_MAX 20

/* Each reader module answers to an address. The original firmware's RFID_ID. */
#define RFID_DEFAULT_DEVICE_ID 3

typedef struct {
    uint8_t device_id;
    uint8_t buf[RFID_FRAME_MAX];
    uint8_t pos;      /* bytes held so far */
    uint8_t expected; /* total frame length, known once the count byte arrives */
} rfid_frame_parser_t;

void rfid_frame_init(rfid_frame_parser_t *parser, uint8_t device_id);

/* Drops whatever is half-assembled.
 *
 * Modbus RTU delimits frames by silence on the line, not by an end byte, so a
 * parser fed only bytes cannot tell a truncated frame from a longer one: it
 * keeps filling and swallows the start of whatever comes next. The UART layer
 * knows about the silence — it is what the driver's receive timeout reports —
 * and calls this on an idle gap. Without it the cost is one lost frame after a
 * truncation, and then the parser resynchronises on its own. */
void rfid_frame_reset(rfid_frame_parser_t *parser);

/* Feed one received byte. Returns true exactly once per valid frame, with the
 * seven tag bytes copied into tag_out. Noise, wrong addresses and bad CRCs are
 * dropped silently, and the parser resynchronises without losing a byte that
 * could start the next frame. */
bool rfid_frame_feed(rfid_frame_parser_t *parser, uint8_t byte,
                     uint8_t tag_out[RFID_TAG_BYTES]);

uint16_t rfid_crc16_modbus(const uint8_t *data, size_t len);

#endif /* RFID_FRAME_H */
