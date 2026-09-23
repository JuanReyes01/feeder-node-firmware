/* The wire frame shared by both radio links.
 *
 * Defined once in docs/protocol/messages.md; this is its C implementation.
 * Plain C, no ESP-IDF, so it is tested on the host.
 *
 *   0    proto_ver
 *   1    msg_type
 *   2-3  node_id      (little endian)
 *   4-5  msg_id       (little endian)
 *   6    flags
 *   7    hops         reserved, 0 in v1
 *   8    payload_len
 *   9..  payload
 */
#ifndef LINK_FRAME_H
#define LINK_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LINK_PROTO_VER      1
#define LINK_HEADER_BYTES   9
#define LINK_PAYLOAD_MAX    200
#define LINK_FRAME_MAX      (LINK_HEADER_BYTES + LINK_PAYLOAD_MAX)

/* Trigger link, device 1 <-> device 2. */
#define LINK_MSG_FIRE           0xA0
#define LINK_MSG_FIRED          0xA1
#define LINK_MSG_FIRE_FAILED    0xA2
#define LINK_MSG_PING           0xA3
#define LINK_MSG_RELEASE_STATE  0xA4

#define LINK_FLAG_ACK_REQUIRED  0x01
#define LINK_FLAG_RETRANSMIT    0x02

#define LINK_BROADCAST_NODE_ID  0xFFFF

typedef struct {
    uint8_t  msg_type;
    uint16_t node_id;
    uint16_t msg_id;
    uint8_t  flags;
    uint8_t  hops;
    uint8_t  payload_len;
    const uint8_t *payload;
} link_frame_t;

/* Writes the frame into out, which must hold LINK_FRAME_MAX bytes. Returns the
 * number of bytes written, or 0 if the payload does not fit. */
size_t link_frame_encode(const link_frame_t *frame, uint8_t *out);

/* Reads a frame from a received buffer. The payload pointer aliases into buf,
 * so it lives exactly as long as buf does. Returns false for anything that is
 * not a well-formed v1 frame. */
bool link_frame_decode(const uint8_t *buf, size_t len, link_frame_t *out);

#endif /* LINK_FRAME_H */
