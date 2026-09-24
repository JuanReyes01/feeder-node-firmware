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

/* 1 -> 2, no payload: forwards the station's DISARM downlink so the release
 * can actually stand the mechanism down -- see apps/reader/main.c's own
 * header comment for why DISARM must be real, not a local flag flip, now
 * that the release owns "armed". Releases the same way a FIRE does
 * (components/trap_cycle's trap_cycle_on_disarm()) but reports IDLE, never
 * FIRED, so it can never be read as a capture that did not happen.
 *
 * NOT YET in docs/protocol/messages.md's own trigger-link catalogue (0xA0-
 * 0xA4 there): that document was read-only for the change that added this
 * message. It only ever crosses this repo's own two boards -- the station
 * never sees it -- so nothing on the Python side needs to agree with this
 * value, but messages.md's own table should still gain this row before a
 * field build ships. */
#define LINK_MSG_DISARM         0xA5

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
