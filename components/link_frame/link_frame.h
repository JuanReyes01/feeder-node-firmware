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

/* 0xA0-0xA5 were the trigger link between a reader and a separate release
 * board (FIRE, FIRED, FIRE_FAILED, PING, RELEASE_STATE, DISARM), retired with
 * the release board in December 2026: the trap's servo is its own pin now
 * (apps/reader/main.c). The numbers stay unused.
 *
 * The gateway link (a trap, apps/gateway/main.c, and traps relaying for one
 * another) rides ESP-NOW on one channel, so no board needs to associate with
 * a Wi-Fi access point at all. See apps/gateway/main.c's own header comment
 * for the full shape and gateway_route.h for the node_id -> MAC table this
 * link exists to feed. A message type an app does not recognise is silently
 * not its to answer.
 *
 *   GATEWAY_HELLO / GATEWAY_PRESENT: the discovery pair -- a trap
 *   broadcasts GATEWAY_HELLO, and only a gateway ever answers with
 *   GATEWAY_PRESENT, empty payload (existence is the whole message).
 *
 *   STATION_UPLINK / STATION_DOWNLINK: the actual bridge traffic. The
 *   payload of either is an ENTIRE, untouched station-protocol
 *   link_frame_t, exactly as link_frame_encode() produced it (proto_ver
 *   through the payload) -- unparsed by the gateway in either direction,
 *   see apps/gateway/main.c's own header comment for why. This file's own
 *   LINK_PAYLOAD_MAX (200) must stay large enough to hold the worst-case
 *   inner frame (LINK_HEADER_BYTES + a station payload) as an opaque outer
 *   payload -- apps/gateway/main.c pins this with its own _Static_assert
 *   against components/station_proto's own STATION_READS_MAX_PAYLOAD_BYTES
 *   rather than trusting this comment to still be true after either
 *   budget changes.
 *
 * None of these ever reach the station: only the STATION_UPLINK payload a
 * trap sends and the STATION_DOWNLINK payload the gateway sends do, and
 * both are exactly the frames docs/protocol/messages.md's uplink/downlink
 * tables describe. */
#define LINK_MSG_GATEWAY_HELLO      0xA6
#define LINK_MSG_GATEWAY_PRESENT    0xA7
#define LINK_MSG_STATION_UPLINK     0xA8
#define LINK_MSG_STATION_DOWNLINK   0xA9
/* Added 2026-12-05, one-hop relaying (messages.md, LINK_REPORT): a trap that
 * reaches the gateway directly answers another trap's GATEWAY_HELLO with
 * this, empty payload, offering to carry its station traffic. The asker
 * takes a gateway's GATEWAY_PRESENT over any offer, and an offer only when no
 * gateway answered. STATION_UPLINK/_DOWNLINK then ride through the relay
 * unchanged except for `hops` (low nibble +1, in the link header and in the
 * inner station frame), and the relay sends them on with the ORIGINATING
 * trap's node_id in the link header, so the gateway learns that node_id ->
 * the relay's MAC and sends its downlinks there. A trap relays only while it
 * reaches the gateway itself: never more than one hop. */
#define LINK_MSG_RELAY_PRESENT      0xAA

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
