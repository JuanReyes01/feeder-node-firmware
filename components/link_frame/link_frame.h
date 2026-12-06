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

/* The gateway link: a third role on the same channel as the trigger link
 * above (a STATION_LINK_GATEWAY reader, and apps/gateway/main.c), added for
 * the bench transport docs/protocol/messages.md's own two-link table
 * already names -- "ESP-NOW on the bench, LoRa in the field" -- so no board
 * needs to associate with a Wi-Fi access point at all. See
 * apps/gateway/main.c's own header comment for the full shape and
 * gateway_route.h for the node_id -> MAC table this link exists to feed.
 *
 * Four values, not two, and the split is the whole safety argument: a
 * gateway must never be mistaken for a release, and a release must never
 * be mistaken for a gateway -- a trap that thinks the gateway will fire its
 * net is the worst possible confusion this system has. ESP-NOW's broadcast
 * address delivers a GATEWAY_HELLO probe to every board on the channel
 * regardless of who it was meant for, release included -- the safety here
 * is the same one apps/release/main.c's own `default:` case (an unhandled
 * msg_type is logged and ignored, never answered) and apps/gateway/main.c's
 * own dispatch (which never implements a case for LINK_MSG_PING) already
 * give for free: a message type an app does not recognise is silently not
 * theirs to answer. Four distinct values keep that true in both directions
 * without needing to touch apps/release/main.c at all for this change.
 *
 *   GATEWAY_HELLO / GATEWAY_PRESENT: the discovery pair, same shape as
 *   PING/RELEASE_STATE above -- a STATION_LINK_GATEWAY reader broadcasts
 *   GATEWAY_HELLO the way discover_release() broadcasts PING, and only a
 *   gateway ever answers, with GATEWAY_PRESENT, empty payload (existence is
 *   the whole message, the way this link's own PING already carries none).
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
 * NOT YET in docs/protocol/messages.md's own trigger-link catalogue, for
 * the same reason LINK_MSG_DISARM above is not: that document was
 * read-only for this change. None of these four ever reach the station --
 * only apps/reader/main.c's STATION_UPLINK payload and
 * apps/gateway/main.c's STATION_DOWNLINK payload do, and both are already
 * exactly the frames messages.md's uplink/downlink tables describe -- but
 * messages.md's own trigger-link table should still gain these four rows
 * before a field build ships. */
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
