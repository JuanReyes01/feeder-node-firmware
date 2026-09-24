/* Node <-> station v1 protocol: uplink payloads, downlink payloads, and the
 * small state a node needs to answer both correctly.
 *
 * Defined once in docs/protocol/messages.md; this is the C half, built and
 * tested on the host like rfid_frame and cobs. It sits above link_frame.h:
 * this file only knows about payload bytes (what rides after the 9-byte
 * header), never the header itself -- link_frame_encode/decode own that, and
 * apps/reader/main.c is the only place the two meet.
 *
 * Only what P2's demo needs is here: HEARTBEAT and CAPTURED uplink, ARM and
 * DISARM downlink, and the armed/fired state that gates a capture. HELLO,
 * VISIT, FAULT, SET_TARGETS, GET_STATE, TIME_SYNC, GET_BACKLOG and ACK
 * handling are messages.md's job for a later slice, not this one.
 *
 * Every width below is pinned in messages.md's uplink/downlink tables, not
 * chosen here. The station's own decoders
 * (feeder_station.domain.payloads) are the specification: the test suite for
 * this component bakes in real bytes produced by running those decoders, the
 * same cross-implementation discipline components/cobs already used.
 */
#ifndef STATION_PROTO_H
#define STATION_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Uplink message types, messages.md "Uplink, node to station". */
#define STATION_MSG_HEARTBEAT 0x02
#define STATION_MSG_CAPTURED  0x04

/* Downlink message types, messages.md "Downlink, station to node". */
#define STATION_MSG_ARM    0x81
#define STATION_MSG_DISARM 0x82

#define STATION_TAG_BYTES 7

/* messages.md: "state: 0 idle, 1 armed, 2 fired, 3 fault" -- the same order
 * as the station's own TrapState (domain/traps.py), which is what makes a
 * byte this component writes land on the state the station's UI expects.
 * FAULT is declared for completeness (a byte this component must never
 * reject if it somehow saw one) but nothing in this slice ever produces it:
 * fault detection is a later piece. */
#define STATION_STATE_IDLE  0
#define STATION_STATE_ARMED 1
#define STATION_STATE_FIRED 2
#define STATION_STATE_FAULT 3

/* messages.md: "clock_source: 0 unset, 1 RTC". This node has no RTC wired
 * yet (the Adalogger FeatherWing's PCF8523 is on the hardware roadmap, not
 * read here), so every HEARTBEAT this slice sends reports UNSET. The station
 * renders that as a clock banner, which is the correct, honest read of a
 * node that genuinely does not know the time. */
#define STATION_CLOCK_UNSET 0
#define STATION_CLOCK_RTC   1

#define STATION_HEARTBEAT_PAYLOAD_BYTES 16
#define STATION_CAPTURED_PAYLOAD_BYTES  12
#define STATION_ARM_PAYLOAD_BYTES       4

/* ---- Uplink: HEARTBEAT (0x02) -------------------------------------------
 * Field order and widths, messages.md: state(1), battery_mv(2),
 * clock_epoch(4), clock_source(1), targets_version(2), reads_today(2),
 * last_read_epoch(4) = 16 bytes, little endian. */
typedef struct {
    uint8_t  state;             /* STATION_STATE_* */
    uint16_t battery_mv;        /* 0: no sensing hardware yet ("sin dato") */
    uint32_t clock_epoch;       /* 0 while clock_source is UNSET */
    uint8_t  clock_source;      /* STATION_CLOCK_* */
    uint16_t targets_version;   /* 0: SET_TARGETS is a later slice */
    uint16_t reads_today;
    uint32_t last_read_epoch;
} station_heartbeat_t;

/* Encodes a HEARTBEAT payload into out (which must hold at least
 * STATION_HEARTBEAT_PAYLOAD_BYTES bytes). Returns the number of bytes
 * written, or 0 if out_cap is too small -- link_frame_encode's own
 * "0 means it does not fit" convention, kept even though this payload's
 * size never varies, so a caller checking the return value once covers
 * every payload type in this file the same way. */
size_t station_encode_heartbeat(const station_heartbeat_t *hb, uint8_t *out, size_t out_cap);

/* ---- Uplink: CAPTURED (0x04) ---------------------------------------------
 * Field order and widths, messages.md: tag[7], epoch(4), state_after(1) =
 * 12 bytes, little endian.
 *
 * state_after is not assumed to be FIRED by the receiver -- the station
 * reads whatever this field says (payloads.py's decode_captured takes it at
 * face value, same as HEARTBEAT.state). The caller here is responsible for
 * passing the state the trap is genuinely in after the capture, which in
 * this slice is always STATION_STATE_FIRED: the fire path that sends
 * CAPTURED only runs once the servo command has actually been issued. */
typedef struct {
    uint8_t  tag[STATION_TAG_BYTES];
    uint32_t epoch;
    uint8_t  state_after; /* STATION_STATE_* */
} station_captured_t;

size_t station_encode_captured(const station_captured_t *cap, uint8_t *out, size_t out_cap);

/* ---- Downlink: ARM (0x81) / DISARM (0x82) --------------------------------
 * ARM's payload, messages.md: expires_epoch(4), little endian, "0 = until
 * disarmed". DISARM carries no payload at all ("--" in messages.md). */
typedef struct {
    uint32_t expires_epoch;
} station_arm_t;

/* Decodes an ARM payload. Returns false for anything that is not exactly
 * STATION_ARM_PAYLOAD_BYTES long -- the same "check the length before
 * reading a field" discipline payloads.py's _require_len applies, so a
 * short or padded downlink frame is refused rather than misread. */
bool station_decode_arm(const uint8_t *payload, size_t len, station_arm_t *out);

/* DISARM carries no payload; the only thing to validate is that none
 * arrived. Kept as its own function, rather than folded into the caller's
 * msg_type switch, so this length rule is host-tested like every other
 * payload rule in this file instead of living untested in apps/reader. */
bool station_decode_disarm(const uint8_t *payload, size_t len);

/* ---- Node state: the minimum this node needs to answer correctly --------
 * Three states in this slice -- idle, armed, fired -- because nothing here
 * detects a fault yet. Transitions:
 *
 *   init            -> IDLE
 *   arm()   while IDLE or ARMED  -> ARMED   (idempotent)
 *   arm()   while FIRED          -> FIRED   (unchanged: a fired trap needs a
 *                                             physical reset, not a command;
 *                                             re-arming it remotely is
 *                                             exactly open question #3 in
 *                                             messages.md, unresolved there)
 *   disarm() while ARMED         -> IDLE
 *   disarm() while IDLE or FIRED -> unchanged (nothing to disarm)
 *   mark_fired()                 -> FIRED, from any state
 *   reset() while FIRED          -> IDLE (see station_node_state_reset()
 *                                    below -- this is the answer to
 *                                    messages.md open question #3)
 *   reset() while IDLE or ARMED  -> unchanged
 *
 * is_armed() is what gates the fire path: apps/reader/main.c must not ask
 * the release to fire, and must not send CAPTURED, unless this returns
 * true. That gate is the entire point of this protocol slice. */
typedef struct {
    uint8_t state; /* STATION_STATE_* */
} station_node_state_t;

void station_node_state_init(station_node_state_t *st);
void station_node_state_arm(station_node_state_t *st);
void station_node_state_disarm(station_node_state_t *st);
void station_node_state_mark_fired(station_node_state_t *st);
bool station_node_state_is_armed(const station_node_state_t *st);

/* The physical reset: what a person does at the trap after removing the
 * animal, to bring a fired trap back into service. This is the one
 * transition out of FIRED, and it is deliberately not reachable any other
 * way -- arm() is a no-op while FIRED (see this file's header comment and
 * messages.md open question #3, now answered "yes, someone goes to the
 * trap physically"), so a fired trap can only ever leave that state
 * through this call, which apps/reader/main.c wires to a physical button,
 * never to a downlink message.
 *
 * Pressed while the trap is already IDLE: a no-op, the same "nothing to do"
 * answer disarm() gives while IDLE -- there is no fired state to clear.
 *
 * Pressed while the trap is ARMED: also a no-op, and this one is
 * deliberate rather than incidental. A button at the trap is physically
 * reachable while servicing it for reasons that have nothing to do with a
 * capture -- checking the mechanism, clearing brush, anything that could
 * bump it -- and an ARMED trap silently going back to IDLE from a stray
 * press is a *worse* failure than the one this button exists to fix: it
 * defeats the trap without anyone deciding to. Only DISARM (or another
 * physical, deliberate act) may leave ARMED; reset() only ever answers
 * "is this trap FIRED", never "is this trap ARMED". */
void station_node_state_reset(station_node_state_t *st);

/* ---- msg_id sequence -----------------------------------------------------
 * messages.md: "msg_id increments per sender, never reused" and "the station
 * dedups on it". One counter per node, since this firmware has exactly one
 * uplink sender. Starts at 1, not 0: 0 reads as "unset" everywhere else the
 * frame header uses small integers, and this avoids a real message ever
 * carrying the same value silence would. Wraps at 0xFFFF back to 0 like any
 * uint16_t; the dedup window (station keeps the last N pairs) never spans a
 * wraparound in practice, and messages.md does not reserve any value. */
typedef struct {
    uint16_t next_id;
} station_msg_id_seq_t;

void station_msg_id_seq_init(station_msg_id_seq_t *seq);
uint16_t station_msg_id_seq_next(station_msg_id_seq_t *seq);

#endif /* STATION_PROTO_H */
