/* Node <-> station v1 protocol: uplink payloads, downlink payloads, and the
 * small state a node needs to answer both correctly.
 *
 * Defined once in docs/protocol/messages.md; this is the C half, built and
 * tested on the host like rfid_frame and cobs. It sits above link_frame.h:
 * this file only knows about payload bytes (what rides after the 9-byte
 * header), never the header itself -- link_frame_encode/decode own that, and
 * apps/reader/main.c is the only place the two meet.
 *
 * HEARTBEAT, CAPTURED and HELLO uplink, ARM/DISARM/SET_TARGETS/TIME_SYNC
 * downlink, ACK decode, and the armed/fired state that gates a capture live
 * here. VISIT decode, GET_STATE and GET_BACKLOG are still messages.md's job
 * for a later slice, not this one. (FAULT's own encoder is here too -- see
 * station_encode_fault() below -- only its decode side is out of scope,
 * since this firmware only ever sends FAULT, never receives one. Likewise
 * ACK: this file only ever decodes one, to resolve HELLO's own ack-required
 * retry -- components/hello_announce -- it never encodes one, since this
 * firmware does not yet acknowledge anything it receives.)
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
#define STATION_MSG_HELLO     0x01
#define STATION_MSG_HEARTBEAT 0x02
#define STATION_MSG_CAPTURED  0x04
#define STATION_MSG_FAULT     0x05
#define STATION_MSG_READS     0x06
/* Added 2026-09-27 alongside GET_TARGETS (0x87) below: answers it, and is
 * also sent unsolicited right after a SET_TARGETS is fully applied -- see
 * station_encode_targets()'s own header comment further down. */
#define STATION_MSG_TARGETS   0x07
/* Added 2026-12-05: answers every CALIBRATE (0x89) and is also sent
 * unsolicited after each HELLO -- see the CALIBRATE section below. */
#define STATION_MSG_CALIBRATION 0x08
/* Added 2026-12-05: how this trap reaches the gateway (directly or through a
 * relay trap) and which traps it relays for -- see the LINK_REPORT section. */
#define STATION_MSG_LINK_REPORT 0x09

/* Downlink message types, messages.md "Downlink, station to node". */
#define STATION_MSG_ARM         0x81
#define STATION_MSG_DISARM      0x82
#define STATION_MSG_SET_TARGETS 0x83
#define STATION_MSG_TIME_SYNC   0x85
/* Added 2026-09-27: "--", empty payload, answered with TARGETS (0x07) -- the
 * same shape GET_STATE (0x84, still no node implementation) already uses.
 * See station_decode_get_targets() and station_encode_targets() further
 * down. */
#define STATION_MSG_GET_TARGETS 0x87
/* Added 2026-11-07: "--", empty payload, no answer. The operator answered
 * the capture in the app (Capturado / Sin colibri), so the trap forgets the
 * tag it last fired on and that bird can fire it again on its next visit,
 * instead of waiting out LOCAL_TRAP_SAME_TAG_HOLDOFF_MS. See
 * station_decode_resolve_capture(). */
#define STATION_MSG_RESOLVE_CAPTURE 0x88
/* Added 2026-12-05: latch calibration from the station, answered with
 * CALIBRATION (0x08). See the CALIBRATE section below. */
#define STATION_MSG_CALIBRATE 0x89
/* Added 2026-12-07: capture mode (fire on the list, or stay armed without
 * firing) and its automatic daily pause, answered by the next HEARTBEAT. See
 * the SET_CAPTURE section below. */
#define STATION_MSG_SET_CAPTURE 0x8A
/* Added 2026-12-07: the operator closes the trap from the app, answered by
 * CAPTURED with cause MANUAL or by FAULT CLOSE_NOT_ARMED. See the CLOSE_NOW
 * section below. */
#define STATION_MSG_CLOSE_NOW   0x8B

/* messages.md lists 0x7F ACK under BOTH the uplink and downlink catalogues,
 * identical payload shape either way: a node ACKs a downlink command it was
 * asked to (this firmware does not do that yet -- see this file's own
 * header comment), and the station ACKs an uplink frame that asked for one
 * (ack_required, link_frame.h's own LINK_FLAG_ACK_REQUIRED) -- the half this
 * file's own station_decode_ack() below exists for. */
#define STATION_MSG_ACK 0x7F

#define STATION_TAG_BYTES 7

/* messages.md: "state: 0 idle, 1 armed, 2 fired, 3 fault" -- the same order
 * as the station's own TrapState (domain/traps.py), which is what makes a
 * byte this component writes land on the state the station's UI expects.
 * FAULT was declared for completeness in P2, when nothing produced it yet;
 * this fix is the later piece that comment promised -- see
 * station_node_state_mark_fault() below. */
#define STATION_STATE_IDLE  0
#define STATION_STATE_ARMED 1
#define STATION_STATE_FIRED 2
#define STATION_STATE_FAULT 3

/* messages.md: "clock_source: 0 unset, 1 RTC" -- the two values that
 * document pins. Numerically identical to, and kept in sync by hand with,
 * components/pcf8523's NODE_CLOCK_SOURCE_UNSET/NODE_CLOCK_SOURCE_RTC: this
 * component only knows wire bytes and never touches I2C (see this file's
 * header comment), so it keeps its own copy of the two values messages.md
 * actually pins rather than including the RTC driver just for an enum.
 * apps/reader/main.c is the one place that reads the Adalogger's PCF8523
 * and reports whichever of these two the read was plausible enough to
 * justify -- see pcf8523.h's own node_clock_epoch_is_plausible(). */
#define STATION_CLOCK_UNSET 0
#define STATION_CLOCK_RTC   1

/* 19 since 2026-12-07 (flags and pause_at_utc_min appended); a station
 * still accepts the old 16. CAPTURED is 13 since the same date (cause
 * appended); the station still accepts the old 12. */
#define STATION_HEARTBEAT_PAYLOAD_BYTES 19
#define STATION_CAPTURED_PAYLOAD_BYTES  13
#define STATION_ARM_PAYLOAD_BYTES       4
#define STATION_HELLO_PAYLOAD_BYTES     8
#define STATION_ACK_PAYLOAD_BYTES       3

/* messages.md: "app (1, 0 reader / 1 trap)". Only apps/reader/main.c sends
 * HELLO, and it always owns the whole trap mechanism (STATION_APP_TRAP).
 * STATION_APP_READER was a reader paired with a separate release board,
 * retired with that board in December 2026; the value stays reserved. */
#define STATION_APP_READER 0
#define STATION_APP_TRAP   1

/* messages.md's FAULT row lists four examples for this node's own faults
 * ("reader silent, servo stalled, SD failure, clock unset") but, unlike
 * every width this file pins, does not number them: the station's own
 * decoder (domain/payloads.py::decode_fault) reads `code` as an opaque
 * byte it stores and never interprets. This ordering is this firmware's
 * own contract, in messages.md's own list order, until a later slice gives
 * the station a reason to read `code` and cross-validates it the way
 * HEARTBEAT/CAPTURED already are. RELEASE_UNREACHABLE is a fifth cause,
 * named in docs/design.md's device-1 state diagram ("Armed --> Fault:
 * reader silent · release unreachable") but absent from messages.md's own
 * list; appended after the four so a future numbering that adopts
 * messages.md's list unchanged only has to add a value, never renumber
 * one already sent by a fielded node. */
#define STATION_FAULT_READER_SILENT           0
#define STATION_FAULT_SERVO_STALLED           1
#define STATION_FAULT_SD_FAILURE              2
#define STATION_FAULT_CLOCK_UNSET             3
/* 4 was "the release board stopped answering", retired with that board in
 * December 2026: never sent now, kept so an old log still reads right. */
#define STATION_FAULT_RELEASE_UNREACHABLE     4
/* A sixth cause, added alongside this file's own ARM/DISARM rework: ARM can
 * no longer arm anything remotely (a person has to place the cord and press
 * the button at the trap -- see apps/reader/main.c's own header comment),
 * so an incoming ARM downlink is rejected rather than quietly actioned.
 * Silently dropping it was ruled out: the operator's command would then sit
 * "pending" on the station's page forever, with nothing ever explaining why
 * -- the same stale, unexplained state docs/pending.md already names as
 * this project's worst failure shape. FAULT is the only uplink this
 * firmware implements that reaches the operator at all, so it is reused
 * here to say "this did not happen, and here is why" -- not because a
 * device is broken. This is an honest use of an imperfect vocabulary: the
 * station's own ingest.py sets state=FAULT for any FAULT message
 * regardless of code, which is not quite the right label for "a command
 * was correctly refused", but it is a real, working signal instead of
 * silence, and feeder-field-station is out of scope for this firmware
 * change to improve further. */
#define STATION_FAULT_ARM_REQUIRES_PRESENCE   5

/* A seventh cause, added alongside components/target_list: a SET_TARGETS
 * generation whose own seq_total declares more parts than this node's
 * reassembly buffer can ever hold (TARGET_LIST_PART_TOO_LARGE,
 * components/target_list/target_list.h). Named here rather than silently
 * dropped for the same reason ARM_REQUIRES_PRESENCE exists: an operator's
 * edit that the node refuses must say so, not sit "pending" on the
 * station's page forever with nothing explaining why -- docs/pending.md's
 * own worst failure shape. Also not in messages.md's own four-example list,
 * for the same reason RELEASE_UNREACHABLE is not: appended after it so a
 * future numbering that adopts messages.md's list unchanged only has to add
 * a value, never renumber one already sent by a fielded node. */
#define STATION_FAULT_TARGET_LIST_TOO_LARGE   6

/* An eighth cause, added alongside a since-removed Wi-Fi station link
 * (apps/reader/main.c's STATION_LINK_WIFI build): the reader's own ESP-NOW
 * trigger link and that build's Wi-Fi station-link association shared one
 * radio, and ESP-NOW rides whatever channel the radio is currently on
 * (esp_now.h's own esp_now_peer_info_t::channel doc: "If the value is 0, use
 * the current channel"). Once the reader associated with an access point,
 * that channel became the AP's, not this node's to choose -- ESP-IDF's own
 * "Home Channel" rule (api-guides/wifi-driver/overview.rst) makes the
 * station's channel win outright. The release board never joined Wi-Fi, so
 * its own ESP-NOW radio sat wherever components/trigger_link explicitly
 * pinned it (TRIGGER_LINK_CHANNEL) and never moved again. If the AP was not
 * fixed to that same channel -- or changed to a different one later, which
 * WIFI_EVENT_HOME_CHANNEL_CHANGE reported but did not prevent -- the two
 * boards would end up transmitting ESP-NOW on different channels, and the
 * espnow docs are explicit that this is one of the ways a send silently
 * never arrives ("the channels of the devices are not the same"), not
 * something that returns an error either side can see on its own.
 *
 * The operator ruled Wi-Fi out entirely as this project's transport (an
 * ESP32 that associates with an AP has exactly this channel dragged away,
 * and the Fusagasugá site's Starlink network controls neither the channel
 * nor its stability) -- STATION_LINK_WIFI, its event handler, and the
 * runtime check that reported this fault are gone from apps/reader/main.c.
 * Nothing in this firmware sends this code today. Kept here, not
 * renumbered, so a fielded node's or the station's own decode table never
 * has to shift a value already on the wire around a removal. */
#define STATION_FAULT_TRIGGER_LINK_CHANNEL_MISMATCH 7

/* Reserved, no longer emitted (2026-09-27): used to mean an ARM whose
 * expires_epoch had already passed, refused rather than obeyed. Measured on
 * the bench 2026-09-27: an ARM issued at 10:26 was applied at 10:52 -- the
 * node was unreachable in between, the station kept retrying, and the trap
 * armed itself half an hour after the operator had walked away. That refusal
 * path is gone: ARM and DISARM are position commands now, not state
 * transitions this node may refuse, and a position command is always obeyed
 * -- see apps/reader/main.c's own header comment for why (this firmware
 * cannot observe where the arm physically is, so a state machine that
 * refuses a command from memory rather than measurement was inviting a bug,
 * not preventing one). local_trap_arm_expiry_verdict() and the switch that
 * called it are removed from apps/reader/main.c; expires_epoch is still
 * decoded off the wire (station_arm_t is unchanged) but nothing reads it
 * anymore. Not renumbered, same reasoning as
 * STATION_FAULT_TRIGGER_LINK_CHANNEL_MISMATCH (7) above: this is a value a
 * fielded node may already have sent, and reusing 8 for something else would
 * let an old FAULT in a log be misread as new. */
#define STATION_FAULT_ARM_EXPIRED             8

/* Reserved, no longer emitted (2026-09-27): used to mean an ARM with an
 * expiry the node could not judge, because its own clock was not trusted --
 * obeyed anyway, and reported so the gap was visible instead of silent. Went
 * away for the same reason STATION_FAULT_ARM_EXPIRED (8) did: there is no
 * expiry verdict left to be unable to judge, since ARM is no longer judged at
 * all. This code was also the only thing that made this node's unset clock
 * visible on the operator's page (it fired whenever clock_trusted was false,
 * which an unset RTC always is) -- that visibility is gone along with it, and
 * the clock itself is still unset and still needs fixing; see
 * apps/reader/main.c's own header comment. Not renumbered, same reasoning as
 * (7) and (8) above. */
#define STATION_FAULT_ARM_EXPIRY_UNVERIFIABLE 9

/* The board restarted while the servo was sweeping to armed (2026-11-06). Sent
 * once after the next boot, which then stays released instead of trying again:
 * an always-armed trap whose servo browns out the board would otherwise arm,
 * reset and arm forever, reading nothing. Almost always the servo's supply. */
#define STATION_FAULT_ARM_INTERRUPTED         10

/* A CLOSE_NOW the trap could not obey (2026-12-07): it was not ARMED --
 * released, still sweeping to armed, in calibration or not calibrated.
 * Nothing moved; detail says which. The station treats this as a refusal and
 * stops resending that close. */
#define STATION_FAULT_CLOSE_NOT_ARMED         11

/* ---- Uplink: HELLO (0x01) -------------------------------------------------
 * Field order and widths, messages.md: fw_version[3], app(1),
 * targets_version(2), boot_count(2) = 8 bytes, little endian -- pinned
 * against the station's own decoder (feeder_station.domain.payloads::
 * decode_hello), the same cross-implementation discipline every other
 * payload in this file already follows.
 *
 * This is docs/pending.md's own fix: msg_id restarts at 1 on every boot,
 * and the station dedups uplinks by (node_id, msg_id) -- so without
 * something that tells the station a restart happened, every frame after
 * one collides with an id already on file and is silently discarded as a
 * replay, while /health keeps reporting a healthy link. boot_count is that
 * something. Sending it is not enough on its own, though: see
 * components/hello_announce for the retry-until-acknowledged half this
 * message needs to actually be seen, and apps/reader/main.c for where
 * fw_version and boot_count are actually sourced (a git-derived string and
 * NVS respectively -- neither is available to this host-tested file, which
 * only ever turns an already-assembled struct into wire bytes). */
typedef struct {
    uint8_t  fw_version[3];
    uint8_t  app;              /* STATION_APP_* */
    uint16_t targets_version;
    uint16_t boot_count;
} station_hello_t;

size_t station_encode_hello(const station_hello_t *hello, uint8_t *out, size_t out_cap);

/* ---- Uplink: HEARTBEAT (0x02) -------------------------------------------
 * Field order and widths, messages.md: state(1), battery_mv(2),
 * clock_epoch(4), clock_source(1), targets_version(2), reads_today(2),
 * last_read_epoch(4), flags(1), pause_at_utc_min(2) = 19 bytes, little
 * endian. flags and pause_at_utc_min were appended 2026-12-07: flags bit 0
 * is "capturing" (fires on its list), pause_at_utc_min the UTC minute of the
 * day the trap pauses itself at, STATION_PAUSE_AT_NONE for never. */
#define STATION_HEARTBEAT_FLAG_CAPTURING 0x01
/* What the trap is doing that `state` (idle/armed/fired/fault) cannot say,
 * same 2026-12-07 byte. The station showed "idle, press Arm" for up to ~12 s
 * while a trap was already arming itself after a calibration (3 s wait,
 * 1 deg / 50 ms sweep, then up to a 5 s heartbeat period): these say so.
 *   ARMING      sweeping to armed, or about to start on its own
 *   CALIBRATING in calibration from the station: released, will not arm
 *   MAINTENANCE released by DISARM: will not arm until an ARM arrives */
#define STATION_HEARTBEAT_FLAG_ARMING      0x02
#define STATION_HEARTBEAT_FLAG_CALIBRATING 0x04
#define STATION_HEARTBEAT_FLAG_MAINTENANCE 0x08

typedef struct {
    uint8_t  state;             /* STATION_STATE_* */
    uint16_t battery_mv;        /* 0: no sensing hardware yet ("sin dato") */
    uint32_t clock_epoch;       /* 0 while clock_source is UNSET */
    uint8_t  clock_source;      /* STATION_CLOCK_* */
    uint16_t targets_version;   /* 0: SET_TARGETS is a later slice */
    uint16_t reads_today;
    uint32_t last_read_epoch;
    uint8_t  flags;             /* STATION_HEARTBEAT_FLAG_* */
    uint16_t pause_at_utc_min;  /* 0-1439, or STATION_PAUSE_AT_NONE */
} station_heartbeat_t;

/* Encodes a HEARTBEAT payload into out (which must hold at least
 * STATION_HEARTBEAT_PAYLOAD_BYTES bytes). Returns the number of bytes
 * written, or 0 if out_cap is too small -- link_frame_encode's own
 * "0 means it does not fit" convention, kept even though this payload's
 * size never varies, so a caller checking the return value once covers
 * every payload type in this file the same way. */
size_t station_encode_heartbeat(const station_heartbeat_t *hb, uint8_t *out, size_t out_cap);

/* ---- Uplink: CAPTURED (0x04) ---------------------------------------------
 * Field order and widths, messages.md: tag[7], epoch(4), state_after(1),
 * cause(1) = 13 bytes, little endian. cause was appended 2026-12-07: why
 * the trap released (its list, or the operator's CLOSE_NOW). A manual close
 * with no tag read in the last few seconds sends an all-zero tag.
 *
 * state_after is not assumed to be FIRED by the receiver -- the station
 * reads whatever this field says (payloads.py's decode_captured takes it at
 * face value, same as HEARTBEAT.state). The caller here is responsible for
 * passing the state the trap is genuinely in after the capture, which in
 * this slice is always STATION_STATE_FIRED: the fire path that sends
 * CAPTURED only runs once the servo command has actually been issued. */
#define STATION_CAUSE_TARGET_LIST 0
#define STATION_CAUSE_MANUAL      1

typedef struct {
    uint8_t  tag[STATION_TAG_BYTES];
    uint32_t epoch;
    uint8_t  state_after; /* STATION_STATE_* */
    uint8_t  cause;       /* STATION_CAUSE_* */
} station_captured_t;

size_t station_encode_captured(const station_captured_t *cap, uint8_t *out, size_t out_cap);

/* ---- Uplink: FAULT (0x05) -------------------------------------------------
 * Field order, messages.md: code(1), detail(remainder of payload) -- the
 * only variable-length uplink payload in this file. No separate length
 * prefix is needed: the frame header's own payload_len already bounds the
 * whole payload, the same reasoning the station's decode_fault comment
 * gives for reading detail the same way.
 *
 * detail is honest extra context for a node's own log or a later export --
 * as of this fix, the station's live page does not render it: ingest.py's
 * `_apply_to_registry` calls `registry.fault(event.node_id, at=at)` with
 * neither code nor detail, and `Registry.fault()` only ever sets
 * `state = TrapState.FAULT` from the message *type*. Sending them anyway
 * costs nothing, is what messages.md's frame actually carries, and is
 * there the day something on the station side does read it. */
typedef struct {
    uint8_t        code;       /* STATION_FAULT_* */
    const uint8_t *detail;     /* may be NULL only when detail_len is 0 */
    uint8_t        detail_len;
} station_fault_t;

/* Encodes a FAULT payload into out. Returns 1 + fault->detail_len, or 0 if
 * out_cap is too small or detail_len is nonzero with detail == NULL -- the
 * same "0 means it does not fit" convention as every other encoder here,
 * extended to cover the one way this particular struct can be internally
 * inconsistent that a fixed-size payload never could. */
size_t station_encode_fault(const station_fault_t *fault, uint8_t *out, size_t out_cap);

/* ---- Uplink: READS (0x06) -------------------------------------------------
 * Field order, messages.md: count(1), clock_trusted(1), then count x
 * [tag[7], epoch(4)] -- a batch of individual reads, every one keeping its
 * own tag and its own epoch. messages.md's own note on this message has the
 * full argument for why this is a batch rather than one frame per read (a
 * 9-byte link_frame header would otherwise be spent on 11 bytes of content),
 * and for why batching stops at the wire: nothing here is collapsed into a
 * visit the way docs/design.md 3.2 briefly tried and then reversed --
 * "the node no longer collapses anything ... computing visits from them
 * belongs to the analysis application."
 *
 * The batching decision itself -- when a batch is open, when it is full,
 * when the flush timer or a clock_trusted change closes it -- is NOT this
 * file's job: this component only ever turns an already-decided batch into
 * wire bytes, the same split link_frame_encode() keeps from every payload
 * encoder in this file. That decision lives in components/reads_batch,
 * host-tested on its own, exactly as messages.md's flush rule ("17 reads or
 * 3 seconds, whichever comes first, and also whenever clock_trusted would
 * change mid-batch") describes it. apps/reader/main.c is the only place
 * that owns a reads_batch_t and calls both that component and this encoder.
 *
 * clock_trusted is one byte for the whole batch, not a bit per read --
 * messages.md's own reasoning: "the clock cannot change state inside a
 * window the node flushes on" (reads_batch.h enforces that by flushing
 * whenever it would), and the flag has to exist at all because epoch = 0 is
 * ambiguous in a binary payload -- it is also a real midnight in 1970, and
 * unlike components/sd_record's per-row empty-timestamp answer, there is no
 * "leave this field blank" option in a fixed-width binary payload. Trust is
 * never inferred from any entry's epoch value here, on either side -- see
 * test_reads_untrusted_batch_keeps_the_epoch_and_marks_trust_zero. */
#define STATION_READS_TAG_BYTES     STATION_TAG_BYTES
#define STATION_READS_ENTRY_BYTES   (STATION_READS_TAG_BYTES + 4) /* tag[7] + epoch(4) = 11 */
#define STATION_READS_HEADER_BYTES  2                             /* count(1) + clock_trusted(1) */
/* messages.md's flush rule never opens an 18th slot (reads_batch.h's own
 * READS_BATCH_MAX_READS): 17 is where the count-based flush fires, not an
 * arbitrary round number. This is also, independently, the largest count a
 * one-byte length prefix and a 200-byte frame payload both agree on --
 * 2 + 17*11 = 189, comfortably under messages.md's own "payload_len <= 200"
 * -- so a batch this component is ever asked to encode always fits. */
#define STATION_READS_MAX_COUNT        17
#define STATION_READS_MAX_PAYLOAD_BYTES \
    (STATION_READS_HEADER_BYTES + STATION_READS_MAX_COUNT * STATION_READS_ENTRY_BYTES)

typedef struct {
    uint8_t  tag[STATION_READS_TAG_BYTES];
    uint32_t epoch;
} station_read_t;

typedef struct {
    uint8_t               count;         /* 1..STATION_READS_MAX_COUNT */
    bool                  clock_trusted; /* one byte for the whole batch, see above */
    const station_read_t *reads;         /* count entries, in read order; must be
                                           * non-NULL whenever count != 0 */
} station_reads_t;

/* Encodes a READS payload into out. Returns the number of bytes written --
 * STATION_READS_HEADER_BYTES + count * STATION_READS_ENTRY_BYTES -- or 0 if
 * count is 0, count exceeds STATION_READS_MAX_COUNT, reads is NULL while
 * count != 0, or out_cap is too small: the same "0 means it does not fit or
 * is not well-formed" convention station_encode_fault() already uses for
 * the one other variable-shaped payload in this file. A batch of count == 0
 * is refused rather than emitted as a valid empty frame -- reads_batch.h's
 * own flush rules never produce one (every flush fires while at least one
 * read is pending), so there is no legitimate call site for it, and an
 * empty READS frame would need count == 0 to mean something as a message no
 * flush rule here can ever actually build.
 *
 * Caller-owned, no malloc: `reads` is only ever read here, in the order
 * given, once. */
size_t station_encode_reads(const station_reads_t *batch, uint8_t *out, size_t out_cap);

/* ---- Downlink: ARM (0x81) / DISARM (0x82) --------------------------------
 * ARM's payload, messages.md: expires_epoch(4), little endian, "0 = until
 * disarmed". DISARM carries no payload at all ("--" in messages.md).
 *
 * expires_epoch is decoded here but ignored by this node as of 2026-09-27:
 * ARM is a position command, not a state transition this node may refuse,
 * and a position command is always obeyed -- see apps/reader/main.c's own
 * header comment. This node used to judge expires_epoch against its own
 * clock (local_trap_arm_expiry_verdict(), components/local_trap, removed)
 * and could refuse a stale ARM or obey-and-flag one it could not judge; see
 * STATION_FAULT_ARM_EXPIRED (8) and STATION_FAULT_ARM_EXPIRY_UNVERIFIABLE
 * (9)'s own comments above for why those codes stay reserved rather than
 * disappearing. The field itself is unchanged on the wire only because the
 * station still sends it -- nothing here reads it anymore. */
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

/* ---- Downlink: SET_TARGETS (0x83) -----------------------------------------
 * Field order, messages.md: targets_version(2), seq(2), seq_total(2),
 * count(1), then count x tag[7] -- 7-byte header, little endian throughout,
 * matching the station's own encoder (feeder_station.domain.payloads::
 * encode_set_targets). The reassembly this message exists for --
 * accumulating parts across seq/seq_total, deciding when a generation is
 * complete, holding the result across a reboot -- is NOT this file's job:
 * that lives in components/target_list, host-tested on its own, the same
 * split this file already draws for READS against components/reads_batch.
 * This function only ever turns one part's wire bytes into a checked
 * struct. */
#define STATION_SET_TARGETS_HEADER_BYTES 7

typedef struct {
    uint16_t       targets_version;
    uint16_t       seq;
    uint16_t       seq_total;
    uint8_t        count;
    const uint8_t *tags; /* count * STATION_TAG_BYTES bytes, pointing directly
                           * into payload -- not copied, the same zero-copy
                           * convention station_encode_reads()'s own `reads`
                           * parameter uses in the other direction. NULL when
                           * count == 0 (a legitimate, deliberately empty
                           * part -- see components/target_list's own header
                           * comment on why count == 0 is a real instruction,
                           * not an error). */
} station_set_targets_t;

/* Decodes one SET_TARGETS part. Returns false for anything shorter than
 * STATION_SET_TARGETS_HEADER_BYTES, or whose length does not exactly match
 * STATION_SET_TARGETS_HEADER_BYTES + count * STATION_TAG_BYTES for the
 * count it declares -- the same "check the length before trusting a field"
 * discipline station_decode_arm() already applies, which is also what keeps
 * count bounded to what a single 200-byte frame can actually carry (27,
 * messages.md's own arithmetic) without this function needing its own
 * separate upper-bound check: a count high enough to need more bytes than
 * link_frame's own payload_len <= 200 ceiling allows can never produce a
 * length that matches. */
bool station_decode_set_targets(const uint8_t *payload, size_t len, station_set_targets_t *out);

/* ---- Downlink: GET_TARGETS (0x87) -----------------------------------------
 * Payload, messages.md: "--", empty -- the same shape GET_STATE already uses
 * ("ask, and read the answer's own message"). Decoded the same way
 * station_decode_disarm() decodes DISARM's own empty payload: there is
 * nothing here to be wrong except a frame that claims payload bytes it
 * should not have. Kept as its own function for the same reason
 * station_decode_disarm() is: host-tested here, rather than an inline length
 * check living untested in apps/reader. */
bool station_decode_get_targets(const uint8_t *payload, size_t len);

/* ---- Downlink: RESOLVE_CAPTURE (0x88) -------------------------------------
 * Payload "--", empty, and nothing answers it: the station sends it twice
 * and a repeat only clears the same memory again. Decoded like GET_TARGETS:
 * the only way to be wrong is a frame claiming payload bytes. */
bool station_decode_resolve_capture(const uint8_t *payload, size_t len);

/* ---- Uplink: TARGETS (0x07) -----------------------------------------------
 * Field order, messages.md: identical to SET_TARGETS's own -- targets_version
 * (2), seq(2), seq_total(2), count(1), then count x tag[7] -- deliberately
 * reusing station_set_targets_t as this function's own input struct too,
 * rather than declaring a second, byte-for-byte identical type: messages.md's
 * own words for this pair, "the firmware... gains an encoder and a chunker
 * for a shape it already decodes". Answered to a GET_TARGETS, and also sent
 * unsolicited right after a SET_TARGETS generation completes
 * (TARGET_LIST_PART_COMPLETED, components/target_list) -- apps/reader/main.c
 * is the only caller either way.
 *
 * The split of a stored list into seq/seq_total frames is NOT this file's
 * job: that lives in components/target_list (target_list_build_reply_frame()),
 * the same split this file already draws for SET_TARGETS reassembly and for
 * READS batching. This function only ever turns one already-decided chunk's
 * checked struct into wire bytes -- the exact mirror of
 * station_decode_set_targets() above. */

/* Encodes one TARGETS payload into out. Returns
 * STATION_SET_TARGETS_HEADER_BYTES + part->count * STATION_TAG_BYTES, or 0 if
 * out_cap is too small or part->count is nonzero with part->tags == NULL --
 * the same "0 means it does not fit or is not well-formed" convention every
 * other encoder in this file uses. Unlike station_encode_reads(), count == 0
 * is never refused here: it is a legitimate, well-formed answer (see
 * components/target_list's own header comment on why count == 0 is a real
 * instruction, not an error, extended by target_list_build_reply_frame()'s
 * own comment to "a real answer", not an error, on the way out too). */
size_t station_encode_targets(const station_set_targets_t *part, uint8_t *out, size_t out_cap);

/* ---- Downlink: TIME_SYNC (0x85) ------------------------------------------
 * Payload, messages.md: epoch(4), little endian -- byte-for-byte the same
 * shape as ARM's expires_epoch, and decoded the same way. What the app does
 * with epoch (write it to the PCF8523 via components/pcf8523) is outside
 * this component: this file only ever turns wire bytes into a checked
 * struct, never touches I2C. */
#define STATION_TIME_SYNC_PAYLOAD_BYTES 4

typedef struct {
    uint32_t epoch;
} station_time_sync_t;

/* Decodes a TIME_SYNC payload. Returns false for anything that is not
 * exactly STATION_TIME_SYNC_PAYLOAD_BYTES long, the same discipline
 * station_decode_arm() applies to its own four-byte payload. */
bool station_decode_time_sync(const uint8_t *payload, size_t len, station_time_sync_t *out);

/* ---- Downlink: SET_CAPTURE (0x8A) -----------------------------------------
 * Added 2026-12-07 (messages.md): capture (1), pause_at_utc_min (2), little
 * endian. capture is STATION_CAPTURE_PAUSE (stay armed, never fire on the
 * list), STATION_CAPTURE_ON (fire on the list) or STATION_CAPTURE_KEEP
 * (change only the schedule). pause_at_utc_min is the UTC minute of the day
 * at which the trap pauses itself, once a day, or STATION_PAUSE_AT_NONE.
 * Nothing answers it but the next HEARTBEAT, which the trap sends at once.
 *
 * Only the length is checked here: whether the values mean anything is
 * components/capture_mode's call (capture_mode_apply()), host-tested on its
 * own, the same split SET_TARGETS keeps with components/target_list. */
#define STATION_SET_CAPTURE_PAYLOAD_BYTES 3

#define STATION_CAPTURE_PAUSE 0
#define STATION_CAPTURE_ON    1
#define STATION_CAPTURE_KEEP  0xFF
#define STATION_PAUSE_AT_NONE 0xFFFF

typedef struct {
    uint8_t  capture;          /* STATION_CAPTURE_* */
    uint16_t pause_at_utc_min; /* 0-1439, or STATION_PAUSE_AT_NONE */
} station_set_capture_t;

bool station_decode_set_capture(const uint8_t *payload, size_t len, station_set_capture_t *out);

/* ---- Downlink: CLOSE_NOW (0x8B) -------------------------------------------
 * Added 2026-12-07 (messages.md): close_id (2), little endian, never 0. The
 * trap releases once per close_id and answers with CAPTURED, cause MANUAL,
 * carrying the tag read in the last few seconds (all zeros if none); a
 * resend of the same close_id only repeats that CAPTURED. Refused with
 * FAULT STATION_FAULT_CLOSE_NOT_ARMED when the trap is not armed. */
#define STATION_CLOSE_NOW_PAYLOAD_BYTES 2

typedef struct {
    uint16_t close_id;
} station_close_now_t;

/* Returns false for anything that is not exactly
 * STATION_CLOSE_NOW_PAYLOAD_BYTES long, and for close_id 0. */
bool station_decode_close_now(const uint8_t *payload, size_t len, station_close_now_t *out);

/* ---- Downlink: CALIBRATE (0x89) / uplink: CALIBRATION (0x08) -------------
 * Added 2026-12-05 (messages.md): the station calibrates a trap's latch over
 * the radio, the same jog-and-save [env:calibrate] does over USB, which stays
 * as the fallback.
 *
 * CALIBRATE: action (1), angle (1), released (1), armed (1). MOVE reads
 * `angle`, SAVE reads `released`/`armed`; the other actions send 0 there and
 * the node ignores them. MOVE carries an absolute angle, so a resent MOVE
 * never moves the servo any further than the first one did.
 *
 * CALIBRATION: answers_msg_id (2), action (1), result (1), calibrating (1),
 * angle (1), released (1), armed (1). answers_msg_id is the msg_id of the
 * CALIBRATE it answers, so the station can match a reply to the request it
 * sent; 0 with action STATION_CALIBRATION_UNSOLICITED when nothing asked.
 * `angle` is the last angle commanded in calibration (STATION_CALIBRATION_
 * NONE before the first MOVE); released/armed are the angles saved on the
 * trap, STATION_CALIBRATION_NONE while it has none. */
#define STATION_CALIBRATE_PAYLOAD_BYTES   4
#define STATION_CALIBRATION_PAYLOAD_BYTES 8

#define STATION_CALIBRATE_REPORT 0 /* only answer */
#define STATION_CALIBRATE_START  1 /* enter calibration: releases, never arms or fires */
#define STATION_CALIBRATE_MOVE   2 /* drive the servo to `angle` (enters calibration too) */
#define STATION_CALIBRATE_SAVE   3 /* store released/armed in NVS */
#define STATION_CALIBRATE_END    4 /* leave calibration */

#define STATION_CALIBRATION_UNSOLICITED 0xFF /* `action` of a report nothing asked for */
#define STATION_CALIBRATION_NONE        0xFF /* no angle */

#define STATION_CALIBRATION_OK             0
#define STATION_CALIBRATION_BAD_ANGLE      1 /* outside 0-180 */
#define STATION_CALIBRATION_BAD_GEOMETRY   2 /* released and armed too close */
#define STATION_CALIBRATION_SAVE_FAILED    3 /* NVS refused the write */
#define STATION_CALIBRATION_UNKNOWN_ACTION 4

typedef struct {
    uint8_t action; /* STATION_CALIBRATE_* */
    uint8_t angle;
    uint8_t released;
    uint8_t armed;
} station_calibrate_t;

/* Decodes a CALIBRATE payload. Returns false for anything that is not
 * exactly STATION_CALIBRATE_PAYLOAD_BYTES long. An action this firmware does
 * not know still decodes: the node answers it with
 * STATION_CALIBRATION_UNKNOWN_ACTION rather than leaving the station waiting. */
bool station_decode_calibrate(const uint8_t *payload, size_t len, station_calibrate_t *out);

typedef struct {
    uint16_t answers_msg_id;
    uint8_t  action;      /* STATION_CALIBRATE_* or STATION_CALIBRATION_UNSOLICITED */
    uint8_t  result;      /* STATION_CALIBRATION_OK or a refusal */
    uint8_t  calibrating; /* 1 while in calibration */
    uint8_t  angle;
    uint8_t  released;
    uint8_t  armed;
} station_calibration_t;

/* Encodes a CALIBRATION payload. Returns STATION_CALIBRATION_PAYLOAD_BYTES,
 * or 0 if out_cap is too small. */
size_t station_encode_calibration(const station_calibration_t *report, uint8_t *out,
                                  size_t out_cap);

/* ---- Uplink: LINK_REPORT (0x09) -------------------------------------------
 * Added 2026-12-05 (messages.md): one-hop relaying. A trap that cannot reach
 * the gateway sends through a trap that can; this says, every
 * STATION_LINK_REPORT_PERIOD and at once on every change, which way this
 * trap goes and who it carries.
 *
 * reason (1), via_relay (1), parent (2), parent_rssi (1), child_count (1),
 * then child_count x [node_id (2), rssi (1), frames (2)]. parent is the
 * relay's node_id, 0 for the gateway itself. RSSI is dBm as a signed byte,
 * 0 when unknown: parent_rssi is the last frame heard from the parent, a
 * child's rssi the last frame heard from that child. frames counts what was
 * relayed for that child since the previous report. */
#define STATION_LINK_PERIODIC 0
#define STATION_LINK_CHANGED  1

#define STATION_LINK_REPORT_MAX_CHILDREN 8
#define STATION_LINK_REPORT_HEADER_BYTES 6
#define STATION_LINK_REPORT_CHILD_BYTES  5

typedef struct {
    uint16_t node_id;
    int8_t   rssi;
    uint16_t frames;
} station_link_child_t;

typedef struct {
    uint8_t              reason;    /* STATION_LINK_PERIODIC / _CHANGED */
    uint8_t              via_relay; /* 1 when parent is a relay trap */
    uint16_t             parent;    /* the relay's node_id, 0 for the gateway */
    int8_t               parent_rssi;
    uint8_t              child_count;
    station_link_child_t children[STATION_LINK_REPORT_MAX_CHILDREN];
} station_link_report_t;

/* Encodes a LINK_REPORT payload. Returns its length, or 0 when child_count
 * exceeds STATION_LINK_REPORT_MAX_CHILDREN or out_cap is too small. */
size_t station_encode_link_report(const station_link_report_t *report, uint8_t *out,
                                  size_t out_cap);

/* ---- Shared: ACK (0x7F), decode only --------------------------------------
 * Field order, messages.md: acked_msg_id(2), status(1) -- identical shape in
 * both catalogues; this firmware only ever receives one, as a downlink
 * acknowledging an uplink it sent with ack_required set. See this file's
 * own header comment for why there is no station_encode_ack() here. */
typedef struct {
    uint16_t acked_msg_id;
    uint8_t  status;
} station_ack_t;

/* Decodes an ACK payload. Returns false for anything that is not exactly
 * STATION_ACK_PAYLOAD_BYTES long, the same discipline every decoder in this
 * file applies. */
bool station_decode_ack(const uint8_t *payload, size_t len, station_ack_t *out);

/* ---- Node state: the minimum this node needs to answer correctly --------
 * Four states -- idle, armed, fired, fault -- matching docs/design.md
 * section 3.6's device-1 diagram, where FIRED and FAULT sit at the same
 * standing: both are reached from ARMED (or, for FAULT, from IDLE too),
 * both refuse a remote ARM, and both are cleared only by
 * station_node_state_reset(), the person-at-the-trap action. Transitions:
 *
 *   init            -> IDLE
 *   arm()   while IDLE or ARMED  -> ARMED   (idempotent)
 *   arm()   while FIRED or FAULT -> unchanged (both need a physical check,
 *                                             not a command; FIRED answers
 *                                             messages.md open question #3,
 *                                             FAULT extends the same answer
 *                                             to "the trap tried and could
 *                                             not say whether it worked")
 *   disarm() while ARMED         -> IDLE
 *   disarm() while IDLE, FIRED or FAULT -> unchanged (nothing to disarm)
 *   mark_fired()                 -> FIRED, from any state
 *   mark_fault()                 -> FAULT, from any state (see
 *                                    station_node_state_mark_fault() below)
 *   reset() while FIRED or FAULT -> IDLE (see station_node_state_reset()
 *                                    below)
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

/* A physically confirmed ARMED report from the trap's own cycle -- the
 * mechanism reached its mechanical stop (components/trap_cycle, mirrored by
 * components/local_trap). This is a *report*, not a command, the same
 * distinction station_node_state_mark_fired() and station_node_state_mark_fault()
 * already draw: a live update about what the trap physically is, not a
 * request asking it to become something. The station side already settled
 * which one a live update gets: Registry.heartbeat() (feeder-field-station)
 * sets `trap.state = state` unconditionally, commented "a live report is
 * always the newest one" -- the trap cycle is the authority on
 * armed/fired for exactly the same reason the node is the authority for the
 * station: neither is guessing, both are relaying what just happened.
 *
 * station_node_state_arm()'s own FIRED/FAULT guard is UNCHANGED and still
 * exactly right for what it guards: an ARM downlink from the station is a
 * remote command with nobody at the trap to have checked it, and must keep
 * refusing to blindly re-arm a trap that may be holding an animal or sitting
 * on an unexamined fault. This function is a second door for a different
 * caller -- local_trap_sync_node_state(), mirroring what the trap's own
 * cycle just did -- not a wider version of the first door. Transitions unconditionally from any
 * state, including FIRED and FAULT: this is the fix for the bench bug where
 * a physically re-armed trap stayed stuck reporting `fired` forever, because
 * the mirror used to call station_node_state_arm() and ran straight into its
 * command guard. ARM/DISARM downlink handling must keep calling
 * station_node_state_arm()/station_node_state_disarm(), unchanged -- only
 * the cycle mirror calls this one. */
void station_node_state_mark_armed(station_node_state_t *st);

/* A fault the node is reporting about itself (a stalled servo, an SD card
 * that failed, ...). From any
 * state, the same as mark_fired(): a fault is a fact the node is reporting
 * about itself, not a transition that needs to check where it came from
 * (docs/design.md section 3.6 shows FAULT reachable from both IDLE and
 * ARMED, and this file does not special-case FIRED or an existing FAULT
 * out of receiving another one -- a second fault report is still true). */
void station_node_state_mark_fault(station_node_state_t *st);

bool station_node_state_is_armed(const station_node_state_t *st);

/* The one gate apps/reader/main.c's tag-read loop applies before asking the
 * release to fire: armed, and the tag matches this node's own committed
 * target list. Pulled out of that loop -- which is ESP-IDF app code and
 * cannot be host-tested on its own -- so this exact decision is, instead of
 * only being read here.
 *
 * A station-link parameter is deliberately absent from this signature, not
 * merely unused: messages.md's reliability section is explicit --
 * "if the link is down, an armed trap stays armed and keeps working" -- and
 * the Wi-Fi/TCP station link this project added alongside this function
 * (apps/reader/main.c's STATION_LINK_WIFI build) is exactly the kind of
 * thing a later change might be tempted to thread in here as "only fire if
 * we can also report it". See
 * test_armed_and_matched_fires_with_no_station_link_state_involved for the
 * mutation that guards against that. */
bool station_should_attempt_fire(const station_node_state_t *st, bool target_match);

/* The physical reset: what a person does at the trap after removing the
 * animal, or after checking whatever a FAULT report meant on the ground,
 * to bring the trap back into service. This is the one transition out of
 * FIRED or FAULT, and it is deliberately not reachable any other way --
 * arm() is a no-op in both (see this file's header comment and messages.md
 * open question #3, now answered "yes, someone goes to the trap
 * physically" -- extended by this fix to cover a fault the same way), so
 * either state can only ever be left through this call, never through a
 * downlink message. There is no downlink message that could: messages.md's
 * downlink catalogue has nothing named "clear fault".
 *
 * apps/reader/main.c used to wire this to a physical button on GPIO33, but
 * nothing was ever actually connected to that pin on the reader board. That
 * dead wiring was removed to free GPIO33 for
 * the Adalogger FeatherWing's SD card, so this function currently has no
 * caller in this firmware; it stays as a station_proto API, host-tested on
 * its own (test/test_station_proto), for whenever a real reset input
 * returns to this board.
 *
 * Pressed while the trap is already IDLE: a no-op, the same "nothing to do"
 * answer disarm() gives while IDLE -- there is nothing to clear.
 *
 * Pressed while the trap is ARMED: also a no-op, and this one is
 * deliberate rather than incidental. A button at the trap is physically
 * reachable while servicing it for reasons that have nothing to do with a
 * capture -- checking the mechanism, clearing brush, anything that could
 * bump it -- and an ARMED trap silently going back to IDLE from a stray
 * press is a *worse* failure than the one this button exists to fix: it
 * defeats the trap without anyone deciding to. Only DISARM (or another
 * physical, deliberate act) may leave ARMED; reset() only ever answers
 * "is this trap FIRED or FAULT", never "is this trap ARMED". */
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
