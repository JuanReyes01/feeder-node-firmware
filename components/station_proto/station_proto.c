#include "station_proto.h"

/* Little-endian field writers. link_frame.c and cobs.c both do this
 * byte-by-byte rather than a struct cast, for the same reason: a cast
 * assumes the host's own endianness and struct packing agree with the wire,
 * which is exactly the class of bug this file exists to keep out. */

static uint8_t *put_u16le(uint8_t *out, uint16_t v)
{
    out[0] = (uint8_t)(v & 0xFF);
    out[1] = (uint8_t)((v >> 8) & 0xFF);
    return out + 2;
}

static uint8_t *put_u32le(uint8_t *out, uint32_t v)
{
    out[0] = (uint8_t)(v & 0xFF);
    out[1] = (uint8_t)((v >> 8) & 0xFF);
    out[2] = (uint8_t)((v >> 16) & 0xFF);
    out[3] = (uint8_t)((v >> 24) & 0xFF);
    return out + 4;
}

static uint32_t get_u32le(const uint8_t *in)
{
    return (uint32_t)in[0] | ((uint32_t)in[1] << 8) |
           ((uint32_t)in[2] << 16) | ((uint32_t)in[3] << 24);
}

static uint16_t get_u16le(const uint8_t *in)
{
    return (uint16_t)(in[0] | ((uint16_t)in[1] << 8));
}

size_t station_encode_hello(const station_hello_t *hello, uint8_t *out, size_t out_cap)
{
    if (out_cap < STATION_HELLO_PAYLOAD_BYTES) {
        return 0;
    }

    uint8_t *p = out;
    for (int i = 0; i < 3; i++) {
        *p++ = hello->fw_version[i];
    }
    *p++ = hello->app;
    p = put_u16le(p, hello->targets_version);
    p = put_u16le(p, hello->boot_count);

    return (size_t)(p - out);
}

size_t station_encode_heartbeat(const station_heartbeat_t *hb, uint8_t *out, size_t out_cap)
{
    if (out_cap < STATION_HEARTBEAT_PAYLOAD_BYTES) {
        return 0;
    }

    uint8_t *p = out;
    *p++ = hb->state;
    p = put_u16le(p, hb->battery_mv);
    p = put_u32le(p, hb->clock_epoch);
    *p++ = hb->clock_source;
    p = put_u16le(p, hb->targets_version);
    p = put_u16le(p, hb->reads_today);
    p = put_u32le(p, hb->last_read_epoch);
    *p++ = hb->flags;
    p = put_u16le(p, hb->pause_at_utc_min);

    return (size_t)(p - out);
}

size_t station_encode_captured(const station_captured_t *cap, uint8_t *out, size_t out_cap)
{
    if (out_cap < STATION_CAPTURED_PAYLOAD_BYTES) {
        return 0;
    }

    uint8_t *p = out;
    for (int i = 0; i < STATION_TAG_BYTES; i++) {
        *p++ = cap->tag[i];
    }
    p = put_u32le(p, cap->epoch);
    *p++ = cap->state_after;
    *p++ = cap->cause;

    return (size_t)(p - out);
}

size_t station_encode_fault(const station_fault_t *fault, uint8_t *out, size_t out_cap)
{
    if (fault->detail_len != 0 && fault->detail == NULL) {
        return 0; /* internally inconsistent: a length with nothing to read it from */
    }
    size_t total = (size_t)1 + fault->detail_len;
    if (out_cap < total) {
        return 0;
    }

    uint8_t *p = out;
    *p++ = fault->code;
    for (uint8_t i = 0; i < fault->detail_len; i++) {
        *p++ = fault->detail[i];
    }

    return (size_t)(p - out);
}

size_t station_encode_reads(const station_reads_t *batch, uint8_t *out, size_t out_cap)
{
    if (batch->count == 0 || batch->count > STATION_READS_MAX_COUNT || batch->reads == NULL) {
        return 0; /* not a well-formed batch: see station_reads_t's own doc comment */
    }

    size_t total = (size_t)STATION_READS_HEADER_BYTES +
                   (size_t)batch->count * STATION_READS_ENTRY_BYTES;
    if (out_cap < total) {
        return 0;
    }

    uint8_t *p = out;
    *p++ = batch->count;
    *p++ = batch->clock_trusted ? 1 : 0;
    for (uint8_t i = 0; i < batch->count; i++) {
        for (int j = 0; j < STATION_READS_TAG_BYTES; j++) {
            *p++ = batch->reads[i].tag[j];
        }
        p = put_u32le(p, batch->reads[i].epoch);
    }

    return (size_t)(p - out);
}

bool station_decode_arm(const uint8_t *payload, size_t len, station_arm_t *out)
{
    if (len != STATION_ARM_PAYLOAD_BYTES || payload == NULL || out == NULL) {
        return false;
    }
    out->expires_epoch = get_u32le(payload);
    return true;
}

bool station_decode_set_capture(const uint8_t *payload, size_t len, station_set_capture_t *out)
{
    if (len != STATION_SET_CAPTURE_PAYLOAD_BYTES || payload == NULL || out == NULL) {
        return false;
    }
    out->capture = payload[0];
    out->pause_at_utc_min = get_u16le(&payload[1]);
    return true;
}

bool station_decode_close_now(const uint8_t *payload, size_t len, station_close_now_t *out)
{
    if (len != STATION_CLOSE_NOW_PAYLOAD_BYTES || payload == NULL || out == NULL) {
        return false;
    }
    const uint16_t close_id = get_u16le(payload);
    if (close_id == 0) {
        return false;
    }
    out->close_id = close_id;
    return true;
}

bool station_decode_set_targets(const uint8_t *payload, size_t len, station_set_targets_t *out)
{
    if (payload == NULL || out == NULL || len < STATION_SET_TARGETS_HEADER_BYTES) {
        return false;
    }
    uint16_t targets_version = get_u16le(payload);
    uint16_t seq = get_u16le(payload + 2);
    uint16_t seq_total = get_u16le(payload + 4);
    uint8_t count = payload[6];
    size_t expected = (size_t)STATION_SET_TARGETS_HEADER_BYTES + (size_t)count * STATION_TAG_BYTES;
    if (len != expected) {
        return false;
    }

    out->targets_version = targets_version;
    out->seq = seq;
    out->seq_total = seq_total;
    out->count = count;
    out->tags = (count != 0) ? (payload + STATION_SET_TARGETS_HEADER_BYTES) : NULL;
    return true;
}

bool station_decode_disarm(const uint8_t *payload, size_t len)
{
    (void)payload;
    /* messages.md: DISARM's payload is "--". A frame declaring any payload
     * bytes at all does not match the message it claims to be. */
    return len == 0;
}

bool station_decode_get_targets(const uint8_t *payload, size_t len)
{
    (void)payload;
    /* messages.md: GET_TARGETS's payload is "--", the same as DISARM's --
     * see station_decode_disarm() just above. */
    return len == 0;
}

bool station_decode_resolve_capture(const uint8_t *payload, size_t len)
{
    (void)payload;
    /* messages.md: RESOLVE_CAPTURE's payload is "--". */
    return len == 0;
}

size_t station_encode_targets(const station_set_targets_t *part, uint8_t *out, size_t out_cap)
{
    if (part->count != 0 && part->tags == NULL) {
        return 0; /* internally inconsistent, the same guard station_encode_fault() applies */
    }
    size_t total = (size_t)STATION_SET_TARGETS_HEADER_BYTES + (size_t)part->count * STATION_TAG_BYTES;
    if (out_cap < total) {
        return 0;
    }

    uint8_t *p = out;
    p = put_u16le(p, part->targets_version);
    p = put_u16le(p, part->seq);
    p = put_u16le(p, part->seq_total);
    *p++ = part->count;
    for (uint8_t i = 0; i < part->count; i++) {
        for (int j = 0; j < STATION_TAG_BYTES; j++) {
            *p++ = part->tags[(size_t)i * STATION_TAG_BYTES + j];
        }
    }

    return (size_t)(p - out);
}

bool station_decode_time_sync(const uint8_t *payload, size_t len, station_time_sync_t *out)
{
    if (len != STATION_TIME_SYNC_PAYLOAD_BYTES || payload == NULL || out == NULL) {
        return false;
    }
    out->epoch = get_u32le(payload);
    return true;
}

bool station_decode_calibrate(const uint8_t *payload, size_t len, station_calibrate_t *out)
{
    if (len != STATION_CALIBRATE_PAYLOAD_BYTES || payload == NULL || out == NULL) {
        return false;
    }
    out->action = payload[0];
    out->angle = payload[1];
    out->released = payload[2];
    out->armed = payload[3];
    return true;
}

size_t station_encode_calibration(const station_calibration_t *report, uint8_t *out,
                                  size_t out_cap)
{
    if (out_cap < STATION_CALIBRATION_PAYLOAD_BYTES) {
        return 0;
    }
    uint8_t *p = out;
    p = put_u16le(p, report->answers_msg_id);
    *p++ = report->action;
    *p++ = report->result;
    *p++ = report->calibrating;
    *p++ = report->angle;
    *p++ = report->released;
    *p++ = report->armed;
    return (size_t)(p - out);
}

size_t station_encode_link_report(const station_link_report_t *report, uint8_t *out,
                                  size_t out_cap)
{
    if (report->child_count > STATION_LINK_REPORT_MAX_CHILDREN) {
        return 0;
    }
    const size_t len = STATION_LINK_REPORT_HEADER_BYTES +
                       (size_t)report->child_count * STATION_LINK_REPORT_CHILD_BYTES;
    if (out_cap < len) {
        return 0;
    }
    uint8_t *p = out;
    *p++ = report->reason;
    *p++ = report->via_relay;
    p = put_u16le(p, report->parent);
    *p++ = (uint8_t)report->parent_rssi;
    *p++ = report->child_count;
    for (uint8_t i = 0; i < report->child_count; i++) {
        p = put_u16le(p, report->children[i].node_id);
        *p++ = (uint8_t)report->children[i].rssi;
        p = put_u16le(p, report->children[i].frames);
    }
    return (size_t)(p - out);
}

bool station_decode_ack(const uint8_t *payload, size_t len, station_ack_t *out)
{
    if (len != STATION_ACK_PAYLOAD_BYTES || payload == NULL || out == NULL) {
        return false;
    }
    out->acked_msg_id = get_u16le(payload);
    out->status = payload[2];
    return true;
}

void station_node_state_init(station_node_state_t *st)
{
    st->state = STATION_STATE_IDLE;
}

void station_node_state_arm(station_node_state_t *st)
{
    /* A fired or faulted trap stays put: see the header comment on this
     * type. Both need a person at the trap, not a remote command --
     * re-arming blind over a fault nobody has physically checked is
     * exactly how "a stalled servo nobody noticed" becomes "a trap that
     * silently never fires again", the bug class this fix exists to
     * close, not something arm() should be able to reintroduce from the
     * other direction. */
    if (st->state != STATION_STATE_FIRED && st->state != STATION_STATE_FAULT) {
        st->state = STATION_STATE_ARMED;
    }
}

void station_node_state_disarm(station_node_state_t *st)
{
    if (st->state == STATION_STATE_ARMED) {
        st->state = STATION_STATE_IDLE;
    }
}

void station_node_state_mark_fired(station_node_state_t *st)
{
    st->state = STATION_STATE_FIRED;
}

void station_node_state_mark_armed(station_node_state_t *st)
{
    /* Unconditional, unlike arm(): see this function's header comment for
     * why a physical report of ARMED must be able to clear FIRED or FAULT
     * the same way mark_fired()/mark_fault() already clear whatever the
     * trap was doing before. */
    st->state = STATION_STATE_ARMED;
}

void station_node_state_mark_fault(station_node_state_t *st)
{
    st->state = STATION_STATE_FAULT;
}

void station_node_state_reset(station_node_state_t *st)
{
    /* Only FIRED or FAULT ever clear here: see the header comment for why
     * ARMED must not. */
    if (st->state == STATION_STATE_FIRED || st->state == STATION_STATE_FAULT) {
        st->state = STATION_STATE_IDLE;
    }
}

bool station_node_state_is_armed(const station_node_state_t *st)
{
    return st->state == STATION_STATE_ARMED;
}

bool station_should_attempt_fire(const station_node_state_t *st, bool target_match)
{
    return station_node_state_is_armed(st) && target_match;
}

void station_msg_id_seq_init(station_msg_id_seq_t *seq)
{
    seq->next_id = 1; /* see the header comment: 0 reads as "unset" */
}

uint16_t station_msg_id_seq_next(station_msg_id_seq_t *seq)
{
    uint16_t id = seq->next_id;
    seq->next_id = (uint16_t)(seq->next_id + 1); /* wraps like any uint16_t */
    return id;
}
