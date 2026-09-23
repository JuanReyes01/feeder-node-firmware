#include "link_frame.h"

#include <string.h>

size_t link_frame_encode(const link_frame_t *frame, uint8_t *out)
{
    if (frame->payload_len > LINK_PAYLOAD_MAX) {
        return 0;
    }

    out[0] = LINK_PROTO_VER;
    out[1] = frame->msg_type;
    out[2] = (uint8_t)(frame->node_id & 0xFF);
    out[3] = (uint8_t)(frame->node_id >> 8);
    out[4] = (uint8_t)(frame->msg_id & 0xFF);
    out[5] = (uint8_t)(frame->msg_id >> 8);
    out[6] = frame->flags;
    out[7] = frame->hops;
    out[8] = frame->payload_len;

    if (frame->payload_len > 0 && frame->payload != NULL) {
        memcpy(&out[LINK_HEADER_BYTES], frame->payload, frame->payload_len);
    }

    return (size_t)LINK_HEADER_BYTES + frame->payload_len;
}

bool link_frame_decode(const uint8_t *buf, size_t len, link_frame_t *out)
{
    if (len < LINK_HEADER_BYTES) {
        return false;
    }
    if (buf[0] != LINK_PROTO_VER) {
        return false;
    }

    uint8_t payload_len = buf[8];
    if (payload_len > LINK_PAYLOAD_MAX) {
        return false;
    }
    /* The length byte must agree with what actually arrived, or a short frame
     * would let a reader walk off the end of the buffer. */
    if (len != (size_t)LINK_HEADER_BYTES + payload_len) {
        return false;
    }

    out->msg_type = buf[1];
    out->node_id = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
    out->msg_id = (uint16_t)buf[4] | ((uint16_t)buf[5] << 8);
    out->flags = buf[6];
    out->hops = buf[7];
    out->payload_len = payload_len;
    out->payload = payload_len > 0 ? &buf[LINK_HEADER_BYTES] : NULL;

    return true;
}
