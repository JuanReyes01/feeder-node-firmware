#include "pending_capture.h"

#include <string.h>

void pending_capture_init(pending_capture_t *pc)
{
    pc->state = PENDING_CAPTURE_IDLE;
    memset(pc->tag, 0, sizeof(pc->tag));
    pc->fire_sent_us = 0;
}

bool pending_capture_begin(pending_capture_t *pc, const uint8_t tag[PENDING_CAPTURE_TAG_BYTES],
                           int64_t now_us)
{
    if (pc->state == PENDING_CAPTURE_AWAITING) {
        return false; /* one fire in flight already: see the header comment */
    }

    memcpy(pc->tag, tag, PENDING_CAPTURE_TAG_BYTES);
    pc->fire_sent_us = now_us;
    pc->state = PENDING_CAPTURE_AWAITING;
    return true;
}

pending_capture_outcome_t pending_capture_on_fired(pending_capture_t *pc)
{
    if (pc->state != PENDING_CAPTURE_AWAITING) {
        return PENDING_CAPTURE_IGNORED; /* stale, duplicate, or nothing pending */
    }
    pc->state = PENDING_CAPTURE_IDLE;
    return PENDING_CAPTURE_CONFIRMED;
}

pending_capture_outcome_t pending_capture_on_fire_failed(pending_capture_t *pc)
{
    if (pc->state != PENDING_CAPTURE_AWAITING) {
        return PENDING_CAPTURE_IGNORED;
    }
    pc->state = PENDING_CAPTURE_IDLE;
    return PENDING_CAPTURE_FAILED;
}

bool pending_capture_poll_timeout(pending_capture_t *pc, int64_t now_us)
{
    if (pc->state != PENDING_CAPTURE_AWAITING) {
        return false;
    }
    if ((now_us - pc->fire_sent_us) < PENDING_CAPTURE_TIMEOUT_US) {
        return false;
    }
    pc->state = PENDING_CAPTURE_IDLE;
    return true;
}

const uint8_t *pending_capture_tag(const pending_capture_t *pc)
{
    return pc->tag;
}
