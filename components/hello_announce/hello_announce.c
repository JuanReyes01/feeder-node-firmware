#include "hello_announce.h"

#include <stddef.h>

/* messages.md's own ack-retry schedule: "1 s, 2 s, 4 s, 8 s, then every
 * 30 s." components/station_link_state's own BACKOFF_SCHEDULE_US already
 * reuses this verbatim for reconnect backoff; duplicated here rather than
 * shared through a header, matching that component's own precedent -- one
 * six-entry array is not worth a dependency between two otherwise unrelated
 * components. */
static const int64_t BACKOFF_SCHEDULE_US[] = {
    1000000,  /* 1 s */
    2000000,  /* 2 s */
    4000000,  /* 4 s */
    8000000,  /* 8 s */
    /* 5 s, repeats from here on -- there is no give-up. Was 30 s until
     * 2026-12-05: until its HELLO lands the station takes a restarted trap's
     * frames for replays of its last boot and drops them, so every extra
     * second here is a second the trap is invisible. 5 s is the heartbeat's
     * own period; a HELLO is 17 bytes. */
    5000000,
};
#define BACKOFF_STEP_COUNT (sizeof(BACKOFF_SCHEDULE_US) / sizeof(BACKOFF_SCHEDULE_US[0]))
#define BACKOFF_LAST_STEP  (BACKOFF_STEP_COUNT - 1)

void hello_announce_init(hello_announce_t *st)
{
    st->sent_once = false;
    st->acknowledged = false;
    st->pending_msg_id = 0;
    st->backoff_step = 0;
    st->next_send_us = 0; /* never sent, never earned a backoff wait -- see header comment */
}

bool hello_announce_should_send(const hello_announce_t *st, int64_t now_us)
{
    if (st->acknowledged) {
        return false; /* closed for good this boot -- see on_ack()'s own comment */
    }
    return now_us >= st->next_send_us;
}

void hello_announce_note_sent(hello_announce_t *st, uint16_t msg_id, int64_t now_us)
{
    st->sent_once = true;
    st->pending_msg_id = msg_id;
    st->next_send_us = now_us + BACKOFF_SCHEDULE_US[st->backoff_step];
    if (st->backoff_step < BACKOFF_LAST_STEP) {
        st->backoff_step++;
    }
}

void hello_announce_send_now(hello_announce_t *st)
{
    if (st->acknowledged) {
        return;
    }
    st->next_send_us = 0;
    st->backoff_step = 0;
}

bool hello_announce_on_ack(hello_announce_t *st, uint16_t acked_msg_id)
{
    if (st->acknowledged) {
        return true; /* already resolved -- a duplicate or late ACK changes nothing */
    }
    if (!st->sent_once || acked_msg_id != st->pending_msg_id) {
        return false;
    }
    st->acknowledged = true;
    return true;
}

bool hello_announce_is_acknowledged(const hello_announce_t *st)
{
    return st->acknowledged;
}

bool hello_announce_first_attempt_sent(const hello_announce_t *st)
{
    return st->sent_once;
}

uint16_t hello_boot_count_next(bool have_stored_value, uint16_t stored_value)
{
    if (!have_stored_value) {
        return 1; /* a fresh part's first boot -- see header comment */
    }
    return (uint16_t)(stored_value + 1); /* wraps like any uint16_t */
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1; /* not a hex digit, including '\0' */
}

void hello_fw_version_from_string(const char *version_string, uint8_t out[3])
{
    out[0] = 0;
    out[1] = 0;
    out[2] = 0;
    if (version_string == NULL) {
        return;
    }
    for (int byte_i = 0; byte_i < 3; byte_i++) {
        int hi = hex_nibble(version_string[byte_i * 2]);
        if (hi < 0) {
            return; /* stop scanning: never guess the rest -- see header comment */
        }
        int lo = hex_nibble(version_string[byte_i * 2 + 1]);
        if (lo < 0) {
            return; /* an incomplete trailing nibble contributes nothing */
        }
        out[byte_i] = (uint8_t)((hi << 4) | lo);
    }
}
