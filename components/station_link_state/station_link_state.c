#include "station_link_state.h"

/* messages.md's own ack-retry schedule, reused verbatim for reconnect
 * backoff: "1 s, 2 s, 4 s, 8 s, then every 30 s". Index by backoff_step,
 * capped at the last entry so the schedule repeats rather than escalating
 * forever -- see station_link_state_note_disconnected()'s own comment. */
static const int64_t BACKOFF_SCHEDULE_US[] = {
    1000000,  /* 1 s */
    2000000,  /* 2 s */
    4000000,  /* 4 s */
    8000000,  /* 8 s */
    30000000, /* 30 s, repeats from here on */
};
#define BACKOFF_STEP_COUNT (sizeof(BACKOFF_SCHEDULE_US) / sizeof(BACKOFF_SCHEDULE_US[0]))
#define BACKOFF_LAST_STEP  (BACKOFF_STEP_COUNT - 1)

void station_link_state_init(station_link_state_t *st)
{
    st->phase = STATION_LINK_DISCONNECTED;
    st->next_attempt_us = 0; /* try immediately -- a node that has never
                              * dialed out has not earned a backoff wait */
    st->backoff_step = 0;
    st->have_activity = false;
    st->last_activity_us = 0;
}

bool station_link_state_should_attempt_connect(const station_link_state_t *st, int64_t now_us)
{
    if (st->phase != STATION_LINK_DISCONNECTED) {
        return false; /* already in flight, or already up -- nothing to (re)start */
    }
    return now_us >= st->next_attempt_us;
}

void station_link_state_note_connecting(station_link_state_t *st)
{
    st->phase = STATION_LINK_CONNECTING;
}

void station_link_state_note_connected(station_link_state_t *st)
{
    st->phase = STATION_LINK_CONNECTED;
    /* A real success: the next drop is a fresh failure, not one more of an
     * old run -- see this function's own header comment. */
    st->backoff_step = 0;
}

void station_link_state_note_disconnected(station_link_state_t *st, int64_t now_us)
{
    st->phase = STATION_LINK_DISCONNECTED;
    st->next_attempt_us = now_us + BACKOFF_SCHEDULE_US[st->backoff_step];
    if (st->backoff_step < BACKOFF_LAST_STEP) {
        st->backoff_step++;
    }
    /* A reconnect is not a continuation: the next connection has to prove
     * itself with its own activity, never inherit a flag left over from
     * the one that just ended. */
    st->have_activity = false;
}

bool station_link_state_is_connected(const station_link_state_t *st)
{
    return st->phase == STATION_LINK_CONNECTED;
}

void station_link_state_mark_activity(station_link_state_t *st, int64_t now_us)
{
    st->have_activity = true;
    st->last_activity_us = now_us;
}

bool station_link_state_is_usable(const station_link_state_t *st, int64_t now_us)
{
    if (st->phase != STATION_LINK_CONNECTED || !st->have_activity) {
        return false;
    }
    return (now_us - st->last_activity_us) < STATION_LINK_STALE_TIMEOUT_US;
}
