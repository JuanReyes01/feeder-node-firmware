#include "capture_mode.h"

static uint32_t day_of(uint32_t epoch)
{
    return epoch / CAPTURE_MODE_SECONDS_PER_DAY;
}

static uint16_t minute_of_day(uint32_t epoch)
{
    return (uint16_t)((epoch % CAPTURE_MODE_SECONDS_PER_DAY) / 60u);
}

static bool valid_pause_at(uint16_t pause_at_min)
{
    return pause_at_min == CAPTURE_MODE_NO_PAUSE || pause_at_min < CAPTURE_MODE_MINUTES_PER_DAY;
}

void capture_mode_init(capture_mode_t *cm)
{
    cm->capturing = false;
    cm->pause_at_min = CAPTURE_MODE_NO_PAUSE;
    cm->handled_day = 0;
}

void capture_mode_restore(capture_mode_t *cm, bool capturing, uint16_t pause_at_min,
                          uint32_t handled_day)
{
    cm->capturing = capturing;
    cm->pause_at_min = valid_pause_at(pause_at_min) ? pause_at_min : CAPTURE_MODE_NO_PAUSE;
    cm->handled_day = handled_day;
}

capture_mode_result_t capture_mode_apply(capture_mode_t *cm, uint8_t capture, uint16_t pause_at_min,
                                         bool clock_trusted, uint32_t now_epoch)
{
    if (capture != CAPTURE_MODE_PAUSE && capture != CAPTURE_MODE_ON && capture != CAPTURE_MODE_KEEP) {
        return CAPTURE_MODE_INVALID;
    }
    if (!valid_pause_at(pause_at_min)) {
        return CAPTURE_MODE_INVALID;
    }

    const capture_mode_t before = *cm;
    /* A bare resend (KEEP, same pause time) is not a decision: it must not
     * mark today as decided, or a station that only re-syncs the schedule
     * after 17:00 would cancel that day's pause. */
    const bool decides = capture != CAPTURE_MODE_KEEP || pause_at_min != cm->pause_at_min;

    if (capture != CAPTURE_MODE_KEEP) {
        cm->capturing = capture == CAPTURE_MODE_ON;
    }
    cm->pause_at_min = pause_at_min;

    if (decides && clock_trusted && pause_at_min != CAPTURE_MODE_NO_PAUSE &&
        minute_of_day(now_epoch) >= pause_at_min) {
        cm->handled_day = day_of(now_epoch);
    }

    if (before.capturing == cm->capturing && before.pause_at_min == cm->pause_at_min &&
        before.handled_day == cm->handled_day) {
        return CAPTURE_MODE_UNCHANGED;
    }
    return CAPTURE_MODE_CHANGED;
}

bool capture_mode_tick(capture_mode_t *cm, bool clock_trusted, uint32_t now_epoch)
{
    if (!clock_trusted || !cm->capturing || cm->pause_at_min == CAPTURE_MODE_NO_PAUSE) {
        return false;
    }
    if (minute_of_day(now_epoch) < cm->pause_at_min) {
        return false;
    }
    /* Equality, not >=: a clock that was once set into the future and then
     * corrected would otherwise switch the automatic pause off until that
     * future day. The cost of == is at most one extra pause, which is the
     * safe direction. */
    const uint32_t today = day_of(now_epoch);
    if (cm->handled_day == today) {
        return false;
    }
    cm->capturing = false;
    cm->handled_day = today;
    return true;
}
