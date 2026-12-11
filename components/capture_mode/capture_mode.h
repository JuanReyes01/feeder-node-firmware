/* Capture mode: whether an armed trap fires on its target list, and the
 * automatic daily pause that turns that off on its own.
 *
 * Added 2026-12-07 (messages.md, SET_CAPTURE 0x8A). Before this, pausing a
 * trap from the station meant DISARM, which released the latch: a trap the
 * operator only wanted to stop hunting with sat open, and had to be armed
 * again in the morning. A paused trap now stays ARMED, servo still, and
 * simply never fires on its list. It still reads and reports every tag, and
 * the operator can still close it by hand (CLOSE_NOW), which is not a list
 * fire and is not gated here.
 *
 * The automatic pause runs on the trap, not only on the station, so a trap
 * stops at the set hour even if the station is off. It is once a day: at the
 * first moment the trap's trusted clock is at or past pause_at_utc_min in a
 * UTC day it has not already acted on, a capturing trap pauses. Resuming is
 * always the operator's (SET_CAPTURE), and an operator's decision taken after
 * that day's pause time counts as that day's decision, so a resume at 18:00
 * is not undone a second later, nor after a reboot. A trap that was off at
 * the pause time pauses as soon as it is back with a trusted clock.
 *
 * Pure: no NVS, no clock, no ESP-IDF. apps/reader/main.c persists the three
 * fields whenever a call here reports a change, and restores them at boot
 * with capture_mode_restore(). Host-tested in test/test_capture_mode.
 */
#ifndef CAPTURE_MODE_H
#define CAPTURE_MODE_H

#include <stdbool.h>
#include <stdint.h>

/* Same values as station_proto.h's STATION_CAPTURE_* / STATION_PAUSE_AT_NONE,
 * kept by hand so this component does not depend on the wire layer. */
#define CAPTURE_MODE_PAUSE 0u
#define CAPTURE_MODE_ON    1u
#define CAPTURE_MODE_KEEP  0xFFu
#define CAPTURE_MODE_NO_PAUSE 0xFFFFu
#define CAPTURE_MODE_MINUTES_PER_DAY 1440u
#define CAPTURE_MODE_SECONDS_PER_DAY 86400u

typedef struct {
    bool capturing;          /* fires on its list when armed */
    uint16_t pause_at_min;   /* UTC minute of the day, or CAPTURE_MODE_NO_PAUSE */
    uint32_t handled_day;    /* UTC day (epoch / 86400) already decided; 0 = none */
} capture_mode_t;

/* A trap with nothing stored -- new, or flashed with this firmware for the
 * first time -- starts paused, with no automatic pause: nobody has told it
 * to hunt yet. */
void capture_mode_init(capture_mode_t *cm);

/* Restores what apps/reader/main.c stored. A pause_at_min outside 0-1439
 * (other than CAPTURE_MODE_NO_PAUSE) is read as no automatic pause rather
 * than trusted. */
void capture_mode_restore(capture_mode_t *cm, bool capturing, uint16_t pause_at_min,
                          uint32_t handled_day);

typedef enum {
    CAPTURE_MODE_UNCHANGED = 0, /* valid, and nothing to persist */
    CAPTURE_MODE_CHANGED,       /* valid; persist the struct */
    CAPTURE_MODE_INVALID,       /* refused; nothing changed */
} capture_mode_result_t;

/* Applies one SET_CAPTURE. capture is CAPTURE_MODE_PAUSE, _ON or _KEEP;
 * pause_at_min 0-1439 or CAPTURE_MODE_NO_PAUSE; anything else is INVALID and
 * changes nothing.
 *
 * With a trusted clock, an explicit capture value, or a new pause time,
 * received at or after today's pause time marks today as decided: the
 * operator's choice holds until the next day's pause time. A resend of the
 * same values (KEEP and the same pause time) decides nothing. */
capture_mode_result_t capture_mode_apply(capture_mode_t *cm, uint8_t capture, uint16_t pause_at_min,
                                         bool clock_trusted, uint32_t now_epoch);

/* Called often (every loop pass is fine). Returns true when it has just
 * paused the trap: the caller persists and reports at once. Does nothing
 * without a trusted clock, without a pause time, or while already paused. */
bool capture_mode_tick(capture_mode_t *cm, bool clock_trusted, uint32_t now_epoch);

/* The list-fire gate: the caller still needs station_should_attempt_fire()
 * (armed and on the list) as well. */
static inline bool capture_mode_is_capturing(const capture_mode_t *cm)
{
    return cm->capturing;
}

#endif /* CAPTURE_MODE_H */
