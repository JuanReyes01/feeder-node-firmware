#include "status_led.h"

bool status_led_is_on(status_led_mode_t mode, uint32_t now_ms)
{
    switch (mode) {
    case STATUS_LED_UNPAIRED:
        return (now_ms % STATUS_LED_UNPAIRED_PERIOD_MS) < STATUS_LED_UNPAIRED_ON_MS;
    case STATUS_LED_OFF:
        return false;
    case STATUS_LED_ARMING:
        return (now_ms % STATUS_LED_ARMING_PERIOD_MS) < STATUS_LED_ARMING_ON_MS;
    /* ARMED and CONNECTED are the identical solid-on pattern on purpose --
     * one enumerator per board's own vocabulary, one shared arithmetic case,
     * because a person only ever watches one board's LED at a time and the
     * two are never lit side by side needing to look different from each
     * other. See status_led.h's own doc comment on both enumerators for the
     * full argument and what it costs. */
    case STATUS_LED_ARMED:
    case STATUS_LED_CONNECTED:
        return true;
    case STATUS_LED_FIRED: {
        uint32_t t = now_ms % STATUS_LED_FIRED_PERIOD_MS;
        return t < STATUS_LED_FIRED_PULSE_MS ||
               (t >= STATUS_LED_FIRED_PULSE_MS + STATUS_LED_FIRED_GAP_MS &&
                t < 2 * STATUS_LED_FIRED_PULSE_MS + STATUS_LED_FIRED_GAP_MS);
    }
    default:
        return false;
    }
}
