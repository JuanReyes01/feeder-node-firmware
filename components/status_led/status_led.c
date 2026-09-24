#include "status_led.h"

bool status_led_is_on(status_led_mode_t mode, uint32_t now_ms)
{
    switch (mode) {
    case STATUS_LED_UNPAIRED:
        return (now_ms % STATUS_LED_UNPAIRED_PERIOD_MS) < STATUS_LED_UNPAIRED_ON_MS;
    case STATUS_LED_IDLE:
        return (now_ms % STATUS_LED_IDLE_PERIOD_MS) < STATUS_LED_IDLE_ON_MS;
    case STATUS_LED_ARMING:
        return (now_ms % STATUS_LED_ARMING_PERIOD_MS) < STATUS_LED_ARMING_ON_MS;
    case STATUS_LED_ARMED:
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
