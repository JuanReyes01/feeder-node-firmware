#include "status_led.h"

bool status_led_is_on(status_led_mode_t mode, uint32_t now_ms)
{
    switch (mode) {
    case STATUS_LED_UNPAIRED:
        return (now_ms % STATUS_LED_UNPAIRED_PERIOD_MS) < STATUS_LED_UNPAIRED_ON_MS;
    case STATUS_LED_IDLE:
        return (now_ms % STATUS_LED_IDLE_PERIOD_MS) < STATUS_LED_IDLE_ON_MS;
    case STATUS_LED_ARMED:
        return true;
    default:
        return false;
    }
}
