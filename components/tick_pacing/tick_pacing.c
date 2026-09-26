#include "tick_pacing.h"

uint32_t tick_pacing_ms_to_ticks(uint32_t ms, uint32_t tick_hz)
{
    /* Truncating integer division, deliberately: pdMS_TO_TICKS() itself
     * truncates, and this is only useful as a regression pin if it makes
     * the exact same rounding choice -- see this file's own header
     * comment. */
    return (ms * tick_hz) / 1000u;
}

bool tick_pacing_yields_at_least_one_tick(uint32_t ms, uint32_t tick_hz)
{
    return tick_pacing_ms_to_ticks(ms, tick_hz) >= 1;
}
