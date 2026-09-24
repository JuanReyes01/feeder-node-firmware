#include "button_debounce.h"

void button_debounce_init(button_debounce_t *btn)
{
    btn->debounced_pressed = false;
    btn->last_raw_pressed = false;
    btn->last_change_ms = 0;
}

bool button_debounce_update(button_debounce_t *btn, bool raw_pressed, uint32_t now_ms)
{
    if (raw_pressed != btn->last_raw_pressed) {
        /* The line just moved -- bounce or a genuine transition, and this
         * instant cannot tell them apart. Restart the stability clock;
         * only a raw level that holds for BUTTON_DEBOUNCE_STABLE_MS
         * straight is ever trusted. */
        btn->last_raw_pressed = raw_pressed;
        btn->last_change_ms = now_ms;
        return false;
    }

    if (raw_pressed == btn->debounced_pressed) {
        /* Already settled here -- holding the button (or holding it
         * released) reports nothing more. */
        return false;
    }

    /* Unsigned subtraction wraps correctly across a uint32_t millisecond
     * rollover, the same reasoning station_msg_id_seq_next() relies on. */
    if ((uint32_t)(now_ms - btn->last_change_ms) < BUTTON_DEBOUNCE_STABLE_MS) {
        return false;
    }

    bool was_pressed = btn->debounced_pressed;
    btn->debounced_pressed = raw_pressed;
    /* Only the released -> pressed edge is a "press"; the opposite edge
     * (a debounced release) is real but is not this function's contract to
     * report. */
    return raw_pressed && !was_pressed;
}
