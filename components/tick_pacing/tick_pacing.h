/* Pins FreeRTOS's own pdMS_TO_TICKS() rounding rule on the host, so a
 * millisecond constant chosen for a loop's pacing can be checked BEFORE it
 * ever reaches real hardware, not after a watchdog panic explains it.
 *
 * The incident this exists to make impossible to reintroduce silently:
 * apps/gateway/main.c's own main loop used to pace itself with
 * `vTaskDelay(pdMS_TO_TICKS(5))`. That reads as "wait 5 ms" and, on this
 * project's boards (FreeRTOS at 100 Hz -- portTICK_PERIOD_MS == 10 ms), is
 * not one: pdMS_TO_TICKS() truncates towards zero, and
 * `(5 * 100) / 1000 == 0`. `vTaskDelay(0)`'s own FreeRTOS documentation
 * says plainly that a zero-tick delay "will not cause a switch to a lower
 * priority task" -- it only yields to an OTHER READY TASK AT THE SAME
 * PRIORITY, never to IDLE, which the ESP-IDF task watchdog depends on
 * running periodically to be fed at all. With no other task at that
 * priority, the call returned immediately, forever: the loop spun at full
 * speed, IDLE0 starved, and the watchdog panicked -- dumping its backtrace
 * onto the very UART0 that board uses to carry the framed station
 * protocol. Confirmed on real hardware via
 * `xtensa-esp32-elf-addr2line` against the crashing firmware.elf.
 *
 * `pdMS_TO_TICKS()` itself is a FreeRTOS macro with no host build, so it
 * cannot be called directly from `pio test -e native` -- this component is
 * NOT wired into any runtime pacing decision (the real call sites use the
 * genuine macro, and a `_Static_assert` built from it directly, which is
 * the authoritative check -- see apps/gateway/main.c's own
 * GATEWAY_LOOP_IDLE_MS comment). This is the same arithmetic, mirrored
 * here in plain C so the RULE -- "a chosen millisecond constant must round
 * to at least one real tick at this board's tick rate, or a delay built
 * from it never actually yields to a lower-priority task" -- has a
 * permanent, host-tested regression pin, reusable by any future call site
 * in this codebase tempted to make the same choice reader/release/gateway
 * already had to get right once.
 */
#ifndef TICK_PACING_H
#define TICK_PACING_H

#include <stdbool.h>
#include <stdint.h>

/* Mirrors pdMS_TO_TICKS(ms) exactly, for a caller-supplied tick_hz instead
 * of the compiled-in configTICK_RATE_HZ: (ms * tick_hz) / 1000, truncating
 * integer division, matching FreeRTOS's own definition of the macro. */
uint32_t tick_pacing_ms_to_ticks(uint32_t ms, uint32_t tick_hz);

/* The actual question a pacing constant's own choice must answer: would a
 * delay of ms milliseconds, at tick_hz, ever actually block for at least
 * one real tick -- the minimum a vTaskDelay() (or a
 * trigger_link_receive()-style timeout built the same way) needs to yield
 * to a lower-priority task at all. */
bool tick_pacing_yields_at_least_one_tick(uint32_t ms, uint32_t tick_hz);

#endif /* TICK_PACING_H */
