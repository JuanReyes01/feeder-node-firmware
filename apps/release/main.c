/* Device 2 -- release, phase P1 + the arm/fire cycle.
 *
 * Waits for its paired reader and moves the servo. It holds no tag list, no
 * clock and no station link -- if a FIRE arrives, the reader already
 * decided. What it DOES hold, unlike before, is the arm/fire cycle itself
 * (components/trap_cycle): a person places the cord and presses the button
 * on this board (ARM_BUTTON_GPIO), the servo winds and holds against its
 * mechanical stop, and only THIS board's own state decides whether an
 * incoming FIRE is a real release or is ignored. See trap_cycle.h's own
 * header comment for the full cycle, ported from the project's two-button
 * bench prototype (git show 331749b:src/main.c), and
 * apps/reader/main.c's own header comment for the architecture consequence:
 * the reader no longer decides "armed" on its own, it mirrors whatever this
 * board reports.
 *
 * `paired` means "a reader answered recently", not "a reader once existed":
 * components/peer_liveness tracks the last frame heard from a reader, and
 * this board falls back to UNPAIRED if that reader stops answering, the
 * same way apps/reader/main.c falls back on this board -- see
 * peer_liveness.h for why both directions need the same rule. Arming itself
 * does not require pairing at all -- it is a purely local, physical action
 * -- but this board has nobody to report its state to until a reader is
 * heard from.
 *
 * The servo runs off its own 4xAA pack; only the PWM signal and a shared
 * ground cross from this board to it.
 */
#include <inttypes.h>
#include <stddef.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "button_debounce.h"
#include "link_frame.h"
#include "peer_liveness.h"
#include "servo_pwm.h"
#include "status_led.h"
#include "trap_cycle.h"
#include "trigger_link.h"

static const char *TAG = "release";

#define NODE_ID             2

#ifndef SERVO_GPIO
#define SERVO_GPIO          26
#endif
#define SERVO_FREQ_HZ       50
#define SERVO_PERIOD_US     (1000000 / SERVO_FREQ_HZ)
#define SERVO_MIN_US        500
#define SERVO_MAX_US        2400
#define LEDC_DUTY_RES       LEDC_TIMER_14_BIT
#define LEDC_SPEED_MODE     LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL        LEDC_CHANNEL_0

/* Onboard LED on most ESP32 DevKit v1 boards. wiring.md reserves exactly this
 * pin for the release's status LED, and this file's other pins are
 * SERVO_GPIO (26) and ARM_BUTTON_GPIO (33) -- GPIO2 is free. Overridable
 * from the build, matching apps/reader's STATUS_LED_GPIO. */
#ifndef STATUS_LED_GPIO
#define STATUS_LED_GPIO     2
#endif

/* The physical button: what a person presses at the trap, after placing the
 * cord, to wind the servo and hold it against its mechanical stop (see
 * components/trap_cycle). This is the ORIGINAL two-button bench prototype's
 * BUTTON_TRIGGER_GPIO -- GPIO33 -- repurposed as this board's one and only
 * button now that the trigger button is gone and a target tag over the
 * radio fires instead.
 *
 * GPIO33 checked free on the release board before use: this file's only
 * other pins are SERVO_GPIO (26) and STATUS_LED_GPIO (2). apps/reader/main.c
 * uses the same pin number for its own physical reset button, but that is a
 * separate, physically distinct ESP32 that "shares no wire at all" with
 * this one (docs/design.md) -- a pin number used on the other board does
 * not collide with this one.
 *
 * GPIO32/33 double as the ESP32's optional external 32.768 kHz RTC crystal
 * input on boards that have one fitted. Not a risk here, for the same
 * reason apps/reader/main.c's own RESET_BUTTON_GPIO comment already gives
 * for that board: sdkconfig.release has CONFIG_RTC_CLK_SRC_INT_RC=y and
 * CONFIG_RTC_CLK_SRC_EXT_CRYS unset, so the RTC slow clock never looks at
 * this pin, and a generic ESP32 DevKit v1 does not populate that optional
 * crystal in the first place. Overridable from the build the same way
 * STATUS_LED_GPIO is. */
#ifndef ARM_BUTTON_GPIO
#define ARM_BUTTON_GPIO     33
#endif

/* Assumed wiring: the button sits between ARM_BUTTON_GPIO and GND, with the
 * ESP32's internal pull-up enabled, so the pin reads LOW while pressed --
 * the common wiring that needs no external resistor, matching
 * apps/reader/main.c's own RESET_BUTTON_ACTIVE_LOW convention. Overridable
 * for a build wired the other way. */
#ifndef ARM_BUTTON_ACTIVE_LOW
#define ARM_BUTTON_ACTIVE_LOW 1
#endif

/* This device has no clock and no station link: its own trap_cycle_t is the
 * entire, real armed state, not a mirror of anything. Pairing here means "a
 * reader is in contact now": set the moment a PING, FIRE or DISARM arrives
 * (see the switch in release_main() below), and cleared the moment
 * peer_liveness_is_alive() says that reader has gone quiet -- see
 * peer_liveness.h for why both directions of this link need the same rule. */
static bool paired = false;
static uint8_t reader_mac[TRIGGER_LINK_MAC_BYTES];
static peer_liveness_t reader_liveness;

static trap_cycle_t cycle;
static button_debounce_t arm_button;

/* The angle-to-duty math itself is components/servo_pwm now, host-tested --
 * apps/reader/main.c's READER_LOCAL_SERVO build needs the exact same two
 * conversions for its own GPIO26 servo, and a formula this important is
 * worth proving once, not carrying as two copies each only ever checked by
 * watching an arm move. This function is now only the ESP-IDF half:
 * LEDC_DUTY_RES (14 bits) is passed explicitly since servo_pwm.h stays free
 * of any ESP-IDF include -- see its own header comment. */
static void servo_write(int angle)
{
    uint32_t pulse_us = servo_pwm_angle_to_pulse_us(angle, SERVO_MIN_US, SERVO_MAX_US);
    uint32_t duty = servo_pwm_pulse_us_to_duty(pulse_us, SERVO_PERIOD_US, (uint32_t)LEDC_DUTY_RES);
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_SPEED_MODE, LEDC_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_SPEED_MODE, LEDC_CHANNEL));
}

static void servo_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_SPEED_MODE,
        .duty_resolution = LEDC_DUTY_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    const ledc_channel_config_t channel = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_SPEED_MODE,
        .channel = LEDC_CHANNEL,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));

    servo_write(TRAP_CYCLE_ANGLE_REST);
}

static void status_led_gpio_init(void)
{
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << STATUS_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    ESP_ERROR_CHECK(gpio_set_level(STATUS_LED_GPIO, 0));
}

static void arm_button_gpio_init(void)
{
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << ARM_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
#if ARM_BUTTON_ACTIVE_LOW
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
#else
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
#endif
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
}

/* Resolves the raw pin level to "pressed" -- reading the wiring's active
 * level is this app's job, not button_debounce's (see button_debounce.h's
 * own header comment), the same split apps/reader/main.c's own
 * reset_button_raw_pressed() already uses. */
static bool arm_button_raw_pressed(void)
{
    int level = gpio_get_level(ARM_BUTTON_GPIO);
#if ARM_BUTTON_ACTIVE_LOW
    return level == 0;
#else
    return level != 0;
#endif
}

/* One decision, one write, once per loop pass -- no task, no timer. Mode is
 * derived fresh from `paired` and the cycle's own state every call, rather
 * than cached and updated on transition, the same reasoning
 * apps/reader/main.c's own update_status_led() already gives: recomputing
 * from the state that is already true cannot drift out of sync with it,
 * which a separately-tracked "current mode" variable could.
 *
 * ARMING, ARMED and FIRED all take priority over `paired`: they are
 * physical facts about the mechanism, true regardless of whether this board
 * can currently reach its reader, and hiding a genuinely wound (and
 * dangerous, per docs/pending.md's stall-current note) mechanism behind a
 * "searching for a peer" blink would be exactly the kind of dishonest
 * display this project's own S4 discipline forbids. Only IDLE -- nothing
 * physically interesting to report -- falls back to showing link health
 * instead: dark if a reader is in contact (STATUS_LED_OFF), the same fast
 * blink as an unarmed sweep would use if not (STATUS_LED_UNPAIRED).
 *
 * This board is the one that gets to keep STATUS_LED_ARMED meaning "armed,
 * period" -- see status_led.h's own doc comment on that enumerator for why
 * the reader's LED no longer tries to agree, and what that costs. */
static void update_status_led(void)
{
    status_led_mode_t mode;
    switch (trap_cycle_state(&cycle)) {
    case TRAP_CYCLE_ARMING:
        mode = STATUS_LED_ARMING;
        break;
    case TRAP_CYCLE_ARMED:
        mode = STATUS_LED_ARMED;
        break;
    case TRAP_CYCLE_FIRED:
        mode = STATUS_LED_FIRED;
        break;
    case TRAP_CYCLE_IDLE:
    default:
        /* STATUS_LED_OFF, not STATUS_LED_IDLE: a connected, idle trap is
         * dark, not pulsing -- see status_led.h's own doc comment on
         * STATUS_LED_OFF for why blinking at rest reads as "something is
         * happening" to whoever is standing at the trap, which it is not. */
        mode = paired ? STATUS_LED_OFF : STATUS_LED_UNPAIRED;
        break;
    }

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    gpio_set_level(STATUS_LED_GPIO, status_led_is_on(mode, now_ms) ? 1 : 0);
}

/* RELEASE_STATE's payload, messages.md: "state, pack_mv, last_fire_id" --
 * only the first two are implemented here (see this file's own header
 * comment; last_fire_id needs a fire_id on the wire, which this codebase's
 * trigger link does not carry yet -- same gap pending_capture.h's own
 * header comment already names for FIRE/FIRED). Widths are this firmware's
 * own choice: messages.md does not pin them for the trigger link the way it
 * does for the station link's uplink/downlink tables. state(1) matches
 * every other small-enum field in this protocol; pack_mv(2) matches
 * HEARTBEAT.battery_mv's own width. */
#define RELEASE_STATE_PAYLOAD_BYTES 3

static size_t encode_release_state(uint8_t *out)
{
    out[0] = (uint8_t)trap_cycle_state(&cycle);
    /* pack_mv: no sensing hardware on this board either -- same "sin dato"
     * placeholder apps/reader/main.c's own HEARTBEAT.battery_mv already
     * uses for device 1's pack (docs/pending.md: "There is no battery
     * reading"). Little endian, matching every multi-byte field in this
     * protocol. */
    out[1] = 0;
    out[2] = 0;
    return RELEASE_STATE_PAYLOAD_BYTES;
}

static void send_release_state(const uint8_t peer[TRIGGER_LINK_MAC_BYTES])
{
    uint8_t payload[RELEASE_STATE_PAYLOAD_BYTES];
    size_t len = encode_release_state(payload);
    trigger_link_send(peer, LINK_MSG_RELEASE_STATE, payload, (uint8_t)len);
}

static void mark_reader_contact(const uint8_t peer[TRIGGER_LINK_MAC_BYTES], int64_t now_us)
{
    /* Any frame from a reader is proof it is here, now -- not only a reply
     * to a keepalive PING. See peer_liveness.h's own doc comment. */
    paired = true;
    memcpy(reader_mac, peer, TRIGGER_LINK_MAC_BYTES);
    peer_liveness_mark_contact(&reader_liveness, now_us);
}

/* Moves the arm and reports how long the movement took to command -- kept
 * from before this change, unrelated to trap_cycle itself (this is purely
 * "how long did the ESP-IDF call take", not part of the state machine). */
static uint16_t timed_servo_write(int angle)
{
    int64_t started = esp_timer_get_time();
    servo_write(angle);
    return (uint16_t)((esp_timer_get_time() - started) / 1000);
}

void release_main(void)
{
    ESP_LOGI(TAG, "P1: arm on GPIO%d, waiting for a reader to tell me to fire",
             ARM_BUTTON_GPIO);

    servo_init();
    status_led_gpio_init();
    arm_button_gpio_init();
    button_debounce_init(&arm_button);
    trap_cycle_init(&cycle);

#ifdef RELEASE_SERVO_SELFTEST
    /* Bring-up only: prove the servo, its pack and the PWM wire before
     * anything upstream of them is suspected. servo_init() already parks
     * the arm at TRAP_CYCLE_ANGLE_REST, but a park is a small move that is
     * easy to miss -- this sweeps rest/armed three times so there is
     * nothing to interpret: either the arm moves or it does not, and
     * whatever is wrong is on this board.
     *
     * This used to sweep rest/FIRED, which cannot move anything:
     * TRAP_CYCLE_ANGLE_FIRED and TRAP_CYCLE_ANGLE_REST are both 70 by
     * definition (trap_cycle.h's own comment -- "firing IS returning to
     * rest"), so that command was servo_write(70) followed by
     * servo_write(70), three times, while the log confidently printed two
     * different numbers. A diagnostic that cannot fail is worse than no
     * diagnostic: it reports "selftest done" on a servo that was never
     * asked to move at all. TRAP_CYCLE_ANGLE_ARMED is the angle that
     * actually differs from rest -- the wall the arming sweep travels to --
     * so that is what this sweeps against instead. */
    for (int i = 0; i < 3; i++) {
        ESP_LOGI(TAG, "selftest %d/3: armed (%d deg)", i + 1, TRAP_CYCLE_ANGLE_ARMED);
        servo_write(TRAP_CYCLE_ANGLE_ARMED);
        vTaskDelay(pdMS_TO_TICKS(900));
        ESP_LOGI(TAG, "selftest %d/3: rest  (%d deg)", i + 1, TRAP_CYCLE_ANGLE_REST);
        servo_write(TRAP_CYCLE_ANGLE_REST);
        vTaskDelay(pdMS_TO_TICKS(900));
    }
    ESP_LOGI(TAG, "selftest done -- if the arm never moved, the fault is here");
#endif

    /* NULL: this board never carries an IP, only ESP-NOW -- see
     * trigger_link_init()'s own header comment for what the hook is for. */
    ESP_ERROR_CHECK(trigger_link_init(NODE_ID, NULL));
    peer_liveness_init(&reader_liveness);

    for (;;) {
        update_status_led();

        trap_cycle_state_t before = trap_cycle_state(&cycle);

        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if (button_debounce_update(&arm_button, arm_button_raw_pressed(), now_ms)) {
            trap_cycle_on_arm_press(&cycle);
            ESP_LOGI(TAG, "arm button pressed: state now %d", (int)trap_cycle_state(&cycle));
        }

        /* One tick per loop pass -- trigger_link_receive()'s own timeout
         * below is what paces the loop to roughly TRAP_CYCLE_TICK_MS, the
         * same cadence the ported prototype's own main loop used. */
        trap_cycle_tick(&cycle);

        /* One servo_write() per pass, unconditionally, after every possible
         * mutation above -- same "recompute fresh, cannot drift" reasoning
         * as update_status_led() rather than tracking whether anything
         * actually changed this pass. */
        servo_write(trap_cycle_angle(&cycle));

        trigger_link_rx_t rx;
        if (trigger_link_receive(&rx, TRAP_CYCLE_TICK_MS)) {
            link_frame_t frame;
            if (!link_frame_decode(rx.raw, rx.len, &frame)) {
                ESP_LOGW(TAG, "a frame arrived that this protocol version cannot read");
            } else {
                if (frame.msg_type == LINK_MSG_PING || frame.msg_type == LINK_MSG_FIRE ||
                    frame.msg_type == LINK_MSG_DISARM) {
                    mark_reader_contact(rx.peer, rx.received_us);
                }

                switch (frame.msg_type) {
                case LINK_MSG_PING:
                    /* Answer whoever is looking for a release, so the
                     * reader learns our MAC without anybody copying it by
                     * hand -- and learns our current state in the same
                     * reply, since RELEASE_STATE now carries one. */
                    ESP_LOGI(TAG, "PING from %02X:%02X:%02X:%02X:%02X:%02X",
                             rx.peer[0], rx.peer[1], rx.peer[2], rx.peer[3], rx.peer[4], rx.peer[5]);
                    send_release_state(rx.peer);
                    break;

                case LINK_MSG_FIRE: {
                    trap_cycle_fire_result_t result = trap_cycle_on_fire(&cycle);
                    if (result == TRAP_CYCLE_FIRE_RELEASED) {
                        uint16_t ms = timed_servo_write(trap_cycle_angle(&cycle));
                        uint8_t payload[2] = {(uint8_t)(ms & 0xFF), (uint8_t)(ms >> 8)};
                        trigger_link_send(rx.peer, LINK_MSG_FIRED, payload, sizeof(payload));
                        ESP_LOGI(TAG, "FIRED in %" PRIu16 " ms (msg_id %u)", ms, frame.msg_id);
                    } else {
                        /* Not ARMED: nothing to release. Told immediately,
                         * rather than left for the reader's own
                         * pending_capture timeout (250 ms) to eventually
                         * report a generic servo-stalled fault for a trap
                         * that was simply never armed. */
                        static const uint8_t reason[] = "not armed";
                        trigger_link_send(rx.peer, LINK_MSG_FIRE_FAILED, reason, sizeof(reason) - 1);
                        ESP_LOGW(TAG, "FIRE ignored: not ARMED");
                    }
                    break;
                }

                case LINK_MSG_DISARM: {
                    trap_cycle_disarm_result_t result = trap_cycle_on_disarm(&cycle);
                    if (result == TRAP_CYCLE_DISARM_RELEASED) {
                        ESP_LOGI(TAG, "DISARM: released, no capture recorded");
                    }
                    break;
                }

                default:
                    ESP_LOGW(TAG, "ignoring message type 0x%02X", frame.msg_type);
                    break;
                }
            }
        }

        if (paired && !peer_liveness_is_alive(&reader_liveness, esp_timer_get_time())) {
            /* Same rule as apps/reader/main.c's check_release_liveness(),
             * the other direction: a reader that has gone quiet must not
             * keep this device claiming "paired" -- see peer_liveness.h. */
            paired = false;
            ESP_LOGW(TAG, "reader stopped answering: no longer paired");
        }

        /* Push the new state the moment it actually changes -- point 2 of
         * this task's own cycle description ("the trap's state is visible
         * on the station's web page") needs this to happen well inside
         * apps/reader/main.c's own 5 s HEARTBEAT cadence, not only on the
         * next keepalive PING up to PEER_LIVENESS_KEEPALIVE_PERIOD_MS
         * (30 s) later. Comparing against `before`, captured at the top of
         * this pass, means this fires at most once per transition, not
         * once per tick while ARMING. */
        if (paired && trap_cycle_state(&cycle) != before) {
            send_release_state(reader_mac);
        }
    }
}
