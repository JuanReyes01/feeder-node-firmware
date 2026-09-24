/* Device 2 — release, phase P1.
 *
 * Waits for its paired reader and moves the servo. It holds no tag list, no
 * clock and no opinion: if a FIRE arrives, the reader already decided.
 *
 * `paired` means "a reader answered recently", not "a reader once existed":
 * components/peer_liveness tracks the last frame heard from a reader, and
 * this board falls back to UNPAIRED if that reader stops answering, the
 * same way apps/reader/main.c falls back on this board -- see
 * peer_liveness.h for why both directions need the same rule.
 *
 * The servo runs off its own 4xAA pack; only the PWM signal and a shared
 * ground cross from this board to it.
 */
#include <inttypes.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "link_frame.h"
#include "peer_liveness.h"
#include "status_led.h"
#include "trigger_link.h"

static const char *TAG = "release";

#define NODE_ID             2

#define SERVO_GPIO          26
#define SERVO_FREQ_HZ       50
#define SERVO_PERIOD_US     (1000000 / SERVO_FREQ_HZ)
#define SERVO_MIN_US        500
#define SERVO_MAX_US        2400
#define LEDC_DUTY_RES       LEDC_TIMER_14_BIT
#define LEDC_SPEED_MODE     LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL        LEDC_CHANNEL_0

/* Trap geometry, in degrees, carried over from the two-button prototype. */
#define ANGLE_REST          70
#define ANGLE_FIRED         0

/* How long to stay fired before returning to rest, so the bench can fire again
 * without a person resetting it. The real trap is reset on site. */
#define RESET_AFTER_MS      3000

/* Onboard LED on most ESP32 DevKit v1 boards. wiring.md reserves exactly this
 * pin for the release's status LED, and this file's only other pin is
 * SERVO_GPIO (26) -- GPIO2 is free. Overridable from the build, matching
 * apps/reader's STATUS_LED_GPIO. */
#ifndef STATUS_LED_GPIO
#define STATUS_LED_GPIO     2
#endif

/* This device has no armed state of its own -- it only ever waits and moves
 * a servo on command. Pairing here means "a reader is in contact now": set
 * the moment a PING or FIRE arrives (see the switch in release_main()
 * below), and cleared the moment peer_liveness_is_alive() says that reader
 * has gone quiet. Before this fix this was set once, on the first PING, and
 * never cleared again -- this device's own status LED then claimed "paired"
 * indefinitely, which was "heard a reader once", not "in contact now". */
static bool paired = false;
static peer_liveness_t reader_liveness;

static uint32_t angle_to_pulse_us(int angle)
{
    if (angle < 0) {
        angle = 0;
    } else if (angle > 180) {
        angle = 180;
    }
    return SERVO_MIN_US + ((uint32_t)angle * (SERVO_MAX_US - SERVO_MIN_US)) / 180;
}

static void servo_write(int angle)
{
    uint32_t duty = ((uint64_t)angle_to_pulse_us(angle) << 14) / SERVO_PERIOD_US;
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

    servo_write(ANGLE_REST);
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

/* One decision, one write, once per loop pass -- no task, no timer.
 *
 * This device is never ARMED: STATUS_LED_ARMED is a real mode in the shared
 * component, but reusing it here for "paired" would let the release's LED
 * claim the one thing the reader's solid light actually means -- the trap is
 * primed to fire -- which is never true of this board. IDLE ("alive and
 * waiting") is the honest read once paired, and it keeps solid-on meaning
 * exactly one thing across both devices sitting at the same trap. */
static void update_status_led(void)
{
    status_led_mode_t mode = paired ? STATUS_LED_IDLE : STATUS_LED_UNPAIRED;
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    gpio_set_level(STATUS_LED_GPIO, status_led_is_on(mode, now_ms) ? 1 : 0);
}

/* Moves the arm and reports how long the movement took to command. */
static uint16_t fire_servo(void)
{
    int64_t started = esp_timer_get_time();
    servo_write(ANGLE_FIRED);
    return (uint16_t)((esp_timer_get_time() - started) / 1000);
}

void release_main(void)
{
    ESP_LOGI(TAG, "P1: waiting for a reader to tell me to fire");

    servo_init();
    status_led_gpio_init();

#ifdef RELEASE_SERVO_SELFTEST
    /* Bring-up only: prove the servo, its pack and the PWM wire before anything
     * upstream of them is suspected. servo_init() already parks the arm at
     * ANGLE_REST, but a park is a small move that is easy to miss -- this
     * sweeps rest/fired three times so there is nothing to interpret: either
     * the arm moves or it does not, and whatever is wrong is on this board. */
    for (int i = 0; i < 3; i++) {
        ESP_LOGI(TAG, "selftest %d/3: fired (%d deg)", i + 1, ANGLE_FIRED);
        servo_write(ANGLE_FIRED);
        vTaskDelay(pdMS_TO_TICKS(900));
        ESP_LOGI(TAG, "selftest %d/3: rest  (%d deg)", i + 1, ANGLE_REST);
        servo_write(ANGLE_REST);
        vTaskDelay(pdMS_TO_TICKS(900));
    }
    ESP_LOGI(TAG, "selftest done -- if the arm never moved, the fault is here");
#endif

    ESP_ERROR_CHECK(trigger_link_init(NODE_ID));
    peer_liveness_init(&reader_liveness);

    int64_t fired_at = 0;
    bool fired = false;

    for (;;) {
        update_status_led();

        trigger_link_rx_t rx;
        if (!trigger_link_receive(&rx, 100)) {
            if (fired && (esp_timer_get_time() - fired_at) / 1000 > RESET_AFTER_MS) {
                servo_write(ANGLE_REST);
                fired = false;
                ESP_LOGI(TAG, "back to rest");
            }
            /* Same rule as apps/reader/main.c's check_release_liveness(),
             * the other direction: a reader that has gone quiet must not
             * keep this device claiming "paired" -- see peer_liveness.h. */
            if (paired && !peer_liveness_is_alive(&reader_liveness, esp_timer_get_time())) {
                paired = false;
                ESP_LOGW(TAG, "reader stopped answering: no longer paired");
            }
            continue;
        }

        link_frame_t frame;
        if (!link_frame_decode(rx.raw, rx.len, &frame)) {
            ESP_LOGW(TAG, "a frame arrived that this protocol version cannot read");
            continue;
        }

        if (frame.msg_type == LINK_MSG_PING || frame.msg_type == LINK_MSG_FIRE) {
            /* Either message is proof a reader is here, now -- not only a
             * PING. See peer_liveness.h's own doc comment. */
            paired = true;
            peer_liveness_mark_contact(&reader_liveness, rx.received_us);
        }

        switch (frame.msg_type) {
        case LINK_MSG_PING:
            /* Answer whoever is looking for a release, so the reader learns
             * our MAC without anybody copying it by hand. */
            ESP_LOGI(TAG, "PING from %02X:%02X:%02X:%02X:%02X:%02X",
                     rx.peer[0], rx.peer[1], rx.peer[2], rx.peer[3], rx.peer[4], rx.peer[5]);
            trigger_link_send(rx.peer, LINK_MSG_RELEASE_STATE, NULL, 0);
            break;

        case LINK_MSG_FIRE: {
            uint16_t ms = fire_servo();
            fired_at = esp_timer_get_time();
            fired = true;

            uint8_t payload[2] = {(uint8_t)(ms & 0xFF), (uint8_t)(ms >> 8)};
            trigger_link_send(rx.peer, LINK_MSG_FIRED, payload, sizeof(payload));

            ESP_LOGI(TAG, "FIRED in %" PRIu16 " ms (msg_id %u)", ms, frame.msg_id);
            break;
        }

        default:
            ESP_LOGW(TAG, "ignoring message type 0x%02X", frame.msg_type);
            break;
        }
    }
}
