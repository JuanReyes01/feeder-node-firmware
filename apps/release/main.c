/* Device 2 — release, phase P1.
 *
 * Waits for its paired reader and moves the servo. It holds no tag list, no
 * clock and no opinion: if a FIRE arrives, the reader already decided.
 *
 * The servo runs off its own 4xAA pack; only the PWM signal and a shared
 * ground cross from this board to it.
 */
#include <inttypes.h>
#include <string.h>

#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "link_frame.h"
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
    ESP_ERROR_CHECK(trigger_link_init(NODE_ID));

    int64_t fired_at = 0;
    bool fired = false;

    for (;;) {
        trigger_link_rx_t rx;
        if (!trigger_link_receive(&rx, 100)) {
            if (fired && (esp_timer_get_time() - fired_at) / 1000 > RESET_AFTER_MS) {
                servo_write(ANGLE_REST);
                fired = false;
                ESP_LOGI(TAG, "back to rest");
            }
            continue;
        }

        link_frame_t frame;
        if (!link_frame_decode(rx.raw, rx.len, &frame)) {
            ESP_LOGW(TAG, "a frame arrived that this protocol version cannot read");
            continue;
        }

        switch (frame.msg_type) {
        case LINK_MSG_PING:
            /* Answer whoever is looking for a release, so the reader learns our
             * MAC without anybody copying it by hand. */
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
