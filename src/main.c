#include <stdbool.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "trap";

/* Servo signal on GPIO26. Servo V+ comes from the external 5V supply,
 * with ground common to the ESP32. */
#define SERVO_GPIO          26

/* Buttons wired between the pin and GND, using the internal pull-up.
 * Idle level is high, pressed level is low. */
#define BUTTON_ARM_GPIO     32
#define BUTTON_TRIGGER_GPIO 33

/* Onboard LED on most ESP32 devkits. Off while idle, blinking while the
 * trap arms, solid once armed, off again after it fires. */
#define LED_GPIO            2

#define SERVO_FREQ_HZ       50
#define SERVO_PERIOD_US     (1000000 / SERVO_FREQ_HZ)
#define SERVO_MIN_US        500
#define SERVO_MAX_US        2400

#define LEDC_DUTY_RES       LEDC_TIMER_14_BIT
#define LEDC_SPEED_MODE     LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL        LEDC_CHANNEL_0

/* Main loop period. Everything below is expressed in ticks of this. */
#define TICK_MS             20

/* Trap geometry, in degrees. */
#define ANGLE_REST          70  /* position held on boot, before arming  */
#define ANGLE_ARMED         0   /* full left: the servo's mechanical end */
#define ANGLE_FIRED         70  /* release: a full sweep back to rest     */

/* Arming speed: degrees advanced per tick. 1 deg / 20 ms keeps the load
 * gentle so the arm does not slam into the wall. */
#define ARM_STEP_DEG        1

/* Debounce: how many consecutive equal samples make a level official. */
#define DEBOUNCE_TICKS      2

/* LED blink half-period, in ticks, while arming. */
#define LED_BLINK_TICKS     5

/* Diagnostic pin scan. Every safe, pull-up capable GPIO that the trap
 * does not already use, watched so a stray ground touch is identifiable.
 * Excluded: 0/2/12/15 (strapping), 1/3 (UART), 6-11 (flash),
 * 26 (servo), 34-39 (no internal pull-up), 32/33 (the buttons). */
static const gpio_num_t SCAN_PINS[] = {
    GPIO_NUM_4,  GPIO_NUM_5,  GPIO_NUM_13, GPIO_NUM_14, GPIO_NUM_16,
    GPIO_NUM_17, GPIO_NUM_18, GPIO_NUM_19, GPIO_NUM_21, GPIO_NUM_22,
    GPIO_NUM_23, GPIO_NUM_25, GPIO_NUM_27,
};
#define SCAN_COUNT (sizeof(SCAN_PINS) / sizeof(SCAN_PINS[0]))

/* How many past reset reasons to keep in NVS. Survives power loss, which
 * is the only way to see a brownout that happened off USB. */
#define BOOT_LOG_LEN        8

typedef enum {
    TRAP_IDLE,    /* resting, not armed                */
    TRAP_ARMING,  /* travelling towards ANGLE_ARMED    */
    TRAP_ARMED,   /* holding against the mechanical end */
    TRAP_FIRED,   /* released                          */
} trap_state_t;

typedef struct {
    gpio_num_t pin;
    int level;      /* last debounced level */
    int candidate;  /* level currently being confirmed */
    int count;      /* how many ticks the candidate has held */
} button_t;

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
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_SPEED_MODE,
        .duty_resolution = LEDC_DUTY_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    ledc_channel_config_t channel_cfg = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = LEDC_SPEED_MODE,
        .channel = LEDC_CHANNEL,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_cfg));
}

static const char *reset_reason_name(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external pin";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
    }
}

/* Records why this boot happened, keeping the previous reasons so a
 * brownout that occurred on battery is still readable once back on USB. */
static void boot_log_update(void)
{
    nvs_handle_t nvs;
    uint8_t history[BOOT_LOG_LEN] = {0};
    size_t len = sizeof(history);
    uint32_t count = 0;

    if (nvs_open("trap", NVS_READWRITE, &nvs) != ESP_OK) {
        ESP_LOGW(TAG, "nvs unavailable, boot history disabled");
        return;
    }

    nvs_get_u32(nvs, "boots", &count);
    nvs_get_blob(nvs, "resets", history, &len);

    for (int i = BOOT_LOG_LEN - 1; i > 0; i--) {
        history[i] = history[i - 1];
    }
    history[0] = (uint8_t)esp_reset_reason();
    count++;

    ESP_ERROR_CHECK(nvs_set_u32(nvs, "boots", count));
    ESP_ERROR_CHECK(nvs_set_blob(nvs, "resets", history, sizeof(history)));
    ESP_ERROR_CHECK(nvs_commit(nvs));
    nvs_close(nvs);

    ESP_LOGI(TAG, "boot #%u, this reset: %s", (unsigned)count,
             reset_reason_name((esp_reset_reason_t)history[0]));
    for (int i = 1; i < BOOT_LOG_LEN; i++) {
        ESP_LOGI(TAG, "  boot -%d: %s", i,
                 reset_reason_name((esp_reset_reason_t)history[i]));
    }
}

/* Three fast blinks at startup. A reboot and a trigger both leave the
 * servo at 90 degrees with the LED dark, so this is what tells them
 * apart with no instruments. */
static void led_boot_signature(void)
{
    for (int i = 0; i < 3; i++) {
        gpio_set_level(LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(80));
        gpio_set_level(LED_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(80));
    }
}

static int scan_levels[SCAN_COUNT];

static void scan_init(void)
{
    for (size_t i = 0; i < SCAN_COUNT; i++) {
        gpio_config_t cfg = {
            .pin_bit_mask = 1ULL << SCAN_PINS[i],
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&cfg));
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    for (size_t i = 0; i < SCAN_COUNT; i++) {
        scan_levels[i] = gpio_get_level(SCAN_PINS[i]);
        if (scan_levels[i] == 0) {
            ESP_LOGW(TAG, "SCAN: GPIO%d is already LOW at boot",
                     (int)SCAN_PINS[i]);
        }
    }
    ESP_LOGI(TAG, "SCAN: watching %d spare pins", (int)SCAN_COUNT);
}

static void scan_poll(void)
{
    for (size_t i = 0; i < SCAN_COUNT; i++) {
        int level = gpio_get_level(SCAN_PINS[i]);
        if (level != scan_levels[i]) {
            scan_levels[i] = level;
            ESP_LOGI(TAG, "SCAN: GPIO%d -> %s", (int)SCAN_PINS[i],
                     level ? "released" : "TOUCHED GROUND");
        }
    }
}

static void led_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    gpio_set_level(LED_GPIO, 0);
}

static void button_init(button_t *button, gpio_num_t pin)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    /* Give the internal pull-up a moment to settle before the first read. */
    vTaskDelay(pdMS_TO_TICKS(10));

    int level = gpio_get_level(pin);
    button->pin = pin;
    button->level = level;
    button->candidate = level;
    button->count = DEBOUNCE_TICKS;

    ESP_LOGI(TAG, "button on GPIO%d starts %s (level=%d)", (int)pin,
             level ? "released" : "PRESSED", level);
}

/* Samples the pin and returns true once per press, on the moment the
 * debounced level goes from released (high) to pressed (low). */
static bool button_pressed(button_t *button)
{
    int sample = gpio_get_level(button->pin);

    if (sample != button->candidate) {
        button->candidate = sample;
        button->count = 0;
        return false;
    }

    if (button->count < DEBOUNCE_TICKS) {
        button->count++;
        if (button->count == DEBOUNCE_TICKS && button->candidate != button->level) {
            button->level = button->candidate;
            ESP_LOGI(TAG, "gpio%d -> %s", (int)button->pin,
                     button->level ? "released" : "pressed");
            return button->level == 0;
        }
    }
    return false;
}

/* Placeholder for a real end-stop. With no feedback the servo simply
 * travels to its mechanical end; wire a limit switch here to stop the
 * arming sweep the moment the arm reaches the wall. */
static bool wall_reached(int angle)
{
    return angle <= ANGLE_ARMED;
}

void app_main(void)
{
    button_t arm_button;
    button_t trigger_button;

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    led_init();
    led_boot_signature();
    boot_log_update();
    servo_init();
    button_init(&arm_button, BUTTON_ARM_GPIO);
    button_init(&trigger_button, BUTTON_TRIGGER_GPIO);
    scan_init();

    trap_state_t state = TRAP_IDLE;
    bool led_on = false;
    int led_ticks = 0;
    int angle = ANGLE_REST;
    servo_write(angle);

    ESP_LOGI(TAG, "servo on GPIO%d, arm button on GPIO%d, trigger on GPIO%d, "
             "led on GPIO%d", SERVO_GPIO, BUTTON_ARM_GPIO, BUTTON_TRIGGER_GPIO,
             LED_GPIO);
    ESP_LOGI(TAG, "state=IDLE angle=%d", angle);

    while (true) {
        scan_poll();

        bool arm_press = button_pressed(&arm_button);
        bool trigger_press = button_pressed(&trigger_button);

        if (arm_press && state != TRAP_ARMING) {
            state = TRAP_ARMING;
            ESP_LOGI(TAG, "state=ARMING from angle=%d", angle);
        }

        switch (state) {
        case TRAP_ARMING:
            if (wall_reached(angle)) {
                angle = ANGLE_ARMED;
                servo_write(angle);
                state = TRAP_ARMED;
                ESP_LOGI(TAG, "state=ARMED angle=%d", angle);
                break;
            }
            angle -= ARM_STEP_DEG;
            if (angle < ANGLE_ARMED) {
                angle = ANGLE_ARMED;
            }
            servo_write(angle);
            break;

        case TRAP_ARMED:
            if (trigger_press) {
                angle = ANGLE_FIRED;
                servo_write(angle);
                state = TRAP_FIRED;
                ESP_LOGI(TAG, "state=FIRED angle=%d", angle);
            }
            break;

        case TRAP_IDLE:
        case TRAP_FIRED:
            break;
        }

        /* Blink while arming, hold steady once armed, dark otherwise. */
        if (state == TRAP_ARMING) {
            if (++led_ticks >= LED_BLINK_TICKS) {
                led_ticks = 0;
                led_on = !led_on;
            }
        } else {
            led_ticks = 0;
            led_on = (state == TRAP_ARMED);
        }
        gpio_set_level(LED_GPIO, led_on);

        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}
