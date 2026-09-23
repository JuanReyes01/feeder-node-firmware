/* Device 1 — reader, phase P0.
 *
 * Listens to the RFID module and prints every tag it reads. Nothing else yet:
 * no SD card, no target list, no radio. The point of this phase is to prove the
 * wire and the frame format on real hardware.
 *
 * The module is never commanded. It pushes a frame whenever it reads a tag, so
 * this only ever receives. See components/rfid_frame for the parser and its
 * host tests.
 */
#include <inttypes.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "rfid_frame.h"

static const char *TAG = "reader";

/* Reader TXD into UART2 RX. Nothing is wired to the module's RXD: see the
 * wiring document. */
#define READER_UART        UART_NUM_2
#define READER_RX_GPIO     27
#define READER_TX_GPIO     UART_PIN_NO_CHANGE
#define READER_BAUD        19200

/* High-side switch that powers the module, standing in for the original
 * firmware's RFID_EN. Harmless when the module is on a bench supply. */
#define READER_POWER_GPIO  25

/* The module's LED output. It pulses when the module reads a tag, so watching
 * it tells us whether the reader is alive and seeing the animal even when the
 * serial side is misbehaving. Two independent witnesses beat one. */
#define READER_LED_GPIO    4

/* A 12-byte frame takes about 7 ms at 19200 8E1, so a read that comes back
 * empty after this long is real silence on the line, not a gap inside a frame.
 * Modbus RTU delimits frames exactly that way. */
#define READER_IDLE_MS     50

#define RX_CHUNK           64

/* Bring-up probe, before the UART takes the pin.
 *
 * An idle serial line is held HIGH by whoever drives it, and a disconnected pin
 * just follows whatever internal pull is enabled. Reading the level once with
 * the internal pull-down and once with the pull-up separates the two cases
 * without a multimeter:
 *
 *   pulldown=1            something external holds the line high  -> wired, idle
 *   pulldown=0 pullup=1   the pin only follows the internal pull  -> nothing there
 *   edges > 0             the line is moving                      -> data is flowing
 */
static void probe_rx_line(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << READER_RX_GPIO,
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_DISABLE,
    };

    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&io));
    vTaskDelay(pdMS_TO_TICKS(20));
    int with_pulldown = gpio_get_level(READER_RX_GPIO);

    io.pull_up_en = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&io));
    vTaskDelay(pdMS_TO_TICKS(20));
    int with_pullup = gpio_get_level(READER_RX_GPIO);

    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&io));

    int last = gpio_get_level(READER_RX_GPIO);
    int edges = 0;
    int64_t deadline = esp_timer_get_time() + 1000000; /* one second */
    while (esp_timer_get_time() < deadline) {
        int now = gpio_get_level(READER_RX_GPIO);
        if (now != last) {
            edges++;
            last = now;
        }
    }

    ESP_LOGI(TAG, "probe GPIO%d: pulldown=%d pullup=%d edges=%d in 1 s",
             READER_RX_GPIO, with_pulldown, with_pullup, edges);

    if (edges > 0) {
        ESP_LOGI(TAG, "the line is moving: the module is transmitting");
    } else if (with_pulldown == 1) {
        ESP_LOGI(TAG, "held high with no traffic: wired and idle, module silent");
    } else if (with_pullup == 1) {
        ESP_LOGW(TAG, "the pin only follows its own pull: nothing is driving GPIO%d",
                 READER_RX_GPIO);
    } else {
        ESP_LOGW(TAG, "the line is held low: check polarity and the module's ground");
    }
}

/* Every safe pin the reader's TXD could plausibly have landed on. Excluded:
 * 0/2/12/15 (strapping), 6-11 (flash), 25 (this firmware drives it), 34-39 (no
 * internal pulls, so this test cannot classify them). */
static const int SCAN_PINS[] = {4, 5, 13, 14, 16, 17, 18, 19, 21, 22, 23, 26, 27, 32, 33};

/* Finds the wire. A serial transmitter holds its line HIGH when idle and drags
 * it around when it talks, so the pin it is connected to stops obeying the
 * internal pulls. Anything else floats. */
static void scan_for_the_transmitter(void)
{
    ESP_LOGI(TAG, "scanning for a driven line...");

    for (size_t i = 0; i < sizeof(SCAN_PINS) / sizeof(SCAN_PINS[0]); i++) {
        int pin = SCAN_PINS[i];
        gpio_config_t io = {
            .pin_bit_mask = 1ULL << pin,
            .mode = GPIO_MODE_INPUT,
            .intr_type = GPIO_INTR_DISABLE,
        };

        io.pull_up_en = GPIO_PULLUP_DISABLE;
        io.pull_down_en = GPIO_PULLDOWN_ENABLE;
        ESP_ERROR_CHECK(gpio_config(&io));
        vTaskDelay(pdMS_TO_TICKS(5));
        int pd = gpio_get_level(pin);

        io.pull_up_en = GPIO_PULLUP_ENABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&io));
        vTaskDelay(pdMS_TO_TICKS(5));
        int pu = gpio_get_level(pin);

        io.pull_up_en = GPIO_PULLUP_DISABLE;
        io.pull_down_en = GPIO_PULLDOWN_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&io));

        if (pd == 1) {
            ESP_LOGW(TAG, "GPIO%d is held HIGH from outside -- this looks like the TXD", pin);
        } else if (pu == 0) {
            ESP_LOGW(TAG, "GPIO%d is held LOW from outside", pin);
        }
    }

    ESP_LOGI(TAG, "scan done: any pin not listed above is floating");
}

static void reader_uart_init(void)
{
    const uart_config_t config = {
        .baud_rate = READER_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_EVEN, /* the 'E' in 8E1, easy to miss */
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(READER_UART, RX_CHUNK * 4, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(READER_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(READER_UART, READER_TX_GPIO, READER_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

static void reader_power_on(void)
{
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << READER_POWER_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    ESP_ERROR_CHECK(gpio_set_level(READER_POWER_GPIO, 1));
}

static volatile uint32_t led_edges = 0;

static void IRAM_ATTR led_isr(void *arg)
{
    (void)arg;
    led_edges++;
}

static void watch_reader_led(void)
{
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << READER_LED_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(READER_LED_GPIO, led_isr, NULL));
    ESP_LOGI(TAG, "watching the module's LED on GPIO%d", READER_LED_GPIO);
}

static void log_tag(const uint8_t tag[RFID_TAG_BYTES], uint32_t count)
{
    char hex[RFID_TAG_BYTES * 2 + 1];
    for (int i = 0; i < RFID_TAG_BYTES; i++) {
        snprintf(&hex[i * 2], 3, "%02X", tag[i]);
    }
    ESP_LOGI(TAG, "tag=%s count=%" PRIu32, hex, count);
}

void app_main(void)
{
    ESP_LOGI(TAG, "P0: listening to the reader on GPIO%d, %d baud 8E1",
             READER_RX_GPIO, READER_BAUD);

    scan_for_the_transmitter();
    reader_power_on();
    probe_rx_line();
    watch_reader_led();
    reader_uart_init();

    rfid_frame_parser_t parser;
    rfid_frame_init(&parser, RFID_DEFAULT_DEVICE_ID);

    uint8_t chunk[RX_CHUNK];
    uint8_t tag[RFID_TAG_BYTES];
    uint32_t tags = 0;
    uint32_t quiet_periods = 0;
    uint32_t last_led_edges = 0;

    for (;;) {
        int len = uart_read_bytes(READER_UART, chunk, sizeof(chunk),
                                  pdMS_TO_TICKS(READER_IDLE_MS));
        if (len <= 0) {
            /* The line went quiet: drop anything half-assembled so a truncated
             * frame cannot swallow the next one. */
            rfid_frame_reset(&parser);

            /* The LED is the module's own report. If it blinks while the serial
             * line stays quiet, the reader works and the wiring does not. */
            uint32_t edges = led_edges;
            if (edges != last_led_edges) {
                ESP_LOGI(TAG, "the module's LED moved: %" PRIu32 " edges", edges);
                last_led_edges = edges;
            }

            if (++quiet_periods % 200 == 0) {
                ESP_LOGI(TAG, "alive, tags so far: %" PRIu32 ", LED edges: %" PRIu32,
                         tags, edges);
            }
            continue;
        }

        quiet_periods = 0;

        /* P0 is a bring-up phase: show the raw bytes too. If they arrive but
         * never become a tag, the problem is the baud, the parity or the
         * device address — and only the raw dump can tell us which. */
        char hex[RX_CHUNK * 3 + 1];
        int n = len < RX_CHUNK ? len : RX_CHUNK;
        for (int i = 0; i < n; i++) {
            snprintf(&hex[i * 3], 4, "%02X ", chunk[i]);
        }
        ESP_LOGI(TAG, "rx %d bytes: %s", len, hex);

        for (int i = 0; i < len; i++) {
            if (rfid_frame_feed(&parser, chunk[i], tag)) {
                log_tag(tag, ++tags);
            }
        }
    }
}
