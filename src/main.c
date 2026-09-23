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

/* A 12-byte frame takes about 7 ms at 19200 8E1, so a read that comes back
 * empty after this long is real silence on the line, not a gap inside a frame.
 * Modbus RTU delimits frames exactly that way. */
#define READER_IDLE_MS     50

#define RX_CHUNK           64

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

    reader_power_on();
    reader_uart_init();

    rfid_frame_parser_t parser;
    rfid_frame_init(&parser, RFID_DEFAULT_DEVICE_ID);

    uint8_t chunk[RX_CHUNK];
    uint8_t tag[RFID_TAG_BYTES];
    uint32_t tags = 0;
    uint32_t quiet_periods = 0;

    for (;;) {
        int len = uart_read_bytes(READER_UART, chunk, sizeof(chunk),
                                  pdMS_TO_TICKS(READER_IDLE_MS));
        if (len <= 0) {
            /* The line went quiet: drop anything half-assembled so a truncated
             * frame cannot swallow the next one. */
            rfid_frame_reset(&parser);
            if (++quiet_periods % 200 == 0) {
                ESP_LOGI(TAG, "alive, tags so far: %" PRIu32, tags);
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
