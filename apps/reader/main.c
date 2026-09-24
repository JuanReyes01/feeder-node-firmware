/* Device 1 — reader, phases P1 + P2.
 *
 * Reads the RFID module and, when a tag matching the (temporary, hardcoded)
 * target passes while the trap is armed, asks its paired release to fire and
 * reports the capture to the station. It then reports how long the trigger
 * path took, from the tag being parsed to the release confirming: the number
 * the trap design rests on and that nobody had until P1.
 *
 * P2 adds the station link: HEARTBEAT/CAPTURED uplink and ARM/DISARM
 * downlink, framed with COBS over the same USB-serial port the board is
 * flashed and console-logged through (UART0) -- see station_uart_init()'s
 * comment for why that is not "free" the way P1's assumption first read.
 *
 * Not here yet: the SD record and SET_TARGETS (a real target list).
 *
 * The RFID module is never commanded. It pushes a frame whenever it reads a
 * tag, so that path only ever receives. See components/rfid_frame for the
 * parser and its host tests, and components/station_proto for the station
 * link's payloads and armed-state machine, host-tested the same way.
 */
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "cobs.h"
#include "link_frame.h"
#include "rfid_frame.h"
#include "station_proto.h"
#include "trigger_link.h"

static const char *TAG = "reader";

#define NODE_ID          1

/* A bird at the feeder produces dozens of reads. Fire once, then hold off. */
#define FIRE_COOLDOWN_MS 5000

static uint8_t release_mac[TRIGGER_LINK_MAC_BYTES];
static bool paired = false;

/* When the tag was parsed. The number that matters is from here to the
 * release's confirmation: everything the animal's presence has to outlast. */
static int64_t tag_seen_us = 0;
static bool awaiting_fired = false;
static int64_t last_fire_us = 0;

/* TEMPORARY: stands in for SET_TARGETS (0x83), which is a later protocol
 * slice (docs/protocol/messages.md) -- a real target list is not built here.
 * This is the actual tag read on the bench during P0 bring-up
 * (docs/hardware/wiring.md), reused so this build can be demoed with a tag
 * already in hand rather than an arbitrary made-up one. */
static const uint8_t TARGET_TAG[RFID_TAG_BYTES] = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06};

static station_node_state_t node_state;
static station_msg_id_seq_t station_msg_ids;
static cobs_stream_t station_rx_stream;
static uint16_t reads_today = 0;
static int64_t last_heartbeat_us = 0;

/* messages.md's own open question #4: the heartbeat interval is not pinned.
 * Five seconds is short enough that "arm, then watch the page confirm on the
 * next beat" reads as immediate in a demo; a fielded, LoRa-linked node would
 * want this much longer to keep airtime under the 1% budget the delivery
 * section describes. Revisit alongside the radio-gateway piece. */
#define STATION_HEARTBEAT_PERIOD_MS 5000

/* Asks whoever is out there to identify itself, so nobody has to copy a MAC
 * address by hand. Pairing this way is a bench convenience; the field version
 * keeps the peer in NVS and encrypts the link. */
static void discover_release(void)
{
    for (int attempt = 0; attempt < 10 && !paired; attempt++) {
        trigger_link_send(TRIGGER_LINK_BROADCAST, LINK_MSG_PING, NULL, 0);

        trigger_link_rx_t rx;
        if (!trigger_link_receive(&rx, 500)) {
            continue;
        }

        link_frame_t frame;
        if (link_frame_decode(rx.raw, rx.len, &frame) &&
            frame.msg_type == LINK_MSG_RELEASE_STATE) {
            memcpy(release_mac, rx.peer, TRIGGER_LINK_MAC_BYTES);
            paired = true;
            ESP_LOGI(TAG, "paired with release %02X:%02X:%02X:%02X:%02X:%02X",
                     release_mac[0], release_mac[1], release_mac[2],
                     release_mac[3], release_mac[4], release_mac[5]);
        }
    }

    if (!paired) {
        ESP_LOGW(TAG, "no release answered: reading tags, firing nothing");
    }
}

/* Returns whether FIRE was actually sent. The caller uses this to decide
 * whether a capture genuinely happened -- CAPTURED's state_after must be the
 * state the trap is really in, not the state a tag read merely asked for
 * (see send_captured()'s comment). */
static bool ask_the_release_to_fire(const uint8_t tag[RFID_TAG_BYTES])
{
    if (!paired) {
        return false;
    }
    if (last_fire_us != 0 &&
        (esp_timer_get_time() - last_fire_us) / 1000 < FIRE_COOLDOWN_MS) {
        return false;
    }

    last_fire_us = esp_timer_get_time();
    awaiting_fired = true;
    trigger_link_send(release_mac, LINK_MSG_FIRE, tag, RFID_TAG_BYTES);
    ESP_LOGI(TAG, "FIRE sent");
    return true;
}

/* Drains whatever the release has said. Called with no wait, from the loop. */
static void service_the_link(void)
{
    trigger_link_rx_t rx;
    while (trigger_link_receive(&rx, 0)) {
        link_frame_t frame;
        if (!link_frame_decode(rx.raw, rx.len, &frame)) {
            continue;
        }

        if (frame.msg_type == LINK_MSG_FIRED && awaiting_fired) {
            int64_t total_us = rx.received_us - tag_seen_us;
            uint16_t servo_ms = frame.payload_len >= 2
                                    ? (uint16_t)(frame.payload[0] | (frame.payload[1] << 8))
                                    : 0;
            ESP_LOGI(TAG, "CONFIRMED: %" PRId64 " us from tag to confirmation "
                          "(servo command %" PRIu16 " ms)", total_us, servo_ms);
            awaiting_fired = false;
        } else if (frame.msg_type == LINK_MSG_FIRE_FAILED) {
            ESP_LOGW(TAG, "the release could not fire");
            awaiting_fired = false;
        }
    }
}

/* The station link rides UART0, the pins already wired to the board's onboard
 * USB-serial bridge -- confirmed against docs/hardware/wiring.md, which wires
 * UART2 to the RFID module and never mentions a second UART pair for device
 * 1. UART0 is also the only UART physically reachable from
 * `feeder-station --serial-device /dev/ttyUSB0`, since that device node *is*
 * the onboard bridge; a remapped UART1 would need its own external adapter,
 * not "plug the board into the laptop's USB" as the POC describes.
 *
 * UART0 is not otherwise free, though: sdkconfig.reader pins
 * CONFIG_ESP_CONSOLE_UART_NUM=0, so every ESP_LOGx call in this file already
 * writes to the same wire. The station's own serial_gateway.py documents
 * exactly why that is a problem, in write_frame()'s comment: two writers on
 * one port "interleave their bytes into one corrupt block on the wire, which
 * no amount of COBS framing on the receiving end could recover from." A log
 * line landing mid-frame is exactly that. silence_console_logging() below
 * exists to make ESP_LOGx a no-op for the rest of this build, so UART0
 * carries the framed protocol and nothing else -- which means the P0
 * bring-up diagnostics (scan_for_the_transmitter, probe_rx_line, the raw hex
 * dump, tag/count logs) still run every boot but no longer produce visible
 * output. See reader_main()'s call site for the trade-off this makes. */
#define STATION_UART       UART_NUM_0
/* Matches sdkconfig.reader's CONFIG_ESP_CONSOLE_UART_BAUDRATE and the
 * station's own serial_gateway.py DEFAULT_BAUDRATE -- a virtual USB-CDC port
 * ignores the value in practice, but keeping it aligned costs nothing and
 * removes one thing to wonder about if that assumption is ever wrong. */
#define STATION_BAUD       115200
#define STATION_RX_CHUNK   64

static void station_uart_init(void)
{
    const uart_config_t config = {
        .baud_rate = STATION_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(STATION_UART, STATION_RX_CHUNK * 4, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(STATION_UART, &config));
    /* UART_PIN_NO_CHANGE on every line: this keeps whatever pins the console
     * driver already set up (GPIO1 TX / GPIO3 RX on a WROOM devkit), which is
     * the point -- the station link reuses the console's own wire. */
    ESP_ERROR_CHECK(uart_set_pin(STATION_UART, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

/* Installed via esp_log_set_vprintf() so every ESP_LOGx call in this build
 * becomes a no-op instead of a write to UART0. See station_uart_init()'s
 * comment for why the two cannot share the wire. */
static int silence_console_logging(const char *fmt, va_list args)
{
    (void)fmt;
    (void)args;
    return 0;
}

static void send_station_frame(uint8_t msg_type, const uint8_t *payload, uint8_t payload_len)
{
    const link_frame_t frame = {
        .msg_type = msg_type,
        .node_id = NODE_ID,
        .msg_id = station_msg_id_seq_next(&station_msg_ids),
        /* No ack_required: this slice never retries on one (ACK handling and
         * retransmission are out of scope), so claiming the flag would
         * promise a behaviour this build does not have. */
        .flags = 0,
        .hops = 0,
        .payload_len = payload_len,
        .payload = payload,
    };

    uint8_t raw[LINK_FRAME_MAX];
    size_t raw_len = link_frame_encode(&frame, raw);
    if (raw_len == 0) {
        return; /* cannot happen with this file's own fixed-size payloads */
    }

    uint8_t encoded[COBS_MAX_ENCODED_BLOCK_BYTES];
    size_t encoded_len = cobs_encode(raw, raw_len, encoded, sizeof(encoded));
    if (encoded_len == 0) {
        return;
    }

    uart_write_bytes(STATION_UART, (const char *)encoded, encoded_len);
    const uint8_t delimiter = COBS_DELIMITER;
    uart_write_bytes(STATION_UART, (const char *)&delimiter, 1);
}

static void send_heartbeat(void)
{
    const station_heartbeat_t hb = {
        .state = node_state.state,
        .battery_mv = 0,           /* no sensing hardware yet -- the station
                                     * renders this as "sin dato", which is
                                     * the honest read of a node that cannot
                                     * measure its own pack. */
        .clock_epoch = 0,          /* clock_source below says so already */
        .clock_source = STATION_CLOCK_UNSET, /* no RTC read on this board yet */
        .targets_version = 0,      /* SET_TARGETS is a later slice */
        .reads_today = reads_today,
        .last_read_epoch = 0,      /* clock is unset: cannot honestly time a read */
    };

    uint8_t payload[STATION_HEARTBEAT_PAYLOAD_BYTES];
    size_t len = station_encode_heartbeat(&hb, payload, sizeof(payload));
    send_station_frame(STATION_MSG_HEARTBEAT, payload, (uint8_t)len);
}

static void maybe_send_heartbeat(void)
{
    int64_t now = esp_timer_get_time();
    if (last_heartbeat_us != 0 &&
        (now - last_heartbeat_us) / 1000 < STATION_HEARTBEAT_PERIOD_MS) {
        return;
    }
    last_heartbeat_us = now;
    send_heartbeat();
}

/* state_after is node_state.state, read back after station_node_state_mark_fired()
 * already ran in the caller -- not hardcoded to STATION_STATE_FIRED here, so
 * this line cannot drift from whatever the state machine actually decided,
 * which is exactly the mistake messages.md warns the station no longer
 * tolerates ("the station now reads that field rather than assuming FIRED"). */
static void send_captured(const uint8_t tag[RFID_TAG_BYTES])
{
    station_captured_t cap;
    memcpy(cap.tag, tag, RFID_TAG_BYTES);
    cap.epoch = 0; /* clock is unset, same reasoning as HEARTBEAT above */
    cap.state_after = node_state.state;

    uint8_t payload[STATION_CAPTURED_PAYLOAD_BYTES];
    size_t len = station_encode_captured(&cap, payload, sizeof(payload));
    send_station_frame(STATION_MSG_CAPTURED, payload, (uint8_t)len);
}

/* Drains whatever the station has sent, with no wait, from the loop -- same
 * shape as service_the_link() above. ARM/DISARM are the only downlink types
 * this slice understands; everything else (ACK included) is dropped
 * silently, as scoped. */
static void service_station_link(void)
{
    uint8_t chunk[STATION_RX_CHUNK];
    int len = uart_read_bytes(STATION_UART, chunk, sizeof(chunk), 0);
    if (len <= 0) {
        return;
    }

    for (int i = 0; i < len; i++) {
        uint8_t frame_buf[COBS_MAX_FRAME_BYTES];
        size_t frame_len = 0;
        if (!cobs_stream_feed(&station_rx_stream, chunk[i], frame_buf, sizeof(frame_buf), &frame_len)) {
            continue;
        }

        link_frame_t frame;
        if (!link_frame_decode(frame_buf, frame_len, &frame)) {
            continue;
        }
        if (frame.node_id != NODE_ID && frame.node_id != LINK_BROADCAST_NODE_ID) {
            continue; /* addressed to a different node */
        }

        if (frame.msg_type == STATION_MSG_ARM) {
            station_arm_t arm;
            if (station_decode_arm(frame.payload, frame.payload_len, &arm)) {
                /* expires_epoch is ignored: TIME_SYNC is out of scope, so
                 * this node has no clock to expire against yet -- an ARM
                 * with an expiry behaves exactly like one with none. */
                (void)arm;
                station_node_state_arm(&node_state);
            }
        } else if (frame.msg_type == STATION_MSG_DISARM) {
            if (station_decode_disarm(frame.payload, frame.payload_len)) {
                station_node_state_disarm(&node_state);
            }
        }
    }
}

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

    /* The pull test comes first on purpose. A floating pin picks up noise and
     * counts thousands of edges, and reporting that as "the module is
     * transmitting" sent this project chasing the wrong wire for an hour. A
     * pin that obeys both internal pulls is connected to nothing, whatever it
     * seems to be doing. */
    if (with_pulldown == 0 && with_pullup == 1) {
        ESP_LOGW(TAG, "GPIO%d follows its own pull: nothing is connected%s",
                 READER_RX_GPIO,
                 edges > 0 ? " -- the edges are noise, not data" : "");
    } else if (edges > 0) {
        ESP_LOGI(TAG, "the line is moving: the module is transmitting");
    } else if (with_pulldown == 1) {
        ESP_LOGI(TAG, "held high with no traffic: wired and idle, module silent");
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

void reader_main(void)
{
    /* Must run before anything else touches a log macro: from here on,
     * ESP_LOGx is a no-op so the station link below has UART0 to itself.
     * This also mutes the P0 bring-up diagnostics that follow
     * (scan_for_the_transmitter, probe_rx_line, the LED-edge report) -- they
     * still run every boot, just silently now. station_uart_init()'s comment
     * has the full reasoning. */
#ifndef READER_DIAG
    esp_log_set_vprintf(silence_console_logging);
    station_uart_init();
#endif
    station_node_state_init(&node_state);
    station_msg_id_seq_init(&station_msg_ids);
    cobs_stream_init(&station_rx_stream);

    ESP_LOGI(TAG, "P0: listening to the reader on GPIO%d, %d baud 8E1",
             READER_RX_GPIO, READER_BAUD);

    scan_for_the_transmitter();
    reader_power_on();
    probe_rx_line();
    watch_reader_led();
    reader_uart_init();

    ESP_ERROR_CHECK(trigger_link_init(NODE_ID));
    discover_release();

    rfid_frame_parser_t parser;
    rfid_frame_init(&parser, RFID_DEFAULT_DEVICE_ID);

    uint8_t chunk[RX_CHUNK];
    uint8_t tag[RFID_TAG_BYTES];
    uint32_t tags = 0;
    uint32_t quiet_periods = 0;
    uint32_t last_led_edges = 0;

    for (;;) {
        service_the_link();
#ifndef READER_DIAG
        service_station_link();
        maybe_send_heartbeat();
#endif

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
                tag_seen_us = esp_timer_get_time();
                log_tag(tag, ++tags);
                reads_today++;

                /* The gate this whole protocol slice exists for: a disarmed
                 * trap that reads a target tag does not fire. Matching the
                 * (temporary, hardcoded) target first would fire on an
                 * unarmed trap; checking armed first is what makes a
                 * DISARM'd node inert against every tag, target or not. */
                if (station_node_state_is_armed(&node_state) &&
                    memcmp(tag, TARGET_TAG, RFID_TAG_BYTES) == 0) {
                    if (ask_the_release_to_fire(tag)) {
                        /* Only now is the trap genuinely fired: FIRE was
                         * actually sent, not merely requested (see
                         * ask_the_release_to_fire()'s comment). If it was not
                         * -- unpaired, or still in cooldown from a moment
                         * ago -- the trap is still truthfully ARMED, and no
                         * CAPTURED is sent, because nothing was captured. */
                        station_node_state_mark_fired(&node_state);
                        send_captured(tag);
                    }
                }
            }
        }
    }
}
