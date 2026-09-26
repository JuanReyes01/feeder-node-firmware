/* Device 3 -- gateway: bridges the station link between ESP-NOW and
 * USB-serial, so no trap and no reader needs Wi-Fi or an access point at
 * all.
 *
 *   reader  <--ESP-NOW-->  release        (the trigger link, untouched)
 *   reader  <--ESP-NOW-->  gateway  <--USB serial-->  the station
 *
 * Why this board exists rather than reusing STATION_LINK_WIFI:
 * docs/protocol/messages.md's own two-link table already names the station
 * link's bench transport as "ESP-NOW on the bench, LoRa in the field" -- a
 * gateway is that transport, not a workaround for one that was missing. The
 * Wi-Fi build it sits alongside forces the reader to ASSOCIATE with an
 * access point, and once associated, the Wi-Fi driver's own "Home Channel"
 * rule hands that radio's channel to the AP -- which drags the reader's own
 * ESP-NOW channel with it (trigger_link.h's own header comment has the
 * full argument) and can silently strand the release the moment the AP
 * picks, or changes to, a channel other than TRIGGER_LINK_CHANNEL. If no
 * board ever associates with an AP, nothing can move channels. This board,
 * and apps/reader/main.c's own STATION_LINK_GATEWAY build, are how a reader
 * reaches the station without ever associating with anything.
 *
 * ---- Three hard requirements, and how this file keeps each one ------------
 *
 * 1. The station does not change at all. It keeps running `--transport
 *    serial` against this board's USB port, and the bytes on that wire are
 *    byte-identical to what a reader on env:reader14 already writes to its
 *    own UART0: apps/reader/main.c's send_station_frame() calls the exact
 *    same link_frame_encode() it always did, unconditionally, before
 *    branching on transport -- see that function's own comment. This
 *    board's only job on the inbound (trap -> station) side is
 *    cobs_encode()-ing those SAME bytes and writing them here, on ITS OWN
 *    UART0, instead of the reader writing them on ITS.
 *
 * 2. This board interprets nothing. It never calls a station_decode_*() or
 *    station_encode_*() function, never constructs a link_frame_t of its
 *    own to answer on a trap's behalf (LINK_MSG_GATEWAY_PRESENT's own empty
 *    payload is the one message type this board originates, and it answers
 *    for ITSELF, not for any trap), never dedups, and never rewrites
 *    msg_id. The one field it reads off a frame is node_id -- and only to
 *    decide where an outbound (station -> trap) frame goes; see
 *    handle_downlink_from_station() below and gateway_route.h for the full
 *    argument.
 *
 * 3. COBS belongs only on the USB hop. ESP-NOW already delivers whole
 *    packets -- ESP-NOW frames received here (handle_uplink_from_trap()
 *    below) are forwarded to UART0 raw-then-cobs_encode()'d exactly once,
 *    right here, never cobs_encode()'d a second time on the way in; frames
 *    sent back out over ESP-NOW (handle_downlink_from_station() below)
 *    carry the bytes cobs_stream_feed() already decoded off the USB byte
 *    stream, never re-encoded for the radio hop. See components/cobs's own
 *    header comment ("fine over ESP-NOW... but not over USB-CDC") and
 *    test/test_gateway_route's own
 *    test_the_radio_hop_carries_the_frame_raw_and_only_the_usb_hop_is_
 *    cobs_encoded, which pins this exact contract on the host.
 *
 * ---- 1:N on the radio, 1:1 on the wire -------------------------------------
 *
 * R6 wants at least ten traps; one gateway serves all of them, but there is
 * exactly one USB-serial port and exactly one `feeder-station --transport
 * serial` process on the other end of it. gateway_route.h's own table is
 * the entire answer to "which trap does this outbound frame belong to":
 * this file never keeps its own copy of that logic, and never invents a
 * destination gateway_route_resolve() did not hand back -- see
 * handle_downlink_from_station() below for what each of its three outcomes
 * means here, in particular GATEWAY_ROUTE_DEST_UNKNOWN, which this file
 * refuses to paper over by broadcasting.
 *
 * ---- Never mistaken for a release, never mistaken by one ------------------
 *
 * A reader's discover_release() broadcasts LINK_MSG_PING and pairs with
 * whoever answers LINK_MSG_RELEASE_STATE; a trap that mistook this board
 * for its release -- or mistook a release for this board -- is the worst
 * confusion this system has (a trap that thinks the gateway will fire its
 * net). This file never implements a case for LINK_MSG_PING, and never
 * emits LINK_MSG_RELEASE_STATE: link_frame.h's own comment on
 * LINK_MSG_GATEWAY_HELLO/_PRESENT explains why four distinct message types,
 * not a shared pair, are what keeps both directions safe without needing to
 * change apps/release/main.c at all -- its own `default:` case already
 * logs and ignores anything this board sends it.
 *
 * ---- A reboot's honest consequences ----------------------------------------
 *
 * This board's route table (gateway_route_t) is RAM only -- see
 * gateway_route.h's own header comment for why that is the right call, not
 * an oversight. A reboot forgets every node_id -> MAC mapping; each trap's
 * own next HEARTBEAT (at most STATION_HEARTBEAT_PERIOD_MS later,
 * apps/reader/main.c) relearns it. A downlink addressed to a node_id not
 * yet relearned in that window is refused honestly (see
 * handle_downlink_from_station()), never misrouted. Separately, and not
 * this board's problem to fix: `msg_id` restarts at 1 on every NODE's own
 * boot (a trap's, not this board's), and the station dedups uplinks by
 * `(node_id, msg_id)` -- this board never touches msg_id in either
 * direction (requirement 2 above), so a trap's own reboot behaves
 * IDENTICALLY through this bridge as it already does over USB-serial or
 * Wi-Fi; a GATEWAY REBOOT changes nothing about any trap's own msg_id
 * sequence at all, only this board's route table.
 *
 * ---- Long Range, deliberately not enabled here -----------------------------
 *
 * WIFI_PROTOCOL_LR (docs/design.md's own P5 answer to R1, usable because
 * every device here is an ESP32) is out of scope for this change, and
 * nothing here precludes it: trigger_link_init() already owns the one
 * esp_wifi_set_protocol() call site any board would need to add it at, and
 * this board asks for nothing else from the Wi-Fi driver that LR mode would
 * change. Enabling it would require every board on this channel -- reader,
 * release, and this one -- to set the same protocol bitmask, the same way
 * they must already all agree on TRIGGER_LINK_CHANNEL.
 */
#include <inttypes.h>
#include <stdarg.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "cobs.h"
#include "gateway_route.h"
#include "link_frame.h"
#include "station_proto.h"
#include "trigger_link.h"

static const char *TAG = "gateway";

/* This board's own trigger-link identity -- arbitrary, and deliberately
 * distinct from every trap's own compiled-in NODE_ID (reader=1, release=2,
 * and any future trap uses its own >= 1): nothing on either link ever keys
 * routing on THIS value (gateway_route_h's own table keys on the SENDER's
 * MAC and the INNER station frame's own node_id, never on this outer
 * envelope's node_id), so 0 costs nothing and reads, in a packet capture,
 * as plainly not any trap. */
#define GATEWAY_NODE_ID 0

/* Requirement 3's own worst case, pinned at compile time rather than
 * trusted from link_frame.h's comment alone: the largest station-protocol
 * frame this codebase produces today (STATION_MSG_READS, a full 17-read
 * batch) must still fit as an OPAQUE payload inside the outer
 * LINK_MSG_STATION_UPLINK/_DOWNLINK envelope this file and
 * apps/reader/main.c wrap it in -- see link_frame.h's own comment on these
 * four message types. If either budget ever grows past this, this
 * assertion fails the build instead of silently truncating a READS uplink
 * on the bench. */
_Static_assert(LINK_HEADER_BYTES + STATION_READS_MAX_PAYLOAD_BYTES <= LINK_PAYLOAD_MAX,
               "the largest station-protocol frame must still fit as an opaque payload "
               "inside the gateway's outer trigger-link envelope");

/* Same wire as apps/reader/main.c's own default (non-Wi-Fi, non-gateway)
 * build: UART0, the pins already wired to this board's onboard USB-serial
 * bridge, 115200 8N1 -- see that file's own station_uart_init() comment for
 * why these values are not independently chosen here. This board's ENTIRE
 * purpose is this wire: unlike the reader, there is no second role (no RFID
 * module, no servo) UART0 could otherwise be free for. */
#define STATION_UART       UART_NUM_0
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
    ESP_ERROR_CHECK(uart_set_pin(STATION_UART, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

#ifndef GATEWAY_KEEP_LOGS
/* Same problem apps/reader/main.c's own silence_console_logging() exists
 * for, on THIS board instead: sdkconfig.gateway pins UART0 as the console,
 * and this board's entire purpose is putting the framed station protocol
 * on that same wire -- the two cannot share it any more than they could on
 * the reader (serial_gateway.py's own write_frame() comment on why an
 * interleaved log line is an unrecoverable corrupt block, not a cosmetic
 * one). GATEWAY_KEEP_LOGS is this board's own bring-up escape hatch,
 * matching apps/reader/main.c's READER_KEEP_LOGS -- use it on the bench,
 * with the station disconnected, never on a build whose UART0 actually
 * reaches feeder-station. */
static int silence_console_logging(const char *fmt, va_list args)
{
    (void)fmt;
    (void)args;
    return 0;
}
#endif /* GATEWAY_KEEP_LOGS */

static gateway_route_t routes;
static cobs_stream_t station_rx_stream;

/* One inbound ESP-NOW frame, already decoded by the caller. Learns the
 * node_id -> MAC mapping (requirement 2's one field this board reads), then
 * forwards the ORIGINAL station-protocol frame -- frame->payload,
 * unparsed, exactly what apps/reader/main.c's link_frame_encode() produced
 * -- onto UART0, COBS-encoded and delimited: requirement 1's byte-identity
 * argument, requirement 3's "COBS only on the USB hop". Never called for
 * anything other than LINK_MSG_STATION_UPLINK; the caller filters that. */
static void handle_uplink_from_trap(const link_frame_t *frame, const uint8_t peer[TRIGGER_LINK_MAC_BYTES])
{
    gateway_route_learn_result_t r = gateway_route_learn(&routes, frame->node_id, peer);
    if (r == GATEWAY_ROUTE_LEARNED_REPLACED) {
        /* Either a board was physically replaced (the wanted case) or two
         * boards are misconfigured with the same node_id (a real defect
         * this table cannot itself tell apart from the first case) -- see
         * gateway_route.h's own header comment. Logged, not fatal: the
         * newest claimant is who this table now believes, and station
         * traffic keeps flowing either way. */
        ESP_LOGW(TAG, "node_id %u now maps to a different MAC (board replaced, or a duplicate node_id)",
                 (unsigned)frame->node_id);
    } else if (r == GATEWAY_ROUTE_TABLE_FULL) {
        /* Fails loudly, per gateway_route.h's own contract: this trap's
         * uplink is still forwarded below (this board never drops station
         * traffic just because it could not also remember where the trap
         * is), but nothing addressed BACK to this node_id can be routed
         * until a slot frees up -- there is no slot to evict without
         * silently forgetting a trap this table already knew, which
         * gateway_route_learn() itself already refused to do. */
        ESP_LOGE(TAG, "route table full: node_id %u cannot be remembered, its downlink will be undeliverable",
                 (unsigned)frame->node_id);
    }

    if (frame->payload_len == 0 || frame->payload == NULL) {
        return; /* nothing to forward -- cannot happen for a well-formed STATION_UPLINK */
    }

    uint8_t encoded[COBS_MAX_ENCODED_BLOCK_BYTES];
    size_t encoded_len = cobs_encode(frame->payload, frame->payload_len, encoded, sizeof(encoded));
    if (encoded_len == 0) {
        return; /* cannot happen: frame->payload_len is bounded by LINK_PAYLOAD_MAX above */
    }

    uart_write_bytes(STATION_UART, (const char *)encoded, encoded_len);
    const uint8_t delimiter = COBS_DELIMITER;
    uart_write_bytes(STATION_UART, (const char *)&delimiter, 1);
}

/* One frame decoded off the USB-serial COBS stream -- frame_buf/frame_len
 * are the exact bytes the station's own link_frame_encode() produced,
 * about to be forwarded as an opaque LINK_MSG_STATION_DOWNLINK payload.
 * decoded_frame is only ever consulted for its node_id (requirement 2); its
 * msg_type, payload, everything else is neither read nor needed here. */
static void handle_downlink_from_station(const link_frame_t *decoded_frame,
                                          const uint8_t *frame_buf, size_t frame_len)
{
    uint8_t mac[TRIGGER_LINK_MAC_BYTES];
    gateway_route_dest_kind_t dest = gateway_route_resolve(&routes, decoded_frame->node_id, mac);

    switch (dest) {
    case GATEWAY_ROUTE_DEST_BROADCAST:
        /* messages.md's own "the target list is shared by the whole
         * network" case (SET_TARGETS) -- every trap on the channel gets
         * it, by design, not because this node_id's mapping was unknown. */
        trigger_link_send(TRIGGER_LINK_BROADCAST, LINK_MSG_STATION_DOWNLINK, frame_buf, (uint8_t)frame_len);
        break;
    case GATEWAY_ROUTE_DEST_UNICAST:
        trigger_link_send(mac, LINK_MSG_STATION_DOWNLINK, frame_buf, (uint8_t)frame_len);
        break;
    case GATEWAY_ROUTE_DEST_UNKNOWN:
        /* Say so, never broadcast it, never drop it in silence -- the
         * task's own explicit requirement. "Say so" is this board's own
         * log here, which the real (non-GATEWAY_KEEP_LOGS) build silences
         * on this same UART0 for the same reason every other console line
         * is silenced -- this board has no OTHER channel back to an
         * operator, and requirement 2 forbids inventing a station-protocol
         * FAULT frame to say it on this trap's behalf. The honest
         * mitigation is that this window is normally short: every trap
         * re-announces its own node_id via HEARTBEAT at least every
         * apps/reader/main.c STATION_HEARTBEAT_PERIOD_MS, so an unknown
         * node_id right after this board's own boot self-heals within
         * that period. */
        ESP_LOGE(TAG, "downlink for node_id %u: no known MAC -- dropping, not broadcasting",
                 (unsigned)decoded_frame->node_id);
        break;
    }
}

void gateway_main(void)
{
    /* Same ordering argument as apps/reader/main.c's own silence call site:
     * must run before anything else touches a log macro, so the framed
     * protocol has UART0 to itself from the first byte this board ever
     * receives from the station. */
#ifndef GATEWAY_KEEP_LOGS
    esp_log_set_vprintf(silence_console_logging);
#endif
    station_uart_init();

    gateway_route_init(&routes);
    cobs_stream_init(&station_rx_stream);

    /* NULL: this board never carries an IP, only ESP-NOW -- the same
     * argument trigger_link_init()'s own header comment and
     * apps/release/main.c's call site already make for the release. A
     * gateway has no more use for a Wi-Fi STA netif than a release does. */
    ESP_ERROR_CHECK(trigger_link_init(GATEWAY_NODE_ID, NULL));

    ESP_LOGI(TAG, "gateway up: bridging ESP-NOW station traffic to UART0");

    for (;;) {
        trigger_link_rx_t rx;
        while (trigger_link_receive(&rx, 0)) {
            link_frame_t frame;
            if (!link_frame_decode(rx.raw, rx.len, &frame)) {
                /* A frame from a MAC that never sent a decodable one: no
                 * node_id to learn, nothing well-formed to forward. Dropped,
                 * the same as every other transport in this codebase drops
                 * a block that fails link_frame_decode(). */
                continue;
            }

            if (frame.msg_type == LINK_MSG_GATEWAY_HELLO) {
                /* Answers for ITSELF, never for a trap -- see this file's
                 * own header comment on why this is the one message type
                 * this board originates. Empty payload: existence is the
                 * whole message, the same as the trigger link's own PING
                 * carries none. */
                trigger_link_send(rx.peer, LINK_MSG_GATEWAY_PRESENT, NULL, 0);
            } else if (frame.msg_type == LINK_MSG_STATION_UPLINK) {
                handle_uplink_from_trap(&frame, rx.peer);
            }
            /* Anything else (LINK_MSG_FIRE/FIRED/PING/RELEASE_STATE/DISARM,
             * a stray GATEWAY_PRESENT from a peer this board never asked)
             * reaches this board too, since ESP-NOW's broadcast address and
             * this board's own MAC both deliver here regardless of intent
             * -- but none of it is this bridge's concern, and it is
             * silently not answered, the same discipline
             * apps/release/main.c's own `default:` case already applies to
             * whatever IT does not recognise. */
        }

        uint8_t chunk[STATION_RX_CHUNK];
        int len = uart_read_bytes(STATION_UART, chunk, sizeof(chunk), 0);
        for (int i = 0; i < len; i++) {
            uint8_t frame_buf[COBS_MAX_FRAME_BYTES];
            size_t frame_len = 0;
            if (!cobs_stream_feed(&station_rx_stream, chunk[i], frame_buf, sizeof(frame_buf), &frame_len)) {
                continue;
            }

            link_frame_t frame;
            if (!link_frame_decode(frame_buf, frame_len, &frame)) {
                /* Malformed: no node_id this board can trust enough to
                 * route by. Dropped -- there is no reverse channel to the
                 * station for "your own frame did not decode" that would
                 * not itself require interpreting station-protocol bytes
                 * this board has no business parsing (requirement 2). */
                continue;
            }
            handle_downlink_from_station(&frame, frame_buf, frame_len);
        }

        /* Neither drain above blocks: this paces the loop so it yields to
         * the scheduler (and feeds the watchdog) instead of spinning at
         * 100% CPU between an ESP-NOW frame and a UART byte, the same
         * reason apps/release/main.c's own main loop is paced by
         * trigger_link_receive()'s timeout. This board polls two
         * independent sources each pass, so a single blocking receive
         * cannot serve as that pacing the way it does there -- an explicit,
         * short delay does instead. */
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
