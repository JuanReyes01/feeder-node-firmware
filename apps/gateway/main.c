/* The gateway: bridges the station link between ESP-NOW and USB-serial,
 * so no trap needs Wi-Fi or an access point at all.
 *
 *   trap  <--ESP-NOW-->  gateway  <--USB serial-->  the station
 *   trap  <--ESP-NOW-->  trap (relay)  <--ESP-NOW-->  gateway   (one hop)
 *
 * Why this board exists rather than a Wi-Fi/TCP station link:
 * docs/protocol/messages.md's own two-link table already names the station
 * link's bench transport as "ESP-NOW on the bench, LoRa in the field" -- a
 * gateway is that transport, not a workaround for one that was missing. A
 * Wi-Fi station-link build (STATION_LINK_WIFI, removed once the operator
 * ruled Wi-Fi out as this project's transport) forced the reader to
 * ASSOCIATE with an access point, and once associated, the Wi-Fi driver's
 * own "Home Channel" rule hands that radio's channel to the AP -- which
 * drags the reader's own ESP-NOW channel with it (trigger_link.h's own
 * header comment has the full argument) and can silently strand every
 * other board the moment the AP picks, or changes to, a channel other than
 * TRIGGER_LINK_CHANNEL. If no board ever associates with an AP, nothing can
 * move channels. This board, and apps/reader/main.c's own
 * STATION_LINK_GATEWAY build, are how a reader reaches the station without
 * ever associating with anything -- the permanent architecture, not an
 * alternative to a Wi-Fi build that no longer exists in this repository.
 *
 * ---- Three hard requirements, and how this file keeps each one ------------
 *
 * 1. The station does not change at all. It keeps running `--transport
 *    serial` against this board's USB port, and the bytes on that wire are
 *    byte-identical to what a trap built without STATION_LINK_GATEWAY writes to its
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
 * ---- Never mistaken for a trap -----------------------------------------------
 *
 * Only a gateway answers GATEWAY_HELLO with GATEWAY_PRESENT; a trap that
 * reaches the gateway answers with RELAY_PRESENT instead, and a trap takes a
 * gateway over any relay (link_frame.h's own comment on these message
 * types). A message type this board does not recognise is logged and
 * ignored, never answered.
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
 * change. Enabling it would require every board on this channel -- the traps
 * and this one -- to set the same protocol bitmask, the same way
 * they must already all agree on TRIGGER_LINK_CHANNEL.
 *
 * ---- A genuine crash still corrupts the wire, and this board accepts that --
 *
 * Confirmed on real hardware: a task watchdog panic (traced to and fixed --
 * see GATEWAY_LOOP_IDLE_MS's own comment -- as a ROUTINE condition this
 * board must never trigger on its own) still printed its backtrace onto
 * UART0 even in the real, non-GATEWAY_KEEP_LOGS build. The reason is that
 * silence_console_logging() only intercepts esp_log_set_vprintf()'s own
 * hook -- ESP-IDF's task-watchdog and panic handlers print through
 * esp_rom_printf() directly, which bypasses that hook entirely. There is no
 * cheap way to also silence THAT without either disabling the panic
 * handler's own diagnostic output wholesale (losing it during bring-up,
 * exactly when it is needed most) or routing the console to a GPIO this
 * board does not have spare, and this file does neither.
 *
 * DECISION: a genuine, rare crash is allowed to corrupt the wire, and this
 * is accepted rather than fought. Three reasons, together:
 *
 *   1. The one ROUTINE cause this board could produce on its own -- the
 *      main task starving IDLE0 -- is fixed (GATEWAY_LOOP_IDLE_MS below).
 *      What remains is a genuine fault (a real bug, a hardware glitch, a
 *      stack overflow), not a condition normal operation reaches.
 *   2. After a panic, ESP-IDF's default handler reboots this board, which
 *      re-initialises UART0 and resumes framed traffic. The station's own
 *      cobs_stream_feed() (feeder-side FrameStream) already resyncs after
 *      a corrupted block by scanning forward to the next 0x00 delimiter --
 *      exactly the resilience this project already relies on for ANY
 *      corrupted byte on this wire, panic text included. A burst of
 *      decode_errors during and immediately after a crash is not a new
 *      failure mode this file introduces.
 *   3. Trying to suppress it would make a genuinely broken gateway look
 *      like a quiet, healthy one -- worse than a burst of garbage a
 *      station operator can see and a technician can search a crash log
 *      for. The station's own decode_errors climbing IS this board
 *      announcing its own failure, in the one channel it has, honestly.
 *
 * ---- Proposal, not built here: a gateway that can speak for itself --------
 *
 * This board deliberately interprets and synthesizes nothing on a TRAP's
 * behalf (requirement 2). It is nonetheless a box that will sit in a field,
 * unattended, and today has no way to report ITS OWN health once flashed:
 * a wedged UART, a route table stuck at GATEWAY_ROUTE_TABLE_FULL, or a
 * genuine crash loop are all invisible to the station unless a person is
 * watching decode_errors climb and guesses why.
 *
 * PROPOSAL (out of scope for this change -- not implemented): give this
 * board its own node_id (a small, reserved range distinct from any trap's,
 * the same way GATEWAY_NODE_ID below is already distinct from every trap's
 * own compiled-in one) and let it periodically construct and send its OWN
 * STATION_MSG_HEARTBEAT/STATION_MSG_FAULT uplinks -- as ITSELF, never
 * wrapping or attributing them to any trap's node_id, and never in
 * response to, or instead of, a trap's own uplink. This would need: (a) a
 * station-side decision that a HEARTBEAT from a node_id in that reserved
 * range means "the gateway," not a trap -- feeder-field-station's own
 * concern, not this repo's; (b) this board to gain the small pieces of
 * components/station_proto it currently has no reason to link
 * (station_encode_heartbeat/fault) purely to describe itself; and (c) a
 * decision on cadence that does not compete for airtime with real trap
 * traffic. None of this contradicts requirement 2 -- a bridge reporting on
 * ITSELF is not answering on a trap's behalf -- but it is new scope, and
 * this change does not add it.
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
 * distinct from every trap's own node_id (taken from its MAC,
 * components/node_identity, always >= 0x0010): nothing on either link ever keys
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
/* The UART driver's receive ring. It used to be STATION_RX_CHUNK * 4 = 256
 * bytes, with the loop below taking one 64-byte chunk per pass -- and a pass
 * can wait GATEWAY_LOOP_IDLE_MS (20 ms) for radio traffic, while 115200 baud
 * delivers ~230 bytes in that time. By that arithmetic a burst of three or
 * more full SET_TARGETS parts (~205 bytes each on the wire) outruns the ring
 * plus the 128-byte FIFO: bytes are dropped and the COBS frame they belonged
 * to never decodes (worked out 2026-12-07 while raising the list of interest
 * past 78 tags, not seen on the bench -- two parts at a time were). The loop
 * now drains everything buffered every pass, and the ring holds about a
 * third of a second of the line, many times what one 20 ms wait lets in. */
#define STATION_RX_BUFFER  4096

/* How long gateway_main()'s one blocking wait yields for when nothing is
 * pending -- see that function's own call site comment.
 *
 * REGRESSION NOTE, confirmed on real hardware: a previous version of this
 * file paced its loop with `vTaskDelay(pdMS_TO_TICKS(5))` at the BOTTOM of
 * the loop instead of a real blocking receive at the top. That looks like
 * a delay, and it silently was not one: pdMS_TO_TICKS() truncates towards
 * zero, and at this project's FreeRTOS tick rate (100 Hz --
 * portTICK_PERIOD_MS == 10 ms), pdMS_TO_TICKS(5) is exactly 0.
 * vTaskDelay(0)'s own FreeRTOS documentation is explicit that this
 * "will not cause a switch to a lower priority task" -- it only yields to
 * an equal-priority ready task, of which this board's single main task
 * has none, so the call returned immediately, forever, and the loop spun
 * at full speed. IDLE0 -- which the ESP-IDF task watchdog is subscribed to
 * expect a reset from -- never ran, and the watchdog panicked, dumping its
 * backtrace onto this same UART0 every CONFIG_ESP_TASK_WDT_TIMEOUT_S (the
 * exact 5 s cadence a station-side capture showed). Confirmed via
 * xtensa-esp32-elf-addr2line against the crashing firmware.elf: the
 * watchdog's own snapshot caught the main task inside this file's
 * uart_read_bytes() call, consistent with a loop that never blocked long
 * enough anywhere else to be caught doing something different.
 *
 * 20 ms mirrors components/trap_cycle's own TRAP_CYCLE_TICK_MS and clears the >=1-tick floor with
 * margin. See the _Static_assert directly below, which pins that floor at
 * compile time using the real FreeRTOS macro rather than trusting this
 * comment alone to keep it from shrinking back under one tick unnoticed.
 * components/tick_pacing's own host-tested suite pins the general
 * arithmetic rule this note describes, for any future call site in this
 * codebase tempted to make the same choice. */
#define GATEWAY_LOOP_IDLE_MS 20

_Static_assert(pdMS_TO_TICKS(GATEWAY_LOOP_IDLE_MS) >= 1,
               "GATEWAY_LOOP_IDLE_MS must round to at least one real FreeRTOS tick -- "
               "see this constant's own comment for the incident this assertion exists to "
               "make impossible to reintroduce silently");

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

    ESP_ERROR_CHECK(uart_driver_install(STATION_UART, STATION_RX_BUFFER, 0, 0, NULL, 0));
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

    /* NULL: this board never carries an IP, only ESP-NOW -- see
     * trigger_link_init()'s own header comment. */
    ESP_ERROR_CHECK(trigger_link_init(GATEWAY_NODE_ID, NULL));

    ESP_LOGI(TAG, "gateway up: bridging ESP-NOW station traffic to UART0");

    for (;;) {
        trigger_link_rx_t rx;
        /* The ONE blocking call this loop makes, and load-bearing for a
         * reason a previous version of this loop got wrong on real
         * hardware: only its FIRST call this pass waits
         * GATEWAY_LOOP_IDLE_MS for a frame; `first` then flips false, and
         * every further call this pass (more frames already queued, or
         * none) uses timeout 0 -- so there is at most one real wait per
         * pass, "one blocking call paces the whole loop". See GATEWAY_LOOP_IDLE_MS's own
         * comment for why this must be a REAL wait, not merely a
         * nonblocking poll dressed up as one. */
        bool first = true;
        while (trigger_link_receive(&rx, first ? GATEWAY_LOOP_IDLE_MS : 0)) {
            first = false;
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
            /* Anything else (RELAY_PRESENT, a stray GATEWAY_PRESENT from a peer this board never asked)
             * reaches this board too, since ESP-NOW's broadcast address and
             * this board's own MAC both deliver here regardless of intent
             * -- but none of it is this bridge's concern, and it is
             * silently not answered. */
        }

        /* Everything the station has sent since the last pass, not one
         * chunk of it -- see STATION_RX_BUFFER's own comment. Bounded: the
         * line cannot deliver faster than this drains it. */
        uint8_t chunk[STATION_RX_CHUNK];
        int len;
        while ((len = uart_read_bytes(STATION_UART, chunk, sizeof(chunk), 0)) > 0) {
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
        }

        /* No delay here, deliberately: the trigger_link_receive() call at
         * the top of this pass already blocked for up to
         * GATEWAY_LOOP_IDLE_MS if nothing was pending, which is what feeds
         * IDLE0 now -- a second wait here would only add latency to
         * whatever this pass's UART servicing just handled (ARM/
         * SET_TARGETS crossing this exact path) for no further benefit. */
    }
}
