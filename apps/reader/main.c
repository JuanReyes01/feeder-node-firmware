/* Device 1 — reader, phases P1 + P2.
 *
 * Reads the RFID module and, when a tag on the node's own target list
 * passes while the trap is armed, asks its paired release to fire. That
 * list is not compiled in: it arrives over SET_TARGETS (0x83), is
 * reassembled and held by components/target_list (host-tested on its own),
 * and survives a reboot in NVS -- see restore_targets_from_nvs()/
 * persist_targets_after_set_targets() below, and target_list.h's own header
 * comment for why NVS, not RAM-only, was the right call: a node that
 * reboots in the field and cannot reach the station must report the list it
 * genuinely holds, never a version it has silently lost. A capture is
 * reported to the station only once the release confirms it
 * fired (components/pending_capture) -- not the instant FIRE is sent, which
 * this bench's own P0 bring-up found reported captures for a servo that
 * never moved. An unconfirmed fire is reported as a FAULT instead
 * (STATION_FAULT_SERVO_STALLED), and a release that stops answering at all
 * is reported the same way (STATION_FAULT_RELEASE_UNREACHABLE,
 * components/peer_liveness) rather than keeping the trap shown as armed.
 *
 * P2 adds the station link: HEARTBEAT/CAPTURED/FAULT uplink and ARM/DISARM
 * downlink, framed with COBS over the same USB-serial port the board is
 * flashed and console-logged through (UART0) -- see station_uart_init()'s
 * comment for why that is not "free" the way P1's assumption first read.
 *
 * The architecture consequence of the arm/fire cycle landing on device 2
 * (components/trap_cycle): THIS FILE NO LONGER DECIDES WHETHER THE TRAP IS
 * ARMED. Before that cycle existed, node_state's `armed` bit was this
 * file's own flag, flipped by an ARM/DISARM downlink. That can no longer be
 * true -- the trap is armed because the release's servo is physically
 * holding against its stop, and only the release can know that. So:
 *
 *   - apply_release_state() mirrors whatever LINK_MSG_RELEASE_STATE last
 *     reported into node_state, by calling the same
 *     station_node_state_arm()/disarm()/mark_fired() this file already had
 *     -- their own FIRED/FAULT guards, unchanged, are what stop a stale or
 *     reordered mirror update from clobbering a fault already reported or a
 *     capture already confirmed.
 *   - ARM can no longer arm anything: no downlink can stand in for a person
 *     placing the cord. Silently dropping it was rejected -- the operator's
 *     command would then sit "pending" on the station's page forever, the
 *     same stale, unexplained state docs/pending.md already names as this
 *     project's worst failure shape -- so it is answered with a FAULT
 *     uplink instead (STATION_FAULT_ARM_REQUIRES_PRESENCE), the one uplink
 *     channel this firmware has that actually reaches the operator.
 *   - DISARM is now real: forwarded to the release over the trigger link
 *     (LINK_MSG_DISARM), which releases the mechanism -- without recording
 *     a capture -- rather than this file merely flipping a local bit while
 *     a wound servo keeps stalling against its stop.
 *
 * READER_LOCAL_SERVO (a new build, alongside STATION_LINK_GATEWAY above,
 * the same additive way): the servo signal was physically rewired from the
 * release board's own PWM pin onto THIS
 * board's GPIO26 -- one ESP32 is now the whole trap, and arming is a
 * command from the station instead of a button at the feeder. Every
 * paragraph above describes the two-board split and is otherwise
 * unaffected: docs/design.md 3.1's two-board design, apps/release/main.c
 * and the ESP-NOW trigger link all keep building and behaving exactly as
 * they do without this flag. With it:
 *
 *   - This file owns components/trap_cycle directly (local_cycle below)
 *     instead of mirroring a RELEASE_STATE report: ticked, swept, and
 *     synced into node_state once per loop pass (local_trap_sync_node_
 *     state(), components/local_trap) -- the same mapping
 *     apply_release_state() already used, now against a local cycle
 *     instead of a wire byte.
 *   - ARM starts the sweep (local_trap_on_arm(), calling
 *     trap_cycle_on_arm_press() -- UNGUARDED, allows a re-arm from FIRED)
 *     in place of STATION_FAULT_ARM_REQUIRES_PRESENCE; DISARM releases
 *     locally (local_trap_on_disarm()) in place of forward_disarm_to_
 *     release(). This answers messages.md's open question #3 ("can a
 *     fired trap be re-armed remotely") for this configuration: yes.
 *   - A target tag drives trap_cycle_on_fire() against the local cycle
 *     directly, synchronously, in the same pass the tag was read -- no
 *     ESP-NOW round trip, no pending_capture (trap_cycle's own ARMED-only
 *     guard already refuses a second fire while FIRED).
 *   - check_release_liveness() never reports STATION_FAULT_RELEASE_
 *     UNREACHABLE in this build: there is no remote release to lose. See
 *     components/local_trap's own header comment for why this is a
 *     host-tested invariant, not merely an absence of code that happens to
 *     never trigger.
 *   - The SD write and its fsync (sd_record_append() below) are completely
 *     untouched by any of this, on purpose: this board's servo now shares
 *     this board's own power rail, and docs/design.md 3.1's own reasoning
 *     for the two-board split ("a firing servo cannot sag anything the
 *     reader depends on") no longer holds here by construction -- a
 *     mid-sweep brownout can still cost this line in flight, exactly as
 *     before, but never more than that.
 *
 * Not here yet: VISIT, the collapsed station-facing summary docs/design.md
 * 3.3 describes -- "a feeding animal produces dozens of reads per visit; the
 * node collapses them into one visit event". This change is the other half
 * of that same design rule: the raw record underneath it, one line per
 * read, on the reader's own SD card. See sd_try_mount()/sd_record_append()
 * below and components/sd_record's own header comment for the format and
 * the argument for it.
 *
 * This change adds the reader's real clock: an Adalogger FeatherWing
 * (PCF8523 RTC over I2C) on SDA/SCL. HEARTBEAT's clock_epoch/clock_source
 * and last_read_epoch are filled from it instead of the zeros P2 sent, an
 * incoming TIME_SYNC (0x85) sets it, and a chip that has never been set --
 * or whose reading fails components/pcf8523's own plausibility check --
 * reports clock_source = unset rather than dressing up its 2000-01-01
 * default as a real timestamp. See refresh_rtc()/current_epoch()/set_rtc()
 * below for the I2C half; the BCD conversion and the plausibility rule
 * themselves are components/pcf8523, host-tested on their own. The SD
 * record uses this same clock, and is honest about it in exactly the same
 * way: a read taken before the RTC is trustworthy is marked unset on the
 * card, never given a plausible-looking epoch.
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
#include <unistd.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/sdspi_host.h"
#include "driver/uart.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "nvs.h"
#include "nvs_flash.h"

#include "cobs.h"
#include "hello_announce.h"
#include "node_identity.h"
#include "link_frame.h"
#include "local_trap.h"
#include "pcf8523.h"
#include "peer_liveness.h"
#include "pending_capture.h"
#include "reads_batch.h"
#include "rfid_frame.h"
#include "sd_record.h"
#include "servo_pwm.h"
#include "station_proto.h"
#include "status_led.h"
#include "target_list.h"
#include "trap_cycle.h"
#include "trigger_link.h"

/* The ESP-NOW/USB-gateway station-link build. Additive: the default build
 * (no STATION_LINK_GATEWAY) keeps talking to the station over the
 * USB-serial UART0 path exactly as before -- see this file's own header
 * comment on why a bench link and a field link are both real requirements
 * this firmware must serve, not a replacement of one by the other. No new
 * includes are needed here: trigger_link.h, link_frame.h and cobs.h are
 * already included above, and this build reuses all three exactly as the
 * trigger link itself already does. */

/* The single-board trap build: this board's GPIO26 now carries the servo
 * PWM signal that used to leave this board entirely over ESP-NOW -- see
 * this file's own header comment. driver/ledc.h is the one new include this
 * adds; everything else (trap_cycle.h, local_trap.h, servo_pwm.h) is
 * already included above, unconditionally, since apply_release_state()
 * (the two-board build's own mirror) already needed trap_cycle.h and now
 * shares its mapping with this build through local_trap.h. */
#ifdef READER_LOCAL_SERVO
#include "driver/ledc.h"
#include "trap_calibration.h"
#endif /* READER_LOCAL_SERVO */

static const char *TAG = "reader";

/* Who this trap is on the station link: taken from the board's own MAC at boot
 * (components/node_identity), so every trap runs the same firmware and
 * introduces itself. A bench build can still force one with -DTRAP_NODE_ID
 * (not -DNODE_ID: every app is compiled into every image, and
 * apps/release/main.c defines its own NODE_ID). */
static uint16_t self_node_id;

static void choose_node_id(void)
{
#ifdef TRAP_NODE_ID
    self_node_id = TRAP_NODE_ID;
#else
    uint8_t mac[NODE_IDENTITY_MAC_BYTES];
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    self_node_id = node_identity_from_mac(mac);
#endif
}

#ifndef READER_LOCAL_SERVO
/* A bird at the feeder produces dozens of reads. Fire once, then hold off.
 * Only ask_the_release_to_fire() uses this: the single-board build's own
 * gate is trap_cycle's ARMED-only guard on trap_cycle_on_fire() instead --
 * see that call site's own comment for why a cooldown timer is not needed
 * there. */
#define FIRE_COOLDOWN_MS 5000
#endif /* READER_LOCAL_SERVO */

static uint8_t release_mac[TRIGGER_LINK_MAC_BYTES];
static bool paired = false;
static peer_liveness_t release_liveness;

#ifdef STATION_LINK_GATEWAY
/* The gateway this build's station link rides -- discovered the same way
 * release_mac above is (a broadcast probe, then whoever answers), tracked
 * with its own peer_liveness_t rather than reusing release_liveness: the
 * two peers are unrelated, and a gateway going quiet must never be
 * confused with a release going quiet (or vice versa) by check_release_
 * liveness() below, which only ever looks at release_liveness. See
 * discover_gateway()'s and maybe_ping_for_gateway()'s own comments. */
static uint8_t gateway_mac[TRIGGER_LINK_MAC_BYTES];
static bool gateway_paired = false;
static peer_liveness_t gateway_liveness;

/* One-hop relaying (link_frame.h's LINK_MSG_RELAY_PRESENT, messages.md's
 * LINK_REPORT), added 2026-12-05. gateway_mac above is this trap's PARENT:
 * the gateway itself, or, while via_relay, another trap that reaches it. A
 * trap that reaches the gateway itself carries up to
 * STATION_LINK_REPORT_MAX_CHILDREN others (relay_children); one that goes
 * through a relay carries nobody, so there is never a second hop. Build with
 * -DTRAP_NO_RELAY for a trap that must never carry anyone. */
static bool via_relay = false;
static uint16_t parent_node_id = 0;   /* the relay's node_id; 0 for the gateway */
static int8_t parent_rssi = 0;        /* dBm of the last frame from the parent */
static int64_t parent_contact_us = 0; /* when the parent was last heard */
/* An offer heard while looking for a way to the station. Taken only when no
 * gateway answered within RELAY_OFFER_WAIT_MS: direct always wins. */
static int64_t relay_offer_us = 0;
static uint8_t relay_offer_mac[TRIGGER_LINK_MAC_BYTES];
static uint16_t relay_offer_node_id;
static int8_t relay_offer_rssi;
typedef struct {
    bool used;
    uint16_t node_id;
    uint8_t mac[TRIGGER_LINK_MAC_BYTES];
    int8_t rssi;     /* dBm of its last frame */
    uint16_t frames; /* relayed for it since the last LINK_REPORT */
    int64_t last_us;
} relay_child_t;
static relay_child_t relay_children[STATION_LINK_REPORT_MAX_CHILDREN];
static bool link_report_due = false; /* the link changed: report at once */
static int64_t last_link_report_us = 0;

#define GATEWAY_KEEPALIVE_MS  10000 /* ping the parent; it answers */
#define PARENT_SILENCE_MS     35000 /* three pings unanswered: the parent is gone */
#define PARENT_SEND_FAILURES  3     /* unicasts in a row not acknowledged: gone */
#define RELAY_OFFER_WAIT_MS   1500
#define DIRECT_PROBE_MS       20000 /* through a relay, look for the gateway itself */
#define LINK_REPORT_PERIOD_MS 30000
#define RELAY_CHILD_EXPIRY_MS 60000

static void pair_with(const uint8_t mac[TRIGGER_LINK_MAC_BYTES], bool relay, uint16_t relay_node_id,
                      int8_t rssi, int64_t at_us);
#endif /* STATION_LINK_GATEWAY */

/* When the tag was parsed. The number that matters is from here to the
 * release's confirmation: everything the animal's presence has to outlast. */
static int64_t tag_seen_us = 0;
#ifndef READER_LOCAL_SERVO
static int64_t last_fire_us = 0;
#endif /* READER_LOCAL_SERVO */

/* Tracks the one fire this reader can have in flight at a time, from the
 * moment FIRE is sent to the moment the release confirms it, says it could
 * not, or the timeout runs out -- see components/pending_capture. This is
 * the fix for the bug this repository's bench found: a capture used to be
 * reported the instant FIRE was sent, not when it was confirmed. */
static pending_capture_t capture;

/* Every tag this reader reads, batched for the READS (0x06) uplink -- not
 * only the ones on the target list, closing the gap messages.md's own note
 * on this message names directly: before this change, the uplink only ever
 * mentioned a tag when it fired (send_captured() below). See
 * components/reads_batch's own header comment for the flush rule (17 reads
 * or 3 seconds, whichever comes first, or a clock_trusted change) and for
 * why a reboot losing whatever this struct holds is accepted -- the SD
 * record (sd_record_append() below) is independent and already has every
 * read, written and fsync'd immediately. */
static reads_batch_t reads_batch;

/* A short, fixed bound on how much of a FIRE_FAILED reason (or any other
 * FAULT detail) this app forwards to the station -- generous for anything
 * this codebase actually produces (see send_fault()'s call sites), and
 * small enough that a corrupt or hostile payload_len cannot make a FAULT
 * uplink balloon past what messages.md's 200-byte payload limit allows. */
#define FAULT_DETAIL_MAX 32

/* The node's own target list: reassembled from SET_TARGETS (0x83) downlink
 * parts by components/target_list, host-tested on its own -- see that
 * file's header comment for the reassembly rules (a part twice, a part
 * never arriving, a new version preempting an old reassembly, a
 * deliberately empty list, a list too long to hold) and for why the
 * committed half of this struct is persisted to NVS rather than kept in RAM
 * alone. This is the replacement for the old, compiled-in TARGET_TAG: every
 * call site that used to compare against that constant now asks
 * target_list_contains(&targets, tag) instead. */
static target_list_t targets;

/* NVS: one namespace, one key, holding exactly target_list_serialize()'s own
 * output -- version(2) + count(2) + tag[7] * count. Chosen names are
 * arbitrary; nothing else in this firmware reads or writes this namespace,
 * so there is no collision to guard against, unlike trigger_link.c's own
 * NVS use (Wi-Fi/ESP-NOW's, entirely separate). */
#define TARGETS_NVS_NAMESPACE "targets"
#define TARGETS_NVS_KEY       "list"

/* Restores the committed target list this node held before its last
 * reboot, if any. Called once, after trigger_link_init() has already run
 * nvs_flash_init() (this function does not initialise NVS itself -- it only
 * reads from a partition something else already brought up). A node that
 * has never received SET_TARGETS, or whose NVS entry does not exist yet
 * (ESP_ERR_NVS_NOT_FOUND), is left at target_list_init()'s own honest
 * "nothing yet" state (version 0) -- not an error, just this node's real
 * starting condition. A blob that exists but fails
 * target_list_deserialize()'s own length/count checks (a corrupt or
 * torn write) is treated the same way, for the same reason
 * target_list_deserialize() itself falls back to "no list" rather than a
 * partial guess: an honest "I do not have a list" beats a silently wrong
 * one. */
static void restore_targets_from_nvs(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(TARGETS_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "targets: no NVS entry yet (%s), starting with no list",
                 esp_err_to_name(err));
        return;
    }

    size_t len = 0;
    err = nvs_get_blob(handle, TARGETS_NVS_KEY, NULL, &len);
    if (err != ESP_OK || len == 0) {
        ESP_LOGI(TAG, "targets: NVS read failed (%s), starting with no list",
                 esp_err_to_name(err));
        nvs_close(handle);
        return;
    }

    uint8_t blob[4 + TARGET_LIST_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    if (len > sizeof(blob)) {
        ESP_LOGW(TAG, "targets: stored blob (%u bytes) is larger than this build can hold, ignoring it",
                 (unsigned)len);
        nvs_close(handle);
        return;
    }
    err = nvs_get_blob(handle, TARGETS_NVS_KEY, blob, &len);
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "targets: NVS read failed on the second pass (%s), starting with no list",
                 esp_err_to_name(err));
        return;
    }

    if (target_list_deserialize(&targets, blob, len)) {
        ESP_LOGI(TAG, "targets: restored version %u, %u tags, from NVS",
                 (unsigned)target_list_version(&targets), (unsigned)target_list_count(&targets));
    } else {
        ESP_LOGW(TAG, "targets: stored blob did not pass its own checks, starting with no list");
    }
}

/* Persists the committed target list -- called exactly once, right after
 * target_list_apply_part() returns TARGET_LIST_PART_COMPLETED, in the same
 * scope, before anything else can reboot the board out from under an
 * applied-but-unsaved list. Failure is logged, not fatal: the list is still
 * correctly applied in RAM for this session (target_list_contains() already
 * reflects it), and a reboot before the next successful persist would only
 * cost this one edit, reported honestly by targets_version reverting to
 * whatever NVS still holds -- never a silently wrong list. */
static void persist_targets_after_set_targets(void)
{
    uint8_t blob[4 + TARGET_LIST_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    size_t len = target_list_serialize(&targets, blob, sizeof(blob));
    if (len == 0) {
        ESP_LOGW(TAG, "targets: serialize failed, NVS not updated");
        return;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(TARGETS_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "targets: NVS open for write failed (%s)", esp_err_to_name(err));
        return;
    }
    err = nvs_set_blob(handle, TARGETS_NVS_KEY, blob, len);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "targets: NVS write failed (%s) -- version %u is applied in RAM but not yet durable",
                 esp_err_to_name(err), (unsigned)target_list_version(&targets));
    } else {
        ESP_LOGI(TAG, "targets: version %u, %u tags, persisted to NVS",
                 (unsigned)target_list_version(&targets), (unsigned)target_list_count(&targets));
    }
}

/* NVS: one namespace, one key, a single uint16_t -- see restore_or_init_
 * boot_count() below for what it holds and why. Its own namespace, distinct
 * from TARGETS_NVS_NAMESPACE above, for the same "nothing else reads or
 * writes this" reasoning that comment gives. */
#define BOOT_COUNT_NVS_NAMESPACE "hello"
#define BOOT_COUNT_NVS_KEY       "boot_count"

/* This boot's own boot_count, read once at start-up and never touched
 * again -- see hello_boot_count_next()'s own header comment
 * (components/hello_announce) for what value a fresh part reports and why
 * a value NVS could not read back trustworthily is folded into that same
 * case. Sent in HELLO (send_hello() below); nothing else in this firmware
 * reads it. */
static uint16_t boot_count;

/* Tracks HELLO's own ack-required retry for this boot -- see
 * components/hello_announce's header comment for the full argument this
 * fix exists to make. One instance, matching this firmware's one HELLO per
 * boot, the same "one instance per reader" reasoning pending_capture_t and
 * every other caller-owned state struct in this file already follows. */
static hello_announce_t hello;

/* Reads this node's own boot counter from NVS, increments it once, and
 * writes it straight back -- called once, here, before the main loop, never
 * per message and never per frame: a flash write on every uplink would wear
 * the part out for a counter that only needs to change once a boot
 * (docs/pending.md's own fix asks for exactly this: "boot_count at node
 * start-up").
 *
 * Every failure path below falls back to boot_count = 1 (via
 * hello_boot_count_next(false, 0)) and returns without retrying: NVS not
 * opening, the stored entry not existing (ESP_ERR_NVS_NOT_FOUND, a
 * genuinely fresh part), an existing entry failing its own CRC check, or
 * the write-back itself failing are all treated as "nothing this node can
 * trust", never as a reason to loop, wait, or fail this boot outright.
 * messages.md: "a node never depends on the station to be safe" -- this
 * extends the same rule to NVS: nothing about a HELLO this node cannot yet
 * even construct may delay reader_uart_init(), sd_try_mount(), or anything
 * else this function runs after it returns. A boot_count of 1 reported on
 * every boot because this NVS partition can never be written is a real,
 * visible degradation (the station would see boot 1 forever and could not
 * use it to detect a restart) -- but a silent one is worse, so it is logged,
 * not hidden, and the trap still arms, still fires, and still writes to the
 * SD card exactly as if this function had never been called at all. */
static void restore_or_init_boot_count(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(BOOT_COUNT_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "boot_count: NVS open failed (%s), reporting boot 1 without persisting it",
                 esp_err_to_name(err));
        boot_count = hello_boot_count_next(false, 0);
        return;
    }

    uint16_t stored = 0;
    err = nvs_get_u16(handle, BOOT_COUNT_NVS_KEY, &stored);
    /* ESP_ERR_NVS_NOT_FOUND (a fresh part) and every other error (a failed
     * CRC check on a corrupt entry, a wrong-type entry, a read failure) are
     * folded into the same "nothing to trust" case here -- see
     * hello_boot_count_next()'s own header comment for why that single bool
     * is the right shape for this call, not three separate cases. */
    boot_count = hello_boot_count_next(err == ESP_OK, stored);

    err = nvs_set_u16(handle, BOOT_COUNT_NVS_KEY, boot_count);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "boot_count: failed to persist boot %u (%s) -- HELLO still reports it this "
                      "boot, but a power cut before the next successful write repeats it",
                 (unsigned)boot_count, esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "boot_count: this is boot %u", (unsigned)boot_count);
    }
    nvs_close(handle);
}

static station_node_state_t node_state;
static station_msg_id_seq_t station_msg_ids;
static cobs_stream_t station_rx_stream;

#ifdef READER_LOCAL_SERVO
/* This board's own arm/fire cycle, and the servo that sweeps it -- see this
 * file's own header comment (READER_LOCAL_SERVO paragraph). Declared here,
 * with the rest of this file's globals, rather than down where servo_init()/
 * servo_write() are defined: dispatch_station_frame() (below, but still well
 * before that hardware-setup section) needs it for ARM/DISARM, and C has no
 * forward declaration for a global variable the way it does for a
 * function. */
static trap_cycle_t local_cycle;
/* False only in a TRAP_REQUIRE_CALIBRATION build with no calibration stored:
 * the angles would be guesses, and guessing at a servo is what cost two of
 * them (docs/pending.md). The feeder keeps reading tags; the servo is never
 * driven and ARM is refused. */
static bool trap_calibrated = true;
/* The angles NVS holds (trap_calibration_load/save), -1 while it has none:
 * what CALIBRATION reports to the station. */
static int saved_released = -1;
static int saved_armed = -1;
/* Calibration from the station (CALIBRATE 0x89, messages.md). While true the
 * trap is released and neither arms nor fires; the servo goes only where the
 * station sends it and is left unpowered LOCAL_TRAP_SETTLE_MS later, as in
 * the trap. calibration_angle is -1 until the first MOVE: like
 * apps/calibrate, nothing moves until somebody asks for an angle. */
static bool calibrating;
static int calibration_angle = -1;
static int64_t calibration_moved_us;
static int64_t calibration_last_command_us;
/* A station that dies mid-calibration must not leave the trap out of service
 * for good: with no CALIBRATE for this long, the trap leaves on its own. */
#define CALIBRATION_IDLE_EXIT_US (10LL * 60LL * 1000000LL)
/* Kept here rather than inside the loop so the servo's drive survives a pass:
 * see the tick block for why it is not written unconditionally. */
static int last_servo_angle = -1;
static int64_t last_servo_move_us;
static bool servo_driven;
/* When the last ARM/DISARM was actually applied to local_cycle -- the same
 * "caller owns the clock, component owns the decision" split as
 * last_servo_move_us above, feeding local_trap_servo_should_be_driven()'s
 * own ms_since_command parameter (components/local_trap): a command must
 * restart the drive window even on an angle this firmware already believes
 * is current, which an angle-change clock alone can never see. Zero-
 * initialised like last_servo_move_us -- both clocks read "just happened"
 * for the same few seconds after boot, which is fine: an untouched trap
 * holding its own boot-restored position for one settle window is no
 * different from any other freshly-asserted position. */
static int64_t last_command_us;

/* trap_cycle_tick() moves the arm one TRAP_CYCLE_ARM_STEP_DEG per call, so
 * how often it runs sets the arm speed. On this board it always ran once per
 * loop pass, and a pass took the 50 ms UART wait: 1 degree per 50 ms is the
 * speed the trap was tested at (gentler than the component's own 20 ms). The
 * logic task passes every LOGIC_IDLE_MS or sooner now, so the tick keeps its
 * own clock at that tested speed. */
#define READER_ARM_TICK_MS 50
static int64_t last_cycle_tick_us;

/* NVS: one namespace, two keys -- local_cycle's own (state, angle), the pair
 * local_trap_restore_boot_state() (components/local_trap, host-tested)
 * decides what to do with on the next boot. Its own namespace, distinct from
 * TARGETS_NVS_NAMESPACE and BOOT_COUNT_NVS_NAMESPACE above, for the same
 * "nothing else reads or writes this" reasoning those comments give.
 *
 * Reboots are frequent on this bench (the operator disconnects the cell
 * between tests) -- without this, trap_cycle_init() always yields IDLE at
 * TRAP_CYCLE_ANGLE_REST regardless of what local_cycle held before, the app
 * parks the servo there, and an ARMED trap's own arm physically moves on
 * every reboot: the trap releases, in silence, even though the mechanism's
 * own latch (local_trap_servo_should_be_driven()'s own comment) would
 * otherwise have held it completely untouched. */
#define TRAP_STATE_NVS_KEY_STATE "state"
#define TRAP_STATE_NVS_KEY_MAINTENANCE "maint"

/* Always armed (components/local_trap). DISARM sets maintenance, persisted so
 * a reboot does not re-arm a trap someone is working on; ARM clears it. */
static bool maintenance_disarmed;
static int64_t released_at_us;
static int64_t boot_arm_at_us = -1;
static bool report_interrupted_arm;
static bool have_last_fired_tag;
static uint8_t last_fired_tag[RFID_TAG_BYTES];
static int64_t last_fired_us;

static void set_maintenance(bool on)
{
    maintenance_disarmed = on;
    nvs_handle_t handle;
    if (nvs_open(TRAP_STATE_NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGW(TAG, "trap: maintenance flag not persisted");
        return;
    }
    if (nvs_set_u8(handle, TRAP_STATE_NVS_KEY_MAINTENANCE, on ? 1 : 0) == ESP_OK) {
        nvs_commit(handle);
    }
    nvs_close(handle);
}
#define TRAP_STATE_NVS_KEY_ANGLE "angle"

/* Persists local_cycle's own (state, angle) -- call only when the state has
 * actually changed (every call site below compares trap_cycle_state() from
 * before its own mutating call to after), never per tick: an ARMING sweep
 * changes `angle` every TRAP_CYCLE_TICK_MS and would otherwise wear the part
 * for no reason. NVS wear is not a concern for the handful of real state
 * changes a day this trap sees; it would be for ~70 writes per arming sweep.
 * Failure is logged, not fatal -- the same "still correct in RAM this
 * session" reasoning persist_targets_after_set_targets() above already
 * documents. */
static void persist_trap_state(trap_cycle_state_t state, int angle)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(TRAP_STATE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "trap state: NVS open for write failed (%s), state change not persisted",
                 esp_err_to_name(err));
        return;
    }

    err = nvs_set_u8(handle, TRAP_STATE_NVS_KEY_STATE, (uint8_t)state);
    if (err == ESP_OK) {
        err = nvs_set_i32(handle, TRAP_STATE_NVS_KEY_ANGLE, (int32_t)angle);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "trap state: NVS write failed (%s) -- state %d is applied in RAM but not yet durable",
                 esp_err_to_name(err), (int)state);
    }
}

/* Persists only if trap_cycle_state() actually differs from `before` --
 * every mutating call site below captures that before calling into
 * trap_cycle/local_trap, then calls this. Centralised so "persist on every
 * state change, and only a state change" is one rule, not four separate,
 * possibly-drifting copies of it. */
static void persist_trap_state_if_changed(trap_cycle_state_t before)
{
    if (trap_cycle_state(&local_cycle) != before) {
        persist_trap_state(trap_cycle_state(&local_cycle), trap_cycle_angle(&local_cycle));
    }
}

/* local_trap_on_arm(), plus the persist-on-change this file's own header
 * comment on TRAP_STATE_NVS_NAMESPACE requires. The only door
 * dispatch_station_frame()'s ARM handling below calls -- see local_trap.h's
 * own header comment for why local_trap_on_arm() is the right door and
 * station_node_state_arm() is not. */
static void apply_local_trap_arm(void)
{
    trap_cycle_state_t before = trap_cycle_state(&local_cycle);
    local_trap_on_arm(&local_cycle);
    persist_trap_state_if_changed(before);
    /* A command arrived -- restarts the servo drive window regardless of
     * whether the angle above actually moved (local_trap_servo_should_be_
     * driven()'s own ms_since_command). */
    last_command_us = esp_timer_get_time();
}

/* local_trap_on_disarm(), plus the same persist-on-change. Returns the
 * disarm result so the caller can still log it, same as before. */
static trap_cycle_disarm_result_t apply_local_trap_disarm(void)
{
    trap_cycle_state_t before = trap_cycle_state(&local_cycle);
    trap_cycle_disarm_result_t result = local_trap_on_disarm(&local_cycle);
    persist_trap_state_if_changed(before);
    last_command_us = esp_timer_get_time();
    return result;
}

/* NVS is not otherwise brought up until trigger_link_init() much later in
 * reader_main() (see restore_targets_from_nvs()'s own comment on that
 * ordering) -- too late for this build: the restored (state, angle) must be
 * in local_cycle BEFORE servo_init() parks the servo, which itself runs
 * before the startup pin scan (scan_for_the_transmitter()'s own comment on
 * why that order is load-bearing). This mirrors trigger_link_init()'s own
 * nvs_flash_init()/nvs_flash_erase() recovery exactly
 * (components/trigger_link/trigger_link.c) -- nvs_flash_init() is safe to
 * call twice; the genuine first-time set-up (a fresh part, or one left in a
 * state an old NVS version cannot read) only ever needs doing once, and this
 * simply may be the first call to reach it instead of trigger_link_init(). */
static void nvs_flash_init_for_trap_restore(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

/* This trap's measured angles, if apps/calibrate has stored any. Must run
 * before restore_trap_state_from_nvs(): the boot state's rest angle comes from
 * the geometry this sets. */
static void load_trap_calibration(void)
{
    int released;
    int armed;
    if (trap_calibration_load(&released, &armed)) {
        trap_cycle_set_geometry(released, armed);
        saved_released = released;
        saved_armed = armed;
        ESP_LOGI(TAG, "trap: calibrated, released %d, armed %d", released, armed);
        return;
    }
#ifdef TRAP_REQUIRE_CALIBRATION
    trap_calibrated = false;
    ESP_LOGW(TAG, "trap: NOT calibrated, servo stays off and ARM is refused -- "
                  "flash [env:calibrate] with the latch mounted");
#endif
}

/* Reads whatever this board persisted before its last reboot, if anything,
 * and decides -- via the host-tested local_trap_restore_boot_state() -- what
 * local_cycle should boot into. Called once, here, BEFORE servo_init() parks
 * the servo: the whole point is that the park uses the restored angle, not
 * always TRAP_CYCLE_ANGLE_REST. See nvs_flash_init_for_trap_restore()'s own
 * comment for why NVS has to be brought up here rather than waiting for
 * trigger_link_init().
 *
 * A missing or unreadable entry (ESP_ERR_NVS_NOT_FOUND on a fresh part, or
 * either nvs_get call failing) is folded into "nothing to restore" -- the
 * same honest fallback restore_targets_from_nvs() already uses, and the
 * conservative default local_trap_restore_boot_state() itself falls back to
 * for anything it cannot trust. */
static void restore_trap_state_from_nvs(void)
{
    trap_cycle_init(&local_cycle); /* baseline, in case nothing below overrides it */

    nvs_handle_t handle;
    esp_err_t open_err = nvs_open(TRAP_STATE_NVS_NAMESPACE, NVS_READONLY, &handle);

    bool have_persisted = false;
    uint8_t stored_state = 0;
    int32_t stored_angle = 0;

    if (open_err == ESP_OK) {
        esp_err_t state_err = nvs_get_u8(handle, TRAP_STATE_NVS_KEY_STATE, &stored_state);
        esp_err_t angle_err = nvs_get_i32(handle, TRAP_STATE_NVS_KEY_ANGLE, &stored_angle);
        uint8_t stored_maintenance = 0;
        if (nvs_get_u8(handle, TRAP_STATE_NVS_KEY_MAINTENANCE, &stored_maintenance) == ESP_OK) {
            maintenance_disarmed = stored_maintenance != 0;
        }
        nvs_close(handle);
        have_persisted = (state_err == ESP_OK && angle_err == ESP_OK);
        if (!have_persisted) {
            ESP_LOGI(TAG, "trap state: NVS read failed (state %s, angle %s), starting IDLE at rest",
                     esp_err_to_name(state_err), esp_err_to_name(angle_err));
        }
    } else {
        ESP_LOGI(TAG, "trap state: no NVS entry yet (%s), starting IDLE at rest",
                 esp_err_to_name(open_err));
    }

    if (!trap_calibrated) {
        have_persisted = false; /* a saved angle means nothing without its calibration */
    }

    local_trap_boot_state_t boot = local_trap_restore_boot_state(
        have_persisted, (trap_cycle_state_t)stored_state, (int)stored_angle);

    local_cycle.state = boot.state;
    local_cycle.angle = boot.angle;

    switch (local_trap_boot_action(trap_calibrated, maintenance_disarmed, boot)) {
    case LOCAL_TRAP_BOOT_ARM:
        /* A few seconds in, once Wi-Fi and the reader are up, so the servo's
         * surge does not land on top of the radio's. */
        boot_arm_at_us = 4000000;
        ESP_LOGI(TAG, "trap: always armed -- arming on its own shortly");
        break;
    case LOCAL_TRAP_BOOT_REPORT_INTERRUPTED:
        report_interrupted_arm = true;
        ESP_LOGW(TAG, "trap: the last boot reset while arming -- NOT retrying on its own "
                      "(check the servo supply); ARM from the station tries again");
        break;
    case LOCAL_TRAP_BOOT_STAY:
    default:
        if (maintenance_disarmed) {
            ESP_LOGI(TAG, "trap: disarmed for maintenance, waiting for ARM");
        }
        break;
    }

    /* "state is reported, never assumed" is this project's own rule
     * (docs/protocol/messages.md) -- a restored ARMED is the one exception
     * this has to make, and it must never look identical to an observed one
     * on this console. Distinct log line per local_trap_boot_origin_t,
     * matching the voice restore_targets_from_nvs() already uses ("restored
     * ... from NVS"). Deliberately NOT reflected onto the wire: no new STATE
     * field, no new message -- see this function's own call site in
     * reader_main() for the follow-up this leaves open. */
    switch (boot.origin) {
    case LOCAL_TRAP_BOOT_RESTORED_ARMED:
        ESP_LOGW(TAG, "trap: restored ARMED at angle %d from NVS -- NOT observed this boot; "
                      "if the arm was moved by hand while this board was off, this is wrong",
                 boot.angle);
        break;
    case LOCAL_TRAP_BOOT_RESTORED_FIRED:
        ESP_LOGI(TAG, "trap: restored FIRED from NVS -- the last capture stands, and only a "
                      "person clears it");
        break;
    case LOCAL_TRAP_BOOT_INTERRUPTED_ARMING:
        ESP_LOGW(TAG, "trap: NVS had an interrupted arming sweep -- not over-centre, the cord "
                      "has already fallen, starting IDLE at rest");
        break;
    case LOCAL_TRAP_BOOT_DEFAULT:
    default:
        break; /* already logged above, or genuinely nothing to restore */
    }
}
#endif /* READER_LOCAL_SERVO */

#ifdef STATION_LINK_GATEWAY
/* The one forward declaration in this file. dispatch_station_frame() is
 * defined much further down, next to the other station-link transports'
 * own dispatch call sites (its own header comment explains why: "so both
 * transports... run the exact same dispatch"), and moving it up here would
 * separate it from them for no reason. service_the_link() below is the
 * ONE place a STATION_LINK_GATEWAY build calls it from -- an already-
 * decoded LINK_MSG_STATION_DOWNLINK payload IS a station-protocol
 * link_frame_t, ready for the same dispatch every other transport already
 * uses, and this build's own single tag-reading task has no second
 * FreeRTOS context to hand it to first, so there is no queue to cross and
 * nothing to wait for definition-order elsewhere in the file. */
static void dispatch_station_frame(const link_frame_t *frame);
#endif /* STATION_LINK_GATEWAY */

static uint16_t reads_today = 0;
static int64_t last_heartbeat_us = 0;

/* Epoch of the most recent tag read, honestly zero until the first read
 * that happens while the clock is trustworthy -- see current_epoch()'s own
 * comment. Reported verbatim in HEARTBEAT's last_read_epoch; this file
 * never invents a value here the way it never invents clock_epoch. */
static uint32_t last_read_epoch = 0;

/* messages.md's own open question #4: the heartbeat interval is not pinned.
 * Five seconds is short enough that "arm, then watch the page confirm on the
 * next beat" reads as immediate in a demo; a fielded, LoRa-linked node would
 * want this much longer to keep airtime under the 1% budget the delivery
 * section describes. Revisit alongside the radio-gateway piece. */
#define STATION_HEARTBEAT_PERIOD_MS 5000

#ifndef READER_LOCAL_SERVO
/* Asks whoever is out there to identify itself, so nobody has to copy a MAC
 * address by hand. Pairing this way is a bench convenience; the field version
 * keeps the peer in NVS and encrypts the link.
 *
 * Never called in the READER_LOCAL_SERVO build -- this board's servo is its
 * own GPIO, there is no release to discover, and a broadcast PING that will
 * never be answered is airtime and a boot-time delay spent on nothing. See
 * this file's own header comment and components/local_trap's for the
 * "must not fault for a release that no longer exists" invariant this
 * absence is half of (the other half is check_release_liveness() below). */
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
            peer_liveness_mark_contact(&release_liveness, rx.received_us);
            ESP_LOGI(TAG, "paired with release %02X:%02X:%02X:%02X:%02X:%02X",
                     release_mac[0], release_mac[1], release_mac[2],
                     release_mac[3], release_mac[4], release_mac[5]);
        }
    }

    if (!paired) {
        ESP_LOGW(TAG, "no release answered: reading tags, firing nothing");
    }
}
#endif /* READER_LOCAL_SERVO */

#ifdef STATION_LINK_GATEWAY
/* Same shape as discover_release() above, deliberately: a broadcast probe,
 * whoever answers is the peer, no MAC copied by hand -- but a DIFFERENT
 * message pair (LINK_MSG_GATEWAY_HELLO / LINK_MSG_GATEWAY_PRESENT), never
 * PING/RELEASE_STATE. That is the whole safety argument this file's header
 * comment and link_frame.h's own comment on these four message types make:
 * a release's switch has no case for GATEWAY_HELLO (falls through to its
 * own `default:`, logged and ignored) and apps/gateway/main.c never
 * implements a case for PING -- so a reader running this build can never
 * pair its "fire the net" role with the box bridging its station traffic,
 * whichever one answers first on a shared channel. */
static void discover_gateway(void)
{
    for (int attempt = 0; attempt < 10 && !gateway_paired; attempt++) {
        trigger_link_send(TRIGGER_LINK_BROADCAST, LINK_MSG_GATEWAY_HELLO, NULL, 0);

        trigger_link_rx_t rx;
        if (!trigger_link_receive(&rx, 500)) {
            continue;
        }

        link_frame_t frame;
        if (!link_frame_decode(rx.raw, rx.len, &frame)) {
            continue;
        }
        if (frame.msg_type == LINK_MSG_GATEWAY_PRESENT) {
            pair_with(rx.peer, false, 0, rx.rssi, rx.received_us);
        } else if (frame.msg_type == LINK_MSG_RELAY_PRESENT &&
                   (relay_offer_us == 0 || rx.rssi > relay_offer_rssi)) {
            relay_offer_us = rx.received_us;
            memcpy(relay_offer_mac, rx.peer, TRIGGER_LINK_MAC_BYTES);
            relay_offer_node_id = frame.node_id;
            relay_offer_rssi = rx.rssi;
        }
    }

    if (!gateway_paired && relay_offer_us != 0) {
        /* No gateway in reach, but a trap that reaches it offered to carry
         * this one's station traffic (the strongest offer heard). */
        pair_with(relay_offer_mac, true, relay_offer_node_id, relay_offer_rssi,
                  esp_timer_get_time());
    }

    if (!gateway_paired) {
        /* Not fatal: send_station_frame() below simply drops every station
         * uplink until a gateway is found -- the same "nothing to send to
         * yet" tolerance the Wi-Fi build already has while its own TCP
         * socket is disconnected. maybe_ping_for_gateway() keeps retrying
         * in the background, same cadence as maybe_ping_for_release(). */
        ESP_LOGW(TAG, "no gateway answered: station uplinks will be dropped until one is found");
    }
}
#endif /* STATION_LINK_GATEWAY */

#ifndef READER_LOCAL_SERVO
/* Returns whether FIRE was actually sent. This is *not* whether a capture
 * happened -- ESP-NOW send is not delivery, and delivery is not proof the
 * servo moved. Sending FIRE only starts a pending_capture; whether it
 * becomes a genuine CAPTURED, a FAULT, or nothing at all (a stale/duplicate
 * outcome) is decided later, in service_the_link() and
 * check_pending_capture_timeout(), the moment -- or if -- the release
 * actually answers. Reporting a capture here, on send alone, was the bug
 * this fix closes.
 *
 * Never called in the READER_LOCAL_SERVO build: there is no ESP-NOW round
 * trip to make there, no "did it arrive" to wait on -- the tag-read loop
 * below calls trap_cycle_on_fire() against its own local cycle directly and
 * finds out synchronously, in the same pass. See this file's own header
 * comment (item 4: "a target tag drives the servo directly"). */
static bool ask_the_release_to_fire(const uint8_t tag[RFID_TAG_BYTES])
{
    if (!paired) {
        return false;
    }
    if (last_fire_us != 0 &&
        (esp_timer_get_time() - last_fire_us) / 1000 < FIRE_COOLDOWN_MS) {
        return false;
    }

    int64_t now = esp_timer_get_time();
    if (!pending_capture_begin(&capture, tag, now)) {
        /* A previous fire is still AWAITING confirmation -- see
         * pending_capture.h's own doc comment for why a second, overlapping
         * one is refused rather than started. FIRE_COOLDOWN_MS above
         * already makes this rare in practice (it is far longer than
         * PENDING_CAPTURE_TIMEOUT_US), but this is the state machine's own,
         * independent guarantee, not dependent on that cooldown value. */
        return false;
    }

    last_fire_us = now;
    trigger_link_send(release_mac, LINK_MSG_FIRE, tag, RFID_TAG_BYTES);
    ESP_LOGI(TAG, "FIRE sent");
    return true;
}
#endif /* READER_LOCAL_SERVO */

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

#ifndef STATION_LINK_GATEWAY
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
 * comment for why the two cannot share the wire. Neither this function nor
 * station_uart_init() above has a caller in a STATION_LINK_GATEWAY build --
 * UART0 stays the console the whole time there, since that build's own
 * station traffic never touches it either (it rides ESP-NOW to
 * apps/gateway/main.c instead -- see send_station_frame()'s own
 * STATION_LINK_GATEWAY branch) -- so both are compiled out entirely rather
 * than left as dead code a stray build flag might still warn about. */
static int silence_console_logging(const char *fmt, va_list args)
{
    (void)fmt;
    (void)args;
    return 0;
}
#endif /* !STATION_LINK_GATEWAY */

/* flags is LINK_FLAG_ACK_REQUIRED for HELLO (send_hello() below) and 0 for
 * every other uplink this file sends -- HEARTBEAT, CAPTURED, FAULT and READS
 * still claim no retry behaviour they do not have, exactly as this
 * function's own comment used to say of every uplink before HELLO needed to
 * be the one exception. Returns the msg_id this call assigned, or 0 (never a
 * real value -- station_msg_id_seq_next() starts at 1) if encoding failed,
 * so a caller that needs to track this frame for its own ack (currently only
 * hello_announce_note_sent()) has something to match an incoming ACK's
 * acked_msg_id against. */
static uint16_t send_station_frame(uint8_t msg_type, uint8_t flags, const uint8_t *payload,
                                    uint8_t payload_len)
{
    const uint16_t msg_id = station_msg_id_seq_next(&station_msg_ids);
    const link_frame_t frame = {
        .msg_type = msg_type,
        .node_id = self_node_id,
        .msg_id = msg_id,
        .flags = flags,
        .hops = 0,
        .payload_len = payload_len,
        .payload = payload,
    };

    uint8_t raw[LINK_FRAME_MAX];
    size_t raw_len = link_frame_encode(&frame, raw);
    if (raw_len == 0) {
        return 0; /* cannot happen with this file's own fixed-size payloads */
    }

#ifdef STATION_LINK_GATEWAY
    /* No COBS here, by design: this hop is ESP-NOW, which already delivers
     * whole packets, not a byte stream -- see components/cobs's own header
     * comment for why COBS exists at all ("fine over ESP-NOW... but not
     * over USB-CDC"). raw/raw_len, untouched, becomes the outer
     * LINK_MSG_STATION_UPLINK envelope's payload; apps/gateway/main.c is
     * the one that re-applies COBS, on its OWN USB hop to the station --
     * see this file's header comment ("COBS belongs only on the USB hop")
     * and gateway_route.h's for the full argument. If no gateway has ever
     * answered discover_gateway(), there is nowhere to send this: dropped,
     * same tolerance the Wi-Fi branch below already has while its own TCP
     * socket is disconnected -- the next periodic frame (HEARTBEAT) catches
     * up once one is found. */
    if (gateway_paired) {
        trigger_link_send(gateway_mac, LINK_MSG_STATION_UPLINK, raw, (uint8_t)raw_len);
    }
#else /* !STATION_LINK_GATEWAY */
    uint8_t encoded[COBS_MAX_ENCODED_BLOCK_BYTES];
    size_t encoded_len = cobs_encode(raw, raw_len, encoded, sizeof(encoded));
    if (encoded_len == 0) {
        return 0;
    }

    uart_write_bytes(STATION_UART, (const char *)encoded, encoded_len);
    const uint8_t delimiter = COBS_DELIMITER;
    uart_write_bytes(STATION_UART, (const char *)&delimiter, 1);
#endif /* !STATION_LINK_GATEWAY */
    return msg_id;
}

/* PCF8523 real-time clock (Adalogger FeatherWing), on I2C. SDA/SCL are the
 * FeatherWing's own pins, wired to the reader's default I2C pair -- this
 * change's own wiring table. The FeatherWing already carries 10 kOhm
 * pull-ups on both lines, so this driver does not also turn on the ESP32's
 * internal ones: two pull-ups in parallel only lowers the effective
 * resistance further, which helps nothing at the 100 kHz this driver runs
 * at and is one less thing to reason about if it ever did not. Overridable
 * from the build the same way every other pin in this file is. */
#ifndef RTC_SDA_GPIO
#define RTC_SDA_GPIO 21
#endif
#ifndef RTC_SCL_GPIO
#define RTC_SCL_GPIO 22
#endif
#define RTC_I2C_PORT        I2C_NUM_0
#define RTC_I2C_ADDR        0x68
#define RTC_I2C_HZ          100000
#define RTC_I2C_TIMEOUT_MS  100
/* While the chip is missing it is looked for once per RTC_RETRY_PERIOD_US,
 * each look allowed RTC_RETRY_TIMEOUT_MS: a probe on a healthy bus takes
 * about 0.1 ms, and a stuck one used to hold the main loop -- and so a fire
 * -- for the full RTC_I2C_TIMEOUT_MS every heartbeat (7 nov). */
#define RTC_RETRY_PERIOD_US  (60LL * 1000000LL)
#define RTC_RETRY_TIMEOUT_MS 10

/* Control_3: PM[2:0] in bits 7:5, BLF (battery low) in bit 2. PM comes out
 * of a power-on reset as 111, battery switch-over OFF, so the coin cell is
 * never used and the time is lost whenever the 3V rail drops, CR1220 or
 * not. 000 turns switch-over (standard mode) and battery-low detection on,
 * the value Adafruit's RTClib writes in adjust(). Seen on Trampa DE90 on
 * 7 nov with -e featherwing_check: PM=111. */
#define PCF8523_REG_CONTROL_3 0x02
#define PCF8523_CONTROL_3_PM_MASK 0xE0
#define PCF8523_CONTROL_3_BLF 0x04
#define PCF8523_CONTROL_3_SWITCHOVER_ON 0x00

/* The PCF8523's Seconds register -- the start of the seven-byte block
 * (Seconds..Years) components/pcf8523's pcf8523_regs_t mirrors field for
 * field. Every read or write this driver does is one burst transaction
 * starting here, never an individual field. */
#define PCF8523_REG_SECONDS 0x03

static i2c_master_bus_handle_t rtc_bus = NULL;
static i2c_master_dev_handle_t rtc_dev = NULL;
static bool rtc_present = false;

/* The clock this node currently trusts, and when it was last confirmed.
 * Refreshed once per heartbeat period by storage_task (refresh_rtc()), never
 * on a tag read: I2C belongs to that task alone, so a slow or stuck bus can
 * never hold up a fire. current_epoch() below extrapolates between refreshes
 * with esp_timer_get_time() instead of touching the bus. */
static node_clock_source_t clock_source = NODE_CLOCK_SOURCE_UNSET;
static uint32_t clock_epoch_at_refresh = 0;
static int64_t clock_refreshed_at_us = 0;

/* storage_task writes the three fields above and the logic task reads them,
 * so they change together under this lock, never one without the others. */
static portMUX_TYPE clock_mux = portMUX_INITIALIZER_UNLOCKED;

static void clock_publish(node_clock_source_t source, uint32_t epoch, int64_t at_us)
{
    taskENTER_CRITICAL(&clock_mux);
    clock_source = source;
    if (source == NODE_CLOCK_SOURCE_RTC) {
        clock_epoch_at_refresh = epoch;
        clock_refreshed_at_us = at_us;
    }
    taskEXIT_CRITICAL(&clock_mux);
}

/* Bringing up the I2C bus and probing for the PCF8523 (rtc_try_attach()
 * below). Any failure -- the bus itself, the device handle, or a probe that
 * gets no ACK -- leaves rtc_present false until a later attempt succeeds,
 * and every clock field this app sends stays honestly unset meanwhile, the
 * same "no sensing hardware" degradation battery_mv already uses below. A
 * board with the FeatherWing simply not wired yet must not crash; it must
 * report what it actually knows, which is nothing.
 *
 * Attempts so far to find the PCF8523 this boot, and how many failed. A
 * chip that did not answer at boot used to stay "absent" until the next
 * reset, and set_rtc() then dropped every TIME_SYNC without a word -- the
 * trap reported "no clock" for as long as it stayed up (7 nov). Now
 * refresh_rtc() and set_rtc() both come back here while it is missing. */
static uint32_t rtc_attach_attempts = 0;
static uint32_t rtc_attach_failures = 0;
static int64_t rtc_last_attempt_us = 0;
static bool rtc_battery_low_reported = false;

/* One line per failed attempt, so at most one a minute (RTC_RETRY_PERIOD_US).
 * The error name tells the two cases apart: ESP_ERR_NOT_FOUND is a NACK
 * (nothing at 0x68: power, solder, wrong pins), ESP_ERR_TIMEOUT is a bus
 * that never went idle (SDA held low, missing pull-ups, an unpowered
 * FeatherWing). */
static void rtc_note_attach_failure(const char *what, esp_err_t err)
{
    rtc_attach_failures++;
    ESP_LOGW(TAG, "RTC: %s (%s), %" PRIu32 " failed attempts -- clock stays unset, next look in %d s",
             what, esp_err_to_name(err), rtc_attach_failures, (int)(RTC_RETRY_PERIOD_US / 1000000LL));
}

/* Turns battery switch-over on whenever Control_3 shows it off -- after any
 * power-on reset of the chip, i.e. after every time both the 3V rail and the
 * coin cell were gone -- and reports a low or missing coin cell once per
 * episode (BLF is only measured with battery-low detection on, which the
 * same write enables). control_3 is the register as just read. */
static void rtc_check_control_3(uint8_t control_3)
{
    if ((control_3 & PCF8523_CONTROL_3_PM_MASK) != PCF8523_CONTROL_3_SWITCHOVER_ON) {
        const uint8_t buf[2] = {PCF8523_REG_CONTROL_3, PCF8523_CONTROL_3_SWITCHOVER_ON};
        if (i2c_master_transmit(rtc_dev, buf, sizeof(buf), RTC_I2C_TIMEOUT_MS) == ESP_OK) {
            ESP_LOGI(TAG, "RTC: battery switch-over was off (Control_3 0x%02X) -- turned on, the coin cell now keeps the time",
                     control_3);
        } else {
            ESP_LOGW(TAG, "RTC: could not turn battery switch-over on (Control_3 0x%02X)", control_3);
        }
        return; /* BLF means nothing until detection has been on for a while */
    }

    const bool battery_low = (control_3 & PCF8523_CONTROL_3_BLF) != 0;
    if (battery_low && !rtc_battery_low_reported) {
        ESP_LOGW(TAG, "RTC: coin cell low or missing (BLF) -- the time is lost the next time the 3V rail drops");
    }
    rtc_battery_low_reported = battery_low;
}

/* Finds the PCF8523, creating the bus and device handles the first time
 * they are needed and reusing them after that. Safe to call repeatedly:
 * returns at once when the chip is already known to be there, and while it
 * is missing touches the bus at most once per RTC_RETRY_PERIOD_US. A look
 * costs one address byte when the chip answers or NACKs, and at most
 * RTC_RETRY_TIMEOUT_MS when the bus is stuck (RTC_I2C_TIMEOUT_MS on the
 * first look at boot, when nothing is waiting on the loop yet). */
static bool rtc_try_attach(void)
{
    if (rtc_present) {
        return true;
    }
    const int64_t now_us = esp_timer_get_time();
    if (rtc_attach_attempts > 0 && now_us - rtc_last_attempt_us < RTC_RETRY_PERIOD_US) {
        return false;
    }
    rtc_last_attempt_us = now_us;
    rtc_attach_attempts++;
    if (rtc_attach_attempts == 1) {
        /* The driver warns "GPIO n is not usable, maybe conflict with
         * others" every time its bus reset re-reserves its own SDA/SCL --
         * not a conflict. Its errors still print. */
        esp_log_level_set("i2c.common", ESP_LOG_ERROR);
    }

    esp_err_t err;
    if (rtc_bus == NULL) {
        const i2c_master_bus_config_t bus_config = {
            .i2c_port = RTC_I2C_PORT,
            .sda_io_num = RTC_SDA_GPIO,
            .scl_io_num = RTC_SCL_GPIO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags = {.enable_internal_pullup = false},
        };
        err = i2c_new_master_bus(&bus_config, &rtc_bus);
        if (err != ESP_OK) {
            rtc_bus = NULL;
            rtc_note_attach_failure("could not initialise the I2C bus", err);
            return false;
        }
    }

    if (rtc_dev == NULL) {
        const i2c_device_config_t dev_config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = RTC_I2C_ADDR,
            .scl_speed_hz = RTC_I2C_HZ,
        };
        err = i2c_master_bus_add_device(rtc_bus, &dev_config, &rtc_dev);
        if (err != ESP_OK) {
            rtc_dev = NULL;
            rtc_note_attach_failure("could not add the PCF8523 device", err);
            return false;
        }
    }

    if (rtc_attach_attempts > 1) {
        /* A reset in the middle of a transaction (a brownout from the servo
         * surge is the usual one here) can leave the chip holding SDA low;
         * the bus reset clocks SCL until it lets go. Skipped on the first
         * attempt of a boot, when nothing has touched the bus yet. */
        (void)i2c_master_bus_reset(rtc_bus);
    }

    err = i2c_master_probe(rtc_bus, RTC_I2C_ADDR,
                           rtc_attach_attempts == 1 ? RTC_I2C_TIMEOUT_MS : RTC_RETRY_TIMEOUT_MS);
    if (err != ESP_OK) {
        rtc_note_attach_failure("no PCF8523 answered at 0x68", err);
        return false;
    }

    rtc_present = true;
    if (rtc_attach_failures == 0) {
        ESP_LOGI(TAG, "RTC: PCF8523 present on SDA=%d SCL=%d", RTC_SDA_GPIO, RTC_SCL_GPIO);
    } else {
        ESP_LOGI(TAG, "RTC: PCF8523 answered after %" PRIu32 " failed attempts -- TIME_SYNC applies from now on",
                 rtc_attach_failures);
    }

    uint8_t reg = PCF8523_REG_CONTROL_3;
    uint8_t control_3 = 0;
    if (i2c_master_transmit_receive(rtc_dev, &reg, 1, &control_3, 1, RTC_I2C_TIMEOUT_MS) == ESP_OK) {
        rtc_check_control_3(control_3);
    }
    return true;
}

/* Reads Control_3 and the chip's seven time registers in one burst
 * transaction and updates the cached clock state. storage_task only, once per
 * heartbeat period; see this file's own clock_source comment. */
static void refresh_rtc(void)
{
    if (!rtc_try_attach()) {
        return;
    }

    /* Control_3 (0x02) sits right before Seconds (0x03): one more byte in
     * the same burst keeps the battery switch-over check free. */
    uint8_t reg = PCF8523_REG_CONTROL_3;
    uint8_t burst[1 + sizeof(pcf8523_regs_t)];
    pcf8523_regs_t regs;
    if (i2c_master_transmit_receive(rtc_dev, &reg, 1, burst, sizeof(burst),
                                    RTC_I2C_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGW(TAG, "RTC: I2C read failed -- reporting unset this beat, looking for the chip again next beat");
        clock_publish(NODE_CLOCK_SOURCE_UNSET, 0, 0);
        /* Back through rtc_try_attach() next beat, which resets the bus
         * first in case the chip is the one holding it. */
        rtc_present = false;
        return;
    }
    memcpy(&regs, &burst[1], sizeof(regs));
    rtc_check_control_3(burst[0]);

    if (pcf8523_oscillator_stopped(&regs)) {
        /* The chip's own hardware flag: it lost power and its count is not
         * trustworthy, whatever the bytes happen to read as. */
        clock_publish(NODE_CLOCK_SOURCE_UNSET, 0, 0);
        return;
    }

    uint32_t epoch = pcf8523_regs_to_epoch(&regs);
    if (!node_clock_epoch_is_plausible(epoch)) {
        /* The rule this whole change exists for: an unset PCF8523 reads
         * back 2000-01-01 every time, and that default is not dressed up
         * as a real timestamp here -- see pcf8523.h's own comment. */
        clock_publish(NODE_CLOCK_SOURCE_UNSET, 0, 0);
        return;
    }

    clock_publish(NODE_CLOCK_SOURCE_RTC, epoch, esp_timer_get_time());
}

/* Derives "now" from the last successful refresh_rtc(), extrapolated by
 * elapsed esp_timer time rather than a fresh I2C read -- see refresh_rtc()'s
 * comment. Returns false, *out untouched, while the clock is unset: this
 * app never invents a reading any more than components/pcf8523 does. */
static bool current_epoch(uint32_t *out)
{
    taskENTER_CRITICAL(&clock_mux);
    const node_clock_source_t source = clock_source;
    const uint32_t epoch_at_refresh = clock_epoch_at_refresh;
    const int64_t refreshed_at_us = clock_refreshed_at_us;
    taskEXIT_CRITICAL(&clock_mux);
    if (source != NODE_CLOCK_SOURCE_RTC) {
        return false;
    }
    int64_t elapsed_us = esp_timer_get_time() - refreshed_at_us;
    *out = epoch_at_refresh + (uint32_t)(elapsed_us / 1000000);
    return true;
}

/* Writes epoch to the PCF8523 -- the register address followed by all seven
 * BCD bytes in one burst transaction -- and folds it straight into the
 * cache so the new time is known-good immediately, without waiting for the
 * next refresh_rtc() cycle. storage_task only: an incoming TIME_SYNC
 * downlink reaches it through storage_request_rtc_set(). */
static bool set_rtc(uint32_t epoch)
{
    if (!rtc_try_attach()) {
        /* At most once a minute: the station repeats TIME_SYNC every
         * heartbeat for as long as this node reports no clock. */
        static int64_t last_drop_log_us = 0;
        const int64_t now_us = esp_timer_get_time();
        if (last_drop_log_us == 0 || now_us - last_drop_log_us >= RTC_RETRY_PERIOD_US) {
            last_drop_log_us = now_us;
            ESP_LOGW(TAG, "RTC: TIME_SYNC epoch %" PRIu32 " dropped -- no PCF8523 on the bus", epoch);
        }
        return false;
    }

    pcf8523_regs_t regs;
    if (!pcf8523_epoch_to_regs(epoch, &regs)) {
        ESP_LOGW(TAG, "RTC: TIME_SYNC epoch %" PRIu32 " is outside what this chip can store", epoch);
        return false;
    }

    uint8_t buf[1 + sizeof(regs)];
    buf[0] = PCF8523_REG_SECONDS;
    memcpy(&buf[1], &regs, sizeof(regs));
    if (i2c_master_transmit(rtc_dev, buf, sizeof(buf), RTC_I2C_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGW(TAG, "RTC: TIME_SYNC write failed");
        return false;
    }

    clock_publish(NODE_CLOCK_SOURCE_RTC, epoch, esp_timer_get_time());
    ESP_LOGI(TAG, "RTC: set from TIME_SYNC, epoch %" PRIu32, epoch);
    return true;
}

#ifdef READER_LOCAL_SERVO
/* CALIBRATION (0x08): answers a CALIBRATE (answers_msg_id = its msg_id), or
 * says unsolicited (0, STATION_CALIBRATION_UNSOLICITED) whether this trap is
 * calibrated and with which angles -- after every HELLO, so a station learns
 * it without asking, and when calibration ends on its own. */
static void send_calibration_report(uint16_t answers_msg_id, uint8_t action, uint8_t result)
{
    const station_calibration_t report = {
        .answers_msg_id = answers_msg_id,
        .action = action,
        .result = result,
        .calibrating = calibrating ? 1 : 0,
        .angle = calibration_angle >= 0 ? (uint8_t)calibration_angle : STATION_CALIBRATION_NONE,
        .released = saved_released >= 0 ? (uint8_t)saved_released : STATION_CALIBRATION_NONE,
        .armed = saved_armed >= 0 ? (uint8_t)saved_armed : STATION_CALIBRATION_NONE,
    };
    uint8_t payload[STATION_CALIBRATION_PAYLOAD_BYTES];
    size_t len = station_encode_calibration(&report, payload, sizeof(payload));
    (void)send_station_frame(STATION_MSG_CALIBRATION, 0, payload, (uint8_t)len);
}
#endif /* READER_LOCAL_SERVO */

/* Builds and sends this boot's HELLO, ack_required set -- the one uplink in
 * this file that claims that flag, because it is the one uplink whose loss
 * actually matters: see components/hello_announce's own header comment and
 * docs/pending.md for the whole argument. Called from maybe_send_hello()
 * below on hello_announce's own retry schedule, never on a fixed period the
 * way send_heartbeat() is -- there is no "once more, just because time
 * passed" here, only "again, because nobody has said they got it yet". */
static void send_hello(void)
{
    uint8_t fw_version[3];
    hello_fw_version_from_string(esp_app_get_description()->version, fw_version);

    const station_hello_t hello_payload = {
        .fw_version = {fw_version[0], fw_version[1], fw_version[2]},
#ifdef READER_LOCAL_SERVO
        .app = STATION_APP_TRAP,
#else
        .app = STATION_APP_READER,
#endif
        /* Same committed-only value HEARTBEAT reports -- see that
         * function's own comment on why never a reassembly-in-progress
         * version. */
        .targets_version = target_list_version(&targets),
        .boot_count = boot_count,
    };

    uint8_t payload[STATION_HELLO_PAYLOAD_BYTES];
    size_t len = station_encode_hello(&hello_payload, payload, sizeof(payload));
    uint16_t msg_id = send_station_frame(STATION_MSG_HELLO, LINK_FLAG_ACK_REQUIRED, payload,
                                          (uint8_t)len);
    hello_announce_note_sent(&hello, msg_id, esp_timer_get_time());
#ifdef READER_LOCAL_SERVO
    /* Right behind HELLO, never before it: the station takes HELLO first. */
    send_calibration_report(0, STATION_CALIBRATION_UNSOLICITED, STATION_CALIBRATION_OK);
#endif
}

/* Polled every loop pass, same shape as maybe_send_heartbeat() below, but
 * driven by hello_announce_should_send()'s own backoff/acknowledged state
 * instead of a fixed period -- see that function's own header comment. */
static void maybe_send_hello(void)
{
#ifdef STATION_LINK_GATEWAY
    /* An attempt with no way to the station goes nowhere and only stretches
     * the backoff; pair_with() makes it due again the moment one opens. */
    if (!gateway_paired) {
        return;
    }
#endif
    if (hello_announce_should_send(&hello, esp_timer_get_time())) {
        send_hello();
    }
}

static void send_heartbeat(void)
{
    uint32_t epoch = 0;
    bool clock_trustworthy = current_epoch(&epoch);

    const station_heartbeat_t hb = {
        .state = node_state.state,
        .battery_mv = 0,           /* no sensing hardware yet -- the station
                                     * renders this as "sin dato", which is
                                     * the honest read of a node that cannot
                                     * measure its own pack. */
        .clock_epoch = clock_trustworthy ? epoch : 0,
        .clock_source = clock_trustworthy ? STATION_CLOCK_RTC : STATION_CLOCK_UNSET,
        /* The version genuinely COMMITTED, never one still being
         * reassembled -- see target_list_version()'s own doc comment and
         * messages.md's reliability rule this exists to honour: "an edit
         * that has not been delivered is visible in the UI as a pending
         * change, never silently assumed." */
        .targets_version = target_list_version(&targets),
        .reads_today = reads_today,
        /* last_read_epoch is reported as-is: 0 until a tag was read while
         * the clock was trustworthy, and whatever epoch that read actually
         * happened at from then on -- never "now", and never invented. */
        .last_read_epoch = last_read_epoch,
    };

    uint8_t payload[STATION_HEARTBEAT_PAYLOAD_BYTES];
    size_t len = station_encode_heartbeat(&hb, payload, sizeof(payload));
    (void)send_station_frame(STATION_MSG_HEARTBEAT, 0, payload, (uint8_t)len);
}

static void maybe_send_heartbeat(void)
{
    int64_t now = esp_timer_get_time();
    if (last_heartbeat_us != 0 &&
        (now - last_heartbeat_us) / 1000 < STATION_HEARTBEAT_PERIOD_MS) {
        return;
    }
    last_heartbeat_us = now;
    /* The clock itself is refreshed by storage_task on the same period:
     * no I2C on this task. */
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
    /* Honest the same way HEARTBEAT is: 0 while the clock is unset, a real
     * epoch once the RTC is trustworthy -- never dressed up either way.
     * This is a scientific record; see this file's own header comment on
     * why fabricating a timestamp here was never acceptable. */
    uint32_t epoch = 0;
    (void)current_epoch(&epoch);
    cap.epoch = epoch;
    cap.state_after = node_state.state;

    uint8_t payload[STATION_CAPTURED_PAYLOAD_BYTES];
    size_t len = station_encode_captured(&cap, payload, sizeof(payload));
    (void)send_station_frame(STATION_MSG_CAPTURED, 0, payload, (uint8_t)len);
}

/* detail may be longer than this file wants to forward (see
 * FAULT_DETAIL_MAX's own comment); out_cap is sized so
 * station_encode_fault() only ever fails when a caller passed more detail
 * than that bound already ruled out, which no call site in this file does. */
static void send_fault(uint8_t code, const uint8_t *detail, uint8_t detail_len)
{
    const station_fault_t fault = {
        .code = code,
        .detail = detail_len != 0 ? detail : NULL,
        .detail_len = detail_len,
    };

    uint8_t payload[1 + FAULT_DETAIL_MAX];
    size_t len = station_encode_fault(&fault, payload, sizeof(payload));
    if (len == 0) {
        return; /* cannot happen while every caller respects FAULT_DETAIL_MAX */
    }
    (void)send_station_frame(STATION_MSG_FAULT, 0, payload, (uint8_t)len);
}

/* Turns whatever reads_batch currently holds into one READS uplink frame
 * and sends it, then reads_batch_clear()s it. Called only from a flush
 * signal (the three call sites below: 17 reads, a clock_trusted change, or
 * the 3-second timer) -- never speculatively, so reads_batch's own count is
 * always > 0 here and station_encode_reads() is never asked to encode an
 * empty batch.
 *
 * reads_batch_entry_t and station_read_t are deliberately two distinct
 * types with the same shape (see reads_batch.h's own comment on why that
 * component does not include station_proto.h just to reuse one), so the
 * entries are copied field by field here rather than reinterpreted through
 * a pointer cast -- the same "no cast that assumes a layout" discipline
 * station_proto.c's own header comment already applies to every multi-byte
 * field on this wire.
 *
 * `reason` is diagnostic only: this phase's own acceptance test is a person
 * watching a diag build's log, since the station cannot decode READS yet
 * (phase 2 of this change, out of scope here) -- see this file's header
 * comment. Logged through ESP_LOGI like every other line in this file, so
 * it is silent on a real UART0-as-station-link build and visible on
 * READER_DIAG/READER_KEEP_LOGS. */
static void send_reads(const char *reason)
{
    station_read_t wire_reads[READS_BATCH_MAX_READS];
    for (uint8_t i = 0; i < reads_batch.count; i++) {
        memcpy(wire_reads[i].tag, reads_batch.entries[i].tag, RFID_TAG_BYTES);
        wire_reads[i].epoch = reads_batch.entries[i].epoch;
    }

    const station_reads_t batch = {
        .count = reads_batch.count,
        .clock_trusted = reads_batch.clock_trusted,
        .reads = wire_reads,
    };

    uint8_t payload[STATION_READS_MAX_PAYLOAD_BYTES];
    size_t len = station_encode_reads(&batch, payload, sizeof(payload));
    if (len == 0) {
        return; /* cannot happen: reads_batch never opens a batch this encoder refuses */
    }
    (void)send_station_frame(STATION_MSG_READS, 0, payload, (uint8_t)len);

    ESP_LOGI(TAG, "READS: flushed %u read%s (clock_trusted=%d, reason: %s)",
             reads_batch.count, reads_batch.count == 1 ? "" : "s",
             reads_batch.clock_trusted ? 1 : 0, reason);

    reads_batch_clear(&reads_batch);
}

/* Sends the COMMITTED target list as one or more TARGETS (0x07) uplinks --
 * the answer to a GET_TARGETS (0x87) downlink, and also what runs
 * unsolicited right after a SET_TARGETS generation completes (see
 * dispatch_station_frame()'s own STATION_MSG_SET_TARGETS branch below).
 * Either caller can invoke this any number of times: it only ever reads
 * `targets` (components/target_list's own target_list_build_reply_frame(),
 * host-tested there), never mutates it, so answering the same GET_TARGETS
 * twice -- or racing the unsolicited send against a station's own poll --
 * just resends the same bytes, satisfying messages.md's "every message must
 * be safe to apply twice" for this downlink too.
 *
 * frame_count is always >= 1 (target_list_reply_frame_count()'s own
 * contract), so this always sends at least one TARGETS frame, even for a
 * node that has never received SET_TARGETS -- that frame's own
 * targets_version (0) is what tells the station "no list yet" apart from
 * "a lost frame" or "this node never answered at all". */
static void send_targets_reply(void)
{
    uint16_t frame_count = target_list_reply_frame_count(&targets);
    uint8_t tags[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];

    for (uint16_t seq = 0; seq < frame_count; seq++) {
        uint16_t version, seq_total;
        uint8_t count;
        if (!target_list_build_reply_frame(&targets, seq, &version, &seq_total, &count, tags)) {
            break; /* cannot happen: seq stays below target_list_reply_frame_count(&targets) */
        }

        const station_set_targets_t part = {
            .targets_version = version,
            .seq = seq,
            .seq_total = seq_total,
            .count = count,
            .tags = (count != 0) ? tags : NULL,
        };
        uint8_t payload[TARGET_LIST_WIRE_PAYLOAD_MAX];
        size_t len = station_encode_targets(&part, payload, sizeof(payload));
        if (len == 0) {
            break; /* cannot happen: a chunk this size always fits TARGET_LIST_WIRE_PAYLOAD_MAX */
        }
        (void)send_station_frame(STATION_MSG_TARGETS, 0, payload, (uint8_t)len);
    }
}

/* microSD over SPI (Adalogger FeatherWing): this reader's own raw record,
 * one line per tag read -- target or not -- independent of and underneath
 * the collapsed VISIT summary the radio will eventually carry. See this
 * file's own header comment and docs/design.md 3.3 ("the raw record stays
 * on the SD card, which remains the source of truth").
 *
 * SCK/MISO/MOSI are the ESP32's default SPI2_HOST pins (SDSPI_DEFAULT_HOST
 * on this target); CS is GPIO33, this change's own wiring table -- freed
 * for exactly this purpose when the reader board's orphaned reset button
 * was removed (git log 4a41ea9, and station_node_state_reset()'s own doc
 * comment in station_proto.h: "removed to free GPIO33 for the Adalogger
 * FeatherWing's SD card"). Pins overridable from the build the same way
 * every other pin in this file is.
 *
 * The line format -- "tag,timestamp_utc,clock_trusted\n", timestamp_utc
 * rendered as ISO-8601 UTC -- is components/sd_record's job, host-tested on
 * its own; see that header for the CSV columns and the argument for each
 * one. This section is only the bus, the mount, and the file.
 *
 * ---- Where the write sits, and why -------------------------------------
 *
 * "An SD write must never block the trigger path" is this feature's one
 * hard rule. sd_record_append() is called from the tag-read loop below, but
 * strictly AFTER ask_the_release_to_fire() has already run for that same
 * read -- never before it, never interleaved with it. FIRE is an ESP-NOW
 * send, microseconds; fopen/fwrite/fsync on a card that is slow, absent, or
 * wedged carries no such bound, and this codebase has already found what an
 * unbounded write on a shared path costs: the station hung once because
 * gateway.write_frame() blocked on a serial.Serial with no write timeout
 * while holding a lock, starving everything behind it
 * (feeder-field-station's serial_gateway.py, write_frame()'s own comment).
 * Putting the SD write after the fire decision rather than before or beside
 * it means a card that blocks forever cannot delay the one action that has
 * to happen while the animal is still in position.
 *
 * ---- What happens when the card stops answering mid-write --------------
 *
 * A single failed write -- fopen, fwrite, fflush or fsync, any of them --
 * degrades the card to absent for the rest of the boot: sd_present latches false, one
 * FAULT is sent (STATION_FAULT_SD_FAILURE), and every following tag read
 * stops trying to write at all. Retrying a failing write on every single
 * read -- and one visit is dozens of reads -- is the exact failure shape
 * this codebase already fixed once, for a different channel: a refused
 * command retried forever starves whatever it is blocking. Degrade once,
 * stay degraded, say so once.
 *
 * What this does NOT solve: FatFS here runs synchronously on the reader's
 * one task, so a card that wedges the SPI bus itself -- stops answering
 * entirely, rather than returning a clean error -- can still stall this
 * task for as long as the SPI driver's own transaction timeout allows,
 * which would delay the *next* tag's fire decision even though it never
 * touches the current one. A card failing that way is a genuine hardware
 * fault this firmware cannot fully route around without moving the write to
 * its own task behind a queue; that is real hardening left for if a card
 * actually fails like that in the field, not built speculatively now. */
#ifndef SD_SCK_GPIO
#define SD_SCK_GPIO  18
#endif
#ifndef SD_MISO_GPIO
#define SD_MISO_GPIO 19
#endif
#ifndef SD_MOSI_GPIO
#define SD_MOSI_GPIO 23
#endif
#ifndef SD_CS_GPIO
#define SD_CS_GPIO   33
#endif

/* One file, forever -- not one per day, not one per boot. Argued in full:
 *   - Naming a file by calendar day needs a trustworthy clock to compute
 *     that day, and this whole feature's reason for existing is that the
 *     clock can be honestly unset for as long as the station takes to send
 *     its first TIME_SYNC. Naming the file off a clock that might not exist
 *     yet would be this format's own epoch/trust problem, one layer up.
 *   - Naming a file per boot (or per reboot count) multiplies files on
 *     exactly the hardware this runs on: a battery/solar node that browns
 *     out and reboots repeatedly would fragment one deployment's record
 *     across many small files for no reason a person collecting the card
 *     would want.
 *   - A single ever-appended file needs nothing from the clock to be named,
 *     survives every reboot by simply being reopened in append mode, and
 *     matches design.md 3.3's own framing: nothing is ever rotated out from
 *     under a card still recording in the field. The person who eventually
 *     walks out to collect it (docs/design.md 1.1) takes the one file that
 *     is there; there is never a question of which files are new.
 *   - The header line is written exactly once, only when the file does not
 *     already exist -- so restarting a node whose card already has data on
 *     it never duplicates the header partway through.
 *
 * ---- A card already holding rows in the old (epoch_utc) format ---------
 *
 * This filename carries the CSV format's own version: switching
 * timestamp_utc from a raw epoch to ISO-8601 changes what the second column
 * means, and appending new-format rows after old ones under the SAME
 * filename would leave a single header ("tag,epoch_utc,clock_trusted")
 * silently describing two different row shapes -- exactly the "mid-file
 * header change would be a mess for whoever parses it" problem this format
 * is required to avoid, just pushed one layer down into rows that no longer
 * match their own header instead of a second header line appearing.
 * Rewriting a card's existing history in place is not something this
 * firmware attempts: it would mean reading the whole file back over the SPI
 * bus, at boot, on hardware with no malloc budget for buffering an unknown
 * number of old rows -- real risk for no benefit, since the old file is
 * already a complete, self-consistent, honestly-labelled record on its own
 * terms. So a card carrying old-format rows under tag_reads.csv keeps that
 * file exactly as it is -- still valid, still openable, still correctly
 * describing what it contains -- and this firmware starts a new file the
 * moment it boots with the new format. Bumping the filename, not the
 * content, is the one-line fix that keeps every file's header true for
 * every row in it. */
#define SD_MOUNT_POINT "/sdcard"
#define SD_RECORD_PATH SD_MOUNT_POINT "/tag_reads_v2.csv"

static sdmmc_card_t *sd_card = NULL;
static FILE *sd_file = NULL;
static bool sd_present = false;

/* While no card is mounted it is looked for again every SD_RETRY_PERIOD_US,
 * never within SD_RETRY_QUIET_US of a tag read: an attempt holds the main
 * loop for ~160 ms (7 nov, card unpowered), and a bird at the antenna must
 * not wait behind it. Before this, a card that missed the boot -- the trap
 * powered up with its battery off, 7 nov -- stayed absent until the next
 * reset. A card that failed a WRITE is not retried: see sd_record_append(). */
#define SD_RETRY_PERIOD_US (60LL * 1000000LL)
#define SD_RETRY_QUIET_US (10LL * 1000000LL)
static bool sd_bus_ready = false;
static bool sd_write_failed = false;
static uint32_t sd_mount_attempts = 0;
static int64_t sd_last_attempt_us = 0;
/* When storage_task last appended a line: a mount is not retried while
 * tags are arriving. */
static int64_t sd_last_append_us = 0;
/* Set by storage_task when the card fails, sent as a FAULT by the logic task:
 * frames to the station only ever leave from that one task. */
static volatile bool sd_fault_pending = false;

/* Mounts the card and opens the record file for appending. Any failure here
 * -- the SPI bus, the mount itself, or opening the file -- leaves sd_present
 * false, until a later attempt succeeds, and every tag read meanwhile is
 * simply not written to the card,
 * the same "no sensing hardware" degradation this file's RTC and battery
 * reporting already use. A board with no card in the socket, or a card that
 * has failed outright, must not crash: it must keep reading tags and firing
 * the trap, and say honestly (STATION_FAULT_SD_FAILURE, from
 * sd_record_append() the first time a write is actually attempted and
 * fails) that it is not logging them. */
static void sd_try_mount(void)
{
    if (sd_present || sd_write_failed) {
        return;
    }
    sd_last_attempt_us = esp_timer_get_time();
    sd_mount_attempts++;

    const spi_bus_config_t bus_config = {
        .mosi_io_num = SD_MOSI_GPIO,
        .miso_io_num = SD_MISO_GPIO,
        .sclk_io_num = SD_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        /* One line at a time (SD_RECORD_LINE_MAX bytes) -- nowhere near
         * this limit; generous rather than tight, the same style
         * FAULT_DETAIL_MAX uses elsewhere in this file. */
        .max_transfer_sz = 4000,
    };
    if (!sd_bus_ready) {
        if (spi_bus_initialize(SDSPI_DEFAULT_HOST, &bus_config, SDSPI_DEFAULT_DMA) != ESP_OK) {
            ESP_LOGW(TAG, "SD: could not initialise the SPI bus -- raw record stays absent");
            return;
        }
        sd_bus_ready = true;
    }

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.host_id = host.slot;
    slot_config.gpio_cs = SD_CS_GPIO;

    const esp_vfs_fat_mount_config_t mount_config = {
        /* A card this firmware formats on its own is a card that can
         * silently discard whatever was already on it -- never do that
         * unattended. An unformatted or corrupt card simply fails to mount,
         * same as an absent one. */
        .format_if_mount_failed = false,
        /* Only ever the one record file, held open for the whole session --
         * see sd_record_append()'s own comment on why it stays open rather
         * than reopening per line. */
        .max_files = 1,
        /* 0: match the card's own sector size rather than guessing one. */
        .allocation_unit_size = 0,
    };

    esp_err_t err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_config, &mount_config, &sd_card);
    if (err != ESP_OK) {
        sd_card = NULL;
        ESP_LOGW(TAG, "SD: no card mounted at %s (%s), attempt %" PRIu32 " -- raw record stays absent, next look in %d s",
                 SD_MOUNT_POINT, esp_err_to_name(err), sd_mount_attempts,
                 (int)(SD_RETRY_PERIOD_US / 1000000LL));
        return;
    }

    /* Checked before opening, because fopen(..., "a") itself would create
     * the file -- by the time it returns it is too late to ask whether this
     * boot found the file already there. Written once, only for a file that
     * did not exist yet -- see this section's own comment on the single
     * ever-growing file. */
    bool is_new_file = access(SD_RECORD_PATH, F_OK) != 0;
    sd_file = fopen(SD_RECORD_PATH, "a");
    if (sd_file == NULL) {
        ESP_LOGW(TAG, "SD: card mounted but %s would not open -- unmounted, next look in %d s",
                 SD_RECORD_PATH, (int)(SD_RETRY_PERIOD_US / 1000000LL));
        esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, sd_card);
        sd_card = NULL;
        return;
    }
    if (is_new_file) {
        fwrite(SD_RECORD_HEADER, 1, sizeof(SD_RECORD_HEADER) - 1, sd_file);
        fflush(sd_file);
    }

    sd_present = true;
    if (sd_mount_attempts == 1) {
        ESP_LOGI(TAG, "SD: card mounted, appending to %s", SD_RECORD_PATH);
    } else {
        ESP_LOGI(TAG, "SD: card mounted on attempt %" PRIu32 ", appending to %s", sd_mount_attempts,
                 SD_RECORD_PATH);
    }
}

/* Called on every storage_task pass; does nothing unless a card is missing,
 * the retry period has passed, and no line was written for SD_RETRY_QUIET_US. */
static void maybe_retry_sd_mount(void)
{
    if (sd_present || sd_write_failed) {
        return;
    }
    const int64_t now_us = esp_timer_get_time();
    if (now_us - sd_last_attempt_us < SD_RETRY_PERIOD_US) {
        return;
    }
    if (sd_last_append_us != 0 && now_us - sd_last_append_us < SD_RETRY_QUIET_US) {
        return;
    }
    sd_try_mount();
}

/* Appends one line for one tag read -- every read the module reports, not
 * only target matches; see components/sd_record's own header comment for
 * why. Called from the tag-read loop below, always after
 * ask_the_release_to_fire() has already run for that same read -- see this
 * section's header comment for the argument that ordering makes.
 *
 * epoch_utc/clock_trusted are passed through to sd_record_format_line()
 * verbatim: that function, not this one, is what decides whether the epoch
 * is honest to write. */
static void sd_record_append(const uint8_t tag[RFID_TAG_BYTES], uint32_t epoch_utc, bool clock_trusted)
{
    if (!sd_present) {
        return;
    }

    char line[SD_RECORD_LINE_MAX];
    size_t len = sd_record_format_line(tag, epoch_utc, clock_trusted, line, sizeof(line));
    if (len == 0) {
        return; /* cannot happen: SD_RECORD_LINE_MAX is sized for this format's exact worst case -- see sd_record.h. */
    }

    /* Flushed and synced on every single line, never buffered across many:
     * docs/design.md 4.2, "Flush every reading to the SD card rather than
     * buffering in RAM, and treat a failed write as a Fault." FatFS is not a
     * journaled filesystem, so the one guarantee actually available is that
     * a power cut can only ever cost the write in flight, never one that
     * already reached this point -- and that guarantee only holds if this
     * line's bytes are pushed all the way to the card before the next one is
     * even attempted. fflush() alone is not enough for that: it only empties
     * stdio's own buffer into the VFS layer. fsync() is what actually pushes
     * FatFS's directory entry and cluster chain to the card, which is the
     * half of the promise that matters here. */
    if (fwrite(line, 1, len, sd_file) != len || fflush(sd_file) != 0 || fsync(fileno(sd_file)) != 0) {
        /* Degrade once, stay degraded, say so once -- see this section's
         * header comment for why retrying this same write on every future
         * read is exactly the failure shape this codebase already fixed for
         * a different channel. fclose() here is best-effort cleanup on a
         * file already in an unknown state, not a second chance: sd_present
         * staying false is what actually stops the retries. */
        ESP_LOGW(TAG, "SD: write failed -- raw record stops here for this boot");
        fclose(sd_file);
        sd_file = NULL;
        sd_present = false;
        sd_write_failed = true;
        sd_fault_pending = true;
    }
}

/* ---- storage_task: the SD card and the RTC, off the fire path ----
 *
 * Every write to the card (fwrite + fflush + fsync per line) and every I2C
 * transaction with the PCF8523 used to run inside the one loop that also reads
 * the RFID module and moves the servo. A slow card, a mount retry or a stuck
 * bus stopped the trap from reading, firing and answering the radio for as
 * long as it lasted. Now the logic task only queues the job and moves on;
 * this low-priority task does the slow part. If the queue is ever full the
 * SD line is dropped (the READS uplink still carries the read) and counted. */
typedef enum {
    STORAGE_SD_APPEND,
    STORAGE_RTC_SET,
} storage_job_kind_t;

typedef struct {
    storage_job_kind_t kind;
    uint8_t tag[RFID_TAG_BYTES];
    uint32_t epoch;
    bool clock_trusted;
    int64_t at_us;
} storage_job_t;

#define STORAGE_QUEUE_DEPTH 64
#define STORAGE_TASK_STACK 6144
#define STORAGE_TASK_PRIORITY 2
static QueueHandle_t storage_queue = NULL;
static uint32_t storage_jobs_dropped = 0;

static void storage_post(const storage_job_t *job)
{
    if (storage_queue == NULL || xQueueSend(storage_queue, job, 0) != pdTRUE) {
        storage_jobs_dropped++;
        ESP_LOGW(TAG, "storage: queue full, job %d dropped (%" PRIu32 " so far)", (int)job->kind,
                 storage_jobs_dropped);
    }
}

static void storage_request_sd_append(const uint8_t tag[RFID_TAG_BYTES], uint32_t epoch_utc,
                                      bool clock_trusted)
{
    storage_job_t job = {.kind = STORAGE_SD_APPEND, .epoch = epoch_utc, .clock_trusted = clock_trusted};
    memcpy(job.tag, tag, RFID_TAG_BYTES);
    storage_post(&job);
}

/* The epoch is the station's "now" when the frame arrived; storage_task adds
 * whatever time passed in the queue before writing it. */
static void storage_request_rtc_set(uint32_t epoch)
{
    const storage_job_t job = {.kind = STORAGE_RTC_SET, .epoch = epoch, .at_us = esp_timer_get_time()};
    storage_post(&job);
}

static void storage_task(void *arg)
{
    (void)arg;
    /* refresh_rtc() already ran once at boot, before this task existed. */
    int64_t next_rtc_refresh_us = esp_timer_get_time() + (int64_t)STATION_HEARTBEAT_PERIOD_MS * 1000;
    for (;;) {
        storage_job_t job;
        if (xQueueReceive(storage_queue, &job, pdMS_TO_TICKS(1000)) == pdTRUE) {
            if (job.kind == STORAGE_SD_APPEND) {
                sd_last_append_us = esp_timer_get_time();
                sd_record_append(job.tag, job.epoch, job.clock_trusted);
            } else if (job.kind == STORAGE_RTC_SET) {
                const uint32_t waited_s = (uint32_t)((esp_timer_get_time() - job.at_us) / 1000000);
                (void)set_rtc(job.epoch + waited_s);
            }
        }
        const int64_t now_us = esp_timer_get_time();
        if (now_us >= next_rtc_refresh_us) {
            next_rtc_refresh_us = now_us + (int64_t)STATION_HEARTBEAT_PERIOD_MS * 1000;
            refresh_rtc();
        }
        maybe_retry_sd_mount();
    }
}

/* RELEASE_STATE's payload width, this firmware's own choice: messages.md
 * names `state, pack_mv, last_fire_id` for this message but, unlike the
 * station link's uplink/downlink tables, does not pin widths for the
 * trigger link. state(1) + pack_mv(2) matches apps/release/main.c's own
 * encode_release_state(); last_fire_id is not implemented on either side
 * yet (no fire_id on this wire at all -- see pending_capture.h's own header
 * comment), so a shorter frame than this is treated as malformed rather
 * than partially trusted. */
#define RELEASE_STATE_PAYLOAD_BYTES 3

#ifndef READER_LOCAL_SERVO
/* Mirrors the release's own reported trap_cycle state into this node's
 * station-facing node_state -- see this file's header comment on why the
 * reader no longer decides "armed" on its own.
 *
 * This is a REPORT arriving over the wire, not a command this file is
 * issuing -- the distinction station_proto.h draws between
 * station_node_state_mark_fired()/mark_fault()/mark_armed() (unconditional:
 * a fact the trap is stating about itself) and
 * station_node_state_arm()/disarm() (guarded: a request this node is asking
 * the trap to grant). Getting that distinction backwards is exactly the
 * bug this function used to have: TRAP_CYCLE_ARMED used to call
 * station_node_state_arm(), whose FIRED/FAULT guard exists to stop a
 * remote ARM downlink from re-arming blind -- but the person that guard
 * exists to require was the one standing at the trap pressing the button,
 * so a physically re-armed trap stayed stuck reporting `fired` forever.
 * TRAP_CYCLE_ARMED now calls station_node_state_mark_armed() instead, the
 * unconditional report added for exactly this call site -- see its own doc
 * comment in station_proto.h for why that guard must stay exactly as it is
 * for ARM/DISARM downlinks while this caller gets a different door.
 *
 * TRAP_CYCLE_FIRED already called an unconditional report
 * (station_node_state_mark_fired()) and needed no change: a FIRED
 * confirmation is exactly as authoritative arriving as a mirror as it is
 * arriving over LINK_MSG_FIRED directly (service_the_link() below already
 * calls the same function for that path).
 *
 * TRAP_CYCLE_IDLE and TRAP_CYCLE_ARMING both still call
 * station_node_state_disarm(), UNCHANGED, and its ARMED-only guard is not
 * the same mistake: neither IDLE nor ARMING is proof of anything. IDLE can
 * mean a genuine DISARM having completed (ARMED -> IDLE, which disarm()'s
 * guard grants), but it can just as easily mean a release that lost power
 * and rebooted (trap_cycle_init() always yields IDLE "regardless of
 * whatever was in memory before" -- trap_cycle.h's own comment) with no
 * person having done anything at all. ARMING is a sweep in progress, not a
 * completed act -- messages.md's `state` byte has no slot for it either
 * (idle/armed/fired/fault only), so this node cannot honestly claim ARMED
 * before the release's own wall_reached() does. Neither report is the kind
 * of confirmed, terminal fact that mark_armed() and mark_fired() are, so
 * neither may clear a FIRED or FAULT this reader already latched -- exactly
 * what disarm()'s existing guard already grants for free. Concretely: if
 * this node is FIRED and a person presses the release's arm button to
 * re-arm it, RELEASE_STATE reports ARMING first (guard keeps this node
 * reporting FIRED -- the last capture stands, nothing new is confirmed
 * yet) and then ARMED once the sweep completes (mark_armed() now clears
 * FIRED, per above) -- one clean flip from fired straight to armed, with no
 * misleading "idle" flash in between while the mechanism is still winding.
 *
 * The mapping itself now lives in components/local_trap
 * (local_trap_sync_node_state()), host-tested there -- this function is now
 * only the "a wire byte IS a trap_cycle_state_t" cast that only this,
 * two-board build needs. apps/reader/main.c's READER_LOCAL_SERVO build
 * calls local_trap_sync_node_state() directly, against its own local cycle,
 * with no wire byte in between -- see this file's own header comment. */
static void apply_release_state(uint8_t release_state)
{
    local_trap_sync_node_state((trap_cycle_state_t)release_state, &node_state);
}
#endif /* READER_LOCAL_SERVO */

/* Drains whatever the release has said. Called with no wait, from the loop. */
#ifdef STATION_LINK_GATEWAY
/* The way to the station opened: the gateway itself, or a relay trap. */
static void pair_with(const uint8_t mac[TRIGGER_LINK_MAC_BYTES], bool relay, uint16_t relay_node_id,
                      int8_t rssi, int64_t at_us)
{
    memcpy(gateway_mac, mac, TRIGGER_LINK_MAC_BYTES);
    gateway_paired = true;
    via_relay = relay;
    parent_node_id = relay ? relay_node_id : 0;
    parent_rssi = rssi;
    parent_contact_us = at_us;
    relay_offer_us = 0;
    peer_liveness_mark_contact(&gateway_liveness, at_us);
    trigger_link_watch(gateway_mac);
    /* A HELLO still waiting goes out now, on this path: until it lands the
     * station drops a restarted trap's frames as replays. */
    hello_announce_send_now(&hello);
    link_report_due = true;
    if (relay) {
        ESP_LOGW(TAG, "station link: through relay trap %04X (%02X:%02X:%02X:%02X:%02X:%02X), %d dBm",
                 (unsigned)relay_node_id, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], (int)rssi);
    } else {
        ESP_LOGI(TAG, "found gateway %02X:%02X:%02X:%02X:%02X:%02X, %d dBm", mac[0], mac[1],
                 mac[2], mac[3], mac[4], mac[5], (int)rssi);
    }
}

/* The parent stopped answering. Whoever this trap carried cannot be carried
 * any more: their own pings go unanswered and they look for another way. */
static void unpair(const char *why)
{
    if (!gateway_paired) {
        return;
    }
    gateway_paired = false;
    via_relay = false;
    trigger_link_watch(NULL);
    memset(relay_children, 0, sizeof(relay_children));
    link_report_due = true;
    ESP_LOGW(TAG, "station link lost (%s): looking for the gateway or a relay", why);
}

#ifndef TRAP_NO_RELAY
static relay_child_t *relay_child(uint16_t node_id, const uint8_t mac[TRIGGER_LINK_MAC_BYTES],
                                  bool create)
{
    relay_child_t *free_slot = NULL;
    for (size_t i = 0; i < STATION_LINK_REPORT_MAX_CHILDREN; i++) {
        relay_child_t *child = &relay_children[i];
        if (child->used && child->node_id == node_id) {
            memcpy(child->mac, mac, TRIGGER_LINK_MAC_BYTES);
            return child;
        }
        if (!child->used && free_slot == NULL) {
            free_slot = child;
        }
    }
    if (!create || free_slot == NULL) {
        return NULL;
    }
    memset(free_slot, 0, sizeof(*free_slot));
    free_slot->used = true;
    free_slot->node_id = node_id;
    memcpy(free_slot->mac, mac, TRIGGER_LINK_MAC_BYTES);
    link_report_due = true;
    ESP_LOGI(TAG, "relay: now carrying trap %04X", (unsigned)node_id);
    return free_slot;
}
#endif /* TRAP_NO_RELAY */

/* Another trap's station frame, to pass on to the gateway as that trap's:
 * its node_id stays in the link header, so the gateway learns it is reached
 * through this board, and hops goes up by one in both headers. */
static void relay_uplink(const link_frame_t *frame, const trigger_link_rx_t *rx)
{
#ifdef TRAP_NO_RELAY
    (void)frame;
    (void)rx;
#else
    if (!gateway_paired || via_relay || frame->node_id == self_node_id ||
        frame->payload_len < LINK_HEADER_BYTES) {
        return; /* only a trap that reaches the gateway itself carries anyone */
    }
    relay_child_t *child = relay_child(frame->node_id, rx->peer, true);
    if (child != NULL) {
        child->rssi = rx->rssi;
        child->last_us = rx->received_us;
        if (child->frames < UINT16_MAX) {
            child->frames++;
        }
    }
    uint8_t inner[LINK_PAYLOAD_MAX];
    memcpy(inner, frame->payload, frame->payload_len);
    inner[7] = (uint8_t)((inner[7] & 0xF0) | ((inner[7] + 1) & 0x0F)); /* hops taken */
    (void)trigger_link_forward(gateway_mac, LINK_MSG_STATION_UPLINK, frame->node_id,
                               (uint8_t)(frame->hops + 1), inner, frame->payload_len);
#endif
}

/* A downlink the gateway sent here for a trap this board carries (or for
 * every trap): passed on unchanged. */
static void relay_downlink(uint16_t node_id, const uint8_t *raw, uint8_t len, uint8_t hops)
{
#ifdef TRAP_NO_RELAY
    (void)node_id;
    (void)raw;
    (void)len;
    (void)hops;
#else
    for (size_t i = 0; i < STATION_LINK_REPORT_MAX_CHILDREN; i++) {
        const relay_child_t *child = &relay_children[i];
        if (child->used && (node_id == LINK_BROADCAST_NODE_ID || child->node_id == node_id)) {
            (void)trigger_link_forward(child->mac, LINK_MSG_STATION_DOWNLINK, node_id,
                                       (uint8_t)(hops + 1), raw, len);
        }
    }
#endif
}

/* LINK_REPORT (messages.md): which way this trap goes and whom it carries. */
static void send_link_report(uint8_t reason)
{
    station_link_report_t report = {
        .reason = reason,
        .via_relay = via_relay ? 1 : 0,
        .parent = via_relay ? parent_node_id : 0,
        .parent_rssi = parent_rssi,
        .child_count = 0,
    };
    for (size_t i = 0; i < STATION_LINK_REPORT_MAX_CHILDREN; i++) {
        relay_child_t *child = &relay_children[i];
        if (!child->used) {
            continue;
        }
        station_link_child_t *out = &report.children[report.child_count++];
        out->node_id = child->node_id;
        out->rssi = child->rssi;
        out->frames = child->frames;
        child->frames = 0;
    }
    uint8_t payload[STATION_LINK_REPORT_HEADER_BYTES +
                    STATION_LINK_REPORT_MAX_CHILDREN * STATION_LINK_REPORT_CHILD_BYTES];
    size_t len = station_encode_link_report(&report, payload, sizeof(payload));
    if (len > 0) {
        (void)send_station_frame(STATION_MSG_LINK_REPORT, 0, payload, (uint8_t)len);
    }
}

static void maybe_send_link_report(void)
{
    const int64_t now = esp_timer_get_time();
    for (size_t i = 0; i < STATION_LINK_REPORT_MAX_CHILDREN; i++) {
        relay_child_t *child = &relay_children[i];
        if (child->used && now - child->last_us > (int64_t)RELAY_CHILD_EXPIRY_MS * 1000) {
            child->used = false;
            link_report_due = true;
            ESP_LOGI(TAG, "relay: trap %04X stopped coming through here", (unsigned)child->node_id);
        }
    }
    if (!gateway_paired) {
        return;
    }
    if (link_report_due) {
        link_report_due = false;
        last_link_report_us = now;
        send_link_report(STATION_LINK_CHANGED);
    } else if (now - last_link_report_us >= (int64_t)LINK_REPORT_PERIOD_MS * 1000) {
        last_link_report_us = now;
        send_link_report(STATION_LINK_PERIODIC);
    }
}
#endif /* STATION_LINK_GATEWAY */

static void service_the_link(void)
{
    trigger_link_rx_t rx;
    while (trigger_link_receive(&rx, 0)) {
        link_frame_t frame;
        if (!link_frame_decode(rx.raw, rx.len, &frame)) {
            continue;
        }

        if (paired && memcmp(rx.peer, release_mac, TRIGGER_LINK_MAC_BYTES) == 0) {
            /* Any frame from the paired release is proof it is here, now --
             * not only a reply to a keepalive ping. See peer_liveness.h's
             * own doc comment. */
            peer_liveness_mark_contact(&release_liveness, rx.received_us);
        }

#ifdef STATION_LINK_GATEWAY
        if (gateway_paired && memcmp(rx.peer, gateway_mac, TRIGGER_LINK_MAC_BYTES) == 0) {
            /* Same rule as release_liveness above, the gateway's own
             * direction: any frame from it is proof of contact, not only a
             * reply to a keepalive HELLO. */
            peer_liveness_mark_contact(&gateway_liveness, rx.received_us);
            parent_contact_us = rx.received_us;
            parent_rssi = rx.rssi;
        }
#endif /* STATION_LINK_GATEWAY */

        if (frame.msg_type == LINK_MSG_FIRED) {
            if (pending_capture_on_fired(&capture) == PENDING_CAPTURE_CONFIRMED) {
                /* Only now is the trap genuinely fired: the release
                 * confirmed it, not merely that FIRE was handed to
                 * ESP-NOW -- see ask_the_release_to_fire()'s and
                 * pending_capture.h's own comments. */
                int64_t total_us = rx.received_us - tag_seen_us;
                uint16_t servo_ms = frame.payload_len >= 2
                                        ? (uint16_t)(frame.payload[0] | (frame.payload[1] << 8))
                                        : 0;
                station_node_state_mark_fired(&node_state);
                send_captured(pending_capture_tag(&capture));
                ESP_LOGI(TAG, "CONFIRMED: %" PRId64 " us from tag to confirmation "
                              "(servo command %" PRIu16 " ms)", total_us, servo_ms);
            }
            /* else: IGNORED -- a stale or duplicate FIRED with nothing
             * AWAITING (e.g. arriving after this fire's own timeout already
             * reported a FAULT). See pending_capture_on_fired()'s doc
             * comment; messages.md's own "every message must be safe to
             * apply twice" extended to "a stale one is safe to ignore". */
        } else if (frame.msg_type == LINK_MSG_FIRE_FAILED) {
            if (pending_capture_on_fire_failed(&capture) == PENDING_CAPTURE_FAILED) {
                uint8_t detail_len = frame.payload_len < FAULT_DETAIL_MAX
                                          ? frame.payload_len
                                          : FAULT_DETAIL_MAX;
                station_node_state_mark_fault(&node_state);
                send_fault(STATION_FAULT_SERVO_STALLED, frame.payload, detail_len);
                ESP_LOGW(TAG, "the release could not fire");
            }
        }
#ifndef READER_LOCAL_SERVO
        /* This whole branch pairs with, and mirrors, a SEPARATE release
         * board -- see this file's header comment and
         * apply_release_state()'s own. This build owns its servo directly
         * (READER_LOCAL_SERVO's own main-loop block calls
         * local_trap_sync_node_state() against its local cycle every tick,
         * no wire message involved), and discover_release() below never
         * runs in this build, so a stray LINK_MSG_RELEASE_STATE from
         * anywhere else on the same ESP-NOW channel must not be allowed to
         * "pair" this trap with a release it does not have -- excluding
         * this branch entirely, rather than trusting `paired` to simply
         * never happen to become true, is what makes that airtight by
         * construction instead of by luck. */
        else if (frame.msg_type == LINK_MSG_RELEASE_STATE) {
            if (!paired) {
                /* A late answer to a discovery ping. discover_release() only
                 * listened for five seconds at boot, so a release that was
                 * still starting -- or simply not powered yet -- could
                 * never be paired with afterwards, and the reader would
                 * spend the rest of its life reading tags and firing
                 * nothing. Pairing is not a boot-time event: accept the
                 * reply whenever it arrives. */
                memcpy(release_mac, rx.peer, TRIGGER_LINK_MAC_BYTES);
                paired = true;
                peer_liveness_mark_contact(&release_liveness, rx.received_us);
                ESP_LOGI(TAG, "paired with release %02X:%02X:%02X:%02X:%02X:%02X",
                         release_mac[0], release_mac[1], release_mac[2],
                         release_mac[3], release_mac[4], release_mac[5]);
            }
            /* else, while already paired: this function's own top (any
             * frame from the paired release is proof of contact) already
             * covered liveness -- this reply's only remaining job is the
             * mirroring below. */

            /* A short or empty payload is treated as malformed, not
             * partially trusted -- see RELEASE_STATE_PAYLOAD_BYTES's own
             * comment. link_frame_decode() guarantees frame.payload is
             * non-NULL whenever frame.payload_len > 0. */
            if (frame.payload_len >= RELEASE_STATE_PAYLOAD_BYTES) {
                apply_release_state(frame.payload[0]);
            }
        }
#endif /* READER_LOCAL_SERVO */
#ifdef STATION_LINK_GATEWAY
        else if (frame.msg_type == LINK_MSG_GATEWAY_PRESENT) {
            /* The gateway itself: taken when looking, and over a relay. Not a
             * boot-time-only event: discover_gateway() listens for five
             * seconds at boot. */
            if (!gateway_paired || via_relay) {
                pair_with(rx.peer, false, 0, rx.rssi, rx.received_us);
            }
        } else if (frame.msg_type == LINK_MSG_RELAY_PRESENT) {
            /* An offer to carry this trap; check_gateway_liveness() takes the
             * strongest one if no gateway answers first. */
            if (!gateway_paired && (relay_offer_us == 0 || rx.rssi > relay_offer_rssi)) {
                if (relay_offer_us == 0) {
                    relay_offer_us = rx.received_us;
                }
                memcpy(relay_offer_mac, rx.peer, TRIGGER_LINK_MAC_BYTES);
                relay_offer_node_id = frame.node_id;
                relay_offer_rssi = rx.rssi;
            }
        } else if (frame.msg_type == LINK_MSG_GATEWAY_HELLO) {
            /* Another trap looking for the station, or one this board carries
             * pinging it: offered only while this board reaches the gateway. */
#ifndef TRAP_NO_RELAY
            if (gateway_paired && !via_relay) {
                trigger_link_send(rx.peer, LINK_MSG_RELAY_PRESENT, NULL, 0);
                relay_child_t *child = relay_child(frame.node_id, rx.peer, false);
                if (child != NULL) {
                    child->last_us = rx.received_us;
                    child->rssi = rx.rssi;
                }
            }
#endif
        } else if (frame.msg_type == LINK_MSG_STATION_UPLINK) {
            relay_uplink(&frame, &rx);
        } else if (frame.msg_type == LINK_MSG_STATION_DOWNLINK) {
            /* The payload IS an entire station-protocol link_frame_t, byte
             * for byte what apps/gateway/main.c read off its own USB-serial
             * COBS stream and never interpreted -- see link_frame.h's own
             * comment on this message type. Decoding it here, then handing
             * it to dispatch_station_frame(), is exactly what
             * service_station_link()'s own UART COBS loop variant already
             * does with its own already-framed bytes: same frames, same
             * dispatch, different transport underneath. A payload that
             * fails to decode as a v1 link_frame_t is dropped, the same as
             * that other transport would drop a corrupt block. */
            link_frame_t station_frame;
            if (link_frame_decode(frame.payload, frame.payload_len, &station_frame)) {
                /* For a trap this board carries: passed on, only when it came
                 * from the gateway itself. */
                if (station_frame.node_id != self_node_id && gateway_paired && !via_relay &&
                    memcmp(rx.peer, gateway_mac, TRIGGER_LINK_MAC_BYTES) == 0) {
                    relay_downlink(station_frame.node_id, frame.payload, frame.payload_len,
                                   frame.hops);
                }
                dispatch_station_frame(&station_frame); /* drops what is not this trap's */
            }
        }
#endif /* STATION_LINK_GATEWAY */
    }
}

/* Polled once per loop pass, after service_the_link() has already drained
 * anything waiting -- so a FIRED that genuinely arrived in time is always
 * seen by pending_capture_on_fired() first and can never lose a race to
 * this check. See pending_capture.h's own comment on
 * PENDING_CAPTURE_TIMEOUT_US for where that budget comes from. */
static void check_pending_capture_timeout(void)
{
    if (!pending_capture_poll_timeout(&capture, esp_timer_get_time())) {
        return;
    }
    static const uint8_t detail[] = "no confirmation";
    station_node_state_mark_fault(&node_state);
    send_fault(STATION_FAULT_SERVO_STALLED, detail, (uint8_t)(sizeof(detail) - 1));
    ESP_LOGW(TAG, "FIRE sent but never confirmed: reporting FAULT");
}

/* Polled once per loop pass. A release that has stopped answering must not
 * keep receiving fires into the void, and must not keep being shown as
 * armed -- docs/design.md 3.6: "a silent release makes the trap report
 * Fault rather than pretend it can still catch something."
 *
 * The actual decision is components/local_trap's own
 * local_trap_release_should_report_unreachable(), host-tested there --
 * this function only supplies the three inputs it needs. has_remote_release
 * is this file's own #ifdef READER_LOCAL_SERVO collapsed to a compile-time
 * constant: false in the single-board build, where there is no release to
 * lose in the first place, so the fault below can never fire regardless of
 * `paired` or the liveness timer -- see this task's own "a trap that works
 * while reporting a fault is as wrong as one that fails while reporting
 * health." True in the two-board build, where this reduces to exactly the
 * `paired && !peer_alive` this function always checked. */
static void check_release_liveness(void)
{
#ifdef READER_LOCAL_SERVO
    const bool has_remote_release = false;
#else
    const bool has_remote_release = true;
#endif
    bool peer_alive = peer_liveness_is_alive(&release_liveness, esp_timer_get_time());
    if (!local_trap_release_should_report_unreachable(has_remote_release, paired, peer_alive)) {
        return;
    }
    paired = false;
    station_node_state_mark_fault(&node_state);
    send_fault(STATION_FAULT_RELEASE_UNREACHABLE, NULL, 0);
    ESP_LOGW(TAG, "release stopped answering: no longer paired");
}

#ifdef STATION_LINK_GATEWAY
/* Same "ask on every pass, act on true" shape as check_release_liveness()
 * above, for the gateway instead of the release. Deliberately does NOT call
 * send_fault(): there would be nowhere for that uplink to go -- the
 * gateway IS the station uplink's own transport, so losing it is exactly
 * the one condition this build cannot report to the station it is trying
 * to report to. See discover_gateway()'s own comment: send_station_frame()
 * already drops uplinks honestly while gateway_paired is false, and this
 * function's only job is to make that flag go false again once the
 * gateway genuinely stops answering, so a stale MAC is not kept forever. */
static void check_gateway_liveness(void)
{
    const int64_t now = esp_timer_get_time();
    if (!gateway_paired) {
        if (relay_offer_us != 0 && now - relay_offer_us >= (int64_t)RELAY_OFFER_WAIT_MS * 1000) {
            pair_with(relay_offer_mac, true, relay_offer_node_id, relay_offer_rssi, now);
        }
        return;
    }
    /* ESP-NOW's own acknowledgements notice a lost link within a few frames
     * (heartbeats go every 5 s); the silence check covers a relay that still
     * acknowledges but no longer answers, because it lost the gateway. */
    if (trigger_link_watch_failures() >= PARENT_SEND_FAILURES) {
        unpair("frames not acknowledged");
    } else if (now - parent_contact_us > (int64_t)PARENT_SILENCE_MS * 1000) {
        unpair("no answer");
    } else if (!peer_liveness_is_alive(&gateway_liveness, now)) {
        unpair("keepalive timeout");
    }
}
#endif /* STATION_LINK_GATEWAY */

/* Polled once per loop pass, same "ask on every pass, act on true" shape as
 * check_pending_capture_timeout() and check_release_liveness() above. This
 * is the flush trigger the tag-read loop's own reads_batch_add() calls
 * cannot cover on their own: a batch holding one or two reads and then
 * silence -- no 17th read, no clock_trusted change -- would otherwise wait
 * forever for either. See components/reads_batch's own header comment for
 * why this is measured from when the batch opened, not from the most
 * recent read added to it. */
static void check_reads_batch_timeout(void)
{
    if (!reads_batch_poll_timeout(&reads_batch, esp_timer_get_time())) {
        return;
    }
    send_reads("3s timer");
}

/* Keeps the trigger link honest about whether a release is actually there.
 * While unpaired, pings broadcast every REDISCOVER_EVERY_MS, looking for
 * anyone to pair with -- unchanged from before this fix. Once paired, pings
 * the specific release_mac every PEER_LIVENESS_KEEPALIVE_PERIOD_MS instead:
 * the "solve the problem that makes this hard" half of this fix's pairing
 * work. Without this, a healthy paired link carried no traffic at all until
 * a fire, and check_release_liveness() above would have nothing to check
 * liveness against. The reply (LINK_MSG_RELEASE_STATE) is picked up by
 * service_the_link() above, so this never blocks the loop that is reading
 * tags. */
#define REDISCOVER_EVERY_MS 5000

#ifndef READER_LOCAL_SERVO
static void maybe_ping_for_release(void)
{
    static int64_t last_ping_us = 0;

    const int64_t now = esp_timer_get_time();
    const uint32_t period_ms = paired ? PEER_LIVENESS_KEEPALIVE_PERIOD_MS : REDISCOVER_EVERY_MS;
    if (last_ping_us != 0 && (uint32_t)((now - last_ping_us) / 1000) < period_ms) {
        return;
    }
    last_ping_us = now;

    if (paired) {
        trigger_link_send(release_mac, LINK_MSG_PING, NULL, 0);
    } else {
        trigger_link_send(TRIGGER_LINK_BROADCAST, LINK_MSG_PING, NULL, 0);
    }
}
#endif /* READER_LOCAL_SERVO */

#ifdef STATION_LINK_GATEWAY
/* Same shape as maybe_ping_for_release() above, its own timer kept
 * completely separate (a gateway rediscovery attempt must never share a
 * cadence with, or be skipped because of, a release one -- the two links
 * are unrelated) -- GATEWAY_HELLO doubles as both the discovery probe and
 * the paired keepalive, the same way PING does for the release above. */
static void maybe_ping_for_gateway(void)
{
    static int64_t last_ping_us = 0;
    static int64_t last_probe_us = 0;

    const int64_t now = esp_timer_get_time();
    const uint32_t period_ms = gateway_paired ? GATEWAY_KEEPALIVE_MS : REDISCOVER_EVERY_MS;
    if (last_ping_us == 0 || (uint32_t)((now - last_ping_us) / 1000) >= period_ms) {
        last_ping_us = now;
        trigger_link_send(gateway_paired ? gateway_mac : TRIGGER_LINK_BROADCAST,
                          LINK_MSG_GATEWAY_HELLO, NULL, 0);
    }
    /* Through a relay, keep asking whether the gateway itself answers: its
     * GATEWAY_PRESENT switches this trap back to a direct link. */
    if (gateway_paired && via_relay &&
        (uint32_t)((now - last_probe_us) / 1000) >= DIRECT_PROBE_MS) {
        last_probe_us = now;
        trigger_link_send(TRIGGER_LINK_BROADCAST, LINK_MSG_GATEWAY_HELLO, NULL, 0);
    }
}
#endif /* STATION_LINK_GATEWAY */

#ifndef READER_LOCAL_SERVO
/* Forwards a DISARM downlink to the paired release over the trigger link --
 * see this file's header comment for why this must be real. If no release
 * is currently paired, there is nowhere to send it: this is not reported as
 * a fresh fault here, since check_release_liveness() (called every loop
 * pass) already reports STATION_FAULT_RELEASE_UNREACHABLE continuously for
 * as long as that stays true, and a second, identical uplink from this call
 * site would only be noise.
 *
 * Never called in the READER_LOCAL_SERVO build: this board's own DISARM
 * handling (dispatch_station_frame() below) calls local_trap_on_disarm()
 * against its local cycle directly instead -- there is no separate release
 * to forward anything to. */
static void forward_disarm_to_release(void)
{
    if (!paired) {
        ESP_LOGW(TAG, "DISARM downlink: no release paired, nothing to forward it to");
        return;
    }
    trigger_link_send(release_mac, LINK_MSG_DISARM, NULL, 0);
}
#endif /* READER_LOCAL_SERVO */

#ifdef READER_LOCAL_SERVO
/* Into calibration: released first, through the same DISARM path the station
 * uses (without the maintenance flag), so whatever the arm held is let go
 * before anyone moves it. A calibrated trap drives to its saved released
 * angle; an uncalibrated one does not move until the first MOVE, since any
 * angle would be a guess. */
static void enter_calibration(void)
{
    if (calibrating) {
        return;
    }
    boot_arm_at_us = -1;
    (void)apply_local_trap_disarm();
    calibrating = true;
    calibration_angle = -1;
    if (trap_calibrated) {
        calibration_angle = trap_cycle_angle(&local_cycle);
        calibration_moved_us = esp_timer_get_time();
    }
    ESP_LOGI(TAG, "calibration: started from the station");
}

/* Out of calibration: released at the saved released angle, persisted, and,
 * like a boot, armed on its own a few seconds later when calibrated and not
 * disarmed for maintenance. The normal drive below takes the servo back
 * (last_command_us restarts its window even if the angle did not change). */
static void leave_calibration(void)
{
    if (!calibrating) {
        return;
    }
    calibrating = false;
    calibration_angle = -1;
    trap_cycle_init(&local_cycle);
    persist_trap_state(trap_cycle_state(&local_cycle), trap_cycle_angle(&local_cycle));
    const int64_t now_us = esp_timer_get_time();
    last_command_us = now_us;
    if (trap_calibrated && !maintenance_disarmed) {
        boot_arm_at_us = now_us + 3000000;
        ESP_LOGI(TAG, "calibration: finished -- arming on its own shortly");
    } else {
        ESP_LOGI(TAG, "calibration: finished, staying released");
    }
}

/* One CALIBRATE, always answered with a CALIBRATION carrying its msg_id, so
 * the station can resend until it sees the answer: every action is safe to
 * repeat (MOVE is absolute, SAVE writes the same values). */
static void handle_calibrate(const station_calibrate_t *cal, uint16_t msg_id)
{
    const int64_t now_us = esp_timer_get_time();
    uint8_t result = STATION_CALIBRATION_OK;

    switch (cal->action) {
    case STATION_CALIBRATE_REPORT:
        break;
    case STATION_CALIBRATE_START:
        enter_calibration();
        break;
    case STATION_CALIBRATE_MOVE:
        if (cal->angle > 180) {
            result = STATION_CALIBRATION_BAD_ANGLE;
            break;
        }
        enter_calibration();
        calibration_angle = cal->angle;
        calibration_moved_us = now_us;
        break;
    case STATION_CALIBRATE_SAVE:
        if (cal->released > 180 || cal->armed > 180) {
            result = STATION_CALIBRATION_BAD_ANGLE;
            break;
        }
        if (!trap_cycle_geometry_valid(cal->released, cal->armed)) {
            result = STATION_CALIBRATION_BAD_GEOMETRY;
            break;
        }
        enter_calibration();
        if (trap_calibration_save(cal->released, cal->armed) != ESP_OK) {
            result = STATION_CALIBRATION_SAVE_FAILED;
            ESP_LOGW(TAG, "calibration: NVS refused released %u, armed %u",
                     (unsigned)cal->released, (unsigned)cal->armed);
            break;
        }
        trap_cycle_set_geometry(cal->released, cal->armed);
        saved_released = cal->released;
        saved_armed = cal->armed;
        trap_calibrated = true;
        /* trap_calibration_save() cleared the persisted trap state, the
         * maintenance flag with it; RAM follows. */
        maintenance_disarmed = false;
        ESP_LOGI(TAG, "calibration: saved, released %u, armed %u", (unsigned)cal->released,
                 (unsigned)cal->armed);
        break;
    case STATION_CALIBRATE_END:
        leave_calibration();
        break;
    default:
        result = STATION_CALIBRATION_UNKNOWN_ACTION;
        break;
    }

    if (calibrating) {
        calibration_last_command_us = now_us;
    }
    send_calibration_report(msg_id, cal->action, result);
}
#endif /* READER_LOCAL_SERVO */

/* ARM/DISARM/SET_TARGETS/TIME_SYNC/ACK are the downlink types this slice
 * understands; everything else is dropped silently, as scoped. ACK is
 * decoded only far enough to feed hello_announce_on_ack() -- see this
 * function's own STATION_MSG_ACK branch below and components/hello_announce
 * for why HELLO is the one uplink in this file that needs to know. Split
 * out of service_station_link() so every transport -- UART0's own
 * byte-at-a-time decode loop below, and the STATION_LINK_GATEWAY frame
 * already decoded in service_the_link() above -- runs the exact same
 * dispatch: "the same frames, the same COBS ... nothing above it changes"
 * applies to this switch too, not only to the wire codec. */
static void dispatch_station_frame(const link_frame_t *frame)
{
    if (frame->node_id != self_node_id && frame->node_id != LINK_BROADCAST_NODE_ID) {
        return; /* addressed to a different node */
    }

    if (frame->msg_type == STATION_MSG_ARM) {
        station_arm_t arm;
        if (station_decode_arm(frame->payload, frame->payload_len, &arm)) {
            /* expires_epoch is decoded and then ignored, in both builds: ARM
             * is a position command now, not a state transition this node may
             * refuse, and a position command is always obeyed -- see this
             * file's own header comment for the open-loop reasoning (no
             * feedback path exists to justify a node holding an opinion about
             * whether it is armed). This node used to judge expires_epoch
             * against its own clock (local_trap_arm_expiry_verdict(), removed
             * 2026-09-27) and could refuse a stale ARM
             * (STATION_FAULT_ARM_EXPIRED) or obey-and-flag one it could not
             * judge (STATION_FAULT_ARM_EXPIRY_UNVERIFIABLE, see both codes'
             * own comments in station_proto.h) -- neither can happen anymore.
             * expires_epoch stays on the wire (station_arm_t is unchanged)
             * only because the station still sends it; nothing here reads
             * it. */
            (void)arm;
#ifdef READER_LOCAL_SERVO
            /* This board's own servo IS the mechanism now: ARM starts the
             * same sweep a person's button press at the trap used to --
             * see this file's own header comment and
             * components/local_trap's for why local_trap_on_arm() (which
             * calls trap_cycle_on_arm_press(), UNGUARDED, allowing a re-arm
             * from FIRED) is the right door here, not
             * station_node_state_arm() (GUARDED, refuses while FIRED --
             * exactly right for the two-board build below, exactly wrong
             * here: that guard exists to require a person at the trap, and
             * here the "person" is this call itself). Always obeyed: there is
             * no acceptance verdict left to switch on. */
            if (calibrating) {
                /* Same refusal code as below: the station cancels the ARM. */
                static const char reason[] = "en calibracion";
                send_fault(STATION_FAULT_ARM_REQUIRES_PRESENCE, (const uint8_t *)reason,
                           (uint8_t)(sizeof(reason) - 1));
                ESP_LOGW(TAG, "ARM downlink refused: this trap is being calibrated");
            } else if (!trap_calibrated) {
                /* Code 5 is the one the station treats as a refusal: it
                 * cancels the pending ARM instead of resending it forever. */
                static const char reason[] = "sin calibrar";
                send_fault(STATION_FAULT_ARM_REQUIRES_PRESENCE, (const uint8_t *)reason,
                           (uint8_t)(sizeof(reason) - 1));
                ESP_LOGW(TAG, "ARM downlink refused: this trap is not calibrated");
            } else {
                set_maintenance(false);
                report_interrupted_arm = false;
                apply_local_trap_arm();
                ESP_LOGI(TAG, "ARM downlink: starting the sweep (cycle state now %d)",
                         (int)trap_cycle_state(&local_cycle));
            }
#else
            /* ARM can no longer arm anything: see this file's own
             * header comment -- the servo only winds because a person
             * places the cord and presses the button on device 2, and
             * no downlink can stand in for that. Silently dropping the
             * command was rejected: the operator's ARM would then sit
             * "pending" on the station's page forever, with nothing
             * ever explaining why -- the same stale, unexplained state
             * docs/pending.md already names as this project's worst
             * failure shape. FAULT is the only uplink this slice
             * implements that reaches the operator at all, so it is
             * reused here -- not because a device is broken, but
             * because it is the one channel honest enough to say "this
             * did not happen, and here is why" instead of leaving the
             * page silent. See STATION_FAULT_ARM_REQUIRES_PRESENCE's
             * own comment for the tradeoff this makes. */
            send_fault(STATION_FAULT_ARM_REQUIRES_PRESENCE, NULL, 0);
            ESP_LOGW(TAG, "ARM downlink rejected: arming needs a person at the trap");
#endif /* READER_LOCAL_SERVO */
        }
    } else if (frame->msg_type == STATION_MSG_DISARM) {
        if (station_decode_disarm(frame->payload, frame->payload_len)) {
#ifdef READER_LOCAL_SERVO
            /* Releases locally, without recording a capture -- same
             * physical motion FIRE uses, reported as IDLE never FIRED (see
             * trap_cycle_on_disarm()'s own doc comment). local_trap_sync_
             * node_state() below (the main loop's per-tick call) picks up
             * the resulting IDLE/no-op on its very next pass; no separate
             * sync call is needed here. */
            set_maintenance(true);
            boot_arm_at_us = -1;
            trap_cycle_disarm_result_t result = apply_local_trap_disarm();
            if (result == TRAP_CYCLE_DISARM_RELEASED) {
                ESP_LOGI(TAG, "DISARM: released locally, no capture recorded");
            }
#else
            /* DISARM forwards to the release: only it can command the
             * servo, and this node no longer keeps an armed bit of its
             * own to fake standing down with -- see this file's own
             * header comment. */
            forward_disarm_to_release();
#endif /* READER_LOCAL_SERVO */
        }
    } else if (frame->msg_type == STATION_MSG_SET_TARGETS) {
        station_set_targets_t part;
        if (station_decode_set_targets(frame->payload, frame->payload_len, &part)) {
            /* messages.md's open question 2, answered 2026-09-26: the
             * target list is shared by the whole network, so this frame
             * may arrive addressed to LINK_BROADCAST_NODE_ID -- already
             * let through by this function's own node_id check above,
             * the same as every other downlink type here. Versioning
             * stays per trap regardless (messages.md: "the list is one,
             * the confirmation stays per trap"), which is exactly what
             * target_list_apply_part()'s own per-node state already is. */
            target_list_part_result_t r = target_list_apply_part(
                &targets, part.targets_version, part.seq, part.seq_total, part.count, part.tags);
            if (r == TARGET_LIST_PART_COMPLETED) {
                /* Persist BEFORE anything else touches targets: an
                 * applied-but-unsaved list is exactly the "state that
                 * was true once, presented as true now" defect
                 * docs/pending.md names, the instant power is cut
                 * before the next line runs. */
                persist_targets_after_set_targets();
                /* Unsolicited TARGETS, closing the gap
                 * adapters/command_sender.py's own docstring admits:
                 * every list the station pushes is "correct-and-
                 * unconfirmed, never correct-and-delivered" until
                 * something reports back. Firing this from COMPLETED
                 * alone -- never ACCEPTED, never DUPLICATE -- is what
                 * keeps it from firing on a partial reassembly or an
                 * unchanged version: COMPLETED is reported at most once
                 * per genuinely new generation, and a resend of the
                 * version already committed is reported DUPLICATE
                 * instead (target_list_apply_part()'s own contract, see
                 * target_list.h), so this line can never run for a
                 * SET_TARGETS that re-delivers what this node already
                 * holds. */
                send_targets_reply();
            } else if (r == TARGET_LIST_PART_TOO_LARGE) {
                /* Fail loudly, per target_list.h's own contract: the
                 * previously committed list is untouched, and the
                 * operator must be told this edit did not fit rather
                 * than see it silently truncated or simply never
                 * confirmed. */
                send_fault(STATION_FAULT_TARGET_LIST_TOO_LARGE, NULL, 0);
                ESP_LOGW(TAG, "SET_TARGETS downlink rejected: seq_total %u exceeds this node's own capacity",
                         (unsigned)part.seq_total);
            } else if (r == TARGET_LIST_PART_MALFORMED) {
                ESP_LOGW(TAG, "SET_TARGETS downlink part refused: seq %u/%u does not fit this generation",
                         (unsigned)part.seq, (unsigned)part.seq_total);
            }
            /* ACCEPTED and DUPLICATE need no action here: the first is
             * still waiting on more parts, and the second changed
             * nothing -- see target_list_part_result_t's own doc
             * comment. */
        }
    } else if (frame->msg_type == STATION_MSG_GET_TARGETS) {
        /* Empty payload -- messages.md: "--, answered with TARGETS", the
         * same shape GET_STATE uses for HEARTBEAT -- checked the same way
         * STATION_MSG_DISARM's own payload is checked just above: a frame
         * declaring payload bytes it should not have is refused rather than
         * answered. Safe to repeat: send_targets_reply() only ever reads
         * the COMMITTED list, so answering the same GET_TARGETS twice just
         * resends the same bytes. */
        if (station_decode_get_targets(frame->payload, frame->payload_len)) {
            send_targets_reply();
        }
    } else if (frame->msg_type == STATION_MSG_RESOLVE_CAPTURE) {
        /* The operator answered the capture (Capturado / Sin colibri): the
         * last tag is free to fire again. Only memory changes here, so the
         * station's second copy of the frame is harmless. */
        if (station_decode_resolve_capture(frame->payload, frame->payload_len)) {
#ifdef READER_LOCAL_SERVO
            if (have_last_fired_tag) {
                have_last_fired_tag = false;
                ESP_LOGI(TAG, "capture answered in the app: the last tag can fire the trap again");
            }
#endif
        }
    } else if (frame->msg_type == STATION_MSG_CALIBRATE) {
        /* Only the single-board trap has a latch of its own to calibrate. */
        station_calibrate_t cal;
        if (station_decode_calibrate(frame->payload, frame->payload_len, &cal)) {
#ifdef READER_LOCAL_SERVO
            handle_calibrate(&cal, frame->msg_id);
#endif
        }
    } else if (frame->msg_type == STATION_MSG_TIME_SYNC) {
        station_time_sync_t sync;
        if (station_decode_time_sync(frame->payload, frame->payload_len, &sync)) {
            /* The station only ever sends this while its own clock is
             * trustworthy (clock_trust.py's may_distribute_time() gate,
             * checked at the moment of sending -- design.md section 5).
             * set_rtc() still runs pcf8523_epoch_to_regs()'s own range
             * check, so a malformed or out-of-range epoch is refused
             * rather than partially written. */
            storage_request_rtc_set(sync.epoch);
        }
    } else if (frame->msg_type == STATION_MSG_ACK) {
        station_ack_t ack;
        if (station_decode_ack(frame->payload, frame->payload_len, &ack)) {
            /* The only ack_required uplink this file sends is HELLO, so this
             * is the only thing an incoming ACK could ever be for -- see
             * send_station_frame()'s own header comment. hello_announce_on_ack()
             * itself checks acked_msg_id against the HELLO actually pending,
             * so an ACK for anything else (there is nothing else yet) is
             * safely ignored rather than assumed. */
            (void)hello_announce_on_ack(&hello, ack.acked_msg_id);
        }
    }
}

#ifdef STATION_LINK_GATEWAY
/* A no-op for this transport, deliberately: a LINK_MSG_STATION_DOWNLINK
 * frame is already decoded and dispatched inline, the moment
 * service_the_link() drains it off the trigger link's own shared rx_queue
 * -- see that function's own STATION_LINK_GATEWAY branch. A second drain
 * here would be reading from the same queue a second time per loop pass,
 * racing service_the_link() for frames that already have exactly one
 * consumer. reader_main()'s main loop still calls this function every
 * pass, unconditionally -- keeping it present, rather than wrapping its
 * one call site in its own new #ifdef chain, is what lets every transport
 * share that one call site. */
static void service_station_link(void)
{
}
#else
/* Drains whatever the station has sent, with no wait, from the loop -- same
 * shape as service_the_link() above. */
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
        dispatch_station_frame(&frame);
    }
}
#endif /* STATION_LINK_GATEWAY */

/* Reader TXD into UART2 RX. Nothing is wired to the module's RXD: see the
 * wiring document. */
#define READER_UART        UART_NUM_2
/* Overridable from the build so the wire can be moved to another pin without
 * editing this file: a bring-up test that tells a dead GPIO input apart from a
 * module that is not transmitting needs to try a second pin, and hardcoding
 * the first one is what makes that awkward. */
#ifndef READER_RX_GPIO
#define READER_RX_GPIO     27
#endif
#define READER_TX_GPIO     UART_PIN_NO_CHANGE
#ifndef READER_BAUD
#define READER_BAUD        19200
#endif
#ifndef READER_PARITY
#define READER_PARITY      UART_PARITY_EVEN
#endif

/* High-side switch that powers the module, standing in for the original
 * firmware's RFID_EN. Harmless when the module is on a bench supply. */
#define READER_POWER_GPIO  25

/* The module's LED output. It pulses when the module reads a tag, so watching
 * it tells us whether the reader is alive and seeing the animal even when the
 * serial side is misbehaving. Two independent witnesses beat one. */
#ifndef READER_LED_GPIO
#define READER_LED_GPIO    4
#endif

/* The single-board trap's servo signal. Defined here, above SCAN_PINS, because
 * the scan has to leave this pin alone. */
#ifndef SERVO_GPIO
#define SERVO_GPIO         26
#endif

/* Onboard LED on most ESP32 DevKit v1 boards. Confirmed free before use: not
 * READER_RX_GPIO (14 in the real build), not READER_LED_GPIO (4), not
 * READER_POWER_GPIO (25), not one of UART0's pins (the station link), and
 * wiring.md itself only reserves GPIO2 for the release board's status LED --
 * it lists nothing on the reader's own pinout. Overridable from the build the
 * same way READER_RX_GPIO is. */
#ifndef STATUS_LED_GPIO
#define STATUS_LED_GPIO    2
#endif

/* A 12-byte frame takes about 7 ms at 19200 8E1, so a read that comes back
 * empty after this long is real silence on the line, not a gap inside a frame.
 * Modbus RTU delimits frames exactly that way. */
#define READER_IDLE_MS     50

#define RX_CHUNK           64

/* ~1.1 ms at 19200 8E1; see reader_uart_init(). */
#define READER_RX_TOUT_SYMBOLS 2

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
 * internal pulls, so this test cannot classify them).
 *
 * 26 is excluded too when this build drives the servo, and that exclusion is
 * load-bearing rather than tidy. servo_init() runs *before* this scan so the
 * arm is parked at a known angle from the first instant; the scan then calls
 * gpio_config() with GPIO_MODE_INPUT on every pin in this list, which takes
 * the pin back from the LEDC peripheral and leaves it a plain input. The PWM
 * stops and never returns -- while trap_cycle keeps counting degrees and
 * reporting ARMED, because it has no way to see a pin.
 *
 * Measured on the bench 2026-09-26: the station showed `armed`, the command
 * was confirmed by the node's own heartbeat, and the arm never moved. The
 * same board had driven the servo correctly minutes earlier under
 * apps/release/main.c, which runs no scan. */
static const int SCAN_PINS[] = {4, 5, 13, 14, 16, 17, 18, 19, 21, 22, 23,
#ifndef READER_LOCAL_SERVO
                                26,
#endif
                                27, 32, 33};

/* Finds the wire. A serial transmitter holds its line HIGH when idle and drags
 * it around when it talks, so the pin it is connected to stops obeying the
 * internal pulls. Anything else floats. */
static void scan_for_the_transmitter(void)
{
    ESP_LOGI(TAG, "scanning for a driven line...");

    for (size_t i = 0; i < sizeof(SCAN_PINS) / sizeof(SCAN_PINS[0]); i++) {
        int pin = SCAN_PINS[i];
#ifdef READER_LOCAL_SERVO
        /* gpio_config() would take the pin back from LEDC: see SCAN_PINS. */
        if (pin == SERVO_GPIO) {
            continue;
        }
#endif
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
        /* The 'E' in 8E1, easy to miss. Overridable from the build: the
         * original firmware's SERIAL_8E1 was read off *its* reader, and a
         * module sourced elsewhere may not agree. A parity mismatch is worth
         * being able to rule out in a rebuild rather than an argument -- it
         * is one of the few faults that yields no bytes at all instead of
         * corrupt ones, which is exactly what we are looking at. */
        .parity    = READER_PARITY,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(READER_UART, RX_CHUNK * 4, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(READER_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(READER_UART, READER_TX_GPIO, READER_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    /* Hand a frame to the ring buffer READER_RX_TOUT_SYMBOLS character
     * times after its last byte instead of the driver's default 10
     * (~5.7 ms at 19200 8E1): it sits on the tag -> fire path. A frame
     * split by a longer gap is harmless -- rfid_frame_feed() is
     * incremental and keeps its place across reads. */
    ESP_ERROR_CHECK(uart_set_rx_timeout(READER_UART, READER_RX_TOUT_SYMBOLS));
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

/* When the module's latest LED pulse started and when its LED last moved,
 * in esp_timer microseconds truncated to 32 bits: one aligned word each, so
 * the task reads them without tearing, and deltas stay right across the
 * ~71 min wrap. Edges closer than LED_BURST_GAP_US belong to one pulse (the
 * GPIO interrupts on both edges). Used only to measure LED -> frame
 * latency; nothing decides on it. esp_timer_get_time() is IRAM-safe here
 * (CONFIG_ESP_TIMER_IN_IRAM=y). */
#define LED_BURST_GAP_US 300000u
static volatile uint32_t led_burst_start_us32 = 0;
static volatile uint32_t led_last_edge_us32 = 0;

static void IRAM_ATTR led_isr(void *arg)
{
    (void)arg;
    const uint32_t now = (uint32_t)esp_timer_get_time();
    if (led_edges == 0 || (uint32_t)(now - led_last_edge_us32) > LED_BURST_GAP_US) {
        led_burst_start_us32 = now;
    }
    led_last_edge_us32 = now;
    led_edges++;
}

/* Milliseconds from the start of the module's latest LED pulse to at_us,
 * or -1 when the LED has not moved in the 2 s before it. */
static int32_t led_ms_before(int64_t at_us)
{
    const uint32_t at = (uint32_t)at_us;
    if (led_edges == 0 || (uint32_t)(at - led_last_edge_us32) > 2000000u) {
        return -1;
    }
    return (int32_t)((uint32_t)(at - led_burst_start_us32) / 1000u);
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

/* One decision, one write, once per loop pass -- no task, no timer. The mode
 * is derived fresh from `paired` every call, rather than cached and updated
 * on transition, because `paired` already is the state; recomputing from it
 * can never drift out of sync with what the rest of this file believes,
 * which a separately-tracked "current mode" variable could.
 * status_led_is_on() (components/status_led) does the actual blink-pattern
 * arithmetic; this is only the GPIO write.
 *
 * This board's LED used to also mirror node_state (ARMED/FIRED, with FAULT
 * falling back to plain IDLE) -- three readings squeezed out of a board that
 * has no armed state of its own and was only ever reporting somebody else's.
 * That mirroring is exactly what made "solid" ambiguous across the two
 * boards (see status_led.h's own doc comment on STATUS_LED_ARMED for the
 * full argument): a person glancing at this LED could not tell, without
 * already knowing this board, whether solid meant "the reader thinks the
 * trap is armed" or "the release itself is armed" -- the same physical
 * light standing in for a fact only the release can actually vouch for.
 *
 * This LED now reports exactly one fact this board can vouch for on its
 * own: whether its paired release is answering. Everything the old mirror
 * used to show -- armed, fired, fault -- is either visible on the release's
 * own LED (which owns those facts and sits at the same trap) or on the
 * station page (this fix's own HEARTBEAT/CAPTURED/FAULT uplink). The two
 * boards are read together, at the same trap, so a solid reader LED next to
 * a solid release LED reads as one composite answer -- "the link is up, and
 * the net is armed" -- rather than as one ambiguous universal fact. */
static void update_status_led(void)
{
#ifdef READER_LOCAL_SERVO
    /* One board, one LED, two facts to carry -- the split above assumes a
     * release board with an LED of its own, and there isn't one. Reading
     * `paired` here was a real bug: discover_release() is compiled out of
     * this build, so that flag can never become true and the LED blinked
     * "unpaired" forever on a trap that was working (bench, 2026-09-27).
     * The composition rule lives in components/local_trap, host-tested. */
    status_led_mode_t mode = local_trap_led_mode(trap_cycle_state(&local_cycle),
                                                 gateway_paired);
#else
    /* Honest now, not just once: `paired` is cleared by
     * check_release_liveness() the moment the release stops answering, not
     * only ever set -- see peer_liveness.h and this fix's report. */
    status_led_mode_t mode = paired ? STATUS_LED_CONNECTED : STATUS_LED_UNPAIRED;
#endif

    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    gpio_set_level(STATUS_LED_GPIO, status_led_is_on(mode, now_ms) ? 1 : 0);
}

#ifdef READER_LOCAL_SERVO
/* One ESP32 is now the whole trap: the servo signal was physically rewired
 * from the release board's own PWM pin onto THIS board's GPIO26, so this
 * board owns components/trap_cycle directly and ticks/sweeps/reports it
 * itself -- see this file's own header comment for the full architecture
 * change this build adds, and components/local_trap's for the three
 * decisions ("ARM must be accepted while FIRED", "must not report armed
 * before the wall", "must not fault for a release that no longer exists")
 * that had to be pulled out of this file to be host-tested at all.
 *
 * GPIO26 matches apps/release/main.c's own SERVO_GPIO -- the same pin
 * number on a physically distinct board is not a collision, the same
 * reasoning apps/release/main.c's own ARM_BUTTON_GPIO comment already gives
 * for GPIO33 (SD_CS_GPIO here, ARM_BUTTON_GPIO there -- two ESP32s that
 * "share no wire at all" per docs/design.md). This board's other pins are
 * RTC_SDA/SCL_GPIO (21/22), SD_SCK/MISO/MOSI/CS (18/19/23/33),
 * READER_RX_GPIO (14 or 27), READER_POWER_GPIO (25), READER_LED_GPIO (4)
 * and STATUS_LED_GPIO (2) -- GPIO26 is free.
 *
 * angle_to_pulse_us()/servo_write()/the LEDC setup are the same formulas
 * apps/release/main.c already had, proven once in components/servo_pwm
 * (host-tested) rather than carried here as a second, unverified copy. */
#define SERVO_FREQ_HZ       50
#define SERVO_PERIOD_US     (1000000 / SERVO_FREQ_HZ)
#define SERVO_MIN_US        500
#define SERVO_MAX_US        2400
#define LEDC_DUTY_RES       LEDC_TIMER_14_BIT
#define LEDC_SPEED_MODE     LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL        LEDC_CHANNEL_0

/* Stops driving the servo: zero duty means no pulses at all, so it goes limp
 * and silent. The trap must be holding nothing when this is called -- see
 * local_trap_servo_should_be_driven() for when that is true.
 *
 * Deliberately a zero duty and not ledc_stop(): stopping the channel takes it
 * out of service, and bringing it back is not simply writing a duty again.
 * Zero duty leaves the timer and channel configured, so the next real angle
 * starts the pulses immediately. Measured on the bench 2026-09-26 -- with
 * ledc_stop() here the trap silenced correctly and then would not arm. */
static void servo_release(void)
{
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_SPEED_MODE, LEDC_CHANNEL, 0));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_SPEED_MODE, LEDC_CHANNEL));
}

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

    /* Parks at rest immediately -- the same reason apps/release/main.c's
     * own servo_init() does this before anything else can run: a reboot
     * mid-arm must not leave the PWM signal at whatever duty the LEDC
     * peripheral happens to reset to. See docs/pending.md's own "a release
     * board that reboots while armed frees the animal in silence" -- this
     * is that same physical fact, now on this board, unchanged by moving
     * the servo here (trap_cycle_init() still always yields IDLE at rest,
     * "regardless of whatever was in memory before"). Not fixed by this
     * change, and not worsened by it either -- see this file's own header
     * comment on why a mechanical latch, not firmware, is the real fix.
     *
     * The park goes to the restored angle, not to rest: rest IS the release
     * position, so parking there would fire a trap restored as ARMED.
     * Requirement R5. Uncalibrated, nothing is driven at all. */
    if (trap_calibrated) {
        servo_write(trap_cycle_angle(&local_cycle));
    }
}
#endif /* READER_LOCAL_SERVO */

#ifdef READER_HUNT
/* Bring-up only, and it never returns: find which pin the module's TXD is
 * actually on, instead of deducing it.
 *
 * probe_rx_line() answers "is GPIO27 driven?" and scan_for_the_transmitter()
 * answers "which pin is held high at boot?" -- both are single instants, and
 * both were ambiguous here: a floating pin picks up ambient noise (9, then 31,
 * then 51 edges across three boots) and a strapping pull-up looks exactly like
 * an idle TXD. This asks the one question neither can: when a tag is passed,
 * which pin carries the burst? At 19200 baud a frame is hundreds of
 * transitions in a few milliseconds, so the real line stands a long way clear
 * of ambient noise, and it correlates with the moment somebody's hand moves.
 *
 * Polled rather than interrupt-driven on purpose: fifteen ISRs firing on noise
 * would drown the report we are trying to read. */
static void hunt_for_the_transmitter(void)
{
    enum { PIN_COUNT = sizeof(SCAN_PINS) / sizeof(SCAN_PINS[0]) };

    for (size_t i = 0; i < PIN_COUNT; i++) {
        const gpio_config_t io = {
            .pin_bit_mask = 1ULL << SCAN_PINS[i],
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&io));
    }

    ESP_LOGI(TAG, "hunting: pass the tag -- the TXD is whichever pin bursts");

    int last[PIN_COUNT];
    uint32_t edges[PIN_COUNT];

    for (;;) {
        for (size_t i = 0; i < PIN_COUNT; i++) {
            last[i] = gpio_get_level(SCAN_PINS[i]);
            edges[i] = 0;
        }

        /* Short windows, yielding between them: a multi-second busy loop on
         * the main task starves the idle task and trips the watchdog. */
        const int64_t until = esp_timer_get_time() + 500000;
        while (esp_timer_get_time() < until) {
            for (size_t i = 0; i < PIN_COUNT; i++) {
                const int now = gpio_get_level(SCAN_PINS[i]);
                if (now != last[i]) {
                    edges[i]++;
                    last[i] = now;
                }
            }
        }

        char line[220];
        int n = 0;
        for (size_t i = 0; i < PIN_COUNT && n < (int)sizeof(line) - 1; i++) {
            n += snprintf(line + n, sizeof(line) - (size_t)n, "%d:%lu ", SCAN_PINS[i],
                          (unsigned long)edges[i]);
        }
        ESP_LOGI(TAG, "edges/500ms  %s", line);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
#endif

static void log_tag(const uint8_t tag[RFID_TAG_BYTES], uint32_t count, int32_t led_to_frame_ms)
{
    char hex[RFID_TAG_BYTES * 2 + 1];
    for (int i = 0; i < RFID_TAG_BYTES; i++) {
        snprintf(&hex[i * 2], 3, "%02X", tag[i]);
    }
    if (led_to_frame_ms < 0) {
        ESP_LOGI(TAG, "tag=%s count=%" PRIu32 " LED->frame: no LED pulse in the last 2 s", hex, count);
    } else {
        ESP_LOGI(TAG, "tag=%s count=%" PRIu32 " LED->frame: %" PRId32 " ms", hex, count, led_to_frame_ms);
    }
}

/* ---- The tag path, on the logic task ----
 *
 * reader_task (below) only turns UART bytes into frames; everything a read
 * means -- the fire decision, the servo, the uplink batch, the SD line -- is
 * decided here, on the one task that also owns the trap's state and the radio,
 * so none of that state is ever touched from two tasks. */
typedef struct {
    uint8_t tag[RFID_TAG_BYTES];
    int64_t seen_us;
    int32_t led_to_frame_ms;
} tag_read_t;

static uint32_t tags_handled = 0;

static void handle_tag(const tag_read_t *read)
{
    const uint8_t *tag = read->tag;
    tag_seen_us = read->seen_us;
    /* Logged below, after the fire decision: a log line on
     * UART0 at 115200 busy-waits ~7 ms, and two of them used to
     * run before the servo moved. */
    const uint32_t tag_number = ++tags_handled;
    const int32_t led_to_frame_ms = read->led_to_frame_ms;
    reads_today++;
    /* Cheap (esp_timer arithmetic, no I2C) -- see current_epoch()'s
     * own comment for why this is safe on the tag -> fire path
     * that ask_the_release_to_fire() below is about to run.
     * last_read_epoch itself is left untouched while the clock
     * is unset, which is exactly the desired "still honestly 0,
     * or still whatever the last trustworthy read was" for
     * HEARTBEAT's own field; read_epoch/read_epoch_trustworthy
     * below are this same call's result kept for the SD record,
     * which -- unlike last_read_epoch -- must never carry a
     * stale trustworthy epoch forward into an untrustworthy
     * read: storage_request_sd_append() below always gets this read's own
     * trust state, never a leftover one. */
    uint32_t read_epoch = 0;
    bool read_epoch_trustworthy = current_epoch(&read_epoch);
    if (read_epoch_trustworthy) {
        last_read_epoch = read_epoch;
    }

    /* The gate this whole protocol slice exists for: a disarmed
     * trap that reads a target tag does not fire.
     * target_list_contains() reads only the COMMITTED list --
     * never a list still being reassembled, and never the
     * compiled-in TARGET_TAG this used to be. Pulled into
     * station_should_attempt_fire() (components/station_proto)
     * so this exact decision is host-tested, including against
     * the station link this file now also carries -- see that
     * function's own header comment. */
    if (station_should_attempt_fire(&node_state, target_list_contains(&targets, tag))) {
#ifdef READER_LOCAL_SERVO
        /* No ESP-NOW round trip: this board's own servo is
         * GPIO26, so trap_cycle_on_fire() against the LOCAL
         * cycle either releases the mechanism synchronously,
         * in this same pass, or (mid-ARMING, already FIRED --
         * see trap_cycle_on_fire()'s own guard) does nothing,
         * both known immediately, with nothing to await and
         * nothing that can time out. This is what makes
         * pending_capture unnecessary here: trap_cycle's own
         * ARMED-only gate already refuses a second fire while
         * FIRED, which is a stronger, physically-true guard
         * than a timer ever was. */
        const int64_t fire_now_us = esp_timer_get_time();
        if (local_trap_tag_held_off(have_last_fired_tag, last_fired_tag, tag,
                                    RFID_TAG_BYTES,
                                    (uint32_t)((fire_now_us - last_fired_us) / 1000))) {
            /* Same bird, still at the antenna since the last release. */
            ESP_LOGI(TAG, "not firing: same tag as the last release %" PRId64 " s ago (held until the capture is answered in the app, or %u min)",
                     (fire_now_us - last_fired_us) / 1000000,
                     (unsigned)(LOCAL_TRAP_SAME_TAG_HOLDOFF_MS / 60000u));
        } else if (trap_cycle_on_fire(&local_cycle) == TRAP_CYCLE_FIRE_RELEASED) {
            /* ARMED -> FIRED, guaranteed by RELEASED: always a
             * real state change, so no before/after guard is
             * needed here, unlike the tick above. */
            memcpy(last_fired_tag, tag, RFID_TAG_BYTES);
            have_last_fired_tag = true;
            last_fired_us = fire_now_us;
            released_at_us = fire_now_us;
            /* FIRED is made durable before the servo moves, so a
             * brownout from the release surge reboots into
             * re-arming instead of believing it is still armed. */
            const int64_t nvs_start_us = esp_timer_get_time();
            persist_trap_state(trap_cycle_state(&local_cycle), trap_cycle_angle(&local_cycle));
            const int64_t nvs_end_us = esp_timer_get_time();
            servo_write(trap_cycle_angle(&local_cycle));
            const int64_t pwm_us = esp_timer_get_time();
            local_trap_sync_node_state(trap_cycle_state(&local_cycle), &node_state);
            send_captured(tag);
            /* frame->PWM is this firmware's whole share. The
             * servo then sees the new pulse width within one
             * 20 ms PWM period, plus its own travel. */
            ESP_LOGI(TAG, "FIRED locally: frame->PWM %" PRId64 " us (NVS %" PRId64 " us), LED->frame %" PRId32 " ms%s",
                     pwm_us - tag_seen_us, nvs_end_us - nvs_start_us, led_to_frame_ms,
                     led_to_frame_ms < 0 ? " (no LED pulse seen)" : "");
        }
#else
        /* FIRE is sent here, at most -- never a CAPTURED. Whether
         * this genuinely becomes a capture, a FAULT, or nothing
         * (unpaired, still in cooldown, or a fire already
         * AWAITING) is decided later, the moment -- or if -- the
         * release actually confirms it. See
         * ask_the_release_to_fire()'s own comment for why
         * reporting a capture right here, on send alone, was the
         * bug this fix closes. */
        ask_the_release_to_fire(tag);
#endif /* READER_LOCAL_SERVO */
    }

    /* Always last for this read, strictly after the fire
     * decision above -- every read the module reports gets a
     * line, target or not, armed or not, but never at the cost
     * of delaying FIRE. See sd_record_append()'s own section
     * header comment for the full argument. */
    log_tag(tag, tag_number, led_to_frame_ms);
    storage_request_sd_append(tag, read_epoch, read_epoch_trustworthy);

    /* Same call site as sd_record_append() just above, and for
     * the same reason: every read the module reports enters the
     * batch, target or not, armed or not -- see reads_batch.h's
     * own header comment and this file's global reads_batch
     * declaration for why this closes the exact gap this change
     * exists to close (the uplink used to only ever mention a
     * tag via send_captured(), on a fire). This is otherwise a
     * SEPARATE path from the SD write above -- no shared state,
     * no shared buffer -- so a stalled or failed uplink batch can
     * never cost the SD record, and a degraded card (sd_present
     * latched false, above) never holds back the uplink either. */
    reads_batch_add_result_t rb = reads_batch_add(
        &reads_batch, tag, read_epoch, read_epoch_trustworthy, tag_seen_us);
    if (rb == READS_BATCH_REJECTED_TRUST_CHANGE) {
        /* The open batch's clock_trusted disagrees with this
         * read's own -- flush what is already there, under its
         * own honest flag, before this read can join anything.
         * See reads_batch_add_result_t's own doc comment: the
         * retry below always succeeds, since a batch this just
         * emptied has no flag left to disagree with. */
        send_reads("clock_trusted changed");
        rb = reads_batch_add(&reads_batch, tag, read_epoch,
                             read_epoch_trustworthy, tag_seen_us);
    }
    if (rb == READS_BATCH_FLUSH_COUNT) {
        send_reads("17 reads");
    }
}

/* ---- reader_task: the RFID module's UART, nothing else ----
 *
 * Highest of this file's tasks and alone on the second core, so a frame is
 * timestamped the moment it completes and queued to the logic task, whatever
 * that task or the radio are doing. It never waits on anything but the UART. */
#define TAG_QUEUE_DEPTH 32
#define READER_TASK_STACK 4096
#define READER_TASK_PRIORITY 6
#define LOGIC_TASK_PRIORITY 4
/* How long the logic task waits for a tag before its next pass: the bound on
 * how late a radio frame or a timer is looked at. */
#define LOGIC_IDLE_MS 20
static QueueHandle_t tag_queue = NULL;

static void reader_task(void *arg)
{
    (void)arg;
    rfid_frame_parser_t parser;
    rfid_frame_init(&parser, RFID_DEFAULT_DEVICE_ID);

    uint8_t chunk[RX_CHUNK];
    tag_read_t read;
    uint32_t frames = 0;
    uint32_t dropped = 0;
    uint32_t quiet_periods = 0;
    uint32_t last_led_edges = 0;

    for (;;) {
        /* Block for the first byte only, then take whatever else is already
         * buffered. Asking for sizeof(chunk) at once made uart_read_bytes()
         * wait a further READER_IDLE_MS after every frame for bytes that
         * never came (its timeout applies per ring-buffer receive, IDF
         * 6.0.1), and those 50 ms sat between the frame and the servo. The
         * line is still called quiet only after READER_IDLE_MS with nothing
         * at all. */
        int len = uart_read_bytes(READER_UART, chunk, 1, pdMS_TO_TICKS(READER_IDLE_MS));
        if (len > 0) {
            size_t buffered = 0;
            if (uart_get_buffered_data_len(READER_UART, &buffered) == ESP_OK && buffered > 0) {
                const size_t room = sizeof(chunk) - 1;
                int more = uart_read_bytes(READER_UART, chunk + 1,
                                           buffered < room ? buffered : room, 0);
                if (more > 0) {
                    len += more;
                }
            }
        }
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
                         frames, edges);
            }
            continue;
        }

        quiet_periods = 0;

        for (int i = 0; i < len; i++) {
            if (rfid_frame_feed(&parser, chunk[i], read.tag)) {
                read.seen_us = esp_timer_get_time();
                read.led_to_frame_ms = led_ms_before(read.seen_us);
                frames++;
                if (xQueueSend(tag_queue, &read, 0) != pdTRUE) {
                    dropped++;
                    ESP_LOGW(TAG, "reader: tag queue full, read dropped (%" PRIu32 " so far)", dropped);
                }
            }
        }

        /* P0 is a bring-up phase: show the raw bytes too. If they arrive but
         * never become a tag, the problem is the baud, the parity or the
         * device address -- and only the raw dump can tell us which. After
         * the chunk is parsed, so it never delays a fire. */
        char hex[RX_CHUNK * 3 + 1];
        int n = len < RX_CHUNK ? len : RX_CHUNK;
        for (int i = 0; i < n; i++) {
            snprintf(&hex[i * 3], 4, "%02X ", chunk[i]);
        }
        ESP_LOGI(TAG, "rx %d bytes: %s", len, hex);
    }
}

void reader_main(void)
{
    choose_node_id();
    /* Must run before anything else touches a log macro: from here on,
     * ESP_LOGx is a no-op so the station link below has UART0 to itself.
     * This also mutes the P0 bring-up diagnostics that follow
     * (scan_for_the_transmitter, probe_rx_line, the LED-edge report) -- they
     * still run every boot, just silently now. station_uart_init()'s comment
     * has the full reasoning. */
    /* Two separate decisions, deliberately not one flag: a bring-up build may
     * need the station link *and* the console at the same time. Sharing UART0
     * corrupts the framed stream, which is useless for the station but
     * perfectly readable for a person watching the log -- and being unable to
     * see what the node thinks while the station link is running is what makes
     * a fault like this one take hours. */
    /* READER_DIAG implies a console: a bring-up build that prints nothing is
     * useless by definition, and every diag variant silently lost its output
     * for a while when this condition was split off from READER_DIAG to make
     * READER_KEEP_LOGS possible. Only a build that has neither -- the real
     * one, where UART0 carries the framed station link and nothing else --
     * gets silenced. STATION_LINK_GATEWAY is exempted from the silence
     * below, the same way READER_KEEP_LOGS and READER_DIAG already are:
     * this build's own station traffic never touches UART0 either -- it
     * rides ESP-NOW to apps/gateway/main.c instead (send_station_frame()'s
     * own STATION_LINK_GATEWAY branch), and it is that OTHER board's UART0,
     * not this one's, that must stay free of console output. */
#if !defined(READER_KEEP_LOGS) && !defined(READER_DIAG) && !defined(STATION_LINK_GATEWAY)
    esp_log_set_vprintf(silence_console_logging);
#endif
#if !defined(READER_DIAG) && !defined(STATION_LINK_GATEWAY)
    station_uart_init();
#endif
    station_node_state_init(&node_state);
    hello_announce_init(&hello);
    target_list_init(&targets);
    pending_capture_init(&capture);
    peer_liveness_init(&release_liveness);
#ifdef STATION_LINK_GATEWAY
    peer_liveness_init(&gateway_liveness);
#endif
    reads_batch_init(&reads_batch);
#ifdef READER_LOCAL_SERVO
    /* This board's own arm/fire cycle, and the servo that sweeps it -- parked
     * at whatever angle restore_trap_state_from_nvs() decides the instant
     * servo_init() runs, the same "commit the PWM signal before anything
     * else can run" ordering apps/release/main.c's own servo_init() uses,
     * for the same reason. NVS must be readable before that park, which is
     * why nvs_flash_init_for_trap_restore() runs here rather than waiting
     * for trigger_link_init() further down -- see that function's own
     * comment. */
    nvs_flash_init_for_trap_restore();
    load_trap_calibration();
    restore_trap_state_from_nvs();
    servo_init();
#endif
#ifdef READER_START_ARMED
    /* Bring-up only: the fire path is gated on `armed`, and in a build with no
     * station link nothing can send ARM -- so without this the servo can never
     * be exercised from a tag, and a correct gate looks like a broken radio.
     * Arming here isolates tag -> servo from the station entirely. Never in a
     * shipping build: a trap that arms itself on boot is the one behaviour S4
     * exists to forbid. */
    station_node_state_arm(&node_state);
    ESP_LOGW(TAG, "BRING-UP: armed at boot, no station needed");
#endif
    station_msg_id_seq_init(&station_msg_ids);
    cobs_stream_init(&station_rx_stream);

    ESP_LOGI(TAG, "P0: listening to the reader on GPIO%d, %d baud 8E1",
             READER_RX_GPIO, READER_BAUD);
    ESP_LOGI(TAG, "this trap is Trampa %04X", (unsigned)self_node_id);

    scan_for_the_transmitter();
    reader_power_on();
#ifdef READER_HUNT
    /* Give the module time to finish its own start-up before watching for its
     * burst -- probe_rx_line() runs immediately after power-on and may well be
     * measuring a module that has not begun driving its TXD yet. */
    vTaskDelay(pdMS_TO_TICKS(2000));
    hunt_for_the_transmitter(); /* never returns */
#endif
    probe_rx_line();
    watch_reader_led();
    status_led_gpio_init();
    reader_uart_init();
    (void)rtc_try_attach();
    sd_try_mount();

    /* Always NULL: the STA-association netif hook this call used to pass
     * conditionally (station_wifi_create_netif(), removed with the Wi-Fi
     * station-link build) no longer exists in this file -- every remaining
     * build only ever needs ESP-NOW, and trigger_link_init() itself is what
     * already brings up esp_wifi/esp_netif/esp_event (see this file's own
     * header comment). See trigger_link.h's own before_wifi_init comment
     * for exactly which ESP-IDF ordering window that hook exists to
     * satisfy -- worth restating here, since the code that window used to
     * protect is gone but the lesson from it should not be: calling
     * esp_netif_create_default_wifi_sta() after esp_wifi_start() lets
     * association and even DHCP run (a recoverable ESP_LOGE), but silently
     * skips the handler that wires up the netif's lwIP side, so the first
     * received frame calls through a NULL lwip_input_fn -- reproduced on
     * real hardware as Guru Meditation Error, InstrFetchProhibited,
     * PC 0x00000000 (esp_netif_receive(), esp_netif_lwip.c:1463, called
     * from wifi_netif.c's wifi_sta_receive()). Keep that failure shape in
     * mind if a netif-based transport is ever added back here. */
    ESP_ERROR_CHECK(trigger_link_init(self_node_id, NULL));
    /* NVS is only guaranteed initialised after trigger_link_init() above
     * (its own nvs_flash_init() call) -- restoring the target list any
     * earlier would read from a partition that may not have been brought
     * up yet. restore_or_init_boot_count() shares that same requirement,
     * for the same reason. */
    restore_targets_from_nvs();
    restore_or_init_boot_count();
#ifndef READER_LOCAL_SERVO
    discover_release();
#endif
#ifdef STATION_LINK_GATEWAY
    discover_gateway();
#endif

    refresh_rtc(); /* the first heartbeat already knows the time */

    /* Three tasks from here on, so nothing slow can stop a fire: reader_task
     * reads the module, this one decides and talks to the station, and
     * storage_task does the SD card and the RTC. See each one's comment. */
    tag_queue = xQueueCreate(TAG_QUEUE_DEPTH, sizeof(tag_read_t));
    storage_queue = xQueueCreate(STORAGE_QUEUE_DEPTH, sizeof(storage_job_t));
    configASSERT(tag_queue != NULL && storage_queue != NULL);
    vTaskPrioritySet(NULL, LOGIC_TASK_PRIORITY);
    xTaskCreatePinnedToCore(reader_task, "reader", READER_TASK_STACK, NULL, READER_TASK_PRIORITY,
                            NULL, portNUM_PROCESSORS > 1 ? 1 : 0);
    xTaskCreatePinnedToCore(storage_task, "storage", STORAGE_TASK_STACK, NULL,
                            STORAGE_TASK_PRIORITY, NULL, tskNO_AFFINITY);

    for (;;) {
        update_status_led();
        service_the_link();
        /* Both polled right after service_the_link(), never before: a
         * confirmation or a keepalive reply that already arrived this pass
         * must always be seen first, so neither check below can lose a race
         * it should have won. See each function's own doc comment. */
        check_pending_capture_timeout();
        check_release_liveness();
#ifdef STATION_LINK_GATEWAY
        check_gateway_liveness();
#endif
        /* No ordering requirement against the two checks above -- this is
         * the station uplink's own timer, independent of the trigger link
         * both of them watch. */
        check_reads_batch_timeout();
        if (sd_fault_pending) {
            sd_fault_pending = false;
            send_fault(STATION_FAULT_SD_FAILURE, NULL, 0);
        }
#ifndef READER_LOCAL_SERVO
        maybe_ping_for_release();
#endif
#ifdef STATION_LINK_GATEWAY
        maybe_ping_for_gateway();
#endif
#ifndef READER_DIAG
        service_station_link();
        /* HELLO before anything periodic: docs/pending.md's whole fix
         * depends on this boot's own restart announcement reaching the
         * station before a frame it might otherwise misjudge as a replay
         * does. maybe_send_hello() runs unconditionally, every pass, on its
         * own ack-required retry schedule (components/hello_announce);
         * maybe_send_heartbeat() is gated on hello_announce_first_attempt_
         * sent() so this boot's very first uplink is always HELLO, never
         * HEARTBEAT -- see that function's own header comment for why
         * "attempted once" is the right gate, not "acknowledged". Nothing
         * else is gated the same way: a tag read's own READS/CAPTURED/FAULT
         * uplinks must never wait on this, per messages.md's "a node never
         * depends on the station to be safe". */
        maybe_send_hello();
        if (hello_announce_first_attempt_sent(&hello)) {
            maybe_send_heartbeat();
#ifdef STATION_LINK_GATEWAY
            maybe_send_link_report();
#endif
        }
#endif
#ifdef READER_LOCAL_SERVO
        /* This board's own arm/fire cycle: ticked, swept and reported once
         * per loop pass -- the same "recompute fresh, cannot drift" shape
         * apps/release/main.c's own main loop already uses for the same
         * three calls, just against a LOCAL cycle instead of one whose
         * state arrives over the trigger link. Placed last, right before
         * the UART read below and after service_station_link() above: an
         * ARM/DISARM decoded THIS pass (dispatch_station_frame(), reached
         * through service_station_link() just above) is applied to
         * local_cycle and synced into node_state before this same pass can
         * read a tag and check station_should_attempt_fire() against it --
         * zero passes of lag, not one. */
        {
            const int64_t cycle_now_us = esp_timer_get_time();
            if (boot_arm_at_us >= 0 && cycle_now_us >= boot_arm_at_us) {
                boot_arm_at_us = -1;
                apply_local_trap_arm();
            }
            if (calibrating &&
                cycle_now_us - calibration_last_command_us >= CALIBRATION_IDLE_EXIT_US) {
                ESP_LOGW(TAG, "calibration: 10 min with nothing from the station -- leaving it");
                leave_calibration();
                send_calibration_report(0, STATION_CALIBRATION_UNSOLICITED,
                                        STATION_CALIBRATION_OK);
            }
            if (trap_calibrated && !calibrating &&
                local_trap_should_rearm(trap_cycle_state(&local_cycle), maintenance_disarmed,
                                        (uint32_t)((cycle_now_us - released_at_us) / 1000))) {
                ESP_LOGI(TAG, "trap: re-arming on its own after the release");
                apply_local_trap_arm();
            }
            if (report_interrupted_arm
#ifdef STATION_LINK_GATEWAY
                && gateway_paired
#endif
            ) {
                report_interrupted_arm = false;
                send_fault(STATION_FAULT_ARM_INTERRUPTED, NULL, 0);
            }

            if (cycle_now_us - last_cycle_tick_us >= (int64_t)READER_ARM_TICK_MS * 1000) {
                last_cycle_tick_us = cycle_now_us;
                trap_cycle_state_t before_tick = trap_cycle_state(&local_cycle);
                trap_cycle_tick(&local_cycle);
                /* The only place this file's own ARMING -> ARMED transition
                 * happens: persist it so a reboot while ARMED restores at the
                 * wall, not at rest -- see TRAP_STATE_NVS_NAMESPACE's own
                 * comment. Gated on an actual state change, never per tick:
                 * the angle above changes every tick while ARMING, and
                 * persisting that would wear the part for a sweep NVS never
                 * needs to know about (see persist_trap_state()'s own
                 * comment). */
                persist_trap_state_if_changed(before_tick);
            }
        }

        /* Drive the servo only while it is moving, holding, or was just
         * commanded. Writing an angle every pass regardless -- which is what
         * this did first -- leaves a disarmed servo hunting a position it
         * cannot quite reach: it buzzes, it heats, and it draws current with
         * nothing to hold. Reported on the bench 2026-09-26 ("el desarme
         * deja sonando el servo"). The decision itself is host-tested in
         * components/local_trap; all this does is keep the two clocks it
         * needs -- one for the angle actually changing (FIRE-driven
         * transitions included), one for a command having arrived at all
         * (ARM/DISARM, whether or not the angle above turns out to differ
         * from what this firmware already believed -- see local_trap_servo_
         * should_be_driven()'s own ms_since_command comment for the bench
         * fault this exists to fix). */
        if (calibrating) {
            /* The station's angle, held for one settle window after each
             * MOVE and then unpowered, the trap's own drive rule. */
            const int64_t cal_now_us = esp_timer_get_time();
            if (calibration_angle >= 0 &&
                cal_now_us - calibration_moved_us < (int64_t)LOCAL_TRAP_SETTLE_MS * 1000) {
                servo_write(calibration_angle);
                servo_driven = true;
            } else if (servo_driven) {
                servo_release();
                servo_driven = false;
                ESP_LOGI(TAG, "calibration: servo at %d, PWM released", calibration_angle);
            }
        } else {
            const int servo_angle_now = trap_cycle_angle(&local_cycle);
            const int64_t now_us = esp_timer_get_time();
            if (servo_angle_now != last_servo_angle) {
                last_servo_angle = servo_angle_now;
                last_servo_move_us = now_us;
            }
            if (trap_calibrated && local_trap_servo_should_be_driven(
                    trap_cycle_state(&local_cycle),
                    (uint32_t)((now_us - last_servo_move_us) / 1000),
                    (uint32_t)((now_us - last_command_us) / 1000))) {
                /* Logged only on the IDLE/ARMED/FIRED -> driven edge, never per
                 * loop pass (this runs every 50 ms; servo_driven already latches
                 * true for as long as the drive holds, so this is a real
                 * transition, not a re-affirmation). "state is reported, never
                 * assumed": the multimeter reading on this pin was inconclusive
                 * (0.1 V measured, ~0 V expected released -- probably boost-
                 * converter noise, but "probably" is not "measured"), so the
                 * firmware says outright whether it is driving. */
                if (!servo_driven) {
                    ESP_LOGI(TAG, "servo: PWM resumed, cycle state %d, angle %d",
                             (int)trap_cycle_state(&local_cycle), servo_angle_now);
                }
                servo_write(servo_angle_now);
                servo_driven = true;
            } else if (servo_driven) {
                servo_release();
                servo_driven = false;
                /* A release while ARMED is this mechanism's own correct, expected
                 * behaviour (commit 6773e51): it latches over-centre, verified on
                 * the bench 2026-09-27 by de-energising the servo with the trap
                 * armed, repeatedly, and watching it stay put with no signal at
                 * all. Not a fault, so this is ESP_LOGI, not a warning. */
                ESP_LOGI(TAG, "servo: PWM released, cycle state %d, angle %d",
                         (int)trap_cycle_state(&local_cycle), servo_angle_now);
            }
        }

        local_trap_sync_node_state(trap_cycle_state(&local_cycle), &node_state);
#endif

        /* Tags come from reader_task. Waiting here, never on the UART, is what
         * keeps a slow pass from losing a read: they queue up meanwhile. */
        tag_read_t read;
        if (xQueueReceive(tag_queue, &read, pdMS_TO_TICKS(LOGIC_IDLE_MS)) == pdTRUE) {
            do {
                handle_tag(&read);
            } while (xQueueReceive(tag_queue, &read, 0) == pdTRUE);
        }
    }
}
