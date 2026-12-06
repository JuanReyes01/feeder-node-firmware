/* HELLO: the node's own restart announcement, and the two pieces of pure
 * logic it depends on that have nowhere else to live.
 *
 * docs/pending.md's own words for the bug this closes: "msg_id restarts at 1
 * on every node boot, and the station deduplicates uplinks by (node_id,
 * msg_id). After a restart the node's 1, 2, 3... collide with ids the
 * station already holds, so every frame is discarded as a replay -- while
 * /health keeps reporting a healthy link and the page shows the trap as
 * simply quiet." Measured cost: the bench database was wiped roughly eight
 * times in one day (2026-09-27) before this was understood each time.
 *
 * messages.md already defined HELLO (0x01) for exactly this -- fw_version,
 * app, targets_version, boot_count -- and the station's own decoder
 * (feeder_station.domain.payloads::decode_hello) has parsed it from the
 * start. What was missing on this side was everything that makes HELLO
 * actually reach the station: this file is that half.
 *
 * Three separate concerns share this one small component because none of
 * them is big enough to be its own, and all three exist only for HELLO:
 *
 *   1. THE RETRY STATE MACHINE (hello_announce_t and its functions). A
 *      HELLO that is sent once and forgotten is not a fix: apps/reader/
 *      main.c's send_station_frame() has never retried anything on ACK
 *      before this ("No ack_required: this slice never retries on one" --
 *      that comment is what this fix finally answers, for this one message).
 *      A lost HELLO leaves the node in exactly the invisible state this
 *      whole change exists to prevent, so it is retried with messages.md's
 *      own ack-required backoff -- "1 s, 2 s, 4 s, 8 s, then every 30 s" --
 *      the same schedule components/station_link_state already reuses for
 *      reconnect backoff, duplicated here rather than shared through a
 *      header for the same reason that component's own comment gives: one
 *      six-entry array is not worth a dependency between two otherwise
 *      unrelated components. Unlike a reconnect, there is no give-up: the
 *      schedule's last step repeats forever, the same "retried until
 *      acknowledged, for as long as the node has power" promise messages.md
 *      already makes for CAPTURED, extended here to the message that has to
 *      land before CAPTURED's own retry could mean anything to a station
 *      that does not yet know this boot happened.
 *
 *   2. boot_count's OWN NEXT VALUE (hello_boot_count_next()). Persisting the
 *      counter itself needs NVS, which is ESP-IDF and cannot be host-tested
 *      here -- apps/reader/main.c owns the one nvs_get_u16()/nvs_set_u16()
 *      pair, the same split this codebase already draws for target_list
 *      (component decides, app persists). What IS pure is the one-line
 *      decision this file makes testable on its own: a fresh part with
 *      nothing stored reports boot 1, not boot 0, so the station can always
 *      tell "I have never heard from this node" from "this node has booted
 *      once" -- and a stored value NVS could not read back trustworthily
 *      (not found, or found but failing its own CRC check) is treated
 *      exactly the same as nothing stored, on purpose: this node cannot
 *      tell "never booted" apart from "booted, but the record is gone"
 *      either way, and guessing a stale number would be worse than
 *      honestly restarting the count. See hello_boot_count_next()'s own
 *      doc comment for the wraparound this counter's own width creates.
 *
 *   3. fw_version FROM A STRING (hello_fw_version_from_string()). See that
 *      function's own doc comment for why this repository has no semantic
 *      version to report, and what it sends instead.
 */
#ifndef HELLO_ANNOUNCE_H
#define HELLO_ANNOUNCE_H

#include <stdbool.h>
#include <stdint.h>

/* ---- The retry state machine --------------------------------------------
 * Caller-owned, no malloc: apps/reader/main.c holds exactly one of these,
 * for its one HELLO, for the life of this boot -- a new boot means a new
 * struct (hello_announce_init()), which is also the honest answer to "what
 * happens on a second reboot before the first HELLO was ever acknowledged":
 * nothing carries over, because nothing could -- RAM is gone with the
 * reboot the same way pending_capture_t's own header comment already
 * accepts for a mid-flight fire. The NEXT boot's own boot_count (already
 * durably incremented in NVS before this struct is ever touched -- see
 * hello_boot_count_next()) is what tells the station a restart happened
 * again; this struct never needs to remember the previous, unacknowledged
 * attempt for that to still be true. */
typedef struct {
    bool     sent_once;      /* true from the first note_sent() call onward, this boot */
    bool     acknowledged;   /* latches true and stays true -- see on_ack()'s own comment */
    uint16_t pending_msg_id; /* the msg_id awaiting an ACK; meaningful only while
                               * sent_once && !acknowledged */
    uint8_t  backoff_step;   /* index into hello_announce.c's own copy of messages.md's
                               * ack-retry schedule */
    int64_t  next_send_us;
} hello_announce_t;

void hello_announce_init(hello_announce_t *st);

/* True exactly when a (re)send is due right now: never yet acknowledged,
 * and now_us has reached next_send_us. A freshly initialised state answers
 * true at now_us == 0 -- a node that has never sent HELLO has not earned a
 * backoff wait, the same reasoning station_link_state_should_attempt_
 * connect() already gives for its own next_attempt_us starting at zero. */
bool hello_announce_should_send(const hello_announce_t *st, int64_t now_us);

/* Call immediately after handing a HELLO to send_station_frame(), with the
 * msg_id that call assigned. Records which msg_id is now awaiting an ACK
 * and schedules the next retry one step further along the backoff
 * schedule, capped at its last (repeating) entry -- station_link_state_
 * note_disconnected()'s own escalation, with no equivalent to that
 * component's note_connected() reset: nothing here ever un-escalates except
 * an ACK closing the whole thing out via on_ack() below. */
void hello_announce_note_sent(hello_announce_t *st, uint16_t msg_id, int64_t now_us);

/* An ACK downlink arrived. Returns true, and latches acknowledged
 * permanently for the rest of this boot, only when acked_msg_id matches the
 * HELLO currently pending -- an ACK for anything else this node ever sends
 * with ack_required (none yet, but the wire does not know that) must not
 * falsely close this out. Safe to call again after already being
 * acknowledged (a duplicate ACK, or a late one arriving after this already
 * latched): returns true and changes nothing, the same "every message must
 * be safe to apply twice" discipline messages.md asks of every receiver.
 * Once acknowledged, should_send() returns false for the rest of this boot,
 * regardless of what the link does afterwards -- a later disconnect and
 * reconnect does not resend a HELLO the station already has: see this
 * file's own header comment on why CAPTURED's model ("retried until
 * acknowledged") never re-opens something already closed either. */
/* The way to the station just opened (a gateway or a relay was found): an
 * unacknowledged HELLO goes out on the next poll and the backoff starts over,
 * since every earlier attempt went nowhere. No-op once acknowledged. */
void hello_announce_send_now(hello_announce_t *st);

bool hello_announce_on_ack(hello_announce_t *st, uint16_t acked_msg_id);

bool hello_announce_is_acknowledged(const hello_announce_t *st);

/* True once this boot's first HELLO attempt has been handed to
 * send_station_frame() at least once -- regardless of whether it has been
 * acknowledged yet. apps/reader/main.c's main loop must gate
 * maybe_send_heartbeat() (and nothing else -- see this function's own
 * caller in main.c) on this being true first: docs/pending.md's whole fix
 * depends on HELLO reaching the station before anything else this boot
 * sends, so whatever the station's own dedup logic does on seeing a new
 * boot_count gets to run before a frame it might otherwise misjudge as a
 * replay arrives. Deliberately NOT the same question as is_acknowledged():
 * gating every OTHER uplink on an ACK that might be backing off for 30 s
 * at a time, forever, would eventually starve the station of HEARTBEAT
 * entirely over a still-healthy tag-reading node -- exactly the kind of
 * thing this fix must never cause, per messages.md's own "a node never
 * depends on the station to be safe." Gating only on "attempted once" costs
 * nothing and still guarantees HELLO's own msg_id is the lowest -- and
 * therefore first -- this boot ever assigns. */
bool hello_announce_first_attempt_sent(const hello_announce_t *st);

/* ---- boot_count's own next value -----------------------------------------
 * Pure: apps/reader/main.c reads whatever NVS holds (or does not), and this
 * function decides what boot_count this run reports and persists back.
 *
 * have_stored_value is deliberately a single bool, not "found vs corrupt vs
 * some other NVS error" as three cases: from this node's own perspective,
 * every one of those means the same thing -- there is no number here it can
 * trust -- and folding them into one input is what keeps the caller's own
 * NVS error handling from needing to make that judgement call itself (see
 * apps/reader/main.c's restore_or_init_boot_count(), which passes false for
 * ESP_ERR_NVS_NOT_FOUND and for every other nvs_get_u16() failure alike).
 *
 * boot_count is 2 bytes on the wire (messages.md), so it wraps: the 65536th
 * boot after a value of 0xFFFF reports 0, the same "wraps like any uint16_t"
 * answer station_msg_id_seq_next() already gives for msg_id, and for the
 * same reason -- messages.md pins the width and reserves no value, so there
 * is nothing to skip. Whether this ever matters: a node rebooting ten times
 * a day would take on the order of eighteen years to wrap once. It does not
 * matter here. */
uint16_t hello_boot_count_next(bool have_stored_value, uint16_t stored_value);

/* ---- fw_version from a string --------------------------------------------
 * ESP-IDF's own esp_app_get_description()->version is where "app_init"'s
 * boot-time "App version:" log line gets its string from
 * (esp_app_format/esp_app_desc.c) -- populated at build time from PROJECT_VER,
 * which (tools/cmake/project.cmake, this project's own CMakeLists.txt has no
 * version.txt and no VERSION argument) falls back to `git describe --always
 * --tags --dirty` on this repository. This repository has never tagged a
 * release, so that command reports only an abbreviated commit hash --
 * confirmed by running it here: "27847e6-dirty" the day this fix was
 * written -- never a "vMAJOR.MINOR.PATCH" messages.md's own fw_version[3]
 * could be read as three such numbers. There is no semantic version to
 * parse out of that string, because this project has never had one.
 *
 * What this function reports instead: the first six hex digits of that
 * string, packed two-per-byte, in order -- a compact fingerprint of the
 * exact commit the running binary was built from. That is the honest thing
 * available at compile time until a release process gives this project
 * something better, and it changes precisely when the source that produced
 * the binary changes, which a hardcoded {0, 0, 0} never would.
 *
 * out is always fully written (zeroed first): a version string shorter than
 * six hex digits, or one containing a character that is not a hex digit
 * before the sixth (git describe's own "-dirty" suffix is exactly that --
 * '-' is not a hex digit, which is what stops the scan there for a clean,
 * untagged build), reports zero for every byte it could not fill rather
 * than reading past the string or guessing. version_string == NULL reports
 * all zero the same way -- this can only happen if a caller passes one, not
 * from esp_app_get_description() itself, which never returns NULL, but this
 * function does not depend on that guarantee to stay safe. */
void hello_fw_version_from_string(const char *version_string, uint8_t out[3]);

#endif /* HELLO_ANNOUNCE_H */
