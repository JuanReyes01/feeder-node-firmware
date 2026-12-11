/* Target list: reassembles SET_TARGETS (0x83) into the list of tags this
 * node fires on, and holds it -- across parts, across a new edit that
 * preempts an old one still arriving, and across a reboot.
 *
 * Why this exists at all: docs/pending.md, "Target lists are a #define" --
 * SET_TARGETS was never implemented on the node side; the tag a trap hunted
 * was `apps/reader/main.c`'s own compiled-in TARGET_TAG. The station has
 * always had the whole operator side (the editor, the version
 * reconciliation, the resend, `feeder-field-station`'s
 * `domain/payloads.py::encode_set_targets`) with nothing at the other end to
 * receive it. This component is that receiving end.
 *
 * `docs/protocol/messages.md`'s open question 2, answered 2026-09-26: target
 * lists are shared by the whole network, not per trap -- "an animal worth
 * catching is worth catching wherever it lands" -- so `SET_TARGETS` may be
 * broadcast. That does NOT change per-trap versioning: "the list is one, the
 * confirmation stays per trap", so this component's own `version` field
 * still only ever describes what THIS node holds, exactly as before.
 *
 * ---- Persisted in NVS, not RAM-only -----------------------------------------
 *
 * A node that reboots in the field and cannot reach the station must not
 * hunt nothing -- a trap that arms, fires at no one, and reports itself
 * perfectly healthy is a fresh instance of this project's own characteristic
 * defect (`docs/pending.md`'s closing section: "state that was true once,
 * presented as true now" -- here inverted into "presented as absent now").
 * Two honest options existed:
 *
 *   (a) Persist the committed list in NVS, so a reboot reports the version
 *       the node genuinely still holds.
 *   (b) Keep it in RAM only and report `targets_version = 0` after every
 *       boot, leaning on the station's own reconciliation
 *       (`messages.md`'s reliability section: "the station resends
 *       SET_TARGETS until the node's HEARTBEAT reports the version it
 *       expects") to resend it unprompted.
 *
 * (b) was rejected. It depends on a post-boot HEARTBEAT actually reaching the
 * station, and `docs/pending.md`'s own first item names a measured,
 * unrelated bug that can silently break exactly that: `msg_id` restarts at 1
 * on every boot, and the station deduplicates uplinks by `(node_id,
 * msg_id)`, so a freshly-booted node's early frames can collide with ids the
 * station already holds and be discarded as replays -- while `/health` keeps
 * reading healthy. Leaning on "the station will notice and resend" is
 * leaning on the one uplink path this project has already found can go
 * silently missing. (a) has no such dependency: the node's own report is
 * true regardless of whether anything it transmits is ever received. This
 * is also not a new idea for this codebase -- `docs/design.md`'s own P1 row
 * already describes "a tag in device 1's NVS target list" (device 1 being
 * the reader, when the servo was still on a separate board), years before
 * `SET_TARGETS` existed as a protocol message; the `#define` pending.md
 * complains about was always meant to be temporary, and NVS was always the
 * plan it stood in for.
 *
 * What NVS persistence costs: this component owns no I2C, no flash, no
 * ESP-IDF -- same as every sibling in components/ (reads_batch,
 * peer_liveness). It only turns a committed list into a
 * flat byte blob and back (target_list_serialize()/deserialize(), below);
 * `apps/reader/main.c` is the only place that calls `nvs_get_blob()` /
 * `nvs_set_blob()` with those bytes. Only the FULLY COMMITTED list is ever
 * serialized -- a reassembly still in progress at the moment of a reboot is
 * simply lost from RAM, same as reads_batch's own accepted "a reboot loses
 * whatever was mid-flight" stance, and for the same reason it is safe to
 * accept here: the node reports its last genuinely COMMITTED version, which
 * will not match whatever the station currently wants, so the station's own
 * (already built, already tested) reconciliation resends every part again --
 * this is the ordinary "an edit that has not been delivered" case
 * `messages.md` already describes, not a new gap.
 *
 * ---- Reassembly, in full ---------------------------------------------------
 *
 * `messages.md`: `SET_TARGETS`'s header is `targets_version(2), seq(2),
 * seq_total(2), count(1)` -- 7 bytes -- leaving 193 of a 200-byte payload for
 * tags, and `193 / 7 = 27` tags per frame (`TARGET_LIST_FRAME_MAX_TAGS`
 * below). A longer list is split across frames and "applied only once every
 * part has arrived. Until then the node keeps running its previous list."
 *
 * Each part is placed at `seq * TARGET_LIST_FRAME_MAX_TAGS` in the assembled
 * list -- not accumulated in arrival order -- which is what lets parts be
 * appended in ARRIVAL order, not placed by `seq` at a computed offset --
 * `target_list_contains()`, this component's only real reader, is a
 * membership test, and `target_list_serialize()` persists count + tags with
 * no position of its own to preserve either. Nothing downstream of this
 * array ever observes tag ORDER, only tag MEMBERSHIP and the total COUNT,
 * so there is no reason to require (or trust) an assumption like "every
 * part but the last is exactly `TARGET_LIST_FRAME_MAX_TAGS` tags" just to
 * compute a position that is never read back positionally. `received_mask`
 * still tracks which `seq` values a generation has seen, purely to detect a
 * repeat and to know when every part (`0 .. seq_total - 1`) has arrived --
 * it never decides WHERE a part's tags land, only THAT they have (once) and
 * whether the whole set is complete.
 *
 *   - A PART ARRIVING TWICE: `received_mask` tracks which `seq` values this
 *     generation has already stored. A repeat of one already set is
 *     `TARGET_LIST_PART_DUPLICATE` -- nothing is re-copied, nothing else
 *     changes. The same holds, degenerately, once a whole generation has
 *     already been committed: a resent part whose `targets_version` matches
 *     the currently COMMITTED version is also reported `DUPLICATE` --
 *     `messages.md`'s own "every message must be safe to apply twice"
 *     extended to a whole reassembly, not only one frame.
 *
 *   - A PART NEVER ARRIVING: reassembly simply stays open. There is no
 *     timeout here, deliberately -- `messages.md`'s own reliability section
 *     already owns retrying an unacknowledged downlink (exponential backoff,
 *     forever, from the SENDER's side); this component only ever answers
 *     "is the set complete yet", and the previously COMMITTED list (whatever
 *     it was, including "none": `version == 0`) keeps being what
 *     target_list_contains() answers against for as long as it takes.
 *
 *   - A NEW `targets_version` STARTING WHILE A PREVIOUS REASSEMBLY IS STILL
 *     OPEN: `highest_seen_version` tracks the largest version this node has
 *     ever started assembling OR committed. A part whose version is
 *     STRICTLY GREATER than that abandons whatever reassembly was open (the
 *     old one's staged tags are simply overwritten from the next part
 *     onward -- nothing about the OLD committed list changes yet, since it
 *     is only replaced at the new generation's own completion) and starts
 *     fresh. A part whose version is neither the currently-open one nor the
 *     currently-committed one, and is NOT greater than `highest_seen_version`,
 *     is stale -- a straggler from a generation already superseded -- and is
 *     ignored (`TARGET_LIST_PART_DUPLICATE`) rather than restarting a
 *     reassembly for something old, which would otherwise let one delayed,
 *     out-of-order packet silently reset progress on a newer edit already in
 *     flight. `targets_version` wraparound is NOT handled: the station's own
 *     `next_version = (current or 0) + 1` (feeder-field-station's
 *     `app.py::set_targets`) never wraps in practice either, and
 *     `messages.md` pins no comparison order for this field any more than it
 *     does for `msg_id`'s own wraparound.
 *
 *   - `count == 0`: a legitimate, deliberate instruction -- "the study wants
 *     nothing caught right now" -- distinct from "no list yet"
 *     (`version == 0`). The station's own encoder
 *     (`payloads.py::_chunk_tags`) always sends an empty list as exactly one
 *     part, `seq_total == 1`, `count == 0`; this component commits it exactly
 *     like any other single-part list -- `target_list_count()` becomes 0
 *     under a real, nonzero `version`, and `target_list_contains()` then
 *     correctly answers false for every tag, because there is nothing to
 *     match, not because nothing was ever configured.
 *
 *   - A LIST LONGER THAN THIS NODE CAN HOLD: `seq_total >
 *     TARGET_LIST_MAX_PARTS` is refused outright
 *     (`TARGET_LIST_PART_TOO_LARGE`) before a single tag of that generation
 *     is even staged. The previously COMMITTED list is left completely
 *     untouched -- exactly `messages.md`'s "until then the node keeps
 *     running its previous list" -- and the caller is expected to fail
 *     loudly (a FAULT uplink) rather than silently accept the first
 *     `TARGET_LIST_MAX_TAGS` tags and drop the rest: an operator who asked
 *     for N animals to be caught did not ask for "the first
 *     `TARGET_LIST_MAX_TAGS` of them, arbitrarily", and a trap that quietly
 *     stopped hunting some of them while reporting success would be exactly
 *     the "state that was true once, presented as true now" defect
 *     `docs/pending.md` names.
 *
 * ---- Why TARGET_LIST_MAX_TAGS is 832 ---------------------------------------
 *
 * Thirty-two full `SET_TARGETS` frames' worth: `32 * TARGET_LIST_FRAME_MAX_TAGS`
 * (2026-12-07; it was five frames, 130 tags, before). The CICG marks
 * individuals of interest by the hundreds, not by the dozen, and the old
 * per-trap ceiling the station enforced (3 frames, 78 tags) was a pacing
 * artefact of the LoRa design, not a property of this buffer. 32 is also
 * exactly the width of `received_mask` below, so one plain `uint32_t` still
 * answers "which parts are in" with no array of words to manage -- see the
 * _Static_assert next to TARGET_LIST_MAX_PARTS.
 *
 * What it costs: RAM, twice (`tags` and `staging`), 832 * 7 * 2 = 11.6 KB of
 * .bss in the one `target_list_t` apps/reader/main.c owns; and an NVS blob of
 * up to 4 + 832 * 7 = 5,828 bytes. That blob no longer fits comfortably in
 * the default 24 KB `nvs` partition next to everything else stored there (an
 * update keeps the old and the new copy until the new one is committed), so
 * apps/reader/main.c keeps it in its own `nvs_tgt` partition -- see
 * partitions.csv at the root of this repository.
 *
 * The station mirrors this number in feeder-field-station's
 * `domain/payloads.py::NODE_MAX_TARGET_PARTS` and refuses a longer list at
 * the edit, before it is ever sent. A station that sends more parts than this
 * gets `FAULT TARGET_LIST_TOO_LARGE` back and the trap keeps its previous
 * list -- change both together.
 *
 * ---- Caller-owned, no malloc, no ESP-IDF -----------------------------------
 *
 * Same house shape as reads_batch.h: pure state on
 * caller-supplied bytes, host-tested on its own. `apps/reader/main.c` owns
 * the one `target_list_t` instance, the one `station_decode_set_targets()`
 * call that hands this component its bytes, and the one NVS read/write pair
 * that makes target_list_serialize()/deserialize()'s output durable.
 */
#ifndef TARGET_LIST_H
#define TARGET_LIST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TARGET_LIST_TAG_BYTES 7

/* messages.md: "A frame fits in 250 bytes" and payload_len <= 200. Not
 * #include'd from link_frame.h or station_proto.h -- this component does
 * not otherwise depend on either, and a bare width is one line, not a new
 * component dependency, the same reasoning every sibling component in this
 * codebase gives for its own copy of a wire-pinned number (see reads_batch.h). */
#define TARGET_LIST_WIRE_PAYLOAD_MAX 191

/* 191, not messages.md's 200: through the gateway a SET_TARGETS or TARGETS
 * frame travels whole -- its own 9-byte header included -- as the payload of
 * one ESP-NOW link frame, and LINK_PAYLOAD_MAX is 200 too. A 200-byte station
 * payload made a 209-byte station frame that link_frame_encode() refused, so
 * the first 27-tag part of every list longer than 26 was dropped without a
 * word and the list never arrived (2026-11-07, a 48-tag list resent for
 * minutes). 200 - 9 = 191 keeps every part inside the link frame. */

/* SET_TARGETS's own header: targets_version(2) + seq(2) + seq_total(2) +
 * count(1) = 7 bytes, messages.md's own arithmetic. */
#define TARGET_LIST_FRAME_HEADER_BYTES 7

/* (191 - 7) / 7 = 26 (messages.md's original arithmetic gave 27 from a
 * 200-byte payload; see TARGET_LIST_WIRE_PAYLOAD_MAX above). Change
 * TARGET_LIST_WIRE_PAYLOAD_MAX or TARGET_LIST_TAG_BYTES and this changes with
 * it. */
#define TARGET_LIST_FRAME_MAX_TAGS \
    ((TARGET_LIST_WIRE_PAYLOAD_MAX - TARGET_LIST_FRAME_HEADER_BYTES) / TARGET_LIST_TAG_BYTES)

/* See this file's header comment, "Why TARGET_LIST_MAX_TAGS is 832", for the
 * defence of this number. One bit of `received_mask` per part, so it can
 * never exceed that field's width. */
#define TARGET_LIST_MAX_PARTS 32
#define TARGET_LIST_MAX_TAGS  (TARGET_LIST_MAX_PARTS * TARGET_LIST_FRAME_MAX_TAGS) /* 832 */

_Static_assert(TARGET_LIST_MAX_PARTS <= 32,
               "received_mask is a uint32_t: one bit per part, so at most 32 parts");

/* target_list_serialize()'s largest output: version(2) + count(2) + every
 * tag. The size of the buffer apps/reader/main.c reads and writes NVS with. */
#define TARGET_LIST_BLOB_MAX_BYTES (4 + TARGET_LIST_MAX_TAGS * TARGET_LIST_TAG_BYTES)

typedef struct {
    uint8_t tag[TARGET_LIST_TAG_BYTES];
} target_list_entry_t;

/* Caller-owned, no malloc: one instance per reader. `version`/`count`/`tags`
 * are the COMMITTED list -- the only fields target_list_contains(),
 * target_list_version(), target_list_count() and target_list_serialize()
 * ever read. Everything from `reassembly_open` down is reassembly-in-progress
 * state, never read by the fire decision and never serialized -- see this
 * file's header comment for why only the committed half needs to survive a
 * reboot. */
typedef struct {
    uint16_t version; /* 0: no list ever committed */
    uint16_t count;   /* 0..TARGET_LIST_MAX_TAGS; meaningful even at 0 once version != 0 */
    target_list_entry_t tags[TARGET_LIST_MAX_TAGS];

    bool     reassembly_open;
    uint16_t reassembly_version;
    uint16_t seq_total;       /* this generation's own declared total, meaningless while !reassembly_open */
    uint32_t received_mask;   /* bit i set: part i has been stored this generation */
    uint16_t staged_count;    /* running total of tags staged so far this generation */
    target_list_entry_t staging[TARGET_LIST_MAX_TAGS];

    uint16_t highest_seen_version; /* largest version ever started or committed; see header comment */
} target_list_t;

void target_list_init(target_list_t *tl);

typedef enum {
    /* This part was stored; the generation it belongs to is still open,
     * waiting on at least one more part. */
    TARGET_LIST_PART_ACCEPTED = 0,
    /* This part changed nothing: either its own seq was already stored this
     * generation, or its whole generation was already the committed one.
     * Safe to have sent, safe to ignore -- see this file's header comment. */
    TARGET_LIST_PART_DUPLICATE,
    /* This part completed its generation. target_list_version()/count()/
     * contains() now reflect it. The caller MUST persist this (NVS) before
     * anything else touches tl -- see this file's header comment on why an
     * uncommitted-to-flash commit is a lie the instant power is cut. */
    TARGET_LIST_PART_COMPLETED,
    /* Refused outright: seq_total == 0, seq >= seq_total, count exceeds
     * TARGET_LIST_FRAME_MAX_TAGS, or a part whose own seq_total disagrees
     * with the generation already open for its version. Nothing
     * about any previously COMMITTED list changes; whatever reassembly was
     * open for this part's version is abandoned so a later, well-formed
     * resend can start clean rather than build on top of a part already
     * known to disagree with the others. */
    TARGET_LIST_PART_MALFORMED,
    /* Refused outright: this part's own seq_total exceeds
     * TARGET_LIST_MAX_PARTS -- what is being asked for cannot fit in this
     * node's reassembly buffer at all. Not one tag of it is staged. The
     * previously COMMITTED list is left completely untouched. The caller
     * must fail loudly (a FAULT uplink), never silently truncate. */
    TARGET_LIST_PART_TOO_LARGE,
} target_list_part_result_t;

/* Applies one SET_TARGETS (0x83) part. tags must point to count *
 * TARGET_LIST_TAG_BYTES bytes, packed tag[7] per entry, in wire order --
 * the same shape station_decode_set_targets() (components/station_proto)
 * hands back. See target_list_part_result_t above for what each return
 * value means and requires of the caller. */
target_list_part_result_t target_list_apply_part(target_list_t *tl, uint16_t targets_version,
                                                  uint16_t seq, uint16_t seq_total, uint8_t count,
                                                  const uint8_t *tags);

/* The committed version -- what HEARTBEAT's own targets_version field must
 * report. 0 means no list has ever been committed. A reassembly in
 * progress, however far along, NEVER changes this -- see this file's header
 * comment and messages.md's own reliability rule: "an edit that has not been
 * delivered is visible in the UI as a pending change, never silently
 * assumed." Reporting a version this node has not fully applied would break
 * exactly that contract. */
uint16_t target_list_version(const target_list_t *tl);

/* The committed count. 0 under a nonzero version is a deliberately empty
 * list (see this file's header comment on count == 0); 0 under version == 0
 * is "nothing has ever been committed" -- the two are told apart by
 * target_list_version(), not by this function alone. */
uint16_t target_list_count(const target_list_t *tl);

/* True if tag is in the COMMITTED list. This is the fire decision's own
 * question, and the only thing apps/reader/main.c's tag-read path should
 * ever ask this component -- it never reads tl->tags directly. */
bool target_list_contains(const target_list_t *tl, const uint8_t tag[TARGET_LIST_TAG_BYTES]);

/* Serializes ONLY the committed list -- version(2) + count(2) +
 * tag[7] * count, little endian, explicit field writers (not a struct cast:
 * see components/station_proto/station_proto.c's own header comment for why
 * this codebase never assumes a cast's layout matches a byte format, even
 * when writing to and reading back from the same chip's own flash). Returns
 * the number of bytes written, or 0 if out_cap is too small. Deliberately
 * NOT SET_TARGETS's own wire shape -- there is no seq/seq_total here, since
 * NVS only ever holds a fully-committed list, never a part. */
size_t target_list_serialize(const target_list_t *tl, uint8_t *out, size_t out_cap);

/* Restores a committed list previously written by target_list_serialize().
 * Returns false -- and leaves tl fully re-initialized to empty
 * (target_list_init()'s own "no list" state) -- for anything that is not
 * exactly version(2) + count(2) + tag[7] * count for the count it declares,
 * or whose declared count exceeds TARGET_LIST_MAX_TAGS: the same
 * "check the length before trusting a field" discipline
 * station_decode_arm() already applies, extended here to "a corrupt NVS blob
 * must never be silently misread as a shorter, wrong list" -- it is refused
 * back to the same honest "nothing yet" state a node that has genuinely
 * never received SET_TARGETS starts from, never a truncated guess. Always
 * resets reassembly state to closed/empty, independent of whatever tl held
 * before this call. */
bool target_list_deserialize(target_list_t *tl, const uint8_t *in, size_t len);

/* ---- TARGETS (0x07) reply chunking ----------------------------------------
 * GET_TARGETS (0x87) is answered with the COMMITTED list, split the same way
 * SET_TARGETS itself is: TARGET_LIST_FRAME_MAX_TAGS tags per frame,
 * messages.md's own arithmetic, mirrored rather than reinvented. These two
 * functions are the encoding-side counterpart of target_list_apply_part()
 * above -- that function turns arriving frames into the committed list; these
 * turn the committed list back into frames. Neither ever reads
 * reassembly_open/reassembly_version/staging/received_mask: a GET_TARGETS
 * answered while a SET_TARGETS reassembly is still open reports only the
 * OLD, still-committed list, target_list_version()'s own contract extended
 * to this direction -- see test_reply_targets_version_is_consistent_and_
 * never_leaks_an_open_reassembly. Safe to call any number of times: neither
 * function mutates tl, so answering the same GET_TARGETS twice (or the
 * unsolicited post-SET_TARGETS send racing a station's own poll) just
 * produces the same bytes again. */

/* How many TARGETS frames (seq 0 .. this value - 1) answering with the
 * COMMITTED list needs. Always >= 1, even for count == 0: a node with
 * genuinely nothing to report -- a real, deliberately empty list, OR a node
 * that has never received SET_TARGETS at all (target_list_version() == 0) --
 * must still be able to SAY so in exactly one frame, the same convention
 * SET_TARGETS's own sender already uses for an empty list (see this file's
 * header comment, "count == 0"). Zero frames would be indistinguishable from
 * a lost frame or a node that never answered -- precisely the class of
 * defect docs/pending.md keeps finding. ceil(count / TARGET_LIST_FRAME_MAX_TAGS),
 * floored at 1. */
uint16_t target_list_reply_frame_count(const target_list_t *tl);

/* Fills one TARGETS reply frame from the COMMITTED list. Frame `seq` carries
 * tags [seq * TARGET_LIST_FRAME_MAX_TAGS, min(count, (seq + 1) *
 * TARGET_LIST_FRAME_MAX_TAGS)) -- position-based, not arrival-order-based,
 * since by the time this function runs the committed tl->tags array is
 * already flat and final; nothing here depends on how those tags were
 * originally assembled.
 *
 * *out_version is always target_list_version(tl) -- 0 for "never received",
 * a real nonzero value for a committed list whether empty or not -- and
 * *out_seq_total is always target_list_reply_frame_count(tl): both read
 * fresh from tl on every call, so a caller building a whole answer as a
 * sequence of calls gets a consistent series as long as nothing commits a
 * new SET_TARGETS in between. apps/reader/main.c sends a long answer one
 * frame per loop pass (up to 32 frames), so a commit CAN land in the middle
 * of one: it restarts the answer from seq 0 in the same call that commits,
 * and the station's own reassembly is keyed by targets_version, so the
 * frames already sent for the old version are simply superseded.
 *
 * tags_out must point to at least TARGET_LIST_FRAME_MAX_TAGS *
 * TARGET_LIST_TAG_BYTES bytes; only *out_count * TARGET_LIST_TAG_BYTES of
 * them are written, packed tag[7] per entry in wire order -- the same shape
 * target_list_apply_part()'s own `tags` parameter expects on the way in, so
 * this buffer can be handed directly to station_proto's encoder (its
 * station_set_targets_t.tags field) with no repacking.
 *
 * Returns false (nothing written to any output parameter) for
 * seq >= target_list_reply_frame_count(tl). */
bool target_list_build_reply_frame(const target_list_t *tl, uint16_t seq,
                                    uint16_t *out_version, uint16_t *out_seq_total,
                                    uint8_t *out_count, uint8_t *tags_out);

#endif /* TARGET_LIST_H */
