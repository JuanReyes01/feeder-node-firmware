/* See target_list.h for the contract this implements. */
#include "target_list.h"

#include <string.h>

static uint16_t get_u16le(const uint8_t *in)
{
    return (uint16_t)(in[0] | ((uint16_t)in[1] << 8));
}

static uint8_t *put_u16le(uint8_t *out, uint16_t v)
{
    out[0] = (uint8_t)(v & 0xFF);
    out[1] = (uint8_t)((v >> 8) & 0xFF);
    return out + 2;
}

void target_list_init(target_list_t *tl)
{
    memset(tl, 0, sizeof(*tl));
    /* version = 0 ("no list ever committed") and reassembly_open = false
     * both fall out of the memset above -- see this file's header comment
     * on why init() must not let stale memory pass for a real version. */
}

static void abandon_reassembly(target_list_t *tl)
{
    tl->reassembly_open = false;
    tl->seq_total = 0;
    tl->received_mask = 0;
    tl->staged_count = 0;
}

static void start_reassembly(target_list_t *tl, uint16_t targets_version, uint16_t seq_total)
{
    tl->reassembly_open = true;
    tl->reassembly_version = targets_version;
    tl->seq_total = seq_total;
    tl->received_mask = 0;
    tl->staged_count = 0;
    if (targets_version > tl->highest_seen_version) {
        tl->highest_seen_version = targets_version;
    }
}

target_list_part_result_t target_list_apply_part(target_list_t *tl, uint16_t targets_version,
                                                  uint16_t seq, uint16_t seq_total, uint8_t count,
                                                  const uint8_t *tags)
{
    if (seq_total == 0 || seq >= seq_total || count > TARGET_LIST_FRAME_MAX_TAGS) {
        return TARGET_LIST_PART_MALFORMED;
    }
    if (count != 0 && tags == NULL) {
        return TARGET_LIST_PART_MALFORMED;
    }

    /* ---- Version routing: which generation does this part belong to? ----
     * There is no separate "is this the already-committed version" branch:
     * a fully committed version always satisfies
     * `tl->version == tl->highest_seen_version` (highest_seen_version is
     * raised to a generation's version the moment it STARTS, in
     * start_reassembly() below, and a generation's version never changes
     * between starting and committing), so a resend of it is neither the
     * open generation (already closed by the time it committed) nor
     * strictly newer than highest_seen_version -- it falls straight through
     * to the "stale straggler" branch below, which answers exactly the
     * right thing (DUPLICATE) without needing to be told separately. */
    if (tl->reassembly_open && tl->reassembly_version == targets_version) {
        if (tl->seq_total != seq_total) {
            /* Mid-stream disagreement about how many parts this generation
             * has -- refuse rather than build on a part that already
             * disagrees with the others. */
            abandon_reassembly(tl);
            return TARGET_LIST_PART_MALFORMED;
        }
    } else if (targets_version > tl->highest_seen_version) {
        /* Genuinely newer than anything seen before: starts a fresh
         * generation, abandoning whatever was open (if anything). */
        if (seq_total > TARGET_LIST_MAX_PARTS) {
            /* Refused before a single tag is staged; the previously
             * committed list is untouched. Does not abandon any
             * DIFFERENT reassembly that might currently be open (it is
             * not this version, so it is left alone) -- but there is
             * nothing to stage for this one either way. */
            return TARGET_LIST_PART_TOO_LARGE;
        }
        start_reassembly(tl, targets_version, seq_total);
    } else {
        /* Neither the open generation, nor newer than anything ever seen
         * (which covers a resend of the already-committed version, see
         * this function's own header comment just above): a straggler from
         * a superseded generation. Ignored so it cannot reset progress on a
         * newer edit in flight. */
        return TARGET_LIST_PART_DUPLICATE;
    }

    const uint32_t bit = (uint32_t)1u << seq; /* seq < seq_total <= TARGET_LIST_MAX_PARTS <= 32 */
    if (tl->received_mask & bit) {
        return TARGET_LIST_PART_DUPLICATE;
    }

    /* Appended in arrival order, not placed at seq * FRAME_MAX_TAGS: this
     * component's only reader (target_list_contains()) is a membership
     * test, and target_list_serialize() persists count + tags with no
     * position of its own to preserve either -- so nothing downstream of
     * this array ever observes tag ORDER, only tag MEMBERSHIP and the total
     * COUNT. Placing by seq would need every non-final part to be a full
     * frame (an assumption about the sender this component would then have
     * to enforce, for a guarantee nothing reads); staged_count as the
     * append cursor needs no such assumption and is correct for parts of
     * any size, in any arrival order -- see
     * test_parts_can_arrive_out_of_order_and_still_land_correctly. The
     * TARGET_LIST_MAX_PARTS bound above already guarantees
     * seq_total * TARGET_LIST_FRAME_MAX_TAGS never exceeds
     * TARGET_LIST_MAX_TAGS, so this cursor can never run past the end of
     * either array regardless of how many tags any individual part
     * carries. */
    size_t offset = (size_t)tl->staged_count;
    for (uint8_t i = 0; i < count; i++) {
        memcpy(tl->staging[offset + i].tag, tags + (size_t)i * TARGET_LIST_TAG_BYTES,
               TARGET_LIST_TAG_BYTES);
    }
    tl->received_mask |= bit;
    tl->staged_count = (uint16_t)(tl->staged_count + count);

    /* Shifting a 32-bit 1 by 32 is undefined, and seq_total == 32 is legal
     * (TARGET_LIST_MAX_PARTS), so the full mask is spelled out for it. */
    const uint32_t all_mask =
        (seq_total >= 32u) ? UINT32_MAX : (((uint32_t)1u << seq_total) - 1u);
    if ((tl->received_mask & all_mask) != all_mask) {
        return TARGET_LIST_PART_ACCEPTED;
    }

    /* Every part is in: commit. */
    tl->version = tl->reassembly_version;
    tl->count = tl->staged_count;
    memcpy(tl->tags, tl->staging, sizeof(target_list_entry_t) * tl->count);
    abandon_reassembly(tl);
    return TARGET_LIST_PART_COMPLETED;
}

uint16_t target_list_version(const target_list_t *tl)
{
    return tl->version;
}

uint16_t target_list_count(const target_list_t *tl)
{
    return tl->count;
}

bool target_list_contains(const target_list_t *tl, const uint8_t tag[TARGET_LIST_TAG_BYTES])
{
    for (uint16_t i = 0; i < tl->count; i++) {
        if (memcmp(tl->tags[i].tag, tag, TARGET_LIST_TAG_BYTES) == 0) {
            return true;
        }
    }
    return false;
}

size_t target_list_serialize(const target_list_t *tl, uint8_t *out, size_t out_cap)
{
    size_t total = 4 + (size_t)tl->count * TARGET_LIST_TAG_BYTES;
    if (out_cap < total) {
        return 0;
    }
    uint8_t *p = out;
    p = put_u16le(p, tl->version);
    p = put_u16le(p, tl->count);
    for (uint16_t i = 0; i < tl->count; i++) {
        memcpy(p, tl->tags[i].tag, TARGET_LIST_TAG_BYTES);
        p += TARGET_LIST_TAG_BYTES;
    }
    return (size_t)(p - out);
}

uint16_t target_list_reply_frame_count(const target_list_t *tl)
{
    if (tl->count == 0) {
        return 1; /* SAYABLE, never silence -- see this function's own header comment */
    }
    return (uint16_t)((tl->count + TARGET_LIST_FRAME_MAX_TAGS - 1) / TARGET_LIST_FRAME_MAX_TAGS);
}

bool target_list_build_reply_frame(const target_list_t *tl, uint16_t seq,
                                    uint16_t *out_version, uint16_t *out_seq_total,
                                    uint8_t *out_count, uint8_t *tags_out)
{
    uint16_t frame_count = target_list_reply_frame_count(tl);
    if (seq >= frame_count) {
        return false;
    }

    size_t start = (size_t)seq * TARGET_LIST_FRAME_MAX_TAGS;
    size_t end = start + TARGET_LIST_FRAME_MAX_TAGS;
    if (end > tl->count) {
        end = tl->count;
    }
    uint8_t count = (uint8_t)(end - start);

    for (uint8_t i = 0; i < count; i++) {
        memcpy(tags_out + (size_t)i * TARGET_LIST_TAG_BYTES, tl->tags[start + i].tag,
               TARGET_LIST_TAG_BYTES);
    }

    *out_version = tl->version;
    *out_seq_total = frame_count;
    *out_count = count;
    return true;
}

bool target_list_deserialize(target_list_t *tl, const uint8_t *in, size_t len)
{
    if (len < 4) {
        target_list_init(tl);
        return false;
    }
    uint16_t version = get_u16le(in);
    uint16_t count = get_u16le(in + 2);
    size_t expected = 4 + (size_t)count * TARGET_LIST_TAG_BYTES;
    if (count > TARGET_LIST_MAX_TAGS || len != expected) {
        target_list_init(tl);
        return false;
    }

    target_list_init(tl);
    tl->version = version;
    tl->count = count;
    for (uint16_t i = 0; i < count; i++) {
        memcpy(tl->tags[i].tag, in + 4 + (size_t)i * TARGET_LIST_TAG_BYTES, TARGET_LIST_TAG_BYTES);
    }
    if (version > tl->highest_seen_version) {
        tl->highest_seen_version = version;
    }
    return true;
}
