/* target_list component tests.
 *
 * See target_list.h's own header comment for the full argument this
 * component answers to: SET_TARGETS (0x83) reassembly, NVS persistence
 * across a reboot, and the fire decision reading a real list instead of
 * apps/reader/main.c's own (temporary, hardcoded) TARGET_TAG.
 */
#include <string.h>

#include <unity.h>

#include "target_list.h"

static const uint8_t TAG_A[TARGET_LIST_TAG_BYTES] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
static const uint8_t TAG_B[TARGET_LIST_TAG_BYTES] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00};
static const uint8_t TAG_C[TARGET_LIST_TAG_BYTES] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77};

void setUp(void) {}
void tearDown(void) {}

/* ---- Starting state --------------------------------------------------------
 * Mirrors reads_batch_init()'s own test: init()
 * must always yield "no list ever committed" (version == 0), regardless of
 * what memory held before -- a reboot leaves stale bytes in RAM behind it,
 * and init() pretending a stale version was real would be exactly the
 * "state that was true once, presented as true now" defect this whole
 * component exists to avoid. */

/* Kill: an init() that only clears `count` (or nothing at all) leaves
 * version reading whatever the poisoned memory held (0xAAAA truncated to
 * some nonzero uint16_t) instead of 0 -- confirmed live. */
static void test_init_always_starts_with_no_list_even_over_stale_memory(void)
{
    target_list_t tl;
    memset(&tl, 0xAA, sizeof(tl));
    target_list_init(&tl);
    TEST_ASSERT_EQUAL_UINT16(0, target_list_version(&tl));
}

/* ---- A single-part list commits immediately -------------------------------
 * seq_total == 1: nothing to wait for. This is also the direct regression
 * test for the gap docs/pending.md names -- "the tag it hunts is compiled
 * in" -- target_list_contains() must say yes for a tag that arrived over
 * SET_TARGETS, with no #define anywhere in this component. */

/* Kill: an apply_part() that never actually copies `tags` into tl->tags
 * (e.g. only sets count and version, "Fake It" left in) makes
 * target_list_contains() find nothing -- TAG_A no longer matches, and the
 * assertion below fails. Confirmed live. */
static void test_a_single_part_list_is_committed_immediately(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t wire[2 * TARGET_LIST_TAG_BYTES];
    memcpy(wire, TAG_A, TARGET_LIST_TAG_BYTES);
    memcpy(wire + TARGET_LIST_TAG_BYTES, TAG_B, TARGET_LIST_TAG_BYTES);

    target_list_part_result_t r = target_list_apply_part(&tl, 1, 0, 1, 2, wire);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r);
    TEST_ASSERT_EQUAL_UINT16(1, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(2, target_list_count(&tl));
    TEST_ASSERT_TRUE(target_list_contains(&tl, TAG_A));
    TEST_ASSERT_TRUE(target_list_contains(&tl, TAG_B));
    TEST_ASSERT_FALSE(target_list_contains(&tl, TAG_C));
}

/* ---- count == 0 is a deliberate, legitimate empty list --------------------
 * Distinct from "no list yet": target_list_version() must read a real,
 * nonzero version even though nothing is a target. */

/* Kill: treating count == 0 as "not a well-formed part" (refusing it, the
 * way station_encode_reads() refuses an empty batch) instead of committing
 * an empty list makes `r` read TARGET_LIST_PART_MALFORMED instead of
 * COMPLETED, and version stays 0 -- confirmed live by returning MALFORMED
 * early whenever count == 0. */
static void test_a_deliberately_empty_list_commits_with_a_real_version(void)
{
    target_list_t tl;
    target_list_init(&tl);

    target_list_part_result_t r = target_list_apply_part(&tl, 3, 0, 1, 0, NULL);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r);
    TEST_ASSERT_EQUAL_UINT16(3, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(0, target_list_count(&tl));
    TEST_ASSERT_FALSE(target_list_contains(&tl, TAG_A));
}

/* ---- A multi-part list: not applied until every part has arrived --------
 * messages.md: "applied only once every part has arrived. Until then the
 * node keeps running its previous list." This is the direct test of that
 * sentence, and one of the two the brief asked for by name: a partially
 * received list must never become what target_list_contains() answers
 * against. */

static void build_frame_tags(uint8_t *out, uint8_t first_byte, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++) {
        memset(out + (size_t)i * TARGET_LIST_TAG_BYTES, (int)(first_byte + i), TARGET_LIST_TAG_BYTES);
    }
}

/* Kill: committing after only the first of two parts (e.g. dropping the
 * "(tl->received_mask & all_mask) != all_mask" completeness check and
 * always falling through to commit) reports COMPLETED here instead of
 * ACCEPTED, and target_list_version() reads 5 instead of staying 0 --
 * confirmed live by returning TARGET_LIST_PART_COMPLETED unconditionally
 * right after storing part 0. */
static void test_a_partially_received_list_is_not_applied(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);

    target_list_part_result_t r =
        target_list_apply_part(&tl, 5, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_ACCEPTED, r);
    /* Still exactly what init() gave: no list ever committed. */
    TEST_ASSERT_EQUAL_UINT16(0, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(0, target_list_count(&tl));
    TEST_ASSERT_FALSE(target_list_contains(&tl, part0));
}

/* Kill: forgetting to accumulate `staged_count` per part (e.g. always
 * writing at offset 0) makes part 1 overwrite part 0's own tags instead of
 * following them, so target_list_count() still reads
 * TARGET_LIST_FRAME_MAX_TAGS + 3 correctly but part 0's own tags are gone
 * from the array -- confirmed live: `target_list_contains(&tl, part0)`
 * (part 0's first tag) then fails. */
static void test_a_two_part_list_completes_on_the_second_part(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    uint8_t part1[3 * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part1, 0xE0, 3);

    target_list_part_result_t r0 =
        target_list_apply_part(&tl, 5, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0);
    target_list_part_result_t r1 = target_list_apply_part(&tl, 5, 1, 2, 3, part1);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_ACCEPTED, r0);
    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r1);
    TEST_ASSERT_EQUAL_UINT16(5, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_FRAME_MAX_TAGS + 3, target_list_count(&tl));
    TEST_ASSERT_TRUE(target_list_contains(&tl, part0));                      /* first tag of part 0 */
    TEST_ASSERT_TRUE(target_list_contains(&tl, part0 + (TARGET_LIST_FRAME_MAX_TAGS - 1) * TARGET_LIST_TAG_BYTES)); /* last tag of part 0 */
    TEST_ASSERT_TRUE(target_list_contains(&tl, part1));                      /* first tag of part 1 */
    TEST_ASSERT_TRUE(target_list_contains(&tl, part1 + 2 * TARGET_LIST_TAG_BYTES));  /* last tag of part 1 */
}

/* Parts are appended in ARRIVAL order (see target_list_apply_part()'s own
 * comment on why tag order is never observed by anything downstream), so
 * arrival order must not matter to whether the generation completes or what
 * it ends up containing -- part 1 arrives BEFORE part 0 here, and both
 * must still be found once the set completes.
 *
 * Kill: completing a generation by requiring parts to arrive in ascending
 * `seq` order (e.g. tracking "how many parts received so far" and refusing
 * any part whose own `seq` does not match that count) passes every OTHER
 * test in this file -- all of them happen to send parts in order -- but
 * fails exactly this one: part 1 arrives first, is refused as
 * MALFORMED/out-of-sequence, and the generation can never complete.
 * Confirmed live. */
static void test_parts_can_arrive_out_of_order_and_still_land_correctly(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    uint8_t part1[3 * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part1, 0xE0, 3);

    target_list_apply_part(&tl, 5, 1, 2, 3, part1);         /* part 1 first */
    target_list_part_result_t r0 =
        target_list_apply_part(&tl, 5, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r0);
    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_FRAME_MAX_TAGS + 3, target_list_count(&tl));
    TEST_ASSERT_TRUE(target_list_contains(&tl, part0));
    TEST_ASSERT_TRUE(target_list_contains(&tl, part1));
    TEST_ASSERT_TRUE(target_list_contains(&tl, part1 + 2 * TARGET_LIST_TAG_BYTES));
}

/* ---- A part arriving twice -------------------------------------------------
 * The other edge case the brief asked for by name. */

/* Kill: not tracking received_mask at all (always re-copying and
 * re-accumulating staged_count on every call) makes staged_count double to
 * 2 * TARGET_LIST_FRAME_MAX_TAGS after the repeat, so the eventual commit's
 * count is wrong and, worse, this two-part message would never reach the
 * real total needed to complete -- confirmed live by removing the
 * `received_mask & (1u << seq)` guard, which then double-counts part 0 and
 * leaves the generation permanently short of `all_mask`. */
static void test_a_repeated_part_is_a_harmless_duplicate(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);

    target_list_apply_part(&tl, 5, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0);
    target_list_part_result_t repeat =
        target_list_apply_part(&tl, 5, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_DUPLICATE, repeat);
    TEST_ASSERT_EQUAL_UINT16(0, target_list_version(&tl)); /* still incomplete */

    uint8_t part1[3 * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part1, 0xE0, 3);
    target_list_part_result_t r1 = target_list_apply_part(&tl, 5, 1, 2, 3, part1);
    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r1);
    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_FRAME_MAX_TAGS + 3, target_list_count(&tl));
}

/* A resend of an already-fully-COMMITTED version is also a duplicate --
 * there is no dedicated branch for this in target_list_apply_part(); it
 * falls through the same "not open, not newer than highest_seen_version"
 * path as a stale straggler (see that function's own comment on why this is
 * not a coincidence).
 *
 * Kill: turning the "is this genuinely newer" `else if` into an
 * unconditional `else` (treating anything that is not the currently-open
 * generation as automatically newer, and starting a fresh reassembly for
 * it) makes this single-part resend restart and immediately re-complete --
 * COMPLETED instead of DUPLICATE. Confirmed live. */
static void test_a_resend_of_an_already_committed_version_is_a_duplicate(void)
{
    target_list_t tl;
    target_list_init(&tl);
    target_list_apply_part(&tl, 1, 0, 1, 1, TAG_A);

    target_list_part_result_t r = target_list_apply_part(&tl, 1, 0, 1, 1, TAG_A);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_DUPLICATE, r);
    TEST_ASSERT_EQUAL_UINT16(1, target_list_version(&tl));
}

/* ---- A new targets_version starting while a previous reassembly is open --- */

/* Kill: turning the ">" comparison against highest_seen_version into an
 * unconditional "yes, start fresh" for anything that is not the currently
 * open generation (i.e. treating ANY different version, newer or not, as
 * grounds to restart) still preempts version 5 with version 6 correctly
 * here (6 genuinely is newer) -- what it breaks is the STALE TAIL check
 * just below: the leftover version-5 part (seq 1, superseded once 6
 * committed) would restart a doomed new reassembly for version 5 instead
 * of being ignored, so `stale_tail` reads ACCEPTED instead of DUPLICATE.
 * Confirmed live. */
static void test_a_newer_version_preempts_an_open_reassembly(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t old_part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(old_part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    target_list_apply_part(&tl, 5, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, old_part0); /* version 5, part 0 of 2 -- left open */

    target_list_part_result_t r = target_list_apply_part(&tl, 6, 0, 1, 1, TAG_C); /* version 6 preempts it */

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r);
    TEST_ASSERT_EQUAL_UINT16(6, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(1, target_list_count(&tl));
    TEST_ASSERT_TRUE(target_list_contains(&tl, TAG_C));

    /* The old generation's remaining part (version 5, seq 1) can no longer
     * complete anything: version 5 is neither committed (6 is) nor open. */
    target_list_part_result_t stale_tail = target_list_apply_part(&tl, 5, 1, 2, 1, TAG_A);
    TEST_ASSERT_EQUAL(TARGET_LIST_PART_DUPLICATE, stale_tail);
    TEST_ASSERT_EQUAL_UINT16(6, target_list_version(&tl)); /* unchanged */
}

/* A stale straggler for an OLD version must not reset a NEWER reassembly
 * already in progress.
 *
 * Kill: the same "treat any non-open version as newer" weakening described
 * above also breaks this test more directly -- the version-5 straggler
 * would restart a reassembly for version 5 instead of being ignored as
 * DUPLICATE, discarding version 6's still-open, still-incomplete
 * reassembly (its one stored part) in the process; `finish` (version 6's
 * real second part) would then have nothing left to complete. Confirmed
 * live. */
static void test_a_stale_straggler_after_a_newer_version_started_does_not_reset_it(void)
{
    target_list_t tl;
    target_list_init(&tl);

    target_list_apply_part(&tl, 5, 0, 1, 1, TAG_A); /* version 5 committed */

    uint8_t new_part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(new_part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    target_list_apply_part(&tl, 6, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, new_part0); /* version 6 opened, part 1 still missing */

    /* A late straggler from version 5 (already superseded) arrives. */
    target_list_part_result_t r = target_list_apply_part(&tl, 5, 0, 1, 1, TAG_A);
    TEST_ASSERT_EQUAL(TARGET_LIST_PART_DUPLICATE, r);

    /* Version 6's reassembly must still be exactly where it was left: the
     * committed list is still version 5 (6 never completed), and finishing
     * it with its real second part still works. */
    TEST_ASSERT_EQUAL_UINT16(5, target_list_version(&tl));
    target_list_part_result_t finish = target_list_apply_part(&tl, 6, 1, 2, 1, TAG_B);
    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, finish);
    TEST_ASSERT_EQUAL_UINT16(6, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_FRAME_MAX_TAGS + 1, target_list_count(&tl));
}

/* ---- A list longer than this node can hold --------------------------------
 * Must fail loudly, not silently truncate. */

/* Kill: capping seq_total silently at TARGET_LIST_MAX_PARTS instead of
 * refusing (e.g. clamping seq_total = TARGET_LIST_MAX_PARTS before the
 * comparison) makes this return ACCEPTED/COMPLETED instead of TOO_LARGE --
 * confirmed live by clamping instead of refusing. */
static void test_a_list_too_long_to_hold_fails_loudly_without_touching_the_old_list(void)
{
    target_list_t tl;
    target_list_init(&tl);
    target_list_apply_part(&tl, 1, 0, 1, 1, TAG_A); /* a real, previous list */

    uint8_t oversized_part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(oversized_part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    target_list_part_result_t r = target_list_apply_part(
        &tl, 2, 0, TARGET_LIST_MAX_PARTS + 1, TARGET_LIST_FRAME_MAX_TAGS, oversized_part0);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_TOO_LARGE, r);
    /* The previous, real list is completely untouched. */
    TEST_ASSERT_EQUAL_UINT16(1, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(1, target_list_count(&tl));
    TEST_ASSERT_TRUE(target_list_contains(&tl, TAG_A));
}

/* ---- The largest list this node holds (2026-12-07: 32 parts, 832 tags) ----
 * Every tag unique, so a part stored twice or not at all changes the count. */
static void build_unique_part(uint8_t *out, uint8_t seq, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++) {
        uint8_t *tag = out + (size_t)i * TARGET_LIST_TAG_BYTES;
        memset(tag, 0x5A, TARGET_LIST_TAG_BYTES);
        tag[0] = seq;
        tag[1] = i;
    }
}

/* Kill: received_mask left at uint8_t (parts 8..31 shift out of the byte and
 * the list never completes), or the all-parts mask computed as
 * (1u << seq_total) - 1 with seq_total == 32 (undefined; on x86 it reads as
 * 0, so the list "completes" after part 0). */
static void test_a_full_32_part_list_completes_only_on_its_last_part(void)
{
    static target_list_t tl; /* 11.6 KB: off the test's stack */
    target_list_init(&tl);
    uint8_t part[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];

    for (uint8_t seq = 0; seq < TARGET_LIST_MAX_PARTS; seq++) {
        build_unique_part(part, seq, TARGET_LIST_FRAME_MAX_TAGS);
        target_list_part_result_t r = target_list_apply_part(
            &tl, 9, seq, TARGET_LIST_MAX_PARTS, TARGET_LIST_FRAME_MAX_TAGS, part);
        if (seq + 1 < TARGET_LIST_MAX_PARTS) {
            TEST_ASSERT_EQUAL(TARGET_LIST_PART_ACCEPTED, r);
            TEST_ASSERT_EQUAL_UINT16(0, target_list_version(&tl));
        } else {
            TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r);
        }
    }

    TEST_ASSERT_EQUAL_UINT16(9, target_list_version(&tl));
    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_MAX_TAGS, target_list_count(&tl));
    TEST_ASSERT_EQUAL_UINT16(832, target_list_count(&tl));

    build_unique_part(part, 31, TARGET_LIST_FRAME_MAX_TAGS);
    TEST_ASSERT_TRUE(target_list_contains(&tl, part + 25 * TARGET_LIST_TAG_BYTES)); /* last tag */
    build_unique_part(part, 0, 1);
    TEST_ASSERT_TRUE(target_list_contains(&tl, part)); /* first tag */
}

/* Kill: the same two defects, reached through parts arriving backwards, with
 * the high parts repeated -- a repeat of part 31 must be a duplicate, not a
 * second copy of its 26 tags. */
static void test_a_full_list_arriving_backwards_with_repeats_lands_exactly_once(void)
{
    static target_list_t tl;
    target_list_init(&tl);
    uint8_t part[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];

    for (int seq = TARGET_LIST_MAX_PARTS - 1; seq >= 1; seq--) {
        build_unique_part(part, (uint8_t)seq, TARGET_LIST_FRAME_MAX_TAGS);
        TEST_ASSERT_EQUAL(TARGET_LIST_PART_ACCEPTED,
                          target_list_apply_part(&tl, 3, (uint16_t)seq, TARGET_LIST_MAX_PARTS,
                                                 TARGET_LIST_FRAME_MAX_TAGS, part));
        if (seq >= 30) {
            TEST_ASSERT_EQUAL(TARGET_LIST_PART_DUPLICATE,
                              target_list_apply_part(&tl, 3, (uint16_t)seq, TARGET_LIST_MAX_PARTS,
                                                     TARGET_LIST_FRAME_MAX_TAGS, part));
        }
    }
    build_unique_part(part, 0, 4); /* a short part 0 is fine too */
    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED,
                      target_list_apply_part(&tl, 3, 0, TARGET_LIST_MAX_PARTS, 4, part));
    TEST_ASSERT_EQUAL_UINT16((TARGET_LIST_MAX_PARTS - 1) * TARGET_LIST_FRAME_MAX_TAGS + 4,
                             target_list_count(&tl));
}

/* The whole committed list survives NVS: the blob buffer apps/reader/main.c
 * uses (TARGET_LIST_BLOB_MAX_BYTES) holds the largest list exactly, and the
 * reply is split back into the same 32 frames. */
static void test_the_largest_list_round_trips_through_the_blob_and_the_reply(void)
{
    static target_list_t tl, back;
    target_list_init(&tl);
    uint8_t part[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    for (uint8_t seq = 0; seq < TARGET_LIST_MAX_PARTS; seq++) {
        build_unique_part(part, seq, TARGET_LIST_FRAME_MAX_TAGS);
        target_list_apply_part(&tl, 12, seq, TARGET_LIST_MAX_PARTS, TARGET_LIST_FRAME_MAX_TAGS,
                               part);
    }

    static uint8_t blob[TARGET_LIST_BLOB_MAX_BYTES];
    size_t len = target_list_serialize(&tl, blob, sizeof(blob));
    TEST_ASSERT_EQUAL_UINT32(TARGET_LIST_BLOB_MAX_BYTES, len);
    TEST_ASSERT_EQUAL_UINT32(0, target_list_serialize(&tl, blob, sizeof(blob) - 1));

    TEST_ASSERT_TRUE(target_list_deserialize(&back, blob, len));
    TEST_ASSERT_EQUAL_UINT16(12, target_list_version(&back));
    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_MAX_TAGS, target_list_count(&back));

    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_MAX_PARTS, target_list_reply_frame_count(&back));
    uint16_t version, seq_total;
    uint8_t count;
    TEST_ASSERT_TRUE(target_list_build_reply_frame(&back, TARGET_LIST_MAX_PARTS - 1, &version,
                                                   &seq_total, &count, part));
    TEST_ASSERT_EQUAL_UINT16(TARGET_LIST_MAX_PARTS, seq_total);
    TEST_ASSERT_EQUAL_UINT8(TARGET_LIST_FRAME_MAX_TAGS, count);
    TEST_ASSERT_FALSE(target_list_build_reply_frame(&back, TARGET_LIST_MAX_PARTS, &version,
                                                    &seq_total, &count, part));
}

/* ---- A non-final part need not be a full frame ----------------------------
 * Since tags are appended in arrival order (see target_list_apply_part()'s
 * own comment), nothing here relies on every part but the last being exactly
 * TARGET_LIST_FRAME_MAX_TAGS tags -- a station that ever split a list
 * unevenly (or a test exercising an edge the real encoder happens not to
 * produce today) still reassembles correctly. */

/* Kill: reintroducing a "only the last part may be short" guard (e.g.
 * `if (seq != seq_total - 1 && count != TARGET_LIST_FRAME_MAX_TAGS) return
 * MALFORMED;`) makes this read MALFORMED instead of ACCEPTED. Confirmed
 * live. */
static void test_a_short_non_final_part_is_accepted(void)
{
    target_list_t tl;
    target_list_init(&tl);

    target_list_part_result_t r = target_list_apply_part(&tl, 7, 0, 2, 1, TAG_A); /* seq 0 of 2, only 1 tag */

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_ACCEPTED, r);
    TEST_ASSERT_EQUAL_UINT16(0, target_list_version(&tl)); /* still incomplete: part 1 has not arrived */

    target_list_part_result_t r1 = target_list_apply_part(&tl, 7, 1, 2, 1, TAG_B);
    TEST_ASSERT_EQUAL(TARGET_LIST_PART_COMPLETED, r1);
    TEST_ASSERT_EQUAL_UINT16(2, target_list_count(&tl));
    TEST_ASSERT_TRUE(target_list_contains(&tl, TAG_A));
    TEST_ASSERT_TRUE(target_list_contains(&tl, TAG_B));
}

/* seq >= seq_total is refused the same way. */
static void test_a_seq_at_or_past_seq_total_is_refused(void)
{
    target_list_t tl;
    target_list_init(&tl);

    target_list_part_result_t r = target_list_apply_part(&tl, 7, 2, 2, 1, TAG_A);

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_MALFORMED, r);
}

/* ---- Persistence: serialize/deserialize round trip ------------------------
 * Only the committed list survives -- see this file's header comment on why
 * a reassembly in progress is not part of this contract. */

/* Kill: forgetting to write `count` (e.g. only version + tags) shifts every
 * byte after it, so deserialize() reads back a wrong count and/or garbage
 * tags -- confirmed live by dropping the put_u16le(p, tl->count) call and
 * writing tags directly after version. */
static void test_serialize_then_deserialize_round_trips_the_committed_list(void)
{
    target_list_t tl;
    target_list_init(&tl);
    uint8_t wire[2 * TARGET_LIST_TAG_BYTES];
    memcpy(wire, TAG_A, TARGET_LIST_TAG_BYTES);
    memcpy(wire + TARGET_LIST_TAG_BYTES, TAG_B, TARGET_LIST_TAG_BYTES);
    target_list_apply_part(&tl, 9, 0, 1, 2, wire);

    uint8_t blob[4 + 2 * TARGET_LIST_TAG_BYTES];
    size_t n = target_list_serialize(&tl, blob, sizeof(blob));
    TEST_ASSERT_EQUAL_UINT32(sizeof(blob), n);

    target_list_t restored;
    memset(&restored, 0xAA, sizeof(restored)); /* stale memory, same discipline as init()'s own test */
    bool ok = target_list_deserialize(&restored, blob, n);

    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_EQUAL_UINT16(9, target_list_version(&restored));
    TEST_ASSERT_EQUAL_UINT16(2, target_list_count(&restored));
    TEST_ASSERT_TRUE(target_list_contains(&restored, TAG_A));
    TEST_ASSERT_TRUE(target_list_contains(&restored, TAG_B));
}

/* A boot with a genuinely empty NVS entry (or one that never existed) must
 * restore to the same honest "no list yet" state init() gives -- this is
 * what makes target_list_deserialize()'s length check meaningful rather
 * than silently misreading a truncated blob as a shorter, wrong list. */

/* Kill: dropping the `len != expected` half of the guard entirely (keeping
 * only `count > TARGET_LIST_MAX_TAGS`) still refuses `too_short_for_header`
 * below (2 bytes never even reaches the count field), but accepts
 * `count_mismatch` -- a blob honestly declaring count=2 while only 1 tag's
 * worth of bytes actually follow -- instead of refusing it: `ok_mismatch`
 * reads TRUE, reading 7 bytes of whatever memory happened to sit past the
 * 11-byte buffer as this restored list's second tag. Confirmed live. */
static void test_deserialize_of_a_corrupt_blob_falls_back_to_no_list(void)
{
    target_list_t tl;
    target_list_init(&tl);
    target_list_apply_part(&tl, 9, 0, 1, 1, TAG_A); /* pre-existing committed list */

    uint8_t too_short_for_header[2] = {0x09, 0x00}; /* not even a full version+count header */
    bool ok_short = target_list_deserialize(&tl, too_short_for_header, sizeof(too_short_for_header));
    TEST_ASSERT_FALSE(ok_short);
    TEST_ASSERT_EQUAL_UINT16(0, target_list_version(&tl));

    target_list_apply_part(&tl, 9, 0, 1, 1, TAG_A); /* a second pre-existing committed list */
    /* version=9, count=2, but only ONE tag's worth of bytes actually follow. */
    uint8_t count_mismatch[4 + TARGET_LIST_TAG_BYTES];
    count_mismatch[0] = 0x09;
    count_mismatch[1] = 0x00;
    count_mismatch[2] = 0x02;
    count_mismatch[3] = 0x00;
    memcpy(count_mismatch + 4, TAG_A, TARGET_LIST_TAG_BYTES);
    bool ok_mismatch = target_list_deserialize(&tl, count_mismatch, sizeof(count_mismatch));
    TEST_ASSERT_FALSE(ok_mismatch);
    TEST_ASSERT_EQUAL_UINT16(0, target_list_version(&tl));
}

/* ---- The reported version never leaks an in-progress reassembly ---------
 * The other half of "a partially received list must never be applied":
 * messages.md's own reliability rule is that HEARTBEAT must report the
 * version the node genuinely holds, never the one it is still assembling --
 * "an edit that has not been delivered is visible in the UI as a pending
 * change, never silently assumed." target_list_version() is exactly what
 * apps/reader/main.c's send_heartbeat() reads for HEARTBEAT's own
 * targets_version field, so this is a direct test of that call site's
 * contract, one level below the wire. */

/* Kill: a target_list_version() that reports the in-progress
 * reassembly_version whenever one is open (e.g.
 * `return tl->reassembly_open ? tl->reassembly_version : tl->version;`,
 * a plausible "report the latest known version" mistake) makes this read 6
 * instead of 5 while version 6's second part is still missing -- confirmed
 * live. */
static void test_version_while_a_reassembly_is_open_still_reports_the_old_committed_one(void)
{
    target_list_t tl;
    target_list_init(&tl);
    target_list_apply_part(&tl, 5, 0, 1, 1, TAG_A); /* version 5 committed */

    uint8_t part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    target_list_part_result_t r =
        target_list_apply_part(&tl, 6, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0); /* version 6, part 1 of 2 still missing */

    TEST_ASSERT_EQUAL(TARGET_LIST_PART_ACCEPTED, r);
    TEST_ASSERT_EQUAL_UINT16(5, target_list_version(&tl));
}

/* ---- TARGETS (0x07) reply chunking ----------------------------------------
 * The mirror of this file's own reassembly: GET_TARGETS (0x87) answers with
 * the COMMITTED list, split into SET_TARGETS-shaped frames the same 26-tag
 * ceiling already governs (messages.md's arithmetic, TARGET_LIST_FRAME_MAX_TAGS
 * above). apps/reader/main.c is the only caller; these tests exercise the
 * pure chunking logic that decides, in host-tested C.
 */

/* Kill: a frame count that returns 0 for an empty committed list (e.g.
 * `tl->count / TARGET_LIST_FRAME_MAX_TAGS` with no "floor at 1" case) makes a
 * node with genuinely nothing to report send ZERO TARGETS frames -- which a
 * station cannot tell apart from a lost frame or a node that never answered
 * at all. Confirmed live by removing the `count == 0` special case. */
static void test_reply_frame_count_for_never_received_is_exactly_one(void)
{
    target_list_t tl;
    target_list_init(&tl); /* version 0: SET_TARGETS never arrived */

    TEST_ASSERT_EQUAL_UINT16(1, target_list_reply_frame_count(&tl));
}

/* The never-received case must be SAYABLE, and distinguishable from a real,
 * deliberately empty list (below) -- the only field that can carry that
 * distinction, given TARGETS mirrors SET_TARGETS's own shape exactly, is
 * targets_version: 0 here is the honest "no list ever committed" this file's
 * own target_list_version() already reports, never invented fresh for this
 * reply path. */
static void test_reply_frame_for_never_received_reports_version_zero(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint16_t version, seq_total;
    uint8_t count;
    uint8_t tags[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    bool ok = target_list_build_reply_frame(&tl, 0, &version, &seq_total, &count, tags);

    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_EQUAL_UINT16(0, version);
    TEST_ASSERT_EQUAL_UINT16(1, seq_total);
    TEST_ASSERT_EQUAL_UINT8(0, count);
}

/* Kill: reporting the deliberately-empty case with version == 0 too (e.g.
 * hardcoding *out_version = 0 whenever count == 0, instead of always reading
 * tl->version) makes this indistinguishable from "never received" above --
 * confirmed live by hardcoding *out_version = 0 unconditionally. */
static void test_reply_frame_for_a_deliberately_empty_committed_list_reports_its_real_version(void)
{
    target_list_t tl;
    target_list_init(&tl);
    target_list_apply_part(&tl, 3, 0, 1, 0, NULL); /* a real, committed, empty list */

    TEST_ASSERT_EQUAL_UINT16(1, target_list_reply_frame_count(&tl));

    uint16_t version, seq_total;
    uint8_t count;
    uint8_t tags[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    bool ok = target_list_build_reply_frame(&tl, 0, &version, &seq_total, &count, tags);

    TEST_ASSERT_TRUE(ok);
    TEST_ASSERT_EQUAL_UINT16(3, version); /* not 0 -- see this test's own comment */
    TEST_ASSERT_EQUAL_UINT16(1, seq_total);
    TEST_ASSERT_EQUAL_UINT8(0, count);
}

/* Boundary: exactly one full frame's worth of tags (26, TARGET_LIST_FRAME_MAX_TAGS)
 * must stay ONE reply frame, not split into a second, empty one.
 *
 * Kill: a ceiling division written as `(count + FRAME_MAX_TAGS) / FRAME_MAX_TAGS`
 * (off by one the "always round up" way) reads 2 here instead of 1 --
 * confirmed live. */
static void test_reply_frame_count_for_exactly_27_tags_is_one_frame(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t part[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    target_list_apply_part(&tl, 4, 0, 1, TARGET_LIST_FRAME_MAX_TAGS, part);

    TEST_ASSERT_EQUAL_UINT16(1, target_list_reply_frame_count(&tl));

    uint16_t version, seq_total;
    uint8_t count;
    uint8_t tags[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    TEST_ASSERT_TRUE(target_list_build_reply_frame(&tl, 0, &version, &seq_total, &count, tags));
    TEST_ASSERT_EQUAL_UINT8(TARGET_LIST_FRAME_MAX_TAGS, count);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(part, tags, TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES);

    /* Nothing past the one real frame. */
    TEST_ASSERT_FALSE(target_list_build_reply_frame(&tl, 1, &version, &seq_total, &count, tags));
}

/* Boundary: 28 tags -- one past a full frame -- is the first list that MUST
 * split, into a 26-tag frame and a 1-tag frame.
 *
 * Kill: a plain floor division `count / FRAME_MAX_TAGS` (the other off-by-one
 * direction) reads 1 here instead of 2, and the 28th tag is silently never
 * reported by any frame -- confirmed live. */
static void test_reply_frame_count_for_28_tags_splits_into_two_frames(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    uint8_t part1[1 * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part1, 0xE0, 1);
    target_list_apply_part(&tl, 4, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0);
    target_list_apply_part(&tl, 4, 1, 2, 1, part1);

    TEST_ASSERT_EQUAL_UINT16(2, target_list_reply_frame_count(&tl));

    uint16_t version, seq_total;
    uint8_t count;
    uint8_t tags[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];

    TEST_ASSERT_TRUE(target_list_build_reply_frame(&tl, 0, &version, &seq_total, &count, tags));
    TEST_ASSERT_EQUAL_UINT16(4, version);
    TEST_ASSERT_EQUAL_UINT16(2, seq_total);
    TEST_ASSERT_EQUAL_UINT8(TARGET_LIST_FRAME_MAX_TAGS, count);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(part0, tags, TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES);

    TEST_ASSERT_TRUE(target_list_build_reply_frame(&tl, 1, &version, &seq_total, &count, tags));
    TEST_ASSERT_EQUAL_UINT16(4, version);
    TEST_ASSERT_EQUAL_UINT16(2, seq_total);
    TEST_ASSERT_EQUAL_UINT8(1, count);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(part1, tags, TARGET_LIST_TAG_BYTES);

    TEST_ASSERT_FALSE(target_list_build_reply_frame(&tl, 2, &version, &seq_total, &count, tags));
}

/* targets_version must read identically across every chunk of one answer --
 * the station reassembles TARGETS the same way this file reassembles
 * SET_TARGETS, and a chunk series that disagreed with itself about its own
 * version could never complete on the other end.
 *
 * Kill: reading `tl->highest_seen_version` instead of `tl->version` (a
 * plausible mix-up, since both exist on this struct) would still pass every
 * test above -- highest_seen_version only diverges while a NEWER reassembly
 * is open, so this test drives exactly that gap: the committed answer must
 * stay 4 throughout, never leak the open version-5 reassembly. Confirmed
 * live. */
static void test_reply_targets_version_is_consistent_and_never_leaks_an_open_reassembly(void)
{
    target_list_t tl;
    target_list_init(&tl);

    uint8_t part0[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part0, 0x01, TARGET_LIST_FRAME_MAX_TAGS);
    uint8_t part1[1 * TARGET_LIST_TAG_BYTES];
    build_frame_tags(part1, 0xE0, 1);
    target_list_apply_part(&tl, 4, 0, 2, TARGET_LIST_FRAME_MAX_TAGS, part0);
    target_list_apply_part(&tl, 4, 1, 2, 1, part1); /* version 4 committed, 28 tags */

    /* A newer generation starts, but never completes -- version 4 must stay
     * the committed answer. */
    target_list_apply_part(&tl, 5, 0, 2, 1, part1);

    uint16_t version, seq_total;
    uint8_t count;
    uint8_t tags[TARGET_LIST_FRAME_MAX_TAGS * TARGET_LIST_TAG_BYTES];
    TEST_ASSERT_TRUE(target_list_build_reply_frame(&tl, 0, &version, &seq_total, &count, tags));
    TEST_ASSERT_EQUAL_UINT16(4, version);
    TEST_ASSERT_TRUE(target_list_build_reply_frame(&tl, 1, &version, &seq_total, &count, tags));
    TEST_ASSERT_EQUAL_UINT16(4, version);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_always_starts_with_no_list_even_over_stale_memory);
    RUN_TEST(test_a_single_part_list_is_committed_immediately);
    RUN_TEST(test_a_deliberately_empty_list_commits_with_a_real_version);
    RUN_TEST(test_a_partially_received_list_is_not_applied);
    RUN_TEST(test_a_two_part_list_completes_on_the_second_part);
    RUN_TEST(test_parts_can_arrive_out_of_order_and_still_land_correctly);
    RUN_TEST(test_a_repeated_part_is_a_harmless_duplicate);
    RUN_TEST(test_a_resend_of_an_already_committed_version_is_a_duplicate);
    RUN_TEST(test_a_newer_version_preempts_an_open_reassembly);
    RUN_TEST(test_a_stale_straggler_after_a_newer_version_started_does_not_reset_it);
    RUN_TEST(test_a_list_too_long_to_hold_fails_loudly_without_touching_the_old_list);
    RUN_TEST(test_a_full_32_part_list_completes_only_on_its_last_part);
    RUN_TEST(test_a_full_list_arriving_backwards_with_repeats_lands_exactly_once);
    RUN_TEST(test_the_largest_list_round_trips_through_the_blob_and_the_reply);
    RUN_TEST(test_a_short_non_final_part_is_accepted);
    RUN_TEST(test_a_seq_at_or_past_seq_total_is_refused);
    RUN_TEST(test_serialize_then_deserialize_round_trips_the_committed_list);
    RUN_TEST(test_deserialize_of_a_corrupt_blob_falls_back_to_no_list);
    RUN_TEST(test_version_while_a_reassembly_is_open_still_reports_the_old_committed_one);
    RUN_TEST(test_reply_frame_count_for_never_received_is_exactly_one);
    RUN_TEST(test_reply_frame_for_never_received_reports_version_zero);
    RUN_TEST(test_reply_frame_for_a_deliberately_empty_committed_list_reports_its_real_version);
    RUN_TEST(test_reply_frame_count_for_exactly_27_tags_is_one_frame);
    RUN_TEST(test_reply_frame_count_for_28_tags_splits_into_two_frames);
    RUN_TEST(test_reply_targets_version_is_consistent_and_never_leaks_an_open_reassembly);
    return UNITY_END();
}
