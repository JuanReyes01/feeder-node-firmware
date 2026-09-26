/* station_proto component tests.
 *
 * The uplink vectors (HB_*, CAP_*) are pinned against real output from the
 * station's own feeder_station.domain.payloads decoders -- the specification
 * this component must match, not a hand-derived expectation. The downlink
 * vectors (ARM_*, DISARM) are pinned against that module's own encoders,
 * for the same reason in the other direction: payloads.py is the side of
 * this link that was implemented first (messages.md's own words), so its
 * encoders are what a real station will actually put on the wire.
 *
 * Regenerate every vector with:
 *
 *   cd feeder-field-station
 *   PYTHONPATH=src python3 - <<'PY'
 *   from feeder_station.domain import payloads as p
 *
 *   def le(n, width):
 *       return [(n >> (8 * i)) & 0xFF for i in range(width)]
 *
 *   def hb_bytes(state, battery_mv, clock_epoch, clock_source,
 *                targets_version, reads_today, last_read_epoch):
 *       b = ([state] + le(battery_mv, 2) + le(clock_epoch, 4) + [clock_source]
 *            + le(targets_version, 2) + le(reads_today, 2)
 *            + le(last_read_epoch, 4))
 *       assert len(b) == 16
 *       return bytes(b)
 *
 *   def cap_bytes(tag, epoch, state_after):
 *       b = list(tag) + le(epoch, 4) + [state_after]
 *       assert len(b) == 12
 *       return bytes(b)
 *
 *   hb_a = hb_bytes(2, 4090, 1735000000, 1, 7, 42, 1735000500)
 *   print("HB_A", [hex(x) for x in hb_a], p.decode_heartbeat(hb_a))
 *
 *   hb_b = hb_bytes(0, 0, 0, 0, 0, 0, 0)
 *   print("HB_B", [hex(x) for x in hb_b], p.decode_heartbeat(hb_b))
 *
 *   hb_c = hb_bytes(1, 0, 0, 0, 0, 3, 0)
 *   print("HB_C", [hex(x) for x in hb_c], p.decode_heartbeat(hb_c))
 *
 *   tag = bytes([0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06])
 *   cap_a = cap_bytes(tag, 1735000600, 2)
 *   print("CAP_A", [hex(x) for x in cap_a], p.decode_captured(cap_a))
 *
 *   print("ARM_A", [hex(x) for x in p.encode_arm(expires_epoch=0)])
 *   print("ARM_B", [hex(x) for x in p.encode_arm(expires_epoch=1735003600)])
 *   print("DISARM", [hex(x) for x in p.encode_disarm()])
 *   PY
 *
 * and paste the new bytes back into the arrays below. HB_A/CAP_A also prove
 * the length + field-order + endianness together: every field holds a
 * distinct, non-zero value, so a swapped byte order or a shifted field
 * boundary changes the decoded value rather than silently agreeing by
 * coincidence (an all-zero vector cannot tell that apart). HB_B and HB_C are
 * this slice's actual production values -- no battery or clock hardware --
 * kept separate so a change to those defaults shows up as its own failure.
 */
#include <string.h>
#include <unity.h>

#include "station_proto.h"

static uint8_t out[64];

void setUp(void) { memset(out, 0xAA, sizeof(out)); }
void tearDown(void) {}

/* ---- HEARTBEAT: cross-implementation vectors ---------------------------- */

static const uint8_t HB_A[] = {
    0x02, 0xFA, 0x0F, 0xC0, 0xFF, 0x69, 0x67, 0x01,
    0x07, 0x00, 0x2A, 0x00, 0xB4, 0x01, 0x6A, 0x67,
};

static const uint8_t HB_B[] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const uint8_t HB_C[] = {
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static void test_heartbeat_matches_the_stations_decoder_field_by_field(void)
{
    const station_heartbeat_t hb = {
        .state = STATION_STATE_FIRED, .battery_mv = 4090,
        .clock_epoch = 1735000000, .clock_source = STATION_CLOCK_RTC,
        .targets_version = 7, .reads_today = 42, .last_read_epoch = 1735000500,
    };
    size_t len = station_encode_heartbeat(&hb, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(STATION_HEARTBEAT_PAYLOAD_BYTES, len);
    TEST_ASSERT_EQUAL_size_t(sizeof(HB_A), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(HB_A, out, sizeof(HB_A));
}

static void test_heartbeat_at_boot_reports_no_battery_and_no_clock(void)
{
    /* The exact frame this slice sends: no sensing hardware, no RTC read
     * yet, idle, nothing seen today. */
    const station_heartbeat_t hb = {
        .state = STATION_STATE_IDLE, .battery_mv = 0,
        .clock_epoch = 0, .clock_source = STATION_CLOCK_UNSET,
        .targets_version = 0, .reads_today = 0, .last_read_epoch = 0,
    };
    size_t len = station_encode_heartbeat(&hb, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(sizeof(HB_B), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(HB_B, out, sizeof(HB_B));
}

static void test_heartbeat_while_armed_still_reports_no_battery_and_no_clock(void)
{
    const station_heartbeat_t hb = {
        .state = STATION_STATE_ARMED, .battery_mv = 0,
        .clock_epoch = 0, .clock_source = STATION_CLOCK_UNSET,
        .targets_version = 0, .reads_today = 3, .last_read_epoch = 0,
    };
    size_t len = station_encode_heartbeat(&hb, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(sizeof(HB_C), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(HB_C, out, sizeof(HB_C));
}

static void test_heartbeat_refuses_a_buffer_that_does_not_fit(void)
{
    uint8_t tiny[STATION_HEARTBEAT_PAYLOAD_BYTES - 1];
    const station_heartbeat_t hb = {0};
    TEST_ASSERT_EQUAL_size_t(0, station_encode_heartbeat(&hb, tiny, sizeof(tiny)));
}

/* ---- CAPTURED: cross-implementation vector ------------------------------ */

static const uint8_t CAP_A[] = {
    0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06,
    0x18, 0x02, 0x6A, 0x67, 0x02,
};

static void test_captured_matches_the_stations_decoder_field_by_field(void)
{
    const station_captured_t cap = {
        .tag = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06},
        .epoch = 1735000600,
        .state_after = STATION_STATE_FIRED,
    };
    size_t len = station_encode_captured(&cap, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(STATION_CAPTURED_PAYLOAD_BYTES, len);
    TEST_ASSERT_EQUAL_size_t(sizeof(CAP_A), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(CAP_A, out, sizeof(CAP_A));
}

static void test_captured_refuses_a_buffer_that_does_not_fit(void)
{
    uint8_t tiny[STATION_CAPTURED_PAYLOAD_BYTES - 1];
    const station_captured_t cap = {0};
    TEST_ASSERT_EQUAL_size_t(0, station_encode_captured(&cap, tiny, sizeof(tiny)));
}

/* ---- ARM / DISARM: cross-implementation vectors, station's own encoders - */

static const uint8_t ARM_A[] = {0x00, 0x00, 0x00, 0x00}; /* expires=0: until disarmed */
static const uint8_t ARM_B[] = {0xD0, 0x0D, 0x6A, 0x67}; /* expires=1735003600 */

static void test_arm_decodes_expires_zero_as_until_disarmed(void)
{
    station_arm_t arm;
    TEST_ASSERT_TRUE(station_decode_arm(ARM_A, sizeof(ARM_A), &arm));
    TEST_ASSERT_EQUAL_UINT32(0, arm.expires_epoch);
}

static void test_arm_decodes_a_real_expiry_matching_the_stations_own_encoder(void)
{
    station_arm_t arm;
    TEST_ASSERT_TRUE(station_decode_arm(ARM_B, sizeof(ARM_B), &arm));
    TEST_ASSERT_EQUAL_UINT32(1735003600, arm.expires_epoch);
}

static void test_arm_rejects_a_payload_that_is_not_exactly_four_bytes(void)
{
    station_arm_t arm;
    TEST_ASSERT_FALSE(station_decode_arm(ARM_A, sizeof(ARM_A) - 1, &arm));
    TEST_ASSERT_FALSE(station_decode_arm(ARM_A, 0, NULL));
}

static void test_disarm_accepts_the_stations_own_empty_payload(void)
{
    TEST_ASSERT_TRUE(station_decode_disarm(NULL, 0));
}

static void test_disarm_rejects_a_payload_that_should_not_exist(void)
{
    const uint8_t stray[] = {0x01};
    TEST_ASSERT_FALSE(station_decode_disarm(stray, sizeof(stray)));
}

/* ---- SET_TARGETS: cross-implementation vectors, station's own encode_set_targets -
 *
 *   PYTHONPATH=src python3 - <<'PY'
 *   from feeder_station.domain import payloads as p
 *   tags = [bytes([0x03,0x84,0x19,0x9C,0x87,0xEC,0x06]), bytes([0xAA,0xBB,0xCC,0xDD,0xEE,0xFF,0x00])]
 *   print([hex(x) for x in p.encode_set_targets(targets_version=9, tags=tags)[0]])
 *   print([hex(x) for x in p.encode_set_targets(targets_version=3, tags=[])[0]])
 *   PY
 */

/* targets_version=9, seq=0, seq_total=1, count=2, two real tags. */
static const uint8_t SET_TARGETS_A[] = {
    0x09, 0x00, 0x00, 0x00, 0x01, 0x00, 0x02,
    0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06,
    0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00,
};

/* targets_version=3, seq=0, seq_total=1, count=0 -- the station's own
 * encoder for a deliberately empty list: still one real frame, never zero
 * frames. */
static const uint8_t SET_TARGETS_EMPTY[] = {0x03, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00};

static void test_set_targets_decodes_a_real_single_part_list(void)
{
    station_set_targets_t st;
    TEST_ASSERT_TRUE(station_decode_set_targets(SET_TARGETS_A, sizeof(SET_TARGETS_A), &st));
    TEST_ASSERT_EQUAL_UINT16(9, st.targets_version);
    TEST_ASSERT_EQUAL_UINT16(0, st.seq);
    TEST_ASSERT_EQUAL_UINT16(1, st.seq_total);
    TEST_ASSERT_EQUAL_UINT8(2, st.count);
    TEST_ASSERT_NOT_NULL(st.tags);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(SET_TARGETS_A + 7, st.tags, 2 * STATION_TAG_BYTES);
}

static void test_set_targets_decodes_a_deliberately_empty_list(void)
{
    station_set_targets_t st;
    TEST_ASSERT_TRUE(station_decode_set_targets(SET_TARGETS_EMPTY, sizeof(SET_TARGETS_EMPTY), &st));
    TEST_ASSERT_EQUAL_UINT16(3, st.targets_version);
    TEST_ASSERT_EQUAL_UINT16(1, st.seq_total);
    TEST_ASSERT_EQUAL_UINT8(0, st.count);
}

/* Kill: dropping the length-matches-declared-count check (e.g. only
 * checking `len >= STATION_SET_TARGETS_HEADER_BYTES`) accepts a payload one
 * byte short of what its own count promises instead of refusing it --
 * confirmed live. */
static void test_set_targets_rejects_a_length_that_does_not_match_the_declared_count(void)
{
    station_set_targets_t st;
    TEST_ASSERT_FALSE(station_decode_set_targets(SET_TARGETS_A, sizeof(SET_TARGETS_A) - 1, &st));
}

/* This guard is about SAFETY, not the boolean it returns: `payload[6]` (the
 * count byte) is read before any length check, so a genuinely short
 * `payload` -- `tiny` below is exactly 2 bytes, no headroom past it -- would
 * be read three fields and a count byte past its own end without the
 * `len < STATION_SET_TARGETS_HEADER_BYTES` floor.
 *
 * Kill: dropping that floor (keeping only the later `len != expected` check)
 * was tried directly against this exact test. It reads out of bounds -- an
 * ASan build would flag it -- but this repository's native test environment
 * has no sanitizer wired in (no libasan runtime available in the sandbox
 * this fix was built in either, confirmed while trying), so the read
 * silently returns whatever byte sits past `tiny` in memory as `count`, and
 * because `expected = 7 + count * 7` can never equal `len == 2` for ANY
 * count value, `len != expected` still happens to return the right FALSE by
 * coincidence, not because the bug was caught -- the mutation does not
 * observably kill this test in a plain (non-sanitized) run. This is an
 * honest limit of what this test can prove here: it protects against the
 * class of caller that passes an honestly short buffer, not because a
 * failing assertion would catch the mutation, but because the guard itself
 * is still in place. Anyone re-verifying this should rebuild `native` with
 * `-fsanitize=address` (or run under valgrind) before trusting this
 * function against attacker-controlled or truncated buffers. */
static void test_set_targets_rejects_a_payload_shorter_than_its_own_header(void)
{
    const uint8_t tiny[2] = {0x09, 0x00};
    station_set_targets_t st;
    TEST_ASSERT_FALSE(station_decode_set_targets(tiny, sizeof(tiny), &st));
}

/* ---- TIME_SYNC: cross-implementation vectors, station's own encode_time_sync -
 *
 *   PYTHONPATH=src python3 - <<'PY'
 *   from feeder_station.domain import payloads as p
 *   print("TIME_SYNC_A", [hex(x) for x in p.encode_time_sync(epoch=0)])
 *   print("TIME_SYNC_B", [hex(x) for x in p.encode_time_sync(epoch=1735689600)])
 *   PY
 */

static const uint8_t TIME_SYNC_A[] = {0x00, 0x00, 0x00, 0x00}; /* epoch=0 */
static const uint8_t TIME_SYNC_B[] = {0x80, 0x85, 0x74, 0x67}; /* epoch=1735689600, 2025-01-01T00:00:00Z */

static void test_time_sync_decodes_epoch_zero(void)
{
    station_time_sync_t sync;
    TEST_ASSERT_TRUE(station_decode_time_sync(TIME_SYNC_A, sizeof(TIME_SYNC_A), &sync));
    TEST_ASSERT_EQUAL_UINT32(0, sync.epoch);
}

static void test_time_sync_decodes_a_real_epoch_matching_the_stations_own_encoder(void)
{
    station_time_sync_t sync;
    TEST_ASSERT_TRUE(station_decode_time_sync(TIME_SYNC_B, sizeof(TIME_SYNC_B), &sync));
    TEST_ASSERT_EQUAL_UINT32(1735689600U, sync.epoch);
}

static void test_time_sync_rejects_a_payload_that_is_not_exactly_four_bytes(void)
{
    station_time_sync_t sync;
    TEST_ASSERT_FALSE(station_decode_time_sync(TIME_SYNC_A, sizeof(TIME_SYNC_A) - 1, &sync));
    TEST_ASSERT_FALSE(station_decode_time_sync(TIME_SYNC_A, 0, NULL));
}

/* ---- FAULT: no cross-implementation vector -------------------------------
 * Unlike HEARTBEAT/CAPTURED/ARM, the station's own decoder
 * (domain/payloads.py::decode_fault) never interprets `code` -- it is an
 * opaque byte the station stores and does not validate -- so there is no
 * station-side encoder or decoder output to pin a vector against the way
 * HB_A/CAP_A/ARM_A are. These vectors are instead hand-derived straight
 * from messages.md's own field order (code(1), detail(remainder)), the
 * same reasoning DISARM's empty-payload test already relies on for a
 * message with no station-side vector to check against either. */

/* Kill: a mutation that stops copying the detail loop (writes only the code
 * byte) makes both TEST_ASSERT_EQUAL_size_t (1 instead of 8) and the array
 * comparison fail -- confirmed live against station_proto.c. */
static void test_fault_encodes_code_then_detail_in_order(void)
{
    const uint8_t detail[] = {'t', 'i', 'm', 'e', 'o', 'u', 't'};
    const station_fault_t fault = {
        .code = STATION_FAULT_SERVO_STALLED,
        .detail = detail,
        .detail_len = (uint8_t)sizeof(detail),
    };
    size_t len = station_encode_fault(&fault, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(1 + sizeof(detail), len);
    TEST_ASSERT_EQUAL_UINT8(STATION_FAULT_SERVO_STALLED, out[0]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(detail, out + 1, sizeof(detail));
}

/* Kill: a mutation that pads an empty detail with a spurious trailing zero
 * byte makes the length assertion fail (2 instead of 1) -- confirmed live. */
static void test_fault_encodes_with_no_detail_at_all(void)
{
    /* messages.md: "detail (the remainder of the payload)" -- nothing
     * requires that remainder to be non-empty. A FAULT that is just a code
     * is still a well-formed frame. */
    const station_fault_t fault = {
        .code = STATION_FAULT_RELEASE_UNREACHABLE, .detail = NULL, .detail_len = 0,
    };
    size_t len = station_encode_fault(&fault, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(1, len);
    TEST_ASSERT_EQUAL_UINT8(STATION_FAULT_RELEASE_UNREACHABLE, out[0]);
}

/* Kill: removing the out_cap check makes this return 3 instead of 0 --
 * confirmed live (the mutant writes one byte past `tiny`, on the stack;
 * exercised deliberately during this fix's own mutation pass and reverted
 * immediately, never left in a commit). */
static void test_fault_refuses_a_buffer_that_does_not_fit(void)
{
    const uint8_t detail[] = {0x01, 0x02};
    const station_fault_t fault = {
        .code = STATION_FAULT_SERVO_STALLED, .detail = detail, .detail_len = sizeof(detail),
    };
    uint8_t tiny[2]; /* needs 3: 1 code byte + 2 detail bytes */
    TEST_ASSERT_EQUAL_size_t(0, station_encode_fault(&fault, tiny, sizeof(tiny)));
}

/* Kill: removing the NULL-detail guard makes the encoder dereference NULL
 * for the detail bytes -- confirmed live as a clean SIGSEGV, an
 * unambiguous kill even though it is not a Unity assertion message. */
static void test_fault_refuses_a_nonzero_detail_length_with_no_detail_pointer(void)
{
    const station_fault_t fault = {
        .code = STATION_FAULT_SERVO_STALLED, .detail = NULL, .detail_len = 3,
    };
    TEST_ASSERT_EQUAL_size_t(0, station_encode_fault(&fault, out, sizeof(out)));
}

/* ---- READS (0x06): no cross-implementation vector ------------------------
 * Same situation as FAULT above, and for the same underlying reason
 * messages.md's own note on this message spells out directly: "The firmware
 * has not implemented payloads yet" was true for the whole file when that
 * note was written, and remains true specifically for READS -- this is
 * phase 1 of a two-phase change, firmware only; the station's own decoder
 * for 0x06 is phase 2, still to come. There is nothing on the Python side
 * yet to run and pin a vector against. These vectors are instead
 * hand-derived straight from messages.md's own field order: count(1),
 * clock_trusted(1), then count x [tag[7], epoch(4)], little-endian
 * throughout like every other multi-byte field this file's header comment
 * already requires. When feeder-field-station adds domain/payloads.py's
 * decode_reads(), this suite should adopt its output as HB_A/CAP_A already
 * do -- see messages.md's own note for why that restores the shared-vector
 * guarantee the rest of this file relies on. */

static const uint8_t READS_SINGLE[] = {
    0x01, 0x01, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0xC0, 0xFF, 0x69, 0x67,
};

static const uint8_t READS_MULTI[] = {
    0x02, 0x01,
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0xC0, 0xFF, 0x69, 0x67,
    0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00, 0x18, 0x02, 0x6A, 0x67,
};

/* clock_trusted = false, epoch = 0: the exact ambiguous case messages.md's
 * own note calls out -- "epoch = 0 is ambiguous in a binary payload -- it
 * is also a real midnight in 1970" -- proven here by encoding it and
 * checking the trust byte independently, never inferred from the epoch. */
static const uint8_t READS_UNTRUSTED[] = {
    0x01, 0x00, 0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06, 0x00, 0x00, 0x00, 0x00,
};

/* Kill: swapping count and clock_trusted's write order happens to be
 * invisible here (count=1, clock_trusted=true both encode as byte value 1)
 * -- confirmed live, and exactly why
 * test_reads_encodes_multiple_reads_each_keeping_its_own_tag_and_epoch below
 * uses count=2, where the same swap changes byte 0 to 0x01 and is caught. A
 * mutation that instead writes the count high byte or omits a byte entirely
 * still fails this test's own length assertion. */
static void test_reads_encodes_a_single_trusted_read(void)
{
    const station_read_t reads[] = {
        {.tag = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07}, .epoch = 1735000000},
    };
    const station_reads_t batch = {.count = 1, .clock_trusted = true, .reads = reads};
    size_t len = station_encode_reads(&batch, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(sizeof(READS_SINGLE), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(READS_SINGLE, out, sizeof(READS_SINGLE));
}

/* Kill: a loop that reuses the first read's tag/epoch for every entry
 * (copy-paste of an index bug) makes the second entry's bytes wrong here,
 * even though test_reads_encodes_a_single_trusted_read alone would still
 * pass -- confirmed live. Proves entries are encoded in order, each with
 * its own tag and its own epoch, exactly as messages.md requires: "every
 * read keeps its own tag and its own epoch". */
static void test_reads_encodes_multiple_reads_each_keeping_its_own_tag_and_epoch(void)
{
    const station_read_t reads[] = {
        {.tag = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07}, .epoch = 1735000000},
        {.tag = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x00}, .epoch = 1735000600},
    };
    const station_reads_t batch = {.count = 2, .clock_trusted = true, .reads = reads};
    size_t len = station_encode_reads(&batch, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(sizeof(READS_MULTI), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(READS_MULTI, out, sizeof(READS_MULTI));
}

/* Kill: a station_encode_reads() that hardcodes clock_trusted = 1 (or
 * derives it from the epoch instead of the caller's own flag) makes this
 * fail -- confirmed live. This is the exact rule messages.md pins: "Trust
 * is never inferred from the epoch's value, on either side" -- an epoch of
 * 0 here must still encode whatever clock_trusted the caller passed, not a
 * value read back out of the epoch. */
static void test_reads_untrusted_batch_keeps_the_epoch_and_marks_trust_zero(void)
{
    const station_read_t reads[] = {
        {.tag = {0x03, 0x84, 0x19, 0x9C, 0x87, 0xEC, 0x06}, .epoch = 0},
    };
    const station_reads_t batch = {.count = 1, .clock_trusted = false, .reads = reads};
    size_t len = station_encode_reads(&batch, out, sizeof(out));
    TEST_ASSERT_EQUAL_size_t(sizeof(READS_UNTRUSTED), len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(READS_UNTRUSTED, out, sizeof(READS_UNTRUSTED));
}

/* Kill: dropping the count == 0 guard makes this write a 2-byte header for
 * an empty batch instead of refusing it -- confirmed live. `reads` is a
 * real, non-NULL (if unused) array here deliberately, so this test isolates
 * the count == 0 guard from the separate reads == NULL guard below it --
 * a mutant that drops only the count == 0 check would otherwise still be
 * caught by the NULL check alone, which would not actually prove this
 * guard exists. A READS frame that reports nothing read is not a
 * well-formed batch; reads_batch.h's own flush rules never produce one (a
 * flush only ever fires while count > 0). */
static void test_reads_refuses_an_empty_batch(void)
{
    const station_read_t unused_reads[1] = {{0}};
    const station_reads_t batch = {.count = 0, .clock_trusted = true, .reads = unused_reads};
    TEST_ASSERT_EQUAL_size_t(0, station_encode_reads(&batch, out, sizeof(out)));
}

/* Kill: dropping the upper-bound guard makes this read 18 entries past the
 * 17 actually provided, and either crashes or silently emits a
 * messages.md-violating frame with count=18 -- confirmed live. The output
 * buffer here is deliberately sized to fit all 18 entries (200 bytes, one
 * more than STATION_READS_MAX_PAYLOAD_BYTES), so this isolates the
 * count > STATION_READS_MAX_COUNT guard from the separate out_cap guard --
 * with the shared 64-byte `out` buffer instead, a mutant that drops only
 * this guard would still be caught by the buffer-too-small check alone,
 * which would not actually prove this guard exists. 17 is not an arbitrary
 * cap: messages.md's own count field is one byte, and this component's own
 * flush rule never opens an 18th slot (see reads_batch.h's
 * READS_BATCH_MAX_READS). */
static void test_reads_refuses_a_count_above_seventeen(void)
{
    station_read_t reads[18];
    memset(reads, 0, sizeof(reads));
    const station_reads_t batch = {.count = 18, .clock_trusted = true, .reads = reads};
    uint8_t big[200];
    TEST_ASSERT_EQUAL_size_t(0, station_encode_reads(&batch, big, sizeof(big)));
}

/* Kill: removing the out_cap check makes this write past `tiny`'s bounds
 * instead of refusing -- confirmed live as a clean SIGSEGV, the same
 * unambiguous kill test_fault_refuses_a_nonzero_detail_length_with_no_
 * detail_pointer above already relies on, and the same "0 means it does
 * not fit" contract every encoder in this file already uses. */
static void test_reads_refuses_a_buffer_that_does_not_fit(void)
{
    const station_read_t reads[] = {
        {.tag = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07}, .epoch = 1735000000},
    };
    const station_reads_t batch = {.count = 1, .clock_trusted = true, .reads = reads};
    uint8_t tiny[sizeof(READS_SINGLE) - 1];
    TEST_ASSERT_EQUAL_size_t(0, station_encode_reads(&batch, tiny, sizeof(tiny)));
}

/* A full 17-read batch -- the count-based flush trigger -- must still fit
 * messages.md's own 200-byte payload_len ceiling: 2 + 17*11 = 189. This is
 * the arithmetic that makes 17 (not some rounder number) the right cap;
 * proven here rather than only asserted in a comment. */
static void test_reads_full_seventeen_read_batch_fits_the_200_byte_frame_limit(void)
{
    station_read_t reads[STATION_READS_MAX_COUNT];
    for (uint8_t i = 0; i < STATION_READS_MAX_COUNT; i++) {
        memset(reads[i].tag, i, STATION_TAG_BYTES);
        reads[i].epoch = 1735000000u + i;
    }
    const station_reads_t batch = {
        .count = STATION_READS_MAX_COUNT, .clock_trusted = true, .reads = reads,
    };
    /* The shared `out` buffer above (64 bytes) is sized for every other
     * payload in this file, none of which come close to 189 bytes -- a full
     * READS batch is the one payload here that needs its own, larger
     * buffer. */
    uint8_t big[STATION_READS_MAX_PAYLOAD_BYTES];
    size_t len = station_encode_reads(&batch, big, sizeof(big));
    TEST_ASSERT_EQUAL_size_t(STATION_READS_MAX_PAYLOAD_BYTES, len);
    TEST_ASSERT_TRUE(len <= 200);
    TEST_ASSERT_EQUAL_UINT8(STATION_READS_MAX_COUNT, big[0]);
}

/* ---- Node state: idle / armed / fired, and the fire gate ---------------- */

static void test_node_state_starts_idle_and_not_armed(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

static void test_arm_then_disarm_returns_to_idle(void)
{
    station_node_state_t st;
    station_node_state_init(&st);

    station_node_state_arm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_ARMED, st.state);
    TEST_ASSERT_TRUE(station_node_state_is_armed(&st));

    station_node_state_disarm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

static void test_disarm_while_idle_is_a_harmless_no_op(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_disarm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
}

static void test_arm_is_idempotent(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_arm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_ARMED, st.state);
}

static void test_mark_fired_leaves_the_trap_not_armed(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);

    station_node_state_mark_fired(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

static void test_a_fired_trap_cannot_be_re_armed_remotely(void)
{
    /* messages.md open question #3 is now answered: a fired trap always
     * needs a person at the trap, never a command. station_node_state_reset()
     * below is that person's action; a command to arm a fired trap must
     * still never make it fireable again on its own. */
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fired(&st);

    station_node_state_arm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

static void test_disarm_does_not_touch_a_fired_trap(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fired(&st);

    station_node_state_disarm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);
}

/* ---- Physical reset: the person-at-the-trap action, FIRED -> IDLE only -- */

static void test_reset_returns_a_fired_trap_to_idle(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fired(&st);

    station_node_state_reset(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

static void test_reset_while_idle_is_a_harmless_no_op(void)
{
    station_node_state_t st;
    station_node_state_init(&st);

    station_node_state_reset(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
}

/* The safety-critical case: a button pressed by accident (someone leaning
 * on it, a false trigger while servicing the trap) while the trap is
 * legitimately ARMED must never disarm it. Silently disarming a live trap
 * because of a stray press is a worse bug than the one this button fixes --
 * see station_node_state_reset()'s doc comment for the full reasoning. */
static void test_reset_while_armed_does_not_disarm_the_trap(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);

    station_node_state_reset(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_ARMED, st.state);
    TEST_ASSERT_TRUE(station_node_state_is_armed(&st));
}

/* ---- Mirroring a physical re-arm: a report, not a command ---------------
 * apply_release_state() (apps/reader/main.c) is the release's RELEASE_STATE
 * mirrored into this node's own state -- not a downlink command -- so it
 * must not run into station_node_state_arm()'s command guard. This is the
 * bench bug: a trap physically re-armed after firing stayed stuck reporting
 * `fired` forever. */

/* RED, before station_node_state_mark_armed() existed: this referenced a
 * function this file had not declared or implemented yet, so the suite
 * failed to link -- "undefined reference to station_node_state_mark_armed"
 * -- for exactly the stated reason: the mirror had no report-only path yet.
 *
 * Kill: implementing station_node_state_mark_armed() by calling
 * station_node_state_arm() internally -- i.e. routing the mirror back
 * through the command guard, the actual bug this fix closes -- brings that
 * guard back for a caller that must never have it: this assertion then
 * fails (FIRED/2 instead of ARMED/1), reproducing the bench measurement
 * exactly. Confirmed live by temporarily doing exactly that substitution. */
static void test_mark_armed_reaches_armed_from_a_fired_trap(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fired(&st);

    station_node_state_mark_armed(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_ARMED, st.state);
    TEST_ASSERT_TRUE(station_node_state_is_armed(&st));
}

/* Same physical evidence, the other escape hatch station_node_state_arm()
 * guards against: a release reporting ARMED after a FAULT is exactly as
 * authoritative as after FIRED -- see station_node_state_mark_armed()'s own
 * doc comment for why both get the unconditional report treatment that
 * arm()'s guard denies them from the command side.
 *
 * Kill: the same call-arm()-internally substitution above also fails this
 * one (FAULT/3 instead of ARMED/1) -- confirmed live. */
static void test_mark_armed_reaches_armed_from_a_faulted_trap(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_mark_fault(&st);

    station_node_state_mark_armed(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_ARMED, st.state);
    TEST_ASSERT_TRUE(station_node_state_is_armed(&st));
}

/* Kill: a mark_armed() that forgets to write st->state at all makes this
 * fail (0 instead of 1) -- confirmed live. */
static void test_mark_armed_reaches_armed_from_idle(void)
{
    station_node_state_t st;
    station_node_state_init(&st);

    station_node_state_mark_armed(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_ARMED, st.state);
    TEST_ASSERT_TRUE(station_node_state_is_armed(&st));
}

/* The command door this fix must NOT widen: station_node_state_arm() keeps
 * refusing FIRED exactly as before -- mark_armed() is a second, separate
 * function, not a relaxed guard on this one. Same assertions as the
 * existing test_a_fired_trap_cannot_be_re_armed_remotely above; repeated
 * here, next to mark_armed()'s own tests, so a future reader sees both
 * doors' behavior side by side without hunting for the other one.
 *
 * Kill: merging mark_armed() into arm() (deleting the guard, or calling
 * arm() from the mirror instead of adding a new function) makes this fail
 * (ARMED/1 instead of FIRED/2) -- confirmed live. */
static void test_arm_still_refuses_a_fired_trap_after_mark_armed_exists(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fired(&st);

    station_node_state_arm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FIRED, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

/* ---- FAULT: the node-state side, mirroring FIRED's own escape hatch ------
 * design.md's device-1 state diagram (docs/design.md section 3.6) puts
 * `Fault` at the same standing as `Fired`: reached from ARMED or IDLE,
 * cleared only by a person ("Fault --> Idle: cleared"), and -- unlike a
 * plain DISARM -- not something a remote command talks a trap out of
 * either. These tests pin that FAULT behaves exactly like FIRED already
 * does in this file, for the same reason. */

/* Kill: a mark_fault() that forgets to write st->state at all makes this
 * fail (0 instead of 3) -- confirmed live; the same mutant also kills
 * test_mark_fault_reaches_fault_from_armed and every FAULT test below it,
 * since they all depend on mark_fault() actually doing something. */
static void test_mark_fault_reaches_fault_from_idle(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_mark_fault(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FAULT, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

static void test_mark_fault_reaches_fault_from_armed(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fault(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FAULT, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

/* Kill: dropping arm()'s FAULT exclusion (leaving only the FIRED one) makes
 * this fail (1 instead of 3) -- confirmed live. */
static void test_a_faulted_trap_cannot_be_re_armed_remotely(void)
{
    /* Same reasoning as test_a_fired_trap_cannot_be_re_armed_remotely:
     * arming blind over an unchecked mechanical fault is how a stalled
     * servo nobody looked at becomes a trap that silently never fires
     * again -- exactly the failure class this whole fix exists to close. */
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fault(&st);

    station_node_state_arm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FAULT, st.state);
    TEST_ASSERT_FALSE(station_node_state_is_armed(&st));
}

/* Kill: widening disarm()'s guard to "anything not already IDLE" (instead
 * of "only ARMED") makes this fail (0 instead of 3) -- confirmed live, and
 * the same mutant also kills the existing
 * test_disarm_does_not_touch_a_fired_trap above. */
static void test_disarm_does_not_touch_a_faulted_trap(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fault(&st);

    station_node_state_disarm(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_FAULT, st.state);
}

/* Kill: dropping reset()'s FAULT clause (leaving only FIRED) makes this
 * fail (3 instead of 0) -- confirmed live. */
static void test_reset_returns_a_faulted_trap_to_idle(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    station_node_state_mark_fault(&st);

    station_node_state_reset(&st);
    TEST_ASSERT_EQUAL_UINT8(STATION_STATE_IDLE, st.state);
}

/* ---- station_should_attempt_fire: the fire gate, pulled out of
 * apps/reader/main.c's tag-read loop so it can be host-tested -----------
 *
 * messages.md's reliability section: "if the link is down, an armed trap
 * stays armed and keeps working." The Wi-Fi/TCP station link this project
 * added alongside this function is exactly the kind of thing a later change
 * might be tempted to gate firing on -- these tests exist to catch that. */

/* Kill: an implementation that ANDs in some notion of "the station link is
 * connected" -- easy to imagine adding once a Wi-Fi link exists to babysit
 * -- makes this false instead of true, since nothing about a station link
 * is constructed anywhere in this test. */
static void test_armed_and_matched_fires_with_no_station_link_state_involved(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    TEST_ASSERT_TRUE(station_should_attempt_fire(&st, true));
}

/* Kill: an implementation that drops the armed check entirely (returns
 * target_match unchanged) makes this true instead of false -- confirmed
 * live. is_armed() is what gates the fire path (this file's own header
 * comment); this wrapper must not lose that gate. */
static void test_not_armed_never_fires_even_with_a_target_match(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    TEST_ASSERT_FALSE(station_should_attempt_fire(&st, true));
}

/* Kill: an implementation that drops the target_match check entirely
 * (returns is_armed() unchanged) makes this true instead of false --
 * confirmed live. An armed trap must still only fire at its own targets. */
static void test_armed_but_no_target_match_does_not_fire(void)
{
    station_node_state_t st;
    station_node_state_init(&st);
    station_node_state_arm(&st);
    TEST_ASSERT_FALSE(station_should_attempt_fire(&st, false));
}

/* ---- msg_id sequence ----------------------------------------------------- */

static void test_msg_id_sequence_starts_at_one_and_increments(void)
{
    station_msg_id_seq_t seq;
    station_msg_id_seq_init(&seq);
    TEST_ASSERT_EQUAL_UINT16(1, station_msg_id_seq_next(&seq));
    TEST_ASSERT_EQUAL_UINT16(2, station_msg_id_seq_next(&seq));
    TEST_ASSERT_EQUAL_UINT16(3, station_msg_id_seq_next(&seq));
}

static void test_msg_id_sequence_wraps_like_any_uint16(void)
{
    station_msg_id_seq_t seq;
    station_msg_id_seq_init(&seq);
    seq.next_id = 0xFFFF;
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, station_msg_id_seq_next(&seq));
    TEST_ASSERT_EQUAL_UINT16(0x0000, station_msg_id_seq_next(&seq));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_heartbeat_matches_the_stations_decoder_field_by_field);
    RUN_TEST(test_heartbeat_at_boot_reports_no_battery_and_no_clock);
    RUN_TEST(test_heartbeat_while_armed_still_reports_no_battery_and_no_clock);
    RUN_TEST(test_heartbeat_refuses_a_buffer_that_does_not_fit);
    RUN_TEST(test_captured_matches_the_stations_decoder_field_by_field);
    RUN_TEST(test_captured_refuses_a_buffer_that_does_not_fit);
    RUN_TEST(test_reads_encodes_a_single_trusted_read);
    RUN_TEST(test_reads_encodes_multiple_reads_each_keeping_its_own_tag_and_epoch);
    RUN_TEST(test_reads_untrusted_batch_keeps_the_epoch_and_marks_trust_zero);
    RUN_TEST(test_reads_refuses_an_empty_batch);
    RUN_TEST(test_reads_refuses_a_count_above_seventeen);
    RUN_TEST(test_reads_refuses_a_buffer_that_does_not_fit);
    RUN_TEST(test_reads_full_seventeen_read_batch_fits_the_200_byte_frame_limit);
    RUN_TEST(test_fault_encodes_code_then_detail_in_order);
    RUN_TEST(test_fault_encodes_with_no_detail_at_all);
    RUN_TEST(test_fault_refuses_a_buffer_that_does_not_fit);
    RUN_TEST(test_fault_refuses_a_nonzero_detail_length_with_no_detail_pointer);
    RUN_TEST(test_arm_decodes_expires_zero_as_until_disarmed);
    RUN_TEST(test_arm_decodes_a_real_expiry_matching_the_stations_own_encoder);
    RUN_TEST(test_arm_rejects_a_payload_that_is_not_exactly_four_bytes);
    RUN_TEST(test_disarm_accepts_the_stations_own_empty_payload);
    RUN_TEST(test_disarm_rejects_a_payload_that_should_not_exist);
    RUN_TEST(test_set_targets_decodes_a_real_single_part_list);
    RUN_TEST(test_set_targets_decodes_a_deliberately_empty_list);
    RUN_TEST(test_set_targets_rejects_a_length_that_does_not_match_the_declared_count);
    RUN_TEST(test_set_targets_rejects_a_payload_shorter_than_its_own_header);
    RUN_TEST(test_time_sync_decodes_epoch_zero);
    RUN_TEST(test_time_sync_decodes_a_real_epoch_matching_the_stations_own_encoder);
    RUN_TEST(test_time_sync_rejects_a_payload_that_is_not_exactly_four_bytes);
    RUN_TEST(test_node_state_starts_idle_and_not_armed);
    RUN_TEST(test_arm_then_disarm_returns_to_idle);
    RUN_TEST(test_disarm_while_idle_is_a_harmless_no_op);
    RUN_TEST(test_arm_is_idempotent);
    RUN_TEST(test_mark_fired_leaves_the_trap_not_armed);
    RUN_TEST(test_a_fired_trap_cannot_be_re_armed_remotely);
    RUN_TEST(test_disarm_does_not_touch_a_fired_trap);
    RUN_TEST(test_mark_armed_reaches_armed_from_a_fired_trap);
    RUN_TEST(test_mark_armed_reaches_armed_from_a_faulted_trap);
    RUN_TEST(test_mark_armed_reaches_armed_from_idle);
    RUN_TEST(test_arm_still_refuses_a_fired_trap_after_mark_armed_exists);
    RUN_TEST(test_reset_returns_a_fired_trap_to_idle);
    RUN_TEST(test_reset_while_idle_is_a_harmless_no_op);
    RUN_TEST(test_reset_while_armed_does_not_disarm_the_trap);
    RUN_TEST(test_mark_fault_reaches_fault_from_idle);
    RUN_TEST(test_mark_fault_reaches_fault_from_armed);
    RUN_TEST(test_a_faulted_trap_cannot_be_re_armed_remotely);
    RUN_TEST(test_disarm_does_not_touch_a_faulted_trap);
    RUN_TEST(test_reset_returns_a_faulted_trap_to_idle);
    RUN_TEST(test_armed_and_matched_fires_with_no_station_link_state_involved);
    RUN_TEST(test_not_armed_never_fires_even_with_a_target_match);
    RUN_TEST(test_armed_but_no_target_match_does_not_fire);
    RUN_TEST(test_msg_id_sequence_starts_at_one_and_increments);
    RUN_TEST(test_msg_id_sequence_wraps_like_any_uint16);
    return UNITY_END();
}
