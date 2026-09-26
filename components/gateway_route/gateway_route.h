/* Gateway route table: which trap (node_id) is reachable at which ESP-NOW
 * MAC address, learned purely from the station-uplink traffic the gateway
 * itself relays.
 *
 * Why this exists: the gateway is 1:N on the radio (every trap's reader
 * talks to it over ESP-NOW) but 1:1 on the wire (one USB-serial port, one
 * `feeder-station --transport serial` process on the other end) -- see
 * apps/gateway/main.c's own header comment for the full shape. An inbound
 * frame carries its own trap's identity for free, in the sender's MAC; an
 * OUTBOUND one (a COBS block the station wrote, decoded back into a
 * link_frame_t) only carries a `node_id`, and turning that into "which MAC
 * do I send this to" is this component's entire job. Nothing here touches
 * ESP-NOW, UART or COBS -- plain C, no malloc, caller-owned, host-tested,
 * the same house shape as components/reads_batch, peer_liveness and
 * target_list.
 *
 * ---- Learning: last writer wins, and says so -------------------------------
 *
 * `gateway_route_learn()` is called once per inbound station-uplink frame,
 * with whatever `node_id` that frame's own header carries and the MAC the
 * radio actually received it from. Two situations look byte-for-byte
 * identical to this table and are answered the same way, because there is
 * no way to tell them apart from here:
 *
 *   - A trap's board was physically replaced (new MAC, same configured
 *     `node_id`) -- the honest, wanted case. Station traffic must keep
 *     reaching this trap under its same identity, at its new address.
 *   - Two live boards are misconfigured with the same `node_id` -- a real
 *     defect, but one no bridge can see from here: this component only ever
 *     observes "whoever spoke to me most recently under this node_id".
 *
 * Both land as `GATEWAY_ROUTE_LEARNED_REPLACED`: the mapping moves to the
 * new MAC (a trap that is provably alive, right now, must stay reachable --
 * refusing to move the mapping would silently strand the *replacement*
 * board instead), and the caller is told this happened so it can log it --
 * a `node_id` that keeps flipping MAC on every other HEARTBEAT is exactly
 * the signature of the collision case, and the honest answer to "which
 * board is real" is "read the log", not "the table quietly picks one and
 * never says so". Rejecting the update instead (first-writer-wins) was
 * considered and is worse: it would strand the *replacement* board, which
 * is the common, correct case, in order to guard against the rare,
 * misconfigured one -- exactly backwards.
 *
 * ---- Capacity: fail loudly, evict nothing -----------------------------------
 *
 * `GATEWAY_ROUTE_MAX_TRAPS` is this table's hard ceiling. A NEW node_id that
 * arrives with every slot already taken is refused
 * (`GATEWAY_ROUTE_TABLE_FULL`) -- nothing is evicted to make room, so no
 * trap this table already knew about is silently forgotten to admit one it
 * has never heard from. This is the same "fail loudly, touch nothing else"
 * contract components/target_list's own `TARGET_LIST_PART_TOO_LARGE` uses
 * for the same reason: a full table is a real capacity problem the operator
 * needs to know about (more traps deployed than one gateway was built to
 * hold), not something to paper over by quietly dropping the newest one.
 * Re-learning a node_id this table ALREADY holds never fails this way, full
 * table or not -- see `test_relearning_an_existing_entry_succeeds_even_when_
 * the_table_is_otherwise_full`.
 *
 * ---- A reboot forgets everything, on purpose --------------------------------
 *
 * This table is RAM only, deliberately: unlike components/target_list's own
 * NVS persistence (which exists because a trap that cannot reach the
 * station must still report a list it genuinely holds), a gateway's route
 * table is not a fact about the world that survives a power cycle -- it is
 * a cache of "who spoke to me most recently", and every trap this gateway
 * serves already re-announces itself via its own periodic station-uplink
 * traffic (HEARTBEAT, at minimum every apps/reader/main.c
 * STATION_HEARTBEAT_PERIOD_MS). A freshly booted gateway is simply empty
 * until each trap's next uplink repopulates it -- a downlink addressed to a
 * node_id not yet relearned in that short window is refused honestly
 * (`gateway_route_resolve()`'s own `GATEWAY_ROUTE_DEST_UNKNOWN`), never
 * misrouted or invented. This is a deliberate, small, honest window, not a
 * defect this component tries to hide.
 *
 * ---- Resolving an outbound frame's destination ------------------------------
 *
 * `gateway_route_resolve()` is the one function apps/gateway/main.c's
 * outbound path actually calls; `gateway_route_lookup()` underneath it is
 * exposed separately only because it is also this table's own test seam.
 * Three, and only three, outcomes exist -- see `gateway_route_dest_kind_t`
 * below -- and the one this component exists to get right is
 * `GATEWAY_ROUTE_DEST_UNKNOWN`: an unrecognised, non-broadcast `node_id`
 * must never fall back to `GATEWAY_ROUTE_DEST_BROADCAST`. Broadcasting a
 * downlink meant for one trap would hand ARM/DISARM/SET_TARGETS/TIME_SYNC
 * to every trap on the channel, not only the intended one -- a correctness
 * bug with real consequences (SET_TARGETS is legitimately broadcast, by
 * design, via `LINK_BROADCAST_NODE_ID`; an accidental one is not the same
 * thing and this table must keep the two apart).
 */
#ifndef GATEWAY_ROUTE_H
#define GATEWAY_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

#include "link_frame.h"

#define GATEWAY_ROUTE_MAC_BYTES 6

/* R6: "at least 10 traps, and one gateway serves all of them." Headroom
 * above that floor so the honest "table is full" failure mode
 * (GATEWAY_ROUTE_TABLE_FULL below) does not bite on day-one hardware; not
 * chosen to match any other constant in this codebase. */
#define GATEWAY_ROUTE_MAX_TRAPS 16

typedef struct {
    uint16_t node_id;
    uint8_t  mac[GATEWAY_ROUTE_MAC_BYTES];
    bool     in_use;
} gateway_route_entry_t;

/* Caller-owned, no malloc: one instance, for the one gateway process that
 * ever holds it. */
typedef struct {
    gateway_route_entry_t entries[GATEWAY_ROUTE_MAX_TRAPS];
} gateway_route_t;

void gateway_route_init(gateway_route_t *rt);

typedef enum {
    /* node_id had never been learned before this call. */
    GATEWAY_ROUTE_LEARNED_NEW = 0,
    /* node_id was already mapped to exactly this mac -- nothing changed. */
    GATEWAY_ROUTE_LEARNED_SAME,
    /* node_id was already mapped, to a DIFFERENT mac, now overwritten with
     * this one. See this file's header comment: this is both the wanted
     * "board replaced" case and the unwanted "two boards, one node_id"
     * case, indistinguishable from here -- the caller should log this. */
    GATEWAY_ROUTE_LEARNED_REPLACED,
    /* node_id was new and every slot is already taken. Nothing was
     * evicted; the table is unchanged. The caller must fail loudly. */
    GATEWAY_ROUTE_TABLE_FULL,
} gateway_route_learn_result_t;

/* Called once per inbound station-uplink frame this gateway relays, with
 * that frame's own node_id and the MAC the radio actually received it
 * from. See this file's header comment for what each result means and
 * requires of the caller. */
gateway_route_learn_result_t gateway_route_learn(gateway_route_t *rt, uint16_t node_id,
                                                  const uint8_t mac[GATEWAY_ROUTE_MAC_BYTES]);

/* Raw lookup: true and *out_mac filled if node_id is currently mapped,
 * false (out_mac untouched) otherwise. Exposed mainly as this component's
 * own test seam -- apps/gateway/main.c's outbound path should call
 * gateway_route_resolve() below instead, which also owns the
 * LINK_BROADCAST_NODE_ID special case this function deliberately does
 * not. */
bool gateway_route_lookup(const gateway_route_t *rt, uint16_t node_id,
                           uint8_t out_mac[GATEWAY_ROUTE_MAC_BYTES]);

typedef enum {
    /* node_id == LINK_BROADCAST_NODE_ID: send to every trap (ESP-NOW's own
     * broadcast address) -- messages.md's own "the list is shared by the
     * whole network" case (SET_TARGETS), nothing to do with an unknown
     * mapping. *out_mac is untouched; the caller already knows the
     * broadcast address (TRIGGER_LINK_BROADCAST). */
    GATEWAY_ROUTE_DEST_BROADCAST = 0,
    /* node_id is known: *out_mac holds where to send it. */
    GATEWAY_ROUTE_DEST_UNICAST,
    /* node_id is not the broadcast address and this table has never
     * learned a MAC for it -- see this file's header comment for why the
     * caller must not fall back to broadcasting this frame, and must not
     * drop it without saying so. *out_mac is untouched. */
    GATEWAY_ROUTE_DEST_UNKNOWN,
} gateway_route_dest_kind_t;

/* Resolves an outbound (station -> trap) frame's destination. This is the
 * one function apps/gateway/main.c's downlink path should call. */
gateway_route_dest_kind_t gateway_route_resolve(const gateway_route_t *rt, uint16_t node_id,
                                                 uint8_t out_mac[GATEWAY_ROUTE_MAC_BYTES]);

#endif /* GATEWAY_ROUTE_H */
