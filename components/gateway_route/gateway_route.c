#include "gateway_route.h"

#include <string.h>

void gateway_route_init(gateway_route_t *rt)
{
    memset(rt, 0, sizeof(*rt));
}

static gateway_route_entry_t *find_entry(gateway_route_t *rt, uint16_t node_id)
{
    for (int i = 0; i < GATEWAY_ROUTE_MAX_TRAPS; i++) {
        if (rt->entries[i].in_use && rt->entries[i].node_id == node_id) {
            return &rt->entries[i];
        }
    }
    return NULL;
}

static const gateway_route_entry_t *find_entry_const(const gateway_route_t *rt, uint16_t node_id)
{
    for (int i = 0; i < GATEWAY_ROUTE_MAX_TRAPS; i++) {
        if (rt->entries[i].in_use && rt->entries[i].node_id == node_id) {
            return &rt->entries[i];
        }
    }
    return NULL;
}

gateway_route_learn_result_t gateway_route_learn(gateway_route_t *rt, uint16_t node_id,
                                                  const uint8_t mac[GATEWAY_ROUTE_MAC_BYTES])
{
    /* Check for an existing entry FIRST, before ever consulting capacity:
     * an update to a node_id this table already holds must always succeed,
     * full table or not -- see this file's header comment on why "is the
     * table full" must never be asked before "do I already have this
     * one". */
    gateway_route_entry_t *existing = find_entry(rt, node_id);
    if (existing != NULL) {
        if (memcmp(existing->mac, mac, GATEWAY_ROUTE_MAC_BYTES) == 0) {
            return GATEWAY_ROUTE_LEARNED_SAME;
        }
        memcpy(existing->mac, mac, GATEWAY_ROUTE_MAC_BYTES);
        return GATEWAY_ROUTE_LEARNED_REPLACED;
    }

    for (int i = 0; i < GATEWAY_ROUTE_MAX_TRAPS; i++) {
        if (!rt->entries[i].in_use) {
            rt->entries[i].in_use = true;
            rt->entries[i].node_id = node_id;
            memcpy(rt->entries[i].mac, mac, GATEWAY_ROUTE_MAC_BYTES);
            return GATEWAY_ROUTE_LEARNED_NEW;
        }
    }

    /* Every slot taken and this node_id is not one of them: refuse rather
     * than evict -- see this file's header comment. */
    return GATEWAY_ROUTE_TABLE_FULL;
}

bool gateway_route_lookup(const gateway_route_t *rt, uint16_t node_id,
                           uint8_t out_mac[GATEWAY_ROUTE_MAC_BYTES])
{
    const gateway_route_entry_t *e = find_entry_const(rt, node_id);
    if (e == NULL) {
        return false;
    }
    memcpy(out_mac, e->mac, GATEWAY_ROUTE_MAC_BYTES);
    return true;
}

gateway_route_dest_kind_t gateway_route_resolve(const gateway_route_t *rt, uint16_t node_id,
                                                 uint8_t out_mac[GATEWAY_ROUTE_MAC_BYTES])
{
    if (node_id == LINK_BROADCAST_NODE_ID) {
        return GATEWAY_ROUTE_DEST_BROADCAST;
    }
    if (gateway_route_lookup(rt, node_id, out_mac)) {
        return GATEWAY_ROUTE_DEST_UNICAST;
    }
    /* Never falls back to DEST_BROADCAST here -- see this file's header
     * comment on why an unmapped, non-broadcast node_id must be reported,
     * not sprayed at every trap. */
    return GATEWAY_ROUTE_DEST_UNKNOWN;
}
