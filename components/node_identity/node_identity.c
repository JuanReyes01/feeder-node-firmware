#include "node_identity.h"

bool node_identity_is_usable(uint16_t id)
{
    return id >= NODE_IDENTITY_FIRST && id <= NODE_IDENTITY_LAST;
}

uint16_t node_identity_from_mac(const uint8_t mac[NODE_IDENTITY_MAC_BYTES])
{
    uint16_t id = (uint16_t)(((uint16_t)mac[4] << 8) | mac[5]);
    if (node_identity_is_usable(id)) {
        return id;
    }
    id = (uint16_t)(((uint16_t)mac[3] << 8) | mac[5]);
    if (node_identity_is_usable(id)) {
        return id;
    }
    return (uint16_t)(0x1000 | mac[5]);
}
