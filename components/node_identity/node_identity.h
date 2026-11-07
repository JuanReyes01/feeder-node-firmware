/* Who a trap is on the station link, taken from its own MAC.
 *
 * Every trap runs the same firmware and introduces itself: nobody assigns an
 * id when flashing, and the station names a trap after it ("Trampa 9C1E"). The
 * id is normally the MAC's last two bytes, which is also what to write on the
 * box.
 *
 * Values below NODE_IDENTITY_FIRST are kept for boards with a fixed id (the
 * gateway is 0, the two-board release is 2) and 0xFFFF is broadcast, so a MAC
 * whose last two bytes land there is folded into the usable range instead.
 *
 * Two boards can still end up with the same id (one in 65 519 per pair). The
 * gateway logs it when one id keeps switching MAC; the fix is to force one with
 * -DTRAP_NODE_ID.
 *
 * Pure C, no ESP-IDF, host-tested.
 */
#ifndef NODE_IDENTITY_H
#define NODE_IDENTITY_H

#include <stdbool.h>
#include <stdint.h>

#define NODE_IDENTITY_MAC_BYTES 6
#define NODE_IDENTITY_FIRST     0x0010
#define NODE_IDENTITY_LAST      0xFFFE

bool node_identity_is_usable(uint16_t id);

uint16_t node_identity_from_mac(const uint8_t mac[NODE_IDENTITY_MAC_BYTES]);

#endif /* NODE_IDENTITY_H */
