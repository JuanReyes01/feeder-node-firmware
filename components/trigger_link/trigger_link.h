/* The trigger link: ESP-NOW between a reader and its paired release.
 *
 * One hop, metres apart, milliseconds. It never routes through the station and
 * never relays. See docs/protocol/messages.md.
 *
 * Received frames are queued rather than handled in the radio callback, so the
 * application decides when to act and the callback stays short.
 */
#ifndef TRIGGER_LINK_H
#define TRIGGER_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "link_frame.h"

#define TRIGGER_LINK_MAC_BYTES 6

typedef struct {
    uint8_t  peer[TRIGGER_LINK_MAC_BYTES];
    uint8_t  raw[LINK_FRAME_MAX];
    uint8_t  len;
    int64_t  received_us;
} trigger_link_rx_t;

esp_err_t trigger_link_init(uint16_t node_id);

/* Our own MAC, which is what the other device pairs with. */
void trigger_link_own_mac(uint8_t out[TRIGGER_LINK_MAC_BYTES]);

/* Sends to a peer, adding it to the ESP-NOW peer list on first use. Pass the
 * broadcast address to reach an unpaired device. */
esp_err_t trigger_link_send(const uint8_t peer[TRIGGER_LINK_MAC_BYTES],
                            uint8_t msg_type, const uint8_t *payload, uint8_t len);

/* Waits up to timeout_ms for a frame. Returns false on timeout. */
bool trigger_link_receive(trigger_link_rx_t *out, uint32_t timeout_ms);

extern const uint8_t TRIGGER_LINK_BROADCAST[TRIGGER_LINK_MAC_BYTES];

#endif /* TRIGGER_LINK_H */
