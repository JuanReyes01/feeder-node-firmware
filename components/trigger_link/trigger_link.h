/* The trigger link: ESP-NOW between a reader and its paired release.
 *
 * One hop, metres apart, milliseconds. It never routes through the station and
 * never relays. See docs/protocol/messages.md.
 *
 * Received frames are queued rather than handled in the radio callback, so the
 * application decides when to act and the callback stays short.
 *
 * One radio, one channel, both devices on it. ESP-NOW's own peer channel
 * field (esp_now_peer_info_t::channel) is left at 0 in trigger_link_send()
 * below -- "use the current channel" -- so both boards ride whatever
 * channel their Wi-Fi radio is presently on: Espressif's own esp_now.h
 * comment ("If the value is 0, use the current channel which station or
 * softap is on") and the ESP-IDF Wi-Fi driver overview's "Home Channel"
 * section agree there is no per-peer channel to configure independently of
 * the radio's one, whole-device setting. TRIGGER_LINK_CHANNEL below is this
 * project's explicit answer to "which channel is that, then": every board
 * that never joins a Wi-Fi access point (apps/release always; apps/reader
 * in its default USB-serial build) pins its radio here at boot, rather than
 * leaving it to whatever the driver's own hardware default happens to be.
 *
 * A reader built with STATION_LINK_WIFI associates with a real access
 * point to reach the station, and once associated, the AP's channel wins:
 * the Wi-Fi driver's own "Home Channel" rule states plainly that an
 * associated station's channel has priority over anything set here before
 * association. That reader can no longer promise to stay on
 * TRIGGER_LINK_CHANNEL -- only the access point's own configuration can
 * keep it there. See apps/reader/main.c's own Wi-Fi event handler
 * (STATION_FAULT_TRIGGER_LINK_CHANNEL_MISMATCH) for how a reader detects
 * losing that channel, and this project's own deployment note: **the
 * access point serving a Wi-Fi-linked reader must have its channel fixed to
 * TRIGGER_LINK_CHANNEL, with auto-channel-selection turned off** -- an AP
 * free to pick or change its own channel can silently strand the trigger
 * link on a release board that has no way to follow it.
 */
#ifndef TRIGGER_LINK_H
#define TRIGGER_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "link_frame.h"

/* The ESP-NOW channel every board on this network shares.
 *
 * **This is the one place it is set.** Do not override it per environment and
 * do not pass it in PLATFORMIO_BUILD_FLAGS: that variable does not reliably
 * invalidate PlatformIO's build cache, so a rebuild can silently keep objects
 * compiled with a previous value.
 *
 * Why that matters more here than it looks. The channel is a contract between
 * separate binaries, and **no board can detect that another disagrees**: a
 * radio hears only its own channel, so two boards compiled with different
 * numbers each verify themselves against themselves and both conclude they
 * are correct. The runtime check in apps/reader/main.c compares against *this
 * same compiled constant* -- it catches an access point dragging the channel
 * away, never a sibling built differently. Measured on the bench 2026-09-27:
 * a reader and a gateway, both alive, both logging normally, both reporting
 * healthy, and completely deaf to each other.
 *
 * So the defence is not vigilance, it is having one number. Change it here
 * and every board changes with it. 6 was chosen because the site's 2.4 GHz
 * access point sits there; with no AP in the path any free channel works, and
 * 11 was clear of every network visible at the site. */
#ifndef TRIGGER_LINK_CHANNEL
#define TRIGGER_LINK_CHANNEL 6
#endif

#define TRIGGER_LINK_MAC_BYTES 6

typedef struct {
    uint8_t  peer[TRIGGER_LINK_MAC_BYTES];
    uint8_t  raw[LINK_FRAME_MAX];
    uint8_t  len;
    int64_t  received_us;
    int8_t   rssi; /* dBm of this frame, 0 when the driver did not say */
} trigger_link_rx_t;

/* before_wifi_init, if not NULL, runs after esp_netif_init()/
 * esp_event_loop_create_default() but before esp_wifi_init() -- the exact
 * window ESP-IDF's own Wi-Fi station example (examples/wifi/getting_started/
 * station) calls esp_netif_create_default_wifi_sta() in, and the only
 * window that works: esp_wifi_start() (called later in this same function)
 * fires WIFI_EVENT_STA_START exactly once, and esp_netif_create_default_wifi_sta()'s
 * own default handler for that event (wifi_default_action_sta_start(), in
 * ESP-IDF's wifi_default.c) is what actually brings the lwIP side of the
 * netif up (esp_netif_start() -> esp_netif_lwip_add(), and the sanity check
 * in esp_netif_config_sanity_check() that would otherwise catch a
 * misconfigured one loudly, at boot, instead of on the first received
 * packet). Register that handler AFTER the one-shot event that would have
 * triggered it has already fired, and it never runs at all -- exactly the
 * bug this parameter exists to make impossible to reintroduce by accident.
 *
 * Pass NULL for anything that only ever needs ESP-NOW (apps/release,
 * always; the default USB-serial apps/reader build): trigger_link itself
 * has no opinion on IP and stays transport-agnostic either way. A reader
 * built with STATION_LINK_WIFI passes a hook that calls
 * esp_netif_create_default_wifi_sta() here. */
esp_err_t trigger_link_init(uint16_t node_id, void (*before_wifi_init)(void));

/* Our own MAC, which is what the other device pairs with. */
void trigger_link_own_mac(uint8_t out[TRIGGER_LINK_MAC_BYTES]);

/* Sends to a peer, adding it to the ESP-NOW peer list on first use. Pass the
 * broadcast address to reach an unpaired device. */
esp_err_t trigger_link_send(const uint8_t peer[TRIGGER_LINK_MAC_BYTES],
                            uint8_t msg_type, const uint8_t *payload, uint8_t len);

/* Waits up to timeout_ms for a frame. Returns false on timeout. */
bool trigger_link_receive(trigger_link_rx_t *out, uint32_t timeout_ms);

/* Same as trigger_link_send(), with the link header's node_id and hops given
 * by the caller instead of this board's own: what a relay uses to pass on
 * another trap's frame as that trap's (link_frame.h, LINK_MSG_RELAY_PRESENT). */
esp_err_t trigger_link_forward(const uint8_t peer[TRIGGER_LINK_MAC_BYTES], uint8_t msg_type,
                               uint16_t node_id, uint8_t hops, const uint8_t *payload,
                               uint8_t len);

/* Delivery to one peer, from ESP-NOW's own MAC-layer acknowledgement: every
 * unicast to the watched peer that is not acknowledged adds one, every one
 * that is resets to 0. A run of failures is a lost link long before any
 * keepalive timeout says so. NULL stops watching. */
void trigger_link_watch(const uint8_t peer[TRIGGER_LINK_MAC_BYTES]);
uint8_t trigger_link_watch_failures(void);

extern const uint8_t TRIGGER_LINK_BROADCAST[TRIGGER_LINK_MAC_BYTES];

#endif /* TRIGGER_LINK_H */
