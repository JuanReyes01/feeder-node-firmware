#include "trigger_link.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "nvs_flash.h"

static const char *TAG = "link";

const uint8_t TRIGGER_LINK_BROADCAST[TRIGGER_LINK_MAC_BYTES] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static QueueHandle_t rx_queue;
static uint16_t own_node_id;
static uint16_t next_msg_id = 1;

static void on_receive(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len <= 0 || len > LINK_FRAME_MAX) {
        return;
    }

    trigger_link_rx_t rx;
    memcpy(rx.peer, info->src_addr, TRIGGER_LINK_MAC_BYTES);
    memcpy(rx.raw, data, (size_t)len);
    rx.len = (uint8_t)len;
    rx.received_us = esp_timer_get_time();
    rx.rssi = (info->rx_ctrl != NULL) ? (int8_t)info->rx_ctrl->rssi : 0;

    /* Never block inside the radio callback: a full queue drops the frame and
     * the sender's retry covers it. */
    xQueueSend(rx_queue, &rx, 0);
}

/* The watched peer (trigger_link_watch()). Written by the caller's task,
 * read in the Wi-Fi task's send callback; a stale read costs one count. */
static uint8_t watched_peer[TRIGGER_LINK_MAC_BYTES];
static volatile bool watching;
static volatile uint8_t watched_failures;

static void on_sent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    if (!watching || tx_info == NULL || tx_info->des_addr == NULL ||
        memcmp(tx_info->des_addr, watched_peer, TRIGGER_LINK_MAC_BYTES) != 0) {
        return;
    }
    if (status == ESP_NOW_SEND_SUCCESS) {
        watched_failures = 0;
    } else if (watched_failures < UINT8_MAX) {
        watched_failures++;
    }
}

void trigger_link_watch(const uint8_t peer[TRIGGER_LINK_MAC_BYTES])
{
    watching = false;
    watched_failures = 0;
    if (peer != NULL) {
        memcpy(watched_peer, peer, TRIGGER_LINK_MAC_BYTES);
        watching = true;
    }
}

uint8_t trigger_link_watch_failures(void)
{
    return watched_failures;
}

esp_err_t trigger_link_init(uint16_t node_id, void (*before_wifi_init)(void))
{
    own_node_id = node_id;

    /* Deep enough for a burst (a two-part list, a GET_TARGETS, an ACK)
     * arriving while the receiving task is busy: a frame that finds the
     * queue full is dropped without a trace. */
    rx_queue = xQueueCreate(24, sizeof(trigger_link_rx_t));
    if (rx_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* Must run here, never later: see this function's own header comment
     * (trigger_link.h) for exactly which one-shot event this window exists
     * to not miss. */
    if (before_wifi_init != NULL) {
        before_wifi_init();
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Pin the radio to TRIGGER_LINK_CHANNEL explicitly rather than trusting
     * whatever channel esp_wifi_start() happens to default to -- see this
     * header's own comment for why every board that never joins a Wi-Fi
     * access point must agree on one, named channel. A STATION_LINK_WIFI
     * reader immediately gives this up the moment it associates (the Wi-Fi
     * driver's own "Home Channel" rule hands priority to the AP), which is
     * exactly the situation apps/reader/main.c's Wi-Fi event handler exists
     * to detect. */
    ESP_ERROR_CHECK(esp_wifi_set_channel(TRIGGER_LINK_CHANNEL, WIFI_SECOND_CHAN_NONE));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_receive));
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_sent));

    uint8_t mac[TRIGGER_LINK_MAC_BYTES];
    trigger_link_own_mac(mac);
    ESP_LOGI(TAG, "node %u up, MAC %02X:%02X:%02X:%02X:%02X:%02X",
             node_id, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    return ESP_OK;
}

void trigger_link_own_mac(uint8_t out[TRIGGER_LINK_MAC_BYTES])
{
    esp_wifi_get_mac(WIFI_IF_STA, out);
}

static esp_err_t ensure_peer(const uint8_t peer[TRIGGER_LINK_MAC_BYTES])
{
    if (esp_now_is_peer_exist(peer)) {
        return ESP_OK;
    }

    esp_now_peer_info_t info = {0};
    memcpy(info.peer_addr, peer, TRIGGER_LINK_MAC_BYTES);
    /* channel = 0: esp_now_peer_info_t's own field doc -- "use the current
     * channel which station or softap is on". That is exactly the coupling
     * this project's TRIGGER_LINK_CHANNEL exists to make safe: this board's
     * "current channel" is pinned there at boot (trigger_link_init() above)
     * for any board that never joins a Wi-Fi access point, which is BOTH
     * boards in the USB-serial station-link build and always the release
     * board. A reader built with STATION_LINK_WIFI gives this up the moment
     * it associates -- its current channel becomes the AP's from that first
     * connection onward, not only from some later change -- and the release
     * has no Wi-Fi, so no way to follow it there. See trigger_link.h's own
     * header comment and apps/reader/main.c's STATION_FAULT_TRIGGER_LINK_CHANNEL_MISMATCH
     * for how that specific board detects losing this. */
    info.channel = 0;
    info.ifidx = WIFI_IF_STA;
    /* No ESP-NOW encryption: this payload is public feeder-visit data on a
     * small, private field-station network, and the project decided the
     * complexity is not worth it -- messages.md's own line claiming
     * encryption here is being corrected elsewhere; this file's actual
     * behaviour (encrypt = false) already matches that decision and is not
     * changing. */
    info.encrypt = false;

    return esp_now_add_peer(&info);
}

esp_err_t trigger_link_send(const uint8_t peer[TRIGGER_LINK_MAC_BYTES],
                            uint8_t msg_type, const uint8_t *payload, uint8_t len)
{
    return trigger_link_forward(peer, msg_type, own_node_id, 0, payload, len);
}

esp_err_t trigger_link_forward(const uint8_t peer[TRIGGER_LINK_MAC_BYTES], uint8_t msg_type,
                               uint16_t node_id, uint8_t hops, const uint8_t *payload,
                               uint8_t len)
{
    esp_err_t err = ensure_peer(peer);
    if (err != ESP_OK) {
        return err;
    }

    const link_frame_t frame = {
        .msg_type = msg_type,
        .node_id = node_id,
        .msg_id = next_msg_id++,
        .flags = LINK_FLAG_ACK_REQUIRED,
        .hops = hops,
        .payload_len = len,
        .payload = payload,
    };

    uint8_t buf[LINK_FRAME_MAX];
    size_t n = link_frame_encode(&frame, buf);
    if (n == 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    return esp_now_send(peer, buf, n);
}

bool trigger_link_receive(trigger_link_rx_t *out, uint32_t timeout_ms)
{
    return xQueueReceive(rx_queue, out, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}
