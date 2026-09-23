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

    /* Never block inside the radio callback: a full queue drops the frame and
     * the sender's retry covers it. */
    xQueueSend(rx_queue, &rx, 0);
}

esp_err_t trigger_link_init(uint16_t node_id)
{
    own_node_id = node_id;

    rx_queue = xQueueCreate(8, sizeof(trigger_link_rx_t));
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

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_receive));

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
    info.channel = 0; /* whatever channel we are already on */
    info.ifidx = WIFI_IF_STA;
    info.encrypt = false; /* pairing and encryption come next in P1 */

    return esp_now_add_peer(&info);
}

esp_err_t trigger_link_send(const uint8_t peer[TRIGGER_LINK_MAC_BYTES],
                            uint8_t msg_type, const uint8_t *payload, uint8_t len)
{
    esp_err_t err = ensure_peer(peer);
    if (err != ESP_OK) {
        return err;
    }

    const link_frame_t frame = {
        .msg_type = msg_type,
        .node_id = own_node_id,
        .msg_id = next_msg_id++,
        .flags = LINK_FLAG_ACK_REQUIRED,
        .hops = 0,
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
