#include "trap_calibration.h"

#include <stdint.h>

#include "nvs.h"
#include "trap_cycle.h"

#define CALIBRATION_NAMESPACE "trapcal"
#define KEY_RELEASED          "released"
#define KEY_ARMED             "armed"

bool trap_calibration_load(int *released, int *armed)
{
    nvs_handle_t handle;
    if (nvs_open(CALIBRATION_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }

    int32_t stored_released = 0;
    int32_t stored_armed = 0;
    esp_err_t released_err = nvs_get_i32(handle, KEY_RELEASED, &stored_released);
    esp_err_t armed_err = nvs_get_i32(handle, KEY_ARMED, &stored_armed);
    nvs_close(handle);

    if (released_err != ESP_OK || armed_err != ESP_OK ||
        !trap_cycle_geometry_valid((int)stored_released, (int)stored_armed)) {
        return false;
    }
    *released = (int)stored_released;
    *armed = (int)stored_armed;
    return true;
}

esp_err_t trap_calibration_save(int released, int armed)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(CALIBRATION_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_i32(handle, KEY_RELEASED, (int32_t)released);
    if (err == ESP_OK) {
        err = nvs_set_i32(handle, KEY_ARMED, (int32_t)armed);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_open(TRAP_STATE_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_erase_all(handle);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}
