/* settings.c - see settings.h. NVS does its own wear levelling; the application
 * only writes the volume on a step/age threshold (flow_should_save). */
#include "settings.h"
#include "nvs_flash.h"
#include "nvs.h"

#define NS "hub"

void settings_load(uint16_t *baud_index, uint16_t *kfactor_x10, uint32_t *volume_l10)
{
    *baud_index = 0;
    *kfactor_x10 = 4500;
    *volume_l10 = 0;
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK)
        return;
    nvs_get_u16(h, "baud", baud_index);
    nvs_get_u16(h, "kfac", kfactor_x10);
    nvs_get_u32(h, "vol", volume_l10);
    nvs_close(h);
    if (*baud_index > 3)
        *baud_index = 0;
    if (*kfactor_x10 == 0)
        *kfactor_x10 = 4500;
}

void settings_save_config(uint16_t baud_index, uint16_t kfactor_x10)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_u16(h, "baud", baud_index);
    nvs_set_u16(h, "kfac", kfactor_x10);
    nvs_commit(h);
    nvs_close(h);
}

void settings_save_volume(uint32_t volume_l10)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_u32(h, "vol", volume_l10);
    nvs_commit(h);
    nvs_close(h);
}
