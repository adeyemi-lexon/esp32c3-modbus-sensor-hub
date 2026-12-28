/* settings.h - baud rate, K-factor and cumulative volume kept in NVS flash */
#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdint.h>

void settings_load(uint16_t *baud_index, uint16_t *kfactor_x10, uint32_t *volume_l10);
void settings_save_config(uint16_t baud_index, uint16_t kfactor_x10);
void settings_save_volume(uint32_t volume_l10);

#endif
