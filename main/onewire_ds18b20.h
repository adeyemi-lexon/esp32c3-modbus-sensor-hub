/*
 * onewire_ds18b20.h - single DS18B20 on a 1-Wire bus (bit-banged, open drain,
 * 4.7k pull-up on the board). Conversion is started, then read ~750 ms later,
 * so the main loop never blocks for the conversion time.
 */
#ifndef ONEWIRE_DS18B20_H
#define ONEWIRE_DS18B20_H

#include <stdint.h>

/* portable helpers (also used by the host tests) */
uint8_t ds18b20_crc8(const uint8_t *data, int len);
/* scratchpad (9 bytes) -> degC x 100; returns 0 on success, -1 on CRC/range error */
int     ds18b20_decode(const uint8_t scratch[9], int16_t *temp_c100);

#ifdef ESP_PLATFORM
int ds18b20_init(int gpio);             /* 0 = sensor present */
int ds18b20_start_conversion(void);     /* 0 = ok */
int ds18b20_read(int16_t *temp_c100);   /* 0 = ok */
#endif

#endif
