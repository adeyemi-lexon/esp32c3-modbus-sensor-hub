/*
 * ads1115.h - ADS1115 16-bit ADC on the isolated analog side (behind an ISO1540
 * I2C isolator, powered from the B0505S isolated 5 V rail). Reads AIN0 (pH) and
 * AIN1 (EC) single-ended, +/-6.144 V range, so 0-5 V transmitters fit directly.
 */
#ifndef ADS1115_H
#define ADS1115_H

#include <stdint.h>

/* raw conversion result -> millivolts at the +/-6.144 V range (187.5 uV/LSB) */
uint16_t ads1115_raw_to_mv(int16_t raw);

#ifdef ESP_PLATFORM
#include "driver/i2c_master.h"
int ads1115_init(i2c_master_bus_handle_t bus, uint8_t addr);
int ads1115_read_mv(int channel, uint16_t *mv);   /* channel 0..3, single-shot */
#endif

#endif
