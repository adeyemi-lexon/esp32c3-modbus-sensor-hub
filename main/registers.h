/*
 * registers.h - the hub's Modbus register map (Urban Greens RfP, section 4.1).
 *
 *   30001 Input   UINT16  status: bit0 float switch closed, bit1 DS18B20 OK
 *   30002 Input   INT16   water temperature, degC x 100
 *   30003 Input   UINT16  flow rate, L/min x 100
 *   30004 Input   UINT32  cumulative volume, L x 10, high word
 *   30005 Input           cumulative volume, low word
 *   30006 Input   UINT16  analog input 1 (pH transmitter), mV 0..5000
 *   30007 Input   UINT16  analog input 2 (EC transmitter), mV 0..5000
 *   30008 Input   UINT16  Modbus slave ID read from the DIP switch (extra, for commissioning)
 *   40001 Holding UINT16  baud rate: 0=9600 1=19200 2=38400 3=115200
 *   40002 Holding UINT16  flow K-factor, pulses/L x 10 (default 4500)
 *   40003 Holding UINT16  write 1 to reset the cumulative volume (reads 0)
 */
#ifndef REGISTERS_H
#define REGISTERS_H

#include <stdint.h>
#include "flow.h"

#define REG_INPUT_COUNT     8
#define REG_HOLDING_COUNT   3

typedef struct {
    uint8_t  float_closed;
    uint8_t  ds18b20_ok;
    int16_t  temp_c100;
    uint16_t ain1_mv;
    uint16_t ain2_mv;
    uint8_t  slave_id;
    uint16_t baud_index;        /* 0..3 */
    flow_t   flow;
    /* set by register writes, handled by the application after the reply is sent */
    uint8_t  baud_changed;
    uint8_t  settings_changed;
} hub_state_t;

extern hub_state_t g_hub;

uint32_t reg_baud_from_index(uint16_t idx);
uint8_t  reg_read_input(uint16_t addr, uint16_t *value);
uint8_t  reg_read_holding(uint16_t addr, uint16_t *value);
uint8_t  reg_write_holding(uint16_t addr, uint16_t value);

#endif
