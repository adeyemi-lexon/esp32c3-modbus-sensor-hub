/*
 * modbus_rtu.h - minimal Modbus RTU slave (FC03, FC04, FC06, FC16).
 * Portable C, no ESP-IDF dependency: the same code runs in the host unit tests.
 * Register numbers are 0-based PDU addresses (30001 -> input 0, 40001 -> holding 0).
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdint.h>
#include <stddef.h>

#define MB_FRAME_MAX        256
#define MB_MAX_READ_REGS    125
#define MB_MAX_WRITE_REGS   123

enum {
    MB_EX_NONE            = 0x00,
    MB_EX_ILLEGAL_FUNC    = 0x01,
    MB_EX_ILLEGAL_ADDR    = 0x02,
    MB_EX_ILLEGAL_VALUE   = 0x03,
    MB_EX_DEVICE_FAILURE  = 0x04,
};

typedef struct {
    /* each returns MB_EX_NONE or an exception code */
    uint8_t (*read_input)(uint16_t addr, uint16_t *value);
    uint8_t (*read_holding)(uint16_t addr, uint16_t *value);
    uint8_t (*write_holding)(uint16_t addr, uint16_t value);
} mb_handlers_t;

uint16_t mb_crc16(const uint8_t *data, size_t len);

/* Handle one received frame (address, PDU, CRC). Returns the response length
 * written to resp (CRC included), or 0 when no response must be sent
 * (bad CRC, other slave address, broadcast). */
size_t mb_handle(uint8_t slave_id, const uint8_t *req, size_t len,
                 uint8_t *resp, size_t cap, const mb_handlers_t *h);

/* Silent interval between frames (3.5 characters, 1.75 ms above 19200 bps). */
uint32_t mb_t35_us(uint32_t baud);

#endif
