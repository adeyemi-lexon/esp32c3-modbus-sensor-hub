/* modbus_rtu.c - see modbus_rtu.h */
#include "modbus_rtu.h"

uint16_t mb_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
    }
    return crc;
}

uint32_t mb_t35_us(uint32_t baud)
{
    if (baud == 0)
        return 0;
    if (baud > 19200)
        return 1750;
    return (uint32_t)(35u * 11u * 100000u / (baud * 10u)) * 10u;   /* 3.5 x 11-bit chars */
}

static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }

static size_t finish(uint8_t *resp, size_t n)
{
    uint16_t crc = mb_crc16(resp, n);
    resp[n++] = (uint8_t)(crc & 0xFF);      /* CRC is sent low byte first */
    resp[n++] = (uint8_t)(crc >> 8);
    return n;
}

static size_t exception(uint8_t *resp, uint8_t id, uint8_t fc, uint8_t ex)
{
    resp[0] = id;
    resp[1] = (uint8_t)(fc | 0x80);
    resp[2] = ex;
    return finish(resp, 3);
}

size_t mb_handle(uint8_t slave_id, const uint8_t *req, size_t len,
                 uint8_t *resp, size_t cap, const mb_handlers_t *h)
{
    if (len < 4 || len > MB_FRAME_MAX || cap < MB_FRAME_MAX)
        return 0;
    if (mb_crc16(req, len - 2) != (uint16_t)(req[len - 2] | (req[len - 1] << 8)))
        return 0;                               /* corrupted frame: stay silent */

    uint8_t addr = req[0], fc = req[1];
    int broadcast = (addr == 0);
    if (!broadcast && addr != slave_id)
        return 0;
    size_t pdu = len - 4;                       /* bytes after the function code, before CRC */
    const uint8_t *d = &req[2];

    switch (fc) {
    case 0x03:
    case 0x04: {
        if (broadcast)
            return 0;                           /* reads are never broadcast */
        if (pdu != 4)
            return exception(resp, slave_id, fc, MB_EX_ILLEGAL_VALUE);
        uint16_t start = be16(d), qty = be16(d + 2);
        if (qty == 0 || qty > MB_MAX_READ_REGS)
            return exception(resp, slave_id, fc, MB_EX_ILLEGAL_VALUE);
        if ((uint32_t)start + qty > 0x10000u)
            return exception(resp, slave_id, fc, MB_EX_ILLEGAL_ADDR);
        resp[0] = slave_id;
        resp[1] = fc;
        resp[2] = (uint8_t)(qty * 2);
        for (uint16_t i = 0; i < qty; i++) {
            uint16_t v = 0;
            uint8_t ex = (fc == 0x04) ? h->read_input((uint16_t)(start + i), &v)
                                      : h->read_holding((uint16_t)(start + i), &v);
            if (ex != MB_EX_NONE)
                return exception(resp, slave_id, fc, ex);
            resp[3 + 2 * i] = (uint8_t)(v >> 8);
            resp[4 + 2 * i] = (uint8_t)(v & 0xFF);
        }
        return finish(resp, 3 + 2u * qty);
    }
    case 0x06: {
        if (pdu != 4)
            return broadcast ? 0 : exception(resp, slave_id, fc, MB_EX_ILLEGAL_VALUE);
        uint8_t ex = h->write_holding(be16(d), be16(d + 2));
        if (broadcast)
            return 0;
        if (ex != MB_EX_NONE)
            return exception(resp, slave_id, fc, ex);
        for (size_t i = 0; i < 6; i++)
            resp[i] = req[i];                   /* echo address, function, register, value */
        resp[0] = slave_id;
        return finish(resp, 6);
    }
    case 0x10: {
        if (pdu < 5)
            return broadcast ? 0 : exception(resp, slave_id, fc, MB_EX_ILLEGAL_VALUE);
        uint16_t start = be16(d), qty = be16(d + 2);
        uint8_t bytes = d[4];
        if (qty == 0 || qty > MB_MAX_WRITE_REGS || bytes != qty * 2 || pdu != 5u + bytes)
            return broadcast ? 0 : exception(resp, slave_id, fc, MB_EX_ILLEGAL_VALUE);
        if ((uint32_t)start + qty > 0x10000u)
            return broadcast ? 0 : exception(resp, slave_id, fc, MB_EX_ILLEGAL_ADDR);
        for (uint16_t i = 0; i < qty; i++) {
            uint8_t ex = h->write_holding((uint16_t)(start + i), be16(&d[5 + 2 * i]));
            if (ex != MB_EX_NONE)
                return broadcast ? 0 : exception(resp, slave_id, fc, ex);
        }
        if (broadcast)
            return 0;
        resp[0] = slave_id;
        resp[1] = fc;
        resp[2] = d[0]; resp[3] = d[1]; resp[4] = d[2]; resp[5] = d[3];
        return finish(resp, 6);
    }
    default:
        return broadcast ? 0 : exception(resp, slave_id, fc, MB_EX_ILLEGAL_FUNC);
    }
}
