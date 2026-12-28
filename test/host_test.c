/*
 * host_test.c - unit tests for the portable parts of the firmware
 * (Modbus RTU, register map, flow maths, DS18B20 and ADS1115 conversions).
 * Build and run on a PC:  make -C test
 */
#include <stdio.h>
#include <string.h>
#include "../main/modbus_rtu.h"
#include "../main/registers.h"
#include "../main/flow.h"
#include "../main/onewire_ds18b20.h"
#include "../main/ads1115.h"

static int fails, checks;
#define CHECK(cond, name) do { checks++; if (cond) printf("PASS  %s\n", name); \
                               else { fails++; printf("FAIL  %s\n", name); } } while (0)

static const mb_handlers_t H = { reg_read_input, reg_read_holding, reg_write_holding };
static uint8_t resp[MB_FRAME_MAX];

static size_t frame(uint8_t *f, size_t n)          /* append CRC */
{
    uint16_t c = mb_crc16(f, n);
    f[n] = (uint8_t)c; f[n + 1] = (uint8_t)(c >> 8);
    return n + 2;
}

static size_t req(const uint8_t *pdu, size_t n, uint8_t id)
{
    uint8_t f[MB_FRAME_MAX];
    f[0] = id; memcpy(f + 1, pdu, n);
    size_t len = frame(f, n + 1);
    return mb_handle(g_hub.slave_id, f, len, resp, sizeof resp, &H);
}

static int resp_crc_ok(size_t n)
{
    return n >= 4 && mb_crc16(resp, n - 2) == (uint16_t)(resp[n - 2] | (resp[n - 1] << 8));
}

static void reset_hub(void)
{
    memset(&g_hub, 0, sizeof g_hub);
    g_hub.slave_id = 7;
    flow_init(&g_hub.flow, 4500, 0, 0);
}

int main(void)
{
    /* CRC: known vector 01 03 00 00 00 0A -> CRC C5 CD (sent C5 then CD) */
    uint8_t v[] = { 0x01, 0x03, 0x00, 0x00, 0x00, 0x0A };
    CHECK(mb_crc16(v, 6) == 0xCDC5, "CRC-16 known vector");
    CHECK(mb_t35_us(9600) == 4010 && mb_t35_us(115200) == 1750, "3.5-character gap");

    /* register map via FC04 */
    reset_hub();
    g_hub.float_closed = 1; g_hub.ds18b20_ok = 1; g_hub.temp_c100 = -125;
    g_hub.ain1_mv = 1234; g_hub.ain2_mv = 4321;
    g_hub.flow.rate_lpm100 = 2550; g_hub.flow.volume_l10 = 0x00012345;
    uint8_t rd[] = { 0x04, 0x00, 0x00, 0x00, 0x08 };
    size_t n = req(rd, sizeof rd, 7);
    CHECK(n == 3 + 16 + 2 && resp[0] == 7 && resp[1] == 4 && resp[2] == 16 && resp_crc_ok(n),
          "FC04 read 30001-30008: frame");
    CHECK(resp[3] == 0 && resp[4] == 3, "30001 status: float + DS18B20 OK bits");
    CHECK(resp[5] == 0xFF && resp[6] == 0x83, "30002 temperature -1.25 degC (signed)");
    CHECK(((resp[7] << 8) | resp[8]) == 2550, "30003 flow 25.50 L/min");
    CHECK(((resp[9] << 8) | resp[10]) == 0x0001 && ((resp[11] << 8) | resp[12]) == 0x2345,
          "30004-30005 volume high/low words");
    CHECK(((resp[13] << 8) | resp[14]) == 1234 && ((resp[15] << 8) | resp[16]) == 4321,
          "30006-30007 analog inputs in mV");
    CHECK(((resp[17] << 8) | resp[18]) == 7, "30008 slave ID");

    /* addressing and errors */
    CHECK(req(rd, sizeof rd, 8) == 0, "other slave address: no reply");
    uint8_t f[16] = { 7, 0x04, 0, 0, 0, 1 }; size_t fl = frame(f, 6); f[fl - 1] ^= 1;
    CHECK(mb_handle(7, f, fl, resp, sizeof resp, &H) == 0, "bad CRC: no reply");
    uint8_t bad[] = { 0x04, 0x00, 0x07, 0x00, 0x02 };
    n = req(bad, sizeof bad, 7);
    CHECK(n == 5 && resp[1] == 0x84 && resp[2] == MB_EX_ILLEGAL_ADDR, "read past the map: exception 02");
    uint8_t fc5[] = { 0x05, 0x00, 0x00, 0xFF, 0x00 };
    n = req(fc5, sizeof fc5, 7);
    CHECK(n == 5 && resp[1] == 0x85 && resp[2] == MB_EX_ILLEGAL_FUNC, "unsupported function: exception 01");
    uint8_t q0[] = { 0x03, 0x00, 0x00, 0x00, 0x00 };
    n = req(q0, sizeof q0, 7);
    CHECK(n == 5 && resp[2] == MB_EX_ILLEGAL_VALUE, "quantity 0: exception 03");

    /* holding registers */
    reset_hub();
    uint8_t rh[] = { 0x03, 0x00, 0x00, 0x00, 0x03 };
    n = req(rh, sizeof rh, 7);
    CHECK(n == 11 && ((resp[5] << 8) | resp[6]) == 4500, "FC03 read 40001-40003 (default K 450.0)");
    uint8_t wb[] = { 0x06, 0x00, 0x00, 0x00, 0x01 };
    n = req(wb, sizeof wb, 7);
    CHECK(n == 8 && resp[1] == 6 && g_hub.baud_index == 1 && g_hub.baud_changed && g_hub.settings_changed,
          "FC06 baud 19200: echo, applied after reply, saved");
    uint8_t wbad[] = { 0x06, 0x00, 0x00, 0x00, 0x09 };
    n = req(wbad, sizeof wbad, 7);
    CHECK(n == 5 && resp[2] == MB_EX_ILLEGAL_VALUE && g_hub.baud_index == 1, "invalid baud index rejected");
    uint8_t wk[] = { 0x06, 0x00, 0x01, 0x0F, 0xA0 };   /* 4000 = 400.0 pulses/L */
    n = req(wk, sizeof wk, 7);
    CHECK(n == 8 && g_hub.flow.kfactor_x10 == 4000, "FC06 K-factor 400.0");
    g_hub.flow.volume_l10 = 999;
    uint8_t wr[] = { 0x06, 0x00, 0x02, 0x00, 0x01 };
    n = req(wr, sizeof wr, 7);
    CHECK(n == 8 && g_hub.flow.volume_l10 == 0, "FC06 40003=1 resets the volume");
    uint8_t wbc[] = { 0x06, 0x00, 0x01, 0x11, 0x94 };
    CHECK(req(wbc, sizeof wbc, 0) == 0 && g_hub.flow.kfactor_x10 == 4500, "broadcast write: applied, no reply");
    uint8_t w16[] = { 0x10, 0x00, 0x00, 0x00, 0x02, 0x04, 0x00, 0x02, 0x11, 0x94 };
    n = req(w16, sizeof w16, 7);
    CHECK(n == 8 && g_hub.baud_index == 2 && g_hub.flow.kfactor_x10 == 4500, "FC16 write two registers");

    /* flow maths: K = 450.0 pulses/L */
    flow_t fw; flow_init(&fw, 4500, 0, 0);
    flow_update(&fw, 450, 1000);                     /* 1 L in 1 s = 60 L/min */
    CHECK(fw.volume_l10 == 10 && fw.rate_lpm100 == 6000, "450 pulses in 1 s: 1.0 L, 60.00 L/min");
    flow_init(&fw, 4500, 0, 0);
    for (int i = 0; i < 1000; i++) flow_update(&fw, 7, 1000);   /* remainders must not be lost */
    CHECK(fw.volume_l10 == 155, "7000 pulses in small steps: 15.5 L (no rounding loss)");
    flow_init(&fw, 4500, 0, 0);
    flow_update(&fw, 0, 1000);
    CHECK(fw.rate_lpm100 == 0, "no pulses: 0 L/min");
    flow_init(&fw, 1, 0, 0);
    flow_update(&fw, 100000, 1000);
    CHECK(fw.rate_lpm100 == 0xFFFF, "rate clamped to 655.35");

    /* flash-save policy */
    flow_init(&fw, 4500, 0, 0);
    flow_update(&fw, 450 * 5, 1000);                 /* 5 L */
    CHECK(!flow_should_save(&fw, 1000), "5 L after 1 s: not saved yet");
    flow_update(&fw, 450 * 5, 1000);                 /* 10 L */
    CHECK(flow_should_save(&fw, 2000), "10 L: saved");
    flow_mark_saved(&fw, 2000);
    flow_update(&fw, 45, 1000);                      /* +0.1 L */
    CHECK(!flow_should_save(&fw, 60000) && flow_should_save(&fw, 2000 + FLOW_SAVE_MAX_AGE_MS),
          "small change: saved after 10 min");
    flow_reset_volume(&fw);
    CHECK(flow_should_save(&fw, 3000), "reset: saved at once");

    /* DS18B20 */
    uint8_t s[9] = { 0x91, 0x01, 0x4B, 0x46, 0x7F, 0xFF, 0x0F, 0x10, 0 };   /* 0x0191 = 25.0625 degC */
    s[8] = ds18b20_crc8(s, 8);
    int16_t t = 0;
    CHECK(ds18b20_decode(s, &t) == 0 && t == 2506, "DS18B20 25.0625 degC -> 2506");
    s[0] = 0x5E; s[1] = 0xFF; s[8] = ds18b20_crc8(s, 8);                    /* 0xFF5E = -10.125 */
    CHECK(ds18b20_decode(s, &t) == 0 && t == -1012, "DS18B20 negative temperature");
    s[0] ^= 1;
    CHECK(ds18b20_decode(s, &t) != 0, "DS18B20 CRC error rejected");
    s[0] = 0x50; s[1] = 0x05; s[8] = ds18b20_crc8(s, 8);
    CHECK(ds18b20_decode(s, &t) != 0, "DS18B20 85 degC power-on value rejected");
    const uint8_t maxim[7] = { 0x02, 0x1C, 0xB8, 0x01, 0x00, 0x00, 0x00 };
    CHECK(ds18b20_crc8(maxim, 7) == 0xA2, "Dallas CRC-8 known vector (Maxim app note)");

    /* ADS1115 */
    CHECK(ads1115_raw_to_mv(26667) == 5000 && ads1115_raw_to_mv(0) == 0 && ads1115_raw_to_mv(-20) == 0,
          "ADS1115 raw -> mV at +/-6.144 V");

    printf("\n%d/%d PASS\n", checks - fails, checks);
    return fails ? 1 : 0;
}
