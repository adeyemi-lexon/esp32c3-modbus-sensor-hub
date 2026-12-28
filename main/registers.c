/* registers.c - see registers.h */
#include "registers.h"
#include "modbus_rtu.h"

hub_state_t g_hub;

static const uint32_t baud_table[4] = { 9600, 19200, 38400, 115200 };

uint32_t reg_baud_from_index(uint16_t idx)
{
    return baud_table[idx < 4 ? idx : 0];
}

uint8_t reg_read_input(uint16_t addr, uint16_t *v)
{
    switch (addr) {
    case 0: *v = (uint16_t)((g_hub.float_closed ? 1u : 0u) | (g_hub.ds18b20_ok ? 2u : 0u)); break;
    case 1: *v = (uint16_t)g_hub.temp_c100; break;
    case 2: *v = g_hub.flow.rate_lpm100; break;
    case 3: *v = (uint16_t)(g_hub.flow.volume_l10 >> 16); break;
    case 4: *v = (uint16_t)(g_hub.flow.volume_l10 & 0xFFFF); break;
    case 5: *v = g_hub.ain1_mv; break;
    case 6: *v = g_hub.ain2_mv; break;
    case 7: *v = g_hub.slave_id; break;
    default: return MB_EX_ILLEGAL_ADDR;
    }
    return MB_EX_NONE;
}

uint8_t reg_read_holding(uint16_t addr, uint16_t *v)
{
    switch (addr) {
    case 0: *v = g_hub.baud_index; break;
    case 1: *v = g_hub.flow.kfactor_x10; break;
    case 2: *v = 0; break;
    default: return MB_EX_ILLEGAL_ADDR;
    }
    return MB_EX_NONE;
}

uint8_t reg_write_holding(uint16_t addr, uint16_t v)
{
    switch (addr) {
    case 0:
        if (v > 3)
            return MB_EX_ILLEGAL_VALUE;
        if (v != g_hub.baud_index) {
            g_hub.baud_index = v;
            g_hub.baud_changed = 1;             /* applied after the reply at the old baud */
            g_hub.settings_changed = 1;
        }
        return MB_EX_NONE;
    case 1:
        if (v == 0)
            return MB_EX_ILLEGAL_VALUE;
        flow_set_kfactor(&g_hub.flow, v);
        g_hub.settings_changed = 1;
        return MB_EX_NONE;
    case 2:
        if (v != 1)
            return MB_EX_ILLEGAL_VALUE;
        flow_reset_volume(&g_hub.flow);
        return MB_EX_NONE;
    default:
        return MB_EX_ILLEGAL_ADDR;
    }
}
