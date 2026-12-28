/* ads1115.c - see ads1115.h */
#include "ads1115.h"

uint16_t ads1115_raw_to_mv(int16_t raw)
{
    if (raw <= 0)
        return 0;                               /* single-ended: negative = noise around 0 V */
    return (uint16_t)(((int32_t)raw * 3) / 16); /* 6144 mV / 32768 = 3/16 mV per LSB */
}

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define REG_CONVERSION  0x00
#define REG_CONFIG      0x01

static i2c_master_dev_handle_t s_dev;

int ads1115_init(i2c_master_bus_handle_t bus, uint8_t addr)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
    };
    return i2c_master_bus_add_device(bus, &cfg, &s_dev) == ESP_OK ? 0 : -1;
}

int ads1115_read_mv(int channel, uint16_t *mv)
{
    /* OS=1 start, MUX=1xx single-ended AINx, PGA=000 (+/-6.144 V), MODE=1 single-shot,
     * DR=100 (128 SPS), comparator disabled */
    uint16_t config = (uint16_t)(0x8000 | ((4 + (channel & 3)) << 12) | 0x0100 | 0x0080 | 0x0003);
    uint8_t w[3] = { REG_CONFIG, (uint8_t)(config >> 8), (uint8_t)config };
    if (i2c_master_transmit(s_dev, w, 3, 50) != ESP_OK)
        return -1;
    vTaskDelay(pdMS_TO_TICKS(10));              /* 128 SPS -> 7.8 ms conversion */
    uint8_t reg = REG_CONVERSION, r[2];
    if (i2c_master_transmit_receive(s_dev, &reg, 1, r, 2, 50) != ESP_OK)
        return -1;
    *mv = ads1115_raw_to_mv((int16_t)((r[0] << 8) | r[1]));
    return 0;
}
#endif
