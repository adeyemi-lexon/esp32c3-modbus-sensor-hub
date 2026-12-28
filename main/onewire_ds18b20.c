/* onewire_ds18b20.c - see onewire_ds18b20.h */
#include "onewire_ds18b20.h"

uint8_t ds18b20_crc8(const uint8_t *data, int len)
{
    uint8_t crc = 0;
    while (len--) {
        uint8_t b = *data++;
        for (int i = 0; i < 8; i++) {
            uint8_t mix = (crc ^ b) & 1;
            crc >>= 1;
            if (mix)
                crc ^= 0x8C;
            b >>= 1;
        }
    }
    return crc;
}

int ds18b20_decode(const uint8_t s[9], int16_t *temp_c100)
{
    if (ds18b20_crc8(s, 8) != s[8])
        return -1;
    int16_t raw = (int16_t)((s[1] << 8) | s[0]);         /* 1/16 degC, 12-bit default */
    int32_t c100 = ((int32_t)raw * 25) / 4;
    if (c100 < -5500 || c100 > 12500)                     /* outside the sensor's range */
        return -1;
    if (raw == 0x0550)                                    /* 85.00 degC power-on value */
        return -1;
    *temp_c100 = (int16_t)c100;
    return 0;
}

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#include "rom/ets_sys.h"
#include "freertos/FreeRTOS.h"

static int s_gpio = -1;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static inline void bus_low(void)     { gpio_set_level(s_gpio, 0); }
static inline void bus_release(void) { gpio_set_level(s_gpio, 1); }  /* open drain: pull-up takes it high */
static inline int  bus_read(void)    { return gpio_get_level(s_gpio); }

static int ow_reset(void)
{
    int present;
    bus_low();
    ets_delay_us(480);
    portENTER_CRITICAL(&s_mux);
    bus_release();
    ets_delay_us(70);
    present = !bus_read();
    portEXIT_CRITICAL(&s_mux);
    ets_delay_us(410);
    return present ? 0 : -1;
}

static void ow_write_bit(int bit)
{
    portENTER_CRITICAL(&s_mux);
    bus_low();
    ets_delay_us(bit ? 6 : 60);
    bus_release();
    portEXIT_CRITICAL(&s_mux);
    ets_delay_us(bit ? 64 : 10);
}

static int ow_read_bit(void)
{
    int bit;
    portENTER_CRITICAL(&s_mux);
    bus_low();
    ets_delay_us(6);
    bus_release();
    ets_delay_us(9);
    bit = bus_read();
    portEXIT_CRITICAL(&s_mux);
    ets_delay_us(55);
    return bit;
}

static void ow_write_byte(uint8_t b)
{
    for (int i = 0; i < 8; i++, b >>= 1)
        ow_write_bit(b & 1);
}

static uint8_t ow_read_byte(void)
{
    uint8_t b = 0;
    for (int i = 0; i < 8; i++)
        b |= (uint8_t)(ow_read_bit() << i);
    return b;
}

int ds18b20_init(int gpio)
{
    s_gpio = gpio;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_DISABLE,      /* external 4.7k */
    };
    gpio_config(&io);
    bus_release();
    return ow_reset();
}

int ds18b20_start_conversion(void)
{
    if (ow_reset() != 0)
        return -1;
    ow_write_byte(0xCC);                        /* skip ROM: one sensor per hub */
    ow_write_byte(0x44);                        /* convert T */
    return 0;
}

int ds18b20_read(int16_t *temp_c100)
{
    uint8_t s[9];
    if (ow_reset() != 0)
        return -1;
    ow_write_byte(0xCC);
    ow_write_byte(0xBE);                        /* read scratchpad */
    for (int i = 0; i < 9; i++)
        s[i] = ow_read_byte();
    return ds18b20_decode(s, temp_c100);
}
#endif
