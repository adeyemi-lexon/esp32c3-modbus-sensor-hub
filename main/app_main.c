/*
 * app_main.c - ESP32-C3 RS485 water-sensor hub (Modbus RTU slave).
 *
 * Pin plan (ESP32-C3-MINI-1). GPIO2/8/9 are strapping pins and GPIO18/19 are
 * native USB, so the 5-bit address DIP switch sits on a PCA9554 I2C expander
 * on the MCU side of the I2C bus (the ADS1115 is behind the ISO1540 isolator).
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "modbus_rtu.h"
#include "registers.h"
#include "flow.h"
#include "settings.h"
#include "onewire_ds18b20.h"
#include "ads1115.h"

#define PIN_RS485_TX     21
#define PIN_RS485_RX     20
#define PIN_RS485_DE     10      /* DE and /RE of the isolated transceiver */
#define PIN_I2C_SDA       4
#define PIN_I2C_SCL       5
#define PIN_FLOW          3      /* Schmitt-trigger buffered YF-G1 output */
#define PIN_DS18B20       6
#define PIN_FLOAT         7      /* optocoupler output, low = float switch closed */
#define PIN_LED_STATUS    1      /* heartbeat */
#define PIN_LED_FLOAT     0
#define RS485_UART       UART_NUM_1
#define ADDR_PCA9554     0x20
#define ADDR_ADS1115     0x48

static const char *TAG = "hub";
static SemaphoreHandle_t s_lock;
static volatile uint32_t s_pulses;
static portMUX_TYPE s_pulse_mux = portMUX_INITIALIZER_UNLOCKED;
static i2c_master_bus_handle_t s_i2c;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void IRAM_ATTR flow_isr(void *arg)
{
    (void)arg;
    portENTER_CRITICAL_ISR(&s_pulse_mux);
    s_pulses++;
    portEXIT_CRITICAL_ISR(&s_pulse_mux);
}

static uint32_t take_pulses(void)
{
    portENTER_CRITICAL(&s_pulse_mux);
    uint32_t p = s_pulses;
    s_pulses = 0;
    portEXIT_CRITICAL(&s_pulse_mux);
    return p;
}

/* DIP switch on the PCA9554 inputs P0..P4, pull-ups, ON = low. 0 -> ID 1. */
static uint8_t read_slave_id(void)
{
    i2c_master_dev_handle_t dev;
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADDR_PCA9554,
        .scl_speed_hz = 100000,
    };
    uint8_t reg = 0x00, in = 0xFF;
    if (i2c_master_bus_add_device(s_i2c, &cfg, &dev) == ESP_OK) {
        i2c_master_transmit_receive(dev, &reg, 1, &in, 1, 50);
        i2c_master_bus_rm_device(dev);
    }
    uint8_t id = (uint8_t)(~in & 0x1F);
    return id ? id : 1;
}

static void rs485_setup(uint32_t baud)
{
    uart_config_t cfg = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(RS485_UART, &cfg);
}

static void modbus_task(void *arg)
{
    (void)arg;
    static uint8_t req[MB_FRAME_MAX], resp[MB_FRAME_MAX];
    const mb_handlers_t h = { reg_read_input, reg_read_holding, reg_write_holding };
    size_t len = 0;

    for (;;) {
        uint32_t t35_ms = mb_t35_us(reg_baud_from_index(g_hub.baud_index)) / 1000 + 1;
        int n = uart_read_bytes(RS485_UART, req + len, sizeof(req) - len, pdMS_TO_TICKS(t35_ms));
        if (n > 0) {
            len += (size_t)n;
            if (len < sizeof(req))
                continue;                       /* keep reading until the line is silent */
        }
        if (len == 0)
            continue;

        xSemaphoreTake(s_lock, portMAX_DELAY);
        size_t rl = mb_handle(g_hub.slave_id, req, len, resp, sizeof(resp), &h);
        uint8_t baud_changed = g_hub.baud_changed;
        uint8_t settings_changed = g_hub.settings_changed;
        uint16_t baud_index = g_hub.baud_index, kfac = g_hub.flow.kfactor_x10;
        g_hub.baud_changed = g_hub.settings_changed = 0;
        xSemaphoreGive(s_lock);
        len = 0;

        if (rl > 0) {
            uart_write_bytes(RS485_UART, resp, rl);
            uart_wait_tx_done(RS485_UART, pdMS_TO_TICKS(100));
        }
        if (settings_changed)
            settings_save_config(baud_index, kfac);
        if (baud_changed) {                     /* reply went out at the old baud rate */
            uart_set_baudrate(RS485_UART, reg_baud_from_index(baud_index));
            ESP_LOGI(TAG, "baud rate now %lu", (unsigned long)reg_baud_from_index(baud_index));
        }
    }
}

static void sensor_task(void *arg)
{
    (void)arg;
    uint32_t last = now_ms();
    int ds_pending = (ds18b20_start_conversion() == 0);
    uint32_t ain_avg[2] = { 0, 0 };
    int led = 0;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));        /* > 750 ms DS18B20 conversion time */
        uint32_t t = now_ms(), pulses = take_pulses();

        int16_t temp = 0;
        int ds_ok = ds_pending && ds18b20_read(&temp) == 0;
        ds_pending = (ds18b20_start_conversion() == 0);

        uint16_t mv[2] = { 0, 0 };
        for (int ch = 0; ch < 2; ch++) {
            if (ads1115_read_mv(ch, &mv[ch]) == 0)
                ain_avg[ch] = ain_avg[ch] ? (ain_avg[ch] * 3 + mv[ch]) / 4 : mv[ch];  /* light filter */
        }
        int float_closed = (gpio_get_level(PIN_FLOAT) == 0);

        xSemaphoreTake(s_lock, portMAX_DELAY);
        flow_update(&g_hub.flow, pulses, t - last);
        g_hub.ds18b20_ok = (uint8_t)ds_ok;
        if (ds_ok)
            g_hub.temp_c100 = temp;
        g_hub.ain1_mv = (uint16_t)ain_avg[0];
        g_hub.ain2_mv = (uint16_t)ain_avg[1];
        g_hub.float_closed = (uint8_t)float_closed;
        int save = flow_should_save(&g_hub.flow, t);
        uint32_t vol = g_hub.flow.volume_l10;
        if (save)
            flow_mark_saved(&g_hub.flow, t);
        xSemaphoreGive(s_lock);
        last = t;

        if (save)
            settings_save_volume(vol);
        gpio_set_level(PIN_LED_FLOAT, float_closed);
        gpio_set_level(PIN_LED_STATUS, led ^= 1);
        ESP_LOGD(TAG, "T=%d flow=%u vol=%lu ain=%lu/%lu float=%d", g_hub.temp_c100,
                 g_hub.flow.rate_lpm100, (unsigned long)vol,
                 (unsigned long)ain_avg[0], (unsigned long)ain_avg[1], float_closed);
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    s_lock = xSemaphoreCreateMutex();

    uint16_t baud_index, kfac;
    uint32_t volume;
    settings_load(&baud_index, &kfac, &volume);
    memset(&g_hub, 0, sizeof(g_hub));
    g_hub.baud_index = baud_index;
    flow_init(&g_hub.flow, kfac, volume, now_ms());

    /* LEDs and float switch */
    gpio_config_t out = { .pin_bit_mask = (1ULL << PIN_LED_STATUS) | (1ULL << PIN_LED_FLOAT),
                          .mode = GPIO_MODE_OUTPUT };
    gpio_config(&out);
    gpio_config_t in = { .pin_bit_mask = 1ULL << PIN_FLOAT, .mode = GPIO_MODE_INPUT,
                         .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&in);

    /* flow pulses: falling edge (external 10k pull-up + Schmitt trigger) */
    gpio_config_t fl = { .pin_bit_mask = 1ULL << PIN_FLOW, .mode = GPIO_MODE_INPUT,
                         .intr_type = GPIO_INTR_NEGEDGE };
    gpio_config(&fl);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(PIN_FLOW, flow_isr, NULL);

    /* I2C: PCA9554 (DIP switch) on this side, ADS1115 behind the ISO1540 */
    i2c_master_bus_config_t bus = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus, &s_i2c));
    g_hub.slave_id = read_slave_id();
    if (ads1115_init(s_i2c, ADDR_ADS1115) != 0)
        ESP_LOGW(TAG, "ADS1115 not found");
    if (ds18b20_init(PIN_DS18B20) != 0)
        ESP_LOGW(TAG, "DS18B20 not found");

    /* RS485: half-duplex mode drives DE/RE from the UART's RTS line */
    ESP_ERROR_CHECK(uart_driver_install(RS485_UART, 512, 512, 0, NULL, 0));
    rs485_setup(reg_baud_from_index(g_hub.baud_index));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART, PIN_RS485_TX, PIN_RS485_RX, PIN_RS485_DE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_set_mode(RS485_UART, UART_MODE_RS485_HALF_DUPLEX));

    ESP_LOGI(TAG, "slave ID %u, %lu bps, K=%u, volume %lu x0.1 L", g_hub.slave_id,
             (unsigned long)reg_baud_from_index(g_hub.baud_index), g_hub.flow.kfactor_x10,
             (unsigned long)g_hub.flow.volume_l10);

    xTaskCreate(modbus_task, "modbus", 4096, NULL, 6, NULL);
    xTaskCreate(sensor_task, "sensors", 4096, NULL, 5, NULL);
}
