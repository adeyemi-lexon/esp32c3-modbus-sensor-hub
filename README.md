# ESP32-C3 Modbus RTU Water-Sensor Hub

Firmware for a rugged, daisy-chainable RS485 sensor node for hydroponics and aquaponics
tanks: water flow and cumulative volume, water temperature, float level, and two isolated
0–5 V analog inputs (pH and EC transmitters), served as a standard **Modbus RTU slave**.

Built with **ESP-IDF v5.3** for the **ESP32-C3**. Sample project showing my approach to
industrial sensor firmware.

## Features

- Modbus RTU slave over half-duplex RS485 (FC03, FC04, FC06, FC16), 8N1,
  9600 / 19200 / 38400 / 115200 bps, CRC-checked, proper exception responses
- Slave ID (1–31) from a 5-bit DIP switch, readable over Modbus for commissioning
- Hall-effect flow sensor (YF-G1): pulse counting in an ISR, L/min and cumulative
  volume with an adjustable K-factor; no rounding loss over long periods
- Cumulative volume, K-factor and baud rate kept in NVS flash across power cycles;
  the volume is written on a 10 L / 10 min threshold to limit flash wear
- DS18B20 submersible probe (1-Wire), non-blocking conversion, CRC and range checks
- ADS1115 on the isolated analog side (behind an ISO1540 I2C isolator), 0–5 V inputs
  in mV with light filtering
- Float switch through an optocoupler, heartbeat and float status LEDs
- Baud-rate change is acknowledged at the old rate, then applied

## Register map

| Register | Type | Format | Parameter | Scaling |
|---|---|---|---|---|
| 30001 | Input (FC04) | UINT16 | Status | bit 0 float switch closed, bit 1 DS18B20 OK |
| 30002 | Input (FC04) | INT16 | Water temperature | °C × 100 |
| 30003 | Input (FC04) | UINT16 | Flow rate | L/min × 100 |
| 30004–30005 | Input (FC04) | UINT32 | Cumulative volume | L × 10 (high word first) |
| 30006 | Input (FC04) | UINT16 | Analog input 1 (pH) | mV, 0–5000 |
| 30007 | Input (FC04) | UINT16 | Analog input 2 (EC) | mV, 0–5000 |
| 30008 | Input (FC04) | UINT16 | Slave ID from DIP switch | 1–31 |
| 40001 | Holding (FC03/06) | UINT16 | Baud rate | 0=9600, 1=19200, 2=38400, 3=115200 |
| 40002 | Holding (FC03/06) | UINT16 | Flow K-factor | pulses/L × 10 (default 4500) |
| 40003 | Holding (FC03/06) | UINT16 | Reset volume | write 1 to reset |

## Pin plan (ESP32-C3-MINI-1)

| Function | GPIO |
|---|---|
| RS485 TX / RX / DE+RE | 21 / 20 / 10 |
| I2C SDA / SCL (PCA9554 DIP switch, ISO1540 → ADS1115) | 4 / 5 |
| Flow pulse input (Schmitt-trigger buffered) | 3 |
| DS18B20 1-Wire | 6 |
| Float switch (optocoupler, active low) | 7 |
| Status LED / float LED | 1 / 0 |
| Native USB (flashing, debug log) | 18 / 19 |

GPIO2, 8 and 9 are strapping pins, so the 5-bit DIP switch sits on a PCA9554 I2C
expander rather than on those pins.

## Build and flash

```
. $IDF_PATH/export.sh
idf.py set-target esp32c3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

## Unit tests (on a PC)

The Modbus, register map, flow and sensor-conversion code is portable C and is tested
on a PC:

```
make -C test
```

Current result: 35/35 checks pass (CRC vectors, every register, exceptions, broadcast,
FC16, flow maths and rounding, flash-save policy, DS18B20 decoding and CRC, ADS1115 scaling).

## Project layout

```
main/app_main.c         tasks: Modbus (RS485) and sensors, pin setup
main/modbus_rtu.c/.h    Modbus RTU slave (portable)
main/registers.c/.h     register map (portable)
main/flow.c/.h          flow rate, volume, flash-save policy (portable)
main/onewire_ds18b20.c  DS18B20 driver + decoding
main/ads1115.c          ADS1115 driver + scaling
main/settings.c         NVS storage
test/                   PC unit tests
```

## License

MIT
