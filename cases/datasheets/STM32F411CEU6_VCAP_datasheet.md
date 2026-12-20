--- PAGE 1 ---
# STM32F411CEU6 Microcontroller Datasheet Summary (DS10314 Rev 8)

- Part Number: STM32F411CEU6
- Manufacturer: STMicroelectronics
- Package: UFQFPN-48
- LCSC: C94355
- VDD Range: 1.7V to 3.6V
- Peak Supply Current: 110 mA

## Section 5.3.16 High-Speed I/O AC & Signal Integrity Characteristics
- Fastest Rise Time: 1.8 ns
- Max Bus Frequency: 100 MHz
- Max Insertion Loss: 2.0 dB
- Max Timing Skew: 75 ps
- Series Damping: 22 ohm
- Crystal Load Capacitance: 12 pF
- VCAP Capacitance: 4.7 uF

--- PAGE 2 ---
## Table 8: Pin Definitions (UFQFPN-48)

| Pin | Name | Type | 5V_FT | Functions | Notes |
| --- | --- | --- | --- | --- | --- |
| 7 | NRST | BOOT | No | RESET | System reset |
| 10 | PA0 | IO | No | GPIO,ADC,UART,PWM | 3.6V max when ADC enabled |
| 14 | PA4 | IO | No | GPIO,ADC,SPI | 3.6V max analog switch |
| 15 | PA5 | IO | Yes | GPIO,SPI | High-speed SPI1_SCK |
| 16 | PA6 | IO | Yes | GPIO,SPI | High-speed SPI1_MISO |
| 17 | PA7 | IO | Yes | GPIO,SPI | High-speed SPI1_MOSI |
| 21 | PB10 | IO | Yes | GPIO,I2C,SPI | 5V tolerant general IO |
| 22 | VCAP_1 | VCAP | No | VCAP | Internal 1.2V core LDO stabilization pin: MUST connect 4.7uF MLCC to GND |
| 23 | VSS_1 | GND | No | - | Ground |
| 24 | VDD_1 | POWER | No | - | 1.7-3.6V Digital supply |
| 25 | PB12 | IO | Yes | GPIO,SPI | 5V tolerant general IO |
| 29 | PA8 | IO | Yes | GPIO,PWM | 5V tolerant general IO |
| 34 | PA13/SWDIO | DEBUG | Yes | SWD | SWD debug data |
| 37 | PA14/SWCLK | DEBUG | Yes | SWD | SWD debug clock |
| 42 | PB6 | IO | Yes | GPIO,I2C,UART | 5V tolerant I2C1_SCL |
| 43 | PB7 | IO | Yes | GPIO,I2C,UART | 5V tolerant I2C1_SDA |
| 44 | BOOT0 | BOOT | No | BOOT | Boot mode selection |
| 47 | VSS_3 | GND | No | - | Ground |
| 48 | VDD_3 | POWER | No | - | 1.7-3.6V Digital supply |
