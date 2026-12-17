# LED_FEB_2
firmware for the LED_FEB in the Hyper-K experiment. More [details](SWdetails.md)
can be found here.

## The Definitions for the various ModBus register types and registers
### Coils
| function | Modbus addresses | comment |
| ------------- |:-------------:| ------------- |
| POWER_ON         |          1 | flag to power on/off board |
| TRIGGER_ENABLE   |          2 | TRIGGER enable/disable |
| LED_BIAS_ENABLE  |          3 | on/off LED_BIAS |
| FIRST_PULSE_FIX  |          4 | flag to apply fix first pulse issue |
| RESET_ERROR_COUNT |         5 | reset error counts |

### Discrete Inputs
| function | Modbus addresses | comment |
| ------------- |:-------------:| ------------- |
| POWER_STATUS |        10001 | return power status |

### Input Registers
| function | Modbus addresses | comment |
| ------------- |:-------------:| ------------- |
| FIRMWARE_VERSION      | 30001 | return firmware version |
| LED_BIAS_ADC_READ     | 30002 | return LED_BIAS adc count |
| IMON_ADC_READ         | 30003 | return I_mon adc count |
| LED_CURRENT_ERROR     | 30004 | LED current above threshold |
| LED_BIAS_ERROR        | 30005 | ADC readout errors |
| TRIG_SOURCE_ERR       | 30006 | wrong trigger selected |
| LED_FEB_MB_SLAVE_ERR  | 30007 | modbus slave errors |
| LED_FEB_MB_GLOBAL_ERR | 30008 | modbus global errors |
| TEMPERATURE           | 30009 | MCU internal temperature, 0.1 degC (signed) |

### Holding Registers
| function | Modbus addresses | comment |
| ------------- |:-------------:| ------------- |
| TRIGGER_SOURCE        | 40001 | select trigger source 0: board 1: uC 2: external |
| LED_CHANNELS          | 40002 | select which LED channel to flash (bit) |
| LED_BIAS_DAC_SET      | 40003 | select LED BIAS in DAC counts |
| ALARM_THRESHOLD       | 40004 | threshold for LED_CURRENT_ERROR |
| uC_FLASH_FREQ         | 40005 | LED flash frequency for uC as trigger f=16MHz/n (n!=0) |
| LIGHTMODBUS_SLAVE_ID  | 40006 | ID for modbus slave |

ChangeLog:

- Dec. 17, 2026 - Luigi L - ver. 0.3.0: MCU internal temperature
  - new input register TEMPERATURE (30009): STM32 internal sensor, in 0.1 degC
    as signed 16 bit (e.g. 253 = 25.3 degC), VDDA-compensated with VREFINT and
    factory calibration, mean of 40 reads, updated about once per second.
    It is the MCU die temperature, not the LED temperature.
  - ADC sampling time 1.5 -> 160.5 cycles (needed by the temperature sensor;
    common to all channels on STM32L0, so it also applies to 30002/30003)
- Dec. 4, 2026 - Luigi L - ver. 0.2.2: bug fixes
  - TRIGGER_SOURCE=1 (uC) works again: since 0.2.0 the PWM was started and
    immediately stopped (missing break). uC_FLASH_FREQ must still be set
    (>0) before selecting source 1, otherwise no pulses and TRIG_SOURCE_ERR++
  - SLAVE_ID via holding register 0 is changed only on a write; a read of
    register 0 used to set the SLAVE_ID to 0 (board deaf until reset)
  - ADC readout and LED current alarm run also with USE_SERIAL_1 = 0
- Dec. 3, 2026 - Luigi L - ver. 0.2.1: Modbus robustness fixes
  - no blocking debug prints in the UART ISR (board stopped answering
    when there was traffic to other slave IDs)
  - add HAL_UART_ErrorCallback: re-arm reception after overrun/framing errors
  - RX buffer 16 -> 256 bytes (max RTU frame)
  - MB_SLAVE_ERR (30007) / MB_GLOBAL_ERR (30008) now actually filled;
    frames for other slave IDs are not counted as errors
  - power_changed made volatile
- Oct. 14, 2025 - Rolf S - ver. 0.2.0: add some safety checks
  - constantly monitor LED current and increase error count if above
    average over last 5 samples larger than ALARM_THRESHOLD (configurable)
  - make LED flash frequency configurable, off if set to 0
- Sep. 16, 2025 - Rolf S - ver. 0.1.1: cleanup and imported to github
- Aug. 10, 2025 - Rolf S - ver. 0.1.0: ported to new hardware, M3