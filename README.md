# ESPHome ultrasonic wind sensor

This component targets the Ultrasonic-v4-v2 board with four TUSS4470s and 40 kHz transducers. Use `example.yaml` with ESPHome 2025.6.3 and the ESP32-C6 ESP-IDF framework.

The chips share SPI (SCLK GPIO6, SDI/MOSI GPIO5, SDO/MISO GPIO7) and one 40 kHz burst clock on IO2 (GPIO0). The component uses these fixed board connections.

| Transducer | Chip select | OUT3 zero crossing |
| --- | --- | --- |
| North | GPIO4 | GPIO2 |
| East | GPIO1 | GPIO23 |
| South | GPIO18 | GPIO16 |
| West | GPIO14 | GPIO20 |

At startup, each chip is selected separately. The log reports its device ID, revision, status, and whether it returned both test values written to its control register. A path is skipped if either chip fails this check or the transmitter's VDRV is unready.

Each scan attempts N→S, S→N, E→W, and W→E. The shared IO2 clock reaches all four chips. Only the armed transmitter drives its transducer. The opposite receiver's first rising OUT3 edge after the blanking window ends is timestamped relative to the first IO2 falling edge. OUT3's zero-crossing output is gated by the chip's internal echo comparator. The log reports raw microseconds or a timeout for each attempted path.

`burst_pulses` sets the transmit pulse count. Receiver options include `lna_gain` (10, 12.5, 15, or 20), the comparator's `echo_threshold` selector (0–15), and raw register fields `bandpass_config` (0x10), `logamp_config` (0x12) and `zero_cross_config` (bits 5:0 of 0x18). `blanking_us`, `echo_timeout_us`, and `quiet_time_ms` control timing. Tune these settings for the spacing and ringing of the installed transducers.
