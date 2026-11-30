# ESPHome ultrasonic wind sensor

This component targets the Ultrasonic-v4-v2 board with four TUSS4470s and 40 kHz transducers. Use `example.yaml` with ESPHome 2025.6.3 and the ESP32-C6 ESP-IDF framework.

The chips share SPI (SCLK GPIO6, SDI/MOSI GPIO5, SDO/MISO GPIO7) and one 40 kHz burst clock on IO2 (GPIO0). The component uses these fixed board connections.

| Transducer | Chip select | OUT3 zero crossing |
| --- | --- | --- |
| North | GPIO4 | GPIO2 |
| East | GPIO1 | GPIO23 |
| South | GPIO18 | GPIO8 (Pico header pin 11) |
| West | GPIO14 | GPIO20 |

At startup, each chip is selected separately. The log reports its device ID, revision, status, and whether it returned both test values written to its control register. A path is skipped if either chip fails this check or the transmitter's VDRV is unready.

Each scan attempts N→S and S→N. With `measure_east_west: true` (the default), it also attempts E→W and W→E. The example disables east–west measurements for bring-up with a faulty West chip. For oscilloscope work, the example sets `south_to_north_only: true`, which runs only S→N regardless of the east–west setting. Set it to `false` to resume normal scans. All four chips are still probed at startup. Before each burst, the transmitter is explicitly charged and given a 64 ms charging window to report LISTEN and VDRV ready. The shared IO2 clock reaches all four chips. Only the armed transmitter drives its transducer. The opposite receiver's first rising OUT3 edge after the blanking window ends is timestamped relative to the first IO2 falling edge. OUT3's zero-crossing output is gated by the chip's internal echo comparator. The log reports raw microseconds or a timeout for each attempted path.

`burst_pulses` sets the transmit pulse count. Receiver options include `lna_gain` (10, 12.5, 15, or 20), the comparator's `echo_threshold` selector (0–15, default 7 or 0.68 V), and raw register fields `bandpass_config` (0x10), `logamp_config` (0x12) and `zero_cross_config` (bits 5:0 of 0x18). `blanking_us`, `echo_timeout_us`, and `quiet_time_ms` control timing. Tune these settings for the spacing and ringing of the installed transducers.

## Bring-up diagnostics

Each TUSS4470 must return device ID `0xB9` and pass the control-register write/readback check. If a direction reports a failed SPI check, use the startup log to identify the chip and check its local supply, ground, chip select, and SDO connection.

The firmware reads back `VDRV_CTRL` at startup and `TOF_CONFIG` after asserting the charge trigger. A charge timeout reports the raw registers and device state (0 = LISTEN, 1 = BURST, 2 = STANDBY, 3 = SLEEP). If the registers are `VDRV_CTRL=0x40` and `TOF_CONFIG=0x02`, the chip is in LISTEN, and `DEV_STAT` bit 3 remains clear, measure VPWR and VDRV at that chip. With the internal regulator set to its minimum 5 V target, TI specifies VPWR above the VDRV target and characterizes the regulator with VPWR more than 100 mV above VDRV. A nominal 5 V VPWR rail may provide insufficient headroom. See the TUSS4470 datasheet sections 6.5 and 7.3.1.
