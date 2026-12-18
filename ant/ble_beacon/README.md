# Grey-A74 with ESPeranto

Build in this directory with an activated ESP-IDF 5.5.3 shell. Change chip to esp32c3 or esp32s3 as needed.

```sh
chip=esp32
idf.py -B "build-$chip" -DIDF_TARGET="$chip" -DSDKCONFIG="$PWD/build-$chip/sdkconfig" build
```

This example uses the ESPeranto component's standalone VHCI beacon API. It owns the controller and skips the private ANT hooks. Do not call init_radio() in this application. Initialize NVS and beacon_init() once. Call beacon_start() with up to 31 bytes of advertising fields, a channel mask and an interval in 625 µs units. The example uses 160 units (100 ms nominal) and nonconnectable advertising. Call beacon_stop() to stop. After a command completion timeout restart the application.

At 115200 baud expect `READY 1 13 Grey-A74`. Send 0 to stop or a digit 1–7 to restart with that channel mask. Bits 1, 2 and 4 select channels 37, 38 and 39 respectively. Send 7 for all three. READY confirms controller acceptance. Verify RF separately with a BLE scanner or HackRF. The RAM probe's D and W commands are specific to its firmware.

The 13-byte data matches the Grey RAM probe. If you edit the eight-character name, update its AD length byte (currently 9) to the number of name bytes plus one.

## Frequency experiment on original ESP32

Use `beacon_send_raw_mhz(ad, sizeof(ad), 2426, 160)` to repeat raw AD fields at 2426 MHz. Single-channel commands 1, 2 and 4 use this API. It accepts 2402, 2426 and 2480 MHz. Other frequencies return ESP_ERR_NOT_SUPPORTED without changing the current advertisement. The controller adds the header, address and CRC.

Send F for an 80-byte read-only sample at 0x3ffb0040. In the ESP-IDF 5.5.3 beacon ELF inspect `xtensa-esp32-elf-objdump -d --disassemble=r_rf_rw_init build/ble_beacon.elf`. Two loops generate 40 evens and 40 odds. The em_wr call copies 80 bytes at offset 64. The final 0x4f is generated even though the Classic basic index is modulo 79. No use of the last byte for tuning has been established.

In four separate four-second HackRF captures, Grey-A74 matched 8 times on 37, 7 on 38, 10 on 39 and zero on 39 with advertising stopped. All eight before/after samples matched. These are receiver counts, not transmission rates.

## Lab address verification

After READY, send uppercase L to stop and configure a static random address
through LE Set Random Address. Send 1 to advertise on channel 37, 0 to stop.
Use one lab beacon at a time. Reset returns to the default address.

The original ESP32 controller updated BLEBDADDRL to 7b5291c4 when advertising
started. The Grey and single-core QEMU build agreed. HackRF at 2402 MHz
decoded 8, 0 and 10 exact CRC-valid matches in three four-second windows
(on, stopped, restarted). The decoded ADV_NONCONN_IND had TxAdd 1 and
19 payload bytes, with the six address bytes in little-endian order.

    c4 91 52 7b 3a d6  02 01 04  09 09 47 72 65 79 2d 41 37 34

This experiment uses no connection or pairing. The IDF controller owns
the address registers. The application reads the low word for diagnostics.
