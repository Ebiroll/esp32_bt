# T-Display Classic Bluetooth speaker test

This ESP-IDF 5.5.3 project connects a classic ESP32 to an A2DP sink named
`SBL 4.1 A1`. The built-in display is unused. Watch UART0 at 115200 baud.
The source supplies silence and never requests playback.

From this directory in an activated ESP-IDF environment, build with

```sh
idf.py set-target esp32
idf.py build
```

To change the speaker, edit **Exact Bluetooth Classic speaker name** in
`idf.py menuconfig`. Only a complete name matches, ignoring case. Put the
speaker in pairing mode and disconnect other sources. On a dedicated
test board, `idf.py -p /dev/ttyACM0 flash monitor` replaces its firmware.
Back up any existing image first.

Look for `A2DP connected to SBL 4.1 A1`. Discovery repeats after an
unsuccessful inquiry or disconnect. A timeout ends the test until reset.
The device uses SSP without display or keyboard and supports legacy PIN
0000 for the selected peer. Matching by name does not authenticate identity.

The register snapshots use read-only accesses through the repository's
`../esp32_btdm.h`. They report controller state separately from A2DP events.
QEMU can test startup without a physical radio. It cannot pair to a
nearby speaker using the current ESP32 model.
