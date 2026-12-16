# SBL 4.1 A1 clap player and BTDM capture

This separate ESP-IDF 5.5.3 app for the original ESP32 T-Display automatically
connects to the configured Bluetooth Classic A2DP sink and plays clap1 at
120 BPM. Start with low speaker volume. The display is unused. Disconnect
other audio sources and enable pairing on the speaker.

From an ESP-IDF shell in this directory, build and install on a test board
with the following commands. Flashing replaces the installed firmware.

```sh
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

The exact speaker name is configurable in menuconfig. The project expects
the parent repository's esp32_btdm.h. It uses SSP without display or keyboard
and supports legacy PIN 0000. A name match alone cannot verify identity.

The sample is Ebiroll/xdrum samples/clap1 at commit
3d95e449d21feac58996e2fe2065c1f8d24cf1f7, with license in main/clap1.LICENSE.
The callback reads 44.1 kHz signed 16-bit little-endian mono PCM, mixes the
previous tail at one-quarter gain per voice and duplicates it to stereo.
One beat starts every 22,050 PCM frames. The beat counter measures data
supplied to the encoder, independently of speaker volume or acoustic delay.

## Reading the snapshots

Capture UART0 at 115200 baud and run `python3 analyze.py live.log`.
Every five seconds during streaming the main task copies 80 bytes from
0x3ffb0040 and 16 candidate eight-byte records from 0x3ffb05ac. The four
words per record follow the supplied txptr, txheader, txdataptr and txdle
layout. Preview reads for the first eight records are limited to offsets
0x0b82 through 0x1fff including the three preview bytes. The critical
section limits CPU preemption but cannot stop radio updates. All printing
takes place after leaving it. The time fields are ESP timer microseconds
and the 27-bit BLE base counter. The measured rate was 1,600 ticks/s.

### Observations on ESP32 revision 3.1

* The words 0200 0604 represent bytes 00 02 04 06 in memory. All evens
  through 78 precede all odds through 79. Decimal 74 is byte 37 at
  0x3ffb0065. A six-bit mask loses its high bit. The last byte 79 has
  no confirmed role.
* The table and all 16 candidate records stayed constant over 28 samples.
  The first words of records 3 through 15 advanced by 0x26 per record.
  These data do not establish that the records contain active audio TX
  pointers or that the table is a time-ordered hopping sequence. A five
  second sampling interval also misses short-lived radio activity.
* The same bytes were present during inquiry in QEMU, without a speaker.
  QEMU can check initialization and table layout. Actual radio pairing
  and playback were tested on hardware.
