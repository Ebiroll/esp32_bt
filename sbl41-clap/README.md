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
layout. Current preview reads use the third word (txdataptr), a candidate for Classic. Historical logs used the first word. Reads for the first eight records are limited to offsets
0x0b82 through 0x1fff including the three preview bytes. The critical
section limits CPU preemption but cannot stop radio updates. All printing
takes place after leaving it. The time fields are ESP timer microseconds
and the 27-bit BLE base counter. The measured rate was 1,600 ticks/s.

## What the dumps show

**The audio callback kept a steady 120 BPM while the sampled exchange RAM
stayed unchanged.** All 208 bytes also matched QEMU during inquiry, before
the emulator had a speaker connection. These regions appear to contain
initialization data. They cannot tell us which channel carried a particular clap.

This analysis uses the first 42 complete snapshots of the ESP32 revision 3.1
run with ESP-IDF 5.5.3 and the SBL 4.1 A1. The log continued growing after
the analysis window. The measurements below use the timestamps and counters
from the same two endpoints.

| Counter | First snapshot | Snapshot 42 | Change |
| --- | ---: | ---: | ---: |
| ESP timer (µs) | 8,422,813 | 213,421,473 | 204,998,660 |
| BLE base ticks | 12,483 | 340,485 | 328,002 |
| Clap starts supplied to the encoder | 0 | 410 | 410 |

Each of the 41 intervals contained exactly ten clap starts. Dividing 410
by 204.998660 seconds and multiplying by 60 gives **120.001 BPM**.
The snapshots were 4.990 to 5.010 seconds apart. Small variations in the
per-interval BPM reported by the script reflect that timing variation.
Audio timing follows the PCM frame count. These counters cannot measure
dropped radio packets, speaker latency or acoustic timing.

The base counter advanced at **1,600.02 ticks/s**, consistent with one
tick per 625 µs. This is the field named `BLEBASETIMECNT` in the header.
The audio link used Bluetooth Classic. The counter name alone says
nothing about which transport carried the audio.

### Decoding the 80 bytes at 0x3ffb0040

The UART prints 40 little-endian 16-bit words. Split each word into its
low byte followed by its high byte to recover memory order.

| Byte offsets | Values in decimal | Rule for byte index i |
| --- | --- | --- |
| 0–39 | 0, 2, 4, …, 76, 78 | 2 × i |
| 40–79 | 1, 3, 5, …, 77, 79 | 2 × (i − 40) + 1 |

For example, word 18 is `0x4a48`. Its two bytes are 72 and **74**, placing
decimal 74 at offset 37 (`0x3ffb0065`). Applying `word & 0x3f` returns 8
for that word. It discards the entire second byte and the upper two bits
of the first. Decimal 74 and hexadecimal `0x74` are different values.

All 42 captures contained the same permutation of 0 through 79. This
supports a lookup-table interpretation. It does not establish that every
byte represents a usable RF channel, what the last byte means, or how the
controller selects a channel over time.

### What the candidate TX records contain

At `0x3ffb05ac` the header suggests an eight-byte stride. With that
interpretation the same 16 records appeared in every capture.

| Records | Word 0 | Word 1 | Word 2 | Word 3 |
| --- | --- | --- | --- | --- |
| 0–1 | 0000 | 0000 | 0000 | 0000 |
| 2 | 0000 | 0000 | 8000 | 0000 |
| 3–15 | 09a8, 09ce, …, 0b70 | 0000 | 8000 | 0000 |

Word 0 increases by `0x26` (38 bytes) between successive records starting
at record 3. This spacing describes the **values** stored in the records.
The records themselves are eight bytes apart. Even the largest value,
`0x0b70`, falls below the preview threshold `0x0b82`. That explains the
absence of payload previews. The dumps do not validate the proposed
`txptr` and `txdataptr` semantics.

Five seconds is exactly ten beats, so repeated sampling may catch the
same playback phase. To look for transient changes, compare a silent
connection with playback and stagger captures relative to the beat.
Keep the raw bytes and check whether any changed words track stream
start, suspension and resumption before treating them as pointers.

### Controller state and simulator limits

The board discovered the speaker at 3.855 s, connected at 8.935 s and
reported streaming at 8.965 s on the ESP-IDF log clock. The hardware
and QEMU cold boots agreed on the following register reads.

| Stage | BTCNTL | BTVERSION | BTINTCNTL | BTINTSTAT |
| --- | --- | --- | --- | --- |
| Before initialization | 00000000 | 00000000 | 00000000 | 00000000 |
| Initialized | 0000710c | 08000b00 | 0003c802 | 00000000 |
| Enabled | 00007107 | 08000b00 | 0003c802 | 00000000 |

On hardware, `BTINTCNTL` was `0003ce02` at connection. During streaming
38 snapshots showed `0003cc03` and four showed `0003ce02`. Only bits 9
and 0 differ (`XOR = 0x201`). This register is an interrupt mask. It
does not count interrupts or identify a radio channel.

The QEMU memory dump matched both complete regions byte for byte.
However, its UART log recorded two `bt_intcntl_finetgtintmsk_getf()`
assertions in `ea.c` at line 497 and software resets during inquiry.
It never reported an A2DP connection. Matching the memory layout and
startup registers is useful evidence for the header, but it does not
validate the controller scheduler or the audio link.

### Reproduce the comparison

In the QEMU monitor, capture these two physical memory ranges to a text
file. Keep the address and four hexadecimal words on each output line.

```text
xp /20wx 0x3ffb0040
xp /32wx 0x3ffb05ac
```

With the local test artifacts, run

```sh
python3 analyze.py build/test-results/live.log --limit 42 --qemu build/test-results/table-final.log
```

Omit `--limit` to include later snapshots. Omit `--qemu` for hardware
alone. Raw logs remain local because they can include device addresses.
