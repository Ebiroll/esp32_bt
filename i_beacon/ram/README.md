# Following a Grey advertisement from RAM to the antenna

On an original ESP32 M5Stack Grey, 36 snapshots across 12 batches contained **one identical 80-byte table**. In the first seven batches the HackRF received **71 CRC-valid packets** matching the selected channel, PDU type, length, advertiser address and exact data. See [summary.csv](summary.csv). Blank counts mean no RF capture. The all-channel run listened on 37 only. Counts depend on reception and do not measure transmission rates.

## Crafting an advertisement

Change the name passed to request() in [ram_probe.cpp](../main/ram_probe.cpp). The probe uses the ESP-IDF raw GAP advertising data API. For Grey-A74 the application supplies these 13 bytes.

```
02 01 04  09 09 47 72 65 79 2d 41 37 34
```

Each field starts with the number of following bytes, including its type. The first field contains Flags. The second contains type 09 (Complete Local Name) and eight ASCII bytes. This layout leaves 26 name bytes in the 31-byte legacy limit. The stack and radio supply the PDU header, advertiser address and link-layer framing. Use a BLE scanner on a phone to look for Grey-A74. This beacon does not accept connections.

## Memory map on this build

Offsets are hexadecimal relative to 0x3FFB0000. Read little-endian bytes, including across word boundaries. These are observations from one firmware build. Avoid writing to these addresses.

| Offset | Observed value | Interpretation |
|---|---|---|
| 0000 | 03e00012 | Upper half points toward candidate control block 03e0 |
| 0040–008f | 00 02 … 4e 01 03 … 4f | Even values then odd values, unchanged across all maps |
| 03e6 | 8e89bed6 | Advertising access address at control +6 |
| 03ea | 555555 | Advertising CRC initializer, three bytes |
| 03f0 | 00078027 at idle | Channel-related word at control +0x10 |
| 03f6 | 0620 | TX descriptor offset at control +0x16 |
| 0620 | 0620 | Possible self-link, unconfirmed |
| 0622 | 1302 or 1802 | Type 2 ADV_NONCONN_IND, length 19 or 24 including six address bytes |
| 0624 | 0b70 | Advertising data offset |
| 0b70 | 02 01 04 … | Flags and name fields, name starts at 0b75 |

Changing Grey-A74 to Grey-B29 changed the bytes while the length stayed constant. Grey-C53-Long added five bytes and the header became 1802. Switching back left a stale -Long suffix in RAM beyond the shorter length. The receiver saw only the short name. Following the descriptor explains the data better than assuming fixed payload locations such as 0b82.

## Why the table stayed still

A stable lookup table can serve many events. The controller can select a different entry or program the radio separately. Logical channel 37 is 2402 MHz, yet adding table[37] to 2402 gives 2476. Direct indexing by BLE channel fails here. ESPeranto uses similar relative fields at a different control base (043a for its ESP32 scan/test path) and edits table entry 39 in a special mode. That does not establish how ordinary advertising selects a frequency.

The W command records changes for up to 340 ms before printing. Columns are elapsed microseconds, active pointer at 3ffb8100, then words at offsets 03e0, 03e4, 03f0 and 0620.

| Map | Enabled channels | Low byte at 03f0 observed |
|---|---|---|
| 1 | 37 | 27 → 25 → 27 |
| 2 | 38 | 27 → 26 → 27 |
| 4 | 39 | 27 |
| 7 | 37, 38, 39 | 27 |

For map 2 the pointer became 3ffcc808 at 53768 µs. The byte changed at 55266 µs, the pointer cleared at 55272 µs and the byte returned at 55278 µs. Slow dumps easily miss that 12 µs interval. The pointer was active for about 1.5 ms on a single channel and 2.8 ms on all three. This measures scheduler activity. RF airtime and the exact instant of tuning remain unknown. Maps 4 and 7 cannot be distinguished from that byte alone.

D also samples the candidate waiting-list head at 3ffb80ec. In the earlier capture the pointed-to record had a possible time anchor at +8 and callback-like words at +1c, +20 and +24. The first matched r_lld_evt_schedule in that build. The pointer is checked again after copying, but hardware can change fields during a dump. Recheck symbols after rebuilding.

## Repeat the test

From i_beacon build with `pio run -e m5-grey-ram`. With this firmware installed use 115200 baud. Send 1, 2, 4 or 7 to choose the map and reset the name to A. Send A, B or C to change only the name. Wait for READY after each change. Send D for a snapshot or W for transitions.

For automated capture install pyserial and use the repository's HackRF btle_rx with a known test board address. Close the serial monitor first. The script resets the board and creates a new private capture directory. Keep raw RAM and radio logs local.

```sh
python3 ram/measure.py /dev/ttyUSB0 "$GREY_MAC" /tmp/grey-trial "$BTLE_RX"
python3 ram/verify.py /tmp/grey-trial
```
