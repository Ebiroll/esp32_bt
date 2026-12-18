# ESP32 Bluetooth experiments

[The ESP32 frequency table that never changed](docs/esp32-frequency-table.md) covers the QEMU timer fix and the [M5 Grey channel experiment](i_beacon/experiment/).

[ESP32 SDR Handheld Scanner with LCD](https://github.com/doctormord/ESP32-SDR-Handheld-scanner-with-LCD)
runs on the TTGO T-Display. Its waterfall shows 2.4 GHz activity including
Wi-Fi. For uninterrupted display updates, leave the serial spectrum polling
tool stopped. Use the separate [M5Stack Grey beacon](i_beacon/readme.md)
for a fixed channel 37 signal and the [BTLE host tools](hackrf-sniff/UPSTREAM.md)
for receiver experiments.

# Classic pairing in Wireshark

[hackrf-sniff/CLASSIC.md](hackrf-sniff/CLASSIC.md) decodes a fixed-channel
HackRF recording of a classic link (headers, plus CRC-verified plaintext
LMP and L2CAP payloads), merges the peripheral's HCI events and labels the
result with the `classic-link.lua` postdissector. Open a capture with

```sh
hackrf-sniff/view-classic.sh pairing-full.pcapng
```

or `wireshark -n -X lua_script:hackrf-sniff/classic-link.lua -r pairing-full.pcapng`.
To load it in every session, copy `hackrf-sniff/classic-link.lua` to
`~/.local/lib/wireshark/plugins/`. Filters: `classiclab.phase contains "SSP"`,
`btlmp`, `bthci_evt`.

# Sub directories

```
    server, We create an UART that sends single letters when connected 
    client , Requres a display(M5) as we select what device to connect to with the buttons.

    [hackrf-sniff](hack-rf) sniff. Sniffer software code from https://github.com/JiaoXianjun/BTLE
The major limitation of using HackRFOne as sniffer that it does not handle channel jumping so well.
This is another sniffer, however bandwidth might be a problem. It tunes the HACKRF to 2427.0
https://github.com/mikeryan/ice9-bluetooth-sniffer This has nice integration with wireshark. <BR>

    i_beacon, Simple iBeacon  

    The hci controller software Is from the examples direcory.
    $(HOME)/.platformio/packages/framework-espidf/examples/bluetooth/hci/controller_vhci_ble_adv

    [vci_ble_simulate](simulation), This is taken from qemu to allow simulation of the BLE controller over a socket.
    [esp32-bluetooth-golden-binary] HCI over UART.
```


# Bluetooth LE Channels
The Bluetooth LE system operates in the 2.4 GHz ISM band at 2400 - 2483.5 MHz. It uses 40 RF channels (each channel is 2 MHz wide). Channel 37,38 and 39 are advertiser channels.

![Alt text](BLEChannelHopping.png "BLE Channel Hopping")




The Idea was to go down a rabbit hole similar to this.
https://github.com/lupyuen/lupyuen.github.io/blob/master/src/wifi.md
[Read the article "Reverse Engineering WiFi on RISC-V BL602"](https://lupyuen.github.io/articles/wifi)
There are some really useful pointers and information in this.

![Alt text](frequencies-wifi.png "WiFi Frequencies")


https://docs.platformio.org/en/latest/boards/espressif32/m5stack-core2.html


https://tinygo.org/docs/reference/microcontrollers/machine/m5stack-core2/


## Controller logging

For a controller build exporting this internal symbol, set the level in
app_main before esp_bt_controller_init. Check the ELF first. The clap
build retained level 5 through enable and inquiry. Debug and verbose
produced the same messages up to the original assertion.

```c
extern int g_bt_plf_log_level;
g_bt_plf_log_level = ESP_LOG_VERBOSE;
```

[Earlier discussion](AI.md)

Logging enabled in the server program.


```
CO [29345], type 0, ts 29347, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29352, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29421], type 0, ts 29423, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29428, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29501], type 0, ts 29503, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29508, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29577], type 0, ts 29579, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29584, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29657], type 0, ts 29659, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29664, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29731], type 0, ts 29733, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29738, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29807], type 0, ts 29809, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29814, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29875], type 0, ts 29877, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29882, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [29947], type 0, ts 29949, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 29954, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30019], type 0, ts 30021, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30026, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30089], type 0, ts 30091, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30096, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30153], type 0, ts 30155, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30160, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30227], type 0, ts 30229, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30234, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30303], type 0, ts 30305, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30310, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30373], type 0, ts 30375, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30380, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30451], type 0, ts 30453, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30458, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30515], type 0, ts 30517, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30522, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30589], type 0, ts 30591, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30596, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30653], type 0, ts 30655, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30660, 0
BT BB INTR enabled!
CO First, elt 0x3ffce2d8
CO [30721], type 0, ts 30723, ap 0 0, cs 9, met 8
EE elt 0x3ffce2d8, ts 30728, 0
BT BB INTR enabled!
```


# Separate run 
```
 *** Sent Value: 74 ***
BT BB INTR enabled!
CO First, elt 0x3ffcab3c
CO [74281], type 4, ts 74283, ap 74283 363, cs 0, met 42
EE elt 0x3ffcab3c, ts 74284, 0
BT BB INTR enabled!
CO First, elt 0x3ffcab3c
CO [74329], type 4, ts 74331, ap 74331 362, cs 0, met 42
EE elt 0x3ffcab3c, ts 74332, 0
BT BB INTR enabled!
CO First, elt 0x3ffcab3c
CO [74377], type 4, ts 74379, ap 74379 361, cs 0, met 42
EE elt 0x3ffcab3c, ts 74380, 0
BT BB INTR enabled!
CO First, elt 0x3ffcab3c
CO [74425], type 4, ts 74427, ap 74427 360, cs 0, met 42
EE elt 0x3ffcab3c, ts 74428, 0
BT BB INTR enabled!
CO First, elt 0x3ffcab3c
CO [74473], type 4, ts 74475, ap 74475 359, cs 0, met 42
EE elt 0x3ffcab3c, ts 74476, 0
BT BB INTR enabled!
CO First, elt 0x3ffcab3c
CO [74521], type 4, ts 74523, ap 74523 358, cs 0, met 42
EE elt 0x3ffcab3c, ts 74524, 0
```

## Reading the controller logs

The two server captures above are BLE. The scheduler experiment below used
Classic Bluetooth inquiry in the ESP-IDF 5.5.3 clap player. Only the server
captures contain CO and EE. The Classic test verifies the shared event
arbiter and does not establish a numeric BLE event-type dictionary.

| Server observation | What it supports |
| --- | --- |
| Type 0, cs 9, met 8 | Variable spacing, with EE five ticks after ts. Consistent with advertising in this example. |
| Type 4, cs 0, met 42 | Six records spaced by 48 ticks, or 30 ms at 625 µs per tick. Consistent with periodic connection activity. |
| CO [74281], ts 74283 | Two ticks of scheduling lead time. A scheduled timestamp alone cannot establish RF airtime. |
| ap 74283 363 | Likely a coarse and fine anchor pair. The second value decreases to 358. Its units on this build remain unverified. |
| EE elt 0x3ffcab3c, ts 74284, 0 | Repeated pointer and a timestamp one tick after the target. Neither a TX payload address nor a successful packet acknowledgment can be inferred. |
| BT BB INTR enabled! | In the clap ELF, r_rf_btdm_bb_intc_init prints this after writing 0x3ff510f8. It gives no packet count. |

The [DA14580 link-layer header](https://github.com/yangchengxcy/da14580/blob/4e1c300/xcy_gump/src/ip/ble/ll/src/controller/lld/lld_evt.h#L141-L190)
stores anchor base time and fine time together and has a separate event
counter. This is a useful analogy across RivieraWaves implementations.
Offsets, cs, met, the trailing EE value and the exact CO/EE expansions
still need verification against the logging function in the server build.

The application reported sending 74. That alone cannot locate a buffer.
The byte 0x4a already occurs at offset 37 in the 80-byte table at
0x3ffb0040 before discovery. Index 363 is outside that table. To identify
a payload pointer, vary a multi-byte marker between sends and correlate
buffer contents with queue ownership, length and completion. See the
[clap player captures](sbl41-clap/README.md) for the unchanged candidate rows.

## Classic inquiry in QEMU

The [Codeberg controller notes](https://codeberg.org/oHn017ss3ad1/qemu-esp32-wireless/src/branch/main/docs/ESP32_BLE_CONTROLLER_INTERNALS.md)
and [emulator patch](https://codeberg.org/oHn017ss3ad1/qemu-esp32-wireless/src/branch/main/patches/qemu-9.2.2)
at a94119a suggested the wait-list and timer checks. These addresses are
specific to the tested ESP32 v3 ROM and clap ELF. Resolve symbols again
when changing builds.

1. Break at r_ea_elt_insert (0x400878d8) and ea_prog_timer (0x40014f88).
   Read the pointer at 0x3ffb80ec. In the example it was 0x3ffbc544.
2. ROM instructions at 0x40014f9e and 0x40014fa0 load a 32-bit anchor
   at element +0x08 and an unsigned byte at +0x19. The first candidate
   is (anchor - margin) & 0x07ffffff. Other queued work can alter it.
3. Enable ESP32_BT_TRACE=1 in the modified emulator. Watch 0x3ff710b8
   for the target, 0x3ff7100c for the mask and 0x3ff71018 for ACK.
   In this run the anchor was 3936 and the margin was 2.

```text
BT slot=3933 FINETGT=0x00000f5e
BT slot=3933 INTCNTL=0x0003ca02
BT slot=3934 FINETGT expired target=3934 mask=0x3ca02
BT slot=3934 INTCNTL=0x0003c802
```

The ROM writes the target in full slots and enables Classic bit 9.
The level-4 handler checks DPORT 0x3ff000ec with mask 0xc0. Source 6
carries the Classic interrupt. After service, the head was zero and
0x3ffb8100 held 0x3ffbc544. This is evidence of scheduler promotion.
The event remained active at the next sample. Radio completion and
speaker discovery remain unverified.

When a deadline is already due, ea_prog_timer checks that bit 9 is
already enabled at 0x400150a0. A clear bit on that path triggers ea.c
line 497. The ROM time reader at 0x400158d4 adds one to CLK >> 1 when
FINECNT is at most 105. Timing near the boundary matters. Record the
clock and target together before diagnosing a missing mask write.

# Useful resources.

https://www.youtube.com/watch?v=q4CxE5P6RUE


https://github.com/espressif/esptool/blob/master/flasher_stub/ld/rom_32.ld


https://randomnerdtutorials.com/esp32-ble-server-client/


https://www.scribd.com/document/741218511/RSL10-Hardware-Reference
