# The ESP32 frequency table that never changed

*What a Bluetooth speaker, two ESP32 boards and a HackRF taught me about emulating a radio controller in QEMU*

<!-- Insert opening photo here, above the caption. -->
*My bench setup. The M5Stack Grey sends a test beacon and the HackRF One listens at 2402 MHz.*

I thought I had found the byte I was looking for.

I had sent the decimal value 74 through a Bluetooth serial example. Later, while studying a dump of the ESP32 Bluetooth controller’s memory, I found 74 at address `0x3FFB0065`. In hexadecimal that’s `0x4A`, the letter J.

There was one problem. I could find the same byte before the radio had even started discovery.

That coincidence suggested a better experiment. What would happen if I deliberately changed the frequency on which an ESP32 transmitted, verified the change with a second radio, and watched that memory at the same time?

## A Bluetooth test I could hear

I work on [a fork of QEMU that emulates the ESP32](https://github.com/Ebiroll/calib). One of my test boards is a LilyGO TTGO T-Display. I could boot a copy of its flash in QEMU, draw on the simulated LCD and exercise the buttons. With Bluetooth, the application could start and still get stuck somewhere inside the controller.

I wanted a test with an obvious sign of progress. I used an ESP32 as a Bluetooth Classic audio source, connected it to an SBL 4.1 A1 speaker and played a [clap sample from xdrum](https://github.com/Ebiroll/xdrum/tree/main/samples) at 120 beats per minute.

At 44,100 audio frames per second, that’s one clap every 22,050 frames. Every five seconds I expected ten more beats. I could hear it working while I watched the serial output.

Here’s a short excerpt from a later run on the M5Stack Grey.

```text
BTDM us=21996443 BLEbase=34229 mask=0003ce02 beats=0
BTDM us=26991081 BLEbase=42226 mask=0003cc03 beats=10
BTDM us=31993844 BLEbase=50230 mask=0003cc03 beats=20
```

Over 44 intervals the firmware counted 440 beats in 219.997 seconds. That gives 120.001 BPM at the audio callback. The controller counter advanced at about 1,600 ticks per second. Each tick lasted roughly 625 microseconds.

The beat counter tells me how quickly the ESP32 supplied audio to the encoder. Measuring the speaker’s acoustic timing would require a microphone.

## Two kinds of Bluetooth

The speaker uses Bluetooth Classic and A2DP, the profile for streaming audio. My beacon uses Bluetooth Low Energy, or BLE. Both operate in the 2.4 GHz band, but they use different channel plans and procedures.

Bluetooth Classic has 79 basic RF channels spaced 1 MHz apart. A connection can use adaptive frequency hopping to avoid some channels. The central device’s clock and address contribute to the basic hop selection. You can see the algorithm in the [Bluetooth Baseband Specification, section 2.6](https://www.bluetooth.com/wp-content/uploads/Files/Specification/HTML/Core-61/out/en/br-edr-controller/baseband-specification.html).

BLE has 40 RF channels spaced 2 MHz apart. Three primary advertising channels are particularly convenient for experiments. A legacy advertiser can select one, two or all three through its [advertising channel map](https://www.bluetooth.com/wp-content/uploads/Files/Specification/HTML/Core-54/out/en/host-controller-interface/host-controller-interface-functional-specification.html).

Before I tried to decode packets, I wanted to see the room.

## What the waterfall could tell me

I put [doctormord’s handheld SDR scanner](https://github.com/doctormord/ESP32-SDR-Handheld-scanner-with-LCD) on the T-Display. It uses the ESP32’s Wi-Fi receiver to sample radio energy. I connected the speaker from my phone, played music, paused it and switched the speaker off.

![A heatmap of 64 frequency bins above a chart of detector hits during the speaker test](speaker-spectrum.png)

*Each column represents a roughly one-second measurement. The labels show the planned sequence. I didn’t record exact button-press times.*

The median detector count rose from 228 hits per window in the first quiet period to 617 during the music period. It fell to 154 during the planned pause and 155 after power-off. A hit means that one frequency bin exceeded the median for its time slice by more than 15 dB. A single transmission can affect several bins.

That last pair of numbers is my favorite result from the waterfall. With this detector, I could barely distinguish a paused speaker from a powered-off one. Wi-Fi and other nearby radios contributed to the picture too. To identify a transmission, I needed a packet I could recognize.

## One address, four channel maps

Table

  Ix | Mod | Freq |
| --- | --- | --- |
| 0 | 0 | 2402 MHz |
| 37 | 74 | 2476 MHz |
| 39 | 78 | 2480 MHz |
| 40 | 1 | 2403 MHz |
| 78 | 77 | 2479 MHz |
| 79 | 79 | Outside the basic index range |


| Transmitter | HackRF tuned to | Exact matches |
| --- | --- | --- |
| BLE 37 | 2402 MHz | 8 |
| BLE 38 | 2426 MHz | 7 |
| BLE 39 | 2480 MHz | 10 |
| Stopped | 2480 MHz | 0 |


Map	37 · 2402 MHz	38 · 2426 MHz	39 · 2480 MHz
0x01	30	0	0
0x02	0	33	0
0x04	0	0	31
0x07	31	34	30


I left the scanner on the TTGO and moved the beacon to an M5Stack Grey. I used a non-connectable BLE advertisement carrying a known iBeacon-format payload. I kept its public address, UUID, major and minor constant.

The important line for the first run was just this.

```cpp
params.channel_map = ADV_CHNL_37;
```

I set the nominal advertising interval to 100 ms. The [BLE Link Layer specification](https://www.bluetooth.com/wp-content/uploads/Files/Specification/HTML/Core-54/out/en/low-energy-controller/link-layer-specification.html) adds a random delay of up to 10 ms for this type of advertising. A receiver should therefore see some variation even when the firmware asks for a fixed interval.

I used a HackRF One with [Jiao Xianjun’s BTLE tools](https://github.com/JiaoXianjun/BTLE). My first sweep came back empty. I tried the project’s recommended 4,096-byte USB transfer buffer in a separate build of libhackrf. I also turned the gain down. With 16 dB LNA gain, 8 dB VGA gain and the amplifier off, I could repeatedly decode the beacon.

For each map I tuned the HackRF to each frequency for four seconds. I counted a packet only if its CRC passed and its advertising type, address and complete payload matched the Grey.

| Map | 37 · 2402 MHz | 38 · 2426 MHz | 39 · 2480 MHz |
| --- | ---: | ---: | ---: |
| 0x01 | 30 | 0 | 0 |
| 0x02 | 0 | 33 | 0 |
| 0x04 | 0 | 0 | 31 |
| 0x07 | 31 | 34 | 30 |

**All 189 valid matches were on enabled channels.** I could move the beacon from one end of the band to the other without changing its address.

The HackRF listened to one frequency at a time. Those last three counts came from separate windows. They don’t tell us whether we received three copies of any particular advertising event.

## Back to the mysterious 74

While the HackRF listened, the Grey sampled 80 bytes of exchange memory starting at `0x3FFB0040`. Reading them in byte order revealed a pattern that was easy to miss in a dump of 16-bit words.

```text
 0   2   4   6   8  ...  72  74  76  78
 1   3   5   7   9  ...  73  75  77  79
```

Offset 37 is the 38th entry in the even-numbered row. Twice 37 is 74. There was my letter J.

**All 96 complete table snapshots were identical across the four maps.** The same pattern also appeared during Classic audio playback. In QEMU I watched it go from zeros to the full pattern during controller initialization, before discovery.

The first 79 entries follow the even-then-odd register bank ordering described in the Classic specification. The trailing 79 remains unexplained. I wouldn’t label it a usable Classic channel or assume that BLE consults this table for every advertisement.

What we established is narrower and useful. Reading this memory repeatedly won’t tell us which of the three advertising frequencies the Grey selected. The table stayed still while the radio moved.

## Getting QEMU past a timer assertion

The most useful debugging switch came from an old ESP32 example.

```cpp
extern int g_bt_plf_log_level;
g_bt_plf_log_level = ESP_LOG_DEBUG;
```

I set it before controller initialization in a build that exported the symbol. It’s an internal variable, so check the firmware ELF first. In the clap test it exposed controller diagnostics and helped me follow the failure during Classic inquiry.

```text
ASSERT_ERR(bt_intcntl_finetgtintmsk_getf() == 1), in ea.c at line 497
```

The [RivieraWaves controller research on Codeberg](https://codeberg.org/oHn017ss3ad1/qemu-esp32-wireless/src/branch/main/docs/ESP32_BLE_CONTROLLER_INTERNALS.md) suggested where to look for the scheduler’s waiting and executing events. I checked the offsets against the ESP32 ROM and the application’s own linked code. That distinction matters. In this build, the firmware used an IRAM implementation of event insertion at `0x400878D8` even though the ROM also contained a function with that name.

I followed one event from insertion into the ROM’s `ea_prog_timer` routine at `0x40014F88`. The scheduler read an anchor of 3936 from offset `+0x08` and a programming margin of two from `+0x19`. It wanted an interrupt at slot 3934.

QEMU was discarding the write to the target register at `0x3FF710B8`.

Implementing that register exposed a second problem. The interrupt handler checked the DPORT source status at `0x3FF000EC`. Unless it could see source 6 pending, the firmware had no reason to service the Classic controller.

There was a third problem hiding in the clock. The ROM time reader adds a slot when the fine counter is 105 or lower. My first countdown reached that threshold twice per slot. Sometimes the firmware thought its deadline had already arrived. It then took a path that expected the timer interrupt to be enabled already.

I changed the model to count down once per 625 µs slot, schedule the programmed target, and expose the pending interrupt until the guest acknowledged it. Here’s the resulting trace.

```text
BT slot=3933 FINETGT=0x00000f5e
BT slot=3933 INTCNTL=0x0003ca02
BT slot=3934 FINETGT expired target=3934 mask=0x3ca02
BT slot=3934 INTCNTL=0x0003c802
```

The difference between those masks is `0x200`, bit 9. The firmware set it and cleared it itself. Then the pointer `0x3FFBC544` disappeared from the wait-list head and appeared in the executing slot.

That pointer moving was the moment I trusted the fix.

## Checking the model against the air

On the physical Grey I recorded 461 observations of changing queued anchors. The median spacing was 105 ms. The programming margin was two ticks, just as in the emulator trace.

There’s a timing trap here too. By the time the serial monitor saw the queue change near a packet, the queue already appeared to describe the next event. I matched each packet to the preceding anchor and compared **intervals**. Across the six windows with matching packets, the median absolute difference in each window ranged from 0.34 to 0.74 ms.

That’s a useful consistency check. I chose the alignment after looking at the data. USB buffering, polling and host timestamps prevent us from claiming that we measured the exact moment the radio keyed up.

Five consecutive QEMU boots passed the old assertion. The [QEMU changes and regression tests](https://github.com/Ebiroll/calib/commit/fdc248acb6) cover the clock, timer, masks, acknowledgment and rollover. In a longer run the event stayed in the executing slot. Classic inquiry still needs a completion path, and the Arduino beacon hit a separate FreeRTOS exception in QEMU. The decoded packets in this article came from the physical Grey.

## Can I see it on my phone?

Yes. Run the beacon firmware on the Grey. On Android, try [nRF Connect for Mobile](https://www.nordicsemi.com/Products/Development-tools/nRF-Connect-for-mobile). On iPhone, use an iBeacon ranging app that lets you enter a [proximity UUID](https://developer.apple.com/documentation/corelocation/clbeaconidentityconstraint).

```text
UUID   87b99b2c-90fd-11e9-bc42-526af7764f64
Major  1
Minor  37
```

The packet contains no device name. It doesn’t accept connections, so looking for it in Bluetooth pairing settings can be frustrating. I’d start with all three channels enabled to make discovery easier, then switch to channel 37 for the SDR experiment.

## The next question

I started out looking for a byte. I ended up with a more useful question for the emulator. What tells the scheduler that the radio has finished an event and the next one can begin?

I now have two ways to check the answer. I can watch the event pointer in RAM and listen for a packet on the air. When the two disagree, I know where to start looking.

[Experiment source, build instructions and measurements](https://github.com/Ebiroll/esp32_bt/tree/m5-grey-beacon/i_beacon/experiment) · [Clap player and controller snapshots](https://github.com/Ebiroll/esp32_bt/tree/m5-grey-beacon/sbl41-clap)
