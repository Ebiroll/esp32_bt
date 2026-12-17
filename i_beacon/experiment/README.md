# Single-channel and three-channel beacon experiment

Read [the illustrated article](../../docs/esp32-frequency-table.md) or inspect
[the twelve four-second windows](channels.csv). The counts are CRC-valid
exact matches. Empty interval cells indicate no matching packet pairs.

## M5Stack Grey

The experiment used the original ESP32 Grey, PlatformIO Espressif32 6.13.0
and Arduino-ESP32 2.0.17. Check offsets against the linked controller
before changing firmware versions. The probe reads controller RAM while
the queue is live. It checks bounds and rechecks the head, but the reads
are not atomic. The ordinary m5-grey-ch37 firmware omits this polling.

From i_beacon, use the following commands after selecting the Grey port.
Uploading replaces the application currently on that board.

```sh
pio run -e m5-grey-probe
pio run -e m5-grey-probe -t upload --upload-port "$GREY_PORT"
```

For a phone test, open a 115200 baud serial terminal and send ASCII
`7` to advertise on all three channels. Send `1`, `2` or `4` to select
37, 38 or 39 alone. The payload's minor stays 37 for every setting.
The probe boots on 37. Close the serial terminal before automatic capture.

## Linux receiver

Use Python 3, pyserial, GNU timeout and the [merged receiver](../../hackrf-sniff/UPSTREAM.md).
We used the [upstream recommendation](https://github.com/JiaoXianjun/BTLE)
of a local libhackrf build with TRANSFER_BUFFER_SIZE set to 4096.
Set LD_LIBRARY_PATH to that library directory if needed. Set GREY_BLE to
the advertising address of your own board, in colon-separated hex.
Use a fresh output directory for each run. Logs contain device identifiers.

```sh
python3 experiment/capture.py "$GREY_PORT" "$GREY_BLE" run01 --rx ../hackrf-sniff/build/btle-tools/src/btle_rx
python3 experiment/compare.py run01
```

The capture helper records serial and receiver timestamps on one host.
It requests maps 1, 2, 4 and 7 in order, then restores map 1. The analysis
compares host packet intervals to the difference between preceding queue
anchors in 625 µs units. It assumes a short run without timer wrap or reset.
Its reported timing error is sensitive to missing transitions and host latency.
The published CSV was reproduced from the original capture with the
parameterized analyzer. The capture helper was adapted after that run.
