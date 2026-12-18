# Grey Lab Speaker

This original ESP32 example advertises its own lab identity and accepts Classic A2DP audio. The Bluetooth controller runs dual mode. Bluedroid owns HCI, handles discovery, pairing, SDP and AVDTP, and decodes SBC. The ESPeranto callback counts PCM bytes and discards the data. AVRCP controller negotiation is enabled. There is no playback, microphone, recording or remote control UI. Do not start the standalone VHCI examples alongside this one.

Build from this folder in ESP-IDF 5.5.3 with `idf.py -DIDF_TARGET=esp32 build`. Flash with `idf.py -p /dev/ttyUSB0 flash monitor`. Select **Grey Lab Speaker** in your phone's Bluetooth settings and play audio. At 115200 baud look for authentication status 0, connection 2 and increasing PCM counts. This headless lab sink uses NoInputNoOutput pairing. It remains discoverable while powered and stores Bluetooth bonds in NVS. Turn it off when the test ends.

## Listen with HackRF

The separate nonconnectable advertisement is a signpost for the SDR. Classic pairing and audio use other channels. This capture cannot establish that A2DP is streaming.

Use the repository's [receiver build instructions](../../hackrf-sniff/UPSTREAM.md). In a shell set RX to the path to the freshly built btle_rx and GREY to the Bluetooth MAC printed at boot. From this folder run

```sh
timeout -s INT -k 2 8 "$RX" -j -Q -T 2 -F "$GREY" -l 16 -g 8 -c 37 -s speaker.pcap >speaker.log
python3 check_capture.py speaker.log "$GREY"
wireshark speaker.pcap
```

The timeout normally exits 124. Channel 37 is 2402 MHz. The filters select nonconnectable advertisements from this board. Use Wireshark filter `btcommon.eir_ad.entry.device_name == "Grey Lab Speaker"`.

The verified HackRF PCAP had 21 exact matches and no malformed frames. Here is the first packet after dewhitening with the address redacted. These are capture-order bytes. Wireshark displays the CRC in its decoded bit order.

```text
d6 be 89 8e           advertising access address
02 1b                 ADV_NONCONN_IND, 27 bytes
xx xx xx xx xx xx     public advertiser address, least significant byte first
02 01 02              flags
11 09                 complete local name, 16 name bytes
47 72 65 79 20 4c 61 62 20 53 70 65 61 6b 65 72
47 53 d0              received CRC for the original unredacted frame
```

The application supplies the 21 bytes from the flags through the name. The controller adds the address, header and link-layer framing. The PCAP contains the decoded link-layer packet and receiver metadata, without the preamble or raw IQ samples.

## Observe a phone connected to this Grey

With the Grey speaker firmware running, close your serial monitor. From this example directory run the following in a Python environment with pyserial installed. Use fresh output filenames. The bridge resets the Grey and timestamps events on serial arrival.

```sh
python3 ../hci_capture/bridge.py /dev/ttyUSB0 trial.pcap --speaker --seconds 120 2>trial.log
wireshark trial.pcap
```

Connect to Grey Lab Speaker, play for ten seconds, disconnect and reconnect. The phone must select the Grey as its media output. The observer sees the Grey's own controller events. It cannot observe an unrelated phone-to-speaker link.

The example links a wrapper around ESP-IDF 5.5.3's VHCI callback registration. Each incoming packet is forwarded to Bluedroid. The observer counts incoming ACL packets and their payload bytes across handles. It does not retain ACL contents or link keys. A bounded queue exports selected inbound HCI events (hex 03, 04, 05, 06, 08, 12, single-handle 13, 14, 16, 17, 31, 32, 33 and 36). These can include peer addresses and a confirmation number. Keep logs private. Link key notifications and ACL contents are excluded. In Wireshark use `bthci_evt.code != 0x13` to hide the frequent completion events. Those events report host flow control. They do not identify a TX descriptor bit or prove that a particular RF packet was acknowledged.

OBS contains cumulative event, ACL and PCM counts. A rising ACL count can be signaling alone. A rising PCM count confirms audio reached the decoder output. Drops counts missed status exports, not radio losses. FREQ prints the first 80-byte sample and any observed differences during polling at about 100 ms. Short-lived changes between samples can be missed. This window is distinct from the per-connection adaptive channel map.

Run `python3 summarize.py trial` to summarize trial.log and trial.pcap. The report counts each event type per connection handle. A handle can be reused after disconnect and does not identify a device. For events 06 and 08, status zero indicates success. For 08 the extra byte 01 means encryption enabled. For 05 the extra byte is the disconnection reason. Event 13 counts notifications, which may cover multiple transmitted packets.

In our first test the Grey received 184 ACL packets with 2807 payload bytes. Four authentication and four encryption-change events succeeded across two handles. No PCM arrived. A repeat with AVRCP enabled exposed A2DP open failure status 2 (BTA_AV_FAIL_SDP in ESP-IDF 5.5.3). The peer's required audio service was not established. These observations cannot distinguish a newly created bond from authentication using an existing link key.

In the repeat, handle 0x80 was already connected when 0x81 appeared. Bluedroid reported an unavailable AV stream control block for the incoming AVDT connection. For an isolated audio test disable Bluetooth on other previously paired sources before resetting the Grey. No bond removal is necessary.

After 0x80 timed out, a new connection using 0x81 reached A2DP connected, negotiated SBC (codec 0), connected AVRCP and delivered PCM across a pause and resume. The full second run counted 2727 inbound ACL packets (1567124 payload bytes across handles), 6543360 decoded PCM bytes and zero status queue drops. The only FREQ output was the initial sample, identical to the first run. This confirms live endpoint reception without demonstrating passive RF tracking, an unpair operation or any specific hardware TX completion bit.

### Timing the start of reception

With the speaker observer enabled, FIRST_ACL marks the first nonempty inbound HCI ACL packet per handle, including signaling. FIRST_PCM marks the first nonempty decoder callback after each audio start event. The callbacks save the tick before the reporting task prints it. Divide tick by hz for seconds on the Grey RTOS time base. At 100 Hz the resolution is 10 ms. These are endpoint observations and cannot timestamp over-the-air reception. No remote audio or keys are included in these markers.

## Grey RX probe

Use a fresh dual-core sdkconfig for this build. The second core samples four
14-byte descriptors at exchange offset 0x2382 on the original ESP32 with IDF
5.5.3. RX_EDGE records time in microseconds, slot, previous and current link
words and raw words at +2 and +4. The sampler has blind intervals while it
prints. DMA can change the fields between reads. No audio is saved.

During playback and pause/resume we counted 1865 incoming ACL packets,
1109843 ACL payload bytes and 4638720 decoded PCM bytes. Across 8035 observed
transitions the first word toggled bit 15 while preserving its ring link.
One example was 2390 to a390 and back. Polling cannot establish who wrote
each edge or associate one pulse with one audio frame.

Filter Wireshark on `bthci_evt.code == 0x14` for Mode Change. Check status
zero and mode 2 (Sniff) or 0 (Active). In the serial log the idle link used
800 slots (500 ms), then returned to Active 10 ms before playback. After
pause it used 54 slots (33.75 ms). This is link power management.
