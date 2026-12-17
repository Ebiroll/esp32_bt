# Grey Lab Speaker

This original ESP32 example advertises its own lab identity and accepts Classic A2DP audio. The Bluetooth controller runs dual mode. Bluedroid owns HCI, handles discovery, pairing, SDP and AVDTP, and decodes SBC. The ESPeranto callback counts PCM bytes and discards the data. There is no playback, microphone, recording or AVRCP remote control. Do not start the standalone VHCI examples alongside this one.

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
