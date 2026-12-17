# ESP32 discovery capture for Wireshark

This ESPeranto example uses the dual-mode original ESP32 controller. It listens passively for BLE advertising reports with duplicate filtering and actively sends repeated Classic Bluetooth inquiries. It does not pair or connect. Use it with your own test devices. Stop the firmware by powering off or replacing it when finished. Do not combine with the beacon or ANT hooks.

Build here with ESP-IDF 5.5.3 using `idf.py -DIDF_TARGET=esp32 build`. Flash to the Grey and close any serial monitor. The bridge requires Python 3 and pyserial. Opening it resets the Grey. Use a new filename for each capture.

```sh
python3 bridge.py /dev/ttyUSB0 discovery.pcap --seconds 30
wireshark discovery.pcap
# Or stream live until stopped
python3 bridge.py /dev/ttyUSB0 - | wireshark -k -i -
```

The bridge saves standard HCI H4 packets with a four-byte direction header (pcap link type 201). Wireshark decodes these directly. The Broadcom H4BCM plugin requires proprietary diagnostic records for baseband and LMP decoding. The ESP32 does not supply those through this interface. Timestamps are host serial arrival times. Queue drops are reported on stderr. No raw RF channel, CRC, audio or connection traffic is reconstructed. Captures contain nearby addresses and names, so keep them private.

Useful display filters

* `bthci_evt.le_meta_subevent == 0x02` for BLE advertising reports
* `bthci_evt.code == 0x2f` for Classic extended inquiry results
* `btcommon.eir_ad.entry.device_name contains "SBL"` for named speaker reports

An absent name may mean the device was undiscoverable or omitted its name. Put the speaker in pairing mode and disconnect other hosts before testing.
