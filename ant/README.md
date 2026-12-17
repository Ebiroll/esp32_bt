# ANT examples with ESPeranto

Build from an activated ESP-IDF 5.5.3 shell. Pick ant_rx, ant_tx or ant_scan, and esp32, esp32c3 or esp32s3. Use a separate configuration per chip so the older downloaded sdkconfig is left intact.

```sh
cd ant_rx
chip=esp32
idf.py -B "build-$chip" -DIDF_TARGET="$chip" -DSDKCONFIG="$PWD/build-$chip/sdkconfig" build
```

* ant_rx checks the example transmitter's device number 0xe81e and prints packets with CRC status.
* ant_tx is the supplied heart-rate simulator.
* ant_scan comes from the downloaded RCayre cross_protocols example. It reports candidate heart-rate device IDs using signal strength, length and device type. These are heuristic matches. The previous known-ID example remains in ant_scan/known_ids.c outside the build.
* [ble_beacon](ble_beacon/README.md) advertises Grey-A74 via standard VHCI commands.

The adjacent esperanto component builds ble_beacon.c, esperanto.c, hci.c and helpers.c. The downloaded radio_hooks.c is an alternative implementation with duplicate symbols. Leave it out of the build. include/radio_config.h owns the shared configuration types and declaration. The IDF 5 port omits the legacy PHY calibration override and rejects the obsolete jammer mode.

Build verification covers compilation and linking only. Before flashing, check the private function table indices, callback signatures and exchange memory offsets against the particular controller binary and ROM. Incorrect values can crash the controller or corrupt memory. The Grey advertising experiment uses a different controller mode and cannot validate these hooks.
