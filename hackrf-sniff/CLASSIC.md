# Classic Bluetooth decoder

`classic_rx` reads a fixed-channel recording from a known BR/EDR test link.
It is an offline companion to `btle_rx`. No radio library is required.

From hackrf-sniff build just the decoder and run its synthetic test.

```sh
cmake -S . -B build-classic -DCLASSIC_ONLY=ON
cmake --build build-classic
python3 btle-tools/src/classic-test.py build-classic/classic_rx
```

Alternatively use `cc -O3 -std=c11 btle-tools/src/classic_rx.c -o classic_rx`.

Use interleaved signed 8-bit I,Q at exactly 4 MS/s centered on the carrier.
Provide the known central's UAP followed by LAP (eight hex digits), the
logical transport address (1–7), and physical Classic RF channel (MHz minus
2402). For example, with synthetic address values and channel zero, run

```sh
build-classic/classic_rx lab.cs8 a4123456 1 0 lab.pcap >lab.csv
```

The optional PCAP output must be a new file. CSV times and PCAP timestamps
start at sample zero. Wireshark may display time relative to the first
decoded frame instead. The estimated preamble sample gives the recording
offset in complex samples. Multiply by two for the byte offset.

The decoder looks for the known channel access code, selects the best
symbol phase, majority-votes each triplet in the 54-bit header and checks
dewhitened candidates against the known UAP and LT_ADDR. A clean header
(at most six sync bit errors and six disagreeing triplets) must match
exactly one whitening seed. A noisier header, up to twelve sync errors, is
accepted only if the HEC passes with the seed predicted from the central
clock (CLK6..1 advances by one per 625 us slot) and the packet starts
within 30 us of a slot boundary. The 8-bit HEC alone cannot uniquely
determine the header. An incorrect LT_ADDR can still yield plausible
results. Check the transport address with the test endpoints when possible.

Basic Rate ACL payloads (DM1, DH1, DM3, DH3, DM5, DH5) are demodulated,
corrected with the (15,10) Hamming code where FEC 2/3 is used, dewhitened
and CRC checked against the UAP. A payload is written only when its CRC
passes, and its pseudo-header then says CRC checked and passed and
plaintext, so Wireshark decodes LLID 3 as LMP and LLID 1/2 as L2CAP.
Encrypted payloads fail the CRC because encryption covers it. EDR
payloads (after an LMP packet type table switch) use DPSK, which this
GFSK demodulator cannot read. Both stay header-only.

The PCAP uses linktype 255 (BR/EDR pseudo-header, 22 bytes, plus payload).
Use Wireshark filter `btbredr_rf.packet_header.type == 1` for POLL and
`btlmp` for decoded LMP. TYPE codes may have multiple meanings depending
on payload modulation. CSV columns llid, payload_bytes and
payload_fec_corrections are zero for header-only packets. There is no
decryption, audio reconstruction or hop tracking. Paging and inquiry use
different access codes. Missing detections and false positives are
possible. Exit status 3 means no accepted headers, 2 means invalid
arguments and 1 means I/O error.

Reference: Bluetooth Core Specification, Vol 2, Part B sections 6.3
through 6.5 and 7.

## Wireshark pairing and link timeline

Use the lab postdissector for a single known link with LT_ADDR 1, no
role changes, and serial logs identifying each local Bluetooth MAC.

```sh
python3 classic-link.py radio.pcap central.log peripheral.log timeline.pcapng \
    --power capture.power --align-hci
./view-classic.sh timeline.pcapng
```

For the command line, `tshark -2 -n -X lua_script:classic-link.lua -r
timeline.pcapng` gives two passes so cross-layer links can point forward.
To load the dissector in every Wireshark session instead, copy
classic-link.lua to ~/.local/lib/wireshark/plugins/. It only acts on frames
carrying this tool's annotations or HCI events.

The optional power file must be from the same run. Its first little-endian
double is the host monotonic timestamp of the first 10 ms power block.
The peripheral log needs host monotonic seconds followed by H4 R and hex
event bytes. Only selected inbound events are included. The log time is
when the host read the line, after printf and UART delay (up to about
60 ms here, in batches). --align-hci moves an event earlier only when the
decoded LMP proves it must have happened before a radio packet, for
example Connect Request before LMP_accepted(host_connection_req), and keeps
log order. The original time stays in the frame comment. Omit --power for
RF annotations alone. The output file must be new.

The Lua postdissector supplements the native BR/EDR and HCI dissectors.
It reads annotations from this tool's PCAPNG, leaves unrelated frames alone
and adds classiclab.central, classiclab.peripheral, classiclab.src,
classiclab.dst, classiclab.residual_us, classiclab.lmp (PDU name),
classiclab.initiator (from the LMP TID), classiclab.phase (link setup, SSP
IO capabilities, public key exchange, authentication stage 1, DHKey check,
link key authentication, encryption, L2CAP signalling),
classiclab.other_layer (nearest frame of the same phase on the other layer)
and classiclab.uart_delay_ms for aligned HCI events. Endpoint addresses come from
the logs. The lower 32 bits of the central must match the RF reference.
Direction is inferred from POLL and 625 us slot parity. Frames over 60 us
from the expected slot stay unlabeled. A change of roles or capture clock
discontinuity can invalidate this inference. Use bthci_evt for pairing and
btbredr_rf for radio data. Link keys are excluded, but the decoded SSP
exchange includes public keys, nonces and DHKey checks.
