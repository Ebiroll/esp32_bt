"""Summarize one Grey speaker bridge log and the matching H4 PCAP."""
import argparse
from collections import Counter
from pathlib import Path
import struct

parser = argparse.ArgumentParser()
parser.add_argument("prefix", type=Path, help="path without .log or .pcap")
prefix = parser.parse_args().prefix
lines = prefix.with_suffix(".log").read_text().splitlines()
tables = [bytes.fromhex(line[5:]) for line in lines if line.startswith("FREQ ")]
expected = bytes(range(0, 80, 2)) + bytes(range(1, 80, 2))
events = Counter()
with prefix.with_suffix(".pcap").open("rb") as f:
    header = f.read(24)
    if len(header) != 24 or header[:4] != bytes.fromhex("d4c3b2a1") or int.from_bytes(header[20:], "little") != 201:
        raise ValueError("Expected Grey bridge H4 capture")
    while record := f.read(16):
        _, _, size, full = struct.unpack("<IIII", record)
        if not 7 <= size <= 262 or size != full:
            raise ValueError("Invalid record size")
        data = f.read(size)
        if len(data) != size or data[:5] != bytes.fromhex("0000000104") or data[6] != size - 7:
            raise ValueError("Invalid inbound event")
        code = data[5]
        if code in (5, 6, 8, 0x14) and size >= 10:
            handle = int.from_bytes(data[8:10], "little")
            events[(handle, code, data[7], data[10:].hex())] += 1
        elif code == 0x13 and size == 12 and data[7] == 1:
            handle = int.from_bytes(data[8:10], "little")
            events[(handle, code, None, "")] += 1

for line in lines:
    if line.startswith(("FIRST_ACL ", "FIRST_PCM ")):
        print(line)
print("Table reports including initial sample", len(tables))
print("Distinct tables", len(set(tables)), "first matches Grey pattern", tables[:1] == [expected])
print("Last counters", next((x for x in reversed(lines) if x.startswith("OBS ")), "unavailable"))
print("A2DP SDP failures", sum("BTA_AV_OPEN_EVT::FAILED status: 2" in x for x in lines))
for (handle, code, status, extra), count in sorted(events.items()):
    print(f"handle={handle:04x} event={code:02x} status={status} detail={extra} count={count}")
