"""Write H4 with direction (LINKTYPE_BLUETOOTH_HCI_H4_WITH_PHDR) to pcap."""
import argparse
import os
import struct
import sys
import time
import serial

parser = argparse.ArgumentParser()
parser.add_argument("port")
parser.add_argument("output", help="new .pcap file or - for stdout")
parser.add_argument("--seconds", type=float, default=0)
parser.add_argument("--speaker", action="store_true", help="show endpoint counters and status on stderr")
args = parser.parse_args()
os.umask(0o077)
s = serial.Serial(None, 115200, timeout=.5, exclusive=True)
s.port = args.port
s.dtr = s.rts = False
s.open()
out = sys.stdout.buffer if args.output == "-" else open(args.output, "xb")
out.write(struct.pack("<IHHIIII", 0xa1b2c3d4, 2, 4, 0, 0, 65535, 201))
out.flush()
s.rts = True
time.sleep(.12)
s.rts = False
start = time.monotonic()
try:
    while not args.seconds or time.monotonic()-start < args.seconds:
        line = s.readline().strip()
        if args.speaker and (line.startswith((b"OBS ", b"FREQ ", b"FIRST_", b"RX_", b"W (", b"E (")) or b"speaker: " in line):
            print(line.decode(errors="replace"), file=sys.stderr, flush=True)
        if line.startswith((b"drops", b"error")):
            print(line.decode(errors="replace"), file=sys.stderr)
        if not line.startswith((b"H4 T ", b"H4 R ")):
            continue
        try:
            h4 = bytes.fromhex(line[5:].decode("ascii"))
        except ValueError:
            continue
        rx = line[3:4] == b"R"
        header = 3 if rx else 4
        if len(h4)<header or h4[0] != (4 if rx else 1) or len(h4)!=header+h4[header-1]:
            continue
        packet = struct.pack(">I", rx) + h4
        sec, us = divmod(time.time_ns()//1000, 1000000)
        out.write(struct.pack("<IIII", sec, us, len(packet), len(packet))+packet)
        out.flush()
        if b"SBL 4.1 A1" in h4:
            print("Found SBL 4.1 A1", file=sys.stderr)
except KeyboardInterrupt:
    pass
finally:
    s.close()
    out.close()
