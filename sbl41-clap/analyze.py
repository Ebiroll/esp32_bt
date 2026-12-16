"""Summarize complete BTDM snapshots from a clap UART log."""
import re
import sys
from pathlib import Path

def captures(text):
    for block in text.split("BTDM us=")[1:]:
        stamp = re.match(r"(\d+) BLEbase=(\d+) mask=([0-9a-f]+) beats=(\d+)", block)
        rows = re.findall(r"^freq\[\d+\] ((?:[0-9a-f]{4} ){9}[0-9a-f]{4})", block, re.M)
        tx = re.findall(r"^tx\[\d+\] ((?:[0-9a-f]{4} ){3}[0-9a-f]{4})", block, re.M)
        if stamp and len(rows) == 4 and len(tx) == 16:
            table = b''.join(int(w, 16).to_bytes(2, 'little') for row in rows for w in row.split())
            yield int(stamp[1]), int(stamp[2]), int(stamp[4]), table, tuple(tx)

if __name__ == '__main__':
    data = list(captures(Path(sys.argv[1]).read_text(errors='replace')))
    if not data:
        sys.exit("No complete snapshots")
    print(f"{len(data)} snapshots, {len({x[3] for x in data})} tables, "
          f"{len({x[4] for x in data})} descriptor sets")
    for table in dict.fromkeys(x[3] for x in data):
        print("Bytes in memory order", *table)
        print("Decimal 74 offsets", [i for i, v in enumerate(table) if v == 74])
    for a,b in zip(data, data[1:]):
        dt = (b[0] - a[0]) / 1e6
        if dt <= 0 or dt > 6 or b[2] < a[2]:
            continue
        ticks = (b[1] - a[1]) & 0x7ffffff
        print(f"{dt:.3f}s  {ticks/dt:.1f} ticks/s  {60*(b[2]-a[2])/dt:.1f} BPM")
