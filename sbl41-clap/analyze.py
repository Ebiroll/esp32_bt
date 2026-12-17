"""Summarize BTDM snapshots and optionally compare QEMU monitor memory."""
import argparse
from collections import Counter
import re
from pathlib import Path


def rows(block, name, count, width, stride):
    pattern = rf"^{name}\[(\d+)\] ((?:[0-9a-f]{{4}} ){{{width-1}}}[0-9a-f]{{4}})(?= |$)"
    found = re.findall(pattern, block, re.M | re.I)
    if [int(i) for i, _ in found] != list(range(0, count * stride, stride)):
        return None
    return b"".join(int(w, 16).to_bytes(2, "little")
                    for _, line in found for w in line.split())


def captures(text):
    for block in text.split("BTDM us=")[1:]:
        stamp = re.match(r"(\d+) BLEbase=(\d+) mask=([0-9a-f]+) beats=(\d+)", block)
        table = rows(block, "freq", 4, 10, 10)
        tx = rows(block, "tx", 16, 4, 1)
        if stamp and table and tx:
            yield int(stamp[1]), int(stamp[2]), int(stamp[4]), table, tx, stamp[3]


def monitor_dump(path):
    memory = {}
    for line in path.read_text(errors="replace").splitlines():
        match = re.match(r"^(?:0x)?([0-9a-f]+):((?:\s+0x[0-9a-f]{8})+)", line, re.I)
        if match:
            start = int(match[1], 16)
            for i, word in enumerate(match[2].split()):
                memory[start + 4*i] = int(word, 16).to_bytes(4, "little")
    try:
        return b"".join(memory[base + 4*i] for base, n in
                        [(0x3ffb0040, 20), (0x3ffb05ac, 32)] for i in range(n))
    except KeyError as exc:
        raise SystemExit(f"Missing QEMU word at {exc.args[0]:#x}") from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--limit", type=int)
    parser.add_argument("--qemu", type=Path)
    args = parser.parse_args()
    data = list(captures(args.log.read_text(errors="replace")))
    if args.limit is not None and not 1 <= args.limit <= len(data):
        parser.error(f"Choose a limit from 1 to {len(data)} complete snapshots")
    data = data[:args.limit]
    if not data:
        raise SystemExit("No complete snapshots")
    print(f"{len(data)} snapshots, {len({x[3] for x in data})} tables, "
          f"{len({x[4] for x in data})} descriptor sets")
    print("Interrupt masks", dict(Counter(x[5] for x in data)))
    for table in dict.fromkeys(x[3] for x in data):
        print("Bytes in memory order", *table)
        print("Decimal 74 offsets", [i for i, v in enumerate(table) if v == 74])
    intervals = []
    for a, b in zip(data, data[1:]):
        dt = (b[0] - a[0]) / 1e6
        if dt <= 0 or dt > 6 or b[2] < a[2]:
            continue
        ticks = (b[1] - a[1]) & 0x7ffffff
        beats = b[2] - a[2]
        intervals.append((dt, ticks, beats))
        print(f"{dt:.3f}s  {ticks/dt:.1f} ticks/s  {60*beats/dt:.1f} BPM")
    if intervals:
        seconds, ticks, beats = map(sum, zip(*intervals))
        print(f"{len(intervals)} intervals, {seconds:.6f}s, {ticks} ticks, "
              f"{beats} beats, {ticks/seconds:.2f} ticks/s, {60*beats/seconds:.3f} BPM")
    if args.qemu:
        reference = monitor_dump(args.qemu)
        matched = sum(x[3] + x[4] == reference for x in data)
        print(f"QEMU matches {matched}/{len(data)} snapshots across {len(reference)} bytes")
        if matched != len(data):
            raise SystemExit(1)


if __name__ == "__main__":
    main()
