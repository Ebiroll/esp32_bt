"""Summarize the 12 four-second windows recorded by capture.py."""
import argparse
import csv
import json
from pathlib import Path
from statistics import median

PAYLOAD = "0201041aff4c00021587b99b2c90fd11e9bc42526af7764f6400010025c5"


def analyze(root):
    events, tables = [], []
    for line in (root / "clock.log").read_text().splitlines():
        a = line.split()
        if len(a) == 7 and a[1] == "T" and len(a[6]) == 160:
            tables.append(bytes.fromhex(a[6]))
        if len(a) == 7 and a[1] == "E":
            events.append((float(a[0]), int(a[5])))
    if len(events) < 2 or not tables:
        raise ValueError("Incomplete controller trace")
    print(len(events), "anchor observations,", len(tables), "tables,",
          len(set(tables)), "distinct table images")
    print("Median anchor gap (ms)", median((b[1] - a[1]) * 0.625
                                          for a, b in zip(events, events[1:])))
    rows = []
    addresses = set()
    for mask in "1247":
        for ch in (37, 38, 39):
            path = root / f"map{mask}-{ch}.log"
            data = [json.loads(s) for s in path.read_text().splitlines()
                    if s.startswith("{")]
            if (not data or data[0].get("event") != "start"
                    or data[-1].get("event") != "stop"
                    or data[0]["ch"] != ch
                    or abs(data[-1]["ts"] - data[0]["ts"] - 4) > 0.25):
                raise ValueError(f"Incomplete or incorrect window in {path}")
            address = data[0]["filter_adva"].lower()
            addresses.add(address)
            target = bytes.fromhex(address.replace(":", ""))[::-1].hex() + PAYLOAD
            times = [p["ts"] for p in data if p.get("crc_ok") and p["ch"] == ch
                     and p["payload_hex"] == target and p["pdu_type"] == 2]
            # The closest queue transition already names the next anchor.
            indices = [min(range(len(events)), key=lambda i: abs(events[i][0] - t))
                       for t in times]
            gaps = [(b - a) * 1000 for a, b in zip(times, times[1:])]
            errors = [abs((events[j-1][1] - events[i-1][1]) * 0.625 - gap)
                      for i, j, gap in zip(indices, indices[1:], gaps) if i and j]
            rows.append([mask, ch, len(times),
                         round(median(gaps), 2) if gaps else "",
                         round(median(errors), 2) if errors else ""])
    if len(addresses) != 1:
        raise ValueError("Different address filters across windows")
    with (root / "channels.csv").open("w", newline="") as output:
        writer = csv.writer(output, lineterminator="\n")
        writer.writerow(["map", "channel", "valid", "median_gap_ms",
                         "median_abs_gap_error_ms"])
        writer.writerows(rows)
    print(sum(r[2] for r in rows), "valid matching packets")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    analyze(parser.parse_args().capture)
