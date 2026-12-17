"""Compare decoded channel 37 advertisements with the Grey speaker's AD fields."""
import argparse
import json

parser = argparse.ArgumentParser()
parser.add_argument("capture")
parser.add_argument("address", help="Grey Bluetooth MAC from its boot log")
args = parser.parse_args()
address = bytes.fromhex(args.address.replace(":", ""))
if len(address) != 6:
    parser.error("Expected a six-byte address")
expected = bytes.fromhex("02 01 02 11 09") + b"Grey Lab Speaker"
matches = errors = 0
with open(args.capture) as stream:
    for line in stream:
        if not line.startswith("{"):
            continue
        r = json.loads(line)
        if r.get("t") != "pkt" or not r.get("crc_ok") or r.get("ch") != 37:
            continue
        if bytes.fromhex((r.get("adv_a") or "").replace(":", "")) != address:
            continue
        payload = bytes.fromhex(r["payload_hex"])
        if (r["pdu_type"] != 2 or r["aa"] != "8e89bed6" or
                r["plen"] != 6 + len(expected) or payload != address[::-1] + expected):
            errors += 1
            continue
        if not matches:
            print("Input AD   ", expected.hex(" "))
            print("Received AD", payload[6:].hex(" "))
        matches += 1
print(f"{matches} exact matches, {errors} unexpected CRC-valid packets for this advertiser")
raise SystemExit(0 if matches and not errors else 1)
