# SPDX-License-Identifier: GPL-2.0-or-later
"""Synthetic GFSK tests for classic_rx, no radio needed.

1. A header-only POLL from a known lab vector.
2. A DM1 carrying an LMP PDU, built from scratch with whitening, HEC,
   FEC 1/3, FEC 2/3 (with one bit error) and CRC.
"""
import csv
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

def bits(x, n):
    return [(x >> i) & 1 for i in range(n)]

def frame():
    # Header vector from a lab trace. Flip one bit of the repetition code.
    header = [b for b in bits(157654, 18) for _ in range(3)]
    header[8] ^= 1
    seq = [0, 1] * 2 + bits(0xb048d15a658627c0, 64) + [0, 1] * 2 + header
    phase = 0
    data = bytearray(256)
    for bit in seq:
        for _ in range(4):
            phase += (2 * bit - 1) * 0.25
            data += struct.pack('bb', round(80 * math.cos(phase)), round(80 * math.sin(phase)))
    return data + bytes(256)

UAP = 0xa4
SYNC = 0xb048d15a658627c0  # LAP 0x123456

def hec(h, uap):
    for i in range(10):
        fb = ((uap >> 7) ^ (h >> i)) & 1
        uap = ((uap << 1) & 255) ^ (0xa7 if fb else 0)
    return int(f'{uap:08b}'[::-1], 2)

def whitening(seed, n):
    out = []
    for _ in range(n):
        out.append(seed & 1)
        seed = (seed >> 1) ^ (0x44 if seed & 1 else 0)
    return out

def crc_bits(data):
    crc = int(f'{UAP:08b}'[::-1], 2) << 8
    for b in data:
        crc = (crc >> 1) ^ (0x8408 if (b ^ crc) & 1 else 0)
    return bits(crc, 16)

def fec23(info):
    info = info + [0] * (-len(info) % 10)
    out = []
    for k in range(0, len(info), 10):
        reg = 0
        for b in info[k:k + 10]:
            fb = b ^ ((reg >> 4) & 1)
            reg = ((reg << 1) & 31) ^ (0x15 if fb else 0)
        out += info[k:k + 10] + [(reg >> (4 - i)) & 1 for i in range(5)]
    return out

def modulate(seq):
    phase = 0
    data = bytearray(256)
    for bit in seq:
        for _ in range(4):
            phase += (2 * bit - 1) * 0.25
            data += struct.pack('bb', round(80 * math.cos(phase)), round(80 * math.sin(phase)))
    return data + bytes(256)

LMP = bytes.fromhex('fe1a030000')  # LMP_IO_Capability_res, TID 0

def dm1(seed=0x55):
    h = 1 | 3 << 3 | 1 << 7 | 1 << 9
    h |= hec(h, UAP) << 10
    payload = bits(3 | 1 << 2 | len(LMP) << 3, 8)
    for byte in LMP:
        payload += bits(byte, 8)
    payload += crc_bits(payload)
    mask = whitening(seed, 18 + len(payload))
    header = [b ^ m for b, m in zip(bits(h, 18), mask)]
    coded = fec23([b ^ m for b, m in zip(payload, mask[18:])])
    coded[17] ^= 1  # one correctable error in the second block
    seq = [0, 1] * 2 + bits(SYNC, 64) + [0, 1] * 2
    seq += [b for b in header for _ in range(3)] + coded
    return modulate(seq) + bytes(4000), bytes([3 | 1 << 2 | len(LMP) << 3]) + LMP

with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / 'test.cs8'
    out = Path(tmp) / 'headers.pcap'
    path.write_bytes(frame())
    cmd = [sys.argv[1], str(path), 'a4123456', '1', '0']
    proc = subprocess.run(cmd + [str(out)], capture_output=True, text=True, check=True)
    row, = csv.DictReader(proc.stdout.splitlines())
    assert [int(row[k]) for k in ('type', 'hec', 'fec_corrections')] == [1, 56, 1]
    packet = out.read_bytes()
    assert len(packet) == 62 and struct.unpack_from('<I', packet, 20)[0] == 255
    assert struct.unpack_from('<IH', packet, 56) == (0xe289, 0x391)
    path.write_bytes(bytes(1024))
    assert subprocess.run(cmd, capture_output=True).returncode == 3
    path.write_bytes(bytes(1025))
    assert subprocess.run(cmd, capture_output=True).returncode == 1
    data, expected = dm1()
    path.write_bytes(data)
    out.unlink()
    proc = subprocess.run(cmd + [str(out)], capture_output=True, text=True, check=True)
    row, = csv.DictReader(proc.stdout.splitlines())
    assert [int(row[k]) for k in ('type', 'llid', 'payload_bytes', 'payload_fec_corrections')] == [3, 3, 8, 1], row
    packet = out.read_bytes()
    assert struct.unpack_from('<I', packet, 32)[0] == 30
    assert struct.unpack_from('<H', packet, 40 + 20)[0] == 0xfb9
    assert packet[40 + 22:40 + 28] == expected
print('classic_rx tests passed')
