# SPDX-License-Identifier: GPL-2.0-or-later
"""Combine classic_rx packets and optional allowlisted endpoint H4 events.

Radio records are 22-byte BR/EDR pseudoheaders, optionally followed by a
CRC-verified plaintext payload (metadata.c). HCI events come from the
peripheral's serial log, whose timestamps are taken when the host reads the
line, after printf and UART delay. With --align-hci an event is moved
earlier only when the decoded LMP traffic proves it must have happened
before a radio packet, and events keep their log order.
"""
import argparse
from pathlib import Path
import re
import struct

def pack(fmt, *args):
    return struct.pack('<' + fmt, *args)

def padded(b):
    return b + bytes(-len(b) % 4)

def option(k, text):
    b = text.encode()
    return pack('HH', k, len(b)) + padded(b) + bytes(4)

def block(k, b):
    return pack('II', k, len(b)+12) + b + pack('I', len(b)+12)

def mac(path):
    addr = re.findall(r'Bluetooth MAC: ([a-fA-F0-9:]{17})', path.read_text())
    if len(set(addr)) != 1:
        raise ValueError(f'Expected one endpoint in {path}')
    return addr[0].lower()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('radio', type=Path)
    parser.add_argument('central_log', type=Path)
    parser.add_argument('peripheral_log', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--power', type=Path, help='include HCI with matching host power timestamp file')
    parser.add_argument('--align-hci', action='store_true',
                        help='move HCI events before the radio packets they caused')
    args = parser.parse_args()
    central, peripheral = mac(args.central_log), mac(args.peripheral_log)
    ref = bytes.fromhex(central.replace(':',''))[::-1][:4]
    frames = []
    polls = []
    with args.radio.open('rb') as f:
        if f.read(24) != pack('IHHIIII',0xa1b2c3d4,2,4,0,0,65535,255):
            parser.error('expected little-endian classic_rx PCAP')
        while hdr := f.read(16):
            sec,us,n,orig = struct.unpack('<IIII',hdr)
            if n < 22 or orig != n:
                parser.error('expected complete BR/EDR records')
            p = f.read(n)
            if len(p)!=n or p[12:16]!=ref or p[8:11]!=ref[:3]:
                parser.error('central address mismatch or incomplete frame')
            t = sec*1000000+us
            h = int.from_bytes(p[16:20],'little')
            if h & 7 != 1:
                parser.error('this lab profile requires LT_ADDR 1')
            if (h>>3)&15 == 1:
                polls.append(t)
            frames.append((t,0,p))
    if not polls:
        parser.error('no POLL direction anchor')
    anchor = polls[0]
    if any(round((t-anchor)/625)%2 for t in polls):
        parser.error('POLL parity changed, split the capture at link boundaries')
    interfaces = [(255,'HackRF | BR/EDR headers, CRC-verified plaintext payloads')]
    hci = []
    if args.power:
        with args.power.open('rb') as f:
            start = struct.unpack('<d',f.read(8))[0] - 0.010
        interfaces.append((201,'Grey | controller to host, UART timing approximate'))
        # Exact event codes and lengths. Never include link keys or ACL data.
        sizes = {3:14,4:13,5:7,6:6,8:7,0x12:11,0x14:9,0x16:9,0x17:9,
                 0x31:9,0x32:12,0x33:13,0x36:10}
        for line in args.peripheral_log.read_text().splitlines():
            match = re.fullmatch(r'([0-9.]+) H4 R ([0-9a-fA-F]+)',line)
            if not match:
                continue
            p = bytes.fromhex(match[2])
            if len(p)<3 or p[0]!=4 or sizes.get(p[1])!=len(p) or p[2]!=len(p)-3:
                continue
            if p[1]==3 and p[6:12]!=bytes.fromhex(central.replace(':',''))[::-1]:
                parser.error('unexpected peer on HCI connection')
            t = round((float(match[1])-start)*1000000)
            if t>=0:
                hci.append([t,p,t,''])
    if args.align_hci:
        align(hci, frames, anchor)
    for t,p,logged,why in hci:
        frames.append((t,1,bytes.fromhex('00000001')+p,logged,why))
    with args.output.open('xb') as f:
        f.write(block(0x0a0d0d0a,pack('IHHq',0x1a2b3c4d,1,0,-1)))
        for linktype,name in interfaces:
            f.write(block(1,pack('HHI',linktype,0,65535)+option(2,name)))
        for t,iface,p,*extra in sorted(frames,key=lambda x:x[0]):
            if iface:
                logged, why = extra
                comment='Grey HCI event from serial log. Approximate time, not an RF packet.'
                if t != logged:
                    comment += f' UART log time {(logged-t)/1000:+.3f} ms later; aligned {why}.'
            else:
                slot=round((t-anchor)/625)
                delta=t-anchor-slot*625
                direction='unknown' if abs(delta)>60 else ('P2C' if slot%2 else 'C2P')
                comment=f'ClassicLab {central} {peripheral} {direction} residual_us={delta} (log addresses, direction inferred from POLL and slot parity)'
                if len(p) > 22:
                    comment += ' CRC-verified payload from IQ.'
            f.write(block(6,pack('IIIII',iface,t>>32,t&0xffffffff,len(p),len(p))
                          +padded(p)+option(1,comment)))

def lmp_frames(frames, anchor):
    """Yield (time, direction, opcode, ext, accepted) for plaintext LMP."""
    for t, _, p in frames:
        if len(p) < 24 or p[22] & 3 != 3:
            continue
        op, arg = p[23] >> 1, p[24] if len(p) > 25 else None
        direction = 'P2C' if round((t-anchor)/625) % 2 else 'C2P'
        yield t, direction, op, arg if op == 127 else None, arg if op == 3 else None

def align(hci, frames, anchor):
    """Clamp HCI event times into windows proven by the radio traffic."""
    lmp = list(lmp_frames(frames, anchor))
    l2cap = [t for t, _, p in frames
             if len(p) > 22 and p[22] & 3 == 2 and round((t-anchor)/625) % 2]
    def first(pred):
        return next((t for t, *x in lmp if pred(*x)), None)
    host_conn = first(lambda d, op, ext, acc: op == 3 and acc == 51)
    io_res = first(lambda d, op, ext, acc: d == 'P2C' and ext == 26)
    dhkey = first(lambda d, op, ext, acc: d == 'P2C' and op == 65)
    number = max((t for t, d, op, *_ in lmp if op == 64 and (dhkey is None or t < dhkey)),
                 default=None)
    # event code -> (must follow, must precede, explanation)
    rules = {
        0x04: (None, host_conn, 'before LMP_accepted(host_connection_req)'),
        0x03: (host_conn, l2cap[0] if l2cap else None,
               'before the Grey\'s first L2CAP signalling'),
        0x32: (None, io_res, 'before the Grey\'s LMP_IO_Capability_res'),
        0x31: (None, io_res, 'before the Grey\'s LMP_IO_Capability_res'),
        0x33: (number, dhkey, 'before the Grey\'s LMP_DHkey_check'),
        0x36: (dhkey, None, 'after the Grey\'s LMP_DHkey_check'),
    }
    margin = 100
    for e in hci:
        lo, hi, why = rules.get(e[1][1], (None, None, ''))
        if hi is not None and e[0] > hi - margin:
            e[0], e[3] = hi - margin, why
        if lo is not None and e[0] < lo + margin:
            e[0], e[3] = lo + margin, why
    # Events left the controller in log order: an event cannot be later
    # than the one logged after it.
    for i in range(len(hci) - 2, -1, -1):
        if hci[i][0] > hci[i+1][0]:
            hci[i][0] = hci[i+1][0]
            hci[i][3] = hci[i][3] or 'to keep log order'

if __name__=='__main__':
    main()
