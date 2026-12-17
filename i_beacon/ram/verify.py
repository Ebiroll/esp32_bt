"""Cross-check raw Grey probe snapshots against matching received advertising data."""
import csv
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
tables = set()
with (root / 'summary.csv').open('w', newline='') as out:
    w = csv.writer(out, lineterminator='\n')
    w.writerow(['step','name','map','rx_channel','header','data_offset','bytes','valid_exact'])
    for i, cmd in enumerate('1BCA24712471'):
        key = f'{i:02}-{cmd}'
        name = {'B':'Grey-B29','C':'Grey-C53-Long'}.get(cmd,'Grey-A74')
        mask = int(cmd) if cmd.isdigit() else 1
        data = bytes([2,1,4,1+len(name),9]) + name.encode()
        for j in range(3):
            em = bytearray()
            for line in (root / f'{key}-{j}.txt').read_text().splitlines():
                if line.startswith('EM '):
                    fields = line.split()
                    if int(fields[1],16) != len(em):
                        raise ValueError('Missing EM row')
                    em.extend(b''.join(int(x,16).to_bytes(4,'little') for x in fields[2:]))
            if len(em) != 0xdc0:
                raise ValueError('Incomplete snapshot')
            tables.add(bytes(em[64:144]))
            def half(offset):
                return int.from_bytes(em[offset:offset+2],'little')
            desc = half(0x3f6)
            hdr, ptr = half(desc+2), half(desc+4)
            if (desc != 0x620 or ptr != 0xb70 or hdr != ((len(data)+6)<<8 | 2)
                    or em[ptr:ptr+len(data)] != data):
                raise ValueError(f'Unexpected layout at {key}-{j}')
        n = ch = ''
        if i < 7:
            records = [json.loads(s) for s in (root / f'{key}.log').read_text().splitlines()
                       if s.startswith('{')]
            ch = {'2':38,'4':39}.get(cmd,37)
            addr = bytes.fromhex(records[0]['filter_adva'].replace(':',''))[::-1]
            n = sum(p['ch']==ch and p['pdu_type']==2 and p['plen']==len(data)+6
                    and bytes.fromhex(p['payload_hex'])==addr+data
                    for p in records if p.get('crc_ok'))
        w.writerow([key,name,mask,ch,hex(hdr),hex(ptr),len(data),n])
print('Distinct tables:',len(tables))
