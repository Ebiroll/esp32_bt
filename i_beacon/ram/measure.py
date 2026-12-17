import os,sys,serial,time,subprocess,json,struct
from pathlib import Path
out=Path(sys.argv[3])
out.mkdir(mode=0o700)
s=serial.Serial(None,115200,timeout=.5,exclusive=True)
s.port=sys.argv[1]
s.dtr=s.rts=False
s.open()
def until(prefix):
 end=time.monotonic()+6
 lines=[]
 while time.monotonic()<end:
  line=s.readline().decode(errors="replace").strip()
  if line.startswith(prefix):return lines
  if line:lines.append(line)
 raise RuntimeError(lines[-4:])
s.rts=True
time.sleep(.12)
s.rts=False
until('READY')
for i,c in enumerate('1BCA24712471'):
 s.write(c.encode())
 until('READY')
 time.sleep(.15)
 key=f'{i:02}-{c}'
 for j in range(3):
  s.write(b'D')
  a=until('DONE')
  (out/f'{key}-{j}.txt').write_text('\n'.join(a))
  time.sleep(.035)
 if i>=7:continue
 ch={'2':38,'4':39}.get(c,37)
 with (out/f'{key}.log').open('w') as f:
  p=subprocess.run(['timeout','-s','INT','-k','2','3',sys.argv[4],'-j','-Q','-T','2','-F',sys.argv[2],'-l','16','-g','8','-c',str(ch)],stdout=f)
  if p.returncode!=124:raise RuntimeError(p.returncode)
 print(key, (out/f'{key}.log').read_text().count('"crc_ok":true'),flush=True)
