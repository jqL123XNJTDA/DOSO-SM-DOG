"""RS02 commissioning for the isolated left-front leg on physical CAN6.
Read-only unless --apply is passed. Confirm physical isolation before writing.
"""
import socket,struct,time,json,subprocess,select,math
from pathlib import Path
F=struct.Struct('=IB3x8s')
blank=bytes(8)
vkey=bytes.fromhex('1c70000000000000')
def check():
 names=[p.name for p in Path('/sys/class/net').glob('can*') if (p/'device').resolve().name=='spi1.1']
 if len(names)!=1:raise RuntimeError('CAN6 missing/ambiguous')
 rows=json.loads(subprocess.check_output(['ip','-j','-d','link','show','dev',names[0]],timeout=3))
 ls=[r for r in rows if r.get('parentdev')=='spi1.1']
 if len(ls)!=1:raise RuntimeError('physical CAN6 missing/ambiguous')
 r=ls[0];d=r['linkinfo']['info_data'];e=d.get('berr_counter',{})
 assert Path('/sys/class/net',r['ifname'],'device').resolve().name=='spi1.1'
 if not ('UP' in r['flags'] and d['state']=='ERROR-ACTIVE' and d['bittiming']['bitrate']==1000000 and e.get('tx',256)<96 and e.get('rx',256)<96):raise RuntimeError(str((r['ifname'],d['state'],e)))
 return (r['ifname'],r['ifindex'])
ident=check()
print('CAN6',ident,flush=True)
s=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
s.bind((ident[0],));s.setblocking(False)
def inspect(i,t=.16):
 if check()!=ident: raise RuntimeError('interface changed')
 s.send(F.pack(0x8000ff00|i,8,blank))
 s.send(F.pack(0x9100ff00|i,8,vkey))
 u=set();v=[];end=time.monotonic()+t
 while time.monotonic()<end:
  if not select.select([s],[],[],max(0,end-time.monotonic()))[0]:break
  a,l,d=F.unpack(s.recv(F.size))
  if l!=8:continue
  if a==0x800000fe+(i<<8):u.add(d.hex())
  if a==0x910000ff+(i<<8) and d[:4]==vkey[:4]:
   x=struct.unpack_from('<f',d,4)[0]
   if math.isfinite(x) and 0<x<=100:v.append(round(x,3))
 return sorted(u),v
def checked_source(i,want=None):
 u,v=inspect(i)
 if len(u)!=1 or not v or u[0] in ('0000000000000000','ffffffffffffffff') or (want and want!=u[0]):raise RuntimeError('source identity/voltage mismatch '+str((i,u,v)))
 return u[0]
def empty(i):
 u,v=inspect(i)
 if u or v:raise RuntimeError('address responds '+str((i,u,v)))
ids=(1,2,3);known={}
for n in range(2):
 for i in ids:
  known[i]=checked_source(i,known.get(i))
  print('SOURCE',n+1,i,known[i],flush=True)
 for j in (4,5,6):empty(j)
if len(set(known.values()))!=3:raise RuntimeError('nonunique chip identity')
print('PREFLIGHT_OK',known,flush=True)
import sys
if '--apply' not in sys.argv:sys.exit(0)
for old in ids:
 new=old+3
 empty(new);checked_source(old,known[old])
 if check()!=ident:raise RuntimeError('interface changed')
 print('BEGIN_SET_ID',old,new,known[old],flush=True)
 s.send(F.pack(0x8700ff00|(new<<16)|old,8,blank))
 time.sleep(.22)
 checked_source(new,known[old]);empty(old)
 print('VERIFIED_ID',old,new,known[old],flush=True)
for old in ids:
 empty(old)
 u,v=inspect(old+3,.25)
 if u!=[known[old]] or not v:raise RuntimeError('final verification failed '+str((old,u,v)))
 print('FINAL',old,'->',old+3,'mcu',u[0],'volts',v[-1],flush=True)
