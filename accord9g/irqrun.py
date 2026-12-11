import mkee
import _paths
import bootrun, emu, irq, collections, sys, os, time
from eeprom25 import EEPROM25
ee=EEPROM25(data=mkee.load(os.environ.get('EE','ee_default_v1.bin'))); _mk=emu.mk; emu.mk=lambda img,eeprom=None:_mk(img,ee)
c,f=bootrun.boot(sys.argv[1] if len(sys.argv)>1 else _paths.image(),verbose=False); s0=c.s.steps; cy0=c.s.cycles
c.set_stops([0x12C0C,0x16314]); dl=[]; t0=time.time(); faults=[]
ms=int(sys.argv[2]) if len(sys.argv)>2 else 200
for k in range(ms):
    st=irq.run(c, irq.MS, log=dl)
    while st==1:
        if c.s.pc==0x12C0C: faults.append((hex(c.s.r[6]&0xff),'%05x'%(c.s.r[31]-4),k))
        else: faults.append(('SHUTDOWN','%05x'%(c.s.r[31]-4),k)); break
        c.s.status=0; c.step(); st=irq.run(c, 1, log=dl)
    if faults and faults[-1][0]=='SHUTDOWN': break
cnt=collections.Counter(n for _,n in dl)
print('ran ~%d ms of emulator time (%d steps, %.0fs host); delivered:'%(k+1, c.s.steps-s0, time.time()-t0), dict(cnt))
print('faults:', faults[:10]); print('pc %05x'%c.s.pc, 'ee R/W', len(ee.log))
tx=c._can.tx; print('CAN frames sent:', len(tx))
by=collections.defaultdict(list)
for cy,m,cid,dlc,d in tx: by[cid].append((cy,d))
for cid in sorted(by):
    L=by[cid]; per=(L[-1][0]-L[0][0])/max(1,len(L)-1)/irq.MS if len(L)>1 else 0
    print('  0x%03x  n=%4d  period %.1f ms  last %s'%(cid,len(L),per,L[-1][1].hex()))
