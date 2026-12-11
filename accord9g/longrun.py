import mkee
import _paths
import bootrun, collections, time, sys, pickle, os, emu
from eeprom25 import EEPROM25
eefile=os.environ.get('EE')
ee=EEPROM25(data=mkee.load(eefile)) if eefile else None
if ee is not None:
    _mk=emu.mk; emu.mk=lambda img, eeprom=None: _mk(img, ee)
c,f=bootrun.boot(sys.argv[1] if len(sys.argv)>1 else _paths.image(),verbose=False)
s0=c.s.steps; t0=time.time(); total=int(float(sys.argv[2])) if len(sys.argv)>2 else 40_000_000
chunk=5_000_000; seen_ic={}
while c.s.steps-s0<total:
    pcs=collections.Counter()
    for k in range(chunk//20000):
        c.run(20000); pcs[c.s.pc&~0xf]+=1
        if c.s.status not in (0,2): break
    w=[e for e in c._ee.log if e[0]=='W']
    print('+%dM steps (%.0fs) status %s pc %05x | top %s | ee R/W %d/%d | lowpc? %s'%((c.s.steps-s0)//1_000_000, time.time()-t0, c.status_str(), c.s.pc,
          [('%05x'%p,n) for p,n in pcs.most_common(3)], len(c._ee.log)-len(w), len(w), c.s.pc<0x1800), flush=True)
    if c.s.status not in (0,2): break
pickle.dump({'ee':bytes(c._ee.mem),'eelog':c._ee.log,'regs':dict(c._regs)},open(_paths.out('longrun_out.pkl'),'wb'))
ic={a:v for a,v in c._regs.items() if 0x3fff110<=a<0x3fff1fa and a%2==0}
print('unmasked interrupts (IC addr, n, vector):',[(hex(a),(a-0x3fff110)//2,hex(0x80+0x10*((a-0x3fff110)//2))) for a,v in sorted(ic.items()) if not v&0x40])
