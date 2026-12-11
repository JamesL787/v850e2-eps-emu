"""List every T2F fault-log call (FUN_12C0C r6 = fault index, lp = caller) and shutdown (FUN_16314) after the boot handoff."""
import mkee
import _paths
import bootrun, emu, sys, os
from eeprom25 import EEPROM25
eefile=os.environ.get('EE','ee_default_v1.bin')
ee=EEPROM25(data=mkee.load(eefile))
_mk=emu.mk; emu.mk=lambda img, eeprom=None: _mk(img, ee)
c,f=bootrun.boot(sys.argv[1] if len(sys.argv)>1 else _paths.image(),verbose=False); s0=c.s.steps
lim=int(float(sys.argv[2])) if len(sys.argv)>2 else 10e6
c.set_stops([0x12C0C, 0x16314]); out=[]
while c.s.steps-s0<lim:
    c.run(int(lim-(c.s.steps-s0)))
    if c.s.status!=1: break
    if c.s.pc==0x12C0C: out.append(('fault', hex(c.s.r[6]&0xff), 'from %05x'%(c.s.r[31]-4), '+%d'%(c.s.steps-s0)))
    else: out.append(('SHUTDOWN', 'from %05x'%(c.s.r[31]-4), '+%d'%(c.s.steps-s0))); break
    c.s.status=0; c.step()
for x in out: print(x)
if not out or out[-1][0]!='SHUTDOWN': print('no shutdown within', lim, 'steps; pc %05x'%c.s.pc)
