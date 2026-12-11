import mkee
import _paths
import bootrun, emu, irq, lkas_serial as ls, can_rx, sys, os, struct, collections
from eeprom25 import EEPROM25
ee=EEPROM25(data=mkee.load(os.environ.get('EE','ee_cfg044b.bin'))); _mk=emu.mk; emu.mk=lambda img,eeprom=None:_mk(img,ee)
c,f=bootrun.boot(_paths.image(),verbose=False); L=ls.Link(c)
RX=can_rx.RX(c) if os.environ.get('CANRX','1')=='1' else None; TBL=can_rx.frames(kph=float(os.environ.get('KPH','60')))
GP=0x3FF4000
def r16(off): o=GP+off-0x3FF0000; return struct.unpack_from('<h',c._ram,o)[0]
def r8(off): return c._ram[GP+off-0x3FF0000]
c.set_stops([0x12C0C,0x16314]); faults=[]; rows=[]
plan=[(0,300,None),(300,800,0),(800,1600,100),(1600,2000,-100)]   # (ms from, to, torque or None = silent)
for ms in range(2000):
    tq=[p[2] for p in plan if p[0]<=ms<p[1]][0]
    if tq is not None and ms%10==0: L.send(ls.frame(tq))
    if RX: can_rx.tick(RX, ms, TBL)
    st=irq.run(c,irq.MS)
    while st==1:
        faults.append((('fault',hex(c.s.r[6]&0xff)) if c.s.pc==0x12C0C else 'SHUTDOWN','%05x'%(c.s.r[31]-4),ms))
        if c.s.pc==0x16314: break
        c.s.status=0; c.step(); st=irq.run(c,1)
    if faults and faults[-1][0]=='SHUTDOWN': break
    if ms%100==99: rows.append((ms+1,tq,r16(0x6d90),r8(0x6c18),r8(0x6c3f),r8(0x6c44),r8(0x6c45),r8(0x6c46),r16(0x6c42),r16(0x6c40),r16(0x6c26),r16(0x6d92),r16(0x6c4c),r16(0x6c56)))
print(' ms   req  6d90 spd 3f  44  45  46   6c42  6c40  6c26  6d92  6c4c  6c56')
for r in rows: print('%5d %5s %5d %3d %3d %3d %3d %3d %6d %5d %5d %5d %5d %5d'%r)
print('faults:',faults[:12]); print('rx err ck/cnt/to per idx:', {i:(r8(0x539b+i),r8(0x537b+i),r8(0x535b+i)) for i in (0,1,2,6,7,8,9,10,11,22,23,24,25,28)}); print('588c assist=%d 4922=%d 6d9e lkas=%d 588a=%04x'%(r8(0x588c),r8(0x4922),r8(0x6d9e),r16(0x588a)&0xffff)); print('speed 5776=%d wheel 6a0e=%d 6a0c=%d rpm 57b6=%d angle 6a10=%d rxq=%d overwritten=%d'%(r16(0x5776),r16(0x6a0e),r16(0x6a0c),r16(0x57b6),r16(0x6a10),len(RX.q) if RX else -1, RX.overwritten if RX else -1))
tx=L.tx
print('first EPS replies:', [bytes(v for _,v in tx[i:i+5]).hex() for i in range(0,min(len(tx),25),5)])
