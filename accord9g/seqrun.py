"""Power-up sequencer trace with CAN feed + power-stage stand-in + LKAS serial. Prints state changes of the sequencer
(gp+0x58B2), assist enable chain and faults."""
import mkee
import _paths
import bootrun, emu, irq, can_rx, power_stage, lkas_serial as ls, sub_cpu, os, sys, struct
from eeprom25 import EEPROM25
ee=EEPROM25(data=mkee.load(os.environ.get('EE','ee_cfg044b.bin'))); _mk=emu.mk; emu.mk=lambda img,eeprom=None:_mk(img,ee)
c,f=bootrun.boot(_paths.image(),verbose=False); RX=can_rx.RX(c); TBL=can_rx.frames(); PS=power_stage.PowerStage(c); L=ls.Link(c); EP=power_stage.EnginePulse(c, float(os.environ.get('ENG','1600'))); MS=power_stage.MotorSensor(c, theta=float(os.environ.get('THETA','0'))); MO=power_stage.Motor(c, G=float(os.environ.get('G','12000'))); SC=sub_cpu.SubCPU(c)
r8=lambda o:c._ram[0x3FF4000+o-0x3FF0000]; r16=lambda o: struct.unpack_from('<h',c._ram,0x3FF4000+o-0x3FF0000)[0]
c.set_stops([0x12C0C,0x16314]); prev=None; faults=[]
MS=int(sys.argv[1]) if len(sys.argv)>1 else 4000
for ms in range(MS):
    can_rx.tick(RX,ms,TBL)
    if ms>=300 and ms%10==0: L.send(ls.frame(0))
    st=irq.run(c,irq.MS)
    while st==1:
        faults.append((hex(c.s.r[6]&0xff) if c.s.pc==0x12C0C else 'SHUTDOWN','%05x'%(c.s.r[31]-4),ms))
        if c.s.pc==0x16314: break
        c.s.status=0; c.step(); st=irq.run(c,1)
    if faults and faults[-1][0]=='SHUTDOWN': break
    s=(r8(0x58b2),r8(0x57a1),r8(0x57a2),r8(0x5779),r8(0x5774),r8(0x588c),int(PS.up()),r16(0x5672)//100)
    if s!=prev: print('ms %4d step=%2d 57a1=%d 57a2=%d 5779=%d 5774=%d assist=%d pump=%d eng~%d00'%((ms,)+s)); prev=s
print('faults',faults[:12],'edges',PS.edges,'sub frames',SC.frames,'main tx chars',len(SC.tx),'hdrs',[hex(x) for x in SC.tx if x&0x100][:6])
