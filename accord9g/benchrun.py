"""Full T2F bench: boot -> power-up sequencer -> assist, with CAN feed, power stage, engine pulse, motor sensor, motor/torque-sensor
plant, sub-CPU, LKAS serial. Scenario: PLAN env 'ms:torque,...' (torque None = no LKAS frames). Logs every 100 ms."""
import mkee
import _paths
import bootrun, emu, irq, can_rx, power_stage, lkas_serial as ls, sub_cpu, steer2m, os, sys, struct
from eeprom25 import EEPROM25
def setup(ee_file='ee_cfg044b_cal.bin', kph=60.0, G=12000.0):
    ee=EEPROM25(data=mkee.load(ee_file)); _mk=emu.mk; emu.mk=lambda img,eeprom=None:_mk(img,ee)
    c,f=bootrun.boot(_paths.image(),verbose=False); emu.mk=_mk
    m=dict(c=c, RX=can_rx.RX(c), TBL=can_rx.frames(kph=kph), PS=power_stage.PowerStage(c), EP=power_stage.EnginePulse(c,1600),
           MS=power_stage.MotorSensor(c, theta=float(os.environ.get('THETA','3.65'))), MO=power_stage.Motor(c, Gi=float(os.environ.get('GI','32000'))), SC=sub_cpu.SubCPU(c), L=ls.Link(c))
    if os.environ.get('PLANT','2m')=='2m':
        pf=os.environ.get('PFIT')                      # your drive's plant fit (plant_fit.json, see replay.py): plant in 0x18E |iq| units
        params=None
        if pf:
            import json; jf=json.load(open(pf)); params=dict(jf['params'])
            wsel=os.environ.get('WHEEL','fit')        # 12-01: 'fit' = the wheel the fit was made with (json 'wheel'), 'light' = old WHEEL_FIT, else a json path
            params.update(jf.get('wheel', steer2m.WHEEL_FIT) if wsel=='fit' else steer2m.WHEEL_FIT if wsel=='light' else json.load(open(wsel)))
        # with PFIT (route fit 12-01): Ku -272 = plant torque in 0x18E counts at Gi 32000 (0x5656/Vq ~1750*Gi/8000, x10/256), sign
        # car-consistent (LKAS + -> angle -); Gts -186 = 93 raw/steeringTorque count * g 0.3 / gamma 0.15; ke 3e-4 back-EMF (same in
        # Motor currents). Without PFIT: the 11-30 placeholders.
        m['ST']=steer2m.Steer2M(c, kph=kph, Ku=float(os.environ.get('KU','-272' if pf else '6000')), E=float(os.environ.get('E','60')),
                                th_e0=float(os.environ.get('THETA','0.7')), Gts=float(os.environ.get('GTS','-186' if pf else '4')), params=params,
                                ke=float(os.environ.get('KE','0.0003' if pf else '0.0006')),
                                KI=(float(os.environ['KI']) if os.environ.get('KI') else None))   # opt-in: torque = KI*iq_model; -0.0457 = 0x18E counts (0x5656 = 1.17 iq_model, x10/256); trips 0x1C at power-up (OPEN)
    if os.environ.get('LIVE156') == '1' and m.get('ST'):
        # 12-03: STEERING_SENSORS 0x156 from the plant (b0-1 angle, b2-3 rate, -0.1 deg / -1 deg/s per count, b4 status 7). The fw
        # active return (FUN_2C358 <- 0x682E = 0x6A10 - centre, 0x6A10 written by the 0x156 RX handler FUN_2E758) needs it; the old
        # fixed 0 deg frame disabled active return. ANG0 = car 0x156 angle at plant zero (replay sets it from plant_fit.json).
        st = m['ST']; a0 = float(os.environ.get('ANG0', '0'))
        def f156():
            ra = max(-32768, min(32767, int(round(-(st.pl.thw + a0) * 10)))); rr = max(-32768, min(32767, int(round(-st.pl.ww))))   # column sensor = wheel side
            return bytes([(ra >> 8) & 0xFF, ra & 0xFF, (rr >> 8) & 0xFF, rr & 0xFF, 0x07, 0])
        m['TBL'][0x156] = (10, f156)
    return m
GAMMA=float(os.environ.get('GAMMA','0.15'))   # route fit: plant (0x18E) torque counts per steeringTorque count
def f18e(c):
    tx=[x for x in c._can.tx if x[2]==0x18E]
    return ((tx[-1][4][0]&3)<<8|tx[-1][4][1]) if tx else -1
def run(m, plan, MS=None, every=100, out=print):
    c=m['c']; r8=lambda o:c._ram[0x3FF4000+o-0x3FF0000]; r16=lambda o: struct.unpack_from('<h',c._ram,0x3FF4000+o-0x3FF0000)[0]
    c.set_stops([0x12C0C,0x16314]); faults=[]; rows=[]
    MS = MS or max(p[1] for p in plan)
    for ms in range(MS):
        tq=None; drv=0.0
        for p in plan:
            if p[0]<=ms<p[1]: tq=p[2]; drv=p[3] if len(p)>3 and p[3] is not None else 0.0
        if m.get('ST'): m['ST'].driver = GAMMA*drv/m['ST'].p['g']        # driver torque on the rim, given in carState.steeringTorque counts
        can_rx.tick(m['RX'],ms,m['TBL'])
        if tq is not None and ms%10==0:
            t = tq + ((ms // 10) % 2 if tq else 0)       # +-1 dither: FUN_24760 drops LKAS (fault 0x39) on an identical non-zero request for N frames
            m['L'].send(ls.engaged(t) if os.environ.get('ENGAGE','1')=='1' else ls.frame(t))
        st=irq.run(c,irq.MS)
        while st==1:
            faults.append((hex(c.s.r[6]&0xff) if c.s.pc==0x12C0C else 'SHUTDOWN','%05x'%(c.s.r[31]-4),ms))
            if c.s.pc==0x16314: break
            c.s.status=0; c.step(); st=irq.run(c,1)
        if faults and faults[-1][0]=='SHUTDOWN': break
        if ms%every==every-1:
            st=m.get('ST'); rows.append((ms+1,tq,r8(0x588c),r8(0x6d9e),r16(0x6d90),r16(0x5654),r16(0x5656),r16(0x565c),r16(0x565e),round(m['MO'].vq(),4),r16(0x5644),f18e(c),round(st.pl.thm,2) if st else 0,round(st.pl.wm,1) if st else 0))
    return rows, faults
if __name__=='__main__':
    plan=[(0,3000,None),(3000,5000,0),(5000,7000,100),(7000,9000,-100)]
    if len(sys.argv)>1: plan=[tuple(None if x=='None' else int(x) for x in p.split(':')) for p in sys.argv[1].split(',')]
    m=setup(os.environ.get('EE','ee_cfg044b_cal.bin'), float(os.environ.get('KPH','60')), float(os.environ.get('G','12000')))
    rows,faults=run(m, plan, every=int(os.environ.get('EVERY','250')))
    print('   ms   req as lk  6d90  5654  5656  565c  565e      Vq   5644  18E th_m(deg)   w_m')
    for r in rows: print('%5d %5s %2d %2d %5d %5d %5d %5d %5d %7.4f %6d %4d %8s %6s'%r)
    print('faults',faults[:12])
