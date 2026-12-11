import smoke_fg2 as sf, v850, collections
from eeprom25 import EEPROM25, CSIB_EEPROM
from can_fg2 import CAN
def _counters():
    import irq
    return irq.COUNTERS
TMR={  # IC flag: (timer control, raise on poll k)            source / accepted window
    0x3FFF1A8:(0x3FFF740,10000),   # FUN_21090 vector 0x540, 7501..12499
    0x3FFF1A2:(0x3FFF720,250),     # FUN_2118c vector 0x510, 188..312
    0x3FFF15A:(0x3FFF600,84),      # FUN_203e0 63..104
    0x3FFF160:(0x3FFF600,63),      # FUN_2052c 48..78
    0x3FFF176:(0x3FFF680,16645),   # FUN_20a54 12484..20805
    0x3FFF130:(0x3FFF540,54),      # FUN_208e0 38..69
    0x3FFF12A:(0x3FFF201,10),      # FUN_21e68 ch A: must arrive before 29 polls
    0x3FFF12C:(0x3FFF241,10),      # FUN_21e68 ch B: same
    0x3FFF190:(0x3FFF6C0,50),      # FUN_2025c vector 0x480, 38..62
}
IC_LO, IC_HI = 0x3FFF110, 0x3FFF1FC     # xxICn at IC_LO + 2n (vector 0x80 + 0x10n)
TMR_CTL={}
for _ic,(_c,_k) in TMR.items(): TMR_CTL.setdefault(_c,[]).append(_ic)
def mk(img, eeprom=None):
    c = v850.CPU(strict=True); c.add_region(0, img, readonly=True)
    ram = bytearray(sf.RAM_HI - sf.RAM_LO); log=[]; regs={}; tm={}
    ee = eeprom if eeprom is not None else EEPROM25(); csi = CSIB_EEPROM(ee, regs); can = CAN(regs, c)
    def periph(a,n,w,v):
        a26=a&0x03FFFFFF
        if sf.RAM_LO<=a26<sf.RAM_HI:
            o=a26-sf.RAM_LO
            if w:
                ram[o:o+n]=(v&((1<<8*n)-1)).to_bytes(n,'little')
                if c._rw and any(o<=x-sf.RAM_LO<o+n for x in c._rw): c._rwlog.append((c.s.cycles,c.s.pc,a26,n,v))
                return 0
            return int.from_bytes(ram[o:o+n],'little')
        log.append((c.s.steps,c.s.pc,a26,n,w,v))
        # STAND-IN (count-based, not a timer model). T2F power-up checks start a timer (control b7) and poll an interrupt
        # request flag (IC b7) through a delay loop; the poll count must land in a window or fault 0x15 is logged. Each flag
        # is raised on its k-th poll after its timer's start (k = middle of the window). Table: IC -> (timer control, k).
        if w and a26 in TMR_CTL and (v&0x80) and not (regs.get(a26,0)&0x80):
            for ic in TMR_CTL[a26]: tm[ic]=0
        if not w and a26 in TMR:
            ctl,k=TMR[a26]
            if regs.get(ctl,0)&0x80:
                tm[a26]=tm.get(a26,0)+1
                if tm[a26]>=k: regs[a26]=regs.get(a26,0)|0x80
        if a26==0x3FFFA28 and w and getattr(c,'_uart2',None): c._uart2.on_tx(v)
        if a26==0x3FFFA08 and w and getattr(c,'_subcpu',None) and n==2: c._subcpu.on_tx(v)
        if a26==0x3FFFA18 and w and getattr(c,'_kline',None): c._kline.on_tx(v)        # 12-04 K-line (UARTA1) TX tap, inert unless a link is attached
        if not w and a26 in _counters():
            return _counters()[a26].counter(c) & ((1<<8*n)-1)
        mo=getattr(c,'_motor',None)
        if mo is not None and not w and a26 in (0x3FFF222,0x3FFF223,0x3FFF262,0x3FFF263,0x3FFF226,0x3FFF227,0x3FFF266,0x3FFF267,0x3FFF228,0x3FFF229,0x3FFF230,0x3FFF231,0x3FFF270,0x3FFF271): return mo.read(a26,n)   # 12-03: + ADC1 ch7 torque sub channel (was never routed -> 0x1C above ~|twist| 6554)
        ms=getattr(c,'_msensor',None)
        if ms is not None and not w and a26 in (0x3FFF224,0x3FFF225,0x3FFF264,0x3FFF265): return ms.read(a26,n)
        ps=getattr(c,'_pstage',None)
        if ps is not None:
            if w and a26==0x3FFF406: ps.on_write(a26,n,v)
            if not w and a26==0x3FFF40C and n==1: return ps.read_p6(regs.get(a26,0))
        r=c._canrx.access(a26,n,w,v) if getattr(c,'_canrx',None) else None
        if r is None: r=can.access(a26,n,w,v)
        if r is None: r=csi.access(a26,n,w,v)
        if r is not None: return 0 if r is True else r
        if w:
            for i in range(n):
                b=a26+i; x=(v>>(8*i))&0xFF; regs[b]=x
                if IC_LO<=b<IC_HI and not (b-IC_LO)&1:          # xxICn.MK (b6) -> IMR bit n
                    k=(b-IC_LO)//2; m=0x3FFF100+k//8
                    regs[m]=(regs.get(m,0xFF)&~(1<<(k%8)))|((x>>6&1)<<(k%8))
                elif 0x3FFF100<=b<0x3FFF110:                       # IMR byte -> MK of 8 ICs
                    for j in range(8):
                        k=(b-0x3FFF100)*8+j; ic=IC_LO+2*k
                        if ic<IC_HI: regs[ic]=(regs.get(ic,0x47)&~0x40)|((x>>j&1)<<6)
            return 0
        return sum(regs.get(a26+i,0)<<(8*i) for i in range(n))
    # STAND-IN ADC inputs: result registers ADC0 0x3FFF222-0x234, ADC1 0x3FFF262-0x274 (10-bit left-aligned) preset to mid-scale
    # 0x8000. FUN_17C3C maps ADC1 ch4 (0x3FFF26A) -> supply: 0x567A = raw*0.6875+1331 (0.5 mV units?) -> ~11.9 V.
    for base in (0x3FFF222, 0x3FFF262):
        for ch in range(10): regs[base+2*ch]=0x00; regs[base+2*ch+1]=0x80
    # ADC0 ch8 (0x3FFF232) -> 0x5780 = raw*0.609; sequencer step 12 FUN_ACE4 wants u = 2*0x5780 - 0x566A (0x566A = ADC0 ch4
    # *0.6875) in 19476..39875 (9.7..19.9 V in the 0.5 mV units of the supply reading) -> raw 0x9540 gives u ~ 24000 (12 V)
    regs[0x3FFF232]=0x40; regs[0x3FFF233]=0x95
    c.set_periph(periph); c.s.pc=0; c._ram=ram; c._log=log; c._regs=regs; c._ee=ee; c._can=can; c._rw=set(); c._rwlog=[]
    return c
