"""Run the T0A boot on the composite image up to the T2F entry. Emulation-only harness overrides, all logged:
 - boot byte-sum check (zxb r10 at 0xF64; tested at 0xF66): failing results forced to pass, each recorded
 - boot/app compatibility ID: boot byte 0x17F4 (T0A = 3) vs app header byte 0x1800 (T2F = 0x0F), compared at 0x1044;
   forced equal; same ID at app trailer byte 0x37FFF, compared at 0x1054 (cmp r16,r15), forced equal
 - boot's app call 'jarl 0x180C' (0x1070): PC redirected 0x180C -> 0xA000 (T2F entry)"""
import _paths
import emu, mkemu, sys
def boot(img_path, max_steps=6_000_000, verbose=True):
    c=emu.mk(open(img_path,'rb').read()); forced=[]
    c.set_stops([0xF66, 0x1044, 0x1054, mkemu.ENTRY_FROM])
    while c.s.steps<max_steps:
        c.run(max_steps-c.s.steps)
        if c.s.status!=1: break
        if c.s.pc==0xF66:
            if c.s.r[10]&0xff: forced.append((c.s.steps, c.s.r[10]&0xff)); c.s.r[10]=0
        elif c.s.pc==0x1044:
            if c.s.r[13]!=c.s.r[14]: forced.append((c.s.steps,'compat boot %#x app %#x'%(c.s.r[13],c.s.r[14]))); c.s.r[14]=c.s.r[13]
        elif c.s.pc==0x1054:
            if c.s.r[15]!=c.s.r[16]: forced.append((c.s.steps,'compat trailer boot %#x app %#x'%(c.s.r[15],c.s.r[16]))); c.s.r[16]=c.s.r[15]
        elif c.s.pc==mkemu.ENTRY_FROM:
            c.s.pc=mkemu.ENTRY_TO; c.set_stops([]); c.s.status=0
            if verbose: print('entered T2F at 0xA000, step', c.s.steps, '; forced checksum passes:', forced)
            return c, forced
        c.s.status=0; c.step()
    if verbose: print('did not reach app:', c.status_str(), 'pc %05x'%c.s.pc, forced)
    return c, forced
if __name__=='__main__':
    boot(sys.argv[1] if len(sys.argv)>1 else _paths.image())
