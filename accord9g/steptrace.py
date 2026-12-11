import benchrun, can_rx, irq, lkas_serial as ls, struct, sys
m=benchrun.setup(); c=m['c']; r8=lambda o:c._ram[0x3FF4000+o-0x3FF0000]; r16=lambda o: struct.unpack_from('<h',c._ram,0x3FF4000+o-0x3FF0000)[0]
c.set_stops([0x12C0C,0x16314]); prev=None; faults=[]
for ms in range(int(sys.argv[1]) if len(sys.argv)>1 else 4000):
    can_rx.tick(m['RX'],ms,m['TBL'])
    if ms>=300 and ms%10==0: m['L'].send(ls.engaged(0))
    st=irq.run(c,irq.MS)
    while st==1:
        faults.append((hex(c.s.r[6]&0xff) if c.s.pc==0x12C0C else 'SHUTDOWN','%05x'%(c.s.r[31]-4),ms))
        if c.s.pc==0x16314: break
        c.s.status=0; c.step(); st=irq.run(c,1)
    if faults and faults[-1][0]=='SHUTDOWN': break
    s=(r8(0x58b2),r8(0x588c))
    if s!=prev: print('ms',ms,'step',s[0],'assist',s[1],'566e/5670 %d/%d'%(r16(0x566e),r16(0x5670))); prev=s
print('faults',faults[:10])
