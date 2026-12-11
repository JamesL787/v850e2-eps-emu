import _paths
import bootrun, collections, sys
c, forced = bootrun.boot(sys.argv[1] if len(sys.argv)>1 else _paths.image())
n0=len(c._log); s0=c.s.steps
pcs=collections.Counter(); lowpc=None
for k in range(int(sys.argv[2]) if len(sys.argv)>2 else 300):
    c.run(10000); pcs[c.s.pc&~0xf]+=1
    if c.s.pc<0x1800 and lowpc is None: lowpc=(c.s.steps,c.s.pc,c.s.sr[0],c.s.sr[4])
    if c.s.status not in (0,2): break
print('status',c.status_str(),'pc %05x steps after entry %d'%(c.s.pc,c.s.steps-s0))
print('psw %x eipc %x ecr %x fepc %x'%(c.psw,c.s.sr[0],c.s.sr[4],c.s.sr[2]))
print('first pc<0x1800 (vector/boot) after entry:', lowpc and tuple(hex(x) for x in lowpc))
print('pc buckets',[('%05x'%p,n) for p,n in pcs.most_common(10)])
app=c._log[n0:]
acc=collections.OrderedDict()
for st,pc,a,n,w,v in app:
    k=(a,n,'W' if w else 'R')
    if k not in acc: acc[k]=[0,pc,v]
    acc[k][0]+=1; acc[k][2]=v
print('app peripheral accesses: %d distinct, %d total'%(len(acc),len(app)))
ic=[(a,v) for (a,n,rw),(cnt,pc,v) in acc.items() if rw=='W' and 0x3fff110<=a<0x3fff200]
print('IC registers written (addr, last value):',[(hex(a),hex(v)) for a,v in ic])
unm=[(hex(a), (a-0x3fff110)//2, hex(0x80+0x10*((a-0x3fff110)//2))) for a,v in ic if not (v&0x40)]
print('unmasked (MK=0): addr, n, vector:',unm)
import pickle; pickle.dump({'acc':acc,'forced':forced},open(_paths.out('apprun_out.pkl'),'wb'))
