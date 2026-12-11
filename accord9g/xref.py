import struct, collections
def calls(b, lo=0x1800, hi=0x38000):
    out=collections.defaultdict(list)
    for a in range(lo, hi-4, 2):
        h1,h2=struct.unpack_from('<HH',b,a)
        if ((h1>>6)&0x1f)==0x1e and (h1>>11)!=0 and not (h2&1):
            d=((h1&0x3f)<<16)|h2
            if d&0x200000: d-=0x400000
            t=a+d
            if lo<=t<hi: out[t].append((a,h1>>11))
    return out
if __name__=='__main__':
    import sys
    b=open(sys.argv[1],'rb').read(); X=calls(b)
    for t in [int(x,16) for x in sys.argv[2:]]:
        print(hex(t),'called from',[(hex(a),'r%d'%r) for a,r in X[t]][:12])
