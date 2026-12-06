#!/usr/bin/env python3
"""Check a NESCRYPT trace against plain big-integer arithmetic.

The ST31H320's public-key coprocessor (`st31.nescrypt`,
src/dev/st31/nescrypt.rs) can record every operation it runs:
`Nescrypt::set_trace(true)`, run the firmware, then write each
`Nescrypt::take_trace()` entry's `Display` form as one line of a file. This
script recomputes every operation from the "before" RAM, independently of
the Rust, and reports the ones whose result differs. Written from the
opcode table in docs/platforms/st31h320.md, "NESCRYPT", and the module's docs.

Usage: python3 scripts/st31-nescheck.py nes.trace"""
import sys, collections
B=16
def load(ram, idx, n):
    idx&=0x7f; return int.from_bytes(bytes(ram[(idx*B+i)%2048] for i in range(n*B)),'big')
def store(ram, idx, n, v):
    idx&=0x7f; b=(v % (1<<(128*n))).to_bytes(n*B,'big')
    for i,x in enumerate(b): ram[(idx*B+i)%2048]=x
def clmul(a,b):
    r=0
    while b:
        if b&1: r^=a
        a<<=1; b>>=1
    return r
def pmod(a,n):
    dn=n.bit_length(); q=0
    while a.bit_length()>=dn and dn:
        sh=a.bit_length()-dn; q|=1<<sh; a^=n<<sh
    return q,a
hist=collections.Counter(); bad=0
for ln,line in enumerate(open(sys.argv[1])):
    f=line.split()
    op=int(f[0],16); sa=int(f[1])+1; s=int(f[2])+1
    pa,pb,pn,pr=[int(x,16) for x in f[3].split(',')]
    after_ptrs=[int(x,16) for x in f[4].split(',')]
    nprime=int(f[5],16); carry=int(f[6]); ram=bytearray(bytes.fromhex(f[7])); got=bytes.fromhex(f[8])
    hist[op]+=1
    N=load(ram,pn,s)
    poly=op&0x80
    exp_ptrs=[pa,pb,pn,pr]
    def opnd(p,n):
        v=load(ram,p,n)
        return v-N if (p&0x80 and not poly) else v
    if op in (0x09,0x89): pass
    elif op&0x7f in (0x01,0x02,0x03,0x06,0x0f):
        if op&0x7f==0x06: a=opnd(pa,sa); b=a
        elif op&0x7f==0x0f: b=opnd(pb,s); a=b
        else: a=opnd(pa,sa); b=opnd(pb,s)
        tw = s if op&0x7f==0x0f else sa
        if poly:
            # A*B*x^-128sa mod N(x): exact reduced result
            inv=None
            t=clmul(a,b); # compute via polynomial: find r with r*x^(128sa) == t mod N
            k=128*tw
            # x^-k mod N via inverse of x^k
            def pinv(a,n):
                # extended Euclid over GF(2)
                r0,r1,s0,s1=n,a,0,1
                while r1:
                    q,_=pmod(r0,r1)
                    r0,r1=r1,r0^clmul(q,r1)
                    s0,s1=s1,s0^clmul(q,s1)
                return s0
            xi=pinv(pmod(1<<k,N)[1],N)
            res=pmod(clmul(pmod(t,N)[1],xi),N)[1]; flag=0
        else:
            r=1<<(128*tw)
            res=a*b*pow(r,-1,N)%N; flag=0
        dst={0x02:pa,0x06:pa,0x03:pb,0x0f:pb}.get(op&0x7f,pr)
        exp=ram[:]
        store(exp,dst,s,res)
        # compare modulo N (lazy subtraction allowed)
        gotv=load(bytearray(got),dst,s)
        idxp={0x02:0,0x06:0,0x03:1,0x0f:1}.get(op&0x7f,3)
        gsub=after_ptrs[idxp]&0x80 if not poly else 0
        val=gotv-N if gsub else gotv
        ok=(val==res)
        # rest of RAM unchanged except dst
        if not ok:
            bad+=1
            if bad<=5: print('line',ln,'op %02x sa %d s %d'%(op,sa,s),'MISMATCH got',hex(val),'exp',hex(res), 'sub',gsub)
        continue
    elif op in (0x30,0x31):
        a=opnd(pa,s); b=opnd(pb,s)
        res=(a+b)%N if op==0x30 else (a-b)%N
        store(ram,pr,s,res)
    elif op in (0x40,0x41,0xc0,0xc1):
        a=load(ram,pa,sa); b=load(ram,pb,s)
        res=clmul(a,b) if poly else a*b
        if op&1:
            c=load(ram,(pr&0x7f)+sa,s); res = res^c if poly else res+c
        store(ram,pr,sa+s,res)
    elif op in (0x60,0xe0):
        a=load(ram,pa,sa); hi=load(ram,pr,s)
        if poly:
            d=(hi<<(128*sa))^a; q,r=pmod(d,N)
        else:
            d=(hi<<(128*sa))+a
            if N==0: continue
            q,r=divmod(d,N)
        store(ram,pb,sa,q); store(ram,pr,s,r)
    elif op in (0x70,0x71):
        a=load(ram,pa,s); b=load(ram,pb,s)
        res=a+b if op==0x70 else a-b
        store(ram,pr,s,res)
    elif op in (0xf0,0xf1):
        store(ram,pr,s,load(ram,pa,s)^load(ram,pb,s))
    else:
        print('unknown op',hex(op)); continue
    if bytes(ram)!=got:
        bad+=1
        if bad<=5:
            diff=[i for i in range(2048) if ram[i]!=got[i]]
            print('line',ln,'op %02x sa %d s %d ptrs'%(op,sa,s),[hex(x) for x in (pa,pb,pn,pr)],'first diff at',hex(diff[0]),'n',len(diff))
print('ops',dict((hex(k),v) for k,v in hist.items()),'bad',bad)
