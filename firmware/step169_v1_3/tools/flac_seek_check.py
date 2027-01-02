# step166: flac.cpp の seek(飛ぶ所の探し方)を PC で確かめる。前の探し方と比べる
#   python flac_seek_check.py 曲.flac
import sys,re
d=open(sys.argv[1],'rb').read()
N=len(d);p=4;SI=d[8:42]
while 1:
    q=d[p];p+=4+int.from_bytes(d[p+1:p+4],'big')
    if q&128:break
start=p;MB=SI[2]<<8|SI[3];v=int.from_bytes(SI[10:18],'big');RATE=v>>44;CH=(v>>41&7)+1;BITS=(v>>36&31)+1
T=[]
for i in range(256):
    c=i
    for _ in range(8): c=((c<<1)^7)&255 if c&128 else c<<1
    T.append(c)
def crc8(b):
    c=0
    for x in b:c=T[c^x]
    return c
total=v&(1<<36)-1
def hdr(p):
    h=d[p:p+18]
    if len(h)<18: return None
    bs,r,ch,sz=h[2]>>4,h[2]&15,h[3]>>4,(h[3]>>1)&7
    if bs==0 or r==15 or ch>10 or sz==3 or h[3]&1: return None
    u=h[4];i=5
    if u<128:n=u;e=0
    elif u&0xE0==0xC0:n=u&31;e=1
    elif u&0xF0==0xE0:n=u&15;e=2
    elif u&0xF8==0xF0:n=u&7;e=3
    elif u&0xFC==0xF8:n=u&3;e=4
    elif u&0xFE==0xFC:n=u&1;e=5
    elif u==0xFE:n=0;e=6
    else:return None
    for _ in range(e):
        if h[i]&0xC0!=0x80:return None
        n=n<<6|h[i]&63;i+=1
    if bs==1:b=192
    elif bs<=5:b=576<<(bs-2)
    elif bs==6:b=h[i]+1;i+=1
    elif bs==7:b=(h[i]<<8|h[i+1])+1;i+=2
    else:b=256<<(bs-8)
    R=[0,88200,176400,192000,8000,16000,22050,24000,32000,44100,48000,96000]
    rate=R[r] if 1<=r<=11 else RATE
    if r==12:rate=h[i]*1000;i+=1
    elif r>=13:rate=(h[i]<<8|h[i+1])*(10 if r==14 else 1);i+=2
    if crc8(h[:i])!=h[i]:return None
    bits=[0,8,12,0,16,20,24,32][sz] or BITS
    if rate!=RATE or bits!=BITS or (ch+1 if ch<=7 else 2)!=CH or b>16384:return None
    s=n if h[1]&1 else n*MB
    if s>=total:return None
    return s,b
fr=[]
for m in re.finditer(b'\xff[\xf8\xf9]',d):
    if m.start()>=start:
        x=hdr(m.start())
        if x:fr.append((m.start(),)+x+(d[m.start()+1],))
import bisect
P=[f[0] for f in fr]
def find(p):
    i=bisect.bisect_left(P,p); return fr[i] if i<len(fr) else None
def seek(t):
    lo,hi,ls,hs=start,N,0,total;log=[]
    for it in range(16):
        if not(hi>lo+64 and hs>ls):break
        g=lo+(hi-lo)*(t-ls)//(hs-ls)
        if g>=hi:g=hi-1
        f=find(g)
        if not f or f[0]>=hi:
            if g<=lo:break
            hi=g;continue
        a,s,b,_=f
        if s<=t<s+b:return a,t-s,it,'bin'
        if s>t:hi,hs=a,s
        else:
            lo,ls=a,s
            if hi-a<8192:break
    f=find(lo);a,s=f[0],f[1]
    if s>t:a,s=start,0
    return a,t-s,it,'lin'
def seek2(t):
    lo,hi,ls,hs=start,N,0,total;half=False;it=0
    while it<40 and hi>lo+64 and hs>ls:
        it+=1;w=hi-lo
        g=lo+(w//2 if half else w*(t-ls)//(hs-ls))
        if g>=hi:g=hi-1
        f=find(g)
        if not f or f[0]>=hi:
            if g<=lo:break
            hi=g
        else:
            a,s,b,_=f
            if s<=t<s+b:return a,t-s,it
            if s>t:hi,hs=a,s
            else:
                lo,ls=a,s
                if hi-a<8192:break
        half=not half and hi-lo>w//2
    f=find(lo);a,s=f[0],f[1]
    if s>t:a,s=start,0
    return a,t-s,it
import random
random.seed(1)
Q=[random.randrange(total) for _ in range(4000)]+[f[1] for f in fr]+[f[1]+f[2]-1 for f in fr]
o=[seek(x) for x in Q];n=[seek2(x) for x in Q]
print('前: 捨てる最大',max(x[1] for x in o),'1秒以上捨てる割合',sum(x[1]>RATE for x in o)/len(o),'平均の回数',sum(x[2]+1 for x in o)/len(o))
print('新: 捨てる最大',max(x[1] for x in n),'平均の回数',sum(x[2] for x in n)/len(n),'最大',max(x[2] for x in n))
print('場所が正しい',all(any(f[0]==a for f in [find(a)]) and find(a)[1]+k==q for (a,k,_),q in zip(n,Q)))