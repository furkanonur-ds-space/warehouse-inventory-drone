"""
Raf duzeni tamam mi? Yalniz dronun kendi haritasindan. Bilinen varsayimlar: raflar y boyunca, raf derinligi 1,1 m,
en dar koridor 0,5 m, dis siralarin arkasinda etiket yok. Yuz: bir yani zemin olan, en az 2 m uzun dolu sutun.
"""
import numpy as np
from explorer import CELL
from world import RACK_DEPTH
DAR=0.5; KENAR=3; ORT=0.98
def yuzler(m):
    """[(sutun, yon)] soldan saga; yon +1: yuz buyuk x'e bakar."""
    h,w=m.shape; d=m==2; z=m==1; out=[]
    for yon in (1,-1):
        f=np.zeros_like(d)
        for s in (1,2,3,4):                              # yuzun onunde 5-20 cm icinde gorulmus zemin
            if yon>0: f[:,:-s]|=z[:,s:]
            else: f[:,s:]|=z[:,:-s]
        a=d&f; a[:, :KENAR]=0; a[:,-KENAR:]=0
        g=a.copy(); g[:,1:]|=a[:,:-1]; g[:,:-1]|=a[:,1:]; n=g.sum(0).astype(int)
        while True:
            i=int(np.argmax(n))
            if n[i]*CELL<2.0: break
            j=n[max(0,i-1):i+2]; i0=max(0,i-1)+int(np.flatnonzero(j==j.max()).mean()); out.append((i0,yon)); n[max(0,i-6):i+7]=0
    return sorted(out)
class Yapi:
    """duzen: butun koridorlar bulundu mu. tam: ustelik her yuzun >= %98'i goruldu mu. koridor: [(sol, sag, eksik)]."""
    def __init__(s,m):
        Y=yuzler(m); h,w=m.shape
        while Y and Y[0][1]<0: Y.pop(0)                   # dis siranin arkasi
        while Y and Y[-1][1]>0: Y.pop()
        s.n=len(Y); s.duzen=s.tam=False; s.koridor=[]; s.pay=0.0; s.y=(0,h)
        if s.n<2: return
        tek=all(y==(1 if k%2==0 else -1) for k,(_,y) in enumerate(Y)); x=[i*CELL for i,_ in Y]
        # sonraki koridora yer kalmis mi: arkasi (2 raf) + en dar koridor + raf; iki koridor arasi iki raftan genis mi
        yer=2*RACK_DEPTH+DAR+RACK_DEPTH
        disi=x[0]<yer and w*CELL-x[-1]<yer; ara=all(x[k+1]-x[k]<2*RACK_DEPTH+DAR for k in range(1,s.n-1,2))
        d=(m==2); dol=[d[:,max(0,i-2):i+3].any(1) for i,_ in Y]; U=[np.flatnonzero(q) for q in dol]
        # ortak boy: yuzlerin en ucu; tek hucrelik kacaklara karsi 2. uc
        a,b=int(min(q[1] for q in U)),int(max(q[-2] for q in U)); s.y=(a,b); z=m==1
        uc=False
        if tek:
            g=[(Y[k][0]+Y[k+1][0])//2 for k in range(0,s.n,2)]; uc=any(z[max(0,a-12):max(1,a-3),i].any() for i in g) and any(z[b+4:b+13,i].any() for i in g)
        pay=[q[a:b+1].mean() for q in dol]; s.pay=float(min(pay))
        gen=all(x[k+1]-x[k]<2.8 for k in range(0,s.n-1,2))         # en genis koridor 2,6 m
        s.duzen=bool(tek and disi and ara and uc and gen)
        if tek: s.koridor=[(Y[k][0],Y[k+1][0],min(pay[k],pay[k+1])<ORT) for k in range(0,s.n,2)]
        s.tam=s.duzen and s.pay>=ORT
    def ise_yarar(s,F):
        """Sinir basina: raf bulmaya yarar mi? Duzen eksikken hepsi yarar; tamamsa yalniz eksik koridorlarin icindekiler."""
        if not s.duzen: return np.ones(len(F),bool)
        return np.array([any(q and a-2<=f["x"]/CELL<=b+2 for a,b,q in s.koridor) for f in F],bool)
def gercek_pay(e):
    """Gercek yuzlerin gorulen paylari (yalniz puanlama)."""
    out=[]; ox,oy=e.world.origin
    for x,lo,hi,_ in e.world.faces:
        i=round((x-ox)/CELL); out.append(float((e.map[round((lo-oy)/CELL):round((hi-oy)/CELL),i-2:i+2]==2).any(1).mean()))
    return out
