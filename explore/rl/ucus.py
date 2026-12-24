"""
Bir kesif ucusu, secimi disaridan verilen. Kural ve RL ayni seyi paylasir: adaylar, 'raf duzeni tamam' durma testi, ise yaramaz
sinirlarin elenmesi. Aday = (sinir, varinca bak/bakma). Secici: f(Z, uygun, bilgi) -> satir. Kural = en kucuk maliyet.
"""
import contextlib,io,math,os,sys,warnings
warnings.filterwarnings("ignore"); sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np
with contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):
    import hizli,hizli_adim
    from ozellik import Kasif2,ozellikler,AD
    from bullet_fly import Fallen,Vehicle
from yapi import Yapi,gercek_pay
from explorer import CELL,YAW_RATE
from world import random_world,project_world
EK=["bak","bak_aci","koridorda","x_disi","y_disi","duzen","koridor_n","en_az_pay"]; D=len(AD)+len(EK)
def olcek(w): return 60.0+7.5*(len(w.rows)-1)*(w.span[1]-w.span[0]+4.0)          # iyi kuralin kabaca suresi, s
def adaylar(e):
    """(sinirlar, matris, uygun, yapi). Ilk n satir bakmadan, sonraki n satir varinca bakarak. Z[:,0]*10 = saniye."""
    F,Z=ozellikler(e); y=Yapi(e.map); n=len(F); ok=y.ise_yarar(F)
    if not ok.any(): ok[:]=True
    X=np.zeros((2*n,D),np.float32); X[:n,:len(AD)]=Z; X[n:,:len(AD)]=Z
    xs=[a for a,_,_ in y.koridor]+[b for _,b,_ in y.koridor]; a,b=(min(xs),max(xs)) if xs else (0,e.w)
    for k,f in enumerate(F):
        aci=0.0; h=e.bakis(f["goal"]%e.w,f["goal"]//e.w)
        if h is not None:
            # varis yonu: yolun son parcasi; kisa yolda simdiki yon
            c=e.yol(f); q=c[-min(len(c),12)]; g=c[-1]; dj,di=g//e.w-q//e.w,g%e.w-q%e.w
            aci=abs((h-(math.atan2(dj,di) if dj or di else e.yaw)+math.pi)%(2*math.pi)-math.pi)
        i,j=f["x"]/CELL,f["y"]/CELL
        s=(0,0,any(p<=i<=q for p,q,_ in y.koridor),i<a or i>b,j<y.y[0] or j>y.y[1],y.duzen,len(y.koridor)/5,y.pay)
        X[k,len(AD):]=s; X[n+k,len(AD):]=s; X[n+k,len(AD)]=1; X[n+k,len(AD)+1]=aci/math.pi; X[n+k,0]+=aci/YAW_RATE/10
    return F,X,np.concatenate([ok,ok]),y
def kural(X,ok,_=None): return int(np.argmin(np.where(ok,X[:,0],np.inf)))
def depo(k):
    if k<0: return project_world(),1.0
    return random_world(np.random.default_rng(k)),float(np.random.default_rng(k+1).uniform(.7,1))
def ucus(k,tk,sec,kaydet=None):
    """sec(X, ok, bilgi) -> satir. kaydet(X, ok, bilgi, satir, saniye) her karardan sonra. Sonuc sozlugu; baslamadan dustuyse n=0."""
    w,fill=depo(k); R=olcek(w); n=baktı=0; fell=False; e=v=None
    with contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):
        v=Vehicle(w,np.random.default_rng(k+7+1000003*tk if k>=0 else 7+tk),fill=fill)
        try:
            K=type("K",(Kasif2,),{"P":{"maliyet":"gercek"}}); v.take_off(); e=K(w,v)
            while not e.done:
                F,X,ok,y=adaylar(e)
                if y.tam: break
                g=dict(R=R,seen=float(e.faces_seen()),yuz=len(w.faces),t=e.clock()-e.begin,w=e.w,xy=[(f["x"],f["y"]) for f in F],e=(e.x,e.y))
                a=sec(X,ok,g); t=e.clock(); n+=1; b=a>=len(F); baktı+=b; e.P["bak"]="full" if b else "none"
                try: e.go(F[a%len(F)])
                finally:
                    if kaydet: kaydet(X,ok,g,a,e.clock()-t)
        except Fallen: fell=True
        gp=gercek_pay(e) if e is not None else [0.0]
        o=dict(k=k,tk=tk,R=R,n=n,t=float(e.clock()-e.begin) if e is not None else 0.0,seen=float(e.faces_seen()) if e is not None else 0.0,kacan=sum(q<.95 for q in gp),
            kotu=sum(q<.975 for q in gp),enaz=min(gp),acik=float(sum(max(0.,.98-q) for q in gp)),fell=fell,bak=baktı/max(n,1),kurtar=e.kurtar if e is not None else 0,tam=bool(e is not None and Yapi(e.map).tam),sinir=e is not None and e.time>=1499,donus=e.spent["turning"] if e is not None else 0.0,yol=float(e.flown) if e is not None else 0.0)
        v.sim.close()
    return o
