"""
explore/fly.py'yi yeni kesif kararlariyla Gazebo'da ucurur; repo dosyasi degismez.
  gz_kesif.py --rule yeni|guclu:{"bil":20}|KAYIT.pt --out KLASOR
Karar kodu PyBullet'tekiyle ayni dosyalar. Gercek harita yalniz ucus bittikten sonra puanlamada okunur.
"""
import sys,os,json,hashlib
D=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[D,os.path.dirname(D)]
import numpy as np
import fly
from fly import GazeboExplorer
from ozellik import Kasif2
from ucus import adaylar,kural
from yapi import Yapi,gercek_pay
class GK(Kasif2):
    """Kasif2'nin kararlari, GazeboExplorer'in ucusu (beklerken simulatoru kendisi ilerletmez)."""
    def __init__(self,*a):
        self.bitir=False; self.P={"maliyet":"gercek","bak":"none"}; self.karar=[]; GazeboExplorer.__init__(self,*a)
    def wait(self,*a): return GazeboExplorer.wait(self,*a)
    def go(self,f):
        t=super().go(f)
        if f is not None: print("[EXPLORE] %5.0f s %d frontiers, faces %.3f"%(self.time,len(self.frontiers),Yapi(self.map).pay),flush=True)
        return t
def secen(sec):
    def choose(e):
        F,X,ok,y=adaylar(e)
        if y.tam: e.bitir=True; return None
        a=sec(X,ok); e.P["bak"]="full" if a>=len(F) else "none"; e.karar.append((round(e.time,1),a,len(F))); return F[a%len(F)]
    return choose
def yap(ad):
    if ad=="yeni": return kural
    if ad.startswith("guclu:"):
        from guclu import I
        w=json.loads(ad[6:])
        def sec(X,ok):
            Y=X[:,:1].copy(); Y[:,0]-=sum(v*X[:,I[a]] for a,v in w.items())/10; ok=ok.copy(); ok[len(X)//2:]=False; return kural(Y,ok)
        return sec
    import torch; from egit import politika
    s,_=politika({a:b.numpy() for a,b in torch.load(ad,weights_only=False)["ag"].items()},True,None); return lambda X,ok: s(X,ok,None)
eski=fly.score
def score(e,layout,template):
    r=eski(e,layout,template); p=gercek_pay(e); y=Yapi(e.map)
    r.update(finished=bool(y.tam or not e.frontiers),complete=bool(y.tam),decisions=len(e.karar),looks=sum(a>=n for _,a,n in e.karar),face_share_min=round(min(p),4),faces_missed=sum(q<.95 for q in p),
        rescues=e.kurtar,code=hashlib.md5(open(D+"/ozellik.py","rb").read()).hexdigest()[:8]); return r
if __name__=="__main__":
    ad=sys.argv[sys.argv.index("--rule")+1]; fly.GazeboExplorer=GK; fly.score=score; fly.RULES[ad]=secen(yap(ad)); import asyncio; asyncio.run(fly.main())
