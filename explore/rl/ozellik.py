"""Sinirlarin ozellikleri (yalniz dronun kendi haritasindan) ve basit atlama kurali."""
import math
import numpy as np, cv2
from explorer import CELL,wrap
import parca
from yapi import Yapi
RUN_S,BEND_S=1.86,0.24
AD=["maliyet","yol","donus","gain","size","yakin","uzak","ayni_koridor","raf1m","bilinmeyen3m","delik","bilinen","sinir_n","kalan"]
def ozellikler(e):
    """(sinirlar, matris): her satir bir sinir. Hicbiri gercek haritayi okumaz."""
    F=e.frontiers; m=e.map; bil=(m==0).astype(np.uint8)
    # bilinmeyende sigan en buyuk cemberin yaricapi: zemindeki benek raf saklayamaz
    dt=cv2.distanceTransform(bil,cv2.DIST_L2,3)*CELL
    I=cv2.integral(bil); H=cv2.integral((m==2).astype(np.uint8))
    def oran(S,j,i,r):
        a,b,c,d=max(0,j-r),min(e.h,j+r+1),max(0,i-r),min(e.w,i+r+1); return (S[b,d]-S[a,d]-S[b,c]+S[a,c])/((b-a)*(d-c))
    xy=np.array([(f["x"],f["y"]) for f in F]); Z=np.empty((len(F),len(AD)),np.float32); bilinen=float(np.mean(m>0))
    for k,f in enumerate(F):
        uz,kos,don,_=e.tahmin(f); s=1.05*uz+RUN_S*kos+don/parca.YAW_RATE
        j,i=int(f["y"]/CELL),int(f["x"]/CELL); r=int(.6/CELL); d=np.hypot(*(xy-xy[k]).T)
        delik=float(dt[max(0,j-r):j+r+1,max(0,i-r):i+r+1].max())
        Z[k]=(s/10,uz/10,don/math.pi,f["gain"],min(f["size"],5)/5,min((d<3).sum()-1,5)/5,d.mean()/10,abs(f["x"]-e.x)<.6,
              oran(H,j,i,int(1/CELL))*10,oran(I,j,i,int(3/CELL)),min(delik,1.5),bilinen,min(len(F),20)/20,min(e.clock()-e.begin,1500)/1500)
    return F,Z
def atla(F,Z,P):
    """Basit kural: kucuk delik ve kisa sinir gidilmeye degmez."""
    return np.array([(z[10]>=P.get("delik",0)) and (f["size"]>=P.get("boy",0)) and z[3]>=P.get("gain",0) for f,z in zip(F,Z)],bool)
class Kasif2(parca.Kasif):
    P={}
    def __init__(self,*a):
        self.bitir=False; super().__init__(*a)
    kurtar=0
    def look_for_frontiers(self):
        """Sinir kalmadiysa ama raf duzeni eksikse: dronun gectigi yer bostur, oradaki hayalet engelleri sil ve yeniden ara."""
        super().look_for_frontiers()
        if self.kurtar>=5 or not getattr(self,"track",None): return
        # Duzen belli, eksik koridor biliniyor ama oradaki sinir "vazgecildi" diye gizliyse bosuna gezme, hemen geri don.
        y=Yapi(self.map)
        if y.tam or (self.frontiers and (not y.duzen or y.ise_yarar(self.frontiers).any())): return
        self.kurtar+=1; iz=np.ones((self.h,self.w),np.uint8)
        for x,y in [*self.track,(self.x,self.y)]: iz[min(max(int(y/CELL),0),self.h-1),min(max(int(x/CELL),0),self.w-1)]=0
        b=(cv2.distanceTransform(iz,cv2.DIST_L2,5)*CELL<=.12)&(self.map==2)
        self.map[b]=1; self.hit_count[b]=0; self.given_up[:]=False; super().look_for_frontiers()
    @property
    def done(self): return self.bitir or super().done
    def sec(self):
        F,Z=ozellikler(self)
        if self.P.get("dur"):
            y=Yapi(self.map)
            if y.tam: self.bitir=True; return None
            ok=y.ise_yarar(F) if self.P["dur"]>1 else np.ones(len(F),bool)
            if not ok.any(): ok[:]=True
            return F[int(np.argmin(np.where(ok,Z[:,0],np.inf)))]
        ok=atla(F,Z,self.P)
        if not ok.any(): self.bitir=True; return None
        return F[int(np.argmin(np.where(ok,Z[:,0],np.inf)))]
    def go(self,f):
        """Onu kapali diye durduysa eldeki olcum eskidir: yeni tarama bekle ve bilinmeyene dogru bak (eski davranis). Yoksa yerinde takilir."""
        if f is None: return 0.0
        bas,dur=self.clock(),self.stops; super().go(f)
        if self.stops>dur:
            son=self.clock(); self.wait(lambda: self.clock()-son>=.35,1.0)
            h=self.bakis(int(self.y/CELL),int(self.x/CELL))
            if h is not None: self.turn(h)
            self.look_for_frontiers()
        return self.clock()-bas
