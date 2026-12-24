"""Ayarlanabilir kesif karari: hangi sinir + varinca ne kadar donulecek. Repo dosyasi degismez.
P (sozluk): bak = full|min|none ; maliyet = eski|gercek ; teta = {ozellik: saniye agirligi}. Bos P = bugunku cheapest."""
import os, sys, math
A=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,A)
import numpy as np
from explorer import CELL,SPEED,YAW_RATE,LOOK_EVERY,TOF_FOV,wrap
from bullet_fly import BulletExplorer
RUN_S,BEND_S=1.86,0.24
GORUS=TOF_FOV/2-math.radians(15)      # bu aciya girince bilinmeyen goruste sayilir
class Kasif(BulletExplorer):
    P={}
    bos=0                              # hicbir sey ogretmeyen gidis
    def yol(self,f):
        c,out=f["goal"],[]
        while c>=0: out.append(c); c=self.back.flat[c]
        return np.array(out[::-1])
    def bakis(self,i,j):
        """(i,j) hucresinden 1 m icindeki bilinmeyenin yonu, yoksa None (Explorer.go ile ayni)."""
        r=int(1.0/CELL); a,b=max(0,j-r),max(0,i-r)
        jj,ii=np.nonzero(self.map[a:j+r+1,b:i+r+1]==0)
        return None if not len(jj) else math.atan2(jj.mean()+a-j,ii.mean()+b-i)
    def donulecek(self,yaw,hedef):
        bak=self.P.get("bak","full")
        if hedef is None or bak=="none": return None
        d=wrap(hedef-yaw)
        if bak=="full": return hedef
        if abs(d)<=GORUS: return None
        return yaw+math.copysign(abs(d)-GORUS,d)
    def tahmin(self,f):
        """Yol + durup kalkma + yoldaki donusler + varistaki bakis, saniye (follow() ile ayni bolme)."""
        cells=self.yol(f); p=np.column_stack([(cells%self.w+.5)*CELL,(cells//self.w+.5)*CELL])
        s=max(1,int(LOOK_EVERY/CELL)); p=np.vstack([p[s::s],p[-1:]])
        x,y,h=self.x,self.y,self.yaw; uz=don=0.0; kos=0; yeni=True
        for px,py in p:
            leg=math.hypot(px-x,py-y)
            if leg<1e-6: continue
            n=math.atan2(py-y,px-x); b=abs(wrap(n-h))
            if b>math.radians(50): don+=b; kos+=1
            elif yeni: kos+=1
            yeni=False; uz+=leg; x,y,h=px,py,n
        g=self.donulecek(h,self.bakis(f["goal"]%self.w,f["goal"]//self.w))
        bak=0.0 if g is None else abs(wrap(g-h))
        return uz,kos,don,bak
    def sec(self):
        P=self.P; th=P.get("teta",{}); en=None
        F=self.frontiers; xy=np.array([(f["x"],f["y"]) for f in F])
        for f in F:
            if P.get("maliyet","eski")=="eski":
                b=math.atan2(f["y"]-self.y,f["x"]-self.x); s=f["distance"]/SPEED+abs(wrap(b-self.yaw))/YAW_RATE
            else:
                uz,kos,don,bak=self.tahmin(f); s=1.05*uz+RUN_S*kos+(don+bak)/YAW_RATE
            if th:
                d=np.hypot(*(xy-(f["x"],f["y"])).T)
                z=dict(gain=f["gain"],size=min(f["size"],5)/5,yakin=min((d<3).sum()-1,5)/5,
                       uzak=float(d.mean())/10,koridor=float(abs(f["x"]-self.x)<0.6),
                       kenar=min(f["x"],self.w*CELL-f["x"])/10)
                s-=sum(th[k]*z[k] for k in th)
            if en is None or s<en[0]: en=(s,f)
        return en[1]
    def go(self,f):
        before=self.clock(); known=np.count_nonzero(self.map)
        self.follow(self.yol(f))
        j,i=int(self.y/CELL),int(self.x/CELL)
        g=self.donulecek(self.yaw,self.bakis(i,j))
        if g is not None: self.turn(g)
        if np.count_nonzero(self.map)==known:
            type(self).bos; self.bos+=1
            jj,ii=np.ogrid[:self.h,:self.w]; self.given_up|=np.hypot(jj-j,ii-i)*CELL<0.3
        self.look_for_frontiers()
        return self.clock()-before
