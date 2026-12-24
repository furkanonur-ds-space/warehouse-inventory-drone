"""Kural, dondurulmus guclu formul ve uc RL, 60 YENI depoda (50.000.000+) x 6 tohum. BIR KEZ.
Asil soru (onceden yazili): RL (uc egitimin depo ortalamasi) / guclu formul, log sure; 95 % araligi tamamen sifirin altindaysa RL formulu de gecti."""
import sys,os,json,math,multiprocessing as mp
D=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[D]
import numpy as np
S0=int(os.environ.get("S0",50_000_000)); CIK=os.environ.get("CIK","son_kars.json"); ND=int(os.environ.get("ND",60)); NT=int(os.environ.get("NT",6)); RL=("rl","rl_t1","rl_t2")
def g(j):
    import guclu,secim_test
    ad,W,k,t=j
    if ad!="guclu": return secim_test.f(j)
    try: o=guclu.f((W,k,t))
    except Exception as h: o=dict(k=k,tk=t,hata=repr(h)[:150],t=1500.,fell=True,kacan=0)
    o["ad"]="guclu"; return o
if __name__=="__main__":
    if os.path.exists(D+"/"+CIK): raise SystemExit("zaten yapildi")
    import torch; from secim_test import ozet
    yuk=lambda p:{a:b.numpy() for a,b in torch.load(D+p,weights_only=False)["ag"].items()}; A=dict(zip(RL,map(yuk,("/policies/seed0.pt","/policies/seed1.pt","/policies/seed2.pt"))))
    with mp.get_context("spawn").Pool(10,maxtasksperchild=20) as p: d=p.map(g,[(a,W,S0+k,t) for k in range(ND) for t in range(NT) for a,W in [("kural",None),("guclu",sys.argv[1]),*A.items()]],chunksize=1)
    json.dump(dict(formul=sys.argv[1],ucus=d),open(D+"/"+CIK,"w")); print("KURALA GORE, formul",sys.argv[1]); ozet(d,["guclu",*RL])
    L=lambda o:math.log(1500. if o.get("fell") or o.get("kacan") else max(o["t"],1)); K=range(S0,S0+ND); m=lambda a:np.array([np.mean([L(o) for o in d if o["ad"]==a and o["k"]==k]) for k in K]); G=m("guclu")
    for ad,x in [*((a,m(a)-G) for a in RL),("uc RL ort",np.mean([m(a) for a in RL],0)-G)]:
        h=2.0*x.std(ddof=1)/ND**.5; print("FORMULE GORE %-10s %+.1f%% [%+.1f %+.1f] kazandigi depo %d/%d"%(ad,*(100*(math.exp(v)-1) for v in (x.mean(),x.mean()-h,x.mean()+h)),(x<0).sum(),ND))
