"""
Egitim bittikten sonra.
  secim : son kayit + denetimde en iyi iki kayit, 40 YENI secim deposunda (20.002.000+) x 6 tohum, kuralla eslesik; en iyisi secilir.
  test  : secilen kayit + kural, 60 TEST deposunda (40.000.000+) x 6 tohum. BIR KEZ calistirilir; sonuc ne cikarsa o yazilir.
  secim_test.py secim|test KLASOR [KAYIT.pt]
Olcut (once karar verildi): depo icinde log sure ortalamasi farki, 95 % araligi tamamen sifirin altindaysa "RL kurali gecti".
Birlikte sart: kacan yuz artmaz, dusen artmaz, 1500 s siniri artmaz. Dusen/kacan ucus 1500 s sayilir.
"""
import sys,os,json,math,glob,multiprocessing as mp
import numpy as np
SEC,TEST=20_002_000,40_000_000
def f(j):
    import torch; torch.set_num_threads(1)
    from egit import politika
    from ucus import ucus,kural
    ad,W,k,tk=j
    try:
        o=ucus(k,tk,kural if W is None else politika(W,True,None)[0])
    except Exception as h: o=dict(k=k,tk=tk,hata=repr(h)[:150],t=1500.,fell=True,kacan=0,sinir=False,seen=0.)
    o["ad"]=ad; return o
def ozet(d,adlar):
    L=lambda o:math.log(1500. if o.get("fell") or o.get("kacan") else max(o["t"],1))
    K=sorted({o["k"] for o in d}); out={}
    for ad in adlar:
        x=np.array([np.mean([L(o) for o in d if o["ad"]==ad and o["k"]==k])-np.mean([L(o) for o in d if o["ad"]=="kural" and o["k"]==k]) for k in K])
        h=2.0*x.std(ddof=1)/len(x)**.5 if len(x)>1 else 0; q=[o for o in d if o["ad"]==ad]
        out[ad]=dict(fark=100*(math.exp(x.mean())-1),alt=100*(math.exp(x.mean()-h)-1),ust=100*(math.exp(x.mean()+h)-1),ort_s=float(np.mean([o["t"] for o in q])),
            kacan=sum(o.get("kacan",0) for o in q),dusen=sum(bool(o.get("fell")) for o in q),sinir=sum(bool(o.get("sinir")) for o in q),hata=sum("hata" in o for o in q),n=len(q),
            en_kotu_depo=100*(math.exp(x.max())-1),depo_kazanan=int((x<0).sum()),depo=len(x))
        print(ad,json.dumps({a:round(v,2) if isinstance(v,float) else v for a,v in out[ad].items()}),flush=True)
    return out
if __name__=="__main__":
    mod,kl=sys.argv[1],sys.argv[2]; sys.path.insert(0,os.path.join(kl,"kod")); import torch
    yuk=lambda p:{a:b.numpy() for a,b in torch.load(p,weights_only=False)["ag"].items()}
    if mod=="secim":
        den=json.load(open(os.path.join(kl,"denetim.json"))); J=[np.mean([q["J"] for q in den[max(0,i-2):i+1]]) for i in range(len(den))]
        tur=sorted({den[-1]["tur"],*[den[i]["tur"] for i in np.argsort(J)[:3]]})[-3:]; A={"tur%03d"%t:yuk(os.path.join(kl,"den_%03d.pt"%t)) for t in tur}; depo,ad="secim",[SEC+k for k in range(40)]
    else:
        A={"rl":yuk(sys.argv[3])}; depo,ad="test",[TEST+k for k in range(60)]
        if os.path.exists(os.path.join(kl,"test.json")): raise SystemExit("test zaten yapildi; tekrar calistirilmaz")
    jobs=[(a,W,k,tk) for k in ad for tk in range(6) for a,W in [("kural",None),*A.items()]]
    print(depo,"ucus",len(jobs),"kayitlar",list(A),flush=True)
    with mp.get_context("spawn").Pool(10,maxtasksperchild=20) as p: d=p.map(f,jobs,chunksize=1)
    r=ozet(d,list(A)); json.dump(dict(ucus=d,ozet=r),open(os.path.join(kl,depo+".json"),"w"))
