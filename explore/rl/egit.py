"""
Kesif sirasini PyBullet'te PPO ile egitir. Puan = -(maliyet saniye)/T0 + ag(ozellikler); ag sifirdan baslar = iyi kural.
  egit.py KLASOR [--tur 200] [--ucus 54] [--isci 18] [--denetim 6]
Her tur son.pt (ayni komut oradan surer); her denetimde den_XXX.pt; KLASOR/DUR dosyasi durdurur.
Tohumlar: egitim 30.000.000+, denetim 20.001.000-47, gelistirme 20.000.000-119, son test 40.000.000+ (burada kullanilmaz).
"""
import argparse,csv,hashlib,json,math,multiprocessing as mp,os,sys,time,warnings
warnings.filterwarnings("ignore"); sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
import numpy as np, torch
from torch import nn
D=22; OZEL=5; T0=1.5; EGIT,DENET,DEN_N=30_000_000,20_001_000,48; DEN_T,TAB_T=2,6; CEZA_YUZ,CEZA_DUS,CEZA_ACIK=1.0,1.0,10.0      # R'nin kati

class Ag(nn.Module):
    def __init__(s,h=64):
        super().__init__()
        s.her=nn.Sequential(nn.Linear(D,h),nn.Tanh(),nn.Linear(h,h),nn.Tanh()); s.puan=nn.Sequential(nn.Linear(3*h,h),nn.Tanh(),nn.Linear(h,1))
        # Elestirmen gercek haritadan bilgi de gorur (OZEL); yalniz egitimde kullanilir, ucarken yok.
        s.dher=nn.Sequential(nn.Linear(D,h),nn.Tanh()); s.deger=nn.Sequential(nn.Linear(2*h+OZEL,h),nn.Tanh(),nn.Linear(h,h),nn.Tanh(),nn.Linear(h,1))
        for l in (s.puan[-1],s.deger[-1]): nn.init.zeros_(l.weight); nn.init.zeros_(l.bias)
    @staticmethod
    def havuz(h,m): return torch.cat([(h*m[...,None]).sum(1)/m.sum(1,keepdim=True),h.masked_fill(~m[...,None].bool(),-1e9).max(1).values],1)
    def aktor(s,x,m):
        h=s.her(x); p=s.havuz(h,m); c=x[...,0]*10; c=c-c.masked_fill(m<.5,1e9).min(1,keepdim=True).values
        return (-c/T0+s.puan(torch.cat([h,p[:,None].expand(-1,h.shape[1],-1)],2))[...,0]).masked_fill(m<.5,-1e9)
    def kritik(s,x,m,oz): return s.deger(torch.cat([s.havuz(s.dher(x),m),oz],1))[:,0]
    def aktor_p(s): return [*s.her.parameters(),*s.puan.parameters()]
    def kritik_p(s): return [*s.dher.parameters(),*s.deger.parameters()]
def ozel(g): return [g["seen"],g["R"]/1000,g["yuz"]/12,g["t"]/g["R"],(1-g["seen"])*g["R"]/1000]

_ag=None
def politika(W,acgoz,rng):
    global _ag
    if _ag is None: torch.set_num_threads(1); _ag=Ag()
    _ag.load_state_dict({a:torch.from_numpy(b) for a,b in W.items()}); son={}
    def sec(X,ok,g):
        with torch.no_grad(): lp=torch.log_softmax(_ag.aktor(torch.from_numpy(X)[None],torch.from_numpy(ok.astype(np.float32))[None])[0],0).numpy().astype(float)
        p=np.exp(lp); a=int(np.argmax(lp)) if acgoz else int(rng.choice(len(lp),p=p/p.sum())); son["lp"]=lp[a]; return a
    return sec,son
def ucur(job):
    """job: (agirliklar ya da None=kural, tohum, acgozlu, gurultu tohumu). Hata olursa ('hata', metin) doner, havuzu bozmaz."""
    try:
        from ucus import ucus,kural
        W,k,acgoz,tk=job; H=[]
        if W is None: return [],ucus(k,tk,kural)
        sec,son=politika(W,acgoz,np.random.default_rng((k,tk,11)))
        def kaydet(X,ok,g,a,dt): H.append([X,ok,ozel(g),a,son["lp"],-dt/g["R"]])
        o=ucus(k,tk,sec,None if acgoz else kaydet); o["ceza"]=CEZA_YUZ*o["kacan"]+CEZA_DUS*o["fell"]+CEZA_ACIK*o["acik"]
        if H: H[-1][5]-=o["ceza"]
        return H,o
    except Exception as h: return "hata",repr(h)[:200]
class Havuz:
    def __init__(s,n): s.n=n; s.ac()
    def ac(s): s.p=mp.get_context("spawn").Pool(s.n,maxtasksperchild=30)
    def kos(s,jobs):
        r=[s.p.apply_async(ucur,(j,)) for j in jobs]; son=time.time()+60+120*math.ceil(len(jobs)/s.n); out=[]; kayip=0
        for q in r:
            try: u=q.get(timeout=max(1,son-time.time()))
            except mp.TimeoutError: kayip+=1; continue
            if u[0]=="hata": print("UYARI ucus hatasi:",u[1],flush=True)
            else: out.append(u)
        if kayip: print("UYARI zaman asimi:",kayip,"ucus, havuz yeniden kuruluyor",flush=True); s.p.terminate(); s.ac()
        return out
def agirlik(ag): return {a:b.detach().cpu().numpy().copy() for a,b in ag.state_dict().items()}
def yaz(yol,n): torch.save(n,yol+".yeni"); os.replace(yol+".yeni",yol)

def ppo(ag,oa,ok_,veri,a,yalniz_kritik=False):
    N=max(len(h[0]) for u in veri for h in u[0]); X,M,O,A,L,V,G=[],[],[],[],[],[],[]
    for H,_ in veri:
        n=len(H); x=np.zeros((n,N,D),np.float32); m=np.zeros((n,N),np.float32)
        for i,h in enumerate(H): x[i,:len(h[0])]=h[0]; m[i,:len(h[0])]=h[1]
        o=np.array([h[2] for h in H],np.float32); r=[h[5] for h in H]
        with torch.no_grad(): v=ag.kritik(*map(torch.from_numpy,(x,m,o))).numpy()
        adv=np.zeros(n,np.float32); s=0.0
        for i in range(n-1,-1,-1): s=r[i]+(v[i+1] if i+1<n else 0.0)-v[i]+a.lam*s; adv[i]=s          # gamma = 1
        X.append(x);M.append(m);O.append(o);A+=[h[3] for h in H];L+=[h[4] for h in H];V.append(adv+v);G.append(adv)
    X,M,O,V,G=[torch.from_numpy(np.concatenate(q)) for q in (X,M,O,V,G)]; A=torch.tensor(A); L=torch.tensor(L,dtype=torch.float32)
    with torch.no_grad(): ac=float(1-((V-ag.kritik(X,M,O))**2).mean()/V.var())
    G=(G-G.mean())/(G.std()+1e-6); n=len(A); kl=0.0; dur=yalniz_kritik; ent=torch.zeros(())
    for ep in range(a.epok):
        for b in torch.randperm(n).split(512):
            vk=((ag.kritik(X[b],M[b],O[b])-V[b])**2).mean(); ok_.zero_grad(); vk.backward(); nn.utils.clip_grad_norm_(ag.kritik_p(),.5); ok_.step()
            if dur: continue
            lp=torch.log_softmax(ag.aktor(X[b],M[b]),1); y=lp.gather(1,A[b,None])[:,0]; q=torch.exp(y-L[b]); ent=-(lp.exp()*lp.clamp(min=-50)).sum(1).mean()
            with torch.no_grad(): f=y-L[b]; kb=float((torch.exp(f)-1-f).mean())
            if kb>2*a.hedef_kl: dur=True; continue
            kay=-torch.min(q*G[b],q.clamp(1-a.kirp,1+a.kirp)*G[b]).mean()-a.ent*ent; oa.zero_grad(); kay.backward(); nn.utils.clip_grad_norm_(ag.aktor_p(),.5); oa.step()
        with torch.no_grad(): lp=torch.log_softmax(ag.aktor(X,M),1); f=lp.gather(1,A[:,None])[:,0]-L; kl=float((torch.exp(f)-1-f).mean())
        dur=dur or kl>a.hedef_kl
    sapma=float((lp.argmax(1)!=torch.argmin(X[...,0].masked_fill(M<.5,1e9),1)).float().mean())
    return dict(kl=kl,ent=float(ent),vk=float(vk),aciklanan=ac,sapma=sapma)          # sapma: kuraldan farkli secme orani

def puanla(son,taban):
    """Politika / kural, depo ortalamasi. J = log(sure orani) + ceza farki; kucuk iyi."""
    # dusen ya da raf kaciran ucus 1500 s sayilir: kisa surdugu icin hizli gorunmesin
    L=lambda s:math.log(1500.0 if s["fell"] or s["kacan"] else max(s["t"],1)); b={}; J,T={},{}
    for t in taban: b.setdefault(t["k"],[]).append(L(t))
    for s in son:
        m=float(np.mean(b[s["k"]])); J.setdefault(s["k"],[]).append(L(s)-m); T.setdefault(s["k"],[]).append(math.log(max(s["t"],1))-m)
    j=np.array([np.mean(v) for v in J.values()]); l=np.array([np.mean(v) for v in T.values()])
    return dict(J=float(j.mean()),J_sh=float(j.std(ddof=1)/len(j)**.5),sure=float(np.exp(l.mean())-1),seen=float(np.mean([s["seen"] for s in son])),kacan=sum(s["kacan"] for s in son),
        kotu=sum(s["kotu"] for s in son),dusen=sum(s["fell"] for s in son),bak=float(np.mean([s["bak"] for s in son])),n=len(son))
def tam_kos(hz,jobs):
    """Butun ucuslar gelene kadar, en cok 3 deneme."""
    out={}
    for _ in range(3):
        kal=[j for j in jobs if (j[1],j[3]) not in out]
        if not kal: break
        for u in hz.kos(kal): out[u[1]["k"],u[1]["tk"]]=u[1]
    return list(out.values()) if len(out)==len(jobs) else None

def main():
    p=argparse.ArgumentParser(); p.add_argument("klasor"); z=p.add_argument
    z("--tur",type=int,default=200); z("--ucus",type=int,default=54); z("--isci",type=int,default=10); z("--denetim",type=int,default=12); z("--ogren",type=float,default=5e-4); z("--isin",type=int,default=3); z("--epok",type=int,default=8)
    z("--kirp",type=float,default=.2); z("--ent",type=float,default=.003); z("--lam",type=float,default=.97); z("--hedef_kl",type=float,default=.02); z("--tohum",type=int,default=0); z("--den_n",type=int,default=DEN_N)
    a=p.parse_args(); os.makedirs(a.klasor,exist_ok=True); yol=lambda x:os.path.join(a.klasor,x); torch.manual_seed(a.tohum); np.random.seed(a.tohum); torch.set_num_threads(6)
    if os.path.exists(yol("DUR")): os.remove(yol("DUR"))
    ag=Ag(); oa=torch.optim.Adam(ag.aktor_p(),lr=a.ogren); ok_=torch.optim.Adam(ag.kritik_p(),lr=1e-3); tur=0; den=[]; hz=Havuz(a.isci); neden="tur bitti"; az=0
    dj=lambda W,n=DEN_T:[(W,DENET+k,True,t) for k in range(a.den_n) for t in range(n)]; ilk=agirlik(ag)
    B=os.path.dirname(os.path.abspath(__file__)); iz=hashlib.md5(b"".join(open(os.path.join(B,f),"rb").read() for f in ("ucus.py","yapi.py","ozellik.py","parca.py","hizli.py","hizli_adim.py","isin.c"))+str(a.den_n).encode()).hexdigest()
    if os.path.exists(yol("son.pt")):
        c=torch.load(yol("son.pt"),weights_only=False)
        if c["iz"]!=iz: raise SystemExit("ucus kodu degismis, bu klasorden surdurulemez")
        ag.load_state_dict(c["ag"]); oa.load_state_dict(c["oa"]); ok_.load_state_dict(c["ok"]); tur,den=c["tur"],c["den"]; torch.manual_seed(a.tohum+1000*tur); print("kaldigi yerden: tur",tur,flush=True)
    tb=json.load(open(yol("taban.json"))) if os.path.exists(yol("taban.json")) else {}
    if tb.get("iz")!=iz:
        tb=dict(iz=iz,taban=tam_kos(hz,dj(None,TAB_T))); assert tb["taban"],"taban eksik"; json.dump(tb,open(yol("taban.json"),"w"))
        s=tam_kos(hz,[j for j in dj(ilk)[:20]]); q={"en buyuk sure farki s":max(abs(x["t"]-next(y["t"] for y in tb["taban"] if (y["k"],y["tk"])==(x["k"],x["tk"]))) for x in s)}; print("sifir ag / kural:",json.dumps(q),flush=True)     # ayni olmali
    taban=tb["taban"]; print("taban: ort %.0f s, seen %.4f, kacan %d, n %d"%(np.mean([s["t"] for s in taban]),np.mean([s["seen"] for s in taban]),sum(s["kacan"] for s in taban),len(taban)),flush=True)
    duz=lambda i:float(np.mean([q["J"] for q in den[max(0,i-2):i+1]]))
    sap=[]; kaydet=lambda: yaz(yol("son.pt"),dict(ag=ag.state_dict(),oa=oa.state_dict(),ok=ok_.state_dict(),tur=tur,den=den,iz=iz))
    while tur<a.tur:
        if os.path.exists(yol("DUR")): neden="DUR dosyasi"; break
        t0=time.time(); W=agirlik(ag); u=[x for x in hz.kos([(W,EGIT+1_000_000*a.tohum+tur*a.ucus+i,False,0) for i in range(a.ucus)]) if x[0]]; tur+=1
        if len(u)<.8*a.ucus:
            az+=1; print("UYARI tur atlandi, ucus",len(u),flush=True)
            if az>=3: neden="ust uste eksik turlar"; break
            continue
        az=0; t1=time.time(); say=ppo(ag,oa,ok_,u,a,tur<=a.isin); s=[x[1] for x in u]; o=lambda k:float(np.mean([x[k] for x in s]))
        if not all(torch.isfinite(q).all() for q in ag.parameters()): neden="ag bozuldu (nan)"; break
        sat=dict(tur=tur,sn=round(t1-t0),ppo_sn=round(time.time()-t1),ucus=len(u),karar=sum(x["n"] for x in s),sure_R=round(float(np.mean([x["t"]/x["R"] for x in s])),4),seen=round(o("seen"),4),kacan=sum(x["kacan"] for x in s),
            dusen=sum(x["fell"] for x in s),bak=round(o("bak"),3),**{k:round(v,4) for k,v in say.items()})
        print(json.dumps(sat),flush=True); yeni=not os.path.exists(yol("gunluk.csv"))
        with open(yol("gunluk.csv"),"a",newline="") as f: w=csv.DictWriter(f,sat); (w.writeheader() if yeni else None); w.writerow(sat)
        neden=None
        if tur%a.denetim==0:
            kaydet(); s=tam_kos(hz,dj(agirlik(ag)))
            if s is None: print("UYARI denetim eksik, atlandi",flush=True); continue
            d=puanla(s,taban); d["tur"]=tur; den.append(d); J=[duz(i) for i in range(len(den))]; e=int(np.argmin(J)); print("DENETIM",json.dumps({k:round(v,4) for k,v in d.items()}),"son3 %.4f en iyi %.4f"%(J[-1],J[e]),flush=True)
            yaz(yol("den_%03d.pt"%tur),dict(ag=ag.state_dict(),den=d,tur=tur)); json.dump(den,open(yol("denetim.json"),"w"),indent=1); son=den[-3:]
            if len(son)==3 and all(q["J"]>.03+2*q["J_sh"] for q in son): neden="uc denetimdir kuraldan kotu"
            elif len(son)==3 and all(q["kacan"]>4 or q["dusen"]>4 for q in son): neden="uc denetimdir raf kaciriyor ya da dusuyor"
        sap.append(say["sapma"])
        if neden is None and tur>=40 and len(sap)>=10 and max(sap[-10:])<.02: neden="politika yerinde sayiyor"
        kaydet()
        if neden: break
    print("BITTI:",neden or "tur bitti","| tur",tur,flush=True); hz.p.terminate()
if __name__=="__main__": main()
