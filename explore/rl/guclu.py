"""Daha guclu basit kurallar: S = saniye - agirlik.ozellik, en kucuk S. guclu.py ayar | guclu.py tekrar AD AD"""
import sys,os,json,math,multiprocessing as mp
D=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[D]
import numpy as np
I=dict(yakin=5,ayni=7,raf=8,bil=9,kor=16,xd=17)
KUR={"taban":{}, **{"A%d"%w:{"bil":w} for w in (10,20,30,40)}, "B":{"bil":20,"raf":7,"yakin":-3.5,"kor":-2.5,"xd":-4}, **{"C%d"%a:{"ayni":a} for a in (4,8,15)}}
def f(j):
    from ucus import ucus,kural
    ad,k,tk=j; w=KUR[ad]
    def sec(X,ok,g):
        Y=X[:,:1].copy(); Y[:,0]-=sum(v*X[:,I[a]] for a,v in w.items())/10; n=len(X)//2; ok=ok.copy(); ok[n:]=False; return kural(Y,ok)
    o=ucus(k,tk,sec); o["ad"]=ad; return o
if __name__=="__main__":
    from secim_test import ozet
    adlar=list(KUR) if sys.argv[1]=="ayar" else ["taban",*sys.argv[2:]]; T=range(3) if sys.argv[1]=="ayar" else range(3,9)
    with mp.get_context("spawn").Pool(10,maxtasksperchild=20) as p: d=p.map(f,[(a,20_000_100+k,t) for k in range(20) for t in T for a in adlar],chunksize=1)
    json.dump(d,open(D+"/guclu_%s.json"%sys.argv[1],"w"))
    for o in d: o["ad"]="kural" if o["ad"]=="taban" else o["ad"]
    ozet(d,[a for a in adlar if a!="taban"])
