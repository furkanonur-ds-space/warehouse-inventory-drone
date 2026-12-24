"""BulletWorld.measure'un isin kismi C'de; gerisi (durus, gurultu, sinirlar) ayni. import edilince yerine gecer."""
import ctypes,os,subprocess,math
import numpy as np
import parca, bullet_fly as B
_d=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),"build",""); os.makedirs(_d,exist_ok=True); _so=_d+"isin.so"; _c=os.path.join(os.path.dirname(os.path.abspath(__file__)),"isin.c")
if not os.path.exists(_so) or os.path.getmtime(_so)<os.path.getmtime(_c):
    t=f"{_so}.{os.getpid()}"; subprocess.run(["gcc","-O3","-march=native","-ffast-math","-shared","-fPIC","-o",t,_c,"-lm"],check=True); os.replace(t,_so)
_f=ctypes.CDLL(_so).isin; F=ctypes.POINTER(ctypes.c_float); _f.restype=None
_f.argtypes=[F]*6+[ctypes.c_int,F,F,ctypes.c_int,ctypes.c_float,ctypes.c_float,ctypes.c_float,F]
_p=lambda a:a.ctypes.data_as(F)
eski=B.BulletWorld.measure
def oran(self,nose,d):
    if not hasattr(self,"_lo"):
        self._lo=np.ascontiguousarray(self.boxes[:,0],np.float32); self._hi=np.ascontiguousarray(self.boxes[:,1],np.float32)
    s=(nose+0.12*d).astype(np.float32); u=((5.0-0.12)*d).astype(np.float32)
    u[np.abs(u)<1e-7]=1e-7                       # 1/0 olmasin
    c=[np.ascontiguousarray(x) for x in (s[:,0],s[:,1],s[:,2],u[:,0],u[:,1],u[:,2])]; f=np.empty(len(d),np.float32)
    _f(*[_p(x) for x in c],len(d),_p(self._lo),_p(self._hi),len(self._lo),float(nose[0]),float(nose[1]),5.2,_p(f)); return f.astype(float)
def yon(self):
    x,y,z,yaw,pitch,roll=self.pose(); cy,sy,cp,sp,cr,sr=(math.cos(yaw),math.sin(yaw),math.cos(pitch),math.sin(pitch),math.cos(roll),math.sin(roll))
    T=(np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])@np.array([[cp,0,-sp],[0,1,0],[sp,0,cp]])@np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]]))
    return np.array([x,y,z])+T@[B.TOF_X,0,0], self.rays@T.T
def measure(self):
    nose,d=yon(self); f=oran(self,nose,d); r=0.12+f*(5.0-0.12)
    r=r+self.rng.normal(0,B.TOF_NOISE,len(r)); r=np.where((f<1.0)&(r>0.1)&(r<5),r,np.inf)
    return r.reshape(len(B.EL),len(B.AZ))
B.BulletWorld.measure=measure
