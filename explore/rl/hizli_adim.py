"""BulletWorld.step'in ayni denklemleri, kucuk numpy dizileri yerine duz sayilarla (DSLPIDControl + BaseAviary.step, Physics.PYB)."""
import math
import numpy as np, pybullet as p
import parca, bullet_fly as B
eski=B.BulletWorld.step
def kur(w):
    c=w.ctrl; w._h=dict(P=[*map(float,c.P_COEFF_FOR)],I=[*map(float,c.I_COEFF_FOR)],D=[*map(float,c.D_COEFF_FOR)],G=float(c.GRAVITY),KF=float(c.KF),Pt=[*map(float,c.P_COEFF_TOR)],It=[*map(float,c.I_COEFF_TOR)],Dt=[*map(float,c.D_COEFF_TOR)],
        M=[[*map(float,r)] for r in c.MIXER_MATRIX],a=float(c.PWM2RPM_SCALE),b=float(c.PWM2RPM_CONST),lo=float(c.MIN_PWM),hi=float(c.MAX_PWM),ip=[0.,0.,0.],ir=[0.,0.,0.],son=[0.,0.,0.],n=w.env.PYB_STEPS_PER_CTRL,mx=float(w.env.MAX_RPM),kf=float(w.env.KF),km=float(w.env.KM),s=0)
    return w._h
def step(w):
    h=getattr(w,"_h",None) or kur(w); dt=w.dt; S=w.state; q=S[3:7].tolist(); pos=S[:3].tolist(); vel=S[10:13].tolist(); T=w.target; R=p.getMatrixFromQuaternion(q); ip=h["ip"]
    f=[]
    for i in range(3):
        e=float(T[i])-pos[i]; L=.15 if i==2 else 2.; ip[i]=min(max(min(max(ip[i]+e*dt,-2.),2.),-L),L); f.append(h["P"][i]*e+h["I"][i]*ip[i]-h["D"][i]*vel[i])
    f[2]+=h["G"]; th=(math.sqrt(max(0.,f[0]*R[2]+f[1]*R[5]+f[2]*R[8])/(4*h["KF"]))-h["b"])/h["a"]
    n=math.sqrt(f[0]**2+f[1]**2+f[2]**2); z0,z1,z2=f[0]/n,f[1]/n,f[2]/n; cy,sy=math.cos(T[3]),math.sin(T[3])
    y0,y1,y2=-z2*sy,z2*cy,z0*sy-z1*cy; n=math.sqrt(y0*y0+y1*y1+y2*y2); y0/=n;y1/=n;y2/=n; x0,x1,x2=y1*z2-y2*z1,y2*z0-y0*z2,y0*z1-y1*z0
    X=(x0,x1,x2);Y=(y0,y1,y2);Z=(z0,z1,z2); r=lambda a,k: a[0]*R[k]+a[1]*R[3+k]+a[2]*R[6+k]           # hedefin a ekseni . simdiki k ekseni
    re=(r(Z,1)-r(Y,2),r(X,2)-r(Z,0),r(Y,0)-r(X,1)); rpy=S[7:10].tolist(); ir=h["ir"]; t=[]
    for i in range(3):
        L=1. if i<2 else 1500.; ir[i]=min(max(ir[i]-re[i]*dt,-L),L); t.append(min(max(-h["Pt"][i]*re[i]-h["Dt"][i]*(rpy[i]-h["son"][i])/dt+h["It"][i]*ir[i],-3200.),3200.))
    h["son"]=rpy; rpm=[min(max(h["a"]*min(max(th+m[0]*t[0]+m[1]*t[1]+m[2]*t[2],h["lo"]),h["hi"])+h["b"],0.),h["mx"]) for m in h["M"]]
    F=[v*v*h["kf"] for v in rpm]; tz=(-rpm[0]**2+rpm[1]**2-rpm[2]**2+rpm[3]**2)*h["km"]; c=w.client; d=int(w.env.DRONE_IDS[0]); o=[0,0,0]; V=[[0,0,x] for x in F]; tz=[0,0,tz]
    for _ in range(h["n"]):
        for i in range(4): p.applyExternalForce(d,i,V[i],o,p.LINK_FRAME,c)
        p.applyExternalTorque(d,4,tz,p.LINK_FRAME,c); p.stepSimulation(c)
    P,Q=p.getBasePositionAndOrientation(d,c); v,a=p.getBaseVelocity(d,c); E=p.getEulerFromQuaternion(Q); w.state=np.array([*P,*Q,*E,*v,*a,*rpm]); w.now+=dt; x,y,z=P; h["s"]+=1
    if z>.3 and h["s"]%4==0:
        g=np.maximum(np.maximum(w.boxes[:,0,:2]-(x,y),(x,y)-w.boxes[:,1,:2]),0); w.closest=min(w.closest,float(math.sqrt((g*g).sum(1).min())))
    if z>.2 and p.getContactPoints(bodyA=d,physicsClientId=c): w.touched+=1
    w.up|=z>B.FALLEN_HEIGHT+.2
    if w.up and (z<B.FALLEN_HEIGHT or max(abs(E[0]),abs(E[1]))>B.FALLEN_TILT): w.fallen=True
B.BulletWorld.step=step
