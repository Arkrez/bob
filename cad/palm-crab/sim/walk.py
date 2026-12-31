"""Palm crab: open-loop trot, 2-joint legs, servo torque limits. Masses from CAD (180 g), geometry from CAD."""
import mujoco,numpy as np,sys,math
D=math.pi/180
def model(torque=.03,mu=.8,mass=1.0,slope=0):
    legs=''
    for n,sx,sy,a in(('fr',1,-1,-45),('fl',-1,-1,-135),('br',1,1,45),('bl',-1,1,135)):
        s=-1 if n in('fl','br') else 1   # servo side
        legs+=f'''<body name="hip_{n}" pos="{.031*sx} {.022*sy} 0" euler="0 0 {a}"><joint name="turn_{n}" axis="0 0 1" range="-45 45"/>
<geom type="box" size=".012 .006 .002" pos=".01 0 -.009" mass=".0018" contype="0" conaffinity="0"/>
<geom type="box" size=".0044 .007 .010" pos=".0195 {.016*s} .005" mass=".0066" contype="0" conaffinity="0"/>
<body pos=".0195 0 .010"><joint name="lift_{n}" axis="0 -1 0" range="-35 50"/>
<geom type="capsule" size=".0025" fromto="0 0 0 .018 0 .006" mass=".0012" contype="0" conaffinity="0"/>
<geom type="capsule" size=".0025" fromto=".018 0 .006 .024 0 -.026" mass=".0013" contype="0" conaffinity="0"/>
<geom name="foot_{n}" type="sphere" size=".003" pos=".024 0 -.030" mass=".0004" friction="{mu} .005 .0001"/></body></body>'''
    act=''.join(f'<position joint="{j}_{n}" kp=".35" kv=".006" forcerange="-{torque} {torque}"/>' for n in('fr','fl','br','bl') for j in('turn','lift'))
    g=9.81;s=math.radians(slope)
    return mujoco.MjModel.from_xml_string(f'''<mujoco><compiler angle="degree"/><option timestep=".0005" gravity="{g*math.sin(s)} 0 {-g*math.cos(s)}" integrator="implicitfast" cone="elliptic"/>
<default><joint armature="2e-6" damping="2e-4" frictionloss=".002"/></default>
<worldbody><light pos="0 0 1"/><geom type="plane" size="3 3 .1" friction="{mu} .005 .0001"/>
<body name="body" pos="0 0 .024"><freejoint/><geom type="box" size=".037 .034 .014" pos="0 .002 .011" mass="{.0985*mass}"/>
<geom type="box" size=".026 .025 .010" pos="0 -.058 .005" mass="{.040*mass}"/>{legs}</body></worldbody><actuator>{act}</actuator></mujoco>''')
N=('fr','fl','br','bl'); BASE=dict(fr=-45,fl=-135,br=45,bl=135)
HIP=dict(fr=(31,-22),fl=(-31,-22),br=(31,22),bl=(-31,22)); PH=dict(fr=0,bl=0,fl=.5,br=.5)
def gait(t,vx,vy,w,T=.5,lift=22,duty=.55,squat=0):
    """Turn joint tracks the commanded foot motion; the lift joint only raises and lowers."""
    q=[]
    k=min(1,t/.5)
    for n in N:
        p=((t/T)+PH[n])%1
        a=BASE[n]*D; r=43.5
        fx=HIP[n][0]+r*math.cos(a);fy=HIP[n][1]+r*math.sin(a)
        ux=vx-w*fy; uy=vy+w*fx            # body-frame wanted velocity at the foot, mm/s
        tan=-ux*math.sin(a)+uy*math.cos(a) # along the turn arc
        rad=ux*math.cos(a)+uy*math.sin(a)
        amp=tan*T*duty/r                   # swing angle in stance, rad
        if p<duty: s=.5-p/duty; h=0
        else: s=-.5+(p-duty)/(1-duty); h=math.sin(math.pi*(p-duty)/(1-duty))
        q+=[k*amp*s, k*lift*D*h+squat*D]
    return q
def run(cmd,sec=6,seed=0,rec=False,**kw):
    gk={k:kw.pop(k) for k in list(kw) if k in('T','lift','duty')}
    m=model(**kw);d=mujoco.MjData(m);mujoco.mj_forward(m,d)
    pw=0;tq=[];tilt=0;pts=[];n=int(sec/m.opt.timestep)
    delay=np.zeros(8);amax=0
    for i in range(n):
        tgt=np.array(gait(max(0,d.time-.3),*cmd,**gk))
        # servo moves 60 deg in 0.12 s at most
        delay+=np.clip(tgt-delay,-8.7*m.opt.timestep,8.7*m.opt.timestep); d.ctrl[:]=delay
        mujoco.mj_step(m,d); amax=max(amax,abs(tgt).max()/D)
        f=d.actuator_force; tq.append(abs(f).max()); pw+=np.maximum(f*d.qvel[6:],0).sum()*m.opt.timestep
        R=d.body('body').xmat.reshape(3,3); tilt=max(tilt,math.degrees(math.acos(min(1,R[2,2]))))
        if i==int(1/m.opt.timestep): p0=d.qpos[:3].copy();y0=math.atan2(R[1,0],R[0,0])
        if rec and i%int(1/60/m.opt.timestep)==0: pts.append(d.qpos.copy())
    R=d.body('body').xmat.reshape(3,3);dt=sec-1;v=(d.qpos[:3]-p0)/dt*1000
    dy=(math.atan2(R[1,0],R[0,0])-y0)/D
    tq=np.array(tq)
    return dict(vx=round(v[0]),vy=round(v[1]),yaw=round(dy),tilt=round(tilt,1),z=round(d.qpos[2]*1000),tq95=round(np.percentile(tq,95)/.0980665,2),rms=round(float(np.sqrt((tq**2).mean()))/.0980665,2),mech=round(pw/sec,2),ang=round(amax))
if __name__=='__main__':
    m=model(); print('mass g',sum(m.body_mass)*1000)
    for name,c in dict(stand=(0,0,0),fwd=(0,-80,0),back=(0,80,0),right=(80,0,0),left=(-80,0,0),spin=(0,0,1.2)).items():
        for T in(.4,.6): print(name,T,run(c,T=T))
