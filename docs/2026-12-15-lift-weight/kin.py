import json,glob,numpy as np
H=np.pi/2
J=[((0,0,0.1345),(0,0,0)),((0,0.0062,0),(0,-H,-H)),((0.411,0,0),(0,0,H)),((0,-0.368,0),(H,0,0)),((0,0,0),(-H,0,0)),((0,-0.121,0),(H,0,0))]
def rpy(r,p,y):
    cr,sr,cp,sp,cy,sy=np.cos(r),np.sin(r),np.cos(p),np.sin(p),np.cos(y),np.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
def rz(q): c,s=np.cos(q),np.sin(q); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def fk(q):
    T=np.eye(4); axes=[]; orgs=[]
    for (xyz,r),qi in zip(J,q):
        A=np.eye(4); A[:3,:3]=rpy(*r); A[:3,3]=xyz; T=T@A
        axes.append(T[:3,2].copy()); orgs.append(T[:3,3].copy())
        R=np.eye(4); R[:3,:3]=rz(qi); T=T@R
    return T,axes,orgs
def zyz(a,b,c):
    a,b,c=np.radians([a,b,c]); return rz(a)@np.array([[np.cos(b),0,np.sin(b)],[0,1,0],[-np.sin(b),0,np.cos(b)]])@rz(c)
def jac(q,p):
    T,axes,orgs=fk(q); Jm=np.zeros((6,6))
    for i in range(6):
        Jm[:3,i]=np.cross(axes[i],p-orgs[i]); Jm[3:,i]=axes[i]
    return Jm
def mean(rows,k):
    v=[r[k] for r in rows if r.get(k)]; return np.mean(v,axis=0) if v else None
res={}
for f in sorted(glob.glob('minio/*.jsonl')):
    ph={}
    for l in open(f):
        d=json.loads(l); p=(d.get('phase') or '')[:8]
        if p not in('target_3','target_6'): continue
        if d.get('vel') and max(abs(x) for x in d['vel'])>1e-3: continue
        ph.setdefault(p,[]).append(d)
    if set(ph)!={'target_3','target_6'} or mean(ph['target_3'],'force') is None: continue
    res[f.split('/')[-1][:15]]=ph
for k,ph in res.items():
    q0=mean(ph['target_3'],'joints'); q1=mean(ph['target_6'],'joints'); tcp=mean(ph['target_6'],'tcp')
    T,_,_=fk(q1)
    Rt=zyz(*tcp[3:]); 
    off=T[:3,:3].T@(tcp[:3]/1000-T[:3,3])   # TCP 위치를 플랜지 좌표로
    print(k,'J(deg)',np.round(np.degrees(q1),2))
    print('   flange',np.round(T[:3,3]*1000,1),'tcp',np.round(tcp[:3],1),'TCP offset in flange (mm)',np.round(off*1000,1))
    print('   자세 차이 R_flange^T R_tcp\n',np.round(T[:3,:3].T@Rt,3))
