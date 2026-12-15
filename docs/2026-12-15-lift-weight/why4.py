exec(open("kin.py").read().split("\nfor k,ph in res.items():")[0])
np.set_printoptions(suppress=True,precision=2)
W={"20261214_200051":450,"20261214_210228":450,"20261215_090624":580,"20261214_202425":450,"20261214_204836":450}
for k,ph in res.items():
    if k not in W: continue
    q=mean(ph['target_6'],'joints'); p=mean(ph['target_6'],'tcp')[:3]/1000
    Jm=jac(q,p); a=lambda key: mean(ph['target_6'],key)-mean(ph['target_3'],key); dext=a('ext')
    w=W[k]*9.80665/1000
    base=Jm.T@np.array([0,0,-w,0,0,0])
    A=np.column_stack([Jm.T@np.array([0,0,0,-w,0,0]),Jm.T@np.array([0,0,0,0,w,0])])  # ry, rx
    x,*_=np.linalg.lstsq(A,dext-base,rcond=None)
    r=dext-base-A@x
    Fz=-np.linalg.solve(Jm.T,base+A@x+r)[2]/9.80665*1000
    print(k,'A' if q[0]>0.3 else 'B','입력',W[k],'| 무게중심 TCP 에서 x %.0f y %.0f mm'%(x[1]*1000,x[0]*1000),'| 설명 안 되는 토크(Nm)',np.round(r,2))
    contrib=np.linalg.inv(Jm.T)[2]*r
    print('    그 토크 때문에 Fz 에 더해진 g (관절별)',np.round(-contrib/9.80665*1000,0),' 합 %+.0f g'%(-contrib.sum()/9.80665*1000))
