exec(open("kin.py").read().split("for k,ph in res.items():")[0])
np.set_printoptions(suppress=True,precision=2)
W={"20261214_200051":450,"20261214_210228":450,"20261215_090624":580,"20261214_202425":450}
for k,ph in res.items():
    if k not in W: continue
    q=mean(ph['target_6'],'joints'); tcp=mean(ph['target_6'],'tcp'); p=tcp[:3]/1000
    a=lambda key: mean(ph['target_6'],key)-mean(ph['target_3'],key)
    dext,dF=a('ext'),a('force')
    T,_,_=fk(q)
    print('==',k,'A' if q[0]>0.3 else 'B')
    for name,pt,frame in [('TCP·base',p,None),('flange·base',T[:3,3],None),('TCP·tool 모멘트',p,'tool'),('base 원점',np.zeros(3),None)]:
        w=dF.copy()
        if frame=='tool':
            R=zyz(*tcp[3:]); w[3:]=R@w[3:]
        print('  %-14s J^T*제어기힘'%name, jac(q,pt).T@w, ' 측정 ext', dext)
