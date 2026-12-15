exec(open('kin.py').read().split("for k,ph in res.items():")[0])
np.set_printoptions(suppress=True,precision=2)
W={'20261214_200051':450,'20261214_210228':450,'20261215_090624':580,'20261215_090938':580,'20261214_202425':450,'20261214_204836':450}
for k,ph in res.items():
    if k not in W: continue
    q=mean(ph['target_6'],'joints'); p=mean(ph['target_6'],'tcp')[:3]/1000
    Jm=jac(q,p)
    a=lambda key: mean(ph['target_6'],key)-mean(ph['target_3'],key)
    dext,dF=a('ext'),a('force')
    w=W[k]*9.80665/1000
    pred=Jm.T@np.array([0,0,-w,0,0,0])
    print('==',k,'A' if q[0]>0.3 else 'B',W[k],'g | n',len(ph['target_3']),len(ph['target_6']))
    print('  무게가 TCP 에 걸릴 때 예상 토크',pred)
    print('  측정 외력 토크            ',dext, ' 비율',dext[1:4]/pred[1:4])
    print('  제어기 Fz %.0f g | J^-T ext Fz %.0f g'%(-dF[2]/9.80665*1000, -np.linalg.solve(Jm.T,dext)[2]/9.80665*1000))
