exec(open("kin.py").read().split("\nfor k,ph in res.items():")[0])
import csv
np.set_printoptions(suppress=True,precision=2)
R=list(csv.DictReader(open('/home/ms-06/ws_cobot_pjt/R_D2/labper/logs/hyst_test.csv',encoding='utf-8-sig')))
for s in 'AB':
    b=[r for r in R if r['자리']==s and r['도착']=='관절이동']
    u=[r for r in R if r['자리']==s and r['도착']=='아래에서']
    q=np.radians(np.mean([[float(r[f'J{i}(deg)']) for i in range(1,7)] for r in b],0))
    T,_,_=fk(q); p=T[:3,3]+T[:3,:3]@np.array([0.0036,0.005,0.2046])
    Jm=jac(q,p)
    de=np.mean([[float(x[f'ext{i}(Nm)']) for i in range(1,7)] for x in u],0)-np.mean([[float(x[f'ext{i}(Nm)']) for i in range(1,7)] for x in b],0)
    dF=np.mean([[float(x[k]) for k in ('Fx','Fy','Fz','Mx','My','Mz')] for x in u],0)-np.mean([[float(x[k]) for k in ('Fx','Fy','Fz','Mx','My','Mz')] for x in b],0)
    w=np.linalg.solve(Jm.T,de)
    print(s,'J deg',np.round(np.degrees(q),1),'cond %.1f'%np.linalg.cond(Jm))
    print('   ext 차이',de); print('   J^-T 계산 힘',w,' Fz %.0f g'%(-w[2]/9.80665*1000)); print('   제어기 힘  ',dF,' Fz %.0f g'%(-dF[2]/9.80665*1000))
    print('   관절별 1Nm -> Fz g',np.round(-np.linalg.inv(Jm.T)[2]/9.80665*1000))
