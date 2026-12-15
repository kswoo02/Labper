import json,glob,numpy as np
np.set_printoptions(suppress=True,precision=2)
for f in sorted(glob.glob('minio/*pour_target*.jsonl'))[:8]:
    rows=[json.loads(l) for l in open(f)]
    lastdir=[0]*6; lastmove_t=[0]*6; out={}
    for d in rows:
        p=(d.get('phase') or '').split(' ')[0]
        v=d.get('vel')
        if v:
            for i in range(6):
                if abs(v[i])>2e-3: lastdir[i]=int(np.sign(v[i])); 
        if p in('target_3','target_6','target_11') and v and max(abs(x) for x in v)<1e-3 and d.get('ext'):
            out.setdefault(p,[]).append((list(lastdir),d['ext']))
    if not all(k in out for k in ('target_3','target_6','target_11')): continue
    print('==',f.split('/')[-1][:15])
    for k in ('target_3','target_6','target_11'):
        v=out[k][-3:]
        print('  %-9s 마지막 움직인 방향 J1~6 %s  외력 %s'%(k,v[-1][0],np.mean([x[1] for x in v],axis=0)))
