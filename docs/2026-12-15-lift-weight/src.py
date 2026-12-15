import json,glob,numpy as np
np.set_printoptions(suppress=True,precision=2)
for f in sorted(glob.glob('minio/*pour_target*.jsonl')):
    ph={};order=[]
    for l in open(f):
        d=json.loads(l); p=(d.get('phase') or '')
        key=p.split(' ')[0]
        if not key.startswith('target_'): continue
        if key not in ph: order.append(key); ph[key]=[]
        if d.get('vel') and max(abs(x) for x in d['vel'])<1e-3 and d.get('ext'):
            ph[key].append((d['t'],d['ext'],d['joints'],d.get('tcp')))
    need=['target_3','target_6','target_11','target_14']
    if not all(ph.get(k) for k in need): continue
    def last(k,n=3):
        v=ph[k][-n:]; return np.mean([x[1] for x in v],axis=0), np.degrees(np.mean([x[2] for x in v],axis=0))
    e3,q3=last('target_3'); 
    print('==',f.split('/')[-1][:15], '자리 J1 %.1f'%q3[0])
    for k in ['target_6','target_11','target_14']:
        e,q=last(k)
        print('  %-9s - 빈손(3): d외력'%k, e-e3, ' 관절차 max %.2f°'%np.max(np.abs(q-q3)))
