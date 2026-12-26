import csv,sys,math,hashlib,json
from pathlib import Path
root=Path(sys.argv[1])
def rows(name):return list(csv.DictReader(open(root/name)))
traj=rows('trajectory.csv')
for m in rows('metrics.csv'):
    a=[r for r in traj if r['snapshot']==m['snapshot']]
    assert len(a)==int(m['valid'])
    e=[math.dist([float(r['x_m']),float(r['y_m'])],[float(r['gt_x']),float(r['gt_y'])]) for r in a]
    assert abs(math.sqrt(sum(x*x for x in e)/len(e))-float(m['ate_m']))<1e-10
    assert abs(e[-1]-float(m['end_m']))<1e-10
    name=m['snapshot'].split('_')[0]
    meta=json.load(open(root/name/'run.json'))
    assert hashlib.sha256((root/name/'run.lua').read_bytes()).hexdigest()==meta['config']
    assert meta['sha256']==hashlib.sha256(next(Path('data/bags',m['bag']).glob('*.db3')).read_bytes()).hexdigest()
assert rows('revisits.csv') and rows('pairs.csv')
for r in rows('revisits.csv'):
    assert int(r['stamp_ns'])-int(r['last_intra_ns'])>=120000000000
    assert float(r['nearest_m'])<=.5 and r['inter']=='1'
    assert int(r['gt_ok'])==(float(r['gt_m'])<=.2 and float(r['gt_deg'])<=1)
print('PASS',root)
