from collections import defaultdict
import sys,sqlite3,math
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
db=sqlite3.connect('file:'+str(next(Path(sys.argv[1]).glob('*.db3')))+'?mode=ro',uri=True)
types={i:(n,get_message(k)) for i,n,k in db.execute('select id,name,type from topics')}
times=defaultdict(list)
gt=[];events=[];static={};prev=None
x=y=a=0
def ns(t):return t.sec*10**9+t.nanosec
for i,stamp,raw in db.execute('select topic_id,timestamp,data from messages order by id'):
    name,cls=types[i]
    m=deserialize_message(raw,cls)
    t=ns(m.header.stamp) if hasattr(m,'header') else stamp
    if name=='/clock':t=ns(m.clock)
    if name=='/tf_static':
        for h in m.transforms:static[h.child_frame_id]=(h.header.frame_id,h.transform.translation.x,h.transform.translation.z)
    if name=='/tf':
        h={k.child_frame_id:k.transform.rotation for k in m.transforms}
        t=ns(m.transforms[0].header.stamp)
        if 'wheel_left_link' in h:
            name='wheel'
            pair=[2*math.atan2(h['wheel_'+side+'_link'].z,h['wheel_'+side+'_link'].w) for side in ['left','right']]
            if prev:
                l,r=[math.remainder(j-k,2*math.pi)*.033 for j,k in zip(pair,prev)]
                da=(r-l)/.16
                x+=(r+l)*.5*math.cos(a+da/2);y+=(r+l)*.5*math.sin(a+da/2);a+=da
            prev=pair
            events.append((t,f'W {t} {x} {y} {a}'))
    times[name].append(t)
    if name=='/ground_truth':
        assert (m.header.frame_id,m.child_frame_id)==('world','base_footprint')
        p=m.pose.pose;q=p.orientation
        gt.append([t,p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])
    if name=='/scan':
        assert m.header.frame_id=='base_scan' and m.time_increment==0
        r=np.array(m.ranges);phi=m.angle_min+m.angle_increment*np.arange(len(r))
        ok=(r>=m.range_min)&(r<=m.range_max)
        pts=np.column_stack((r[ok]*np.cos(phi[ok]),r[ok]*np.sin(phi[ok])))
        events.append((t,f'S {t} {len(pts)} '+' '.join(map(str,pts.flatten()))))
print(static,'wheel endpoint',x,y,a)
for key,v in times.items():
    d=np.diff(v)*1e-9
    print(key,len(v),v[0],v[-1],'backwards',sum(d<0),'median,max', (np.median(d),max(d)) if len(d) else '-')
assert static['base_scan'][:2]==('base_link',-.032) and static['base_link'][0]=='base_footprint'
for k in ['wheel','/scan','/ground_truth']:assert min(np.diff(times[k]))>0
assert max(np.diff(times['wheel']))<300000000
np.savetxt('gt.txt',gt)
with open('input.txt','x') as f:
    for t,line in sorted(events):print(line,file=f)
