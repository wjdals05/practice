import numpy as np, csv, re, json, hashlib, yaml, sys, os
from pathlib import Path
from PIL import Image
import xml.etree.ElementTree as ET
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from collections import defaultdict
def wrap(a):return np.arctan2(np.sin(a),np.cos(a))
def rot(a):
    c,s=np.cos(a),np.sin(a)
    return np.array([[c,-s],[s,c]])
def align(p,src,dst):
    d=dst[2]-src[2]
    return np.column_stack(((p[:,:2]-src[:2])@rot(d).T+dst[:2],wrap(p[:,2]+d)))
def errors(p,g):
    return np.linalg.norm(p[:,:2]-g[:,:2],axis=1),np.degrees(abs(wrap(p[:,2]-g[:,2])))
def stats(p,g):
    e,h=errors(p,g)
    return np.sqrt(np.mean(e**2)),h.mean(),e[-1],h[-1]
def relative(base,p):
    return np.r_[rot(base[2]).T@(p[:2]-base[:2]),wrap(p[2]-base[2])]
def delta(p,q):
    return np.linalg.norm(p[:2]-q[:2]),np.degrees(abs(wrap(p[2]-q[2])))
def digest(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def write(name,header,rows):
    with open(name,'w') as f:
        w=csv.writer(f);w.writerow(header.split());w.writerows(rows)
def main(root,bag,A,B):
    lab=Path(__file__).resolve().parents[1]
    os.chdir(root)
    raw=np.loadtxt('gt.txt');raw[:,3]=np.unwrap(raw[:,3])
    data={}
    for folder in (A,B):
        snapshots=defaultdict(list)
        for row in list(csv.reader(open(folder+'/nodes.csv')))[1:]:
            snapshots[row[0]].append(list(map(float,row[1:])))
        for k,v in snapshots.items():data[folder+'_'+k]=np.array(v)
    base=data[A+'_end'];final=data[B+'_final']
    assert np.array_equal(base[:,[0,1,5,6,7]],final[:,[0,1,5,6,7]])
    t=base[:,1];idx=np.searchsorted(raw[:,0],t)
    assert min(idx)>0 and max(idx)<len(raw) and max(raw[idx,0]-raw[idx-1,0])<=1e8
    g=np.array([np.interp(t,raw[:,0],c) for c in raw[:,1:].T]).T
    g[:,2]=wrap(g[:,2])
    paths={};traj=[];metrics=[];pairs=[]
    for key,v in data.items():
        n=len(v);assert np.array_equal(v[:,:2],base[:n,:2])
        p=align(v[:,2:5],v[0,2:5],g[0]);paths[key]=p
        metrics.append([key,n,*stats(p,g[:n])])
        traj.extend([[root.name,i,int(t[i]),key,'world',*p[i],*g[i]] for i in range(n)])
    write('trajectory.csv','run_id node_id stamp_ns snapshot frame x_m y_m yaw_rad gt_x gt_y gt_yaw',traj)
    for key,p in paths.items():
        if '_pre' not in key:continue
        q=paths[key.replace('_pre','_post')][:len(p)]
        pairs.append([key,len(p),int(t[len(p)]),stats(p,g[:len(p)])[0],stats(q,g[:len(p)])[0]])
    pairs.append(['end_to_final',len(g),int(t[-1]),metrics[-2][2],metrics[-1][2]])
    write('pairs.csv','before common_nodes trigger_stamp_ns pre_ate post_ate',pairs)
    rows=list(csv.reader(open(B+'/edges.csv')))[1:]
    edges={};first={};intra=defaultdict(dict)
    for key,i,j,tag,*v in rows:
        i,j=int(i),int(j)
        first.setdefault((i,j),key)
        if key!='final':continue
        z=np.array(list(map(float,v)))
        edges[i,j]=int(tag),z[:3],z[3:6],int(z[6])
        if tag=='0':intra[j][i]=z[:3]
    scores={(int(i),int(j)):float(s)/100 for i,j,s in re.findall(r'Node \(0, (\d+)\).*?on submap \(0, (\d+)\).*?score ([\d.]+)%',Path(B+'/stderr').read_text())}
    labels=[];vis=[];links=[]
    for (i,j),(tag,z,sub,finished) in edges.items():
        ids=list(intra[j]);k=min(ids);last=max(ids)
        anchor=align(np.zeros((1,3)),intra[j][k],g[k])[0]
        gt=relative(anchor,g[i]);opt=relative(sub,final[i,2:5])
        d,h=delta(z,gt);u,v=delta(z,opt)
        near=min(np.linalg.norm(g[ids,:2]-g[i,:2],axis=1))
        revisit=bool(tag and finished and i>last and len(ids)==90 and t[i]-t[last]>=120e9 and near<=.5)
        ok=int(d<=.2 and h<=1)
        row=[i,j,int(t[i]),tag,first[i,j],last,int(t[last]),near,int(revisit),scores.get((i,j),'NA'),*z,d,h,u,v,ok,int(u<=.2 and v<=1),*(('local',1,.55,1,'NA') if tag else ('intra','NA','NA',1,'NA'))]
        labels.append(row)
        if revisit:
            vis.append(row)
            links.append([i,j,*g[i,:2],*anchor[:2],ok])
    header='node_id submap_id stamp_ns inter first_snapshot last_intra_id last_intra_ns nearest_m revisit score x y yaw gt_m gt_deg residual_m residual_deg gt_ok consistent search candidate threshold accepted rejection'
    write('constraints.csv',header,labels);write('revisits.csv',header,vis)
    write('links.csv','i j x y sx sy ok',links)
    tp=sum(r[17] for r in vis)
    print('revisit',len(vis),'GT pass',tp,'consistent',sum(r[18] for r in vis),'inter',sum(r[3] for r in labels))
    # Sample PGM cells in a common world grid. Cartographer's converter uses 128 for unknown.
    side=408
    y,x=np.mgrid[:side,:side]*.05-10.175
    truth=np.zeros(x.shape,bool)
    for m in ET.parse(lab/'ws/src/loop_lab/worlds/A.world').findall('world/model'):
        if not m.get('name').startswith('wall'):continue
        a,b,z=map(float,m.findtext('pose').split()[:3])
        w,h,height=map(float,m.findtext('link/collision/geometry/box/size').split())
        if abs(z-.182)<=height/2:truth|=(abs(x-a)<=w/2)&(abs(y-b)<=h/2)
    maps={};known=np.ones(x.shape,bool)
    for folder,s in [(A,'end'),(B,'end'),(B,'final')]:
        key=folder+'_'+s;f=folder+'/'+s
        im=np.array(Image.open(f+'.pgm'))[::-1]
        config=yaml.safe_load(open(f+'.yaml'))
        local=align(np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)]),g[0],data[key][0,2:5])
        c,r=np.floor((local[:,:2]-config['origin'][:2])/.05).astype(int).T
        valid=(c>=0)&(r>=0)&(r<len(im))&(c<im.shape[1])
        grid=np.full(x.size,128);grid[valid]=im[r[valid],c[valid]]
        maps[key]=grid.reshape(x.shape);known&=maps[key]!=128
    summary=[]
    for key,grid in maps.items():
        occ=grid<255*.35
        iou=(occ&truth&known).sum()/((occ|truth)&known).sum()
        folder=key.split('_')[0]
        cpu,sy,wall,rss=np.loadtxt(folder+'/timing')
        summary.append([*next(r for r in metrics if r[0]==key),iou,(grid!=128).mean(),known.mean(),*([tp,len(vis)-tp,'NA',tp/len(vis) if vis else 'NA','NA'] if key==B+'_final' else ['NA']*5),cpu+sy,wall,int(rss),bag])
        meta=dict(bag=bag,seed=37,sha256=digest(next((lab/'data/bags'/bag).glob('*.db3'))),config=digest(folder+'/run.lua'),effective=digest(folder+'/effective.txt'),inputs=digest('input.txt'),counts=open(folder+'/stdout').readline().strip(),versions='../../environment.txt',status='completed',delay='NA offline',failure=None)
        Path(folder+'/run.json').write_text(json.dumps(meta,indent=2))
    write('metrics.csv','snapshot valid ate_m yaw_mae_deg end_m end_deg iou coverage common_coverage TP FP FN precision recall cpu_s wall_s rss_KiB bag',summary)
    fig,axes=plt.subplots(2,2,figsize=(12,10),layout='constrained')
    for ax,key in zip(axes[0],[A+'_end',B+'_final']):
        ax.imshow(maps[key],origin='lower',extent=(-10.2,10.2,-10.2,10.2),cmap='gray',vmin=0,vmax=255)
        ax.plot(*g[:,:2].T,'--',color='#12b886',label='Gazebo GT')
        ax.plot(*paths[key][:,:2].T,color='#d43b27',label=key)
        ax.set_title(key+'  |  5 cm grid');ax.legend(loc='center');ax.set_xlabel('World x (m)');ax.set_ylabel('World y (m)')
    ax,err=axes[1]
    ax.plot(*g[:,:2].T,'k--',label='Gazebo GT',lw=2)
    for k,col in zip(maps,['#009c98','#e58a00','#654ac6']):
        p=paths[k];ax.plot(*p[:,:2].T,color=col,label=k,lw=1.5)
        err.plot((t-t[0])/1e9,errors(p,g)[0],color=col,label=k)
    ax.axis('equal');ax.set(xlabel='World x (m)',ylabel='World y (m)',title='First-pose alignment')
    err.set(xlabel='Simulation time since first node (s)',ylabel='Position error (m)',title='Historical node errors')
    for a in (ax,err):a.grid(alpha=.25);a.legend()
    fig.savefig('comparison.png',dpi=155)
if __name__=='__main__':main(Path(sys.argv[1]).resolve(),*sys.argv[2:])
