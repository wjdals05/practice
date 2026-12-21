"""Rebuild the four logged maps. Score against Gazebo collision geometry."""
import ctypes as ct
import csv
from functools import lru_cache
import sys
from pathlib import Path
import numpy as np
from explore import ROOT, clearance, CENTER, N, S

sys.path.insert(0, str(ROOT/'scripts'))
from simulate import Grid

NAMES = ['TurtleBot3 World','DQN Stage 2','Simple Room','Shelves','Angled Panels','Mixed Pillars']
LABELS = ['Square 20 cm','Hex 20 cm','Square 10 cm','Hex 10 cm']


def grids():
    return [Grid(size,hexagon,(-5.,-5.,5.,5.)) for size in (.2,.1) for hexagon in (False,True)]


def floor_mask(index,x,y):
    u, v = abs(x), abs(y)
    if index == 0:
        # Inner face of wall.dae and the five hexagonal mesh inserts.
        root = np.sqrt(3)
        mask = (v<2.54)&(root*u+v<5.08)
        for cx,cy,k in [(3.5,0,.8),(1.8,2.7,.55)]:
            mask &= (abs(v-cy)>1.27*k)|(root*abs((x if cy==0 else u)-cx)+abs(v-cy)>2.54*k)
    else:
        mask = np.maximum(u,v)<(2.35 if index==1 else 1.95)
    return mask & (clearance(index,x,y)>1e-8)


def coverage(index, data):
    x,y = (np.indices((N,N))[::-1]-CENTER)*S
    mask = floor_mask(index,x,y)
    return data['seen'][mask].mean()


def replay(data):
    trace = ct.CDLL('./trace.so').trace
    pointer = np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
    trace.argtypes = [ct.c_double,ct.c_double,pointer,pointer,ct.c_int,ct.c_double,
                      ct.c_bool,pointer,ct.c_int,ct.c_int,ct.c_int,ct.c_int,
                      np.ctypeslib.ndpointer(dtype=np.uint8,flags='C_CONTIGUOUS')]
    trace.restype = None
    maps = grids()
    angles = data['angles']
    history = [[] for _ in maps]
    for (_,x,y,yaw), ranges in zip(data['poses'],data['ranges']):
        origin = np.array([x,y])-.032*np.array([np.cos(yaw),np.sin(yaw)])
        rays = np.column_stack((np.cos(angles+yaw),np.sin(angles+yaw)))
        distances = np.minimum(ranges.astype(float),3.5)
        valid = ranges<3.5
        hits = origin+rays[valid]*distances[valid,None]
        for grid,states in zip(maps,history):
            free = np.zeros(len(grid.coords),np.uint8)
            trace(*origin,rays,distances,len(rays),grid.s,grid.hexagonal,
                  np.ascontiguousarray(grid.inv),*grid.lower,grid.nx,grid.ny,free)
            states.append(grid.integrate(grid.centers[free.astype(bool)],hits))
    return [np.array(states) for states in history]


def histories(path):
    data = np.load(path)
    cache = Path('cache')/path.name
    cache.parent.mkdir(exist_ok=True)
    if not cache.exists() or cache.stat().st_mtime < path.stat().st_mtime:
        temp = cache.with_suffix('.tmp.npz')
        np.savez_compressed(temp,*replay(data))
        temp.replace(cache)
    return np.load(cache)


AXIS = (np.arange(1650)-824.5)*.002


@lru_cache(maxsize=4)
def evaluation_cells(k):
    grid = grids()[k]
    ids = np.empty((len(AXIS),len(AXIS)),np.int32)
    for j in range(0,len(AXIS),50):
        xy = np.stack(np.meshgrid(AXIS,AXIS[j:j+50]),axis=-1).reshape(-1,2)
        ids[j:j+50] = grid.indices(xy).reshape(50,-1)
    return ids


@lru_cache(maxsize=1)
def target(index):
    return clearance(index,AXIS[None,:],AXIS[:,None])<=0


def measure(path):
    index,trial = map(int,path.stem.split('_'))
    index -= 1
    data = np.load(path)
    poses = data['poses']
    saved = histories(path)
    truth = target(index)
    length = np.linalg.norm(np.diff(poses[:,1:3],axis=0),axis=1).sum()
    common = dict(world=NAMES[index],trial=trial,x=poses[0,1],y=poses[0,2],yaw=poses[0,3],
                  seconds=poses[-1,0]-poses[0,0],meters=length,scans=len(poses),coverage=coverage(index,data))
    for k in range(len(LABELS)):
        states = saved[f'arr_{k}'][-1]
        pred = states[evaluation_cells(k)]==100
        fp = (pred&~truth).sum()*4e-6
        fn = (~pred&truth).sum()*4e-6
        yield dict(**common,grid=LABELS[k],extra=fp,missed=fn,total=fp+fn,
                   iou=(pred&truth).sum()/(pred|truth).sum())


if __name__=='__main__':
    rows = []
    for path in sorted(Path('runs').glob('*.npz')):
        results = list(measure(path))
        print(path,round(results[0]['coverage'],5),[round(r['total'],3) for r in results],flush=True)
        rows.extend(results)
    with open('errors.csv','w') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
