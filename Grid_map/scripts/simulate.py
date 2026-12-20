#!/usr/bin/env python3
"""One deterministic 2D LiDAR run, two independent native occupancy grids."""
import argparse
import csv
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
WIDTH, HEIGHT = 8.0, 6.0
RANGE_MAX = 4.5
BEAMS = 360
ANGLES = -np.pi + np.arange(BEAMS) * (2 * np.pi / BEAMS)
CIRCLE = np.array([2.5, 2.8]), 0.55
COLORS = {-1: "#BBC5D0", 0: "#F9FBFC", 100: "#233C52"}

def rectangle(cx, cy, length, thickness, degrees=0):
    v = np.array([[-1,-1],[1,-1],[1,1],[-1,1]]) * [length/2, thickness/2]
    a = np.deg2rad(degrees)
    return v @ np.array([[np.cos(a),np.sin(a)],[-np.sin(a),np.cos(a)]]) + [cx,cy]

ROOM = np.array([[0.,0.],[WIDTH,0.],[WIDTH,HEIGHT],[0.,HEIGHT]])
OBSTACLES = [rectangle(4.7,3.6,2.25,.32,35), rectangle(5.9,1.8,1.15,.65)]
SEGMENTS = np.concatenate([np.stack((p,np.roll(p,-1,axis=0)),axis=1)
                           for p in [ROOM, *OBSTACLES]])

def cross(a,b):
    return a[...,0]*b[...,1]-a[...,1]*b[...,0]

def scan(pose):
    """Analytic ray/segment + ray/circle intersections. No map input."""
    origin = pose[:2]
    a = ANGLES + pose[2]
    direction = np.column_stack((np.cos(a), np.sin(a)))
    u = SEGMENTS[:,0]-origin
    v = SEGMENTS[:,1]-SEGMENTS[:,0]
    den = cross(direction[:,None,:], v[None,:,:])
    nonparallel = np.abs(den)>1e-10
    with np.errstate(divide="ignore", invalid="ignore"):
        t = cross(u,v)[None,:]/den
        f = cross(u[None,:,:], direction[:,None,:])/den
    valid = nonparallel & (t>1e-9) & (f>=-1e-10) & (f<=1+1e-10)
    t = np.min(np.where(valid,t,np.inf),axis=1)
    center,r = CIRCLE
    m = origin-center
    b = direction@m
    disc = b*b - (m@m-r*r)
    c = -b-np.sqrt(np.maximum(disc,0))
    c = np.where((disc>=0)&(c>1e-9),c,np.inf)
    t = np.minimum(t,c)
    return np.where(t<=RANGE_MAX,t,np.inf),direction

def trajectory():
    vertices=np.array([[1.,1.],[7.,1.],[7.,5.],[1.,5.],[1.,1.]])
    poses=[]
    for a,b in zip(vertices[:-1],vertices[1:]):
        v=b-a
        n=math.ceil(np.linalg.norm(v)/.30)
        xy=a+np.arange(n)[:,None]/n*v
        poses.extend(np.column_stack((xy,np.full(n,np.arctan2(v[1],v[0])))))
    poses.append([1.,1.,-np.pi/2])
    return np.array(poses)

class Grid:
    """Rectangular array of square cells or bounded axial-coordinate hex cells."""
    def __init__(self, s, hexagonal, bounds=(-.43,-.47,WIDTH+.4,HEIGHT+.4)):
        self.s=s
        self.hexagonal=hexagonal
        xmin,ymin,xmax,ymax=bounds
        self.origin=np.array([xmin,ymin])  # cell-boundary origin for square
        self.base=self.origin + s/2
        if hexagonal:
            self.side=s*np.sqrt(2/(3*np.sqrt(3)))
            self.spacing=np.sqrt(3)*self.side
            self.basis=self.spacing*np.array([[1.,0.],[.5,np.sqrt(3)/2]])
            self.inv=np.linalg.inv(self.basis)
            corners=np.array([[xmin,ymin],[xmin,ymax],[xmax,ymin],[xmax,ymax]])
            qr=(corners-self.base)@self.inv
            self.lower=np.floor(qr.min(axis=0)).astype(int)-1
            self.upper=np.ceil(qr.max(axis=0)).astype(int)+1
        else:
            self.basis=np.eye(2)*s
            self.inv=np.linalg.inv(self.basis)
            self.lower=np.array([0,0])
            self.upper=np.ceil((np.array([xmax,ymax])-self.origin)/s).astype(int)-1
            self.side=s
        self.nx,self.ny=(self.upper-self.lower+1)
        i,j=np.meshgrid(np.arange(self.lower[0],self.upper[0]+1),
                        np.arange(self.lower[1],self.upper[1]+1))
        self.coords=np.column_stack((i.ravel(),j.ravel()))
        self.centers=self.base+self.coords@self.basis
        self.logodds=np.zeros(len(self.centers))
        self.observed=np.zeros(len(self.centers),dtype=bool)
        if hexagonal:
            a=np.deg2rad(np.arange(30,390,60))
            self.vertices=self.side*np.column_stack((np.cos(a),np.sin(a)))
        else:
            self.vertices=s/2*np.array([[-1,-1],[1,-1],[1,1],[-1,1]])
        assert np.isclose(np.linalg.det(self.basis),s*s)

    def indices(self, points):
        if not self.hexagonal:
            qr=np.floor((points-self.origin)/self.s+1e-10).astype(int)
        else:
            qr=(points-self.base)@self.inv
            cube=np.column_stack((qr,-qr.sum(axis=1)))
            rounded=np.rint(cube).astype(int)
            m=np.argmax(np.abs(cube-rounded),axis=1)
            ii=np.arange(len(rounded))
            rounded[ii,m]-=rounded.sum(axis=1)
            qr=rounded[:,:2]
        ij=qr-self.lower
        inside=(ij[:,0]>=0)&(ij[:,0]<self.nx)&(ij[:,1]>=0)&(ij[:,1]<self.ny)
        if not np.all(inside):
            raise ValueError("Ray sample outside allocated grid")
        return ij[:,1]*self.nx+ij[:,0]

    def integrate(self, free_points, hit_points):
        miss=np.unique(self.indices(free_points))
        hit=np.unique(self.indices(hit_points))
        # Each cell receives one update per scan; a measured return wins over clearing.
        miss=np.setdiff1d(miss,hit,assume_unique=True)
        self.logodds[miss]-=.4
        self.logodds[hit]+=.85
        self.observed[miss]=self.observed[hit]=True
        np.clip(self.logodds,-5.,5.,out=self.logodds)
        return self.state()

    def state(self):
        p=1/(1+np.exp(-self.logodds))
        return np.where(self.observed&(p>=.65),100,
                  np.where(self.observed&(p<=.35),0,-1)).astype(np.int8)

def samples(pose, ranges, directions, step):
    hit=np.isfinite(ranges)
    d=np.where(hit,ranges,RANGE_MAX)
    t=np.arange(0,RANGE_MAX+step,step)
    # Shared world-frame points; dense samples approximate beam traversal.
    beam,k=np.where(t[None,:]<d[:,None])
    free=pose[:2]+directions[beam]*t[k,None]
    endpoints=pose[:2]+directions[hit]*ranges[hit,None]
    return free,endpoints

def render(out, sq, hx, poses, sq_history, hx_history):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    from matplotlib.patches import Polygon, Circle, Patch

    def world(ax, stage):
        ax.add_patch(Polygon(ROOM,closed=True,facecolor="#F7FAFC",edgecolor="#233C52",lw=2.5))
        for v in OBSTACLES:
            ax.add_patch(Polygon(v,closed=True,color="#233C52"))
        ax.add_patch(Circle(CIRCLE[0],CIRCLE[1],color="#233C52"))
        if stage>=0:
            p=poses[:stage+1]
            ax.plot(p[:,0],p[:,1],color="#16A085",lw=1.8,ls="--")
            ax.scatter(*p[-1,:2],s=34,color="#16A085",zorder=4,edgecolor="white")
    def drawmap(ax,g,values):
        keep=(g.centers[:,0]>=-.55)&(g.centers[:,0]<=WIDTH+.55)&(g.centers[:,1]>=-.55)&(g.centers[:,1]<=HEIGHT+.55)
        color=[COLORS[int(x)] for x in values[keep]]
        ax.add_collection(PolyCollection(g.centers[keep,None,:]+g.vertices,
                                       facecolors=color,edgecolors="#99A9B9",linewidth=.24))
    def finish(ax,title):
        ax.set(xlim=(-.34,WIDTH+.34),ylim=(-.34,HEIGHT+.34),aspect="equal")
        ax.set_title(title,fontsize=12,fontweight="bold",color="#233C52",pad=10)
        ax.set_xticks([0,2,4,6,8]); ax.set_yticks([0,2,4,6])
        ax.tick_params(labelsize=8,length=3,color="#8B9BAB",labelcolor="#52677F")
        for spine in ax.spines.values(): spine.set_color("#D5DCE4")

    fig,ax=plt.subplots(1,3,figsize=(14,4.65))
    fig.subplots_adjust(left=.045,right=.985,bottom=.19,top=.76,wspace=.22)
    fig.text(.045,.93,"One room, one LiDAR trajectory, two occupancy grids",
             fontsize=18,fontweight="bold",color="#233C52")
    fig.text(.045,.865,f"{WIDTH:g} × {HEIGHT:g} m room   |   {len(poses)} scans × {BEAMS} rays   |   equal cell area {sq.s**2:.4f} m²",
             fontsize=11,color="#52677F")
    world(ax[0],len(poses)-1);finish(ax[0],"Ground truth and robot path")
    drawmap(ax[1],sq,sq_history[-1]);finish(ax[1],"Square occupancy grid")
    drawmap(ax[2],hx,hx_history[-1]);finish(ax[2],"Hexagonal occupancy grid")
    fig.legend(handles=[Patch(facecolor=COLORS[100],label="Occupied"),
                        Patch(facecolor=COLORS[0],edgecolor="#99A9B9",label="Free"),
                        Patch(facecolor=COLORS[-1],label="Unknown / uncertain"),
                        Patch(facecolor="#16A085",label="Robot trajectory")],
               loc="lower center",ncol=4,frameon=False,fontsize=10,bbox_to_anchor=(.5,.045))
    fig.savefig(out/"map_comparison.png",dpi=165,facecolor="white")
    plt.close(fig)
    fig,axes=plt.subplots(2,3,figsize=(12,6.6))
    fig.subplots_adjust(left=.06,right=.98,top=.83,bottom=.065,hspace=.35,wspace=.20)
    fig.text(.06,.95,"Occupancy maps during exploration",fontsize=19,fontweight="bold",color="#233C52")
    fig.text(.06,.895,"The two maps use identical measurements at every step.",fontsize=11,color="#52677F")
    for j,t in enumerate([0,len(poses)//2,len(poses)-1]):
        for i,(g,history,name) in enumerate([(sq,sq_history,"Square"),(hx,hx_history,"Hex")]):
            ax=axes[i,j]
            drawmap(ax,g,history[t]);ax.plot(*poses[:t+1,:2].T,color="#16A085",lw=1.4)
            ax.scatter(*poses[t,:2],s=18,color="#16A085")
            finish(ax,f"{name} · Scan {t+1}/{len(poses)}")
    fig.savefig(out/"mapping_progress.png",dpi=155,facecolor="white");plt.close(fig)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--resolution",type=float,default=.20,help="square cell side in meters (hex uses equal area)")
    parser.add_argument("--output",type=Path,default=ROOT.parent/"results"/"offline")
    args=parser.parse_args()
    s=args.resolution
    if not .025<=s<=.5: parser.error("Use resolution between .025 and .5 meters")
    out=args.output;out.mkdir(parents=True,exist_ok=True)
    sq,hx=Grid(s,False),Grid(s,True)
    poses=trajectory(); sq_history=[];hx_history=[];scans=[]
    step=min(.01,s/15)
    for pose in poses:
        ranges,directions=scan(pose)
        free,endpoints=samples(pose,ranges,directions,step)
        sq_history.append(sq.integrate(free,endpoints))
        hx_history.append(hx.integrate(free,endpoints))
        scans.append(ranges)
    sq_history=np.array(sq_history).reshape(-1,sq.ny,sq.nx)
    hx_history=np.array(hx_history)
    np.savez_compressed(out/"mapping_data.npz",poses=poses,angles=ANGLES,ranges=scans,
                        range_max=RANGE_MAX,resolution=s,square_origin=sq.origin,
                        square_states=sq_history,hex_states=hx_history,hex_coords=hx.coords,
                        hex_centers=hx.centers,hex_vertices=hx.vertices,
                        square_logodds=sq.logodds.reshape(sq.ny,sq.nx),
                        hex_logodds=hx.logodds)
    state=sq_history[-1]
    pixels=np.where(state==100,0,np.where(state==0,254,205)).astype(np.uint8)
    with (out/"square_map.pgm").open("wb") as f:
        f.write(f"P5\n{sq.nx} {sq.ny}\n255\n".encode())
        f.write(pixels[::-1].tobytes())
    (out/"square_map.yaml").write_text(f"image: square_map.pgm\nmode: trinary\nresolution: {s}\norigin: [{sq.origin[0]}, {sq.origin[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
    with (out/"hex_map.csv").open("w",newline="") as f:
        writer=csv.writer(f);writer.writerow(["q","r","x_m","y_m","occupancy","log_odds","observed"])
        for (q,r),(x,y),v,log,seen in zip(hx.coords,hx.centers,hx_history[-1],hx.logodds,hx.observed):
            if -.55<=x<=WIDTH+.55 and -.55<=y<=HEIGHT+.55:
                writer.writerow([q,r,round(x,7),round(y,7),v,round(log,4),int(seen)])
    render(out,sq,hx,poses,sq_history.reshape(len(poses),-1),hx_history)
    for name,grid,history in [("Square",sq,sq_history),("Hex",hx,hx_history)]:
        roi=(grid.centers[:,0]>=0)&(grid.centers[:,0]<=WIDTH)&(grid.centers[:,1]>=0)&(grid.centers[:,1]<=HEIGHT)
        v=history[-1].ravel()[roi]
        print(name,"room center cells:",len(v),{k:int((v==k).sum()) for k in [-1,0,100]})
    print(f"Done: {len(poses)} scans, {len(poses)*BEAMS} simulated LiDAR rays. {out}")

if __name__=="__main__": main()
