"""Timestamped scan replay with the Burger model captured from RViz."""
from pathlib import Path
import cv2
import numpy as np
from measure import floor_mask, grids, LABELS, NAMES

INK = (55,38,23)
WHITE = (250,248,244)
MINT = (168,220,41)
FPS = 30
SPEED = 5


def label(frame,text,x,y,size=.6,color=WHITE,width=1):
    cv2.putText(frame,text,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,width,cv2.LINE_AA)


def burger():
    view = cv2.imread('rviz-burger.png')[150:416,378:580]
    rgba = cv2.cvtColor(view,cv2.COLOR_BGR2BGRA)
    rgba[:,:,3] = np.where(view[:,:,0]<240,255,0)
    return rgba


def place(frame, model, xy, yaw, scale):
    x,y = xy
    radius = int(.155*scale)+2
    transform = cv2.getRotationMatrix2D((146,133),np.degrees(yaw),scale/1400)
    transform[:,2] += np.array([radius-146,radius-133])
    tile = cv2.warpAffine(model,transform,(2*radius,2*radius))
    dest = frame[y-radius:y+radius,x-radius:x+radius]
    cv2.copyTo(tile[:,:,:3],tile[:,:,3],dest)


def render(path):
    index,trial = map(int,path.stem.split('_'))
    index -= 1
    poses = np.load(path)['poses']
    poses[:,0] -= poses[0,0]
    poses[:,3] = np.unwrap(poses[:,3])
    duration = poses[-1,0]
    states = list(np.load(Path('cache')/path.name).values())
    output = Path('captures')/path.stem
    output.parent.mkdir(exist_ok=True)
    model = burger()
    frame = np.full((720,1280,3),INK,np.uint8)
    label(frame,NAMES[index],24,40,.94,WHITE,2)
    label(frame,f'Run {trial} / 5',495,40,.65,MINT,2)
    label(frame,'Gazebo   /   Burger trajectory',24,78,.59)
    half = [3.22,2.7,2.3,2.3,2.3,2.3][index]
    scale = 290/half
    axis = (np.arange(580)-290)/scale
    floor = floor_mask(index,axis[None,:],-axis[:,None])
    frame[98:678,24:604] = np.where(floor[:,:,None],WHITE,(119,97,78))
    xy = np.rint(poses[:,1:3]*[scale,-scale]+[314,388]).astype(np.int32)
    cv2.circle(frame,tuple(xy[0]),6,(165,72,50),-1,cv2.LINE_AA)
    label(frame,'5x replay    /    30 fps',24,707,.55)
    panels = []
    for k,grid in enumerate(grids()):
        x = 634+324*(k%2)
        y = 52+338*(k//2)
        label(frame,LABELS[k],x,y-14,.68,WHITE,2)
        local = (np.arange(300)-150)*half/150
        coords = np.stack(np.meshgrid(local,-local),axis=-1).reshape(-1,2)
        ids = grid.indices(coords).reshape(300,300)
        panels.append((frame[y:y+300,x:x+300], ids))
    palette = np.zeros((256,3),np.uint8)
    palette[255] = (152,136,118)
    palette[0] = WHITE
    palette[100] = (56,42,26)
    preview = Path('cache')/output.with_suffix('.mp4').name
    writer = cv2.VideoWriter(str(preview),cv2.VideoWriter_fourcc(*'avc1'),FPS,(1280,720))
    assert writer.isOpened()
    previous = -1
    for t in np.r_[np.arange(0,duration,SPEED/FPS),duration]:
        i = poses[:,0].searchsorted(t,side='right')-1
        if i != previous:
            for (panel,ids),history in zip(panels,states):
                changed = np.ones(len(history[i]),bool) if previous<0 else history[i]!=history[previous]
                mask = changed[ids]
                panel[mask] = palette[history[i][ids[mask]]]
            if previous>=0:
                cv2.polylines(frame,[xy[previous:i+1]],False,(133,153,0),3,cv2.LINE_AA)
            previous = i
        current = frame.copy()
        x,y,yaw = [np.interp(t,poses[:,0],column) for column in poses[:,1:].T]
        pos = np.rint([314+x*scale,388-y*scale]).astype(int)
        cv2.line(current,tuple(xy[i]),tuple(pos),(133,153,0),3,cv2.LINE_AA)
        place(current,model,pos,yaw,scale*1.55)
        label(current,f'{t:5.1f} / {duration:.1f} s',399,78,.59,MINT)
        label(current,f'Scan {i+1} / {len(poses)}',395,707,.55)
        cv2.line(current,(0,718),(int(1279*t/duration),718),MINT,3)
        writer.write(current)
    for _ in range(2*FPS):
        writer.write(current)
    writer.release()
    assert cv2.imwrite(str(output.with_suffix('.png')),current)
    print(output,flush=True)


if __name__=='__main__':
    for path in sorted(Path('runs').glob('*.npz')):
        cache = Path('cache')/path.name
        png = Path('captures')/path.with_suffix('.png').name
        if not cache.exists() or cache.stat().st_mtime < path.stat().st_mtime:
            raise RuntimeError('Run measure.py first')
        if not png.exists() or png.stat().st_mtime < cache.stat().st_mtime:
            render(path)
