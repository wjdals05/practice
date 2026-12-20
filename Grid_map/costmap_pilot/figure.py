"""Generate the illustration. Requires matplotlib and a Korean font."""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib import font_manager
from corridor import W, lattice, cKDTree
fonts = {f.name for f in font_manager.fontManager.ttflist}
plt.rcParams['font.family'] = next((n for n in ['NanumGothic','NanumSquare','Noto Sans CJK JP','Malgun Gothic','AppleGothic'] if n in fonts),'sans-serif')
ink='#182f46'
fig=plt.figure(figsize=(12,6.45),facecolor='white')
fig.text(.045,.915,'같은 면적의 셀인데, 왜 통과 판정이 달라질까?',fontsize=21,weight='bold',color=ink)
fig.text(.045,.85,'복도 폭 70 cm   /   셀 면적 400 cm²   /   수평 복도 예시   /   가장 가까운 점유 셀 중심까지의 거리로 판정',fontsize=12,color='#506780')
for j, shape in enumerate(['square','hex']):
    left=.146+.432*j
    fig.text(left+.198,.756,['정사각형   ·   이웃 간격 20.0 cm','정육각형   ·   이웃 간격 21.5 cm'][j],color=ink,fontsize=14,weight='bold',ha='center')
    cells=lattice(.2,shape,0,[.32,0.0])
    dist=np.minimum(cells[:,1],W-cells[:,1])
    d=cKDTree(cells[dist<=0]).query(cells)[0]
    if j==0:
        vs=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*.1
    else:
        a=np.deg2rad(np.arange(30,390,60))
        vs=.2*np.sqrt(2/(3*np.sqrt(3)))*np.column_stack([np.cos(a),np.sin(a)])
    for i,r in enumerate([.2,.22]):
        bottom=.46-.302*i
        ax=fig.add_axes([left,bottom,.397,.25])
        colors=np.select([d<1e-10,d<=r+1e-10],['#354559','#ec936e'],default='#bfe7df')
        ax.add_collection(PolyCollection(cells[:,None,:]+vs,facecolors=colors,edgecolors='white',linewidth=.85))
        for y in [0,W]:
            ax.axhline(y,color=ink,lw=2.3)
        for y in [r,W-r]:
            ax.axhline(y,color='#9d163f',lw=1.8,ls=(0,(4,2)))
        ax.set(xlim=(-1.28,1.28),ylim=(-.08,.78),aspect='equal')
        ax.axis('off')
        if not j:
            fig.text(.085,bottom+.125,f'로봇 반경\n{round(r*100)} cm',va='center',ha='center',fontsize=13,weight='bold',color=ink,linespacing=1.6)
for x,c,t in [(.05,'#354559','점유 셀'),(.19,'#ec936e','충돌 판정'),(.35,'#bfe7df','통과 가능 판정')]:
    fig.add_artist(plt.Rectangle((x,.074),.016,.027,transform=fig.transFigure,color=c))
    fig.text(x+.024,.076,t,fontsize=11,color=ink)
fig.text(.555,.076,'붉은 점선 사이가 실제로 로봇 중심이 지나갈 수 있는 범위',color='#9d163f',fontsize=11)
from pathlib import Path
out = Path(__file__).resolve().parent.parent / 'results' / 'costmap_pilot'
out.mkdir(parents=True, exist_ok=True)
fig.savefig(out / 'corridor.png',dpi=155)
