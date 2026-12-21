"""Show the paired trial results, including variation across start positions."""
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

font = font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family'] = font.get_name()
plt.rcParams['axes.unicode_minus'] = False
with open('errors.csv') as f:
    rows = list(csv.DictReader(f))
assert len(rows)==120
worlds = list(dict.fromkeys(row['world'] for row in rows))
labels = ['20 cm 사각','20 cm 육각','10 cm 사각','10 cm 육각']
fig, axes = plt.subplots(2,3,figsize=(15,8.2))
fig.subplots_adjust(left=.075,right=.98,top=.83,bottom=.08,hspace=.48,wspace=.38)
fig.text(.02,.935,'시작 위치에 따른 장애물 면적 오차',fontsize=22,weight='bold',color='#142c40')
fig.text(.02,.88,'막대는 5회 평균, 점은 각 주행의 과대 검출과 누락을 더한 값입니다. 단위는 m²입니다.',fontsize=13)
for ax,world in zip(axes.flat,worlds):
    group = [row for row in rows if row['world']==world]
    def values(key):
        return np.array([float(row[key]) for row in group]).reshape(5,4)
    extra = values('extra').mean(axis=0)
    missed = values('missed').mean(axis=0)
    y = np.arange(4)
    ax.barh(y,extra,.52,color='#268481',label='과대 검출')
    ax.barh(y,missed,.52,left=extra,color='#efad55',label='누락')
    for i,run in enumerate(values('total')):
        ax.scatter(run,y+(i-2)*.085,s=23,color='#16283d',edgecolor='white',linewidth=.65,zorder=4)
    ax.set_yticks(y,labels)
    ax.set_xlim(0,2.25)
    ax.set_xticks([0,.5,1,1.5,2])
    ax.set_ylim(3.55,-.55)
    ax.set_title(world,loc='left',fontsize=15,pad=12,color='#142c40')
    ax.set_axisbelow(True)
    ax.grid(axis='x',color='#dce3e6')
    ax.tick_params(length=0,pad=7)
    ax.spines[:].set_visible(False)
fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper right',bbox_to_anchor=(.97,.95),
           frameon=False,ncol=2,fontsize=13)
fig.savefig('comparison.png',dpi=125)
