"""Plot accepted revisit errors and the largest periodic change on measured nodes."""
import csv,sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
root=Path(sys.argv[1])
def read(n):return list(csv.DictReader(open(root/n)))
pairs=read('pairs.csv')[:-1]
rows=read('revisits.csv')
fig,(a,b)=plt.subplots(1,2,figsize=(11,4.2),layout='constrained')
x=np.arange(1,len(pairs)+1)
for col,c in [('pre_ate','#087e83'),('post_ate','#813aba')]:
    a.plot(x,[float(r[col]) for r in pairs],'o-',color=c,label=col)
a.set(xlabel='Periodic optimization number',ylabel='ATE on common nodes (m)',xticks=x,title='Before and after each solve')
a.legend()
for ok,color,label in [('1','#06814c','GT pass'),('0','#c43622','GT fail')]:
    rr=[r for r in rows if r['gt_ok']==ok and r['score']!='NA']
    b.scatter([float(r['score']) for r in rr],[float(r['gt_m']) for r in rr],color=color,label=label,s=35)
    for r in rr:
        if r['node_id']=='904' and r['submap_id']=='0':
            b.annotate('904 → 0',(float(r['score']),float(r['gt_m'])),xytext=(6,8),textcoords='offset points')
b.axhline(.2,color='grey',ls='--',lw=1)
b.set(xlabel='Logged match score',ylabel='GT translation error (m)',title='Accepted revisits | 0.20 m and 1° limits')
b.legend()
for ax in [a,b]:ax.grid(alpha=.2)
fig.savefig(root/'revisit.png',dpi=160)
