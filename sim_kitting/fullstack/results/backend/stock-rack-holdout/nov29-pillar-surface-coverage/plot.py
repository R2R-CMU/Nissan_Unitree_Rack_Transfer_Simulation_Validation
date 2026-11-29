"""Physical task time and outcome for all ten fixed-start B-pillar experiments."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
p=Path(__file__).resolve().parent
data=json.loads((p/'results.json').read_text())
if len(data['pairs'])!=5:raise SystemExit('Waiting for five complete work-order pairs')
fig,ax=plt.subplots(figsize=(11.4,5.8))
fig.subplots_adjust(top=.82,bottom=.17,left=.16,right=.925)
fig.suptitle('B-pillar transfer time on five fixed starts',x=.16,ha='left',fontsize=18,weight='bold',y=.965)
fig.text(.16,.863,'Bars end when the part is seated or an operator is called. Each trial began at its source rack.',fontsize=10.5,color='#3e4a50')
colors={'control':'#3e647e','candidate':'#19806d'}
for j,row in enumerate(data['pairs']):
    for key,offset in [('control',-.16),('candidate',.16)]:
        r=row[key];y=j+offset;x=r['elapsed_s']
        ax.barh(y,x,height=.22,color=colors[key])
        mark='o' if r['completed'] else 'X' if r['drops'] else '^'
        ax.scatter(x,y,marker=mark,color='#15252b',s=48,zorder=4)
        ax.annotate(f'{x:.1f} s',(x+2.2,y),va='center',fontsize=8,color='#26383e')
ax.set_yticks(range(5),labels=[f"S{q['order']['source']:02d} → D{q['order']['destination']:02d}" for q in data['pairs']])
ax.invert_yaxis();ax.set_xlim(0,135);ax.set_xticks(np.arange(0,121,20));ax.set_xlabel('Simulated time from the start of the work order (seconds)',labelpad=8)
ax.tick_params(length=0);ax.spines[['top','right','left']].set_visible(False);ax.spines['bottom'].set_color('#aab2b5');ax.grid(axis='x',alpha=.17);ax.set_axisbelow(True)
legend=[Patch(color=colors[k],label=s) for k,s in [('control','Raised + face dots'),('candidate','Face dots only')]]
legend+=[Line2D([],[],ls='',color='#15252b',marker=m,label=l,ms=6) for m,l in [('o','Seated'),('^','Help, no drop'),('X','Dropped')]]
fig.legend(handles=legend,loc='lower left',bbox_to_anchor=(.151,.002),ncol=5,fontsize=9,frameon=False)
fig.savefig(p/'B-pillar-orders.jpg',dpi=125,facecolor='white')
