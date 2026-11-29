"""Compare two archived right-hand encoder traces at the destination rack."""
import csv
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

p=Path(__file__).resolve().parent
with (p/'finger-encoders.csv').open() as f: data=list(csv.DictReader(f))
panels=[('S10','D13  ·  back-door trim slipped'),('S08','D08  ·  B-pillar trim stayed in the hand')]
fig,axes=plt.subplots(1,2,figsize=(9,3.5),layout='constrained')
for ax,(source,title) in zip(axes,panels):
    rows=[r for r in data if r['order']==source]
    x=[float(r['seconds_from_insertion']) for r in rows]
    for field,color,label in [('thumb_undertravel_rad','#2461a1','Thumb'),('finger_undertravel_rad','#b15020','Index or middle finger')]:
        ax.plot(x,[float(r[field]) for r in rows],color=color,lw=1.6,label=label)
    ax.axhline(.032,color='#58645b',ls=':',lw=1.2)
    ax.set_title(title,loc='left',fontsize=11,weight='semibold')
    ax.set_xlim(-.45,4);ax.set_xlabel('Seconds from start of insertion')
    ax.spines[['right','top']].set_visible(False);ax.grid(axis='y',alpha=.18)
    if source=='S10':
        ax.set_ylim(-.015,.19);ax.set_ylabel('Closure shortfall (rad)')
        ax.axvline(28.559-25.939,color='#7a224a',lw=1,ls='--')
        ax.text(2.67,.17,'Guard\nrequests help',va='top',color='#7a224a',fontsize=9)
    else:
        ax.set_ylim(-.07,1.25)
fig.legend(handles=[Line2D([0],[0],color='#2461a1',lw=2,label='Thumb'),
                    Line2D([0],[0],color='#b15020',lw=2,label='Index or middle finger'),
                    Line2D([0],[0],color='#58645b',ls=':',label='0.032 rad threshold')],
           loc='outside upper center',ncol=3,frameon=False,fontsize=9)
fig.savefig(p/'encoder-comparison.png',dpi=150)
