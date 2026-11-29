"""Chart a common failed starting pose using genuine head/encoder replay and independent physics."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
p=Path(__file__).resolve().parent
fig,axes=plt.subplots(2,1,figsize=(11.5,6.7),sharex=True)
fig.subplots_adjust(left=.115,bottom=.14,right=.98,top=.79,hspace=.51)
fig.suptitle('Where the B-pillar moved inside D08',x=.114,y=.97,ha='left',fontsize=19,weight='bold')
fig.text(.115,.894,'One matched starting pose. Zero is the slot center. Negative values point toward the side divider.',fontsize=11,color='#35404a')
for ax,cohort,label in zip(axes,['stock-route-sparse-bk','pillar-center-stance-bn'],['Original controller','Clearance controller']):
    d=json.loads((p/(cohort+'-2071254244-head-rgb-s08-diagnostic.json')).read_text())
    r=[a for a in d['samples'] if a['sensor']['phase']=='insert']
    t=np.array([a['t'] for a in r]);t-=t[0]
    estimated=np.array([a['sensor']['part'][1] for a in r])*1000
    actual=np.array([a['actual']['part'][1] for a in r])*1000
    touched=np.array([any(x.startswith('right_') for x in a['divider_contact']) for a in r])
    ax.axhspan(-35,35,color='#e7f3ee',zorder=0)
    ax.axhline(0,c='#a8b9b1',lw=.7)
    ax.plot(t,actual,c='#293a53',lw=1.7)
    ax.plot(t,estimated,c='#198372',lw=1.25,ls='--')
    if touched.any():
        ax.scatter(t[touched],np.full(touched.sum(),-137),marker='|',s=23,lw=.9,c='#ac4b25')
    ax.set_title(f'{label}   ·   {t[-1]:.1f} s in insertion',loc='left',fontsize=12,weight='bold',pad=7)
    ax.set_xlim(-.4,52.5);ax.set_ylim(-148,42);ax.set_yticks([-125,-75,-35,0,35])
    ax.spines[['top','right','left']].set_visible(False);ax.spines['bottom'].set_color('#a6adb0')
    ax.tick_params(length=0,labelcolor='#35404a',labelsize=9);ax.grid(axis='x',alpha=.14);ax.set_axisbelow(True)
axes[-1].set_xlabel('Seconds from the start of insertion',labelpad=8)
fig.text(.023,.46,'Lateral position (mm)',rotation='vertical',ha='center',va='center',fontsize=10)
fig.legend(handles=[Line2D([],[],c='#293a53',lw=2,label='Physics scorer'),Line2D([],[],c='#198372',ls='--',lw=1.6,label='Head camera + encoders'),Patch(color='#e7f3ee',label='±35 mm center band'),Line2D([],[],c='#ac4b25',marker='|',ls='',ms=9,label='Hand touched divider')],
           frameon=False,loc='lower left',bbox_to_anchor=(.106,.005),ncol=4,fontsize=9)
fig.savefig(p/'D08-insertion-clearance.jpg',dpi=125,facecolor='white')
