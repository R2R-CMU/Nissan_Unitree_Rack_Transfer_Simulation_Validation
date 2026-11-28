from pathlib import Path
import csv,sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import MultipleLocator
out=Path(sys.argv[1]);x=np.genfromtxt(out/'finger-trace.csv',delimiter=',',skip_header=1)
fig,ax=plt.subplots(figsize=(8.5,3.85),dpi=175,layout='constrained')
for col,sl,color in [('Thumb',slice(1,4),'#125984'),('Index finger',slice(4,6),'#a97f30'),('Middle finger',slice(6,8),'#138278')]:
 ax.plot(x[:,0],x[:,sl].max(1),label=col,color=color,lw=1.55)
ax.axhline(.025,c='#5a6172',ls=':',lw=1.25,label='Unloaded threshold')
for t,txt,align,top in [(36.42,'Opposing contact ends','right',.137),(36.52,'Encoder alarm','left',.126),(36.92,'Floor contact','center',.137)]:
 ax.axvline(t,color='#6b727b',ls='--',lw=.8);ax.annotate(txt,(t,top),ha=align,xytext=(-4 if align=='right' else 4 if align=='left' else 0,0),textcoords='offset points',fontsize=8.5,color='#414957')
ax.set(xlim=(35.8,37.1),ylim=(0,.152),ylabel='Largest joint tracking error per finger (rad)',xlabel='Simulation time (s)')
ax.set_title('The fingers finish closing as the door finisher slips',loc='left',fontweight='bold',fontsize=14)
ax.spines[['right','top']].set_visible(False);ax.yaxis.set_major_locator(MultipleLocator(.04));ax.grid(axis='y',alpha=.18);ax.legend(loc='upper center',bbox_to_anchor=(.5,-.195),ncol=4,fontsize=8,frameon=False)
fig.savefig(out/'finger-trace.png',facecolor='white')
