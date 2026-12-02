"""Scorer-side: back-door placements on the 250 mm rack. At the tick the part's leading end reaches the front of
the pocket's guide rails, where is the part relative to the rails (height of its lowest point above the rail tops,
lateral position of the leading end, yaw), by row and outcome. Ground truth, diagnosis only."""
import sys,json,glob,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=[]
for co in ('rowfam-ez','srclook-fa','docklook-fb','fitorders-ey','rackfit-dj','cxmidrack-di'):
    for f in glob.glob(R+f'stock-{co}-*-head-wrist-rgbd-s[0-9][0-9]'):
        try: sc=json.load(open(f+'/onboard-score.json'))['by_order'][0]
        except Exception: continue
        if sc['family'][:9]!='back_door': continue
        tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']])
        w=np.where(ph=='insert')[0]
        if len(w)<40: continue
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); b=m.body('part_%02d'%sc['source']).id; dst=sc['destination']
        rails=[m.geom('target_cell%02d_dunnage%d'%(dst,k)).id for k in (0,1)]
        gs=[g for g in range(m.ngeom) if m.geom_bodyid[g]==b and m.geom_contype[g]]
        hit=None
        for i in w:
            d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
            rail_front=min(d.geom_xpos[g][1]-m.geom_size[g][0] for g in rails) if abs(d.geom_xmat[rails[0]].reshape(3,3)[1,0])>.5 else min(d.geom_xpos[g][1]-m.geom_size[g][1] for g in rails)
            rail_top=max(d.geom_xpos[g][2]+m.geom_size[g][2] for g in rails); rail_x=[float(d.geom_xpos[g][0]) for g in rails]
            lo=np.full(3,9.); hi=np.full(3,-9.); lead=None
            for g in gs:
                Rg=d.geom_xmat[g].reshape(3,3); h=np.abs(Rg)@m.geom_size[g]; lo=np.minimum(lo,d.geom_xpos[g]-h); hi=np.maximum(hi,d.geom_xpos[g]+h)
            if hi[1]>=rail_front:
                Rp=d.xmat[b].reshape(3,3); yaw=np.degrees(np.arctan2(Rp[0,0],Rp[1,0]))  # part x-axis relative to the insertion direction (+y)
                roll=np.degrees(np.arcsin(np.clip(Rp[2,2],-1,1))); pitch=np.degrees(np.arcsin(np.clip(Rp[2,0],-1,1)))
                hit=dict(clear=(lo[2]-rail_top)*1000,xmid=((lo[0]+hi[0])/2-np.mean(rail_x))*1000,yaw=yaw,roll=roll,pitch=pitch,age=(i-w[0])*.02)
                break
        if hit: rows.append(dict(row=(dst-1)//5,seated=bool(sc['accepted']),stop=sc['stop'][:18],co=co,dst=dst,**hit))
for row in (0,1,2):
    for seated in (True,False):
        r=[x for x in rows if x['row']==row and x['seated']==seated]
        if not r: continue
        f=lambda k:'%5.0f (%4.0f to %4.0f)'%(np.median([x[k] for x in r]),*np.percentile([x[k] for x in r],[25,75]))
        print('%-6s row %-10s n=%2d | lowest point of part above rail tops %s mm | part centre vs rail pair centre %s mm | yaw %s deg | nose pitch %s deg | roll %s deg | reached at %s s'%(('top','middle','bottom')[row],'seated' if seated else 'NOT seated',len(r),f('clear'),f('xmid'),f('yaw'),f('pitch'),f('roll'),f('age')))
json.dump(rows,open('railfront.json','w'))
