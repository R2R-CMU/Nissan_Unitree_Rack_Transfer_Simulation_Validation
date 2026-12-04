import json,glob,os
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
def allev(j,acc):
    if isinstance(j,dict):
        for v in j.values(): allev(v,acc)
    elif isinstance(j,list):
        for e in j:
            if isinstance(e,dict) and 'event' in e: acc.append(e)
            else: allev(e,acc)
for f in sorted(glob.glob(R+'stock-nodrop-fp-pilot-*-shipment')):
    if not os.path.exists(f+'/onboard-score.json'): continue
    sc=json.load(open(f+'/onboard-score.json')); ev=[]; allev(sc,ev); ev.sort(key=lambda e:e.get('t',0))
    tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; t=tr['time']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id
    for e in ev:
        if e['event']=='placing_after_giving_up':
            n=e['order']; o=sc['by_order'][n]; later=[x['event'][:34]+(' ('+x.get('reason','')[:22]+')' if x.get('reason') else '') for x in ev if x.get('t',0)>e['t'] and x.get('order',n)==n and x['event'] in ('placed_after_giving_up_left_for_operator','placement_after_giving_up_stopped')][:1]
            b=m.body('part_%02d'%o['source']).id; sh=m.geom('target_cell%02d_shelf'%o['destination']).id
            i=min(len(t)-1,int(np.searchsorted(t,e['t']))); d.qpos[:]=q[i]; mujoco.mj_forward(m,d); held=np.linalg.norm(d.xpos[b]-d.site_xpos[s])<.12; z0=d.xpos[b][2]
            d.qpos[:]=q[-1]; mujoco.mj_forward(m,d); rel=(d.xpos[b]-d.geom_xpos[sh]); zf=d.xpos[b][2]
            idx=np.where(oi==n)[0]; seq=[]
            for k in idx[t[idx]>=e['t']]:
                if not seq or seq[-1]!=ph[k]: seq.append(ph[k])
            print('%-9s D%02d %-24s part truly in hand at give-up: %s | then: %s | %s | part ended %.2f m to the side, %.2f m deep, %.2f m above its shelf (floor is %.2f below) | scored %s%s'%(o['family'][:9],o['destination'],e['reason'][:24],held,' > '.join(seq[:7]),later,rel[0],rel[1],rel[2],d.geom_xpos[sh][2],'dropped' if o['drop'] else 'not dropped',', in pocket' if o['in_assigned_pocket'] else ''))
