"""Scorer-side: single transfers against orders, same cohorts and families. Where the grasp sits on the part, how
the robot stands at the source when it closes the hand, and in which stage the part turns in the hand."""
import json,glob,os,collections
import numpy as np, mujoco
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
ang=lambda A,B: float(np.degrees(np.arccos(np.clip((np.trace(A.T@B)-1)/2,-1,1))))
rows=[]
for f in glob.glob(R+'stock-opentop-fi-*')+glob.glob(R+'stock-settle-fk-*')+glob.glob(R+'stock-guarded-fl-*')+glob.glob(R+'stock-stallguard-fm-*'):
    if not os.path.exists(f+'/onboard-score.json') or not os.path.exists(f+'/trajectory.npz'): continue
    sc=json.load(open(f+'/onboard-score.json')); tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']; t=tr['time']
    m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); s=m.site('grasp_center').id; ctx='order' if f.endswith('shipment') else 'single'
    wq=[m.joint(n).qposadr[0] for n in ('waist_yaw_joint','waist_roll_joint','waist_pitch_joint')]
    for n,o in enumerate(sc['by_order']):
        if not o['attempted']: continue
        idx=np.where(oi==n)[0]
        def last(name):
            w=idx[ph[idx]==name]; return w[-1] if len(w) else None
        def first(name):
            w=idx[ph[idx]==name]; return w[0] if len(w) else None
        cl,li,ex,ca,orr,ins,op=last('close'),last('lift'),last('extract'),last('carry'),last('orient_payload'),first('insert'),first('open')
        if li is None: continue
        b=m.body('part_%02d'%o['source']).id
        def S(i):
            d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); F=d.site_xmat[s].reshape(3,3); Rp=d.xmat[b].reshape(3,3)
            return dict(inpart=Rp.T@(d.site_xpos[s]-d.xpos[b]),rel=F.T@Rp,part=d.xpos[b].copy(),pel=q[i,:3].copy(),yaw=np.arctan2(2*(q[i,3]*q[i,6]+q[i,4]*q[i,5]),1-2*(q[i,5]**2+q[i,6]**2)),waist=np.degrees(q[i][wq]))
        a=S(li); r=dict(ctx=ctx,fam=o['family'][:9],src=o['source'],seated=bool(o['accepted']),grasp=a['inpart']*1000,waist=a['waist'])
        # robot relative to the part at the end of lift, in the robot's heading frame
        dv=a['part'][:2]-a['pel'][:2]; c,sn=np.cos(-a['yaw']),np.sin(-a['yaw']); r['stand']=np.array([c*dv[0]-sn*dv[1],sn*dv[0]+c*dv[1]])*1000
        prev=a
        for name,i in (('extract',ex),('carry',ca),('turn',orr),('to insert start',ins),('insert',op)):
            if i is None: break
            cur=S(i); r['rot_'+name]=ang(prev['rel'],cur['rel']); prev=cur
        if cl is not None: r['lift_s']=t[li]-t[cl]
        rows.append(r)
q3=lambda a:'%5.1f (%5.1f to %5.1f)'%(np.median(a),*np.percentile(a,[25,75])) if len(a) else '   -'
for fam in ('back_door','lh_upper_','upper_hat'):
    for ctx in ('single','order'):
        r=[x for x in rows if x['fam']==fam and x['ctx']==ctx]
        if len(r)<4: continue
        g=np.array([x['grasp'] for x in r]); st=np.array([x['stand'] for x in r]); w=np.array([x['waist'] for x in r])
        print('%-9s %-6s n=%3d seated %3d | grasp point on the part (part frame, mm): x %s y %s z %s'%(fam,ctx,len(r),sum(x['seated'] for x in r),q3(g[:,0]),q3(g[:,1]),q3(g[:,2])))
        print('     part ahead of pelvis %s mm, to the left %s mm | waist at lift: yaw %s roll %s pitch %s deg'%(q3(st[:,0]),q3(st[:,1]),q3(w[:,0]),q3(w[:,1]),q3(w[:,2])))
        print('     part turned in the hand during: '+' | '.join('%s %s'%(k,q3([x['rot_'+k] for x in r if 'rot_'+k in x])) for k in ('extract','carry','turn','to insert start','insert')))
json.dump([{k:(v.tolist() if hasattr(v,'tolist') else v) for k,v in r.items()} for r in rows],open('pickcmp.json','w'))
