"""Scorer-side readouts for the arm-reset cohort against the current orders cohort.
Usage: gbread.py <cohort>[:registered|:pilot] ...   (registered = the 16 registered fi orders; pilot = development orders)"""
import json,glob,sys,collections
import numpy as np, mujoco
import armref2_lib as L
Hd=L.Hd; R=L.R
W=['waist_yaw_joint','waist_roll_joint','waist_pitch_joint']
def runs_of(spec):
    cohort,_,kind=spec.partition(':')
    if kind=='registered':
        out=[]
        for st,arm in (('dec02-orders-row-families','rowfamily'),('dec02-orders-sidestep','control')):
            p=json.load(open(Hd+st+'/protocol.json'))
            out+=[R+f"{p['arms'][arm]}-{c['seed']}-head-wrist-rgbd-shipment" for c in p['cases']]
        return out
    if kind.startswith('study='):          # e.g. control:study=dec03-orders-posture-trim  (cohort field = arm name)
        p=json.load(open(Hd+kind[6:]+'/protocol.json'))
        return [g for g in (R+f"{p['arms'][cohort]}-{c['seed']}-{p['profile']}-shipment" for c in p['cases']) if glob.os.path.exists(g+'/onboard-score.json')]
    return sorted(g for g in glob.glob(R+'stock-%s-pilot-*shipment'%cohort) if glob.os.path.exists(g+'/onboard-score.json'))
def find_events(o,acc):
    if isinstance(o,dict):
        if 'event' in o and 't' in o: acc.append(o)
        for v in o.values(): find_events(v,acc)
    elif isinstance(o,list):
        for v in o: find_events(v,acc)
for spec in sys.argv[1:]:
    fs=runs_of(spec); rows=[]; stops=collections.Counter(); ev=collections.Counter(); secs=[]; tot=dict(att=0,un=0,drop=0,seat=0); per=[]
    pitch1=[];pitch2=[];wcar=[];touch=0;free_ticks=0
    for f in fs:
        sc=json.load(open(f+'/onboard-score.json')); per.append('%d/%d'%(sc['completed_without_help'],sc['attempted']))
        acc=[]; find_events(sc,acc)
        for e in acc:
            if str(e['event']).startswith('arm_reset'): ev[e['event']]+=1; secs.append(e.get('seconds',0))
        for o in sc['by_order']:
            if not o['attempted']: continue
            tot['att']+=1; tot['seat']+=o['accepted']; tot['drop']+=o['drop']; un=bool(o['accepted'] and not o['robot_requested_help'] and not o['operator_intervention']); tot['un']+=un
            if not un: stops[o['stop']]+=1
        try: rows+=L.order_rows(f)
        except Exception as e: print('  skip rows',f[-50:],repr(e)[:60])
        tr=np.load(f+'/trajectory.npz',allow_pickle=True); q=tr['qpos']; ph=np.array([str(v) for v in tr['phase']]); oi=tr['order_index']
        m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); wad=[int(m.jnt_qposadr[m.joint(x).id]) for x in W]; pel=m.body('pelvis').id
        def isrobot(b):
            while b>0:
                if b==pel: return True
                b=m.body_parentid[b]
            return False
        armb=set(b for b in range(m.nbody) if any(k in m.body(b).name for k in ('right_elbow','right_wrist','right_hand','right_shoulder_yaw')))
        for n in sorted(set(oi)):
            idx=np.where((oi==n)&(ph=='walk_to_source'))[0]
            if len(idx)>50:
                qq=q[idx[-25:],3:7].mean(0); qq/=np.linalg.norm(qq); a,b,c,dd=qq
                (pitch1 if n==0 else pitch2).append(np.degrees(np.arcsin(np.clip(2*(a*c-dd*b),-1,1))))
            idx=np.where((oi==n)&(ph=='carry'))[0]
            if len(idx): wcar.append(abs(np.degrees(q[idx[-1]][wad[0]])))
            idx=np.where((oi==n)&np.isin(ph,('return_to_aisle','walk_to_source')))[0][::5]
            for i in idx:
                d.qpos[:]=q[i]; mujoco.mj_kinematics(m,d); mujoco.mj_collision(m,d); free_ticks+=1
                for k in d.contact[:d.ncon]:
                    ba,bb=m.geom_bodyid[k.geom1],m.geom_bodyid[k.geom2]
                    if (ba in armb)!=(bb in armb) and isrobot(ba) and isrobot(bb) and k.dist<-.002: touch+=1; break
    if not fs: print(spec,'no finished orders'); continue
    later=[r for r in rows if r['n']>0]; dv=np.array([r['dev'] for r in later]) if later else np.array([np.nan])
    print('=== %s: %d orders, unaided/attempted per order %s'%(spec,len(fs),' '.join(per)))
    print('  parts attempted %d | unaided %d (%.0f%%) | seated %d | drops %d (%.0f%%)'%(tot['att'],tot['un'],100*tot['un']/tot['att'],tot['seat'],tot['drop'],100*tot['drop']/tot['att']))
    print('  arm at hand-close vs singles reference, later parts: median %.0f deg; within 15 deg %d/%d; within 40 deg %d/%d'%(np.nanmedian(dv),(dv<15).sum(),len(dv),(dv<40).sum(),len(dv)))
    print('  sideways stance error vs singles at hand-close: first parts |%.0f| mm, later parts |%.0f| mm (signed %.0f)'%(np.median([abs(r['dside']) for r in rows if r['n']==0]) if any(r['n']==0 for r in rows) else -1,np.median([abs(r['dside']) for r in later]) if later else -1,np.median([r['dside'] for r in later]) if later else -1))
    print('  true pelvis pitch at end of the walk to the source: first parts spread %.2f deg, later parts spread %.2f deg (n=%d)'%(np.std(pitch1),np.std(pitch2),len(pitch2)))
    print('  waist yaw at end of carry: median %.0f deg, >=25 deg in %d/%d'%(np.median(wcar),(np.array(wcar)>=25).sum(),len(wcar)))
    print('  arm-to-body contact deeper than 2 mm while empty-handed between racks: %d of %d sampled ticks'%(touch,free_ticks))
    print('  arm reset events:',dict(ev),'| seconds median %.1f max %.1f'%(np.median(secs),max(secs)) if secs else '')
    print('  not unaided, by stop:',', '.join('%s %d'%(k,v) for k,v in stops.most_common(7)))
