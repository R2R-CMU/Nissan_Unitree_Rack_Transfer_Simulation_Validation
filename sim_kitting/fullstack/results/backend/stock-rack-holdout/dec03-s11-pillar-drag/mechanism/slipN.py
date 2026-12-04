"""Part 7 (S11 pillar): rotation in the hand relative to the end of 'close', at end of lift, end of extract, 1 s into
carry and end of carry; plus the part's contacts with anything other than the hand during extract/early carry."""
import json,glob,numpy as np,mujoco,collections
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
import sys
for N in (0,3,9,12):
  for f in sorted(glob.glob(R+'stock-posture3-gh-[0-9]*-shipment'))[:5]:
      o=json.load(open(f+'/onboard-score.json'))['by_order'][N]
      t=np.load(f+'/trajectory.npz',allow_pickle=True); ph=np.array([str(v) for v in t['phase']]); oi=t['order_index']; q=t['qpos']; ap=np.array([str(v) for v in t['active_part']]); tm=t['time']
      m=mujoco.MjModel.from_xml_path(f+'/scene.xml'); d=mujoco.MjData(m); sid=m.site('grasp_center').id
      b=m.body(collections.Counter(ap[oi==N]).most_common(1)[0][0]).id
      sel=lambda p: np.where((oi==N)&(ph==p))[0]
      cl,li,ex,ca=sel('close'),sel('lift'),sel('extract'),sel('carry')
      if not (len(cl) and len(ex) and len(ca)): continue
      def R_(i):
          d.qpos[:]=q[i]; mujoco.mj_forward(m,d); return d.site_xmat[sid].reshape(3,3).T@d.xmat[b].reshape(3,3)
      R0=R_(cl[-1]); ang=lambda i: np.degrees(np.arccos(np.clip((np.trace(R0.T@R_(i))-1)/2,-1,1)))
      j1=ca[min(len(ca)-1,50)]
      # contacts of the part with non-robot geoms during extract and first second of carry
      hits=collections.Counter()
      for i in list(ex[::5])+list(ca[:50:5]):
          d.qpos[:]=q[i]; mujoco.mj_forward(m,d)
          for c in d.contact[:d.ncon]:
              b1,b2=m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]
              if b in (b1,b2):
                  other=b2 if b1==b else b1
                  if m.body_rootid[other]!=m.body_rootid[m.jnt_bodyid[0]]: hits[(str(ph[i]),m.body(other).name or m.geom(c.geom2 if b1==b else c.geom1).name)]+=1
      print('part',N+1,f.split('gh-')[1][:10],'%-8s'%('ok' if o['accepted'] else 'FAIL'),'deg vs close: lift %4.1f extract-end %4.1f carry+1s %4.1f carry-end %4.1f'%(ang(li[-1]) if len(li) else -1,ang(ex[-1]),ang(j1),ang(ca[-1])),'| contacts',dict(hits.most_common(3)))
