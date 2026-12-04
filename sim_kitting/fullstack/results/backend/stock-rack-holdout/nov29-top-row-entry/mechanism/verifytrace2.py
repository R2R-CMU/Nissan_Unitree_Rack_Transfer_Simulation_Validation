"""Diagnostic only: replay the controller on CPU and print what each release-check exposure measured versus what it expected."""
import sys,json,math
from pathlib import Path
import numpy as np, mujoco
from sim_kitting.fullstack import onboard_replay as R
from sim_kitting.fullstack.onboard_state import MotorSample
from sim_kitting.fullstack.onboard_recovery import InspectionPolicy
from sim_kitting.fullstack.onboard_trials import HERE
from sim_kitting.fullstack.nissan_parts import register_nissan_parts
from sim_kitting.fullstack.compact_cell import world,YAW
from sim_kitting.fullstack.physics import rz
np.set_printoptions(precision=0,suppress=True)
for folder in map(Path,sys.argv[1:]):
    register_nissan_parts(); recipe=json.loads((folder/'work-order.json').read_text()); o=recipe['options']
    model=mujoco.MjModel.from_xml_path(str(folder/'robot-calibration.xml'))
    p=InspectionPolicy(model,tuple(recipe['orders']),recipe['gait'],HERE/'.sonic-models',recipe['profile'])
    if o.get('low_top_entry'):
        from sim_kitting.fullstack.onboard_top_entry import enable_low_top_entry; enable_low_top_entry(p)
    p.clear_view_withdrawal=bool(o.get('clear_view_withdrawal')); p.stand_to_manipulate=bool(o.get('stand_to_manipulate')); p.close_release_check=bool(o.get('close_release_check')); p.rack_relative_release=bool(o.get('rack_relative_release'))
    from sim_kitting.fullstack.onboard_whole_body import enable_whole_body_reach; reach=enable_whole_body_reach(p)
    from sim_kitting.fullstack.onboard_top_empty import enable_top_inspection; enable_top_inspection(p)
    from sim_kitting.fullstack.onboard_hatch_source import enable_source_pinch
    from sim_kitting.fullstack.onboard_hatch_withdrawal import enable_hatch_withdrawal
    enable_hatch_withdrawal(p,enable_source_pinch(p))
    from sim_kitting.fullstack.onboard_gaze import enable_held_load_gaze; enable_held_load_gaze(p); reach.watch_output()
    image_dir=folder/'sensors'; exposures={(r['camera'],r['t']):r for r in json.loads((image_dir/'exposures.json').read_text())}
    bus=dict(np.load(folder/'robot-bus.npz')); s=json.loads((folder/'onboard-score.json').read_text())['by_order'][0]
    print('==',folder.name[6:],s['family'][:8],'D%02d'%s['destination'],'seated',s['accepted'],s['stop'],'scorer err mm',s.get('position_error_mm'),'ang',s.get('angular_error_deg'))
    inner=p._view; got=[None]
    def view(around,prior):
        out=inner(around,prior); got[0]=(out,around,prior,p.vision.last_part_method); return out
    p._view=view
    for i,t in enumerate(bus['time']):
        frames={k:R.camera_frame(image_dir,exposures[k,bus[k][i]]) for k in ('head','wrist') if bus[k][i]>=0}
        got[0]=None; ph=p.phase
        cmd=p.update(MotorSample(t,*(bus[k][i] for k in ('position','velocity','gyro','acceleration'))),frames)
        assert np.max(np.abs(cmd-bus['command'][i]))<1e-7
        if ph in ('withdraw','verify_placement') and got[0] is not None and frames:
            out,around,prior,method=got[0]; tool=p.data.site_xpos[p.tool_id]
            if out is None: print(f'  {t:6.2f} {ph:16s} no pose from image')
            else:
                pos,rot=out; err=np.rad2deg(np.arccos(np.clip((np.trace(prior.T@rot)-1)/2,-1,1)))
                print(f'  {t:6.2f} {ph:16s} {method}: offset from expected mm {1000*(pos-around)} |{1000*np.linalg.norm(pos-around):.0f}| (limit 45) angle {err:.0f} deg (limit 20) hand distance {1000*np.linalg.norm(pos-tool):.0f} mm (min 130) samples {len(p.release_samples)}')
