from pathlib import Path
import json,sys,shutil,tempfile,hashlib
study=Path(__file__).resolve().parent
stock=study.parents[2]; sys.path.insert(0,str(stock/'nov29-no-part-tags'))
import trial
plan=json.loads((study/'protocol.json').read_text())
older=trial.deployments/('onboard-frozen-'+plan['baseline'])
new=trial.deployments/('onboard-frozen-'+plan['candidate'])
guard=(study.parent/'release/support_watch.py').read_text().replace('def attach(policy):','def enable_verified_support(policy):')
inspect=(study.parent/'release/inspection/routed/inspect_pose.py').read_text().replace('def attach(p, active, *, observe_only=False):','def enable_postsettle_confirmation(p):').replace('        start[\'hand\']=',"        window.clear()\n        start['hand']=")
# Only the stationary, positive physical branch transfers to this order.
inspect=inspect.replace("if active and p.stage_age<=1.:","if False and p.stage_age<=1.:").replace(" and not observe_only","").replace("p.phase='seated_hatch_verified';p.status='complete'","p.events.append(dict(event='requested_serial_confirmed_seated', t=float(p.clock), order=int(p.order_index), evidence=notes[-3:]))\n                p._accept_release()").replace(" and active and p.stage_age>=1.:"," and False and p.stage_age>=1.:")
# Remove the two motion blocks entirely; this implementation sends no camera aiming command.
inspect=inspect.replace("""        if False and p.stage_age<=1.:
            goal=start['hand']+smooth(min(1.,p.stage_age/.85))*np.array([-.105,0.,.012])
            p.targetq[p.arm_a]=p._ik(p._in_native(goal), start['R'], p.targetq[p.arm_a])
""","")
inspect=inspect[:inspect.index("        if p.phase=='inspect_seated_hatch' and False")]+inspect[inspect.index("        return output", inspect.index("        if p.phase=='inspect_seated_hatch' and False")):]
inspect=inspect.replace("    axes=np.array([p.model.actuator(k).id for k in ('waist_yaw_joint','waist_pitch_joint')])\n    start={}; control={}; delivered={}","    delivered={}")
prev=inspect.index("        tcp=p.data.site('grasp_center')");end=inspect.index('\n\n    def run():',prev)
inspect=inspect[:prev]+"        window.clear()"+inspect[end:]
needle="    policy._run_task_policy = withdrawal.run\n    return withdrawal"
dest="    policy._run_task_policy = withdrawal.run\n    policy.hatch_receiver_evidence = enable_verified_support(policy)\n    policy.hatch_seat_evidence = enable_postsettle_confirmation(policy)\n    return withdrawal"
text=(older/'sim_kitting/fullstack/onboard_hatch_withdrawal.py').read_text()
assert text.count(needle)==1
final=text.replace(needle,dest)+'\n\n'+guard+'\n\n'+inspect
if not new.exists():
    with tempfile.TemporaryDirectory(dir=trial.deployments) as tmp:
        tree=Path(tmp)/'tree';shutil.copytree(older,tree,symlinks=True,ignore=shutil.ignore_patterns('__pycache__'))
        (tree/'sim_kitting/fullstack/onboard_hatch_withdrawal.py').write_text(final)
        (tree/'sim_kitting/fullstack/results/onboard-audit.json').unlink()
        tree.rename(new)
assert (new/'sim_kitting/fullstack/onboard_hatch_withdrawal.py').read_text()==final
(study/'frozen-program-sha256.txt').write_text(hashlib.sha256(final.encode()).hexdigest()+'  onboard_hatch_withdrawal.py\n')
from difflib import unified_diff
(study/'candidate.diff').write_text(''.join(unified_diff(text.splitlines(True),final.splitlines(True),fromfile=plan['baseline']+'/onboard_hatch_withdrawal.py',tofile=plan['candidate']+'/onboard_hatch_withdrawal.py')))
before=study/'matched-input.json'
if not before.exists():
    trial.run(new,stock/'nov29-hatch-approach/compare_replay.py',trial.runs/plan['baseline_run'],before)
result=json.loads(before.read_text())
assert result['first_difference']['source']==9 and result['first_difference']['phase_before']=='lower'
audit=new/'sim_kitting/fullstack/results/onboard-audit.json'
if not audit.exists():trial.reserved(new,'-m','sim_kitting.fullstack.onboard_qualification')
revision=("from sim_kitting.fullstack.onboard_trials import HERE,fingerprints; from sim_kitting.fullstack.onboard_campaign import frozen_revision; import json; "
          "a=json.loads((HERE/'results/onboard-audit.json').read_text()); assert a['passed'] and a['source_hashes']==fingerprints(); "
          f"frozen_revision(HERE/'results/onboard',{plan['candidate']!r})")
trial.run(new,'-c',revision)
folder=trial.runs/plan['run']
if not (folder/'onboard-score.json').is_file():
    if folder.exists() and any(folder.iterdir()):raise RuntimeError('Incomplete shipment retained at '+str(folder))
    trial.reserved(new,'-m','sim_kitting.fullstack.onboard_trials',folder,'--profile','head-rgbd','--cohort',plan['candidate'],'--seed',plan['seed'])
if not (folder/'sensor-replay.json').exists():
    trial.run(new,'-m','sim_kitting.fullstack.onboard_replay',folder)
trial.run(new,study.parents[1]/'grasp.py',folder,study/'physical-grasp.json')
receipt=study/(plan['run']+'-views.json')
if not receipt.exists():
    trial.reserved(trial.live,stock/'nov29-all-cell-tag-comparison/view.py',folder,receipt)
