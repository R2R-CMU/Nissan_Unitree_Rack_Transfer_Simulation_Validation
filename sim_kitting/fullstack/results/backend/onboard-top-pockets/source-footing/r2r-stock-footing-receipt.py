"""Score the submitted original-cart handoff experiments from recorded physics only."""
import json, sys
from pathlib import Path

import mujoco
import numpy as np

def inspect(folder):
    track = np.load(folder/'trajectory.npz')
    model = mujoco.MjModel.from_xml_path(str(folder/'scene.xml'))
    data = mujoco.MjData(model)
    part = model.body('part_03').id
    score = json.loads((folder/'onboard-score.json').read_text())
    phases = track['phase'].astype(str)
    time = track['time']
    entry = np.r_[0, 1 + np.flatnonzero(phases[1:] != phases[:-1])]
    seen = set()
    contacts_at_handoff=[]
    first_loss=None
    floor=None
    source_lip_t=None
    for i in range(len(time)):
        phase = phases[i]
        if phase not in ('close','lift','extract','inspect_load','carry','orient_payload'):
            continue
        data.qpos[:] = track['qpos'][i]
        mujoco.mj_forward(model,data)
        other = []
        for contact in data.contact[:data.ncon]:
            a,b=contact.geom
            if model.geom_bodyid[a]==part and contact.dist<=.0005:
                other.append(b)
            if model.geom_bodyid[b]==part and contact.dist<=.0005:
                other.append(a)
        digits = sorted({model.body(model.geom_bodyid[g]).name.split('_')[2] for g in other
                         if model.body(model.geom_bodyid[g]).name.startswith('right_hand_')})
        opposing = 'thumb' in digits and bool(set(digits)&{'index','middle'})
        if phase not in seen or (phase in ('carry','inspect_load') and i%10==0 and (time[i]-carry_t)<1.5):
            if phase in ('carry','inspect_load') and phase not in seen:
                carry_t = time[i]
            contacts_at_handoff.append(dict(time_s=round(float(time[i]),3),phase=phase,contact_digits=digits,
                center_to_palm_mm=round(float(1000*np.linalg.norm(data.xpos[part] - data.site('grasp_center').xpos)),1)))
        if phase in ('inspect_load','carry') and not opposing and first_loss is None:
            first_loss = round(float(time[i]),3)
        if any(model.geom(g).name=='floor' for g in other) and floor is None:
            floor=round(float(time[i]),3)
        seen.add(phase)
    prov=score['provenance']['vision']
    checks = folder/'sensor-replay.json'
    audit=json.loads(checks.read_text()) if checks.exists() else None
    return dict(recording=folder.name,
        accepted=score['accepted'],drops=score['drops'],help=score['operator_interventions'],cycle_s=score['sim_seconds'],
        hardware=score['hardware']['physics_device'],stop=score['stop'],result=score['by_order'][0],
        phases=[dict(t=round(float(time[i]),3),phase=str(phases[i])) for i in entry], measured_withdrawal=prov.get('source_withdrawal'),
        counterfactual_replay=audit,first_observed_loss_of_opposing_digits_after_withdrawal_s=first_loss,floor_contact_s=floor,
        physical_contacts_at_handoff=contacts_at_handoff)
if __name__=='__main__':
    j=inspect(Path(sys.argv[1]));Path(sys.argv[2]).write_text(json.dumps(j,indent=2)+'\n')
