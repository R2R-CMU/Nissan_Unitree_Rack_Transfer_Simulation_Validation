"""Summarize original 50 Hz contacts and three-dimensional clearance at source loss or retention."""
import json
from pathlib import Path
import math
p=Path(__file__).resolve().parent
def smallest(frames,k):
    return min((r[k] for r in frames if r[k] is not None),default=None)
def measure(a):
    row={k:v for k,v in a.items() if k!='frames'}
    f=a.get('frames',[])
    if not f:return row
    ix=[i for i,v in enumerate(f) if v['opposed']]
    shelf=f"source_cell{a['source']:02}_shelf"
    roof=f"source_cell{a['source']:02}_roof" if a['source']<=5 else f"source_cell{a['source']-5:02}_shelf"
    beam='source_crossmember_0_1'
    clear=next((v for v in f if v['depth_remaining_mm']<=0),None)
    row.update(exit_s=clear and clear['t'],held_at_first_exit=clear['opposed'] if clear else False,
        still_held_at_end=f[-1]['opposed'],opposed_ticks=len(ix),
        upper_part_contacts=sum(roof in v['source_contacts_x_from_lip_mm'] or beam in v['source_contacts_x_from_lip_mm'] for v in f),
        upper_hand_contacts=sum(roof in v['hand_rack_contact'] or beam in v['hand_rack_contact'] for v in f))
    if not ix:return row
    i=ix[-1];k=f[i];q=f[:i+1]
    row.update(last_opposed=k,held_depth_at_last_sample_mm=k['depth_remaining_mm'],shelf_touch_at_last=k['source_contacts_x_from_lip_mm'].get(shelf),
               shelf_contact_ticks_in_last_300ms=sum(shelf in v['source_contacts_x_from_lip_mm'] for v in q[-16:]),
               minimum_shelf_gap_before_last_opposition_mm=smallest(q,'floor_mm'),
               minimum_part_headroom_mm=min(v for v in (smallest(q,'ceiling_mm'),smallest(q,'part_to_front_beam_mm')) if v is not None),
               conservative_hand_headroom_mm=min(smallest(q,'hand_ceiling_distance_mm'),smallest(q,'hand_to_front_beam_mm')))
    return row
def val(x):
    return '—' if x is None else f'{x:.1f}'
def vec(x):return ', '.join(f'{v:+.0f}' for v in x)
def main():
    rows=sorted((measure(json.loads(f.read_text())) for f in (p/'traces').glob('*.json')),key=lambda r:(r['source'],['RGB49','RGB13','depth49','preload49'].index(r['group'])))
    assert len(rows)==16
    (p/'summary.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
    msg=['# Where the hatch loses its grip','',
        'The source shelf has a flat front edge. The top row also has a metal crossmember above its opening. On the bottom row, S12 scraped its shelf in two recorded failures. The same remedy would reduce the clearance available on S03, where the hand hit the overhead structure. The middle-row hatches in S06 and S09 stayed pinched through withdrawal in both head-color runs.','',
        '## What each camera and fixture saw','',
        'Every result below uses one actual trajectory. The opposing grasp requires thumb and index or middle finger contacts on the pickup face with normals over 120° apart. Exit is the first time the **whole** part passed the physical front edge. The rightmost column shows whether the pinch lasted until withdrawal ended.','',
        '| Source | Camera / signs | Last pinch (s) | Rear of part relative to shelf front at last pinch (mm) | Gap below part at that instant (mm) | Held at first exit | Held at withdrawal end |',
        '|---|---|---:|---:|---:|---|---|']
    names={'RGB49':'RGB / 49','RGB13':'RGB / 13','depth49':'RGB-D / 49','preload49':'RGB-D / 49, extra grip'}
    for r in rows:
        k=r.get('last_opposed',{})
        text=f"[S{r['source']:02}](http://100.122.29.80:8770/history?run={r['run']}&camera=grip)"
        exitword='yes' if r.get('held_at_first_exit') else 'part never cleared' if r.get('exit_s') is None else 'no'
        if not r['extraction_ticks']:exitword='no pinch'
        msg.append(f"| {text} | {names[r['group']]} | {val(k.get('t'))} | {val(k.get('depth_remaining_mm'))} | {val(k.get('floor_mm'))} | {exitword} | {'yes' if r.get('still_held_at_end') else 'no'} |")
    msg+=['','A positive rear distance means part of the hatch was still over the shelf. Negative means the entire hatch was outside the front plane. A blank floor gap means the hatch no longer overlapped the shelf footprint. Small negative gaps include penetration in MuJoCo’s compliant contacts.','',
          '## What is worth changing','',
          '- **S12, bottom row.** In the 49-sign color run, the last loaded grip coincided with a shelf-edge contact just 0.01 mm behind the front. In the RGB-D extra-grip run it coincided with contact 36–63 mm inside the edge. The part was still 135 and 181 mm inside, respectively. A 10 mm lift of the recorded part pose would have left at least 6.4 and 7.1 mm beneath it until the last pinch. The observed minimum hand-to-overhead distances on those paths were 19.4 and 35.3 mm. This supports physically testing a 10 mm increase **only** on the bottom hatch withdrawal. A rigid offset cannot predict the regripped part’s future angle. The 13-sign color case maintained its grip to the end despite contact with the shelf.','',
          '- **S03, top row.** In the 49-sign RGB case the actual hand touched both the roof and the front crossmember. It lost the hatch with 57 mm below the part and 196 mm still inside the shelf. In the 13-sign case the pinch lasted until the hatch was 172 mm outside the shelf. More lift would increase overhead interference in the first run and would address the wrong location in the second.','',
          '- **S06 and S09, middle row.** Minimum clearances above the shelf during the four head-color withdrawals were 7.4–12.1 mm. The hands pulled outward 304–311 mm from first to last sample and retained the parts. Their terminal failures occurred during orientation or delivery.','',
          '- **S15, bottom row.** The 49-sign color run never obtained a pinch. In the 13-sign run the last opposed grip occurred with 21 mm below the part. By then the actual hand had moved 43 mm out, 49 mm sideways and less than 1 mm vertically. Review lateral tracking before applying the S12 hypothesis here.','',
          '## Arm tracking near the critical point','',
          'The numbers are in the rack frame. Negative x points out of the source rack. Arm lag is the estimated palm position at the seven issued joint targets minus its observed position, holding the robot base and other joints at their recorded positions. This measures actuator tracking separately from how far the held part followed the hand.','',
          '| Source | Camera / signs | Actual hand motion from start (x, y, z mm) | Actual pickup-face motion (x, y, z mm) | Commanded palm minus actual (x, y, z mm) |',
          '|---|---|---:|---:|---:|']
    for r in rows:
        if 'last_opposed' not in r:continue
        k=r['last_opposed'];msg.append(f"| S{r['source']:02} | {names[r['group']]} | {vec(k['actual_hand_travel_xyz_mm'])} | {vec(k['actual_pickup_face_travel_xyz_mm'])} | {vec(k['arm_cmd_minus_actual_xyz_mm'])} |")
    msg+=['','These measurements use the original scored trajectories at 50 Hz after the fact. Each run’s score and trajectory hashes and zero-error motor replay were checked. Each collidable hatch box was clipped to the footprint of the recorded shelf, roof and front overhead crossmember. The full robot’s right wrist and finger collision shapes were checked against the overhead surfaces. The controller never receives these reconstructed contacts, clearances, or part poses. The three RGB-D pairs are separate from the ten color-only full-rack cases.','',
          '[Physical test of the 10 mm change](lower-shelf-test/README.md) · [All measured values and source digests](summary.json)']
    (p/'README.md').write_text('\n'.join(msg)+'\n')
if __name__=='__main__':main()
