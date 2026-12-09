"""Collect results/gpu_*.json, results/cpu_*.json, hulls_stats.json and variants.json into RESULTS.md tables."""
import json, os
HERE = os.path.dirname(os.path.abspath(__file__))
R = lambda p: json.load(open(os.path.join(HERE, p)))
variants = R('variants.json')
hs = R('hulls_stats.json')
order = ['ctrl_box', 'pocket_h8', 'pocket_h16', 'pocket_h32', 'drop_h8', 'drop_h16', 'drop_h32',
         'floor_h8', 'floor_h16', 'floor_h32']
meta = {v['variant']: v for v in variants['variants']}
ctrl_sps = R('results/gpu_ctrl_box.json')['steps_per_s_median']
lines = []
lines.append('| variant | hulls (pieces / verts total / max per hull) | scale, mass | put_model | rest drift from start (mm / deg) | drift last 1 s (mm / deg) | end lin / ang vel max | time to rest (s) | lowest point vs surface (mm) | part contacts max / last 0.5 s | peak total contacts (nconmax 720) | peak nefc (njmax 1920) | GPU steps/s median (runs) | GPU vs control | CPU steps/s (noisy) | notes |')
lines.append('|' + '---|' * 16)
for v in order:
    g = R(f'results/gpu_{v}.json'); c = R(f'results/cpu_{v}.json')
    mv = meta[v]
    if v == 'ctrl_box':
        hulls = '0 (box geoms)'
        sc = '1.0 (box), 0.094 kg'
        low = 'n/a (box)'
        surf = 'shelf'
        note = 'recorded scene, part_08 as recorded (mass 0.094 kg)'
    else:
        hulls = f"{mv['hulls']} / {mv['verts_total']} / {mv['verts_max_per_hull']}"
        sc = f"{mv['scale']}, 0.3 kg"
        if v.startswith('floor'):
            low = f"{round(g['part_lowest_z_end_m'] * 1000, 2)} (floor z=0)"
        else:
            low = f"{round(g['part_lowest_vertex_minus_shelf_top_mm'], 2)} (shelf top 873 mm)"
        note = {'pocket': 'rests in source_cell08', 'drop': 'raised 20 mm, dropped onto shelf', 'floor': 'plain floor, full scale, rack present'}[v.split('_')[0]]
    if v.startswith('floor') or v.startswith('pocket') or v.startswith('drop'):
        pass
    sps = g['steps_per_s_median']
    runs = '/'.join(str(x) for x in g['steps_per_s_runs'])
    rel = f"{round(100 * sps / ctrl_sps - 100, 1)}%" if v != 'ctrl_box' else '0%'
    row = [v, hulls, sc, g['put_model'],
           f"{g['drift_at_end_from_start_mm']} / {g['rot_at_end_from_start_deg']}",
           f"{g['drift_last_1s_mm']} / {g['rot_last_1s_deg']}",
           f"{g['end_lin_vel_max_mps']} / {g['end_ang_vel_max_radps']}",
           f"{g['time_to_rest_s']}", low,
           f"{g['part_contacts_max']} / {g['part_contacts_last_0p5s'][0]}-{g['part_contacts_last_0p5s'][1]}",
           f"{g['max_total_contacts']}", f"{g['max_nefc']}",
           f"{sps} ({runs})", rel, f"{c['cpu_steps_per_s']}", note]
    lines.append('| ' + ' | '.join(str(x) for x in row) + ' |')
out = '\n'.join(lines)
hl = ['| coacd request | pieces | total verts | max verts/hull | hull volume sum (cm3) | collider outside visual (cm3) | visual not covered (cm3) |', '|---|---|---|---|---|---|---|']
for n, s in hs['runs'].items():
    hl.append(f"| {n} | {s['pieces']} | {s['total_hull_verts']} | {s['max_verts_per_hull']} | {s['sum_hull_volume_cm3']} | {s['collider_outside_visual_cm3']} | {s['visual_not_covered_cm3']} |")
print(out)
print()
print('\n'.join(hl))
print(json.dumps(variants['pocket'], indent=0))
