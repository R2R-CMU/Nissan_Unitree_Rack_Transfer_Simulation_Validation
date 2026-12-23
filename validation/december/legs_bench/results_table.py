"""Summary table of the legs-bench cases: one line per case, read from the npz and log files listed in cases.tsv.
Usage: results_table.py CASES_TSV STORES_JSON OUT_CSV
STORES_JSON maps each store key used in cases.tsv to a local folder (the folders stay on the workstation; the file is not committed).
A file that does not exist yet is written as 'missing'. Release rows also get the distances of release_distance.py (needs TRIM_ROOT). Only numbers and the PASS line of each log are read; no trajectories are written."""
import csv, json, os, re, sys
import numpy as np

COLS = ['case', 'type', 'status', 'rot_max_deg', 'pos_max_mm', 'pressure_min_L_mm', 'pressure_min_R_mm', 'feet_move_max_mm',
        'load_min_N', 'slip_max_mm', 'slip_before_open_mm', 'slip_end_mm', 'arm_err_max_mrad', 'robot_rack_max_N', 'part_rack_max_N',
        'other_contacts_max', 'part_end_x', 'part_end_y', 'part_end_z', 'log_verdict',
        'part_shelf_at_detection_mm', 'part_shelf_at_opening_mm', 'part_divider_min_before_opening_mm', 'first_part_rack_contact_s', 'first_part_rack_force_N']


ROOT = os.environ.get('TRIM_ROOT', '')                                    # workcell folder for the release distances


def summarise(case, npz_path, log_path, kind=''):
    row = dict.fromkeys(COLS, '')
    row['case'] = case
    row['type'] = kind
    if not os.path.exists(npz_path):
        row['status'] = 'missing'
        return row
    z = np.load(npz_path, allow_pickle=True)
    row['status'] = 'read'
    row['rot_max_deg'] = round(float(np.linalg.norm(z['att_err_deg'], axis=1).max()), 4)
    row['pos_max_mm'] = round(float(np.linalg.norm(z['pel_err_mm'], axis=1).max()), 4)
    edge = z['edge_mm'].min(0)
    row['pressure_min_L_mm'], row['pressure_min_R_mm'] = round(float(edge[0]), 2), round(float(edge[1]), 2)
    row['feet_move_max_mm'] = round(float(z['foot_move_mm'].max()), 3)
    row['load_min_N'] = round(float(z['fz'].min()), 1)
    row['slip_max_mm'] = round(float(z['slip_mm'].max()), 4)
    if 't_open' in z.files:      # release runs: slip before the opening, the hand's withdrawal afterwards is not part slip
        pre = z['t'] < float(z['t_open'])
        row['slip_before_open_mm'] = round(float(z['slip_mm'][pre].max()), 4) if pre.any() else 'no rows before opening'
    row['slip_end_mm'] = round(float(z['slip_mm'][-1]), 4)
    row['arm_err_max_mrad'] = round(float(np.abs(z['arm_err_mrad']).max()), 4)
    row['robot_rack_max_N'] = round(float(z['robot_rack_N'].max()), 3)
    row['part_rack_max_N'] = round(float(z['part_rack_N'].max()), 3)
    row['other_contacts_max'] = int(z['other_contacts'].max())
    pe = z['part_pos'][-1]
    row['part_end_x'], row['part_end_y'], row['part_end_z'] = [round(float(v), 4) for v in pe]
    if kind.startswith('release') and ROOT:                                  # release runs: distances (release_distance.py)
        from release_distance import release_distances
        dd = release_distances(ROOT, npz_path)
        row['part_shelf_at_detection_mm'], row['part_shelf_at_opening_mm'] = dd.get('part_shelf_at_detection_mm', ''), dd.get('part_shelf_at_opening_mm', '')
        row['part_divider_min_before_opening_mm'] = dd.get('part_divider_min_before_opening_mm', '')
        row['first_part_rack_contact_s'] = dd.get('first_part_rack_contact_s') if dd.get('first_part_rack_contact_s') is not None else 'none'
        row['first_part_rack_force_N'] = dd.get('first_part_rack_force_N', '')
    if os.path.exists(log_path):
        text = open(log_path, errors='replace').read()
        m = re.findall(r'^(PASS|NOT PASSED)\b', text, flags=re.M)
        row['log_verdict'] = m[-1] if m else 'no verdict line'
    else:
        row['log_verdict'] = 'no log'
    return row


if __name__ == '__main__':
    cases_tsv, stores_json, out_csv = sys.argv[1:4]
    stores = json.load(open(stores_json))
    rows = []
    with open(cases_tsv) as f:
        for r in csv.DictReader(f, delimiter='\t'):
            base = stores.get(r['store']) if r['store'] else None
            kind = r.get('type', '')
            if base is None:
                rows.append(dict.fromkeys(COLS, '') | {'case': r['case'], 'status': 'store not set'})
                continue
            npz = os.path.join(base, r['file'])
            rows.append(summarise(r['case'], npz, npz[:-4] + '.log', kind))
    with open(out_csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=COLS, lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    print('wrote', out_csv, len(rows), 'rows')
