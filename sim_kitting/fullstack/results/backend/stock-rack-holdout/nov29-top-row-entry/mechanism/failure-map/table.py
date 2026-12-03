import json,collections,sys
R='/home/r2r/.local/share/reel-to-real/latency-g7xzu7oS/sim_kitting/fullstack/results/onboard/'
rows=json.load(open('all.json'))
_sc={}
for _r in rows:
    if _r['run'] not in _sc: _sc[_r['run']]=json.load(open(R+_r['run']+'/onboard-score.json'))['by_order']
    _r['released']=_sc[_r['run']][_r['n']].get('physically_released')
SRC={'reach','close','lift','extract','retry_backout','retry_open','reach_pre','localize','enter','walk_to_source'}
CAR={'inspect_load','carry','orient_payload','hold_for_localization'}
DST={'preinsert','insert','lower','open','withdraw','verify_placement'}
# phase just before the abandon, from slip.py logic is not stored; approximate with stop reason
ABSRC={'lift_unverified_by_camera','no_pinch','source_observation_missing','camera_timeout_source_observation_missing'}
ABCAR={'load_observation_missing','camera_timeout_load_observation_missing','orientation_not_reached','orientation_unobserved','head_localization_lost'}
ABDST={'insert_not_completed','release_position_not_reached','placement_unverified_by_camera','placement_unverified'}
def cat(r):
    if not r['attempted']: return 'not_attempted'
    if r['accepted'] and not r['help']: return 'unaided'
    if r['accepted']: return 'seated_flagged'
    s=r['stop']; lp=r['lost_phase']; fin=r['final']
    if not r['released'] and r['ever_held'] and not fin.startswith('source') and fin!='floor':
        return 'gave_up_at_source' if s in ABSRC else ('gave_up_in_carry' if s in ABCAR else 'gave_up_at_destination')  # still in the hand when the order ended
    if r['pocket']: return 'in_pocket_out_of_tol'
    if s in ('source_observation_missing','camera_timeout_source_observation_missing','sensor_execution_timeout') and not r['ever_held']: return 'not_reached'
    if not r['ever_held']: return 'pick_failed'
    if s=='no_pinch' or (lp in ('close','retry_backout','retry_open') and fin.startswith('source')): return 'pick_failed'
    if lp in ('abandon_part','return_to_aisle','orientation_not_reached','release_position_not_reached'):
        return 'gave_up_at_source' if s in ABSRC else ('gave_up_in_carry' if s in ABCAR else 'gave_up_at_destination')
    if not (r['drop'] or fin=='floor'):
        return 'gave_up_at_source' if s in ABSRC else ('gave_up_in_carry' if s in ABCAR else 'gave_up_at_destination')
    if lp in SRC: return 'slipped_at_source'
    if lp in CAR: return 'dropped_in_carry'
    if lp in DST: return 'fell_at_destination'
    return 'other:'+str(lp)
COLS=['unaided','seated_flagged','in_pocket_out_of_tol','fell_at_destination','gave_up_at_destination','dropped_in_carry','gave_up_in_carry','slipped_at_source','gave_up_at_source','pick_failed','not_reached','not_attempted']
SHORT=['ok','flag','mis','fellD','quitD','dropC','quitC','slipS','quitS','pickX','nreach','na']
def coh(r): return r['run'].split('-')[1]+'-'+r['run'].split('-')[2]
groups=collections.defaultdict(list)
for r in rows: groups[coh(r)].append(r)
FAM={'back_door_finisher':'door','lh_upper_b_pillar':'pillar','upper_hatch_finisher':'hatch'}
def where(s): r,c=divmod(s-1,5); return '%s c%d'%(('top','mid','bot')[r],c+1)
for g in sys.argv[1:]:
    rs=[r for k in g.split('+') for r in groups[k]]
    runs=len(set(r['run'] for r in rs))
    print('\n=== %s: %d orders, %d parts'%(g,runs,len(rs)))
    print('%-3s %-6s %-14s %-14s'%('#','family','from','to')+' '.join('%5s'%s for s in SHORT)+'  unaided/attempted')
    tot=collections.Counter()
    for n in range(15):
        pr=[r for r in rs if r['n']==n]; c=collections.Counter(cat(r) for r in pr); tot+=c
        r0=pr[0]
        print('%-3d %-6s S%02d %-10s D%02d %-10s'%(n+1,FAM[r0['family']],r0['source'],where(r0['source']),r0['destination'],where(r0['destination']))+' '.join('%5s'%(c[k] or '.') for k in COLS)+'  %3.0f%%'%(100*c['unaided']/max(1,len(pr)-c['not_attempted'])))
    print('%-38s'%'total'+' '.join('%5d'%tot[k] for k in COLS)+'  %3.0f%%'%(100*tot['unaided']/(len(rs)-tot['not_attempted'])))
    others=[k for k in tot if k not in COLS]
    if others: print('uncategorised',others)
