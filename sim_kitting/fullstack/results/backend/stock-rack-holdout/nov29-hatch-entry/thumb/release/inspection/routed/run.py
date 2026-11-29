from pathlib import Path
import sys
d=Path(__file__).resolve().parent
sys.path.insert(0,str(d.parents[4]/'nov29-no-part-tags'))
import trial
tree=trial.deployments/'onboard-frozen-stock-hatch-thumb-bn';source=trial.runs/'stock-hatch-thumb-bn-3420235617-head-rgbd-shipment'
for branch in ('stationary','look_and_withdraw'):
    if not (d/branch/'result.json').exists():
        trial.reserved(tree,d/'checkpoint.py',branch,source)
