"""Run the two predeclared depth-routed trials on slot 1 after its release."""
from experiment import cfg, runner, study
from depth_checkpoint import tree, name

runner.run(tree,'-c',"from sim_kitting.fullstack.onboard_campaign import frozen_revision;from sim_kitting.fullstack.onboard_trials import HERE,fingerprints;import json;a=json.loads((HERE/'results/onboard-audit.json').read_text());assert a['passed'] and a['source_hashes']==fingerprints();frozen_revision(HERE/'results/onboard',"+repr(name)+")")
for case in cfg['cases']:
    folder=runner.run_folder(name,case)
    if not (folder/'onboard-score.json').is_file():
        if folder.exists() and any(folder.iterdir()):
            raise RuntimeError(f'Unfinished attempt preserved at {folder}')
        runner.reserved(tree,'-m','sim_kitting.fullstack.onboard_trials',folder,'--profile','head-rgbd',
                        '--source',case['source'],'--seed',case['seed'],'--cohort',name)
    if not (folder/'sensor-replay.json').is_file():
        runner.run(tree,'-m','sim_kitting.fullstack.onboard_replay',folder)
for case in cfg['cases']:
    folder=runner.run_folder(name,case)
    runner.reserved(runner.live,study.parent/'nov29-all-cell-tag-comparison/view.py',folder,study/(folder.name+'-views.json'))
runner.run(tree,study/'report.py','--depth')
