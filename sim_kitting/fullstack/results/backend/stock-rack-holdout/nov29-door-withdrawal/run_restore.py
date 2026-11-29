from run import cfg,candidate,original,runner,study
for case in cfg['cases']:
    archived=runner.run_folder(cfg['reference'],case)
    for label,tree in (('control',original),('candidate',candidate)):
        out=study/f"restore-s{case['source']:02d}-{label}.json"
        if not out.exists():runner.reserved(tree,study/'restore.py',archived,out)
