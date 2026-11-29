from run_turn import cfg,candidate,original,runner,study
case=cfg['cases'][1]
archived=runner.run_folder('stock-tags94-ba',case)
for label,tree in (('control',original),('candidate',candidate)):
    out=study/f'restore-s07-{label}.json'
    if not out.exists():runner.reserved(tree,study/'restore_turn.py',archived,out)
