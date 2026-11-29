from run import cfg,study,tree,folder,w
for case in cfg['cases']:
    for arm in ('control','reduced'):
        target=folder(arm,case);out=study/(target.name+'-release-check.json')
        if not out.is_file() and (target/'sensor-replay.json').is_file():
            w.run(tree(arm),study/'release_check.py',target,out)
