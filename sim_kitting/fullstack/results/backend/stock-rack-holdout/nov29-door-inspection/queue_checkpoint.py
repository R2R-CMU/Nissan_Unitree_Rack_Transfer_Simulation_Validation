from experiment import runner, study, candidate, cfg
for name,tree in ((cfg['control'],runner.original),(cfg['candidate'],candidate)):
    receipt = study/('checkpoint-'+name+'.json')
    if not receipt.is_file():
        runner.reserved(tree, study/'checkpoint.py', receipt)
