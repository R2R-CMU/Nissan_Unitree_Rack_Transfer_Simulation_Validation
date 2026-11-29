from experiment import runner, study
from depth_checkpoint import name, tree
receipt=study/('checkpoint-scored-'+name+'.json')
if not receipt.is_file():
    runner.reserved(tree,study/'checkpoint.py',receipt)
