import json
from choose_signs import frames
from trial import spec,study
out={str(seed):frames(spec["candidate"],seed) for seed in spec["seeds"]}
(study/"swapped-raw-pixels.json").write_text(json.dumps(out,indent=2)+"\n")
