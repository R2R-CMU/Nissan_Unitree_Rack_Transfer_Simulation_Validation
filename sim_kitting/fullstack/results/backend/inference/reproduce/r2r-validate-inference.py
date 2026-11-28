"""Check the recorded tracker pairing and numerical predictions on each provider."""

from pathlib import Path
from collections import defaultdict
import argparse
import json
import numpy as np
import onnxruntime as ort

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--gpu", action="store_true")
args = parser.parse_args()
dataset = np.load("captured-inference-inputs.npz")
cache = Path("sim_kitting/fullstack/.sonic-models")
provider = "CUDAExecutionProvider" if args.gpu else "CPUExecutionProvider"
opts = ort.SessionOptions()
opts.intra_op_num_threads = 2
opts.inter_op_num_threads = 1
opts.log_severity_level = 3
providers = (
    [(provider, {"device_id": 0, "use_tf32": "0"}), "CPUExecutionProvider"]
    if args.gpu
    else [provider]
)
reference_path = Path("cpu-return-values.npz")
reference = np.load(reference_path) if args.gpu else None
values = {}
summary = {}
for label, filename in [
    ("encoder", "model_encoder.onnx"),
    ("decoder", "model_decoder.onnx"),
    ("planner", "planner_sonic.onnx"),
]:
    model = ort.InferenceSession(str(cache / filename), opts, providers=providers)
    assert provider in model.get_providers()
    keys = [entry.name for entry in model.get_inputs()]
    n = len(dataset[f"{label}__{keys[0]}"])
    stats = defaultdict(list)
    for i in range(n if label != "planner" else min(n, 3)):
        feeds = {key: dataset[f"{label}__{key}"][i] for key in keys}
        got = model.run(None, feeds)
        for k, val in zip((o.name for o in model.get_outputs()), got):
            key = f"{label}_{i}_{k}"
            assert np.all(np.isfinite(val))
            if args.gpu:
                other = reference[key]
                item = {"shape_equal": list(other.shape) == list(val.shape)}
                if item["shape_equal"]:
                    item["max_abs"] = float(
                        np.max(
                            np.abs(other.astype(np.float64) - val.astype(np.float64))
                        )
                    )
                stats[k].append(item)
            else:
                values[key] = val
        if label == "encoder":
            prefix = dataset["decoder__obs_dict"][i, :, : got[0].size]
            stats["recorded_decoder_prefix_max_abs"].append(
                float(np.max(np.abs(prefix - got[0])))
            )
    summary[label] = {
        k: (
            max(v)
            if k == "recorded_decoder_prefix_max_abs"
            else {
                "matching_output_shapes": sum(a["shape_equal"] for a in v),
                "n": len(v),
                "max_abs_if_same_shape": max(
                    (a["max_abs"] for a in v if a["shape_equal"]), default=None
                ),
            }
        )
        for k, v in stats.items()
    }
    del model
if not args.gpu:
    np.savez_compressed(reference_path, **values)
else:
    Path("output-comparison.json").write_text(
        json.dumps(
            {
                "reference": "ONNX Runtime 1.26.0 CPUExecutionProvider, actual host-returned output tensors on the same measurements",
                "candidate": provider,
                "notes": "Planner uses its graph-defined sampler. Cross-provider trajectory output can differ even with equal random seed. No closed-loop 5090 CUDA inference deployment is claimed.",
                "tests": summary,
            },
            indent=2,
        )
        + "\n"
    )
print(summary)
