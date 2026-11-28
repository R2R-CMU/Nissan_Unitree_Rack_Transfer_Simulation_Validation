from pathlib import Path
import numpy as np, json, time
from sim_kitting.fullstack.compact_trials import GuidedPocketTrial
from sim_kitting.fullstack.interactive_budget import live_orders_active
from sim_kitting.fullstack.sonic_transfer import AisleSonic
from sim_kitting.fullstack import sonic

job = GuidedPocketTrial(
    orders=[(8, 8)],
    count=1,
    seed=0,
    units_per_family=5,
    grasp_feedback=True,
    seat_feedback=True,
    fixture_set="pilot",
    nose_pocket=True,
)
tr = AisleSonic(job, sonic.HERE / ".sonic-models")
records = {}
samples = {}


def record(label, inputs):
    row = {k: np.asarray(v).copy() for k, v in inputs.items()}
    for k, v in row.items():
        records.setdefault(f"{label}__{k}", []).append(v)
    samples.setdefault(label, []).append(
        dict(time=round(job.data.time, 3), phase=job.phase)
    )


class CaptureORT:
    def __init__(self, model, label, period):
        self.model, self.label, self.period, self.i = model, label, period, 0

    def run(self, output, inputs):
        if self.i % self.period == 0:
            record(self.label, inputs)
        self.i += 1
        return self.model.run(output, inputs)


tr.planner = CaptureORT(tr.planner, "planner", 1)
tr.tracker.networks = [
    CaptureORT(net, k, 4) for net, k in zip(tr.tracker.networks, ["encoder", "decoder"])
]
walk = job.walk


def capture_walk(obs):
    if job.cycles % 15 == 0:
        record(
            "unitree",
            {
                "obs": obs[None, :],
                "hidden": walk.hidden[None, :],
                "cell": walk.cell[None, :],
            },
        )
    return walk(obs)


job.walk = capture_walk
while not job.final_evaluated and job.data.time < 31:
    if job.cycles % 12 == 0:
        while live_orders_active():
            time.sleep(0.3)
    job.step()
job.nav.close()
np.savez_compressed(
    "captured-inference-inputs.npz", **{k: np.stack(a) for k, a in records.items()}
)
Path("capture.json").write_text(
    json.dumps(
        {
            "simulation": "Native MuJoCo sample collection only; S09 to D09 pilot job with the production AisleSonic/Unitree control stack; no learned inference calibration timings collected during this run. Images, MuJoCo, navigation, preprocessing, network loading and kinematics are excluded from the standalone timings.",
            "samples": samples,
        },
        indent=2,
    )
    + "\n"
)
print({k: len(v) for k, v in samples.items()})
