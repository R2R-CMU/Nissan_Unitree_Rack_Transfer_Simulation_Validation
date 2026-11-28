"""Warm single-request model latency on captured inputs. Each .run returns host outputs."""

from pathlib import Path
import argparse, collections, hashlib, json, os, subprocess, time, sys
import numpy as np, onnxruntime as ort

cli = argparse.ArgumentParser()
cli.add_argument("--gpu", action="store_true")
cli.add_argument("--out", required=True)
cli.add_argument("--tag", required=True)
a = cli.parse_args()
selected = "CUDAExecutionProvider" if a.gpu else "CPUExecutionProvider"
assert selected in ort.get_available_providers(), ort.get_available_providers()
data = np.load("captured-inference-inputs.npz")
baseline = Path("expected-unitree.npz")


def inputs(label):
    keys = [k.split("__", 1)[1] for k in data if k.startswith(label + "__")]
    return [
        {k: np.ascontiguousarray(data[f"{label}__{k}"][i]) for k in keys}
        for i in range(len(data[f"{label}__{keys[0]}"]))
    ]


def filehash(p):
    import hashlib

    h = hashlib.sha256()
    with p.open("rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def perf(fn, n, warmup):
    for i in range(warmup):
        fn(i)
    dt = []
    cpu = []
    for i in range(n):
        start = time.perf_counter_ns()
        c = time.process_time_ns()
        fn(i)
        cpu.append((time.process_time_ns() - c) / 1e6)
        dt.append((time.perf_counter_ns() - start) / 1e6)
    return dict(
        n=n,
        warmup=warmup,
        mean_ms=float(np.mean(dt)),
        p50_ms=float(np.percentile(dt, 50)),
        p95_ms=float(np.percentile(dt, 95)),
        p99_ms=float(np.percentile(dt, 99)),
        max_ms=float(max(dt)),
        process_cpu_ms_mean=float(np.mean(cpu)),
    )


def memory():
    with open("/proc/self/status") as f:
        rss = int(next(x for x in f if x.startswith("VmRSS:")).split()[1]) / 1024.0
    gpu = 0
    if a.gpu:
        lines = subprocess.check_output(
            [
                "nvidia-smi",
                "--query-compute-apps=pid,used_memory",
                "--format=csv,noheader,nounits",
            ],
            text=True,
        ).splitlines()
        for l in lines:
            ident, count = l.split(",")
            if int(ident) == os.getpid():
                gpu += int(count)
    return {"rss_mib": round(rss, 1), "gpu_process_mib": gpu}


def wait():
    # GPU benchmarks are lower priority than operator orders.
    from fcntl import flock, LOCK_EX, LOCK_NB, LOCK_UN

    if not a.gpu:
        return
    while True:
        active = False
        for mark in (Path.home() / ".cache/reel-to-real/interactive-orders").glob(
            "*.live"
        ):
            try:
                with mark.open() as f:
                    try:
                        flock(f, LOCK_EX | LOCK_NB)
                        flock(f, LOCK_UN)
                    except BlockingIOError:
                        active = True
            except FileNotFoundError:
                pass
        if not active:
            return
        time.sleep(0.2)


wait()
methods = {}
sessions = {}
values = {}
ort_done = []
mem = {"before_models": memory()}
models = {
    "unitree": Path("unitree_g1_walk.onnx"),
    "encoder": Path("sim_kitting/fullstack/.sonic-models/model_encoder.onnx"),
    "decoder": Path("sim_kitting/fullstack/.sonic-models/model_decoder.onnx"),
    "planner": Path("sim_kitting/fullstack/.sonic-models/planner_sonic.onnx"),
}
prof = Path("provider-profiles")
prof.mkdir(exist_ok=True)
cpu_name = next(
    s.split(":", 1)[1].strip()
    for s in open("/proc/cpuinfo")
    if s.startswith("model name")
)
shared = {
    "cpu": cpu_name,
    "device": "NVIDIA GeForce RTX 5090" if a.gpu else cpu_name,
    "provider": selected,
    "onnxruntime": ort.__version__,
    "input_bundle_sha256": filehash(Path("captured-inference-inputs.npz")),
    "expected_unitree_sha256": filehash(baseline),
    "notes": "Batch one; inputs and returned outputs in host memory, model loading excluded. No physics, image decoding, rendering or controller pre/postprocessing during measurement. Profiles reflect concurrent workstation usage; CPU and CUDA paths run separately. GPU with FP32 TF32 disabled; selected provider counts from ORT kernel profiling.",
}


def save():
    Path(a.out).write_text(
        json.dumps({**shared, "models": methods, "resident_memory": mem}, indent=2)
        + "\n"
    )


for label, path in models.items():
    wait()
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = (
        4 if label == "planner" else (1 if label == "unitree" else 2)
    )
    opts.inter_op_num_threads = 1
    opts.enable_profiling = True
    opts.profile_file_prefix = str(prof / (a.tag + "-" + label))
    opts.log_severity_level = 3
    providers = (
        [(selected, {"device_id": 0, "use_tf32": "0"}), "CPUExecutionProvider"]
        if a.gpu
        else [selected]
    )
    s = ort.InferenceSession(str(path), opts, providers=providers)
    assert selected in s.get_providers(), s.get_providers()
    sessions[label] = s
    xx = inputs(label)
    values[label] = xx
    out = s.run(None, xx[0])
    events = json.loads(Path(s.end_profiling()).read_text())
    placement = collections.Counter(
        e["args"]["provider"]
        for e in events
        if e.get("cat") == "Node" and e.get("args", {}).get("provider")
    )
    if a.gpu:
        assert placement["CUDAExecutionProvider"] > 0, (label, placement)
    timings = perf(
        lambda i: s.run(None, xx[i % len(xx)]),
        70 if label == "planner" else 350,
        8 if label == "planner" else 20,
    )
    methods[label] = dict(
        file=path.name,
        sha256=filehash(path),
        model_bytes=path.stat().st_size,
        representative_inputs=len(xx),
        input_shapes={k: list(v.shape) for k, v in xx[0].items()},
        threads=opts.intra_op_num_threads,
        profiled_node_executions=dict(placement),
        **timings,
    )
    if label == "unitree":
        matched = np.load(baseline)
        errs = [0.0, 0.0, 0.0]
        for i, x in enumerate(xx):
            for j, result in enumerate(s.run(None, x)):
                errs[j] = max(
                    errs[j],
                    float(
                        np.max(
                            np.abs(
                                result[0] - matched[["action", "hidden", "cell"][j]][i]
                            )
                        )
                    ),
                )
        methods[label]["max_abs_vs_live_numpy"] = dict(
            zip(["action", "hidden", "cell"], errs)
        )
        assert max(errs) < 0.0001, errs
    mem["after_" + label] = memory()
    save()
    print(label, timings["p50_ms"], timings["p95_ms"], flush=True)
# The SONIC tracker has two real calls. Populate the decoder token from this invocation's encoder.
xx, yy = values["encoder"], values["decoder"]
enc, dec = sessions["encoder"], sessions["decoder"]


def pair(i):
    x = xx[i % len(xx)]
    y = yy[i % len(yy)]
    token = enc.run(None, x)[0]
    joined = next(iter(y.values())).copy()
    joined[:, : token.size] = token.reshape(1, -1)
    return dec.run(None, {next(iter(y)): joined})


methods["tracker_encoder_decoder"] = {
    "representative_inputs": len(xx),
    "includes": "actual encoder → 64-token prefix copy → decoder, both host-returning calls",
    **perf(pair, 350, 20),
}
save()
print(
    "tracker_pair",
    methods["tracker_encoder_decoder"]["p50_ms"],
    methods["tracker_encoder_decoder"]["p95_ms"],
)
