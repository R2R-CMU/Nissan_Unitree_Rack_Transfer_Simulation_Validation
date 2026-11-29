"""Summarize the every-cell test after all thirty source trials have passed playback checks."""
import json
from pathlib import Path
from statistics import median

study = Path(__file__).resolve().parent
base = "http://100.122.29.80:8770"
families = {"back_door_finisher":"Back-door", "upper_hatch_finisher":"Upper hatch", "lh_upper_b_pillar":"B-pillar"}
names = {"rgbd":"Color + depth", "rgb":"Color only"}
read = lambda name: json.loads((study / name).read_text())


def timing(values):
    return f"{median(values):.2f} s (range {min(values):.2f}–{max(values):.2f})" if values else "—"


def trial_link(arm):
    short = "Placed" if arm["success"] else arm["stop"].replace("_", " ").capitalize()
    if arm["drop"]:
        short += " · dropped"
    return f"[{short} · {arm['elapsed_s']:.2f} s]({base}{arm['recording_url']})"


def report():
    raw = read("results.json")
    pairs = raw["pairs"]
    assert raw["fully_verified_pairs"] == len(pairs) == 15
    assert set(p["destination"] for p in pairs) == set(p["source"] for p in pairs) == set(range(1,16))
    assert all(p["printed_fixed_tags"] == 49 and p["printed_part_tags"] == 0 for p in pairs)
    cf = read("control-replay-without-depth.json")
    assert len(cf) == len(pairs) and all(r["depth_images_loaded"]==0 for r in cf)
    states = read("D08-depth-at-release.json")["release_observations"]
    metrics = []
    for key,name in names.items():
        runs = [p[key] for p in pairs]
        done = [r for r in runs if r["success"]]
        failed = [r for r in runs if not r["success"]]
        metrics.append(f'| {name} | {len(done)}/15 | {sum(r["drop"] for r in runs)}/15 | '
                       f'{sum(r["help"] for r in runs)}/15 | {timing([r["cycle_s"] for r in done])} | '
                       f'{timing([r["elapsed_s"] for r in failed])} |')
    matched = [p for p in pairs if p["rgbd"]["success"] and p["rgb"]["success"]]
    lines = ["# Does the G1 need depth across the whole rack?", "",
        "The robot used the same head camera on every order. We turned off its depth channel and repeated the same 15 starting poses, one order for each destination. The camera, joint encoders, IMU, SONIC locomotion and right-hand code were identical. Every part started at its source. The two previously recorded color-only runs at S01 and S03 count once each.", "",
        "| Camera input | Placed unaided | Dropped | Needed help | Successful cycle time, median | Failed time to stop, median |",
        "|---|---:|---:|---:|---|---|", *metrics, ""]
    if matched:
        for p in matched:
            lines.append(f"Both setups placed S{p['source']:02d} → D{p['destination']:02d}. The cycle took {p['rgbd']['cycle_s']:.2f} s with depth and {p['rgb']['cycle_s']:.2f} s with color alone.")
    else:
        lines.append("The setups shared no successful starts, so this block provides no paired comparison of successful cycle time.")
    lines += ["", "## What changed when depth was withheld?", "",
        f"On the original RGB-D sensor recordings, removing depth reproduced all decisions and motor targets through the end on {sum(r['first_difference'] is None for r in cf)}/15 starts. On D08 the first difference came at the release check. Both controllers issued identical joint commands and gains through the end of the original recording. Both controllers accepted {states['head-rgbd'][-1]['release_samples']} observations. With depth, successive position estimates moved at most {states['head-rgbd'][-1]['largest_step_over_last_three_mm']:.2f} mm over the last three samples, within the 6 mm stability limit. Color alone gave {states['head-rgb'][-1]['largest_step_over_last_three_mm']:.2f} mm and the controller kept checking. The recording ends there, so the replay cannot tell us how much longer it would have needed. [Same-camera replay](control-replay-without-depth.json) · [D08 release evidence](D08-depth-at-release.json)", "",
        "| Part family | Color + depth, placed / tried | Color only, placed / tried |", "|---|---:|---:|"]
    for family, name in families.items():
        rows = [p for p in pairs if p["family"]==family]
        assert len(rows)==5
        lines.append(f"| {name} | {sum(p['rgbd']['success'] for p in rows)}/5 | {sum(p['rgb']['success'] for p in rows)}/5 |")
    lines+=["","## How far each order got","",
            "| Camera input | Attempted insertion | Physically seated within tolerance | Seated and verified unaided | Top row placed unaided |",
            "|---|---:|---:|---:|---:|"]
    for key,name in names.items():
        lines.append(f"| {name} | {sum('insert' in p[key]['phases'] for p in pairs)}/15 | "
                     f"{sum(p[key]['physically_accepted'] for p in pairs)}/15 | "
                     f"{sum(p[key]['success'] for p in pairs)}/15 | {sum(p[key]['success'] for p in pairs if p['destination']<=5)}/5 |")
    lines += ["", "## All 15 starts", "", "Each time runs from the start of the order to placement or the stop. Open either result to watch the original head images or switch to one of the seven observer cameras.", "",
              "| Order | Part | Start | Color + depth | Color only |","|---|---|---:|---|---|"]
    for p in pairs:
        lines.append(f"| S{p['source']:02d} → D{p['destination']:02d} | {families[p['family']]} | {p['seed']} | {trial_link(p['rgbd'])} | {trial_link(p['rgb'])} |")
    lines += ["", "## Sensor and compute budget", "",
        "The layout used 22 AprilTag 36h11 signs on each rack, four on the floor, one on the wall and zero on the parts. The proxy parts carried four small colored pickup-face dots, face paint and three colored balls on raised stems. Nissan has supplied no exact factory part geometry or operator timing. The fixed poses cover one start per cell. Independently stepped physics can diverge even from the same starting state.", ""]
    for key, name in names.items():
        runs=[p[key] for p in pairs]
        delays=[r["hardware"]["policy_update_ms"]["p95"] for r in runs]
        assert all(sum(r["training"].values())==0 and r["motor_replay_ticks"]>0 and r["wrist_frames"]==0 for r in runs)
        lines.append(f"- {name}: {sum(r['head_rgb_frames'] for r in runs):,} color images, {sum(r['head_depth_frames'] for r in runs):,} depth images and {sum(r['motor_replay_ticks'] for r in runs):,} matched motor updates. The 95th-percentile policy update took {min(delays):.1f}–{max(delays):.1f} ms across runs. Median run speed was {median(r['real_time_factor'] for r in runs):.2f} simulated seconds per active wall second.")
    lines += ["", "The i9-14900K ran vision and the motor policy. The RTX 5090 ran MuJoCo Warp physics and rendered the cameras. No Jetson measurement was taken. New training episodes were zero for human video, teleoperation and simulation in both conditions. All 240 full-length recordings matched their expected source hashes and played through their final frames.", "",
              "[Protocol and exact seeds](protocol.json) · [Physical scores, verification and timings](results.json) · [Team station](http://100.122.29.80:8770/onboard?test=depth-all#rack-tests)"]
    (study / "README.md").write_text("\n".join(lines)+"\n")


if __name__ == "__main__":
    report()
