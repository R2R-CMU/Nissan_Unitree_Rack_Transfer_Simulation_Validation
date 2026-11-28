"""Repeat the two fixture audits for the optional 244 mm molded cover."""

import csv
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT.parent), str(ROOT / "evaluation")]

from evaluate import execute
from scenarios import Scenario, seed_for


def main():
    out = ROOT / "physics" / "verification" / "ribbed-cover-trials.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    columns = [
        "workcell",
        "source_slot",
        "target_slot",
        "seed",
        "status",
        "complete_clean_transfer",
        "placement_mm",
        "source_clearance_mm",
        "target_clearance_mm",
        "cycle_s",
        "assistance",
        "pre_release_panel_contacts",
        "fault",
    ]
    with out.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        for workcell in ("industrial", "open_tote"):
            for source in range(3):
                for target in range(3):
                    name = f"wide-cover-01/{workcell}/{source}/{target}"
                    case = Scenario(
                        name,
                        "auxiliary",
                        seed_for(name),
                        "ribbed_cover",
                        source,
                        target,
                    )
                    result = execute(case, 0.08, 60, workcell=workcell)
                    passage = result["passage"]
                    writer.writerow(
                        {
                            "workcell": workcell,
                            "source_slot": source,
                            "target_slot": target,
                            "seed": case.seed,
                            "status": result["status"],
                            "complete_clean_transfer": result["transfer_success"],
                            "placement_mm": round(result["final_error_mm"], 3),
                            "source_clearance_mm": passage[
                                "source_min_edge_clearance_mm"
                            ],
                            "target_clearance_mm": passage[
                                "target_min_edge_clearance_mm"
                            ],
                            "cycle_s": result["cycle_s"],
                            "assistance": result["operator_requested"],
                            "pre_release_panel_contacts": "|".join(
                                passage.get("panel_contacts_before_release", [])
                            ),
                            "fault": "|".join(
                                event["reason"]
                                for event in result["events"]
                                if event["type"] == "fault_detected"
                            ),
                        }
                    )
    print(out)


if __name__ == "__main__":
    main()
