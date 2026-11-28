"""Identify real stocked workpieces and frame a continuous rack order."""

import re
from dataclasses import dataclass

import numpy as np


def arm_body_contacts(model):
    """Check whether simulated wrist and torso geometries can contact each other."""

    def masks(name):
        b = model.body(name).id
        return [
            (int(model.geom_contype[i]), int(model.geom_conaffinity[i]))
            for i in range(
                model.body_geomadr[b], model.body_geomadr[b] + model.body_geomnum[b]
            )
            if model.geom_contype[i] or model.geom_conaffinity[i]
        ]

    trunk = masks("torso_link")
    return all(
        any(
            (ct1 & ca2) or (ct2 & ca1)
            for ct1, ca1 in masks(side + "_wrist_roll_link")
            for ct2, ca2 in trunk
        )
        for side in ("left", "right")
    )


def clearance_status(model, trace_dir):
    enabled = arm_body_contacts(model)
    audit = next(
        (
            p
            for p in (trace_dir / "self-clearance.json", trace_dir / "clearance.json")
            if p.is_file()
        ),
        None,
    )
    result = {"arm_torso_contact_masks_enabled": enabled, "sampled_check": None}
    if audit:
        import json
        from hashlib import sha256

        evidence = json.loads(audit.read_text())
        worst = min(
            evidence["pair_groups"],
            key=lambda k: evidence["pair_groups"][k]["minimum_signed_distance_m"],
        )
        result["sampled_check"] = {
            "file": audit.name,
            "sha256": sha256(audit.read_bytes()).hexdigest(),
            "worst_pair": worst,
            **evidence["pair_groups"][worst],
            "sample_count": evidence["sample_count"],
            "sample_period_s": evidence["sample_period_s"],
        }
    return result


@dataclass
class StockMoves:
    names: np.ndarray
    body_ids: np.ndarray
    order_index: np.ndarray
    source: np.ndarray
    target: np.ndarray
    aisle: tuple
    destination: tuple
    compact: bool

    @classmethod
    def from_trace(cls, model, data, trace):
        if "active_part" not in trace:
            return None
        names = np.asarray(trace["active_part"]).astype(str).ravel()
        order = np.asarray(trace["order_index"], dtype=int).ravel()
        source = np.asarray(trace["source_slot"], dtype=int).ravel()
        target = np.asarray(trace["target_slot"], dtype=int).ravel()
        expected = len(trace["time"])
        if any(len(field) != expected for field in (names, order, source, target)):
            raise ValueError(
                "Every frame of a stock transfer needs an active part and requested slots."
            )
        lookup = {name: model.body(name).id for name in set(names)}
        ids = np.asarray([lookup[name] for name in names])
        bays = {"source": [], "target": []}
        for g in range(model.ngeom):
            name = model.geom(g).name
            if "shelf" in name and not any(x in name for x in ["pad", "sensor"]):
                body_name = model.body(model.geom_bodyid[g]).name
                for kind, bounds in bays.items():
                    if kind in (name + " " + body_name):
                        radius = (
                            np.abs(data.geom_xmat[g].reshape(3, 3)[1])
                            @ model.geom_size[g]
                        )
                        bounds.extend(
                            (
                                data.geom_xpos[g, 1] - radius,
                                data.geom_xpos[g, 1] + radius,
                            )
                        )
        if not bays["source"] or not bays["target"]:
            raise ValueError("The batch cameras could not find the named MJCF shelves.")
        aisle = (
            min(bays["source"] + bays["target"]),
            max(bays["source"] + bays["target"]),
        )
        destination = (min(bays["target"]), max(bays["target"]))
        return cls(
            names,
            ids,
            order,
            source,
            target,
            aisle,
            destination,
            any(model.body(i).name == "target_cart" for i in range(model.nbody)),
        )

    def caption(self, i, orders):
        """Both slot arrays are zero-based in the simulator."""
        number = int(self.order_index[i] - self.order_index.min() + 1)
        tag = f"MOVE {number}   /   S{self.source[i] + 1} → D{self.target[i] + 1}"
        if 0 <= self.order_index[i] < len(orders):
            name = {
                "lh_upper_b_pillar": "LH upper B-pillar",
                "upper_hatch_finisher": "Upper hatch finisher",
                "back_door_finisher": "Back-door finisher",
            }.get(orders[self.order_index[i]]["family"])
            if name:
                tag += "   /   " + name
        return tag

    def move(self, i):
        return {
            "order_index": int(self.order_index[i]),
            "active_part": str(self.names[i]),
            "source_slot": int(self.source[i]),
            "target_slot": int(self.target[i]),
        }

    def camera(self, i, phase, times):
        # Each order opens with a view of the stocked layout. The arm and part
        # then remain visible at normal human viewing scale during manipulation.
        order = self.order_index[i]
        first = int(np.flatnonzero(self.order_index == order)[0])
        if times[i] - times[first] < (5.5 if self.compact and first == 0 else 2.4):
            return "inventory"
        if phase in {"dropped", "fall", "no_pinch", "timeout", "localization_lost"}:
            return "outcome"
        if re.search("finished|complete", phase):
            return "destination"
        if "walk_to_source" in phase:
            return "side"
        return "director"
