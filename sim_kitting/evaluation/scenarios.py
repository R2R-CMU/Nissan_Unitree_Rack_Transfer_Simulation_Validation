"""Deterministic scenario selection independent of the robot policy."""

from dataclasses import dataclass
from hashlib import sha256
from itertools import product
from random import Random


PART_TYPES = ("air_duct", "a_pillar_trim", "sill_trim")
CHALLENGES = ("missed_grasp", "persistent_miss", "drop", "misplacement")


@dataclass(frozen=True)
class Scenario:
    case_id: str
    cohort: str
    seed: int
    part_type: str
    source_slot: int
    target_slot: int
    fault: str | None = None


def seed_for(label: str) -> int:
    return int.from_bytes(sha256(label.encode()).digest()[:4], "big")


def cases(suite: str = "release-01", repeats: int = 30) -> list[Scenario]:
    result = []
    pairs = tuple(product(range(3), repeat=2))
    for part in PART_TYPES:
        rng = Random(seed_for(f"{suite}/{part}/slots"))
        mapping = []
        while len(mapping) < repeats:
            block = list(pairs)
            rng.shuffle(block)
            mapping.extend(block)
        for number, (src, dst) in enumerate(mapping[:repeats], 1):
            case_id = f"{suite}/nominal/{part}/{number:02d}"
            result.append(Scenario(case_id, "nominal", seed_for(case_id), part, src, dst))
    for fault_idx, fault in enumerate(CHALLENGES):
        for j in range(5):
            case_id = f"{suite}/challenge/{fault}/{j + 1:02d}"
            part = PART_TYPES[(j + fault_idx) % len(PART_TYPES)]
            result.append(Scenario(case_id, "challenge", seed_for(case_id), part, (j + fault_idx) % 3,
                                   (2 * j + fault_idx) % 3, fault))
    return result
