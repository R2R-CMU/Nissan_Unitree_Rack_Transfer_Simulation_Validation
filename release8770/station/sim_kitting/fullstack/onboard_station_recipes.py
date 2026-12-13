"""The physical workcells an operator can repeat from a recorded experiment."""
from dataclasses import dataclass
from functools import lru_cache
from hashlib import sha256
import json


@dataclass(frozen=True)
class StationRecipe:
    label: str
    directory: str
    task_hash: str


RECIPES = {
    'flat-g': StationRecipe('Flat part labels', 'onboard-station-flat-g',
                            '882b2d60bc044ab45031eb0a17c123604a7e630a41ae8025ebf5d25a95dda4cd'),
    'receiver-l': StationRecipe('Shorter receiving guides', 'onboard-station-receiver-l',
                                '74f773d406ba265f0c2bef020039157909032f9bc9425397f944a29f51eb546b'),
    'door-m': StationRecipe('Back-door V-guides', 'onboard-station-door-m',
                            '10c3b7c8fc90a2c811a32836b6b8df4efc6e95643353785bd363c0eabcf69d35'),
    'common-u': StationRecipe('Full rack · three part families', 'onboard-station-common-u',
                              '7ab6edb6154ea6ff4681c738d03c772047d213170da5898b04fbe456387691bb'),
    'hatch-aj': StationRecipe('Upper hatch finisher · recessed receiver', 'onboard-station-hatch-aj',
                              'b088602ee0c0dd7f8a0351b3fc3788ff7532d6852fddeb9dd2051b02de61dc18'),
    # Experimental, Nov 29 holdout candidate: waist+arm reach, held-load and placement gaze,
    # lower top-row entry, receiving inserts in all 15 pockets. Not a validated release.
    'placegaze-bz': StationRecipe('Experimental · whole-body reach, gaze, inserts in all 15 pockets', 'onboard-station-placegaze-bz',
                                  '7a5948d126b25406b8e621f0d53020bf31efbec8c203d4727ffa688a6ff8b49b'),
    # Experimental, Nov 30 combined holdout candidate (20/60 seated, 13/60 unaided on fresh seeds).
    # Run with the head RGB-D profile: the release check registers the camera to the rack from depth.
    'combined2-cq': StationRecipe('Experimental · combined cohort, head RGB-D release check', 'onboard-station-combined2-cq',
                                  '3ccbc4869c9e9d3e15155fc1445ac0d0aaa8162c71aff6650c3a2e086c9df6a3'),
    # Experimental, Nov 30 wrist holdout candidate: 29/60 seated, 28/60 unaided on fresh seeds.
    # Run with the head + wrist RGB-D profile; the wrist camera confirms top-row releases.
    # Carries with the Unitree walker only (no SONIC tracker in the control path).
    'wristchain-cx': StationRecipe('Experimental · best cohort, head + wrist RGB-D', 'onboard-station-wristchain-cx',
                                   'a320bda48a2c58237462cd538f748ed27fc58ca6c0dffb022083dbda163ba44b'),
    # Continuous 15-part orders: 250 mm open-top destination rack, one part family per destination row,
    # carries on after a failed part. Unitree walker only. Registered: 101 of 225 attempted parts unaided.
    'opentop-fi': StationRecipe('Experimental · orders cohort, one family per row, head + wrist RGB-D', 'onboard-station-opentop-fi',
                                'ccd67e640c67bba1fa36306cff37c05357305fa79ff57d3a3955c1d0f1bfddcc'),
    # Current orders cohort: opentop-fi plus body-fixed empty hand, arm reset between parts and one reset of
    # an opposing sideways walking trim on arrival at the source dock. Registered: 61 of 120 attempted unaided.
    'posture3-gh': StationRecipe('Experimental · current orders cohort, head + wrist RGB-D', 'onboard-station-posture3-gh',
                                 '3583471a6f6f6f422a8990e7bb4408c43d0c1ee3edf15444c8c62c58a83258e1'),
}


def task_hash(files):
    # The station adds an asynchronous spectator tap to the trial runner. All
    # fingerprinted policy, model, sensor, scene and configuration files must match.
    task={k:v for k,v in files.items() if k not in ('onboard_trials.py','onboard_observer_writer.py')}
    return sha256(json.dumps(task,sort_keys=True).encode()).hexdigest()


@lru_cache(maxsize=16)
def qualified(audit_path, modified_ns, expected_hash):
    audit=json.loads(audit_path.read_text())
    files=audit.get('source_hashes',{})
    return audit.get('passed') is True and 'onboard_observer_writer.py' in files and task_hash(files)==expected_hash


def installed(default_project):
    paths={}
    for key,recipe in RECIPES.items():
        project=default_project.parent/recipe.directory
        audit=project/'sim_kitting/fullstack/results/onboard-audit.json'
        try:
            if (project/'venv/bin/python').is_file() and qualified(audit,audit.stat().st_mtime_ns,recipe.task_hash):
                paths[key]=project
        except (OSError,ValueError):
            continue
    return paths


def check_recipe_files(project):
    folder=project/'sim_kitting/fullstack'
    try:
        files=json.loads((folder/'results/onboard-audit.json').read_text())['source_hashes']
        if all(sha256((folder/name).read_bytes()).hexdigest()==digest for name,digest in files.items()):
            return
    except (OSError,ValueError,KeyError):
        pass
    raise ValueError('The workcell files have changed since this setup was verified.')


def repeatable(score, paths):
    provenance=score.get('provenance',{})
    if (not paths or not provenance.get('audit_passed') or score.get('solver_capacity','full')!='full'
            or provenance.get('vision',{}).get('gait')!='sonic-aisle'):
        return None
    existing=task_hash(provenance.get('code_sha256',{}))
    return next((key for key in paths if RECIPES[key].task_hash==existing),None)
