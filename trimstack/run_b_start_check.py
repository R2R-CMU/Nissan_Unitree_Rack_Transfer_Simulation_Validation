"""Start check of run B: assemble() with exactly what the policy process gets in a run (offline: no simulation step, no walk).

The way of engine.py: order.json and library.json of a recorded run through sensor_contract.public_job, design_tree of its wrist scene, calibration reduced to X and cov, settings of the calling environment, a new
process (spawn), there the real assembly with the real planner. The first live run was refused here, because the assembly read the contacts of the library, which public_job drops; every test before had handed in the
whole library.
python -B -m trimstack.run_b_start_check RUN GRIP     RUN: recorded run with order.json, library.json, inhand_calibration.json, wrist_root (read only); GRIP: id of the grip in the library
Exit 0 only if the grip GRIP is accepted, and the PLANTED FAULTS are refused by name: the same grip out of the unfiltered library, and every --refuse GRIP."""
import argparse
import json
import os
import sys
import tempfile
import time
from pathlib import Path


def policy_side(run, work, full_library=False):
    """(design tree, order, library, calibration) as engine.py hands them to the policy process; full_library: planted fault."""
    from .inhand_calibration import load_calibration
    from .sensor_contract import design_tree, public_job
    run = Path(run); whole = json.loads((run / 'library.json').read_text()); cal = load_calibration(run / 'inhand_calibration.json')
    order, library = public_job(json.loads((run / 'order.json').read_text())['order'], whole)
    return design_tree(run / 'wrist_root', Path(work) / 'design', all_racks=True), order, whole if full_library else library, dict(calibration=dict(X=cal['X'], cov=cal['cov']))


class Cont:
    """What the assembly touches of the insert continuation (test_run_b_start_check compares the names with the real class)."""
    def __init__(self):
        self.insert, self.tick_hook, self.end, self.lines, self.h_timing_mark, self.h_built_at, self.h_build_wall, self._pp, self._pp_trig = {}, None, '', [], '', 0., 0., None, None

    def _finish(self, why): self.end = why
    def log(self, *a): self.lines.append(' '.join(str(x) for x in a))


def assembly(pipe, design, order, library, dock, grip):
    """Runs in the new process. Sends dict(refusal, links, seconds, lines)."""
    try:
        from . import insert_cont as IC, motion, run_b_assembly as RA
        cand = [c for c in library['candidates'] if c['id'] == grip]
        if len(cand) != 1:
            raise ValueError('grip %s: %d in the library' % (grip, len(cand)))
        arm, cont = motion._Arm(design), Cont(); kp, kd, lim = IC.arm_gains(arm.m, arm)
        t0 = time.perf_counter(); live = RA.start(cont, arm.m, design, order['source'], dock, dict(cand[0], T_world_hand=[]), (kp, kd), lim); t1 = time.perf_counter()
        out = dict(refusal=cont.end, seconds=t1 - t0, lines=cont.lines, links=None, links_s=None)
        if live is not None:
            from .arm_fk import build_arm_model_from_design
            m = build_arm_model_from_design(str(design)); t0 = time.perf_counter(); out.update(links=RA.grasp_links(m, cand[0]), links_s=time.perf_counter() - t0)
        pipe.send(out)
    except Exception as e:
        pipe.send(dict(refusal='ERROR of the check: %s: %s' % (type(e).__name__, e), links=None, links_s=None, seconds=0., lines=[]))
    finally:
        pipe.close()


def assemble_like_the_run(run, grip, full_library=False):
    """dict of assembly(), from a new process."""
    import multiprocessing as mp
    with tempfile.TemporaryDirectory(prefix='run_b_start_check_') as work:
        design, order, library, dock = policy_side(run, work, full_library)
        ctx = mp.get_context('spawn'); a, b = ctx.Pipe(); p = ctx.Process(target=assembly, args=(b, design, order, library, dock, grip)); p.start(); b.close()
        try:
            return a.recv() if a.poll(120) else dict(refusal='ERROR of the check: no answer after 120 s', links=None, links_s=None, seconds=0., lines=[])
        except EOFError:
            return dict(refusal='ERROR of the check: the process ended without an answer', links=None, links_s=None, seconds=0., lines=[])
        finally:
            p.join(20)
            if p.is_alive():
                p.terminate(); p.join()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0]); p.add_argument('run', type=os.path.abspath); p.add_argument('grip'); p.add_argument('--refuse', action='append', default=[])
    a = p.parse_args(argv); ok = True
    r = assemble_like_the_run(a.run, a.grip); good = not r['refusal'] and bool(r['links']); ok &= good
    print('START PATH: grip %s with the data of the policy process: %s' % (a.grip, 'accepted, links %s; assembly %.1f s, links alone %.3f s' % (', '.join(r['links']), r['seconds'], r['links_s']) if good else 'REFUSED: ' + r['refusal']))
    for grip, full, want in [(a.grip, True, 'must not have')] + [(g, False, 'not clear') for g in a.refuse]:
        r = assemble_like_the_run(a.run, grip, full); good = want in r['refusal'] and not r['refusal'].startswith('ERROR of the check'); ok &= good
        print('START PATH: planted fault, %s%s: %s' % (grip, ' out of the unfiltered library' if full else '', 'refused as it must be: ' + r['refusal'][:700] if good else 'NOT FOUND: ' + (r['refusal'] or 'accepted')))
    print('RESULT START PATH: ' + ('PASS' if ok else 'FAIL')); return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
