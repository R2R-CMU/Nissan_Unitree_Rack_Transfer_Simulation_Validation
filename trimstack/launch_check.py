"""Dry launch check (no simulation): evaluates the start rules of the insert run from an environment, before any launch.

usage: python -B -m trimstack.launch_check ENV0_FILE
  ENV0_FILE: the launcher's environment written as NUL-separated VAR=VALUE (env -0), from the launcher's own export lines.
Prints one line per rule (PASS or REFUSED by name) and exits 0 only if every rule passes. Covers the start rules that read the
environment and the path file of the insert mode (run B takes none); it does not run the simulation. Rules not covered are listed at the end as NOT CHECKED."""
import hashlib
import os
import sys

TEMPLATE_SHA_PREFIX = '6f5960ef7a07889e'


def check(env):
    from . import carry as C
    out = []

    def rule(name, fn):
        try:
            fn()
            out.append(('PASS', name))
        except Exception as exc:                      # a refusal by name, with its text
            out.append(('REFUSED', '%s: %s' % (name, exc)))

    def transit_flags():
        if env.get('TRIM_TRANSIT_TEST') != '1' or env.get('TRIM_TRANSIT_NOBACK') != '1' or env.get('TRIM_LEFT_FOLD') != '1':
            raise ValueError('TRIM_INSERT_CONT needs TRIM_TRANSIT_TEST=1, TRIM_TRANSIT_NOBACK=1 and TRIM_LEFT_FOLD=1')
    rule('transit flags (carry.py TRIM_INSERT_CONT block)', transit_flags)

    def stand_rule():
        stand = float(env.get('TRIM_INSERT_STAND_S', '30'))
        hold = float(env.get('TRIM_RUN_B_REST_S', '8')) if env.get('TRIM_RUN_B') == 'rest' else float(env.get('TRIM_INSERT_HOLD_S', '1'))
        if env.get('TRIM_RUN_B') == '1':
            hold = C.insert_timing_rules(env, env.get('TRIM_INSERT_ARM_PATH') == 'constant')['hold_s']
        if stand <= 3.0 + hold:
            raise ValueError('TRIM_INSERT_STAND_S (%.1f) must exceed the 3 s deadline plus the run hold (%.1f; TRIM_RUN_B_REST_S in rest mode)' % (stand, hold))
    rule('stand time (carry.py)', stand_rule)

    def switch_rules():
        # the new switch is checked here, before any launch: a wrong value is refused by name, not after the pick
        from . import waist_law as WL
        WL.mode(env)
    rule('TRIM_WAIST_LAW (waist_law.py)', switch_rules)

    def left_arm_rule():
        # a wrong value would end the run only when the take-over law is built
        from . import tablelaw as TL
        TL.left_arm_setting(env)
    rule('TRIM_LEFT_ARM_TERM (tablelaw.py)', left_arm_rule)

    def leg_forces_rule():
        # a wrong word would end the run only when the parts of run B are made
        from .run_b_parts import forces_setting
        forces_setting(env)
    rule('TRIM_LEG_FORCES (run_b_parts.py)', leg_forces_rule)

    def path_rules():
        if env.get('TRIM_INSERT_CONT') != 'insert':
            raise ValueError('TRIM_INSERT_CONT is not insert (got %r)' % env.get('TRIM_INSERT_CONT'))
        run_b = env.get('TRIM_RUN_B') == '1'
        if run_b:                       # the same rule as in carry.insert_path_file, before anything is opened
            from .insert_arm import no_template_rule
            no_template_rule(env)
        sp = env.get('TRIM_INSERT_ARM_PATH')
        if not sp:
            raise ValueError('TRIM_INSERT_CONT=insert needs TRIM_INSERT_ARM_PATH')
        if run_b and sp != 'constant':  # a stored path is not opened either
            raise ValueError('TRIM_RUN_B=1 takes no stored insert path: TRIM_INSERT_ARM_PATH must be constant')
        constant = sp == 'constant'
        if constant and env.get('TRIM_INSERT_NO_RETARGET') != '1':
            raise ValueError('TRIM_INSERT_ARM_PATH=constant needs TRIM_INSERT_NO_RETARGET=1')
        tpl = env.get('TRIM_INSERT_CONSTANT_TEMPLATE', '') if constant else sp
        no_file = run_b and constant
        if constant and not no_file and not tpl:
            raise ValueError('TRIM_INSERT_ARM_PATH=constant needs TRIM_INSERT_CONSTANT_TEMPLATE')
        if not no_file and env.get('TRIM_TEST_PATH') != '1':
            sha = hashlib.sha256(open(tpl, 'rb').read()).hexdigest()
            if not sha.startswith(TEMPLATE_SHA_PREFIX):
                raise ValueError('insert path refused: sha256 %s... is not the registered template' % sha[:16])
        if env.get('TRIM_INSERT_STATE', 'truth') not in ('own', 'truth'):
            raise ValueError('TRIM_INSERT_STATE must be own or truth (got %r)' % env.get('TRIM_INSERT_STATE'))
        if env.get('TRIM_INSERT_STATE', 'truth') == 'own' and not constant:
            raise ValueError('TRIM_INSERT_STATE=own needs TRIM_INSERT_ARM_PATH=constant')
    rule('insert path, %s, state mode (carry.py insert branch)' % ('no template (run B)' if env.get('TRIM_RUN_B') == '1' else 'template sha'), path_rules)

    def run_b_rule():
        v = env.get('TRIM_RUN_B')
        if v not in (None, '', 'rest', '1'):
            raise ValueError('TRIM_RUN_B must be unset, rest or 1 (got %r); other values are refused at start' % v)
        from .rest_pose import edge_window
        edge_window(env)                      # height window of the rest fit's edge points: a wrong word is refused before the walk
        if v == '1':
            from .run_b_live import length_rule, lowest_a, start_rules
            from .run_b_parts import load_stage1
            from .run_b_planner import _load_sp, load_entry
            r = start_rules(env); run_s, low = r['run_s'], lowest_a(r['drift']['a_mm'], r['rest']['height'])
            if low:
                raise ValueError(low)
            load_stage1(env.get('TRIM_RUN_B_STAGE1') or '', env.get('TRIM_RUN_B_STAGE1_SHA256'))
            load_entry(_load_sp(), env.get('TRIM_RUN_B_ENTRY') or '', env.get('TRIM_RUN_B_ENTRY_SHA256'), r['slots']['flow'])      # the pinned planner files and the entry of the stand, planned with the times of this run
            length_rule(env, run_s)
        if v == 'rest' and env.get('TRIM_DEST_FIT_IMU_YAW') != '1':
            raise ValueError('TRIM_RUN_B=rest needs TRIM_DEST_FIT_IMU_YAW=1 (the rest fit seeds the yaw from q)')
    rule('run B switch (carry.py, run_b_rest.py)', run_b_rule)

    def processors():
        from .run_b_live import cpu_rule
        cpu_rule(env)

    def memory():
        from .run_b_live import memory_rule
        memory_rule(env)
    if env.get('TRIM_RUN_B') == '1':
        rule('processors of this process and all that it starts (run_b_live.cpu_rule)', processors)
        rule('memory setting of numpy (run_b_live.memory_rule)', memory)

    def older_estimate():
        c = C.Carry.__new__(C.Carry); c._run_b = True       # as in a run B; without inputs a real calculation is an error
        try:
            r = c._dock_in_hand_call(None, None, None, None)
        except Exception as exc:
            r = dict(reason='%s: %s' % (type(exc).__name__, exc))
        if r.get('ok') or r.get('T_wrist_part') is not None or not str(r.get('reason')).startswith('not computed'):
            raise ValueError('the older part pose estimate of the carry would be computed at the feet gate; nothing judges its time (12 to 18 s) (%s)' % r.get('reason'))
    if env.get('TRIM_RUN_B') == '1':
        rule('older part pose estimate not computed (carry.py)', older_estimate)

    def depth_rule():
        d = env.get('TRIM_RUN_B_DEPTH', 'full')
        if d not in ('full', 'half'):
            raise ValueError('TRIM_RUN_B_DEPTH must be full or half (got %r)' % d)
    rule('rest depth option (run_b_rest.py)', depth_rule)

    def timing():
        constant = env.get('TRIM_INSERT_ARM_PATH') == 'constant'
        r = C.insert_timing_rules(env, constant)
        return r
    res = {}

    def timing_rule():
        res['timing'] = timing()
    rule('start timing (carry.insert_timing_rules: arm start, run end)', timing_rule)

    if 'timing' in res:
        t = res['timing']
        out.append(('INFO', 'run end %.1f s after takeover; arm start %.1f s after takeover%s' % (
            t['hold_s'], t['arm_t'], ' (rest mode: the arm is never started)' if env.get('TRIM_RUN_B') == 'rest' else '')))
    return out


def main(argv):
    raw = open(argv[1], 'rb').read().split(b'\0')
    env = dict(x.decode().split('=', 1) for x in raw if b'=' in x)
    rows = check(env)
    for tag, text in rows:
        print('%-8s %s' % (tag, text))
    if env.get('TRIM_RUN_B') == '1':
        print('CONTACT GUARD: none in the live program of run B (guard=None); contacts are found by the evaluation after the run only')
    print('NOT CHECKED (later in the start path, need the sim state): carry obs and nav setup, arm module build%s' % ('' if env.get('TRIM_RUN_B') == '1' else ', ContactGuard, retarget'))
    bad = [r for r in rows if r[0] == 'REFUSED']
    print('RESULT: %s' % ('ALL PASS' if not bad else '%d REFUSED' % len(bad)))
    return 0 if not bad else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
