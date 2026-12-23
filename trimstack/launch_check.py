"""Dry launch check (no simulation): evaluates the start rules of the insert run from an environment, before any launch.

usage: python -B -m trimstack.launch_check ENV0_FILE
  ENV0_FILE: the launcher's environment written as NUL-separated VAR=VALUE (env -0), from the launcher's own export lines.
Prints one line per rule (PASS or REFUSED by name) and exits 0 only if every rule passes. Covers the start rules that read the
environment and the constant template file; it does not run the simulation. Rules not covered are listed at the end as NOT CHECKED."""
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

    def path_rules():
        if env.get('TRIM_INSERT_CONT') != 'insert':
            raise ValueError('TRIM_INSERT_CONT is not insert (got %r)' % env.get('TRIM_INSERT_CONT'))
        sp = env.get('TRIM_INSERT_ARM_PATH')
        if not sp:
            raise ValueError('TRIM_INSERT_CONT=insert needs TRIM_INSERT_ARM_PATH')
        constant = sp == 'constant'
        if constant and env.get('TRIM_INSERT_NO_RETARGET') != '1':
            raise ValueError('TRIM_INSERT_ARM_PATH=constant needs TRIM_INSERT_NO_RETARGET=1')
        tpl = env.get('TRIM_INSERT_CONSTANT_TEMPLATE', '') if constant else sp
        if constant and not tpl:
            raise ValueError('TRIM_INSERT_ARM_PATH=constant needs TRIM_INSERT_CONSTANT_TEMPLATE')
        if env.get('TRIM_TEST_PATH') != '1':
            sha = hashlib.sha256(open(tpl, 'rb').read()).hexdigest()
            if not sha.startswith(TEMPLATE_SHA_PREFIX):
                raise ValueError('insert path refused: sha256 %s... is not the registered template' % sha[:16])
        if env.get('TRIM_INSERT_STATE', 'truth') not in ('own', 'truth'):
            raise ValueError('TRIM_INSERT_STATE must be own or truth (got %r)' % env.get('TRIM_INSERT_STATE'))
        if env.get('TRIM_INSERT_STATE', 'truth') == 'own' and not constant:
            raise ValueError('TRIM_INSERT_STATE=own needs TRIM_INSERT_ARM_PATH=constant')
    rule('insert path, template sha, state mode (carry.py insert branch)', path_rules)

    def run_b_rule():
        v = env.get('TRIM_RUN_B')
        if v not in (None, '', 'rest', '1'):
            raise ValueError('TRIM_RUN_B must be unset, rest or 1 (got %r); other values are refused at start' % v)
        if v == '1':
            from .run_b_live import start_rules
            start_rules(env)
        if v == 'rest' and env.get('TRIM_DEST_FIT_IMU_YAW') != '1':
            raise ValueError('TRIM_RUN_B=rest needs TRIM_DEST_FIT_IMU_YAW=1 (the rest fit seeds the yaw from q)')
    rule('run B switch (carry.py, run_b_rest.py)', run_b_rule)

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
    print('NOT CHECKED (later in the start path, need the sim state): carry obs and nav setup, arm module build, ContactGuard, retarget')
    bad = [r for r in rows if r[0] == 'REFUSED']
    print('RESULT: %s' % ('ALL PASS' if not bad else '%d REFUSED' % len(bad)))
    return 0 if not bad else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
