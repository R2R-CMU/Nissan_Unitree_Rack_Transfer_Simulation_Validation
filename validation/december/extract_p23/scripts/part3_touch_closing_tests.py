"""Tests of part3_touch_closing.py on a simple joint model (inertia 0.0012, damping 0.08, optional dry friction; a wall holds a digit where it touches).
No simulator is needed: python part3_touch_closing_tests.py. Exit code 1 if a test fails."""
import inspect, sys
import numpy as np
import part3_touch_closing as mod
from part3_touch_closing import TouchClosing

DT = .001; DIG = {'thumb': [0, 1, 2], 'index': [3, 4], 'middle': [5, 6]}
QO = np.array([-.13, .48, -1.01, .44, .58, .56, .17]); QC = np.array([-.03, .38, -1.21, .52, .62, .78, .08])
TAU = np.array([-.01, -.33, -.28, .41, .17, .49, .18]); RNG = np.array([[-1.05, 1.05], [-1.05, .72], [-1.75, 0.], [0., 1.57], [0., 1.75], [0., 1.57], [0., 1.75]])


def run(wall, tau=TAU, digits=DIG, qc=QC, friction=0., tend=9., dt=DT, clock=0., start=0., spike=0., rng=RNG, fake_rate=0., bad=None, **kw):
    """wall[digit]: place of the touch on the line (1 = planned way); None = nothing there. spike: error of the measured angles in every 50th step"""
    c = TouchClosing(QO, qc, tau, rng, dt, digits, **kw); q = QO + start; qd = np.zeros(7); held = {}; way = qc - QO; log = []; sub = max(1, int(round(dt / DT)))
    for k in range(int(tend / DT)):
        if bad and bad[0] == 'gap' and bad[1] <= k * DT < bad[1] + .0025: pass                 # calls left out: the caller keeps his last command
        elif k % sub == 0:
            qm = q + (spike if k % 50 == 25 else 0.) + (np.nan if bad and bad[0] == 'nan' and k == int(bad[1] / DT) else 0.)
            try: cmd, rate = c.step(clock + k * DT, qm.copy(), qd + fake_rate)
            except ValueError:
                if not bad: raise
                bad[2] += 1; rate = np.zeros(7)
        own = c.kp * (cmd - q) + c.kd * (rate - qd); ext = np.zeros(7)
        for g, I in digits.items():
            if g not in held and wall.get(g) is not None and np.dot(q[I] - QO[I], way[I]) / np.dot(way[I], way[I]) >= wall[g]: held[g] = q[I].copy()
            if g in held and c.state not in ('opening', 'refused'): ext[I] = 60 * (held[g] - q[I]) - .2 * qd[I]
        fr = np.where(np.abs(qd) > 1e-4, friction * np.sign(qd), np.clip(own + ext, -friction, friction))
        qd = qd + DT * (own + ext - .08 * qd - fr) / .0012; q = q + DT * qd; log.append((cmd.copy(), rate.copy(), own, q.copy()))
    return c, q, np.array([x[0] for x in log]), np.array([x[2] for x in log]), held, np.array([x[3] for x in log])


res = []
def check(name, ok, info=''): res.append(bool(ok)); print('PASS' if ok else 'FAIL', name, info)


c, q, cmd, own, held, qs = run(dict(thumb=1., index=1., middle=1.))
check('1 all digits touch at the planned place', c.state == 'loaded' and all(abs(v - 1) < .15 for v in c.touch_fraction.values()), {g: round(float(v), 2) for g, v in c.touch_fraction.items()})
check('2 planned torque after loading (within 10 % of the largest)', np.abs(own[-1] - TAU).max() < .05, np.round(own[-1], 2).tolist())
free = run(dict(thumb=None, index=None, middle=None), tend=1.2)
check('3 free closing: no touch, own torque at most a third of the threshold', all(v is None for v in free[0].touch_time.values()) and np.abs(free[3]).max() < .02, 'largest %.3f Nm of 0.06' % np.abs(free[3]).max())
check('4 the command has no step larger than 0.001 rad', np.abs(np.diff(cmd, axis=0)).max() < 1e-3, '%.5f' % np.abs(np.diff(cmd, axis=0)).max())
c, q, cmd, own, held, qs = run(dict(thumb=.3, index=1.7, middle=.6))
check('5 early and late touch: same torque at the end', c.state == 'loaded' and np.abs(own[-1] - TAU).max() < .05, np.round(own[-1], 2).tolist())
c, q, cmd, own, held, qs = run(dict(thumb=None, index=1., middle=1.), tend=12.)
check('6 a missing touch is refused, the hand is open again', c.state == 'refused' and c.refused == ['thumb'] and np.abs(q - QO).max() < 1e-3 and c.t_all_touched is None, str(c.refused))
c, q, cmd, own, held, qs = run(dict(thumb=1., index=1.), digits={'thumb': [0, 1, 2], 'index': [3, 4]})
check('7 two-digit grip: the unused digit keeps its open angle', c.state == 'loaded' and np.abs(cmd[:, [5, 6]] - QO[[5, 6]]).max() == 0)
c, q, cmd, own, held, qs = run(dict(thumb=1.4, index=1.4, middle=1.4), qc=np.where(np.arange(7) == 6, .06, QC))
check('8 a joint at its reserve waits, the others go on', cmd[:, 6].min() >= .05 - 1e-12 and c.touch_time['middle'] is not None)
c, q, cmd, own, held, qs = run(dict(thumb=None, index=None, middle=None), friction=.08)
check('9 KNOWN LIMIT: with dry friction of 0.08 Nm and nothing there the state is loaded; only touch_fraction and own_held show it', c.state == 'loaded' and max(c.touch_fraction.values()) < .9 and min(c.own_held.values()) >= .06, {g: round(float(v), 2) for g, v in c.touch_fraction.items()})
c, q, cmd, own, held, qs = run(dict(thumb=1.5, index=1.5, middle=1.5), friction=.08, tau_touch=.16)
check('10 the same friction with a threshold of 0.16 Nm: true touches again', all(c.touch_fraction[g] and c.touch_fraction[g] > 1.4 for g in DIG), {g: round(float(v), 2) for g, v in c.touch_fraction.items() if v})
check('11 step() takes time, angles and rates only', list(inspect.signature(TouchClosing.step).parameters) == ['self', 't', 'q', 'qd'])
src = inspect.getsource(mod); check('12 no simulator, no contact data in the module', 'import mujoco' not in src and '.contact' not in src and 'xpos' not in src)


def raises(f):
    try: f(); return False
    except ValueError: return True


NONE = dict(thumb=None, index=None, middle=None); ALL = dict(thumb=1., index=1., middle=1.)
c, q, cmd, own, held, qs = run(ALL, clock=1e4, t_start=0.); soft = np.abs(own[:200]).max(); d_ = run(NONE, clock=1e4, dt=.02, t_start=0., tend=12.)[0]
check('13 a clock that already runs: closing begins at the first call and softly; 20 ms period without a part ends refused', c.state == 'loaded' and all(abs(v - 1) < .15 for v in c.touch_fraction.values()) and d_.state == 'refused' and soft < .02, '%s, own torque in the first 0.2 s %.3f Nm' % (d_.state, soft))
check('14 empty digits are an error', raises(lambda: run(ALL, digits={})) and raises(lambda: run(ALL, digits={'thumb': []})))
check('15 a start away from q_open is an error, 0.02 rad is not', raises(lambda: run(ALL, start=.1, tend=.1)) and run(ALL, start=.02)[0].state == 'loaded')
c = run(NONE, tend=6.)[0]
check('16 own_held in free air: the free value, without the short peak at the end of the line', all(.005 < v < .02 for v in c.own_held.values()), {g: round(float(v), 3) for g, v in c.own_held.items()})
check('17 rates that are not finite are an error', raises(lambda: run(ALL, dt=.001, tend=.1) and TouchClosing(QO, QC, TAU, RNG, .001, DIG).step(0., QO, np.full(7, np.nan))))
c = TouchClosing(QO, QC, TAU, RNG, .001, DIG); c.step(0., QO, np.zeros(7)); e = [raises(lambda t=t: c.step(t, QO, np.zeros(7))) for t in (0., -.001, .02, .022)]; c.step(.023, QO, np.zeros(7))
check('18 wrong next times raise, the good call after them does not', all(e), str(e))
c = run(NONE, tend=12., fake_rate=.02)[0]; check('19 a wrong rate signal of 0.02 rad/s cannot stop the refusal', c.state == 'refused')
c, q, cmd, own, held, qs = run(ALL, spike=-.03); check('20 a single wrong angle in every 50th step is not a touch', all(abs(v - 1) < .15 for v in c.touch_fraction.values()), {g: round(float(v), 2) for g, v in c.touch_fraction.items()})
c, q, cmd, own, held, qs = run(ALL); k = int(round(c.t_all_touched / DT)); check('21 the end angles come from the measured angles at the last touch', np.abs(cmd[-1] - (qs[k - 1] + TAU / c.kp)).max() < 1e-3, '%.5f rad' % np.abs(cmd[-1] - (qs[k - 1] + TAU / c.kp)).max())
hi = RNG.copy(); hi[3, 1] = .60; c, q, cmd, own, held, qs = run(NONE, rng=hi, tend=12.); check('22 the upper reserve is kept too', cmd[:, 3].max() <= .55 + 1e-12 and cmd[:, 3].max() > .54)
c, q, cmd, own, held, qs = run(dict(thumb=None, index=1., middle=1.), tend=12.); check('23 the hand opens slowly after a refusal', np.abs(np.diff(cmd, axis=0)).max() < 2e-3 and c.state == 'refused', '%.5f rad per step' % np.abs(np.diff(cmd, axis=0)).max())
for n, (kind, when, most) in enumerate((('gap', 1., 1), ('nan', 1., 1), ('gap', round(run(ALL)[0].t_all_touched + .4, 3), 0), ('gap', 7., 0), ('nan', 7., 0)), 24):
    b = [kind, when, 0]; c, q, cmd, own, held, qs = run(ALL, bad=b); phase = 'closing' if when < c.t_all_touched else 'loading' if when < c.t_all_touched + 1. else 'loaded'
    check('%d one %s while %s: %d error, then the normal end' % (n, kind, phase, most), b[2] == most and c.state == 'loaded' and np.abs(own[-1] - TAU).max() < .05, '%d errors' % b[2])
c = run(NONE, tend=12.)[0]; check('29 refused never raises', c.state == 'refused' and np.abs(c.step(0., np.full(7, np.nan), np.zeros(7))[0] - QO).max() < 1e-12)
r0, r1 = (run(NONE, tend=8., t_slow=v) for v in (0., .1)); up = lambda r: r[3][:int(round((r[0]._t0 + .15) / DT))]      # the whole line and the beginning of the opening
check('30 braking: over the whole empty line and at the moment the attempt ends, the own torque stays below 0.02 Nm; with a sudden stop it does not', np.abs(up(r1)).max() < .02 and np.abs(up(r0)).max() > .06, '%.3f against %.3f Nm' % (np.abs(up(r1)).max(), np.abs(up(r0)).max()))
c, cmd = r1[0], r1[2]; far = np.array([cmd[np.argmax(np.abs(cmd[:, j] - QO[j])), j] for j in range(7)]); I = DIG[c.refused[0]]
check('31 braking: the digit that ends the attempt has reached the end of its line, no joint has passed its reserve', np.abs(far[I] - c.stop[I]).max() < 1e-6 and ((far - c.stop) * np.sign(c.way) < 1e-12).all() and c.fraction[c.refused[0]] == c.beyond, '%.1e rad' % np.abs(far[I] - c.stop[I]).max())
c, d_ = (run(dict(thumb=v, index=1., middle=1.), tend=12.)[0] for v in (2.455, 2.47))
check('32 a touch inside the braking zone is found (part at 2.455); a part in the last 0.012 rad is refused (2.47)', c.state == 'loaded' and c.touch_fraction['thumb'] > 2.4625 and d_.state == 'refused', '%.3f' % (c.touch_fraction['thumb'] or 0.))
ONE = {'middle': [5, 6]}; a, b = (run(NONE, digits=ONE, tend=9., t_slow=v) for v in (.1, 0.)); clo = lambda r: np.abs(r[3][:int(round(r[0]._t0 / DT))]).max()
check('33 braking at the reserve of a joint: middle finger alone', a[0].clipped[6] and clo(a) < .02 and clo(b) > .04, '%.3f against %.3f Nm' % (clo(a), clo(b)))
c = TouchClosing(QO, QC, TAU, RNG, DT, DIG); q, v = QO.copy(), np.zeros(7); X = []
for k in range(9000): X.append(c.step(k * DT, q, v)); q, v = X[-1]                                                  # the joints follow exactly: no touch
C, V = np.array([x[0] for x in X]), np.array([x[1] for x in X]); e = np.abs(np.diff(C, axis=0) - .5 * DT * (V[1:] + V[:-1])).max(); a_ = np.abs(np.diff(V, axis=0)).max()
check('34 angle and rate of the command belong together from closing to refused, no jump', c.state == 'refused' and e < 5e-6 and a_ < 5e-3 and np.abs(C[-1] - QO).max() < 1e-12, '%.1e rad, %.1e rad/s per step' % (e, a_))
check('35 t_slow below 0 or above t_back is an error', raises(lambda: run(ALL, t_slow=-.1)) and raises(lambda: run(ALL, t_slow=2.)))
print('%d of %d passed' % (sum(res), len(res))); sys.exit(0 if all(res) else 1)
