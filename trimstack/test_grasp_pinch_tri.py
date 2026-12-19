"""Unit tests for the three-pad inverse (trimstack.grasp_pinch three_pad_* and solve_three_pad).
Synthetic kinematics only: no MuJoCo model. Run: python -m pytest trimstack/test_grasp_pinch_tri.py"""
import numpy as np

from trimstack.grasp_pinch import solve_three_pad, three_pad_cost, three_pad_targets

RNG = np.random.default_rng(7)
A = [RNG.normal(size=(3, 7)) * 0.02 for _ in range(3)]          # fixed synthetic pad maps
BASE = [RNG.normal(size=3) * 0.02 for _ in range(3)]
LIM = [(-1.0, 1.0)] * 7


def synth_pads(x):
    g = np.array([np.sin(x[0]) + 0.5 * x[1], np.cos(x[2]) + 0.3 * x[3], 0.1 * x[4] * x[5] + 0.2 * x[6]])
    return np.array([BASE[i] + A[i] @ np.r_[g, x[:4]] for i in range(3)])


def test_targets_spread_along_tail_and_thumb_kept():
    first = np.array([0.1, 0.2, 0.3])
    other = np.array([0.0, 0.0, 0.0])
    t = three_pad_targets(first, other, spread_mm=8.0)
    assert np.allclose(t[0], first)
    assert np.isclose(np.linalg.norm(t[1] - t[2]), 0.008)             # index and middle 8 mm apart
    assert np.allclose((t[1] + t[2]) / 2, other)                      # centred on the opposing point
    assert np.allclose(t[1] - other, [0.004, 0.0, 0.0])               # along x (tail direction)


def test_cost_zero_at_targets_and_assignment_matters():
    t = three_pad_targets([0.0, 0.0, 0.0], [0.05, 0.0, 0.0], 8.0)
    assert three_pad_cost(np.array(t), t) == 0.0
    swapped = np.array([t[0], t[2], t[1]])                            # index and middle swapped
    assert three_pad_cost(swapped, t) > 0.0


def test_solver_recovers_reachable_targets():
    x_true = RNG.uniform(-0.8, 0.8, size=7)
    targets = list(synth_pads(x_true))
    x, cost, _ = solve_three_pad(synth_pads, targets, LIM, seed=3, maxiter=200, popsize=10)
    err = np.linalg.norm(synth_pads(x) - np.array(targets), axis=1)
    assert np.all(err < 1e-3), err                                     # each pad within 1 mm of its target


def test_solver_flags_unreachable_targets():
    targets = [np.array([5.0, 5.0, 5.0])] * 3                          # far outside the synthetic reach
    x, cost, _ = solve_three_pad(synth_pads, targets, LIM, seed=3, maxiter=60, popsize=8)
    err = np.linalg.norm(synth_pads(x) - np.array(targets), axis=1)
    assert np.all(err > 1.0)                                           # residual is reported, not hidden
