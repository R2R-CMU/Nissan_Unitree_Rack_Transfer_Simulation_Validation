"""GPU solver storage choices available to a factory work order."""

SOLVER_CAPACITIES = ("full", "compact-15")


class SolverCapacityError(RuntimeError):
    """A solver step exhausted storage. Its observation cannot certify a transfer."""


def validate_capacity(value, *, compact_cuda):
    if value not in SOLVER_CAPACITIES:
        raise ValueError("Choose full or compact-15 solver capacity.")
    if value == "compact-15" and not compact_cuda:
        raise ValueError("Compact solver capacity requires the 15-part, 30-cell CUDA workcell at 250 Hz.")
