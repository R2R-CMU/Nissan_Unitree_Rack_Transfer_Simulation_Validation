"""Run factory physics with engine-managed sleeping for supported stock."""
import mujoco
from .warp_cycle import WarpTorqueCycle
from .solver_capacity import validate_capacity


def factory_engine(job, cycle_factory=None, *, solver_capacity="full"):
    from importlib.metadata import version
    make_cycle=WarpTorqueCycle if cycle_factory is None else cycle_factory
    warp4 = version('mujoco-warp').startswith('4.')
    options = {}
    if solver_capacity != "full":
        from .compact_job import CompactJob
        from .compact_cell import slot_name
        model = job.model
        compact = (warp4 and isinstance(job, CompactJob) and len(job.stock) == 15
                   and abs(model.opt.timestep - 0.004) < 1e-9)
        if compact:
            compact = all(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM,
                                            slot_name(station, index) + "_shelf") >= 0
                          for station in ("source", "target") for index in range(15))
        validate_capacity(solver_capacity, compact_cuda=compact)
        options.update(nconmax=384, njmax=1536, guard_capacity=True)
    if not warp4:
        return make_cycle(job)
    flags = job.model.opt.enableflags
    # MJWarp makes its own model here. The observation model still evaluates the
    # shelf contact of every piece, including stock at rest on a sleeping island.
    job.model.opt.enableflags |= mujoco.mjtEnableBit.mjENBL_SLEEP
    try:
        engine = make_cycle(job, **options)
    finally:
        job.model.opt.enableflags = flags
    return engine
