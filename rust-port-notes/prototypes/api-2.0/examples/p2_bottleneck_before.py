"""Persona 2 (today's API): bottleneck study, sweep over width and seeds,
measure flow at the door, density in front of it, travel times.
Written the way the cookbook teaches. Comments mark friction: [F#]."""
import pathlib
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor

import jupedsim as jps
import numpy as np
import pandas as pd
import pedpy
import shapely
from jupedsim.hdf5_serialization import Hdf5TrajectoryLoader


def run(width: float, seed: int, n_agents: int = 60, out_dir=None):
    room = shapely.box(0, 0, 10, 10)
    door = shapely.box(10, 5 - width / 2, 10.5, 5 + width / 2)
    outside = shapely.box(10.5, 0, 14, 10)
    area = shapely.union_all([room, door, outside])

    builder = jps.GeometryBuilder()
    region = builder.add_region(polygon=area, height=0.0)   # [F1] height= required for a flat study
    out = pathlib.Path(out_dir) / f"w{width}_s{seed}.h5"
    sim = jps.Simulation(
        model=jps.CollisionFreeSpeedModel(),
        geometry=builder.build(),
        trajectory_writer=jps.Hdf5TrajectoryWriter(output_file=out, every_nth_frame=10),
    )
    # [F2] list of (polygon, region) tuples for the 99 % case "one polygon"
    exit_ = sim.add_target(jps.Exit([(shapely.box(13, 0, 14, 10), region)]))
    # [F3] a route + transition + AGENT_LOCATION for "walk to the exit"
    route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_)])

    positions = jps.distribute_by_number(
        polygon=shapely.box(0, 0, 6, 10), number_of_agents=n_agents,
        distance_to_agents=0.4, distance_to_polygon=0.3, seed=seed)
    rng = np.random.default_rng(seed)
    speeds = rng.normal(1.34, 0.26, n_agents).clip(0.5, 2.0)
    start_time = {}
    for (x, y), v in zip(positions, speeds):                   # [F4] loop, one call and one state object per agent
        a = sim.add_agent(region.at(x, y), route=route,
                          state=jps.CollisionFreeSpeedModelState(desired_speed=float(v)))  # [F5] numpy float OK? cast to be sure
        start_time[a.id] = 0.0

    # [F6] every script re-implements "run until empty or time limit"
    exit_times = {}
    with sim:
        while sim.agent_count() > 0 and sim.elapsed_time() < 120:
            sim.iterate()
            for rec in sim.removed_agents():                   # [F7] must be polled after EVERY iterate(1); iterate(100) keeps
                exit_times[rec.agent_id] = rec.time            #      only the records of that call
        t_end = sim.elapsed_time()
        left = sim.agent_count()

    # ---- analysis ----
    # [F8] no public helper from file -> pandas / PedPy; copy from jupedsim.internal.notebook_utils
    with Hdf5TrajectoryLoader(out) as loader:
        (region_id,) = loader.load_region_ids()                # [F9] per region only
        res = loader.load_region_trajectory(region_id)
    df = pd.DataFrame(**res["frame"])                          # [F10] dict-of-dict protocol, has to be known
    traj = pedpy.TrajectoryData(data=df, frame_rate=res["fps"])
    walkable = pedpy.WalkableArea(res["wkt"])

    line = pedpy.MeasurementLine([(10.25, 5 - width / 2), (10.25, 5 + width / 2)])
    speed = pedpy.compute_individual_speed(traj_data=traj, frame_step=5,
                                           speed_calculation=pedpy.SpeedCalculation.BORDER_SINGLE_SIDED)
    nt, crossing = pedpy.compute_n_t(traj_data=traj, measurement_line=line)
    flow = pedpy.compute_flow(nt=nt, crossing_frames=crossing, individual_speed=speed,
                              delta_frame=50, frame_rate=traj.frame_rate)
    area_m = pedpy.MeasurementArea(shapely.box(8, 4, 10, 6))
    dens = pedpy.compute_classic_density(traj_data=traj, measurement_area=area_m)
    return dict(width=width, seed=seed, t_evac=t_end, left=left,
                mean_exit_time=float(np.mean(list(exit_times.values()))) if exit_times else np.nan,
                J=float(flow["flow"].mean()) if len(flow) else np.nan,
                rho_max=float(dens["density"].max()))


def _job(args):
    return run(*args)


if __name__ == "__main__":
    t0 = time.perf_counter()
    with tempfile.TemporaryDirectory() as d:
        jobs = [(w, s, 60, d) for w in (0.8, 1.2) for s in (1, 2)]
        with ProcessPoolExecutor(4) as pool:
            rows = list(pool.map(_job, jobs))
    print(pd.DataFrame(rows).to_string())
    print(f"{time.perf_counter() - t0:.1f} s")
