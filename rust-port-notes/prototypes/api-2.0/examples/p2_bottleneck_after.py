"""Persona 2 with prototypes 1 + 2: the same bottleneck study as p2_bottleneck_before.py."""
import time
from concurrent.futures import ProcessPoolExecutor

import jupedsim as jps
import numpy as np
import pandas as pd
import pedpy
import shapely


def run(width: float, seed: int, n_agents: int = 60):
    room = shapely.box(0, 0, 10, 10)
    door = shapely.box(10, 5 - width / 2, 10.5, 5 + width / 2)
    outside = shapely.box(10.5, 0, 14, 10)

    builder = jps.GeometryBuilder()
    region = builder.add_region(polygon=shapely.union_all([room, door, outside]), height=0.0)
    recorder = jps.TrajectoryRecorder(every_nth_frame=10)         # no file needed
    sim = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=builder.build(),
                         trajectory_writer=recorder)
    route = sim.add_route(sim.add_target(jps.Exit(shapely.box(13, 0, 14, 10), region)))

    positions = jps.distribute_by_number(
        polygon=shapely.box(0, 0, 6, 10), number_of_agents=n_agents,
        distance_to_agents=0.4, distance_to_polygon=0.3, seed=seed)
    rng = np.random.default_rng(seed)
    sim.add_agents(positions, region=region, route=route,
                   desired_speed=rng.normal(1.34, 0.26, n_agents).clip(0.5, 2.0))
    with sim:
        result = sim.run(max_time=120)

    run_ = recorder.trajectory()
    traj, walkable = run_.to_pedpy()
    line = pedpy.MeasurementLine([(10.25, 5 - width / 2), (10.25, 5 + width / 2)])
    speed = pedpy.compute_individual_speed(traj_data=traj, frame_step=5,
                                           speed_calculation=pedpy.SpeedCalculation.BORDER_SINGLE_SIDED)
    nt, crossing = pedpy.compute_n_t(traj_data=traj, measurement_line=line)
    flow = pedpy.compute_flow(nt=nt, crossing_frames=crossing, individual_speed=speed,
                              delta_frame=50, frame_rate=traj.frame_rate)
    dens = pedpy.compute_classic_density(traj_data=traj, measurement_area=pedpy.MeasurementArea(shapely.box(8, 4, 10, 6)))
    return dict(width=width, seed=seed, t_evac=result.time, left=result.agents_left,
                mean_exit_time=float(run_.removals["time"].mean()),
                J=float(flow["flow"].mean()) if len(flow) else np.nan,
                rho_max=float(dens["density"].max()))


def _job(args):
    return run(*args)


if __name__ == "__main__":
    t0 = time.perf_counter()
    jobs = [(w, s) for w in (0.8, 1.2) for s in (1, 2)]
    with ProcessPoolExecutor(4) as pool:
        rows = list(pool.map(_job, jobs))
    print(pd.DataFrame(rows).to_string())
    print(f"{time.perf_counter() - t0:.1f} s")
