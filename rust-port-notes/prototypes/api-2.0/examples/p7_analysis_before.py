"""Persona 7 (today's API): analyse a finished run with numpy / pandas / PedPy.
Two floors. Wanted: one DataFrame (id, frame, time, x, y, z, region), individual
speeds, per-agent evacuation time, when did each agent pass the waypoint. [F#]"""
import pathlib, tempfile, time
import jupedsim as jps, numpy as np, pandas as pd, pedpy, shapely
from jupedsim.hdf5_serialization import Hdf5TrajectoryLoader

def rect(x0, y0, x1, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
b = jps.GeometryBuilder()
ground = b.add_region(boundary=[(0, 0), (20, 0), (20, 4), (20, 6), (20, 10), (0, 10)], height=0.0, name="ground")
upper = b.add_region(boundary=[(26, 0), (46, 0), (46, 10), (26, 10), (26, 6), (26, 4)], height=3.0, name="upper")
b.connect_regions(from_region=ground, from_edge=((20, 4), (20, 6)), to_region=upper, to_edge=((26, 4), (26, 6)), name="stair")
out = pathlib.Path(tempfile.mkdtemp()) / "run.h5"
sim = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=b.build(),
                     trajectory_writer=jps.Hdf5TrajectoryWriter(output_file=out, every_nth_frame=10))
wp = sim.add_target(jps.Waypoint([(rect(21, 4, 22, 6), sim.geometry.region("stair"))]), name="stair foot")
ex = sim.add_target(jps.Exit([(rect(0, 4, 1, 6), ground)]), name="exit")
route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, wp), jps.FixedTransition(wp, ex)])
for p in jps.distribute_by_number(polygon=shapely.box(30, 0, 46, 10), number_of_agents=60,
                                  distance_to_agents=0.5, distance_to_polygon=0.3, seed=3):
    sim.add_agent(upper.at(*p), route=route)

# --- events: must be collected during the run, by hand ---                      [F1]
events = []
with sim:
    while sim.agent_count() > 0 and sim.elapsed_time() < 300:
        sim.iterate()
        for r in sim.reached_targets():
            # [F2] r.target is RouteTarget | Location; r.location is a Location object -> flatten by hand
            events.append((r.agent_id, getattr(r.target, "name", None), r.time, r.location.x, r.location.y))
        for r in sim.removed_agents():
            events.append((r.agent_id, "removed", r.time, np.nan, np.nan))
ev = pd.DataFrame(events, columns=["id", "event", "time", "x", "y"])

# --- trajectories -> one DataFrame ---
t0 = time.perf_counter()
with Hdf5TrajectoryLoader(out) as loader:
    parts = []
    for rid in loader.load_region_ids():                       # [F3] one call per region,
        res = loader.load_region_trajectory(rid)               #      each reads the whole dataset again
        df = pd.DataFrame(**res["frame"])                      # [F4] columns id, frame, x, y only: z is dropped
        df["region_id"] = rid                                  # [F5] add region by hand; names are not in the file
        parts.append(df)
    fps = res["fps"]
df = pd.concat(parts).sort_values(["frame", "id"], ignore_index=True)
df["time"] = df["frame"] / fps                                 # [F6] time by hand
print(f"loader -> DataFrame: {(time.perf_counter() - t0) * 1e3:.1f} ms, {len(df)} rows, dtypes: {dict(df.dtypes)}")

# --- PedPy on a multi-floor run: one region at a time, or project everything ---  [F7]
with Hdf5TrajectoryLoader(out) as loader:
    res = loader.load_region_trajectory(upper.id)
traj_upper = pedpy.TrajectoryData(data=pd.DataFrame(**res["frame"]), frame_rate=res["fps"])
speed = pedpy.compute_individual_speed(traj_data=traj_upper, frame_step=5,
                                       speed_calculation=pedpy.SpeedCalculation.BORDER_SINGLE_SIDED)
print("mean speed on upper floor:", round(float(speed["speed"].mean()), 3))
print(ev.groupby("event")["time"].agg(["count", "mean", "max"]).round(2))
print("file size kB:", out.stat().st_size // 1024)
