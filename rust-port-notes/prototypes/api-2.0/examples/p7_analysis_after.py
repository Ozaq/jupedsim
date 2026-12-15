"""Persona 7 with prototype 1: the same analysis as p7_analysis_before.py."""
import pathlib, tempfile
import jupedsim as jps, pandas as pd, pedpy, shapely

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
names = {wp.id: wp.name, ex.id: ex.name}
with sim:
    while sim.agent_count() > 0 and sim.elapsed_time() < 300:
        sim.iterate(100)                       # no polling: the events are in the file

run = jps.load_trajectory(out)                 # or jps.TrajectoryRecorder() without a file
df = run.to_dataframe()                        # id, frame, time, x, y, z, region_id
reached = pd.DataFrame(run.reached_targets)
removed = pd.DataFrame(run.removals)
print(run)
print(f"{len(df)} rows, dtypes: {dict(df.dtypes)}")
traj_upper, area_upper = run.to_pedpy(region=upper)
speed = pedpy.compute_individual_speed(traj_data=traj_upper, frame_step=5,
                                       speed_calculation=pedpy.SpeedCalculation.BORDER_SINGLE_SIDED)
print("mean speed on upper floor:", round(float(speed["speed"].mean()), 3))
print(reached.assign(event=reached["target_id"].map(names)).groupby("event")["time"].agg(["count", "mean", "max"]).round(2))
print("evacuation time", removed["time"].max())
