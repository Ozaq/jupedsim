"""Persona 8: v1.4.3 examples/example4.py (queue -> waypoint -> round robin to 3 exits)
migrated to today's 2.0 API. Each [M#] is a change the user has to find out."""
import pathlib, tempfile
import jupedsim as jps

area = [(-8, -8), (-24, -8), (-24, 8), (-8, 8), (-8, 24), (8, 24), (8, 8), (24, 8),
        (24, -8), (8, -8), (8, -24), (-8, -24)]
# [M1] geometry=area  ->  GeometryBuilder, add_region(boundary=..., height=0.0), build()
builder = jps.GeometryBuilder()
region = builder.add_region(boundary=area, height=0.0)
out = pathlib.Path(tempfile.mkdtemp()) / "example4_out.h5"
simulation = jps.Simulation(
    model=jps.CollisionFreeSpeedModel(),
    geometry=builder.build(),
    # [M2] SqliteTrajectoryWriter is gone -> Hdf5TrajectoryWriter (and every_nth_frame default 4 stays)
    trajectory_writer=jps.Hdf5TrajectoryWriter(output_file=out),
)
# [M3] add_exit_stage(polygon) -> add_target(jps.Exit([(polygon, region)])); returns a handle, not an int
exit_left = simulation.add_target(jps.Exit([([(-24, -8), (-24, 8), (-23, 8), (-23, -8)], region)]))
exit_top = simulation.add_target(jps.Exit([([(-8, 24), (8, 24), (8, 23), (-8, 23)], region)]))
exit_right = simulation.add_target(jps.Exit([([(24, -8), (24, 8), (23, 8), (23, -8)], region)]))
# [M4] add_queue_stage is gone, no replacement. Emulation: a holding waypoint that ends route 1,
#      and my own FIFO that reroutes one agent per second onto route 2.
holding = simulation.add_target(jps.Waypoint([([(-7, -12), (7, -12), (7, -9), (-7, -9)], region)]))
# [M5] add_waypoint_stage((0, 0), 1) -> Waypoint with a polygon; circle_to_polygon(center=, radius=)
waypoint_middle = simulation.add_target(
    jps.Waypoint([(jps.circle_to_polygon(center=(0, 0), radius=1), region)]))
# [M6] JourneyDescription + set_transition_for_stage -> list of transition objects; first target is a
#      transition from AGENT_LOCATION instead of stage_id= in the agent parameters
to_holding = simulation.add_route([jps.FixedTransition(jps.AGENT_LOCATION, holding)])
onward = simulation.add_route([
    jps.FixedTransition(jps.AGENT_LOCATION, waypoint_middle),
    # [M7] create_round_robin_transition([(id, w), ...]) -> RoundRobinTransition(source, {target: w})
    jps.RoundRobinTransition(waypoint_middle, {exit_left: 5, exit_top: 1, exit_right: 3}),
])
# [M8] CollisionFreeSpeedModelAgentParameters(journey_id=, stage_id=, position=, radius=) ->
#      add_agent(region.at(x, y), route=, state=CollisionFreeSpeedModelState(radius=))
#      and CollisionFreeSpeedModel now means the former V2 with other defaults (radius 0.119!)
for y in range(-23, -12, 2):
    for x in range(-7, 8, 2):
        simulation.add_agent(region.at(x, y), route=to_holding,
                             state=jps.CollisionFreeSpeedModelState(radius=0.3))
fifo = []
counts = {}
with simulation:   # [M9] must close (or with) or the file is incomplete
    while simulation.agent_count() > 0 and simulation.iteration_count() < 30000:
        simulation.iterate()
        for rec in simulation.reached_targets():
            if rec.target == holding:
                fifo.append(rec.agent_id)
        for rec in simulation.removed_agents():
            counts[rec.exit.name or rec.exit.id] = counts.get(rec.exit.name or rec.exit.id, 0) + 1
        if simulation.iteration_count() > 500 and simulation.iteration_count() % 100 == 0 and fifo:
            simulation.agent(fifo.pop(0)).reroute(route=onward)   # queue.pop(1)
    # [M10] elapsed_time()/agent_count() raise after the with block ("not allowed in state Closed")
    print("done at", simulation.elapsed_time(), counts, "left:", simulation.agent_count())
