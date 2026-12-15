"""Persona 1 today: the cookbook's minimal simulation (without the writer)."""
import jupedsim as jps
import shapely

builder = jps.GeometryBuilder()
room = builder.add_region(polygon=shapely.box(0, 0, 10, 10), height=0.0)
simulation = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=builder.build())

exit_ = simulation.add_target(jps.Exit([(shapely.box(9, 4, 10, 6), room)]))
route = simulation.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_)])

positions = jps.distribute_by_number(
    polygon=shapely.box(0, 0, 4, 10), number_of_agents=20,
    distance_to_agents=0.5, distance_to_polygon=0.3, seed=1)
for position in positions:
    simulation.add_agent(room.at(*position), route=route)

with simulation:
    while simulation.agent_count() > 0 and simulation.iteration_count() < 5000:
        simulation.iterate()
    print(f"t = {simulation.elapsed_time():.1f} s: {simulation.agent_count()} agents still inside")
