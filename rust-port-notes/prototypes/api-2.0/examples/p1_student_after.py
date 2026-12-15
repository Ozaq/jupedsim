"""Persona 1 with prototype 2: the cookbook's minimal simulation."""
import jupedsim as jps
import shapely

builder = jps.GeometryBuilder()
room = builder.add_region(polygon=shapely.box(0, 0, 10, 10), height=0.0)
simulation = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=builder.build())

exit_ = simulation.add_target(jps.Exit(shapely.box(9, 4, 10, 6), room))
route = simulation.add_route(exit_)

positions = jps.distribute_by_number(
    polygon=shapely.box(0, 0, 4, 10), number_of_agents=20,
    distance_to_agents=0.5, distance_to_polygon=0.3, seed=1)
simulation.add_agents(positions, region=room, route=route)

with simulation:
    result = simulation.run(max_time=50)
print(f"t = {simulation.elapsed_time():.1f} s: {result.agents_left} agents still inside ({result.reason})")
