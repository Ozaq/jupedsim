import jupedsim as jps
import shapely

builder = jps.GeometryBuilder()
room = builder.add_region(polygon=shapely.box(0, 0, 10, 10), height=0.0)
sim = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=builder.build())
exit_ = sim.add_target(jps.Exit([(shapely.box(9, 4, 10, 6), room)]))
route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_)])
agent = sim.add_agent(room.at(1, 1), route=route, state=jps.SocialForceModelState())  # wrong state type
reveal_type(agent.state)
agent.state.desired_sped = 1.0  # typo
reveal_type(agent.current_target)
print(agent.current_target.name)  # may be a Location
reveal_type(sim.agent_locations())
reveal_type(sim.agents())
reveal_type(sim.reached_targets()[0].target)
sim.add_agent(room.at(1, 2), route=exit_)  # a target, not a route
sim.add_agent((1, 2), route=route)  # not a Location
sim.iterate(1.5)  # not an int
jps.CollisionFreeSpeedModelState(v0=1.0)  # unknown parameter
jps.Simulation(model=jps.CollisionFreeSpeedModel, geometry=builder.build())  # class, not instance
