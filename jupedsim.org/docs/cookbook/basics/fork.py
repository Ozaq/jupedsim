# SPDX-License-Identifier: LGPL-3.0-or-later
"""Shows: try several continuations of one simulation state.

``Simulation.fork()`` copies a running simulation. The copy goes on exactly as
the original would, until something is changed in one of them. Here 60 agents
share two exits. After 3 s, the west exit gets blocked in one of two forks.

Run: python fork.py
"""

import jupedsim as jps
import shapely

geo_builder = jps.GeometryBuilder()
room = geo_builder.add_region(polygon=shapely.box(0, 0, 20, 10), height=0.0)

simulation = jps.Simulation(
    model=jps.CollisionFreeSpeedModel(),
    geometry=geo_builder.build(),
)
west = simulation.add_target(
    jps.Exit([(shapely.box(0, 4, 1, 6), room)]), name="west"
)
east = simulation.add_target(
    jps.Exit([(shapely.box(19, 4, 20, 6), room)]), name="east"
)
both = simulation.add_route(
    [jps.LeastTargetedTransition(jps.AGENT_LOCATION, [west, east])]
)
simulation.add_route(
    [jps.FixedTransition(jps.AGENT_LOCATION, east)], name="east only"
)
for position in jps.distribute_by_number(
    polygon=shapely.box(6, 1, 14, 9),
    number_of_agents=60,
    distance_to_agents=0.5,
    distance_to_polygon=0.3,
    seed=1,
):
    simulation.add_agent(room.at(*position), route=both)

simulation.iterate(300)

# [recipe-start]
as_planned = simulation.fork()
blocked = simulation.fork()
for agent in blocked.agents():
    if agent.current_target == blocked.target("west"):
        agent.reroute(route=blocked.route("east only"))

for title, branch in {"as planned": as_planned, "blocked": blocked}.items():
    while branch.agent_count() > 0:
        branch.iterate()
    print(f"{title}: everyone left after {branch.elapsed_time():.1f} s")
print(f"The original is still at {simulation.elapsed_time():.1f} s")
# [recipe-end]
