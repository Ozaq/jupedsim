"""Persona 3 (today's API): two floors, a stair, two exits; exit A closes at t=10 s.
Slower walking on stairs. Count people per floor over time. [F#] = friction."""
import collections
import jupedsim as jps
import numpy as np
import shapely

def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

b = jps.GeometryBuilder()
# [F1] the stair edge must be an EDGE of the polygon: I have to add vertices (20,4),(20,6) to the floor
ground = b.add_region(boundary=[(0, 0), (20, 0), (20, 4), (20, 6), (20, 10), (0, 10)], height=0.0, name="ground")
upper = b.add_region(boundary=[(26, 0), (46, 0), (46, 10), (26, 10), (26, 6), (26, 4)], height=3.0, name="upper")
stair = b.connect_regions(from_region=ground, from_edge=((20, 4), (20, 6)),
                          to_region=upper, to_edge=((26, 4), (26, 6)), name="stair")
geometry = b.build()

sim = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=geometry)
exit_a = sim.add_target(jps.Exit([(rect(0, 0, 1, 2), ground)]), name="A")
exit_b = sim.add_target(jps.Exit([(rect(0, 8, 1, 10), ground)]), name="B")
# [F2] one route object per exit although there is nothing "route" about it
to_a = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_a)], name="to A")
to_b = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_b)], name="to B")
# what I actually wanted: "the nearer of A and B" -> one Exit with two areas (but then I cannot close one),
# or LeastTargetedTransition (balances counts, not distance). No "nearest target" transition.  [F3]

pos = jps.distribute_by_number(polygon=shapely.box(30, 0, 46, 10), number_of_agents=40,
                               distance_to_agents=0.5, distance_to_polygon=0.3, seed=3)
v0 = {}
for i, p in enumerate(pos):
    a = sim.add_agent(upper.at(*p), route=to_a if i % 2 == 0 else to_b)
    v0[a.id] = a.state.desired_speed

per_floor = []
closed = False
with sim:
    while sim.agent_count() > 0 and sim.elapsed_time() < 200:
        # [F4] slower on stairs: every user writes this loop; 2 native calls per agent and step
        for agent in sim.agents():
            on_stair = agent.location.region == stair         # Location.region gives a Region; fine
            agent.state.desired_speed = v0[agent.id] * (0.6 if on_stair else 1.0)
        if not closed and sim.elapsed_time() >= 10.0:
            closed = True
            for agent in sim.agents():
                if agent.current_target == exit_a:            # [F5] RouteTarget | Location union: OK with ==
                    agent.reroute(route=to_b)
            # [F6] "closing" an exit is only this convention; agents inside A's area in that step still leave
        sim.iterate()
        if sim.iteration_count() % 100 == 0:
            ids, xyz, region_ids = sim.agent_locations()
            # [F7] region ids -> names by hand
            counts = collections.Counter(geometry.region(int(r)).name for r in region_ids)
            per_floor.append((sim.elapsed_time(), dict(counts)))
    print("evacuation time", sim.elapsed_time(), "left", sim.agent_count())
for t, c in per_floor[:8]:
    print(f"{t:5.1f} {c}")
