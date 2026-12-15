"""Prototype 4, before and after: run with the baseline build and with the patched one."""
import pickle
import jupedsim as jps, shapely

b = jps.GeometryBuilder(); room = b.add_region(polygon=shapely.box(0, 0, 10, 10), height=0.0)
geometry = b.build()
model = jps.CollisionFreeSpeedModel()
state = jps.CollisionFreeSpeedModelState(desired_speed=1.5, radius=0.2)
print("repr:    ", repr(state)[:90])
print("equal:   ", state == jps.CollisionFreeSpeedModelState(desired_speed=1.5, radius=0.2))
try: print("pickle:  ", pickle.loads(pickle.dumps(state)).desired_speed)
except Exception as e: print("pickle:  ", type(e).__name__, e)
sim = jps.Simulation(model=model, geometry=geometry)
try: jps.Simulation(model=model, geometry=geometry); print("reuse:    a second simulation with the same model object")
except Exception as e: print("reuse:   ", type(e).__name__, e)
exit_ = sim.add_target(jps.Exit([(shapely.box(9, 4, 10, 6), room)]))
route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_)])
agent = sim.add_agent(room.at(1, 5), route=route, state=state)
for name, value in (("desired_speed", -1.0), ("radius", float("nan"))):
    try:
        setattr(agent.state, name, value)
        sim.iterate(100)
        print(f"set {name}={value}: accepted; after 1 s the agent is at {agent.location.xy}")
    except jps.SimulationError as e:
        print(f"set {name}={value}: {type(e).__name__}: {e}")
