import time, numpy as np, shapely, jupedsim as jps

def t(label, fn, n=1):
    t0 = time.perf_counter(); r = None
    for _ in range(n): r = fn()
    dt = (time.perf_counter() - t0) / n
    print(f"{label:55s} {dt*1e3:9.3f} ms")
    return r

b = jps.GeometryBuilder()
room = b.add_region(polygon=shapely.box(0, 0, 100, 100), height=0.0)
geo = b.build()
sim = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=geo)
ex = sim.add_target(jps.Exit([(shapely.box(99, 0, 100, 100), room)]))
route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, ex)])
N = 5000
pos = t("distribute_by_number 5000", lambda: jps.distribute_by_number(polygon=shapely.box(0, 0, 60, 100), number_of_agents=N, distance_to_agents=0.5, distance_to_polygon=0.3, seed=1))
print(type(pos), type(pos[0]), type(pos[0][0]))
def add():
    for x, y in pos:
        sim.add_agent(room.at(x, y), route=route, state=jps.CollisionFreeSpeedModelState(desired_speed=1.3))
t("add 5000 agents one by one", add)
t("room.at x5000", lambda: [room.at(x, y) for x, y in pos])
t("State() x5000", lambda: [jps.CollisionFreeSpeedModelState(desired_speed=1.3) for _ in pos])
t("iterate (5000 agents)", lambda: sim.iterate(), 5)
t("agent_locations()", lambda: sim.agent_locations(), 20)
t("[a.location.xy for a in agents()]", lambda: [a.location.xy for a in sim.agents()], 3)
t("[a.state.desired_speed for a in agents()]", lambda: [a.state.desired_speed for a in sim.agents()], 3)
t("[a.state.orientation for a in agents()]", lambda: [a.state.orientation for a in sim.agents()], 3)
def setall():
    for a in sim.agents():
        a.state.desired_speed = 1.2
t("set desired_speed for all agents", setall, 3)
t("[a.current_target for a in agents()]", lambda: [a.current_target for a in sim.agents()], 3)
t("[a.leaving ...]", lambda: [a.leaving for a in sim.agents()], 3)
t("agents_in_polygon (big)", lambda: sim.agents_in_polygon(shapely.box(0,0,50,50), region=room), 3)
t("agent ids via agents()", lambda: [a.id for a in sim.agents()], 3)
ids, xyz, rid = sim.agent_locations()
print(ids.dtype, xyz.dtype, rid.dtype, xyz.shape, xyz.flags.owndata, xyz.flags.writeable, ids[:5])
# numpy scalars
for v in (np.float64(1.2), np.float32(1.2), np.int64(1), 1, True, "1.2", None):
    try:
        s = jps.CollisionFreeSpeedModelState(desired_speed=v); print("state", type(v).__name__, s.desired_speed)
    except Exception as e: print("state", type(v).__name__, "ERR", type(e).__name__, e)
for v in (np.float64(1.2), np.float32(1.2), np.int64(1)):
    try: print("at", type(v).__name__, room.at(v, v))
    except Exception as e: print("at", type(v).__name__, "ERR", e)
try: print(room.at(*np.array([1.5, 2.5])))
except Exception as e: print("at array ERR", e)
try: print(room.at(np.array([1.5, 2.5])))
except Exception as e: print("at array-1arg ERR", e)
try: print(room.at((1.5, 2.5)))
except Exception as e: print("at tuple ERR", e)
sim.close()
