"""Persona 4: custom model in Python. Probing what a model author runs into."""
import dataclasses, math, time, traceback
import jupedsim as jps, shapely, numpy as np

def attempt(label, fn):
    try:
        r = fn(); print(f"OK   {label}: {r!r}"[:400]); return r
    except BaseException as e:
        print(f"ERR  {label}: {type(e).__name__}: {str(e)[:500]}")

@dataclasses.dataclass(frozen=True)
class S:
    v0: float = 1.2
    radius: float = 0.2
    velocity: tuple = (0.0, 0.0)

seen = {}
class M(jps.CustomOperationalModel):
    def __init__(self, mode="ok"):
        self.mode = mode
    def compute_next_state(self, state, step):
        if "dir" not in seen:
            seen["dir"] = [a for a in dir(step) if not a.startswith("_")]
            nb = step.other_agents_in_range(5.0)
            seen["nb"] = [a for a in dir(nb[0]) if not a.startswith("_")] if nb else None
            w = step.walls_in_range(5.0)
            seen["wall"] = [a for a in dir(w[0]) if not a.startswith("_")] if w else None
            seen["step_repr"] = repr(step)
        ex, ey = step.route_orientation
        if self.mode == "ok":
            return dataclasses.replace(state, velocity=(ex*state.v0, ey*state.v0)), (ex*state.v0*step.dt, ey*state.v0*step.dt)
        if self.mode == "same_state":
            return state, (0.0, 0.0)
        if self.mode == "numpy":
            return dataclasses.replace(state), np.array([ex, ey]) * state.v0 * step.dt
        if self.mode == "list":
            return dataclasses.replace(state), [ex*0.01, ey*0.01]
        if self.mode == "only_move":
            return (ex*0.01, ey*0.01)
        if self.mode == "none":
            return None
        if self.mode == "nan":
            return dataclasses.replace(state), (float("nan"), 0.0)
        if self.mode == "through_wall":
            return dataclasses.replace(state), (0.0, -5.0)
        if self.mode == "raise":
            raise RuntimeError("boom in model")
        if self.mode == "big":
            return dataclasses.replace(state), (3.0, 0.0)

def make(mode, n=1):
    b = jps.GeometryBuilder()
    room = b.add_region(polygon=shapely.box(0, 0, 10, 10), height=0.0)
    sim = jps.Simulation(model=M(mode), geometry=b.build())
    ex = sim.add_target(jps.Exit([(shapely.box(9, 4, 10, 6), room)]))
    r = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, ex)])
    for i in range(n):
        sim.add_agent(room.at(1 + 0.6 * i, 1), route=r, state=S())
    return sim, room, r

sim, room, r = make("ok", 3)
attempt("iterate ok", lambda: sim.iterate(10))
print(seen)
attempt("agent.state", lambda: next(sim.agents()).state)
attempt("add_agent without state", lambda: sim.add_agent(room.at(5,5), route=r))
attempt("add_agent overlapping (no constraint check by default)", lambda: sim.add_agent(next(sim.agents()).location, route=r, state=S()))
for mode in ["same_state", "numpy", "list", "only_move", "none", "nan", "through_wall", "raise", "big"]:
    sim, room, r = make(mode, 2)
    attempt(f"mode={mode}", lambda: sim.iterate(3))
    attempt(f"   usable after error? iterate again", lambda: sim.iterate(1))
    attempt(f"   positions", lambda: [a.location.xy for a in sim.agents()])
    sim.close()

# speed of a trivial python model
sim, room, r = make("ok", 0)
pos = jps.distribute_by_number(polygon=shapely.box(0,0,8,10), number_of_agents=300, distance_to_agents=0.4, distance_to_polygon=0.3, seed=1)
for p in pos: sim.add_agent(room.at(*p), route=r, state=S())
t0 = time.perf_counter(); sim.iterate(50); print("python model: ms/step for 300 agents", (time.perf_counter()-t0)/50*1e3)
sim.close()
