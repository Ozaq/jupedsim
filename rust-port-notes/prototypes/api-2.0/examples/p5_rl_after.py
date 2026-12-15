"""Persona 5 with prototype 3 (arrays) and the existing fork(): the same environment."""
import math, time
import jupedsim as jps, numpy as np, shapely

class CrowdEnv:
    def __init__(self, n=40, seed=0):
        b = jps.GeometryBuilder()
        self.room = b.add_region(polygon=shapely.box(0, 0, 20, 6), height=0.0)
        sim = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=b.build())
        ex = sim.add_target(jps.Exit([(shapely.box(0, 0, 0.5, 6), self.room)]))
        route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, ex)])
        pos = jps.distribute_by_number(polygon=shapely.box(8, 0, 20, 6), number_of_agents=n,
                                       distance_to_agents=0.5, distance_to_polygon=0.3, seed=seed)
        for p in pos:
            sim.add_agent(self.room.at(*p), route=route)
        self.me_id = sim.add_agent(self.room.at(1.5, 3), steer_to=self.room.at(2.5, 3)).id
        self._start = sim                       # built once, never iterated

    def reset(self):
        self.sim = self._start.fork()           # 0.003 ms instead of 1.3 ms; floor fields are shared
        self.me = self.sim.agent(self.me_id)
        self._prev = None
        return self._obs()

    def _obs(self):
        d = self.sim.agent_arrays()             # one call, rows ordered by id
        xy = np.column_stack([d["x"], d["y"]])
        t = self.sim.elapsed_time()
        vel = np.zeros_like(xy)
        if self._prev is not None:              # velocity is still not available: see the report
            pids, pxy, pt = self._prev
            ia, ib = np.searchsorted(d["id"], pids), np.arange(len(pids))
            ok = (ia < len(d["id"])) & (d["id"][np.minimum(ia, len(d["id"]) - 1)] == pids)
            vel[ia[ok]] = (xy[ia[ok]] - pxy[ib[ok]]) / (t - pt)
        self._prev = (d["id"], xy, t)
        i = np.searchsorted(d["id"], self.me_id)
        rel = xy - xy[i]
        dist = np.hypot(*rel.T); dist[i] = np.inf
        k = np.argsort(dist)[:5]
        return np.concatenate([xy[i], rel[k].ravel(), vel[k].ravel()])

    def step(self, heading):
        x, y = self.me.location.xy
        tx = min(max(x + math.cos(heading), 0.3), 19.7)
        ty = min(max(y + math.sin(heading), 0.3), 5.7)
        self.me.reroute(steer_to=self.room.at(tx, ty))
        self.sim.iterate(10)
        obs = self._obs()
        x, _ = self.me.location.xy
        return obs, x, x > 18.0, self.sim.elapsed_time() > 60, {}

env = CrowdEnv()
t0 = time.perf_counter(); obs = env.reset(); t_reset = time.perf_counter() - t0
t0 = time.perf_counter(); steps = 0; done = False
while not done:
    obs, reward, term, trunc, _ = env.step(0.0 if obs[1] > 1.0 else 0.3)
    steps += 1; done = term or trunc
print(f"reset {t_reset*1e3:.3f} ms, {steps} env steps, {(time.perf_counter()-t0)/steps*1e3:.2f} ms/step, x={reward:.1f} t={env.sim.elapsed_time():.1f}s")
t0 = time.perf_counter()
for _ in range(20): env.reset()
print(f"reset x20: {(time.perf_counter()-t0)/20*1e3:.3f} ms each")
