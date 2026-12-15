"""Persona 5 (today's API): gymnasium-style environment. One controlled agent
walks through a counterflow crowd. action = heading angle; obs = own position
and the 5 nearest neighbours (relative position and velocity). [F#] friction."""
import math, time
import jupedsim as jps, numpy as np, shapely

class CrowdEnv:
    def __init__(self, n=40, seed=0):
        self.n, self.seed = n, seed
        self._prev = None

    def reset(self):
        # [F1] everything is rebuilt for every episode: geometry, floor fields, 40 add_agent calls.
        #      (fork() of a prepared simulation would do, see after.)
        b = jps.GeometryBuilder()
        self.room = b.add_region(polygon=shapely.box(0, 0, 20, 6), height=0.0)
        self.sim = jps.Simulation(model=jps.CollisionFreeSpeedModel(), geometry=b.build())
        ex = self.sim.add_target(jps.Exit([(shapely.box(0, 0, 0.5, 6), self.room)]))
        route = self.sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, ex)])
        pos = jps.distribute_by_number(polygon=shapely.box(8, 0, 20, 6), number_of_agents=self.n,
                                       distance_to_agents=0.5, distance_to_polygon=0.3, seed=self.seed)
        for p in pos:
            self.sim.add_agent(self.room.at(*p), route=route)
        self.me = self.sim.add_agent(self.room.at(1.5, 3), steer_to=self.room.at(2.5, 3))
        self._prev = None
        return self._obs()

    def _obs(self):
        ids, xyz, _ = self.sim.agent_locations()
        # [F2] velocities are not available: difference of two position snapshots, matched by id by hand
        t = self.sim.elapsed_time()
        vel = np.zeros((len(ids), 2))
        if self._prev is not None:
            pids, pxy, pt = self._prev
            common, ia, ib = np.intersect1d(ids, pids, return_indices=True)
            vel[ia] = (xyz[ia, :2] - pxy[ib]) / (t - pt)
        self._prev = (ids.copy(), xyz[:, :2].copy(), t)
        i = int(np.nonzero(ids == self.me.id)[0][0])      # [F3] id -> row lookup by hand, order "unspecified"
        rel = xyz[:, :2] - xyz[i, :2]
        d = np.hypot(*rel.T); d[i] = np.inf
        k = np.argsort(d)[:5]
        return np.concatenate([xyz[i, :2], rel[k].ravel(), vel[k].ravel()])

    def step(self, heading):
        x, y = self.me.location.xy
        tx, ty = x + math.cos(heading), y + math.sin(heading)
        # [F4] steering needs a Location; a point outside the region raises, so I clamp by hand
        tx, ty = min(max(tx, 0.3), 19.7), min(max(ty, 0.3), 5.7)
        self.me.reroute(steer_to=self.room.at(tx, ty))
        self.sim.iterate(10)                              # [F5] no "advance by 0.1 s"
        obs = self._obs()
        x, _ = self.me.location.xy
        terminated = x > 18.0
        truncated = self.sim.elapsed_time() > 60
        return obs, x, terminated, truncated, {}

env = CrowdEnv()
t0 = time.perf_counter(); obs = env.reset(); t_reset = time.perf_counter() - t0
t0 = time.perf_counter(); steps = 0
done = False
while not done:
    obs, reward, term, trunc, _ = env.step(0.0 if obs[1] > 1.0 else 0.3)
    steps += 1; done = term or trunc
print(f"reset {t_reset*1e3:.1f} ms, {steps} env steps, {(time.perf_counter()-t0)/steps*1e3:.2f} ms/step, x={reward:.1f} t={env.sim.elapsed_time():.1f}s")
t0 = time.perf_counter()
for _ in range(20): env.reset()
print(f"reset x20: {(time.perf_counter()-t0)/20*1e3:.1f} ms each")
# what a fork-based reset costs today
proto = env.sim
t0 = time.perf_counter()
for _ in range(20): f = proto.fork()
print(f"fork x20: {(time.perf_counter()-t0)/20*1e3:.3f} ms each")
