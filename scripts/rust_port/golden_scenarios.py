# SPDX-License-Identifier: LGPL-3.0-or-later
# ruff: noqa: N803, N806
"""Scenarios and queries of the golden-trajectory harness, see golden.py.

Every scenario is a function of a ``Ctx``; the registry lives in golden.py.
Determinism rules: fixed seeds (``np.random.RandomState``), a fixed order of
all draws, no wall-clock or id dependent decisions.
"""

from __future__ import annotations

import dataclasses
import functools
import math
import types
from collections.abc import Callable
from typing import Any

import numpy as np
from golden import Ctx, _jps, enc, enc_exception, scenario

# --------------------------------------------------------------------------
# Scenario building blocks
# --------------------------------------------------------------------------

MODELS = [
    "social_force",
    "gcfm",
    "cfsm",
    "cfsm_tordeux",
    "cfsm_motivation",
    "anticipation",
    "warp",
]


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def make_model(name: str, variant: int = 0):
    """A built-in model; variant 1 changes the model level parameters."""
    jps = _jps()
    v = variant
    if name == "social_force":
        if v:
            return jps.SocialForceModel(body_force=90000, friction=180000)
        return jps.SocialForceModel()
    if name == "gcfm":
        if v:
            return jps.GeneralizedCentrifugalForceModel(
                strength_neighbor_repulsion=0.4,
                strength_wall_repulsion=0.3,
                max_neighbor_interaction_distance=1.5,
                max_geometry_interaction_distance=1.5,
                max_neighbor_interpolation_distance=0.2,
                max_geometry_interpolation_distance=0.15,
                max_neighbor_repulsion_force=7,
                max_geometry_repulsion_force=2.5,
            )
        return jps.GeneralizedCentrifugalForceModel()
    if name == "cfsm":
        return jps.CollisionFreeSpeedModel()
    if name == "cfsm_tordeux":
        if v:
            return jps.CollisionFreeSpeedModelTordeux2016(
                strength_neighbor_repulsion=6.0,
                range_neighbor_repulsion=0.15,
                strength_geometry_repulsion=4.0,
                range_geometry_repulsion=0.03,
            )
        return jps.CollisionFreeSpeedModelTordeux2016()
    if name == "cfsm_motivation":
        return jps.MotivationCollisionFreeSpeedModel()
    if name == "anticipation":
        if v:
            return jps.AnticipationVelocityModel(
                pushout_strength=0.2, rng_seed=7
            )
        return jps.AnticipationVelocityModel()
    if name == "warp":
        if v:
            return jps.WarpDriverModel(
                sigma=0.25,
                time_horizon=1.5,
                step_size=0.4,
                time_uncertainty=0.4,
                velocity_uncertainty_x=0.15,
                velocity_uncertainty_y=0.25,
                num_samples=12,
                rng_seed=1234,
            )
        return jps.WarpDriverModel()
    raise KeyError(name)


def make_state(name: str, rng: np.random.RandomState, extreme: bool = False):
    """A state with per-agent parameters drawn from ``rng``.

    The draw order is part of the scenario definition. With ``extreme`` the
    parameters sit near the edges of what the models accept.
    """
    jps = _jps()
    u = rng.uniform
    if name == "social_force":
        return jps.SocialForceModelState(
            mass=u(60, 90),
            desired_speed=u(0.8, 1.6) if not extreme else 0.2,
            reaction_time=u(0.3, 0.7),
            agent_scale=u(1500, 2500),
            obstacle_scale=u(1500, 2500),
            force_distance=u(0.05, 0.12),
            radius=u(0.2, 0.3) if not extreme else 0.15,
        )
    if name == "gcfm":
        return jps.GeneralizedCentrifugalForceModelState(
            speed=u(0.0, 0.3),
            orientation_delay=int(rng.randint(0, 6)),
            mass=u(1.0, 3.0),
            tau=u(0.4, 0.6),
            desired_speed=u(0.9, 1.5) if not extreme else 0.3,
            a_v=u(0.8, 1.2),
            a_min=u(0.15, 0.25),
            b_min=u(0.15, 0.25),
            b_max=u(0.35, 0.45),
        )
    if name == "cfsm":
        return jps.CollisionFreeSpeedModelState(
            strength_neighbor_repulsion=u(2.5, 4.0),
            range_neighbor_repulsion=u(0.1, 0.16),
            strength_geometry_repulsion=u(4.5, 7.0),
            range_geometry_repulsion=u(0.04, 0.07),
            neighbor_repulsion_anisotropy=u(0.3, 0.7),
            time_gap=u(0.8, 1.3),
            desired_speed=u(0.9, 1.5) if not extreme else 0.0,
            radius=u(0.1, 0.2) if not extreme else 0.05,
        )
    if name == "cfsm_tordeux":
        return jps.CollisionFreeSpeedModelTordeux2016State(
            time_gap=u(0.8, 1.3),
            desired_speed=u(0.9, 1.5) if not extreme else 0.0,
            radius=u(0.15, 0.25) if not extreme else 0.4,
        )
    if name == "cfsm_motivation":
        return jps.MotivationCollisionFreeSpeedModelState(
            strength_neighbor_repulsion=u(6, 10),
            range_neighbor_repulsion=u(0.08, 0.13),
            strength_geometry_repulsion=u(4, 6),
            range_geometry_repulsion=u(0.01, 0.04),
            range_x_scale=u(15, 25),
            range_y_scale=u(6, 10),
            theta_max_upper_bound=u(1.2, 1.57),
            agent_buffer=u(0.0, 0.05),
            time_gap=u(0.8, 1.3),
            desired_speed=u(0.9, 1.5) if not extreme else 0.0,
            radius=u(0.15, 0.25) if not extreme else 0.4,
            heading_angle=u(-0.3, 0.3),
        )
    if name == "anticipation":
        return jps.AnticipationVelocityModelState(
            strength_neighbor_repulsion=u(6, 10),
            range_neighbor_repulsion=u(0.08, 0.13),
            wall_buffer_distance=u(0.05, 0.15),
            anticipation_time=u(0.8, 1.2),
            reaction_time=u(0.2, 0.4),
            time_gap=u(0.9, 1.2),
            desired_speed=u(0.9, 1.5) if not extreme else 0.0,
            radius=u(0.15, 0.25) if not extreme else 0.4,
        )
    if name == "warp":
        return jps.WarpDriverModelState(
            radius=u(0.12, 0.2) if not extreme else 0.3,
            desired_speed=u(1.0, 1.4) if not extreme else 0.0,
        )
    raise KeyError(name)


def scatter(
    rng,
    n: int,
    box: tuple[float, float, float, float],
    spacing: float,
    *,
    jitter: float = 0.15,
    keep=None,
) -> list[tuple[float, float]]:
    """``n`` distinct points of a jittered grid in ``box``, in random order.

    ``keep(x, y)`` rejects points (walls, holes).
    """
    x0, y0, x1, y1 = box
    pts = []
    y = y0
    while y <= y1 + 1e-9:
        x = x0
        while x <= x1 + 1e-9:
            px = x + rng.uniform(-jitter, jitter)
            py = y + rng.uniform(-jitter, jitter)
            if keep is None or keep(px, py):
                pts.append((px, py))
            x += spacing
        y += spacing
    order = rng.permutation(len(pts))
    n = min(n, len(pts))
    return [pts[i] for i in order[:n]]


@dataclasses.dataclass
class World:
    geometry: Any
    regions: dict[str, Any]
    # box of start positions (x0, y0, x1, y1) per region
    starts: dict[str, tuple[float, float, float, float]]
    keep: Callable[[float, float], bool] | None = None
    exit_area: list[tuple[float, float]] = dataclasses.field(
        default_factory=list
    )
    exit_region: str = ""


def _outside(holes: list[tuple[float, float, float, float]], pad: float):
    def keep(x, y):
        return not any(
            h[0] - pad <= x <= h[2] + pad and h[1] - pad <= y <= h[3] + pad
            for h in holes
        )

    return keep


def world_bottleneck() -> World:
    jps = _jps()
    b = jps.GeometryBuilder()
    room = b.add_region(
        boundary=[
            (0, 0),
            (10, 0),
            (10, 4.4),
            (11, 4.4),
            (11, 0),
            (20, 0),
            (20, 10),
            (11, 10),
            (11, 5.6),
            (10, 5.6),
            (10, 10),
            (0, 10),
        ],
        height=0.0,
        name="room",
    )
    return World(
        b.build(),
        {"room": room},
        {"room": (1.0, 1.0, 8.5, 9.0)},
        None,
        rect(18.5, 3, 20, 7),
        "room",
    )


def world_obstacles() -> World:
    jps = _jps()
    b = jps.GeometryBuilder()
    holes = [
        [(6, 2), (7, 2), (7, 3.5), (6, 3.5)],
        [(12, 1.5), (13.5, 1.5), (12.5, 3.0)],
        [(19, 2.5), (20, 3.2), (19, 3.9), (18, 3.2)],
        [(24, 0.8), (25.5, 0.8), (25.5, 2.2), (24, 2.2)],
        [(9, 4.2), (10, 4.2), (10, 5.2), (9, 5.2)],
    ]
    room = b.add_region(
        boundary=rect(0, 0, 30, 6), holes=holes, height=0.0, name="corridor"
    )
    boxes = [
        (6, 2, 7, 3.5),
        (12, 1.5, 13.5, 3.0),
        (18, 2.5, 20, 3.9),
        (24, 0.8, 25.5, 2.2),
        (9, 4.2, 10, 5.2),
    ]
    return World(
        b.build(),
        {"corridor": room},
        {"corridor": (0.8, 0.8, 4.8, 5.2)},
        _outside(boxes, 0.4),
        rect(28.5, 0, 30, 6),
        "corridor",
    )


def world_floors() -> World:
    jps = _jps()
    b = jps.GeometryBuilder()
    ground = b.add_region(
        boundary=rect(0, 0, 12, 8),
        holes=[[(4, 3), (5, 3), (5, 4), (4, 4)]],
        height=0.0,
        name="ground",
    )
    upper = b.add_region(
        boundary=rect(16, 0, 28, 8),
        holes=[[(21, 4), (22.5, 4), (22.5, 5.5), (21, 5.5)]],
        height=3.0,
        name="upper",
    )
    b.connect_regions(
        from_region=ground,
        from_edge=((12, 0), (12, 8)),
        to_region=upper,
        to_edge=((16, 0), (16, 8)),
        name="stairs",
    )
    return World(
        b.build(),
        {"ground": ground, "upper": upper},
        {"ground": (0.8, 0.8, 8.0, 7.2), "upper": (17.0, 0.8, 20.0, 7.2)},
        _outside([(4, 3, 5, 4), (21, 4, 22.5, 5.5)], 0.4),
        rect(26, 2, 28, 6),
        "upper",
    )


WORLDS = {
    "bottleneck": world_bottleneck,
    "obstacles": world_obstacles,
    "floors": world_floors,
}


def populate_world(
    ctx: Ctx,
    world: World,
    model: str,
    *,
    n: int,
    seed: int,
    route=None,
    extreme_every: int = 0,
):
    """Add ``n`` agents (per region of ``world.starts``) with varied states."""
    rng = np.random.RandomState(seed)
    agents = []
    for rname, box in world.starts.items():
        count = (
            n if rname == "ground" or len(world.starts) == 1 else max(2, n // 6)
        )
        for k, (x, y) in enumerate(
            scatter(rng, count, box, 0.9, keep=world.keep)
        ):
            ext = bool(extreme_every) and k % extreme_every == extreme_every - 1
            st = make_state(model, rng, ext)
            agents.append(
                ctx.add_agent(
                    world.regions[rname].at(x, y), route=route, state=st
                )
            )
    return agents


def exit_route(ctx: Ctx, world: World):
    exit_ = ctx.add_target(
        _jps().Exit([(world.exit_area, world.regions[world.exit_region])]),
        name="exit",
    )
    return exit_, ctx.add_route(
        [_jps().FixedTransition(_jps().AGENT_LOCATION, exit_)], name="to-exit"
    )


def _model_scenario(model: str, world_name: str, variant: int):
    steps = {"bottleneck": 1500, "obstacles": 1400, "floors": 1400}[world_name]
    dt = 0.01 if world_name == "bottleneck" else 0.02

    def run(ctx: Ctx):
        world = WORLDS[world_name]()
        ctx.make_sim(
            model=make_model(model, variant),
            geometry=world.geometry,
            dt=dt,
        )
        _, route = exit_route(ctx, world)
        populate_world(
            ctx,
            world,
            model,
            n=30,
            seed=1000 + MODELS.index(model) * 10 + variant,
            route=route,
            extreme_every=11,
        )
        ctx.iterate(steps)

    return run, steps


for _m in MODELS:
    for _w, _variant in (("bottleneck", 0), ("obstacles", 1), ("floors", 0)):
        _fn, _steps = _model_scenario(_m, _w, _variant)
        scenario(
            f"model.{_m}.{_w}",
            "models",
            f"{_m} in {_w}"
            + (" (non-default model parameters)" if _variant else "")
            + f", ~30 agents, {_steps} iterations",
        )(_fn)


# --------------------------------------------------------------------------
# Scenarios: features
# --------------------------------------------------------------------------


def _alive(sim, agent) -> bool:
    try:
        sim.agent(agent.id)
    except _jps().NotFoundError:
        return False
    return True


def world_zigzag() -> World:
    jps = _jps()
    b = jps.GeometryBuilder()
    z = b.add_region(
        boundary=[
            (0, 0),
            (12, 0),
            (12, 7),
            (22, 7),
            (22, 10),
            (9, 10),
            (9, 3),
            (0, 3),
        ],
        height=0.0,
        name="zigzag",
    )
    return World(
        b.build(),
        {"zigzag": z},
        {"zigzag": (0.8, 0.7, 7.0, 2.3)},
        None,
        rect(20.5, 7, 22, 10),
        "zigzag",
    )


def world_room(wall_lanes: bool = False) -> World:
    """24 x 12 room; with ``wall_lanes`` an island splits it into two lanes."""
    jps = _jps()
    b = jps.GeometryBuilder()
    holes = []
    boxes = []
    if wall_lanes:
        holes = [[(8, 4), (16, 4), (16, 8), (8, 8)]]
        boxes = [(8, 4, 16, 8)]
    room = b.add_region(
        boundary=rect(0, 0, 24, 12), holes=holes, height=0.0, name="hall"
    )
    return World(
        b.build(),
        {"hall": room},
        {"hall": (1.0, 1.0, 6.0, 11.0)},
        _outside(boxes, 0.4) if boxes else None,
        rect(22, 0, 24, 12),
        "hall",
    )


@scenario(
    "steer.zigzag.cfsm",
    "steering",
    "direct steering around two corners, cfsm, 14 agents to varied targets",
)
def _steer_zigzag_cfsm(ctx):
    world = world_zigzag()
    sim = ctx.make_sim(
        model=make_model("cfsm"), geometry=world.geometry, dt=0.02
    )
    zig = world.regions["zigzag"]
    rng = np.random.RandomState(31)
    targets = [(20.5, 8.5), (21.0, 9.0), (10.5, 9.0), (11.0, 5.0), (10.5, 1.0)]
    pts = scatter(rng, 14, world.starts["zigzag"], 0.8)
    for k, (x, y) in enumerate(pts):
        tx, ty = targets[k % len(targets)]
        ctx.add_agent(
            zig.at(x, y),
            steer_to=zig.at(tx, ty),
            state=make_state("cfsm", rng),
        )
    ctx.iterate(1500)
    # retarget the first agents: back to the start, and onto a route
    exit_, route = exit_route(ctx, world)
    for k, a in enumerate(list(sim.agents())[:6]):
        if k % 2:
            a.reroute(route=route)
        else:
            a.reroute(steer_to=zig.at(1.0, 1.5))
    ctx.iterate(1200)
    ctx.log("current_targets", [a.current_target for a in sim.agents()])


@scenario(
    "steer.zigzag.social_force",
    "steering",
    "direct steering around two corners, social force, 10 agents",
)
def _steer_zigzag_sf(ctx):
    world = world_zigzag()
    ctx.make_sim(model=make_model("social_force"), geometry=world.geometry)
    zig = world.regions["zigzag"]
    rng = np.random.RandomState(32)
    for x, y in scatter(rng, 10, world.starts["zigzag"], 0.9):
        ctx.add_agent(
            zig.at(x, y),
            steer_to=zig.at(21.0, 8.5),
            state=make_state("social_force", rng),
        )
    ctx.iterate(2500)


def _steer_floors(model: str, seed: int):
    def run(ctx):
        world = world_floors()
        sim = ctx.make_sim(
            model=make_model(model), geometry=world.geometry, dt=0.02
        )
        g, u = world.regions["ground"], world.regions["upper"]
        rng = np.random.RandomState(seed)
        up = scatter(rng, 8, world.starts["ground"], 1.3, keep=world.keep)
        down = scatter(rng, 4, world.starts["upper"], 1.3, keep=world.keep)
        for k, (x, y) in enumerate(up):
            ctx.add_agent(
                g.at(x, y),
                steer_to=u.at(24.0 + (k % 3), 1.0 + k % 6),
                state=make_state(model, rng),
            )
        for k, (x, y) in enumerate(down):
            ctx.add_agent(
                u.at(x, y),
                steer_to=g.at(1.0 + k, 1.0 + 2 * k % 7),
                state=make_state(model, rng),
            )
        # same floor, around the pillar
        ctx.add_agent(
            g.at(10.5, 3.5),
            steer_to=g.at(3.0, 3.5),
            state=make_state(model, rng),
        )
        ctx.iterate(1800)
        ctx.log("regions", [a.location.region for a in sim.agents()])

    return run


for _m, _seed in (("cfsm_tordeux", 41), ("warp", 42), ("gcfm", 43)):
    scenario(
        f"steer.floors.{_m}",
        "steering",
        f"direct steering across floors over stairs and round a pillar, {_m}",
    )(_steer_floors(_m, _seed))


@scenario(
    "route.round_robin_least_targeted",
    "routes",
    "round-robin and least-targeted transitions over two routes, cfsm",
)
def _route_rr_lt(ctx):
    jps = _jps()
    world = world_room()
    sim = ctx.make_sim(
        model=make_model("cfsm"), geometry=world.geometry, dt=0.02
    )
    hall = world.regions["hall"]
    wp1 = ctx.add_target(jps.Waypoint([(rect(10, 1, 12, 5), hall)]), name="wp1")
    wp2 = ctx.add_target(
        jps.Waypoint([(rect(10, 7, 12, 11), hall)]), name="wp2"
    )
    exits = [
        ctx.add_target(
            jps.Exit([(rect(22, 0.2 + 4 * i, 24, 3.8 + 4 * i), hall)]),
            name=f"exit{i}",
        )
        for i in range(3)
    ]
    route_a = ctx.add_route(
        [
            jps.RoundRobinTransition(jps.AGENT_LOCATION, {wp1: 2, wp2: 1}),
            jps.LeastTargetedTransition(wp1, [exits[0], exits[1]]),
            jps.RoundRobinTransition(wp2, {exits[1]: 1, exits[2]: 3}),
        ],
        name="a",
    )
    route_b = ctx.add_route(
        [
            jps.LeastTargetedTransition(jps.AGENT_LOCATION, exits),
        ],
        name="b",
    )
    rng = np.random.RandomState(51)
    pts = scatter(rng, 45, world.starts["hall"], 0.9)
    for k, (x, y) in enumerate(pts):
        route = route_b if k % 3 == 2 else route_a
        ft = None
        if k % 7 == 3 and route is route_a:
            ft = wp2
        ctx.add_agent(
            hall.at(x, y),
            route=route,
            first_target=ft,
            state=make_state("cfsm", rng),
        )
    ctx.log("targets", sim.targets())
    ctx.log("routes", sim.routes())
    ctx.iterate(1400)
    ctx.log("current_targets", [a.current_target for a in sim.agents()])


@scenario(
    "route.loop_first_target",
    "routes",
    "waypoint loop with first_target and a second route, tordeux, obstacles",
)
def _route_loop(ctx):
    jps = _jps()
    world = world_obstacles()
    ctx.make_sim(
        model=make_model("cfsm_tordeux"), geometry=world.geometry, dt=0.02
    )
    cor = world.regions["corridor"]
    a = ctx.add_target(jps.Waypoint([(rect(3, 0, 5, 6), cor)]), name="a")
    b = ctx.add_target(jps.Waypoint([(rect(15, 0, 16, 6), cor)]), name="b")
    c = ctx.add_target(jps.Waypoint([(rect(26.5, 0, 28, 6), cor)]), name="c")
    loop = ctx.add_route(
        [
            jps.FixedTransition(jps.AGENT_LOCATION, a),
            jps.FixedTransition(a, b),
            jps.FixedTransition(b, c),
            jps.FixedTransition(c, a),
        ],
        name="loop",
    )
    rng = np.random.RandomState(52)
    for k, (x, y) in enumerate(
        scatter(rng, 16, world.starts["corridor"], 0.9, keep=world.keep)
    ):
        ft = (None, b, c)[k % 3]
        ctx.add_agent(
            cor.at(x, y),
            route=loop,
            first_target=ft,
            state=make_state("cfsm_tordeux", rng),
        )
    ctx.iterate(2600)


@scenario(
    "target.multi_area",
    "routes",
    "waypoint and exit with areas on both floors, motivation cfsm",
)
def _multi_area(ctx):
    jps = _jps()
    world = world_floors()
    sim = ctx.make_sim(
        model=make_model("cfsm_motivation"),
        geometry=world.geometry,
        dt=0.02,
    )
    g, u = world.regions["ground"], world.regions["upper"]
    wp = ctx.add_target(
        jps.Waypoint(
            [
                (rect(9, 0.2, 11, 2), g),
                (rect(17, 6, 19, 7.8), u),
                (rect(6, 5.5, 8, 7.5), g),
            ]
        ),
        name="multi-wp",
    )
    exit_ = ctx.add_target(
        jps.Exit(
            [
                (rect(0, 0, 1.2, 8), g),
                (rect(26, 2, 28, 6), u),
                ([(23, 0), (25, 0), (24, 2)], u),
            ]
        ),
        name="multi-exit",
    )
    route = ctx.add_route(
        [
            jps.FixedTransition(jps.AGENT_LOCATION, wp),
            jps.FixedTransition(wp, exit_),
        ],
        name="via-wp",
    )
    route2 = ctx.add_route(
        [jps.FixedTransition(jps.AGENT_LOCATION, exit_)], name="direct"
    )
    rng = np.random.RandomState(61)
    k = 0
    for rname, n in (("ground", 18), ("upper", 5)):
        for x, y in scatter(rng, n, world.starts[rname], 0.9, keep=world.keep):
            ctx.add_agent(
                world.regions[rname].at(x, y),
                route=route if k % 2 == 0 else route2,
                state=make_state("cfsm_motivation", rng),
            )
            k += 1
    ctx.log(
        "descriptions", [(t.name, repr(t.description)) for t in sim.targets()]
    )
    ctx.iterate(1800)


@scenario(
    "speedfield.custom_and_default",
    "routes",
    "default and custom speed fields set, changed and cleared mid-run",
)
def _speed_fields(ctx):
    jps = _jps()
    world = world_room(wall_lanes=True)
    sim = ctx.make_sim(
        model=make_model("cfsm"),
        geometry=world.geometry,
        dt=0.02,
        floorfield_options=jps.FloorfieldOptions(
            cell_size=0.25, wall_influence_radius=0.4
        ),
    )
    hall = world.regions["hall"]
    exit_ = ctx.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]), name="exit")
    other = ctx.add_target(
        jps.Waypoint([(rect(20, 5, 21.5, 7), hall)]), name="other"
    )
    route = ctx.add_route(
        [jps.FixedTransition(jps.AGENT_LOCATION, exit_)], name="r"
    )
    route2 = ctx.add_route(
        [jps.FixedTransition(jps.AGENT_LOCATION, other)], name="r2"
    )
    rng = np.random.RandomState(71)
    for k, (x, y) in enumerate(
        scatter(rng, 24, world.starts["hall"], 0.9, keep=world.keep)
    ):
        ctx.add_agent(
            hall.at(x, y),
            route=route if k % 4 else route2,
            state=make_state("cfsm", rng),
        )
    default = sim.default_speed_fields()[hall]
    ctx.log("default_initial", default)
    ctx.log("travel_times_exit_initial", sim.travel_times(exit_)[hall])
    cx, cy = default.cell_centers
    ctx.iterate(100)
    low = default.values.copy()
    low[cy < 4.0] = 0.05
    sim.set_default_speed_field(hall, low)
    ctx.log("default_after_set", sim.default_speed_fields()[hall])
    ctx.log("travel_times_exit_slow_low", sim.travel_times(exit_)[hall])
    ctx.iterate(300)
    high = default.values.copy()
    high[cy > 8.0] = 0.03
    sim.set_custom_speed_field(exit_, hall, high)
    ctx.log(
        "has_custom",
        [sim.has_custom_speed_field(t, hall) for t in sim.targets()],
    )
    ctx.log("custom_fields", sim.custom_speed_fields(exit_))
    ctx.log("travel_times_exit_custom", sim.travel_times(exit_)[hall])
    ctx.log("travel_times_other", sim.travel_times(other)[hall])
    ctx.iterate(300)
    sim.clear_custom_speed_field(exit_, hall)
    sim.clear_custom_speed_field(other, hall)
    ctx.log("has_custom_after_clear", sim.has_custom_speed_field(exit_, hall))
    ctx.iterate(200)
    sim.set_default_speed_field(hall, default.values * 1.5)
    ctx.iterate(300)
    ctx.log(
        "travel_time_probe",
        [sim.travel_time(exit_, hall.at(x, 6.0)) for x in (1.0, 5.0, 17.0)],
    )


@scenario(
    "agents.add_remove",
    "routes",
    "agents added and removed mid-run, named agents, placed in targets",
)
def _add_remove(ctx):
    jps = _jps()
    world = world_bottleneck()
    sim = ctx.make_sim(
        model=make_model("cfsm_tordeux"), geometry=world.geometry, dt=0.01
    )
    room = world.regions["room"]
    exit_, route = exit_route(ctx, world)
    wp = ctx.add_target(jps.Waypoint([(rect(14, 1, 16, 9), room)]), name="mid")
    route_wp = ctx.add_route(
        [
            jps.FixedTransition(jps.AGENT_LOCATION, wp),
            jps.FixedTransition(wp, exit_),
        ],
        name="via-mid",
    )
    rng = np.random.RandomState(81)
    pool = scatter(rng, 60, world.starts["room"], 0.8, jitter=0.1)
    nxt = 0

    def add(n, route_=route, name=""):
        nonlocal nxt
        out = []
        for _ in range(n):
            while True:
                x, y = pool[nxt]
                nxt += 1
                if not sim.agents_in_range(room.at(x, y), 0.6):
                    break
            out.append(
                ctx.add_agent(
                    room.at(x, y),
                    route=route_,
                    state=make_state("cfsm_tordeux", rng),
                    name=name if len(out) == 0 else "",
                )
            )
        return out

    first = add(12, name="first")
    add(4, route_wp)
    ctx.iterate(150)
    add(6, name="second")
    victims = [first[1], first[5], sim.agent("second")]
    for v in victims:
        sim.mark_agent_for_removal(v)
    ctx.log("leaving_before", [a.leaving for a in victims])
    ctx.iterate(1)
    ctx.log("removed", sim.removed_agents())
    ctx.log("agent_count", sim.agent_count())
    ctx.call("lookup_removed_name", sim.agent, "second")
    ctx.call("lookup_removed_id", sim.agent, victims[0].id)
    ctx.iterate(100)
    add(5, route_wp, name="second")  # name is free again
    # inside the exit and inside the waypoint: reached on arrival
    ctx.add_agent(
        room.at(19.2, 5.0), route=route, state=make_state("cfsm_tordeux", rng)
    )
    ctx.add_agent(
        room.at(15.0, 5.0),
        route=route_wp,
        state=make_state("cfsm_tordeux", rng),
    )
    ctx.add_agent(
        room.at(2.0, 5.0),
        steer_to=room.at(8.0, 8.0),
        state=make_state("cfsm_tordeux", rng),
    )
    ctx.log("reached_after_add", sim.reached_targets())
    sim.mark_agent_for_removal(sim.agent("second"))
    sim.mark_agent_for_removal(sim.agent("second"))
    ctx.iterate(400)
    add(8)
    # an agent that is about to leave is marked again
    for a in list(sim.agents()):
        if a.leaving:
            sim.mark_agent_for_removal(a)
    ctx.iterate(700)
    ctx.log("final_ids", sorted(a.id for a in sim.agents()))


@scenario(
    "agents.reroute",
    "routes",
    "reroute to other routes, first_target jumps and steering, anticipation",
)
def _reroute(ctx):
    jps = _jps()
    world = world_floors()
    sim = ctx.make_sim(
        model=make_model("anticipation", 1), geometry=world.geometry, dt=0.02
    )
    g, u = world.regions["ground"], world.regions["upper"]
    exit_, route = exit_route(ctx, world)
    w1 = ctx.add_target(jps.Waypoint([(rect(8, 5, 10, 7.5), g)]), name="w1")
    w2 = ctx.add_target(jps.Waypoint([(rect(17, 0.5, 19, 2), u)]), name="w2")
    chain = ctx.add_route(
        [
            jps.FixedTransition(jps.AGENT_LOCATION, w1),
            jps.FixedTransition(w1, w2),
            jps.FixedTransition(w2, exit_),
        ],
        name="chain",
    )
    rng = np.random.RandomState(91)
    agents = []
    for x, y in scatter(rng, 20, world.starts["ground"], 0.9, keep=world.keep):
        agents.append(
            ctx.add_agent(
                g.at(x, y),
                route=route,
                state=make_state("anticipation", rng),
            )
        )
    ctx.iterate(150)
    for k, a in enumerate(agents):
        if k % 4 == 0:
            a.reroute(route=chain)
        elif k % 4 == 1:
            a.reroute(route=chain, first_target=w2)
        elif k % 4 == 2:
            a.reroute(steer_to=u.at(18.0, 6.0))
    ctx.log("targets_after_reroute", [a.current_target for a in agents])
    ctx.iterate(300)
    for k, a in enumerate(agents):
        if not _alive(sim, a):
            continue
        if k % 4 == 0 and not a.leaving:
            a.reroute(first_target=w2)
        elif k % 4 == 2:
            a.reroute(route=chain, first_target=w1)
    ctx.iterate(400)
    for a in agents[:6]:
        if _alive(sim, a) and not a.leaving:
            a.reroute(steer_to=g.at(1.5, 1.5))
    ctx.iterate(600)
    ctx.call("reroute_invalid", agents[0].reroute)
    ctx.iterate(1)


@functools.cache
def custom_models():
    """Python models (built lazily: they subclass the API's base class)."""
    jps = _jps()
    ns = types.SimpleNamespace()

    @dataclasses.dataclass(kw_only=True, frozen=True)
    class PyState:
        desired_speed: float = 1.2
        radius: float = 0.2
        vx: float = 0.0
        vy: float = 0.0
        neighbors: int = 0
        walls: int = 0
        age: int = 0

    class PyModel(jps.CustomOperationalModel):
        """A relaxation model that reads neighbors and walls every step."""

        def compute_next_state(self, state, step):
            dt = step.dt
            ro = step.route_orientation
            fx = (state.desired_speed * ro[0] - state.vx) / 0.5
            fy = (state.desired_speed * ro[1] - state.vy) / 0.5
            seen = 0
            for n in step.other_agents_in_range(1.5):
                rx, ry = n.relative_position
                d = math.hypot(rx, ry)
                if d > 1e-9:
                    mag = 2.0 * math.exp(
                        (n.state.radius + state.radius - d) / 0.3
                    )
                    fx -= mag * rx / d
                    fy -= mag * ry / d
                seen += 1
            nw = 0
            for w in step.walls_in_range(1.0):
                mag = 3.0 * math.exp((state.radius - w.distance) / 0.2)
                fx += mag * w.normal[0]
                fy += mag * w.normal[1]
                nw += 1
            vx = state.vx + fx * dt
            vy = state.vy + fy * dt
            speed = math.hypot(vx, vy)
            cap = 1.5 * state.desired_speed
            if speed > cap:
                vx, vy = vx * cap / speed, vy * cap / speed
            new = dataclasses.replace(
                state,
                vx=vx,
                vy=vy,
                neighbors=seen,
                walls=nw,
                age=state.age + 1,
            )
            return new, (vx * dt, vy * dt)

        def check_model_constraint(self, state, view):
            if not state.radius > 0:
                raise ValueError(f"radius {state.radius} must be positive")

    @dataclasses.dataclass(kw_only=True, frozen=True)
    class Wrapped:
        sub: object
        tag: float = 0.0

    class Delegating(jps.CustomOperationalModel):
        def __init__(self, inner, *, repack_neighbors=True):
            super().__init__()
            self._inner = inner
            self._repack = repack_neighbors

        def compute_next_state(self, state, step):
            if self._repack:
                step = step.with_neighbor_state_mapping(lambda n: n.sub)
            sub, movement = self._inner.compute_next_state(state.sub, step)
            return dataclasses.replace(state, sub=sub), movement

        def seed_agent_state(self, state):
            return dataclasses.replace(
                state, sub=self._inner.seed_state(state.sub)
            )

    ns.PyState, ns.PyModel = PyState, PyModel
    ns.Wrapped, ns.Delegating = Wrapped, Delegating
    return ns


@scenario(
    "custom.python_model",
    "custom",
    "pure Python model reading neighbors and walls, obstacles, 25 agents",
)
def _custom_python(ctx):
    cm = custom_models()
    world = world_obstacles()
    ctx.make_sim(model=cm.PyModel(), geometry=world.geometry, dt=0.02)
    _, route = exit_route(ctx, world)
    rng = np.random.RandomState(101)
    cor = world.regions["corridor"]
    for x, y in scatter(
        rng, 25, world.starts["corridor"], 0.8, jitter=0.1, keep=world.keep
    ):
        ctx.add_agent(
            cor.at(x, y),
            route=route,
            state=cm.PyState(
                desired_speed=rng.uniform(0.9, 1.5),
                radius=rng.uniform(0.15, 0.25),
            ),
        )
    ctx.iterate(1600)


def _delegating(inner: str, seed: int, variant: int = 0):
    def run(ctx):
        cm = custom_models()
        world = world_bottleneck()
        model = cm.Delegating(make_model(inner, variant))
        ctx.make_sim(model=model, geometry=world.geometry, dt=0.01)
        _, route = exit_route(ctx, world)
        rng = np.random.RandomState(seed)
        room = world.regions["room"]
        for k, (x, y) in enumerate(
            scatter(rng, 24, world.starts["room"], 1.0, keep=world.keep)
        ):
            ctx.add_agent(
                room.at(x, y),
                route=route,
                state=cm.Wrapped(sub=make_state(inner, rng), tag=float(k)),
            )
        ctx.iterate(1500)

    return run


for _m, _seed, _v in (
    ("cfsm_motivation", 111, 0),
    ("warp", 112, 1),
    ("anticipation", 113, 0),
):
    scenario(
        f"custom.delegating.{_m}",
        "custom",
        f"Python model delegating to {_m} with neighbor state mapping",
    )(_delegating(_m, _seed, _v))


# --------------------------------------------------------------------------
# Scenarios: large runs for benchmarks
# --------------------------------------------------------------------------


def world_large() -> World:
    jps = _jps()
    b = jps.GeometryBuilder()
    holes = [
        [(23, 4), (25, 4), (25, 11), (23, 11)],
        [(23, 19), (25, 19), (25, 26), (23, 26)],
        [(27, 13), (29, 15), (27, 17), (25, 15)],
    ]
    boxes = [(23, 4, 25, 11), (23, 19, 25, 26), (25, 13, 29, 17)]
    hall = b.add_region(
        boundary=rect(0, 0, 32, 30), holes=holes, height=0.0, name="hall"
    )
    return World(
        b.build(),
        {"hall": hall},
        {"hall": (1.0, 1.0, 21.0, 29.0)},
        _outside(boxes, 0.4),
        rect(30, 11, 32, 19),
        "hall",
    )


def _large(model: str, n: int, steps: int, seed: int):
    def run(ctx):
        world = world_large()
        dt = 0.01 if model == "social_force" else 0.02
        ctx.make_sim(model=make_model(model), geometry=world.geometry, dt=dt)
        _, route = exit_route(ctx, world)
        rng = np.random.RandomState(seed)
        hall = world.regions["hall"]
        for x, y in scatter(
            rng, n, world.starts["hall"], 0.7, jitter=0.08, keep=world.keep
        ):
            ctx.add_agent(
                hall.at(x, y),
                route=route,
                state=make_state(model, rng),
            )
        ctx.iterate(steps)

    return run


LARGE = [
    # model, agents, iterations
    ("cfsm", 1100, 500),
    ("cfsm_tordeux", 1100, 500),
    ("cfsm_motivation", 1100, 500),
    ("anticipation", 1100, 500),
    ("warp", 300, 300),
    ("social_force", 1100, 500),
    ("gcfm", 1100, 500),
]
for _i, (_m, _n, _s) in enumerate(LARGE):
    scenario(
        f"large.{_m}",
        "large",
        f"benchmark: {_m}, {_n} agents, {_s} iterations; states every 10th",
        stride=10,
    )(_large(_m, _n, _s, 200 + _i))


# --------------------------------------------------------------------------
# Queries: seeded API calls without (or with very little) simulation stepping
# --------------------------------------------------------------------------


def world_ustair() -> World:
    """Two 20 x 20 floors joined by a U-stair with a landing, as in the tests."""
    jps = _jps()
    stairwell = [(8, 6), (14, 6), (14, 12), (8, 12), (8, 9)]
    b = jps.GeometryBuilder()
    ground = b.add_region(
        boundary=rect(0, 0, 20, 20), holes=[stairwell], height=0.0, name="g"
    )
    upper = b.add_region(
        boundary=rect(0, 0, 20, 20), holes=[stairwell], height=3.0, name="u"
    )
    landing = b.add_region(
        boundary=[(13, 6), (14, 6), (14, 12), (13, 12), (13, 9)],
        height=1.5,
        name="landing",
    )
    b.connect_regions(
        from_region=ground,
        from_edge=((8, 6), (8, 9)),
        to_region=landing,
        to_edge=((13, 6), (13, 9)),
        name="flight1",
    )
    b.connect_regions(
        from_region=landing,
        from_edge=((13, 9), (13, 12)),
        to_region=upper,
        to_edge=((8, 9), (8, 12)),
        name="flight2",
    )
    return World(
        b.build(),
        {"g": ground, "u": upper, "landing": landing},
        {"g": (1.0, 1.0, 7.0, 19.0), "u": (1.0, 1.0, 7.0, 19.0)},
        _outside([(8, 6, 14, 12)], 0.4),
        rect(17, 8, 20, 12),
        "u",
    )


QUERY_WORLDS = {
    "ustair": world_ustair,
    "floors": world_floors,
    "obstacles": world_obstacles,
    "zigzag": world_zigzag,
    "bottleneck": world_bottleneck,
}


def _bbox(geo, pad=1.0):
    v = np.asarray(geo.vertices())
    return (
        v[:, 0].min() - pad,
        v[:, 1].min() - pad,
        v[:, 0].max() + pad,
        v[:, 1].max() + pad,
    )


def _triangle_points(geo):
    """Vertices, edge midpoints and centroids of all triangles with region."""
    v = geo.vertices()
    out = []
    for tri, rid in zip(geo.triangles(), geo.region_id_per_face()):
        p = [v[i] for i in tri]
        for a in p:
            out.append((rid, a[0], a[1]))
        for i in range(3):
            q, r = p[i], p[(i + 1) % 3]
            out.append((rid, (q[0] + r[0]) / 2, (q[1] + r[1]) / 2))
        out.append(
            (
                rid,
                (p[0][0] + p[1][0] + p[2][0]) / 3,
                (p[0][1] + p[1][1] + p[2][1]) / 3,
            )
        )
    return out


@scenario(
    "query.locations",
    "queries",
    "Region.at, is_valid_location near surfaces, region and geometry accessors",
)
def _q_locations(ctx):
    jps = _jps()
    rng = np.random.RandomState(7001)
    for gname, make in QUERY_WORLDS.items():
        geo = make().geometry
        regions = geo.regions()
        ctx.log(f"{gname}.region_count", geo.region_count())
        ctx.log(f"{gname}.regions", regions)
        ctx.log(f"{gname}.vertices", geo.vertices())
        for r in regions:
            ctx.call(f"{gname}.wkt[{r.id}]", lambda r=r: r.polygon().as_wkt())
            ctx.call(f"{gname}.repr[{r.id}]", lambda r=r: repr(r))
        engine = jps.SurfaceMeshShortestPathRoutingEngine(geo)
        heights = sorted({v[2] for v in geo.vertices()})
        x0, y0, x1, y1 = _bbox(geo)
        # at(): random points
        for i in range(120):
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
            r = regions[int(rng.randint(len(regions)))]
            ctx.call(f"{gname}.at[{i}]", r.at, float(x), float(y))
        # at(): on triangle vertices, edges, centroids and one ulp off
        for i, (rid, x, y) in enumerate(_triangle_points(geo)):
            r = geo.region(rid)
            ctx.call(f"{gname}.at_mesh[{i}]", r.at, x, y)
            if i % 7 == 0:
                ctx.call(
                    f"{gname}.at_mesh_ulp[{i}]",
                    r.at,
                    float(np.nextafter(x, np.inf)),
                    float(np.nextafter(y, -np.inf)),
                )
        # is_valid_location near the surfaces
        offsets = [0.0, 1e-12, -1e-12, 1e-9, -1e-9, 1e-6, 1e-3, 0.01, 0.5, -0.5]
        for i in range(250):
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
            h = heights[int(rng.randint(len(heights)))]
            off = offsets[int(rng.randint(len(offsets)))]
            wild = rng.uniform(-1, heights[-1] + 2)
            z = (float(wild), float(h + off), float(np.nextafter(h, np.inf)))[
                i % 3
            ]
            ctx.call(
                f"{gname}.valid[{i}]",
                geo.is_valid_location,
                (float(x), float(y), z),
            )
            ctx.call(
                f"{gname}.engine_valid[{i}]",
                engine.is_valid_location,
                (float(x), float(y), z),
            )
        for key in (
            0,
            1,
            2,
            3,
            4,
            5,
            -1,
            "g",
            "u",
            "hall",
            "",
            "ground",
            "upper",
            "stairs",
            None,
            1.0,
            True,
            (0,),
        ):
            ctx.call(f"{gname}.region_key[{key!r}]", geo.region, key)
        ctx.log(f"{gname}.region_id_per_face", geo.region_id_per_face())
        ctx.log(f"{gname}.triangles", geo.triangles())
        ctx.call(f"{gname}.engine_clearance", engine.wall_clearance)
        ctx.call(
            f"{gname}.is_valid_location_bad", geo.is_valid_location, (1.0, 2.0)
        )
        ctx.call(f"{gname}.is_valid_location_str", geo.is_valid_location, "ab")


def _random_pairs(rng, geo, n, label):
    """n random (3D) points pairs, mostly valid."""
    x0, y0, x1, y1 = _bbox(geo, 0.3)
    top = max(v[2] for v in geo.vertices()) + 0.5
    pts = []
    for _ in range(n):
        x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        z = rng.uniform(-0.5, top)
        pts.append((float(x), float(y), float(z)))
    return pts


@scenario(
    "query.routing_engine",
    "queries",
    "SurfaceMeshShortestPathRoutingEngine paths and orientations, random pairs",
)
def _q_engine(ctx):
    jps = _jps()
    rng = np.random.RandomState(7002)
    for gname, make in QUERY_WORLDS.items():
        geo = make().geometry
        engine = jps.SurfaceMeshShortestPathRoutingEngine(geo)
        ctx.log(f"{gname}.clearance", engine.wall_clearance())
        pts = _random_pairs(rng, geo, 70, gname)
        valid = [p for p in pts if engine.is_valid_location(p)]
        ctx.log(f"{gname}.n_valid", len(valid))
        for i in range(0, len(pts) - 1, 2):
            ctx.call(
                f"{gname}.path[{i}]",
                engine.get_shortest_path,
                pts[i],
                pts[i + 1],
            )
        for i in range(0, len(valid) - 1, 2):
            ctx.call(
                f"{gname}.path_valid[{i}]",
                engine.get_shortest_path,
                valid[i],
                valid[i + 1],
            )
        # repeated and reversed queries, identical endpoints
        if len(valid) >= 2:
            a, b = valid[0], valid[1]
            ctx.call(f"{gname}.path_ab", engine.get_shortest_path, a, b)
            ctx.call(f"{gname}.path_ba", engine.get_shortest_path, b, a)
            ctx.call(f"{gname}.path_aa", engine.get_shortest_path, a, a)
            ctx.call(f"{gname}.path_ab_again", engine.get_shortest_path, a, b)
        # orientations between locations of regions
        regions = geo.regions()
        for i in range(50):
            ra = regions[int(rng.randint(len(regions)))]
            rb = regions[int(rng.randint(len(regions)))]
            x0, y0, x1, y1 = _bbox(geo, 0.0)
            pa = rng.uniform(x0, x1), rng.uniform(y0, y1)
            pb = rng.uniform(x0, x1), rng.uniform(y0, y1)

            def orient(ra=ra, rb=rb, pa=pa, pb=pb):
                return engine.get_orientation(
                    ra.at(float(pa[0]), float(pa[1])),
                    rb.at(float(pb[0]), float(pb[1])),
                )

            ctx.call(f"{gname}.orientation[{i}]", orient)
        ctx.call(
            f"{gname}.path_bad_len", engine.get_shortest_path, (1, 2), (3, 4, 5)
        )
        ctx.call(
            f"{gname}.orientation_bad", engine.get_orientation, (1, 2), (3, 4)
        )


def _fill(ctx, sim, world, route, n, seed, model="cfsm"):
    rng = np.random.RandomState(seed)
    out = []
    k = 0
    for rname, box in world.starts.items():
        for x, y in scatter(rng, n, box, 0.9, keep=world.keep):
            out.append(
                ctx.add_agent(
                    world.regions[rname].at(x, y),
                    route=route,
                    state=make_state(model, rng),
                    name=f"a{k}" if k % 5 == 0 else "",
                )
            )
            k += 1
    return out


@scenario(
    "query.agents_in_range_polygon",
    "queries",
    "agents_in_range and agents_in_polygon on random queries, multi floor",
)
def _q_agents(ctx):
    rng = np.random.RandomState(7003)
    for gname in ("ustair", "floors", "obstacles"):
        world = QUERY_WORLDS[gname]()
        ctx.log(f"{gname}.begin", gname)
        sim = ctx.make_sim(
            model=make_model("cfsm_tordeux"), geometry=world.geometry
        )
        _, route = exit_route(ctx, world)
        _fill(ctx, sim, world, route, 25, 7100 + len(gname), "cfsm_tordeux")
        ctx.iterate(3)
        regions = world.geometry.regions()
        x0, y0, x1, y1 = _bbox(world.geometry, 0.0)
        ctx.log(f"{gname}.ids", [a.id for a in sim.agents()])
        ids, xyz, regs = sim.agent_locations()
        ctx.log(
            f"{gname}.locations_sorted",
            (ids[np.argsort(ids)], xyz[np.argsort(ids)], regs[np.argsort(ids)]),
        )
        for i in range(120):
            r = regions[int(rng.randint(len(regions)))]
            x, y = float(rng.uniform(x0, x1)), float(rng.uniform(y0, y1))
            d = float(
                rng.choice([0.0, 0.3, 1.0, 2.5, 5.0, 12.0, rng.uniform(0, 8)])
            )

            def q(r=r, x=x, y=y, d=d):
                return sim.agents_in_range(r.at(x, y), d)

            ctx.call(f"{gname}.range[{i}]", q)
        # Not inf, 1e6 or more: the C++ search does not return in useful time.
        for d in (-1.0, float("nan"), 0.0, 1e-300, "x", None):
            ctx.call(
                f"{gname}.range_dist[{d!r}]",
                sim.agents_in_range,
                regions[0].at(*world.starts[next(iter(world.starts))][:2]),
                d,
            )
        for i in range(120):
            r = regions[int(rng.randint(len(regions)))]
            k = int(rng.randint(3, 7))
            cx, cy = rng.uniform(x0, x1), rng.uniform(y0, y1)
            rad = rng.uniform(0.3, 8.0)
            ang = np.sort(rng.uniform(0, 2 * np.pi, k))
            poly = [
                (float(cx + rad * np.cos(a)), float(cy + rad * np.sin(a)))
                for a in ang
            ]
            if i % 3 == 0:
                import shapely

                arg = shapely.Polygon(poly)
            else:
                arg = poly
            ctx.call(
                f"{gname}.polygon[{i}]", sim.agents_in_polygon, arg, region=r
            )
        import shapely

        r0 = regions[0]
        ctx.call(
            f"{gname}.polygon_hole",
            sim.agents_in_polygon,
            shapely.Polygon(rect(0, 0, 9, 9), holes=[rect(2, 2, 3, 3)]),
            region=r0,
        )
        ctx.call(
            f"{gname}.polygon_two_points",
            sim.agents_in_polygon,
            [(0, 0), (1, 1)],
            region=r0,
        )
        ctx.call(
            f"{gname}.polygon_far",
            sim.agents_in_polygon,
            rect(500, 500, 501, 501),
            region=r0,
        )
        ctx.call(
            f"{gname}.polygon_collinear",
            sim.agents_in_polygon,
            [(0, 0), (1, 1), (2, 2)],
            region=r0,
        )
        ctx.call(
            f"{gname}.polygon_nan",
            sim.agents_in_polygon,
            [(0, 0), (1, float("nan")), (2, 2)],
            region=r0,
        )
        ctx.call(
            f"{gname}.polygon_no_region",
            sim.agents_in_polygon,
            rect(0, 0, 3, 3),
            region=None,
        )
        ctx.call(
            f"{gname}.polygon_cw",
            sim.agents_in_polygon,
            rect(0, 0, 9, 9)[::-1],
            region=r0,
        )
        ctx.call(
            f"{gname}.polygon_bowtie",
            sim.agents_in_polygon,
            [(0, 0), (9, 9), (0, 9), (9, 0)],
            region=r0,
        )
        ctx.log(f"{gname}.agent_by_name", [sim.agent("a0"), sim.agent("a5")])
        sim.close()


@scenario(
    "query.step_view",
    "queries",
    "walls and neighbors seen by a custom model's step view, no_geometry_between",
)
def _q_step_view(ctx):
    jps = _jps()
    results: dict[int, list] = {}

    @dataclasses.dataclass(kw_only=True, frozen=True)
    class S:
        tag: int
        group: int = 0
        radius: float = 0.2

    class Probe(jps.CustomOperationalModel):
        def __init__(self, rng):
            super().__init__()
            self.rng = rng

        def compute_next_state(self, state, step):
            out = results.setdefault(state.tag, [])
            out.append(["dt", step.dt, step.route_orientation])
            for d in (0.0, 0.05, 0.3, 1.0, 2.5, 6.0, 100.0):
                out.append([f"walls[{d}]", step.walls_in_range(d)])
            for r in (0.0, 0.5, 1.5, 4.0, 30.0):
                out.append([f"others[{r}]", step.other_agents_in_range(r)])
            out.append(
                [
                    "others_group1",
                    step.other_agents_in_range(
                        30.0, lambda n: n.state.group == 1
                    ),
                ]
            )
            near = step.other_agents_in_range(3.0)
            out.append(
                [
                    "no_geometry_between_neighbors",
                    [step.no_geometry_between(n) for n in near],
                ]
            )
            for k in range(6):
                t = (
                    float(self.rng.uniform(-1, 22)),
                    float(self.rng.uniform(-1, 12)),
                )
                out.append(
                    [f"no_geometry_between[{t}]", step.no_geometry_between(t)]
                )
            mapped = step.with_neighbor_state_mapping(lambda s: s.group)
            out.append(
                ["mapped", [n.state for n in mapped.other_agents_in_range(3.0)]]
            )
            return dataclasses.replace(state), (0.0, 0.0)

    for gname in ("floors", "obstacles", "zigzag", "ustair"):
        world = QUERY_WORLDS[gname]()
        rng = np.random.RandomState(7004)
        results.clear()
        sim = ctx.make_sim(
            model=Probe(np.random.RandomState(7005)),
            geometry=world.geometry,
            dt=0.05,
        )
        _, route = exit_route(ctx, world)
        tag = 0
        for rname, box in world.starts.items():
            for x, y in scatter(rng, 14, box, 1.0, jitter=0.2, keep=None):
                try:
                    ctx.add_agent(
                        world.regions[rname].at(x, y),
                        route=route,
                        state=S(tag=tag, group=tag % 2),
                    )
                    tag += 1
                except Exception as e:
                    ctx.log(
                        f"{gname}.add_failed[{x:.3f},{y:.3f}]", enc_exception(e)
                    )
        ctx.iterate(2)
        for k in sorted(results):
            for entry in results[k]:
                ctx.log(f"{gname}.agent{k}.{entry[0]}", entry[1:])
        sim.close()


@scenario(
    "query.travel_times",
    "queries",
    "travel time grids, speed fields and floor field options, random locations",
)
def _q_travel_times(ctx):
    jps = _jps()
    rng = np.random.RandomState(7006)
    options = [
        None,
        jps.FloorfieldOptions(cell_size=0.1, wall_influence_radius=0.05),
        jps.FloorfieldOptions(cell_size=0.5, wall_influence_radius=1.0),
        jps.FloorfieldOptions(cell_size=1.0, wall_influence_radius=0.3),
    ]
    for oi, opt in enumerate(options):
        for gname in ("floors", "obstacles", "bottleneck"):
            world = QUERY_WORLDS[gname]()
            if oi == 1 and gname != "floors":
                continue  # fine grids only on the small world
            kw = {} if opt is None else {"floorfield_options": opt}
            try:
                sim = ctx.make_sim(
                    model=make_model("cfsm"), geometry=world.geometry, **kw
                )
                exit_, route = exit_route(ctx, world)
            except Exception as e:
                ctx.log(f"{gname}.opt{oi}.setup", enc_exception(e))
                continue
            first = next(iter(world.regions))
            wp = ctx.add_target(
                jps.Waypoint(
                    [
                        (
                            world.starts[first] and rect(*world.starts[first]),
                            world.regions[first],
                        )
                    ]
                ),
                name="wp",
            )
            tag = f"{gname}.opt{oi}"
            regions = world.geometry.regions()
            for t in (exit_, wp):
                ctx.call(f"{tag}.times[{t.id}]", lambda: sim.travel_times(t))
            ctx.call(f"{tag}.default_speed", sim.default_speed_fields)
            ctx.call(f"{tag}.custom_none", sim.custom_speed_fields, exit_)
            x0, y0, x1, y1 = _bbox(world.geometry, 0.5)
            for i in range(60):
                r = regions[int(rng.randint(len(regions)))]
                x, y = float(rng.uniform(x0, x1)), float(rng.uniform(y0, y1))
                t = (exit_, wp)[i % 2]

                def q(t=t, r=r, x=x, y=y):
                    return sim.travel_time(t, r.at(x, y))

                ctx.call(f"{tag}.travel_time[{i}]", q)
            if oi in (0, 2):
                for r in regions:
                    try:
                        d = sim.default_speed_fields()[r]
                    except Exception:
                        continue
                    vals = rng.uniform(0.05, 2.0, d.values.shape)
                    ctx.call(
                        f"{tag}.set_custom[{r.id}]",
                        sim.set_custom_speed_field,
                        exit_,
                        r,
                        vals,
                    )
                    ctx.call(
                        f"{tag}.custom_after_set[{r.id}]",
                        sim.custom_speed_fields,
                        exit_,
                    )
                    ctx.call(
                        f"{tag}.times_custom[{r.id}]",
                        lambda: sim.travel_times(exit_),
                    )
                    ctx.call(
                        f"{tag}.times_wp_unaffected[{r.id}]",
                        lambda: sim.travel_times(wp),
                    )
                    ctx.call(
                        f"{tag}.set_default[{r.id}]",
                        sim.set_default_speed_field,
                        r,
                        vals * 0.5,
                    )
                    ctx.call(
                        f"{tag}.times_wp_default[{r.id}]",
                        lambda: sim.travel_times(wp),
                    )
                    ctx.call(
                        f"{tag}.clear[{r.id}]",
                        sim.clear_custom_speed_field,
                        exit_,
                        r,
                    )
                    ctx.call(
                        f"{tag}.times_cleared[{r.id}]",
                        lambda: sim.travel_times(exit_),
                    )
                    for name, mutate in (
                        (
                            "zero",
                            lambda a: a.__setitem__(
                                tuple(np.argwhere(a > 0)[0]), 0.0
                            ),
                        ),
                        (
                            "nan",
                            lambda a: a.__setitem__(
                                tuple(np.argwhere(a > 0)[0]), np.nan
                            ),
                        ),
                        (
                            "inf",
                            lambda a: a.__setitem__(
                                tuple(np.argwhere(a > 0)[0]), np.inf
                            ),
                        ),
                        (
                            "neg",
                            lambda a: a.__setitem__(
                                tuple(np.argwhere(a > 0)[0]), -1.0
                            ),
                        ),
                        (
                            "slow",
                            lambda a: a.__setitem__(
                                tuple(np.argwhere(a > 0)[0]), 0.0099
                            ),
                        ),
                        (
                            "min",
                            lambda a: a.__setitem__(
                                tuple(np.argwhere(a > 0)[0]), 0.01
                            ),
                        ),
                    ):
                        b = d.values.copy()
                        mutate(b)
                        ctx.call(
                            f"{tag}.set_default_{name}[{r.id}]",
                            sim.set_default_speed_field,
                            r,
                            b,
                        )
                        ctx.call(
                            f"{tag}.set_custom_{name}[{r.id}]",
                            sim.set_custom_speed_field,
                            exit_,
                            r,
                            b,
                        )
                    ctx.call(
                        f"{tag}.set_default_shape[{r.id}]",
                        sim.set_default_speed_field,
                        r,
                        d.values.T,
                    )
                    ctx.call(
                        f"{tag}.set_default_1d[{r.id}]",
                        sim.set_default_speed_field,
                        r,
                        d.values.ravel(),
                    )
                    ctx.call(
                        f"{tag}.set_default_list[{r.id}]",
                        sim.set_default_speed_field,
                        r,
                        d.values.tolist(),
                    )
                    ctx.call(
                        f"{tag}.set_default_int[{r.id}]",
                        sim.set_default_speed_field,
                        r,
                        (d.values > 0).astype(np.int64),
                    )
                    ctx.call(
                        f"{tag}.set_default_f32[{r.id}]",
                        sim.set_default_speed_field,
                        r,
                        d.values.astype(np.float32),
                    )
                    ctx.call(
                        f"{tag}.set_default_str[{r.id}]",
                        sim.set_default_speed_field,
                        r,
                        "abc",
                    )
                    ctx.call(
                        f"{tag}.default_final[{r.id}]",
                        lambda: sim.default_speed_fields()[r],
                    )
            sim.close()
    # cell size / wall influence validation
    for cs, wr in (
        (0.0, 0.3),
        (-0.2, 0.3),
        (0.2, -0.1),
        (float("nan"), 0.3),
        (0.2, float("nan")),
        (float("inf"), 0.3),
        (0.2, float("inf")),
        (1e-6, 0.3),
        (50.0, 0.3),
        (0.2, 100.0),
    ):

        def mk(cs=cs, wr=wr):
            world = world_room()
            sim = jps.Simulation(
                model=jps.CollisionFreeSpeedModel(),
                geometry=world.geometry,
                floorfield_options=jps.FloorfieldOptions(
                    cell_size=cs, wall_influence_radius=wr
                ),
            )
            hall = world.regions["hall"]
            t = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
            return sim.travel_times(t)

        ctx.call(f"options[{cs},{wr}]", mk)


def _rand_poly(rng, cx, cy, rmin, rmax, k):
    ang = np.sort(rng.uniform(0, 2 * np.pi, k))
    rad = rng.uniform(rmin, rmax, k)
    return [
        (float(cx + r * np.cos(a)), float(cy + r * np.sin(a)))
        for a, r in zip(ang, rad)
    ]


@scenario(
    "query.geometry_build",
    "queries",
    "random geometries: vertices, triangles, region ids and polygons",
)
def _q_geometry(ctx):
    jps = _jps()
    rng = np.random.RandomState(7007)

    def summary(geo, regions):
        return {
            "regions": regions,
            "count": geo.region_count(),
            "vertices": geo.vertices(),
            "triangles": geo.triangles(),
            "ids": geo.region_id_per_face(),
            "wkt": [r.polygon().as_wkt() for r in geo.regions()],
        }

    # single polygons, star shaped with 0-3 holes
    for i in range(30):
        k = int(rng.randint(3, 12))
        poly = _rand_poly(rng, 0.0, 0.0, 6.0, 10.0, k)
        n_holes = int(rng.randint(0, 4))
        holes = []
        for j in range(n_holes):
            hx, hy = rng.uniform(-3, 3, 2)
            holes.append(
                _rand_poly(
                    rng,
                    float(hx) + 4 * (j - 1),
                    float(hy),
                    0.3,
                    1.0,
                    int(rng.randint(3, 6)),
                )
            )
        h = float(rng.choice([0.0, 1.5, -2.0, 1e-9]))

        def build(poly=poly, holes=holes, h=h):
            b = jps.GeometryBuilder()
            r = b.add_region(boundary=poly, holes=holes, height=h, name=f"p{i}")
            return summary(b.build(), [r])

        ctx.call(f"star[{i}]", build)
    # rectangles stacked in floors joined by stairs of random size
    for i in range(25):
        w = float(rng.uniform(3, 12))
        d = float(rng.uniform(3, 12))
        gap = float(rng.uniform(1, 6))
        dz = float(rng.uniform(0.5, 4))
        hole = i % 2 == 0
        holes = [rect(w * 0.3, d * 0.3, w * 0.6, d * 0.6)] if hole else []
        side = i % 4

        def build(w=w, d=d, gap=gap, dz=dz, holes=holes, side=side):
            b = jps.GeometryBuilder()
            a = b.add_region(
                boundary=rect(0, 0, w, d), holes=holes, height=0.0, name="a"
            )
            if side == 0:
                c = b.add_region(
                    boundary=rect(w + gap, 0, 2 * w + gap, d),
                    height=dz,
                    name="c",
                )
                s = b.connect_regions(
                    from_region=a,
                    from_edge=((w, 0), (w, d)),
                    to_region=c,
                    to_edge=((w + gap, 0), (w + gap, d)),
                    name="s",
                )
            elif side == 1:
                c = b.add_region(
                    boundary=rect(0, d + gap, w, 2 * d + gap),
                    height=dz,
                    name="c",
                )
                s = b.connect_regions(
                    from_region=a,
                    from_edge=((w, d), (0, d)),
                    to_region=c,
                    to_edge=((0, d + gap), (w, d + gap)),
                    name="s",
                )
            elif side == 2:
                c = b.add_region(
                    boundary=rect(-w - gap, 0, -gap, d), height=-dz, name="c"
                )
                s = b.connect_regions(
                    from_region=a,
                    from_edge=((0, d), (0, 0)),
                    to_region=c,
                    to_edge=((-gap, 0), (-gap, d)),
                    name="s",
                )
            else:
                c = b.add_region(
                    boundary=rect(0, -d - gap, w, -gap), height=dz, name="c"
                )
                s = b.connect_regions(
                    from_region=a,
                    from_edge=((0, 0), (w, 0)),
                    to_region=c,
                    to_edge=((0, -gap), (w, -gap)),
                    name="s",
                )
            return summary(b.build(), [a, c, s])

        ctx.call(f"stairs[{i}]", build)
    # shapely polygons with many vertices
    import shapely

    for i in range(10):
        ctr = shapely.Point(0, 0).buffer(
            float(rng.uniform(3, 9)), quad_segs=int(rng.randint(2, 9))
        )
        hole = shapely.Point(float(rng.uniform(-1, 1)), 0).buffer(
            float(rng.uniform(0.5, 1.5)), quad_segs=3
        )
        poly = shapely.Polygon(
            ctr.exterior.coords, holes=[hole.exterior.coords]
        )

        def build(poly=poly):
            b = jps.GeometryBuilder()
            r = b.add_region(polygon=poly, height=0.0)
            return summary(b.build(), [r])

        ctx.call(f"shapely[{i}]", build)
    # random invalid regions
    for i in range(30):
        k = int(rng.randint(3, 8))
        pts = [(float(a), float(b_)) for a, b_ in rng.uniform(-5, 5, (k, 2))]

        def build(pts=pts):
            b = jps.GeometryBuilder()
            r = b.add_region(boundary=pts, height=0.0)
            return summary(b.build(), [r])

        ctx.call(f"random_points[{i}]", build)  # self-intersecting ones fail


def _fresh(model="cfsm", world=None, **kw):
    """Simulation of the hall world with an exit and a route."""
    jps = _jps()
    w = world or world_room()
    sim = jps.Simulation(model=make_model(model), geometry=w.geometry, **kw)
    hall = w.regions["hall"]
    exit_ = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]), name="exit")
    route = sim.add_route(
        [jps.FixedTransition(jps.AGENT_LOCATION, exit_)], name="route"
    )
    return sim, hall, exit_, route


def _geometry_errors(ctx):
    jps = _jps()
    c = ctx.call
    sq = rect(0, 0, 4, 4)
    bad_polys = {
        "two_points": ([(0, 0), (1, 1)], []),
        "empty": ([], []),
        "line": ([(0, 0), (1, 1), (2, 2)], []),
        "bowtie": ([(0, 0), (1, 1), (0, 1), (1, 0)], []),
        "duplicate_point": ([(0, 0), (0, 0), (1, 0), (1, 1)], []),
        "closed_ring": ([(0, 0), (4, 0), (4, 4), (0, 4), (0, 0)], []),
        "nan": ([(0, 0), (4, float("nan")), (4, 4)], []),
        "inf": ([(0, 0), (4, float("inf")), (4, 4)], []),
        "huge": ([(0, 0), (1e300, 0), (1e300, 1e300)], []),
        "hole_two_points": (sq, [[(1, 1), (2, 2)]]),
        "hole_on_edge": (sq, [[(1, 0), (1, 1), (2, 1)]]),
        "hole_equal": (sq, [sq]),
        "hole_outside": (sq, [rect(5, 5, 6, 6)]),
        "hole_crossing": (sq, [rect(3, 1, 6, 2)]),
        "hole_in_hole": (
            rect(0, 0, 10, 10),
            [rect(1, 1, 9, 9), rect(3, 3, 5, 5)],
        ),
        "holes_identical": (
            rect(0, 0, 10, 10),
            [rect(1, 1, 3, 3), rect(1, 1, 3, 3)],
        ),
        "holes_overlap": (
            rect(0, 0, 10, 10),
            [rect(1, 1, 3, 3), rect(2, 2, 4, 4)],
        ),
        "holes_touch_vertex": (
            rect(0, 0, 10, 10),
            [rect(1, 1, 3, 3), rect(3, 3, 4, 4)],
        ),
        "hole_at_corner": (sq, [[(0, 0), (1, 1), (2, 1)]]),
        "hole_near_boundary": (sq, [rect(0.0000001, 1, 1, 2)]),
        "tiny": ([(0, 0), (1e-12, 0), (0, 1e-12)], []),
        "sliver": ([(0, 0), (100, 0), (100, 1e-9)], []),
    }
    for name, (b, h) in bad_polys.items():

        def f(b=b, h=h):
            g = jps.GeometryBuilder()
            g.add_region(boundary=b, holes=h, height=0.0)
            return g.build().vertices()

        c(f"add_region.{name}", f)
    for name, kw in {
        "height_str": {"height": "a"},
        "height_nan": {"height": float("nan")},
        "height_inf": {"height": float("inf")},
        "height_none": {"height": None},
        "name_none": {"height": 0.0, "name": None},
        "name_int": {"height": 0.0, "name": 5},
        "no_height": {},
        "unknown_kw": {"height": 0.0, "colour": "red"},
        "boundary_str": {"height": 0.0, "boundary": "abc"},
    }.items():

        def f(kw=kw):
            g = jps.GeometryBuilder()
            args = {"boundary": sq}
            args.update(kw)
            return g.add_region(**args)

        c(f"add_region_args.{name}", f)

    def both():
        import shapely

        g = jps.GeometryBuilder()
        return g.add_region(
            polygon=shapely.Polygon(sq), boundary=sq, height=0.0
        )

    c("add_region.polygon_and_boundary", both)
    c(
        "add_region.neither",
        lambda: jps.GeometryBuilder().add_region(height=0.0),
    )
    c(
        "add_region.polygon_wrong_type",
        lambda: jps.GeometryBuilder().add_region(polygon=sq, height=0.0),
    )

    def shapely_multi():
        import shapely

        g = jps.GeometryBuilder()
        mp = shapely.MultiPolygon(
            [shapely.Polygon(sq), shapely.Polygon(rect(10, 10, 12, 12))]
        )
        return g.add_region(polygon=mp, height=0.0)

    c("add_region.multipolygon", shapely_multi)

    def shapely_holes():
        import shapely

        g = jps.GeometryBuilder()
        p = shapely.Polygon(rect(0, 0, 10, 10), holes=[rect(1, 1, 2, 2)])
        g.add_region(polygon=p, height=0.0)
        return g.build().vertices()

    c("add_region.shapely_with_hole", shapely_holes)

    def overlap():
        g = jps.GeometryBuilder()
        g.add_region(boundary=rect(0, 0, 10, 10), height=0.0)
        g.add_region(boundary=rect(5, 5, 15, 15), height=0.0)

    c("add_region.overlap", overlap)

    def touch():
        g = jps.GeometryBuilder()
        g.add_region(boundary=rect(0, 0, 1, 1), height=0.0, name="first")
        g.add_region(boundary=rect(1, 1, 3, 3), height=0.0)

    c("add_region.touch_corner", touch)

    def share_edge():
        g = jps.GeometryBuilder()
        g.add_region(boundary=rect(0, 0, 1, 1), height=0.0)
        g.add_region(boundary=rect(1, 0, 3, 1), height=0.0)

    c("add_region.share_edge", share_edge)

    def inside():
        g = jps.GeometryBuilder()
        g.add_region(boundary=rect(0, 0, 10, 10), height=0.0)
        g.add_region(boundary=rect(2, 2, 4, 4), height=1.0)

    c("add_region.inside_other", inside)

    def dup_name():
        g = jps.GeometryBuilder()
        g.add_region(boundary=rect(0, 0, 1, 1), height=0.0, name="x")
        g.add_region(boundary=rect(5, 0, 6, 1), height=0.0, name="x")
        return g.build().regions()

    c("add_region.duplicate_name", dup_name)

    # connect_regions
    def two(**over):
        g = jps.GeometryBuilder()
        a = g.add_region(boundary=rect(0, 0, 5, 5), height=0.0, name="a")
        b = g.add_region(boundary=rect(10, 0, 15, 5), height=3.0, name="b")
        args = dict(
            from_region=a,
            from_edge=((5, 0), (5, 5)),
            to_region=b,
            to_edge=((10, 0), (10, 5)),
        )
        args.update(over)
        for k, v in list(args.items()):
            if callable(v) and not isinstance(v, type):
                args[k] = v(g, a, b)
        s = g.connect_regions(**args)
        geo = g.build()
        return [s, geo.vertices(), geo.triangles()]

    cases = {
        "ok": {},
        "same_region": {
            "to_region": lambda g, a, b: a,
            "to_edge": ((0, 0), (0, 5)),
        },
        "foreign": {
            "to_region": lambda g, a, b: jps.GeometryBuilder().add_region(
                boundary=rect(0, 0, 1, 1), height=0.0, name="other"
            )
        },
        "from_not_edge": {"from_edge": ((4, 0), (4, 5))},
        "to_not_edge": {"to_edge": ((11, 0), (11, 5))},
        "partial_edge": {
            "from_edge": ((5, 1), (5, 4)),
            "to_edge": ((10, 1), (10, 4)),
        },
        "length_mismatch": {"to_edge": ((10, 0), (10, 4))},
        "reversed_edge": {"to_edge": ((10, 5), (10, 0))},
        "degenerate_edge": {
            "from_edge": ((5, 0), (5, 0)),
            "to_edge": ((10, 0), (10, 0)),
        },
        "edge_wrong_shape": {"from_edge": ((5, 0),)},
        "edge_none": {"from_edge": None},
        "name_none": {"name": None},
        "region_int": {"from_region": 0},
        "same_height": {},
    }
    for name, over in cases.items():
        c(f"connect.{name}", two, **over)

    def twice():
        g = jps.GeometryBuilder()
        a = g.add_region(boundary=rect(0, 0, 5, 5), height=0.0)
        b = g.add_region(boundary=rect(10, 0, 15, 5), height=3.0)
        e = dict(
            from_region=a,
            from_edge=((5, 0), (5, 5)),
            to_region=b,
            to_edge=((10, 0), (10, 5)),
        )
        g.connect_regions(**e)
        g.connect_regions(**e)

    c("connect.twice", twice)

    def overlap_stairs():
        g = jps.GeometryBuilder()
        a = g.add_region(boundary=rect(0, 0, 5, 5), height=0.0)
        b = g.add_region(boundary=rect(10, 0, 15, 5), height=3.0)
        g.add_region(boundary=rect(7, -5, 8, 10), height=1.0)
        g.connect_regions(
            from_region=a,
            from_edge=((5, 0), (5, 5)),
            to_region=b,
            to_edge=((10, 0), (10, 5)),
        )
        return g.build().vertices()

    c("connect.crossing_other_region", overlap_stairs)

    def flat_stairs():
        g = jps.GeometryBuilder()
        a = g.add_region(boundary=rect(0, 0, 5, 5), height=1.0)
        b = g.add_region(boundary=rect(10, 0, 15, 5), height=1.0)
        g.connect_regions(
            from_region=a,
            from_edge=((5, 0), (5, 5)),
            to_region=b,
            to_edge=((10, 0), (10, 5)),
        )
        return g.build().vertices()

    c("connect.flat", flat_stairs)

    # build, region handles
    c("build.empty", lambda: jps.GeometryBuilder().build())

    def build_twice():
        g = jps.GeometryBuilder()
        g.add_region(boundary=sq, height=0.0)
        a, b = g.build(), g.build()
        return [a.vertices(), b.vertices(), a == b]

    c("build.twice", build_twice)

    def after_build():
        g = jps.GeometryBuilder()
        g.add_region(boundary=sq, height=0.0)
        g.build()
        return g.add_region(boundary=rect(10, 10, 12, 12), height=0.0)

    c("build.add_after", after_build)

    def at_before_build():
        g = jps.GeometryBuilder()
        r = g.add_region(boundary=sq, height=0.0, name="room")
        return r.at(1, 1)

    c("region.at_before_build", at_before_build)

    def at_after():
        g = jps.GeometryBuilder()
        r = g.add_region(boundary=sq, height=0.0, name="room")
        g.build()
        return [
            r.at(1, 1),
            r.at(4, 4),
            r.at(4.0000001, 2),
            r.at(-1, 1),
            r.at(float("nan"), 1),
            r.at(float("inf"), 1),
        ]

    c("region.at_after_build", at_after)
    # Not Region.at("a", 1) or at(None, 1): the C++ build segfaults.
    for xy in ((0, 0), (4, 0), (0, 4), (2, 0), (2, 4), (4, 2), (1,)):

        def at_edge(xy=xy):
            g = jps.GeometryBuilder()
            r = g.add_region(boundary=sq, height=2.5, name="room")
            g.build()
            return r.at(*xy)

        c(f"region.at[{xy!r}]", at_edge)

    def foreign_region():
        g1 = jps.GeometryBuilder()
        r1 = g1.add_region(boundary=sq, height=0.0, name="one")
        g1.build()
        g2 = jps.GeometryBuilder()
        r2 = g2.add_region(boundary=sq, height=0.0, name="one")
        geo2 = g2.build()
        return [
            r1 == r2,
            geo2.region(r1.id) == r1,
            hash(r1) == hash(r2),
            repr(r1),
        ]

    c("region.foreign_equality", foreign_region)
    c("geometry.constructor", lambda: jps.Geometry())
    c("region.constructor", lambda: jps.Region())
    c("location.constructor", lambda: jps.Location())
    c(
        "builder.add_region_positional",
        lambda: jps.GeometryBuilder().add_region(sq, 0.0),
    )
    c(
        "engine.not_geometry",
        lambda: jps.SurfaceMeshShortestPathRoutingEngine(None),
    )
    c(
        "engine.builder",
        lambda: jps.SurfaceMeshShortestPathRoutingEngine(jps.GeometryBuilder()),
    )


def _model_errors(ctx):
    jps = _jps()
    c = ctx.call
    # model constructors with odd arguments
    ctor_params = {
        "SocialForceModel": ["body_force", "friction"],
        "GeneralizedCentrifugalForceModel": [
            "strength_neighbor_repulsion",
            "strength_wall_repulsion",
            "max_neighbor_interaction_distance",
            "max_geometry_interaction_distance",
            "max_neighbor_interpolation_distance",
            "max_geometry_interpolation_distance",
            "max_neighbor_repulsion_force",
            "max_geometry_repulsion_force",
        ],
        "CollisionFreeSpeedModelTordeux2016": [
            "strength_neighbor_repulsion",
            "range_neighbor_repulsion",
            "strength_geometry_repulsion",
            "range_geometry_repulsion",
        ],
        "AnticipationVelocityModel": ["pushout_strength", "rng_seed"],
        "WarpDriverModel": [
            "sigma",
            "time_horizon",
            "step_size",
            "time_uncertainty",
            "velocity_uncertainty_x",
            "velocity_uncertainty_y",
            "num_samples",
            "rng_seed",
        ],
    }
    for cls_name, params in ctor_params.items():
        cls = getattr(jps, cls_name)
        for p in params:
            for v in (
                -1,
                0,
                1e-12,
                float("nan"),
                float("inf"),
                1e12,
                "x",
                None,
            ):

                def f(cls=cls, p=p, v=v):
                    m = cls(**{p: v})
                    jps.Simulation(model=m, geometry=world_room().geometry)
                    return type(m).__name__

                c(f"ctor.{cls_name}.{p}={v!r}", f)
        c(f"ctor.{cls_name}.unknown_kw", lambda cls=cls: cls(bogus=1))
        c(f"ctor.{cls_name}.positional", lambda cls=cls: cls(1.0))
    for cls_name in (
        "CollisionFreeSpeedModel",
        "MotivationCollisionFreeSpeedModel",
    ):
        cls = getattr(jps, cls_name)
        c(f"ctor.{cls_name}.kw", lambda cls=cls: cls(x=1))
    # states: values accepted by constructors and by add_agent
    state_params = {
        "social_force": [
            "mass",
            "desired_speed",
            "reaction_time",
            "agent_scale",
            "obstacle_scale",
            "force_distance",
            "radius",
        ],
        "gcfm": [
            "speed",
            "orientation_delay",
            "mass",
            "tau",
            "desired_speed",
            "a_v",
            "a_min",
            "b_min",
            "b_max",
        ],
        "cfsm": [
            "strength_neighbor_repulsion",
            "range_neighbor_repulsion",
            "strength_geometry_repulsion",
            "range_geometry_repulsion",
            "neighbor_repulsion_anisotropy",
            "time_gap",
            "desired_speed",
            "radius",
        ],
        "cfsm_tordeux": ["time_gap", "desired_speed", "radius"],
        "cfsm_motivation": [
            "strength_neighbor_repulsion",
            "range_neighbor_repulsion",
            "strength_geometry_repulsion",
            "range_geometry_repulsion",
            "range_x_scale",
            "range_y_scale",
            "theta_max_upper_bound",
            "agent_buffer",
            "time_gap",
            "desired_speed",
            "radius",
            "heading_angle",
        ],
        "anticipation": [
            "strength_neighbor_repulsion",
            "range_neighbor_repulsion",
            "wall_buffer_distance",
            "anticipation_time",
            "reaction_time",
            "time_gap",
            "desired_speed",
            "radius",
        ],
        "warp": [
            "radius",
            "desired_speed",
            "stuck_time",
            "displacement_x",
            "displacement_y",
            "detour_time",
            "detour_side",
        ],
    }
    state_cls = {
        "social_force": jps.SocialForceModelState,
        "gcfm": jps.GeneralizedCentrifugalForceModelState,
        "cfsm": jps.CollisionFreeSpeedModelState,
        "cfsm_tordeux": jps.CollisionFreeSpeedModelTordeux2016State,
        "cfsm_motivation": jps.MotivationCollisionFreeSpeedModelState,
        "anticipation": jps.AnticipationVelocityModelState,
        "warp": jps.WarpDriverModelState,
    }
    for m, params in state_params.items():
        for p in params:
            for v in (
                -1.0,
                0.0,
                1e-9,
                0.5,
                2.1,
                10.1,
                1e6,
                float("nan"),
                float("inf"),
                "x",
                None,
            ):
                if (
                    m in ("social_force", "warp")
                    and p == "radius"
                    and v == float("inf")
                ):
                    continue  # the C++ build segfaults in add_agent

                def f(m=m, p=p, v=v):
                    sim, hall, exit_, route = _fresh(m)
                    st = state_cls[m](**{p: v})
                    a = sim.add_agent(hall.at(3, 6), route=route, state=st)
                    sim.iterate(3)
                    return [a.location.xy, getattr(a.state, p)]

                c(f"state.{m}.{p}={v!r}", f)
    for m in MODELS:

        def wrong(m=m):
            sim, hall, exit_, route = _fresh(m)
            other = "cfsm" if m != "cfsm" else "gcfm"
            return sim.add_agent(
                hall.at(3, 6), route=route, state=state_cls[other]()
            )

        c(f"state.{m}.wrong_type", wrong)

        def none_state(m=m):
            sim, hall, exit_, route = _fresh(m)
            return sim.add_agent(hall.at(3, 6), route=route, state=None).id

        c(f"state.{m}.none_is_default", none_state)

        def objstate(m=m):
            sim, hall, exit_, route = _fresh(m)
            return sim.add_agent(hall.at(3, 6), route=route, state=object())

        c(f"state.{m}.object", objstate)

        def readonly(m=m):
            sim, hall, exit_, route = _fresh(m)
            a = sim.add_agent(
                hall.at(3, 6),
                route=route,
                state=make_state(m, np.random.RandomState(1)),
            )
            before = [
                getattr(a.state, n)
                for n in dir(a.state)
                if not n.startswith("_")
            ]
            a.state.nonexistent = 3
            return before

        c(f"state.{m}.set_unknown_attribute", readonly)

        def setattr_valid(m=m):
            sim, hall, exit_, route = _fresh(m)
            a = sim.add_agent(
                hall.at(3, 6),
                route=route,
                state=make_state(m, np.random.RandomState(1)),
            )
            a.state.desired_speed = 0.7
            sim.iterate(5)
            a.state.desired_speed = -3.0
            sim.iterate(5)
            a.state.desired_speed = "fast"
            return a.location.xy

        c(f"state.{m}.set_desired_speed", setattr_valid)
    c("model.reuse", lambda: _reuse_model())
    c(
        "model.none",
        lambda: jps.Simulation(model=None, geometry=world_room().geometry),
    )
    c(
        "model.class_not_instance",
        lambda: jps.Simulation(
            model=jps.CollisionFreeSpeedModel, geometry=world_room().geometry
        ),
    )
    c(
        "model.string",
        lambda: jps.Simulation(model="cfsm", geometry=world_room().geometry),
    )
    c(
        "model.state_as_model",
        lambda: jps.Simulation(
            model=jps.CollisionFreeSpeedModelState(),
            geometry=world_room().geometry,
        ),
    )
    c(
        "model.no_geometry",
        lambda: jps.Simulation(model=jps.CollisionFreeSpeedModel()),
    )
    c("model.no_model", lambda: jps.Simulation(geometry=world_room().geometry))
    c(
        "model.geometry_none",
        lambda: jps.Simulation(
            model=jps.CollisionFreeSpeedModel(), geometry=None
        ),
    )
    c(
        "model.geometry_builder",
        lambda: jps.Simulation(
            model=jps.CollisionFreeSpeedModel(), geometry=jps.GeometryBuilder()
        ),
    )
    c(
        "model.positional",
        lambda: jps.Simulation(
            jps.CollisionFreeSpeedModel(), world_room().geometry
        ),
    )
    for dt in (
        0,
        -0.01,
        float("nan"),
        float("inf"),
        1e-300,
        10.0,
        "a",
        None,
        1,
        True,
    ):
        c(f"sim.dt={dt!r}", lambda dt=dt: _sim_with(dt=dt))
    for lvl in (-1, 0, 2, 99, "a", None):
        c(
            f"sim.timer_log_level={lvl!r}",
            lambda lvl=lvl: _sim_with(timer_log_level=lvl),
        )
    c("sim.floorfield_options_wrong", lambda: _sim_with(floorfield_options=5))
    c(
        "sim.trajectory_writer_wrong",
        lambda: _sim_with(trajectory_writer=5).iterate(),
    )
    c(
        "floorfield_options.repr",
        lambda: repr(
            jps.FloorfieldOptions(cell_size=0.3, wall_influence_radius=0.1)
        ),
    )
    c("floorfield_options.unknown", lambda: jps.FloorfieldOptions(foo=1))
    c("floorfield_options.set", lambda: _ff_set())
    c(
        "build_info.types",
        lambda: [
            type(jps.get_build_info().compiler).__name__,
            type(jps.__version__).__name__,
        ],
    )


def _reuse_model():
    jps = _jps()
    m = jps.CollisionFreeSpeedModel()
    jps.Simulation(model=m, geometry=world_room().geometry)
    jps.Simulation(model=m, geometry=world_room().geometry)
    return "second ok"


def _sim_with(**kw):
    jps = _jps()
    args = dict(
        model=jps.CollisionFreeSpeedModel(), geometry=world_room().geometry
    )
    args.update(kw)
    sim = jps.Simulation(**args)
    return [sim.delta_time(), sim.elapsed_time(), sim.iteration_count()]


def _ff_set():
    jps = _jps()
    o = jps.FloorfieldOptions()
    o.cell_size = 0.5
    o.wall_influence_radius = 0.1
    return [o.cell_size, o.wall_influence_radius, repr(o)]


def _sim_errors(ctx):
    jps = _jps()
    c = ctx.call
    st = jps.CollisionFreeSpeedModelState

    def add(**kw):
        sim, hall, exit_, route = _fresh()
        args = dict(route=route, state=st())
        loc = kw.pop("loc", None)
        kw_ = {
            k: (v(sim, hall, exit_, route) if callable(v) else v)
            for k, v in kw.items()
        }
        args.update(kw_)
        args = {k: v for k, v in args.items() if v is not Ellipsis}
        a = sim.add_agent(loc(sim, hall) if loc else hall.at(3, 6), **args)
        sim.iterate(2)
        return [a.id, a.location]

    cases = {
        "ok": {},
        "route_and_steer": {"steer_to": lambda s, h, e, r: h.at(10, 6)},
        "neither": {"route": Ellipsis},
        "route_none": {"route": None},
        "steer_only": {
            "route": Ellipsis,
            "steer_to": lambda s, h, e, r: h.at(10, 6),
        },
        "steer_first_target": {
            "route": Ellipsis,
            "steer_to": lambda s, h, e, r: h.at(10, 6),
            "first_target": lambda s, h, e, r: e,
        },
        "first_target_ok": {"first_target": lambda s, h, e, r: e},
        "first_target_not_in_route": {
            "first_target": lambda s, h, e, r: s.add_target(
                jps.Waypoint([(rect(1, 1, 2, 2), h)])
            )
        },
        "first_target_foreign": {
            "first_target": lambda s, h, e, r: _fresh()[2]
        },
        "route_foreign": {"route": lambda s, h, e, r: _fresh()[3]},
        "route_int": {"route": 0},
        "route_target": {"route": lambda s, h, e, r: e},
        "steer_foreign_geometry": {
            "route": Ellipsis,
            "steer_to": lambda s, h, e, r: _fresh()[1].at(10, 6),
        },
        "steer_to_tuple": {"route": Ellipsis, "steer_to": (10, 6)},
        "steer_to_wall_gap": {
            "route": Ellipsis,
            "steer_to": lambda s, h, e, r: h.at(23.99, 11.99),
        },
        "name_dup": {"name": "x"},
        "name_none": {"name": None},
        "name_int": {"name": 3},
        "state_dict": {"state": {}},
        "state_other_model": {"state": jps.SocialForceModelState()},
        "location_tuple": {"loc": lambda s, h: (3, 6)},
        "location_foreign": {"loc": lambda s, h: _fresh()[1].at(3, 6)},
        "location_none": {"loc": lambda s, h: None},
        "unknown_kw": {"colour": "red"},
        "kw_location": {"location": 3},
    }
    for name, kw in cases.items():
        c(f"add_agent.{name}", add, **kw)

    def dup_name():
        sim, hall, exit_, route = _fresh()
        sim.add_agent(hall.at(3, 6), route=route, state=st(), name="x")
        sim.add_agent(hall.at(6, 6), route=route, state=st(), name="x")

    c("add_agent.name_taken", dup_name)

    def positions(x, y):
        def f():
            sim, hall, exit_, route = _fresh()
            sim.add_agent(hall.at(3, 6), route=route, state=st())
            a = sim.add_agent(hall.at(x, y), route=route, state=st())
            sim.iterate(1)
            return [a.location]

        return f

    for x, y in (
        (3, 6),
        (3.1, 6),
        (3.3, 6),
        (3.5, 6),
        (3, 6.2),
        (0.05, 6),
        (0.1, 6),
        (0.12, 6),
        (0.2, 6),
        (6, 0.05),
        (6, 11.95),
        (23.95, 6),
        (22.5, 6),
        (1e-9, 1e-9),
        (12, 6),
    ):
        c(f"add_agent.position({x},{y})", positions(x, y))

    def in_hole():
        w = world_room(wall_lanes=True)
        sim, hall, exit_, route = _fresh(world=w)
        return sim.add_agent(hall.at(12, 6), route=route, state=st())

    c("add_agent.in_hole", in_hole)

    def near_hole(d):
        def f():
            w = world_room(wall_lanes=True)
            sim, hall, exit_, route = _fresh(world=w)
            return sim.add_agent(hall.at(12, 4 - d), route=route, state=st())

        return f

    for d in (0.05, 0.1, 0.15, 0.2, 0.3):
        c(f"add_agent.near_hole({d})", near_hole(d))

    def in_target():
        sim, hall, exit_, route = _fresh()
        a = sim.add_agent(hall.at(23, 6), route=route, state=st())
        r = [a.leaving, sim.reached_targets()]
        sim.iterate(1)
        return r + [sim.removed_agents(), sim.agent_count()]

    c("add_agent.in_exit", in_target)

    # targets and routes
    def target(desc, **kw):
        sim, hall, exit_, route = _fresh()
        d = desc(hall) if callable(desc) else desc
        t = sim.add_target(d, **kw)
        return [t, t.name, repr(t.description)]

    for name, desc, kw in [
        ("ok", lambda h: jps.Waypoint([(rect(1, 1, 3, 3), h)]), {}),
        (
            "name",
            lambda h: jps.Waypoint([(rect(1, 1, 3, 3), h)]),
            {"name": "w"},
        ),
        (
            "name_taken",
            lambda h: jps.Waypoint([(rect(1, 1, 3, 3), h)]),
            {"name": "exit"},
        ),
        (
            "name_none",
            lambda h: jps.Waypoint([(rect(1, 1, 3, 3), h)]),
            {"name": None},
        ),
        (
            "outside",
            lambda h: jps.Waypoint([(rect(100, 100, 103, 103), h)]),
            {},
        ),
        (
            "partly_outside",
            lambda h: jps.Waypoint([(rect(-2, -2, 1, 1), h)]),
            {},
        ),
        ("tiny", lambda h: jps.Waypoint([(rect(1, 1, 1.001, 1.001), h)]), {}),
        ("two_points", lambda h: jps.Waypoint([([(1, 1), (2, 2)], h)]), {}),
        (
            "hole",
            lambda h: jps.Waypoint(
                [
                    (
                        __import__("shapely").Polygon(
                            rect(1, 1, 5, 5), holes=[rect(2, 2, 3, 3)]
                        ),
                        h,
                    )
                ]
            ),
            {},
        ),
        ("empty", lambda h: jps.Waypoint([]), {}),
        ("not_pair", lambda h: jps.Waypoint([rect(1, 1, 3, 3)]), {}),
        ("region_none", lambda h: jps.Waypoint([(rect(1, 1, 3, 3), None)]), {}),
        (
            "foreign_region",
            lambda h: jps.Waypoint([(rect(1, 1, 3, 3), _fresh()[1])]),
            {},
        ),
        ("not_a_description", lambda h: "wp", {}),
        ("none", None, {}),
        (
            "exit_ok",
            lambda h: jps.Exit([(rect(1, 1, 3, 3), h), (rect(5, 5, 7, 7), h)]),
            {},
        ),
        (
            "cw_polygon",
            lambda h: jps.Waypoint([(rect(1, 1, 3, 3)[::-1], h)]),
            {},
        ),
        (
            "nan",
            lambda h: jps.Waypoint([([(1, 1), (2, float("nan")), (3, 3)], h)]),
            {},
        ),
        (
            "collinear",
            lambda h: jps.Waypoint([([(1, 1), (2, 2), (3, 3)], h)]),
            {},
        ),
    ]:
        c(f"add_target.{name}", target, desc, **kw)
    c(
        "description.mutate",
        lambda: setattr(jps.Waypoint([(rect(1, 1, 3, 3), None)]), "areas", 3),
    )

    def route(build, **kw):
        sim, hall, exit_, route = _fresh()
        w = sim.add_target(jps.Waypoint([(rect(1, 1, 3, 3), hall)]), name="w")
        v = sim.add_target(jps.Waypoint([(rect(5, 1, 7, 3), hall)]), name="v")
        transitions = build(sim, w, v, exit_)
        r = sim.add_route(transitions, **kw)
        agent = sim.add_agent(hall.at(10, 8), route=r, state=st())
        sim.iterate(2)
        return [r, r.name, agent.current_target]

    A = jps.AGENT_LOCATION
    route_cases = {
        "ok": lambda s, w, v, e: [
            jps.FixedTransition(A, w),
            jps.FixedTransition(w, e),
        ],
        "empty": lambda s, w, v, e: [],
        "no_start": lambda s, w, v, e: [jps.FixedTransition(w, e)],
        "two_starts": lambda s, w, v, e: [
            jps.FixedTransition(A, w),
            jps.FixedTransition(A, v),
        ],
        "two_leaving_one": lambda s, w, v, e: [
            jps.FixedTransition(A, w),
            jps.FixedTransition(w, v),
            jps.FixedTransition(w, e),
        ],
        "disconnected": lambda s, w, v, e: [
            jps.FixedTransition(A, w),
            jps.FixedTransition(v, e),
        ],
        "loop": lambda s, w, v, e: [
            jps.FixedTransition(A, w),
            jps.FixedTransition(w, v),
            jps.FixedTransition(v, w),
        ],
        "self_loop": lambda s, w, v, e: [
            jps.FixedTransition(A, w),
            jps.FixedTransition(w, w),
        ],
        "side_entry": lambda s, w, v, e: [
            jps.FixedTransition(A, w),
            jps.FixedTransition(v, w),
        ],
        "from_exit": lambda s, w, v, e: [
            jps.FixedTransition(A, e),
            jps.FixedTransition(e, w),
        ],
        "foreign_target": lambda s, w, v, e: [
            jps.FixedTransition(A, _fresh()[2])
        ],
        "not_transitions": lambda s, w, v, e: [w, e],
        "tuple": lambda s, w, v, e: (jps.FixedTransition(A, w),),
        "round_robin": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {w: 2, v: 1}),
            jps.FixedTransition(w, e),
            jps.FixedTransition(v, e),
        ],
        "round_robin_zero": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {w: 0})
        ],
        "round_robin_neg": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {w: -1})
        ],
        "round_robin_big": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {w: 1_000_000_001})
        ],
        "round_robin_max": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {w: 1_000_000_000, v: 999_999_999})
        ],
        "round_robin_float": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {w: 1.5})
        ],
        "round_robin_bool": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {w: True})
        ],
        "round_robin_empty": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {})
        ],
        "round_robin_agent_target": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {A: 1})
        ],
        "round_robin_str_target": lambda s, w, v, e: [
            jps.RoundRobinTransition(A, {"w": 1})
        ],
        "least_targeted_empty": lambda s, w, v, e: [
            jps.LeastTargetedTransition(A, [])
        ],
        "least_targeted_dups": lambda s, w, v, e: [
            jps.LeastTargetedTransition(A, [w, w, v])
        ],
        "least_targeted_agent": lambda s, w, v, e: [
            jps.LeastTargetedTransition(A, [A])
        ],
        "fixed_to_agent_location": lambda s, w, v, e: [
            jps.FixedTransition(A, A)
        ],
        "fixed_source_str": lambda s, w, v, e: [jps.FixedTransition("x", w)],
        "fixed_target_none": lambda s, w, v, e: [jps.FixedTransition(A, None)],
        "mixed": lambda s, w, v, e: [
            jps.LeastTargetedTransition(A, [w, v]),
            jps.RoundRobinTransition(w, {e: 3}),
            jps.FixedTransition(v, e),
        ],
    }
    for name, build in route_cases.items():
        c(f"add_route.{name}", route, build)
    c("add_route.name_taken", route, route_cases["ok"], name="route")
    c("add_route.name_none", route, route_cases["ok"], name=None)
    c(
        "add_route.reprs",
        lambda: [
            repr(jps.AGENT_LOCATION),
            repr(
                jps.FixedTransition(
                    A, jps.AGENT_LOCATION.__class__ and _fresh()[2]
                )
            ),
        ],
    )

    # lookups and queries on a populated simulation
    def populated():
        sim, hall, exit_, route = _fresh()
        sim.add_agent(hall.at(3, 6), route=route, state=st(), name="anna")
        sim.add_agent(hall.at(6, 6), route=route, state=st())
        return sim, hall, exit_, route

    def lookup(kind, key):
        def f():
            sim, hall, exit_, route = populated()
            return getattr(sim, kind)(key)

        return f

    for kind in ("agent", "target", "route"):
        for key in (
            0,
            1,
            2,
            3,
            99,
            -1,
            "anna",
            "exit",
            "route",
            "nope",
            "",
            None,
            1.0,
            True,
            b"x",
            (1,),
        ):
            c(f"lookup.{kind}({key!r})", lookup(kind, key))

    def sim_call(label, fn):
        def f():
            sim, hall, exit_, route = populated()
            return fn(sim, hall, exit_, route)

        c(label, f)

    sim_call(
        "lookups.targets_routes_agents",
        lambda s, h, e, r: [
            s.targets(),
            s.routes(),
            list(s.agents()),
            s.agent_count(),
        ],
    )
    sim_call(
        "lookups.reprs",
        lambda s, h, e, r: [repr(e), repr(r), repr(next(s.agents())), repr(h)],
    )
    sim_call(
        "iterate.zero", lambda s, h, e, r: [s.iterate(0), s.iteration_count()]
    )
    sim_call("iterate.negative", lambda s, h, e, r: s.iterate(-1))
    sim_call("iterate.float", lambda s, h, e, r: s.iterate(1.5))
    sim_call("iterate.str", lambda s, h, e, r: s.iterate("a"))
    sim_call(
        "iterate.many",
        lambda s, h, e, r: [
            s.iterate(50),
            s.iteration_count(),
            s.elapsed_time(),
            s.delta_time(),
        ],
    )
    sim_call("iterate.after_close", lambda s, h, e, r: (s.close(), s.iterate()))
    sim_call("close.twice", lambda s, h, e, r: (s.close(), s.close(), "ok"))
    for label, fn in {
        "agents": lambda s, h, e, r: list(s.agents()),
        "agent_count": lambda s, h, e, r: s.agent_count(),
        "agent_locations": lambda s, h, e, r: s.agent_locations(),
        "elapsed_time": lambda s, h, e, r: s.elapsed_time(),
        "geometry": lambda s, h, e, r: s.geometry,
        "targets": lambda s, h, e, r: s.targets(),
        "add_agent": lambda s, h, e, r: s.add_agent(
            h.at(9, 9), route=r, state=st()
        ),
        "travel_times": lambda s, h, e, r: s.travel_times(e),
        "reached_targets": lambda s, h, e, r: s.reached_targets(),
        "agent_state": lambda s, h, e, r: next(s.agents()).state,
    }.items():
        sim_call(
            f"closed.{label}",
            lambda s, h, e, r, fn=fn: (s.close(), fn(s, h, e, r))[1],
        )

    def handles_after_close():
        sim, hall, exit_, route = populated()
        a = sim.agent("anna")
        sim.close()
        return [repr(a), a.id, a.name]

    c("closed.agent_handle", handles_after_close)
    sim_call(
        "mark.twice",
        lambda s, h, e, r: (
            s.mark_agent_for_removal(s.agent("anna")),
            s.mark_agent_for_removal(s.agent("anna")),
            s.iterate(),
            s.removed_agents(),
            s.agent_count(),
        ),
    )
    sim_call(
        "mark.removed_agent",
        lambda s, h, e, r: (
            lambda a: (
                s.mark_agent_for_removal(a),
                s.iterate(),
                s.mark_agent_for_removal(a),
            )
        )(s.agent("anna")),
    )
    sim_call(
        "mark.foreign_agent",
        lambda s, h, e, r: s.mark_agent_for_removal(
            next(populated()[0].agents())
        ),
    )
    sim_call("mark.int", lambda s, h, e, r: s.mark_agent_for_removal(1))
    sim_call(
        "agent.removed_attrs",
        lambda s, h, e, r: (
            lambda a: (s.mark_agent_for_removal(a), s.iterate(), [a.location])
        )(s.agent("anna")),
    )
    sim_call(
        "agent.removed_name",
        lambda s, h, e, r: (
            lambda a: (s.mark_agent_for_removal(a), s.iterate(), a.name)
        )(s.agent("anna")),
    )
    sim_call(
        "agent.removed_state",
        lambda s, h, e, r: (
            lambda a: (s.mark_agent_for_removal(a), s.iterate(), a.state.radius)
        )(s.agent("anna")),
    )
    sim_call(
        "agent.removed_repr",
        lambda s, h, e, r: (
            lambda a: (s.mark_agent_for_removal(a), s.iterate(), repr(a))
        )(s.agent("anna")),
    )
    sim_call(
        "agent.attrs",
        lambda s, h, e, r: (
            lambda a: [
                a.id,
                a.name,
                a.route,
                a.current_target,
                a.location,
                a.leaving,
                a.route_orientation,
                a.state.radius,
            ]
        )(s.agent("anna")),
    )
    sim_call(
        "agent.set_location",
        lambda s, h, e, r: setattr(s.agent("anna"), "location", h.at(1, 1)),
    )
    sim_call(
        "agent.eq_hash",
        lambda s, h, e, r: (
            lambda a, b: [
                a == b,
                a == s.agent("anna"),
                hash(a) == hash(s.agent("anna")),
                a == 1,
            ]
        )(s.agent("anna"), [x for x in s.agents() if x.name == ""][0]),
    )
    sim_call("reroute.none", lambda s, h, e, r: s.agent("anna").reroute())
    sim_call(
        "reroute.both",
        lambda s, h, e, r: s.agent("anna").reroute(
            route=r, steer_to=h.at(1, 1)
        ),
    )
    sim_call(
        "reroute.steer_and_target",
        lambda s, h, e, r: s.agent("anna").reroute(
            steer_to=h.at(1, 1), first_target=e
        ),
    )
    sim_call(
        "reroute.target_only_ok",
        lambda s, h, e, r: (
            s.agent("anna").reroute(first_target=e),
            s.agent("anna").current_target,
        )[1],
    )
    sim_call(
        "reroute.target_only_steered",
        lambda s, h, e, r: (
            lambda a: (
                a.reroute(steer_to=h.at(1, 1)),
                a.reroute(first_target=e),
            )
        )(s.agent("anna")),
    )
    sim_call(
        "reroute.target_not_in_route",
        lambda s, h, e, r: s.agent("anna").reroute(
            route=r,
            first_target=s.add_target(jps.Waypoint([(rect(1, 1, 2, 2), h)])),
        ),
    )
    sim_call(
        "reroute.foreign_route",
        lambda s, h, e, r: s.agent("anna").reroute(route=_fresh()[3]),
    )
    sim_call(
        "reroute.foreign_target",
        lambda s, h, e, r: s.agent("anna").reroute(first_target=_fresh()[2]),
    )
    sim_call(
        "reroute.foreign_location",
        lambda s, h, e, r: s.agent("anna").reroute(
            steer_to=_fresh()[1].at(1, 1)
        ),
    )
    sim_call(
        "reroute.leaving",
        lambda s, h, e, r: (
            lambda a: (s.mark_agent_for_removal(a), a.reroute(route=r))
        )(s.agent("anna")),
    )
    sim_call(
        "reroute.same_route",
        lambda s, h, e, r: (
            s.agent("anna").reroute(route=r),
            s.iterate(3),
            s.reached_targets(),
        )[2],
    )
    sim_call(
        "reroute.in_target",
        lambda s, h, e, r: (
            s.agent("anna").reroute(steer_to=h.at(3, 6)),
            s.iterate(3),
            s.reached_targets(),
        )[2],
    )
    sim_call(
        "range.foreign",
        lambda s, h, e, r: s.agents_in_range(_fresh()[1].at(3, 6), 2.0),
    )
    sim_call("range.tuple", lambda s, h, e, r: s.agents_in_range((3, 6), 2.0))
    sim_call("range.ok", lambda s, h, e, r: s.agents_in_range(h.at(3, 6), 3.5))
    sim_call(
        "polygon.foreign_region",
        lambda s, h, e, r: s.agents_in_polygon(
            rect(0, 0, 9, 9), region=_fresh()[1]
        ),
    )
    sim_call(
        "polygon.positional_region",
        lambda s, h, e, r: s.agents_in_polygon(rect(0, 0, 9, 9), h),
    )
    sim_call(
        "speed.default_foreign",
        lambda s, h, e, r: s.set_default_speed_field(
            _fresh()[1], np.ones((3, 3))
        ),
    )
    sim_call(
        "speed.custom_foreign_target",
        lambda s, h, e, r: s.set_custom_speed_field(
            _fresh()[2], h, np.ones((3, 3))
        ),
    )
    sim_call(
        "speed.custom_target_int",
        lambda s, h, e, r: s.set_custom_speed_field(0, h, np.ones((3, 3))),
    )
    sim_call(
        "speed.has_custom_foreign",
        lambda s, h, e, r: s.has_custom_speed_field(_fresh()[2], h),
    )
    sim_call(
        "speed.travel_time_foreign",
        lambda s, h, e, r: s.travel_time(_fresh()[2], h.at(3, 6)),
    )
    sim_call(
        "speed.travel_time_waypoint_no_route",
        lambda s, h, e, r: s.travel_time(
            s.add_target(jps.Waypoint([(rect(1, 1, 2, 2), h)])), h.at(8, 8)
        ),
    )
    sim_call("speed.travel_times_int", lambda s, h, e, r: s.travel_times(1))
    sim_call(
        "tracing",
        lambda s, h, e, r: [s.set_tracing(False), jps.is_tracing_enabled()],
    )
    sim_call("timer", lambda s, h, e, r: type(s.timer).__name__)
    sim_call("trajectory.agent_in_dead_end", lambda s, h, e, r: None)

    # dead end narrower than two cells
    def dead_end():
        b = jps.GeometryBuilder()
        room = b.add_region(
            boundary=[
                (0, 0),
                (10, 0),
                (10, 4),
                (5.2, 4),
                (5.2, 4.3),
                (4.9, 4.3),
                (4.9, 4),
                (0, 4),
            ],
            height=0.0,
        )
        sim = jps.Simulation(
            model=jps.CollisionFreeSpeedModel(), geometry=b.build()
        )
        t = sim.add_target(jps.Exit([(rect(9, 0, 10, 4), room)]))
        r = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, t)])
        a = sim.add_agent(
            room.at(5.05, 4.2),
            route=r,
            state=jps.CollisionFreeSpeedModelState(radius=0.02),
        )
        sim.iterate(3)
        return a.location

    c("add_agent.narrow_dead_end", dead_end)

    # steering to unreachable / odd locations
    def steer(x, y):
        def f():
            w = world_room(wall_lanes=True)
            sim, hall, exit_, route = _fresh(world=w)
            a = sim.add_agent(hall.at(3, 6), steer_to=hall.at(x, y), state=st())
            sim.iterate(40)
            return [
                a.location,
                a.current_target,
                a.route_orientation,
                sim.reached_targets(),
            ]

        return f

    for x, y in (
        (3, 6),
        (3.01, 6),
        (5, 6),
        (10, 10),
        (20, 1),
        (0.01, 0.01),
        (23.99, 11.99),
    ):
        c(f"steer.to({x},{y})", steer(x, y))
    c(
        "steer.to_hole",
        lambda: world_room(wall_lanes=True).regions["hall"].at(12, 6),
    )


def _custom_model_errors(ctx):
    jps = _jps()
    c = ctx.call
    cm = custom_models()

    @dataclasses.dataclass(kw_only=True, frozen=True)
    class S:
        v: float = 0.0
        radius: float = 0.2

    class Base(jps.CustomOperationalModel):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state, v=state.v + 1), (0.01, 0.0)

    def run(model, n=2, state=None, **kw):
        w = world_room()
        sim = jps.Simulation(model=model, geometry=w.geometry, dt=0.05)
        hall = w.regions["hall"]
        exit_ = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
        route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_)])
        a = sim.add_agent(
            hall.at(3, 6), route=route, state=S() if state is None else state
        )
        b = sim.add_agent(hall.at(3.8, 6), route=route, state=S(radius=0.3))
        sim.iterate(n)
        return [a.location, a.state, b.state, a.route_orientation]

    class RetSame(Base):
        def compute_next_state(self, state, step):
            return state, (0.0, 0.0)

    class RetNone(Base):
        def compute_next_state(self, state, step):
            return None

    class RetTuple3(Base):
        def compute_next_state(self, state, step):
            return state, (0.0, 0.0), 1

    class RetStateOnly(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state)

    class RetMoveNan(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), (float("nan"), 0.0)

    class RetMoveInf(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), (float("inf"), 0.0)

    class RetMoveStr(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), ("a", 0.0)

    class RetMoveShort(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), (0.0,)

    class RetMoveList(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), [0.01, 0.0]

    class RetMoveNp(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), np.array([0.01, 0.0])

    class RetMoveBig(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), (50.0, 0.0)

    class RetMoveWall(Base):
        def compute_next_state(self, state, step):
            return dataclasses.replace(state), (0.0, -50.0)

    class RetOtherType(Base):
        def compute_next_state(self, state, step):
            return jps.CollisionFreeSpeedModelState(), (0.0, 0.0)

    class RetNewType(Base):
        def compute_next_state(self, state, step):
            return {"v": 1}, (0.0, 0.0)

    class Raises(Base):
        def compute_next_state(self, state, step):
            raise KeyError("boom")

    class RaisesSim(Base):
        def compute_next_state(self, state, step):
            raise jps.InvalidValueError("custom boom")

    class RaisesBase(Base):
        def compute_next_state(self, state, step):
            raise SystemExit(3)

    class Stores(Base):
        stored = []

        def compute_next_state(self, state, step):
            Stores.stored.append(step)
            return dataclasses.replace(state), (0.0, 0.0)

    class Mutates(Base):
        def compute_next_state(self, state, step):
            object.__setattr__(state, "v", 99.0)
            return dataclasses.replace(state), (0.0, 0.0)

    class IterInside(Base):
        sim = None

        def compute_next_state(self, state, step):
            IterInside.sim.iterate()
            return dataclasses.replace(state), (0.0, 0.0)

    class AddInside(Base):
        sim = None

        def compute_next_state(self, state, step):
            IterInside.sim.add_agent(None)
            return dataclasses.replace(state), (0.0, 0.0)

    class NeighborsAfter(Base):
        keep = None

        def compute_next_state(self, state, step):
            NeighborsAfter.keep = step.other_agents_in_range(5.0)
            return dataclasses.replace(state), (0.0, 0.0)

    class BadConstraint(Base):
        def check_model_constraint(self, state, view):
            raise ValueError(f"constraint {state.radius}")

    class BadConstraintNeighbors(Base):
        def check_model_constraint(self, state, view):
            n = view.other_agents_in_range(5.0)
            if n:
                raise RuntimeError(
                    f"{len(n)} neighbors, first at {n[0].relative_position}"
                )

    class SeedNone(Base):
        def seed_agent_state(self, state):
            return None

    class SeedOther(Base):
        def seed_agent_state(self, state):
            return S(v=5.0)

    class SeedRaises(Base):
        def seed_agent_state(self, state):
            raise OSError("seed failed")

    class BadMapping(Base):
        def compute_next_state(self, state, step):
            step = step.with_neighbor_state_mapping(lambda s: 1 / 0)
            step.other_agents_in_range(5.0)
            return dataclasses.replace(state), (0.0, 0.0)

    class MappingNotCallable(Base):
        def compute_next_state(self, state, step):
            step.with_neighbor_state_mapping(5)
            return dataclasses.replace(state), (0.0, 0.0)

    class BadPredicate(Base):
        def compute_next_state(self, state, step):
            step.other_agents_in_range(5.0, lambda n: 1 / 0)
            return dataclasses.replace(state), (0.0, 0.0)

    class PredicateNonBool(Base):
        def compute_next_state(self, state, step):
            r = step.other_agents_in_range(5.0, lambda n: "yes")
            return dataclasses.replace(state, v=len(r)), (0.0, 0.0)

    bad_view_calls: list = []

    class BadArgs(Base):
        def compute_next_state(self, state, step):
            calls = {
                "walls_neg": lambda: step.walls_in_range(-1),
                "walls_str": lambda: step.walls_in_range("a"),
                "walls_nan": lambda: step.walls_in_range(float("nan")),
                "others_neg": lambda: step.other_agents_in_range(-1),
                "others_nan": lambda: step.other_agents_in_range(float("nan")),
                "between_none": lambda: step.no_geometry_between(None),
                "between_3d": lambda: step.no_geometry_between((1, 2, 3)),
                "between_str": lambda: step.no_geometry_between("a"),
                "between_nan": lambda: step.no_geometry_between(
                    (float("nan"), 0.0)
                ),
            }
            for name, fn in calls.items():
                try:
                    bad_view_calls.append([name, enc(fn())])
                except Exception as e:
                    bad_view_calls.append([name, enc_exception(e)])
            return dataclasses.replace(state), (0.0, 0.0)

    c("custom.ok", run, Base())
    c("custom.bad_view_args", run, BadArgs(), 1)
    ctx.log("custom.bad_view_args.results", bad_view_calls)
    c("custom.not_instantiable", lambda: jps.CustomOperationalModel())
    c(
        "custom.no_compute",
        lambda: type("X", (jps.CustomOperationalModel,), {})(),
    )
    for name, cls in {
        "returns_same_state": RetSame,
        "returns_none": RetNone,
        "returns_3tuple": RetTuple3,
        "returns_state_only": RetStateOnly,
        "move_nan": RetMoveNan,
        "move_inf": RetMoveInf,
        "move_str": RetMoveStr,
        "move_short": RetMoveShort,
        "move_list": RetMoveList,
        "move_numpy": RetMoveNp,
        "move_big": RetMoveBig,
        "move_into_wall": RetMoveWall,
        "other_state_type": RetOtherType,
        "dict_state": RetNewType,
        "raises_keyerror": Raises,
        "raises_simulation_error": RaisesSim,
        "raises_systemexit": RaisesBase,
        "mutates_state": Mutates,
        "check_constraint_raises": BadConstraint,
        "check_constraint_neighbors": BadConstraintNeighbors,
        "seed_none": SeedNone,
        "seed_other": SeedOther,
        "seed_raises": SeedRaises,
        "mapping_raises": BadMapping,
        "mapping_not_callable": MappingNotCallable,
        "predicate_raises": BadPredicate,
        "predicate_nonbool": PredicateNonBool,
    }.items():
        c(f"custom.{name}", run, cls())

    def stored_step():
        run(Stores())
        s = Stores.stored[0]
        out = []
        for fn in (
            lambda: s.dt,
            lambda: s.route_orientation,
            lambda: s.walls_in_range(1.0),
            lambda: s.other_agents_in_range(1.0),
            lambda: s.no_geometry_between((1.0, 1.0)),
            lambda: s.with_neighbor_state_mapping(lambda x: x),
            lambda: repr(s),
        ):
            try:
                out.append(enc(fn()))
            except Exception as e:
                out.append(enc_exception(e))
        return out

    c("custom.stored_step_after_callback", stored_step)

    def stored_neighbors():
        run(NeighborsAfter())
        out = []
        for n in NeighborsAfter.keep:
            for fn in (
                lambda: n.relative_position,
                lambda: n.state,
                lambda: repr(n),
            ):
                try:
                    out.append(enc(fn()))
                except Exception as e:
                    out.append(enc_exception(e))
        return out

    c("custom.stored_neighbors_after_callback", stored_neighbors)

    def inside(cls, call):
        def f():
            w = world_room()
            m = cls()
            sim = jps.Simulation(model=m, geometry=w.geometry, dt=0.05)
            cls.sim = sim
            hall = w.regions["hall"]
            exit_ = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
            route = sim.add_route(
                [jps.FixedTransition(jps.AGENT_LOCATION, exit_)]
            )
            a = sim.add_agent(hall.at(3, 6), route=route, state=S())
            cls.call = call
            cls.exit_, cls.route, cls.hall, cls.agent = exit_, route, hall, a
            sim.iterate(1)
            return [a.state]

        return f

    def make_inside(label, action):
        class M(Base):
            def compute_next_state(self, state, step):
                M.err = None
                try:
                    action(M)
                except Exception as e:
                    M.err = enc_exception(e)
                    ctx.log(f"custom.inside.{label}", M.err)
                    return dataclasses.replace(state), (0.0, 0.0)
                ctx.log(f"custom.inside.{label}", "no error")
                return dataclasses.replace(state), (0.0, 0.0)

        def f():
            w = world_room()
            sim = jps.Simulation(model=M(), geometry=w.geometry, dt=0.05)
            M.sim = sim
            hall = w.regions["hall"]
            exit_ = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
            route = sim.add_route(
                [jps.FixedTransition(jps.AGENT_LOCATION, exit_)]
            )
            a = sim.add_agent(hall.at(3, 6), route=route, state=S())
            M.exit_, M.route, M.hall, M.agent = exit_, route, hall, a
            sim.iterate(1)
            return [a.state]

        c(f"custom.inside_run.{label}", f)

    make_inside("iterate", lambda M: M.sim.iterate())
    make_inside("close", lambda M: M.sim.close())
    make_inside(
        "add_agent",
        lambda M: M.sim.add_agent(M.hall.at(9, 6), route=M.route, state=S()),
    )
    make_inside("mark_removal", lambda M: M.sim.mark_agent_for_removal(M.agent))
    make_inside(
        "add_target",
        lambda M: M.sim.add_target(jps.Waypoint([(rect(1, 1, 2, 2), M.hall)])),
    )
    make_inside(
        "add_route",
        lambda M: M.sim.add_route(
            [jps.FixedTransition(jps.AGENT_LOCATION, M.exit_)]
        ),
    )
    make_inside("reroute", lambda M: M.agent.reroute(route=M.route))
    make_inside("read_agents", lambda M: [a.location for a in M.sim.agents()])
    make_inside("read_state", lambda M: M.agent.state)
    make_inside("agent_count", lambda M: M.sim.agent_count())
    make_inside(
        "agents_in_range", lambda M: M.sim.agents_in_range(M.hall.at(3, 6), 2.0)
    )
    make_inside("travel_times", lambda M: M.sim.travel_times(M.exit_))
    make_inside(
        "set_speed_field",
        lambda M: M.sim.set_default_speed_field(
            M.hall, M.sim.default_speed_fields()[M.hall].values
        ),
    )
    make_inside("elapsed", lambda M: M.sim.elapsed_time())

    # built-in models called directly
    def direct(model_fn, state_fn, step):
        def f():
            m = model_fn()
            return m.compute_next_state(state_fn(), step)

        return f

    c(
        "direct.compute_wrong_step",
        direct(
            jps.CollisionFreeSpeedModel, jps.CollisionFreeSpeedModelState, 42
        ),
    )
    c(
        "direct.compute_none_step",
        direct(
            jps.CollisionFreeSpeedModel, jps.CollisionFreeSpeedModelState, None
        ),
    )
    c(
        "direct.seed_foreign",
        lambda: jps.WarpDriverModel().seed_state(
            jps.CollisionFreeSpeedModelState()
        ),
    )
    c(
        "direct.seed_ok",
        lambda: [
            jps.WarpDriverModel(rng_seed=3)
            .seed_state(jps.WarpDriverModelState())
            .detour_side
        ],
    )
    c(
        "direct.seed_cfsm",
        lambda: (
            type(
                jps.CollisionFreeSpeedModel().seed_state(
                    jps.CollisionFreeSpeedModelState()
                )
            ).__name__
        ),
    )
    c(
        "direct.seed_anticipation",
        lambda: (
            type(
                jps.AnticipationVelocityModel().seed_state(
                    jps.AnticipationVelocityModelState()
                )
            ).__name__
        ),
    )
    c("direct.seed_none", lambda: jps.WarpDriverModel().seed_state(None))

    def delegate_unseeded():
        class NoSeed(cm.Delegating):
            def seed_agent_state(self, state):
                return state

        w = world_room()
        sim = jps.Simulation(
            model=NoSeed(jps.WarpDriverModel()), geometry=w.geometry
        )
        hall = w.regions["hall"]
        e = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
        r = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, e)])
        sim.add_agent(
            hall.at(3, 6),
            route=r,
            state=cm.Wrapped(sub=jps.WarpDriverModelState()),
        )
        sim.iterate()

    c("delegate.unseeded", delegate_unseeded)

    def delegate_wrong_inner_state():
        w = world_room()
        sim = jps.Simulation(
            model=cm.Delegating(
                jps.CollisionFreeSpeedModel(), repack_neighbors=False
            ),
            geometry=w.geometry,
        )
        hall = w.regions["hall"]
        e = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
        r = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, e)])
        sim.add_agent(
            hall.at(3, 6),
            route=r,
            state=cm.Wrapped(sub=jps.SocialForceModelState()),
        )
        sim.iterate()

    c("delegate.wrong_inner_state", delegate_wrong_inner_state)

    def delegate_no_repack_neighbors():
        w = world_room()
        sim = jps.Simulation(
            model=cm.Delegating(
                jps.CollisionFreeSpeedModel(), repack_neighbors=False
            ),
            geometry=w.geometry,
        )
        hall = w.regions["hall"]
        e = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
        r = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, e)])
        for x in (3, 3.8):
            sim.add_agent(
                hall.at(x, 6),
                route=r,
                state=cm.Wrapped(sub=jps.CollisionFreeSpeedModelState()),
            )
        sim.iterate()

    c("delegate.neighbors_not_repacked", delegate_no_repack_neighbors)

    def custom_state_none():
        w = world_room()
        sim = jps.Simulation(model=Base(), geometry=w.geometry)
        hall = w.regions["hall"]
        e = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
        r = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, e)])
        sim.add_agent(hall.at(3, 6), route=r)

    c("custom.add_agent_no_state", custom_state_none)
    c(
        "custom.add_agent_builtin_state",
        lambda: _custom_with_state(Base(), jps.CollisionFreeSpeedModelState()),
    )
    c(
        "custom.add_agent_unhashable_state",
        lambda: _custom_with_state(Base(), {"v": 1}),
    )
    c("custom.state_numbers", lambda: _custom_with_state(Base(), 3.5))


def _custom_with_state(model, state):
    jps = _jps()
    w = world_room()
    sim = jps.Simulation(model=model, geometry=w.geometry)
    hall = w.regions["hall"]
    e = sim.add_target(jps.Exit([(rect(22, 0, 24, 12), hall)]))
    r = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, e)])
    a = sim.add_agent(hall.at(3, 6), route=r, state=state)
    sim.iterate()
    return [a.state]


@scenario(
    "query.errors.geometry",
    "queries",
    "error types and texts: GeometryBuilder, regions, locations, engine",
)
def _q_errors_geometry(ctx):
    _geometry_errors(ctx)


@scenario(
    "query.errors.models",
    "queries",
    "error types and texts: model and state parameters, Simulation arguments",
)
def _q_errors_models(ctx):
    _model_errors(ctx)


@scenario(
    "query.errors.simulation",
    "queries",
    "error types and texts: agents, targets, routes, lookups, closed simulations",
)
def _q_errors_sim(ctx):
    _sim_errors(ctx)


@scenario(
    "query.errors.custom_model",
    "queries",
    "error types and texts: Python models, callbacks, delegation",
)
def _q_errors_custom(ctx):
    _custom_model_errors(ctx)
