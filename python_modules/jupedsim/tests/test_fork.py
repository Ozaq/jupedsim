# SPDX-License-Identifier: LGPL-3.0-or-later
import copy
import pickle
import threading
from dataclasses import dataclass, field, replace

import jupedsim as jps
import numpy as np
import pytest
from jupedsim.models.orca import ORCAModel, ORCAState


def _box(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


class _World:
    """Two floors, two routes and some agents; more of them come later."""

    def __init__(self, geometry, model, state=None, **kwargs):
        self.sim = jps.Simulation(
            model=model, geometry=geometry, dt=0.05, **kwargs
        )
        self.state = state
        ground, upper = geometry.region(0), geometry.region(1)
        sim = self.sim
        near = sim.add_target(
            jps.Waypoint([(_box(3, 7, 5, 9), ground)]), name="near"
        )
        below = sim.add_target(
            jps.Exit([(_box(5, 14, 7, 16), ground)]), name="below"
        )
        above = sim.add_target(
            jps.Exit([(_box(1, 8, 3, 12), upper)]), name="above"
        )
        sim.add_route(
            [
                jps.RoundRobinTransition(
                    jps.AGENT_LOCATION, {near: 2, above: 1}
                ),
                jps.LeastTargetedTransition(near, [below, above]),
            ],
            name="route",
        )
        for number, y in enumerate((5, 7, 9, 11)):
            self.add(sim, ground.at(1.5, y), name=f"agent {number}")
        self.add(sim, ground.at(2, 2), steer_to=upper.at(16, 16))

    def add(self, sim, location, *, steer_to=None, name=""):
        return sim.add_agent(
            location,
            route=None if steer_to else sim.route("route"),
            steer_to=steer_to,
            state=self.state and self.state(),
            name=name,
        )

    def run(self, sim, iterations):
        """Iterates and returns where the agents were, to the last bit."""
        ground = sim.geometry.region(0)
        seen = []
        for _ in range(iterations):
            if sim.iteration_count() == 40:
                self.add(sim, ground.at(1.5, 13), name="late")
            if sim.iteration_count() == 60:
                sim.mark_agent_for_removal(sim.agent("agent 1"))
            sim.iterate()
            _, xyz, regions = sim.agent_locations()
            reached = [(r.time, r.location.xy) for r in sim.reached_targets()]
            seen.append(
                (
                    xyz.tobytes(),
                    regions.tobytes(),
                    reached,
                    [r.time for r in sim.removed_agents()],
                )
            )
        return seen


@dataclass(frozen=True)
class _Wandering:
    sub: object
    steps: list = field(default_factory=list)


class _WanderingModel(jps.CustomOperationalModel):
    """Draws its own random numbers and delegates to a model that does so."""

    def __init__(self):
        self.rng = np.random.default_rng(3)
        self.inner = jps.WarpDriverModel(rng_seed=5)
        self.computed = {}

    def seed_agent_state(self, state):
        return replace(state, sub=self.inner.seed_state(state.sub))

    def compute_next_state(self, state, step):
        sub, (dx, dy) = self.inner.compute_next_state(
            state.sub, step.with_neighbor_state_mapping(lambda s: s.sub)
        )
        self.computed[len(state.steps)] = True
        jitter = self.rng.normal(0, 1e-3, 2)
        # Shared by the states of all steps, which the fork must not see.
        state.steps.append(dx)
        return replace(state, sub=sub), (dx + jitter[0], dy + jitter[1])


MODELS = {
    "collision_free_speed": (jps.CollisionFreeSpeedModel, None),
    "anticipation_velocity": (jps.AnticipationVelocityModel, None),
    "warp_driver": (jps.WarpDriverModel, None),
    "wandering": (
        _WanderingModel,
        lambda: _Wandering(jps.WarpDriverModelState()),
    ),
    "orca": (lambda: ORCAModel(pref_noise=1e-3, seed=1), ORCAState),
}


@pytest.mark.parametrize("name", MODELS)
def test_a_fork_goes_on_as_the_original_would(u_stair_geometry, name):
    model, state = MODELS[name]
    world = _World(u_stair_geometry, model(), state)
    expected = world.run(world.sim, 80)

    world = _World(u_stair_geometry, model(), state)
    sim = world.sim
    before = world.run(sim, 30)
    fork = sim.fork()
    second = fork.fork()
    assert before + world.run(fork, 50) == expected
    assert sim.iteration_count() == 30
    assert before + world.run(sim, 50) == expected
    assert before + world.run(second, 50) == expected


@pytest.fixture
def world(u_stair_geometry):
    return _World(u_stair_geometry, jps.CollisionFreeSpeedModel())


def test_things_keep_ids_and_names(world):
    sim = world.sim
    sim.iterate(10)
    fork = sim.fork()
    for things in ("agents", "targets", "routes"):
        ours, theirs = (
            list(getattr(sim, things)()),
            list(getattr(fork, things)()),
        )
        assert [t.id for t in ours] == [t.id for t in theirs]
        assert [t.name for t in ours] == [t.name for t in theirs]
        assert all(a != b for a, b in zip(ours, theirs))
    assert fork.target("near").description is sim.target("near").description
    agent = sim.agent("agent 0")
    counterpart = fork.agent(agent.id)
    assert counterpart.location.xy == agent.location.xy
    assert counterpart.current_target == fork.target(agent.current_target.id)
    # Of the same geometry.
    assert fork.geometry is sim.geometry
    fork.agents_in_range(agent.location, 1.0)


def test_handles_belong_to_one_of_the_two(world):
    sim, fork = world.sim, world.sim.fork()
    with pytest.raises(ValueError, match="belongs to another simulation"):
        fork.mark_agent_for_removal(sim.agent("agent 0"))
    with pytest.raises(ValueError, match="belongs to another simulation"):
        fork.agent("agent 0").reroute(route=sim.route("route"))


def test_later_agents_have_other_ids_but_may_share_a_name(world):
    sim, fork = world.sim, world.sim.fork()
    here = sim.geometry.region(0).at(17, 17)
    ours = world.add(sim, here, name="new")
    theirs = world.add(fork, here, name="new")
    assert ours.id != theirs.id
    assert fork.agent("new") == theirs
    with pytest.raises(KeyError):
        fork.agent(ours.id)


def test_changes_do_not_show_in_the_other(world):
    sim, fork = world.sim, world.sim.fork()
    ground = sim.geometry.region(0)
    fork.agent("agent 0").state.desired_speed = 0.3
    fork.agent("agent 1").reroute(steer_to=ground.at(17, 17))
    fork.set_default_speed_field(
        ground, fork.default_speed_fields()[ground].values * 0.5
    )
    fork.set_custom_speed_field(
        fork.target("near"), ground, fork.default_speed_fields()[ground].values
    )
    fork.add_target(jps.Exit([(_box(16, 1, 18, 3), ground)]), name="extra")
    assert sim.agent("agent 0").state.desired_speed != 0.3
    assert isinstance(sim.agent("agent 1").current_target, jps.RouteTarget)
    assert not sim.has_custom_speed_field(sim.target("near"), ground)
    assert (
        sim.default_speed_fields()[ground].values.max()
        > fork.default_speed_fields()[ground].values.max()
    )
    here = ground.at(15, 15)
    assert sim.travel_time(sim.target("near"), here) < fork.travel_time(
        fork.target("near"), here
    )
    assert len(sim.targets()) == 3
    fork.close()
    sim.iterate()


def test_records_point_to_the_fork(world):
    sim = world.sim
    while not (sim.reached_targets() and sim.removed_agents()):
        sim.iterate(20)
    fork = sim.fork()
    for ours, theirs in [
        (sim.reached_targets(), fork.reached_targets()),
        (sim.removed_agents(), fork.removed_agents()),
    ]:
        assert [r.agent_id for r in ours] == [r.agent_id for r in theirs]
    for record in fork.reached_targets():
        if isinstance(record.target, jps.RouteTarget):
            assert record.target in fork.targets()
    assert {r.exit for r in fork.removed_agents()} <= set(fork.targets())

    # Those of agents added later join them, and the next iteration drops them.
    count = len(fork.reached_targets())
    fork.add_agent(
        fork.geometry.region(0).at(4, 8),
        route=fork.route("route"),
        first_target=fork.target("near"),
    )
    assert len(fork.reached_targets()) == count + 1
    assert len(sim.reached_targets()) == count
    fork.iterate()
    sim.iterate()
    assert len(fork.reached_targets()) <= 1


def test_a_subclass_copies_its_own_attributes(u_stair_geometry):
    class Plain(jps.Simulation):
        counts = None

    class Counting(Plain):
        def fork(self):
            fork = super().fork()
            fork.counts = dict(self.counts)
            return fork

    for kind, counts in ((Plain, None), (Counting, {"a": 1})):
        sim = kind(
            model=jps.CollisionFreeSpeedModel(), geometry=u_stair_geometry
        )
        sim.counts = {"a": 1}
        fork = sim.fork()
        assert type(fork) is kind
        assert fork.counts == counts
        assert fork.counts is not sim.counts


def test_the_timer_starts_at_zero(u_stair_geometry):
    world = _World(
        u_stair_geometry, jps.CollisionFreeSpeedModel(), timer_log_level=2
    )
    world.sim.iterate()
    fork = world.sim.fork()
    assert fork.timer.elapsed_time_us("Total Iteration") == 0
    assert world.sim.timer.elapsed_time_us("Total Iteration") > 0
    fork.iterate()
    assert "Neighborhood Search" in fork._obj.get_durations()


class _Writer(jps.TrajectoryWriter):
    def __init__(self):
        self.seen = []
        self.closed = False

    def begin_writing(self, simulation):
        self.seen.append("begin")

    def write_iteration_state(self, simulation):
        self.seen.append(simulation.iteration_count())

    def every_nth_frame(self):
        return 1

    def close(self):
        self.closed = True


@pytest.mark.parametrize("iterations", [0, 2])
def test_the_writer_stays_with_the_original(u_stair_geometry, iterations):
    writer = _Writer()
    world = _World(
        u_stair_geometry,
        jps.CollisionFreeSpeedModel(),
        trajectory_writer=writer,
    )
    world.sim.iterate(iterations)
    with world.sim.fork() as fork:
        fork.iterate(4)
    seen = ["begin", *range(iterations + 1)]
    assert (writer.seen, writer.closed) == (seen, False)


def test_a_fork_can_be_written_by_hand(world, tmp_path):
    world.sim.iterate(20)
    fork = world.sim.fork()
    path = tmp_path / "fork.h5"
    with jps.Hdf5TrajectoryWriter(
        output_file=path, every_nth_frame=10, write_travel_times=True
    ) as writer:
        writer.begin_writing(fork)
        writer.write_iteration_state(fork)
        for _ in range(20):
            fork.iterate()
            writer.write_iteration_state(fork)
    with jps.Hdf5TrajectoryLoader(path) as loader:
        frames = loader.load_region_trajectory(0)["frame"]["data"]["frame"]
        assert sorted(set(frames.tolist())) == [2, 3, 4]
        targets = loader.load_travel_time_target_ids()
        assert targets == [target.id for target in fork.targets()]


# Custom models --------------------------------------------------------------


class _Walk(jps.CustomOperationalModel):
    """Walks along the route. What else it does in a step, `action` says."""

    def __init__(self, action=lambda model, state: None):
        self.action = action

    def compute_next_state(self, state, step):
        self.action(self, state)
        x, y = step.route_orientation
        return copy.copy(state), (0.01 * x, 0.01 * y)


@dataclass
class _State:
    log: list = field(default_factory=list)
    goal: object = None


def test_attributes_of_model_and_states_are_not_shared(u_stair_geometry):
    counts = []

    def action(model, state):
        model.calls += 1
        state.log.append(model.calls)
        counts.append(model.calls)

    model = _Walk(action)
    model.calls = 0
    shared = []
    sim = _World(u_stair_geometry, model, lambda: _State(shared)).sim
    sim.iterate()
    agents = sim.agent_count()
    fork = sim.fork()
    fork.iterate(3)
    assert counts[-1] == 4 * agents
    assert model.calls == agents
    assert len(shared) == agents
    # What the states had in common they still have.
    logs = [agent.state.log for agent in fork.agents()]
    assert all(log is logs[0] for log in logs)
    assert len(logs[0]) == 4 * agents
    fork.agent("agent 0").state.goal = "fork"
    assert sim.agent("agent 0").state.goal is None


def test_references_to_the_simulation_lead_to_the_fork(u_stair_geometry):
    seen = []

    def action(model, state):
        assert model.sim.target("near") == model.near
        seen.append((model.sim, model.sim.iteration_count()))

    model = _Walk(action)
    sim = _World(u_stair_geometry, model, _State).sim
    ground = sim.geometry.region(0)
    model.sim, model.near = sim, sim.target("near")
    model.by_target = {model.near: ground}
    sim.agent("agent 0").state.goal = ground.at(3, 3)
    fork = sim.fork()
    fork.iterate()
    assert all(entry == (fork, 0) for entry in seen)
    seen.clear()
    sim.iterate()
    assert all(entry == (sim, 0) for entry in seen)
    # Nothing can change it, so it is the same.
    goal = fork.agent("agent 0").state.goal
    assert goal.region == ground
    assert goal is sim.agent("agent 0").state.goal


def test_a_model_that_cannot_be_copied(u_stair_geometry):
    model = _Walk()
    model.lock = threading.Lock()
    sim = _World(u_stair_geometry, model, _State).sim
    with pytest.raises(
        jps.SimulationError,
        match=r"^fork\(\) copies .* failed: TypeError: cannot pickle "
        r".*lock.* object\. A class can define __deepcopy__\(\)",
    ) as raised:
        sim.fork()
    assert isinstance(raised.value.__cause__, TypeError)
    sim.iterate()
    assert sim.iteration_count() == 1


def test_a_class_can_say_how_it_is_copied(u_stair_geometry):
    class Shared(_Walk):
        def __deepcopy__(self, memo):
            return self

    models = []
    model = Shared(lambda model, state: models.append(model))
    sim = _World(u_stair_geometry, model, _State).sim
    sim.fork().iterate()
    assert all(used is model for used in models)


def test_nothing_changes_while_the_model_is_copied(u_stair_geometry):
    errors = []

    class Meddling(_Walk):
        def __deepcopy__(self, memo):
            for change in (sim.iterate, sim.fork, sim.close):
                with pytest.raises(jps.SimulationError) as raised:
                    change()
                errors.append(str(raised.value))
            assert sim.agent_count() == 5
            return _Walk()

    sim = _World(u_stair_geometry, Meddling(), _State).sim
    sim.fork().iterate()
    assert errors == [
        f"{change} is not allowed while fork is running"
        for change in ("iterate", "fork", "close")
    ]


@pytest.mark.parametrize("from_thread", [False, True])
def test_fork_is_rejected_while_iterating(u_stair_geometry, from_thread):
    errors = []

    def fork():
        try:
            sim.fork()
        except jps.SimulationError as error:
            errors.append(str(error))

    def action(model, state):
        if from_thread:
            thread = threading.Thread(target=fork)
            thread.start()
            thread.join()
        else:
            fork()

    sim = _World(u_stair_geometry, _Walk(action), _State).sim
    sim.iterate()
    assert (
        errors
        == ["fork is not allowed while iterate is running"] * sim.agent_count()
    )


def test_a_closed_simulation_cannot_be_forked(world):
    world.sim.close()
    with pytest.raises(
        jps.SimulationError, match="^fork is not allowed in state Closed$"
    ):
        world.sim.fork()


# Copies by other means ------------------------------------------------------


@pytest.mark.parametrize("copied", [copy.deepcopy, pickle.dumps])
def test_other_ways_to_copy_point_to_fork(world, copied):
    with pytest.raises(TypeError, match=r"Simulation\.fork\(\)"):
        copied(world.sim)


STATES = [
    jps.AnticipationVelocityModelState,
    jps.CollisionFreeSpeedModelState,
    jps.CollisionFreeSpeedModelTordeux2016State,
    jps.GeneralizedCentrifugalForceModelState,
    jps.MotivationCollisionFreeSpeedModelState,
    jps.SocialForceModelState,
    jps.WarpDriverModelState,
]


@pytest.mark.parametrize("state_type", STATES, ids=lambda t: t.__name__)
def test_built_in_states_can_be_copied(state_type):
    state = state_type(desired_speed=0.7)
    copied = copy.deepcopy(state)
    assert type(copied) is state_type
    assert copied.desired_speed == 0.7
    copied.desired_speed = 0.9
    assert state.desired_speed == 0.7


def test_copies_of_derived_classes_keep_their_attributes():
    class State(jps.SocialForceModelState):
        def __init__(self, label):
            super().__init__(mass=60.0)
            self.label = label

    class Model(jps.WarpDriverModel):
        def __init__(self, label):
            super().__init__(rng_seed=1)
            self.label = label

    for original in (State(["a"]), Model(["a"])):
        copied = copy.deepcopy(original)
        assert type(copied) is type(original)
        assert copied.label == ["a"]
        assert copied.label is not original.label
    assert copy.deepcopy(State([])).mass == 60.0
