# SPDX-License-Identifier: LGPL-3.0-or-later
"""Threads, those of the simulator and those of Python.

Threads of the simulator must not change what a simulation does. Threads of
Python that use the same simulation take turns: none of them gets an error it
would not get alone, and none waits forever.
"""

import gc
import multiprocessing
import os
import signal
import subprocess
import sys
import threading
import time
import warnings
import weakref
from collections import Counter

import jupedsim as jps
import pytest
import shapely

leave_all_to_workers = jps.pyjupedsim._leave_all_to_workers

MODELS = {
    jps.CollisionFreeSpeedModelTordeux2016: jps.CollisionFreeSpeedModelTordeux2016State,
    jps.CollisionFreeSpeedModel: jps.CollisionFreeSpeedModelState,
    jps.MotivationCollisionFreeSpeedModel: jps.MotivationCollisionFreeSpeedModelState,
    jps.AnticipationVelocityModel: jps.AnticipationVelocityModelState,
    jps.SocialForceModel: jps.SocialForceModelState,
    jps.GeneralizedCentrifugalForceModel: jps.GeneralizedCentrifugalForceModelState,
    jps.WarpDriverModel: jps.WarpDriverModelState,
}
ALL_MODELS = pytest.mark.parametrize(
    "model", MODELS, ids=lambda model: model.__name__
)


class Walkers(jps.CustomOperationalModel):
    """Walks to the right, after ``during_step``."""

    def __init__(self, during_step=lambda step: None):
        super().__init__()
        self.during_step = during_step

    def compute_next_state(self, state, step):
        self.during_step(step)
        return dict(state), (0.001, 0.0)


class Crowd:
    """Agents that walk to an exit, past a pillar."""

    def __init__(self, model, state=None, *, agents=144, **kwargs):
        side = 15.0
        builder = jps.GeometryBuilder()
        pillar = shapely.box(7, 7.15, 7.6, 7.75)
        hall = shapely.box(0, 0, side, side) - pillar
        self.room = builder.add_region(polygon=hall, height=0.0)
        self.sim = jps.Simulation(
            model=model, geometry=builder.build(), **kwargs
        )
        self.exit = self.sim.add_target(
            jps.Exit([(shapely.box(side - 1, 5, side, 10), self.room)])
        )
        self.route = self.sim.add_route(
            [jps.FixedTransition(jps.AGENT_LOCATION, self.exit)]
        )
        self.agents = [
            self.sim.add_agent(
                self.room.at(1.0 + 1.15 * (k // 12), 1.0 + 1.15 * (k % 12)),
                route=self.route,
                state=state and state(),
            )
            for k in range(agents)
        ]

    def positions(self):
        """Without the ids, which are unique in the process."""
        _, xyz, _ = self.sim.agent_locations()
        return xyz.tolist()

    def states(self):
        return [
            [
                getattr(agent.state, name)
                for name in dir(agent.state)
                if not name.startswith("_")
            ]
            for agent in self.sim.agents()
        ]


@pytest.fixture
def frequent_thread_switches():
    interval = sys.getswitchinterval()
    sys.setswitchinterval(1e-5)
    yield
    sys.setswitchinterval(interval)


@pytest.fixture
def all_to_workers():
    """Workers do all they can do, if there are any. Without this, it depends on
    the machine and what else it does whether they get to do anything."""
    leave_all_to_workers(True)
    yield
    leave_all_to_workers(False)


@pytest.fixture(params=["divided as usual", "all to workers"])
def division(request):
    """Runs the test for both ways to divide the work."""
    if request.param == "all to workers":
        request.getfixturevalue("all_to_workers")


@pytest.fixture
def warning_callback():
    """Sets the callback, only for the test."""
    yield jps.set_warning_callback
    jps.set_warning_callback(None)


def run_in_thread(function, *args):
    """Starts the thread. It cannot keep the tests from ending."""
    thread = threading.Thread(target=function, args=args, daemon=True)
    thread.start()
    return thread


def finish(*threads):
    for thread in threads:
        thread.join(timeout=60)
        assert not thread.is_alive()


# Threads of the simulator


def test_the_worker_count_can_be_read():
    assert Crowd(jps.SocialForceModel(), agents=0).sim.worker_count == 0
    sim = Crowd(jps.SocialForceModel(), agents=0, worker_count=3).sim
    assert sim.worker_count == 3
    with pytest.raises(AttributeError):
        sim.worker_count = 4
    sim.close()
    with pytest.raises(jps.SimulationError, match="state Closed"):
        sim.worker_count


@pytest.mark.usefixtures("all_to_workers")
def test_workers_can_be_made_to_do_all_work(tmp_path):
    """What the other tests that ask for it rely on."""
    crowd = Crowd(jps.CollisionFreeSpeedModel(), agents=3, worker_count=2)
    trace = tmp_path / "trace"
    jps.enable_tracing()
    crowd.sim.iterate()
    jps.dump_traces(str(trace))
    content = trace.read_bytes()
    # If one of them wakes up late, the other one does the work of both.
    assert b"jupedsim-worker-" in content
    for step in (b"Route Agents", b"Step Agents"):
        # One event for each worker and none for this thread.
        assert content.count(step) == 2


@pytest.mark.usefixtures("division")
def test_a_fork_has_as_many_workers():
    crowd = Crowd(jps.SocialForceModel(), worker_count=3)
    fork = crowd.sim.fork()
    assert fork.worker_count == 3
    fork.iterate(10)
    crowd.sim.iterate(10)
    expected = crowd.sim.agent_locations()[1].tolist()
    assert fork.agent_locations()[1].tolist() == expected


@pytest.mark.usefixtures("division")
def test_forks_go_on_with_workers_as_one_would_without():
    """The forks and the original go on at the same time, with the same
    workers."""

    def begin(worker_count):
        crowd = Crowd(
            jps.AnticipationVelocityModel(), dt=0.05, worker_count=worker_count
        )
        crowd.sim.iterate(20)
        return crowd.sim

    def go_on(sim, speed):
        region = sim.geometry.region(0)
        (target,) = sim.targets()
        # Every fork has to solve a floor field of its own.
        values = sim.default_speed_fields()[region].values * speed
        values[: len(values) // 2] *= speed
        sim.set_custom_speed_field(target, region, values)
        seen = []
        for _ in range(40):
            sim.iterate()
            reached = [(r.time, r.location.xy) for r in sim.reached_targets()]
            seen.append((sim.agent_locations()[1].tolist(), reached))
        return seen

    speeds = [1.0, 0.9, 0.7, 0.5]
    alone = {speed: go_on(begin(0), speed) for speed in speeds}
    assert alone[1.0] != alone[0.5]

    together = {}

    def walk(sim, speed):
        together[speed] = go_on(sim, speed)

    sim = begin(3)
    sims = [sim, *(sim.fork() for _ in speeds[1:])]
    finish(*(run_in_thread(walk, *each) for each in zip(sims, speeds)))
    assert together == alone


@pytest.mark.parametrize(
    "worker_count, error, message",
    [
        (-1, TypeError, "expected a non-negative integer, got -1"),
        (1.5, TypeError, "expected a non-negative integer, got 1.5"),
        (None, TypeError, "expected a non-negative integer, got None"),
        (1025, ValueError, "worker_count must be at most 1024, got 1025."),
    ],
)
def test_worker_counts_are_checked(worker_count, error, message):
    with pytest.raises(error, match=message):
        Crowd(jps.SocialForceModel(), worker_count=worker_count)


@ALL_MODELS
@pytest.mark.usefixtures("division")
def test_results_do_not_depend_on_the_worker_count(model):
    def walk(worker_count):
        crowd = Crowd(model(), MODELS[model], worker_count=worker_count)
        reached = []
        for _ in range(8):
            crowd.sim.iterate(10)
            reached += [
                (r.time, r.location.xy) for r in crowd.sim.reached_targets()
            ]
        return crowd.positions(), crowd.states(), reached

    alone = walk(0)
    for worker_count in (1, 4, 8):
        assert walk(worker_count) == alone


def run_program(code):
    """Runs a program that can use what is in here. What it prints."""
    result = subprocess.run(
        [sys.executable, "-c", f"from test_threads import *\n{code}"],
        env=os.environ
        | {
            "PYTHONPATH": os.pathsep.join(
                [os.path.dirname(__file__), *filter(None, sys.path)]
            )
        },
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, result.stderr
    return result.stdout


def test_python_models_are_only_called_on_the_thread_of_iterate():
    """In a program of its own: a model that workers call can wait for the GIL
    forever."""
    code = """
def walk(worker_count):
    calls = []

    def during_step(step):
        time.sleep(1e-4)
        neighbors = step.other_agents_in_range(2.0)
        calls.append((threading.get_ident(), len(neighbors)))

    crowd = Crowd(Walkers(during_step), dict, worker_count=worker_count)
    for sim in (crowd.sim, crowd.sim.fork()):
        sim.iterate(3)
    assert {thread for thread, _ in calls} == {threading.get_ident()}
    return crowd.positions(), [count for _, count in calls]

assert walk(4) == walk(0)
print("same")
"""
    assert run_program(code) == "same\n"
    assert run_program("leave_all_to_workers(True)\n" + code) == "same\n"


@pytest.mark.skipif(
    sys.platform == "win32", reason="files have no size limit there"
)
def test_workers_do_not_report_that_a_trace_cannot_be_written():
    """They would wait for the GIL, which the thread that waits for them has if
    the model is written in Python. In a program of its own, which can be ended."""
    code = """
import resource

leave_all_to_workers(True)
crowd = Crowd(Walkers(), dict, agents=3, worker_count=2)
reports = []
jps.set_error_callback(
    lambda message: reports.append((threading.get_ident(), message))
)
_, hard_limit = resource.getrlimit(resource.RLIMIT_FSIZE)
resource.setrlimit(resource.RLIMIT_FSIZE, (4096, hard_limit))
for k in range(80):
    jps.enable_tracing()
    # So that writing fails at another point of the iteration each time.
    for _ in range(k):
        jps.start_trace_event("x")
        jps.end_trace_event()
    for _ in range(20):
        crowd.sim.iterate()
    jps.disable_tracing()
    ((thread, message),) = reports
    assert thread == threading.get_ident()
    assert message.startswith("Failed to write Perfetto trace to: ")
    reports.clear()
print("reported")
"""
    assert run_program(code) == "reported\n"


def log_once_per_agent_and_step(crowd):
    """Every agent logs a message of its own in every step."""
    for k, agent in enumerate(crowd.agents):
        agent.state.reaction_time = (k + 1) * 1e-40


@pytest.mark.usefixtures("division")
def test_messages_do_not_depend_on_the_worker_count(warning_callback):
    def walk(worker_count):
        messages = []
        crowd = Crowd(jps.SocialForceModel(), worker_count=worker_count)
        log_once_per_agent_and_step(crowd)
        warning_callback(
            lambda message: messages.append((threading.get_ident(), message))
        )
        crowd.sim.iterate(5)
        warning_callback(None)
        assert {thread for thread, _ in messages} == {threading.get_ident()}
        return [message for _, message in messages]

    alone = walk(0)
    assert len(alone) == 5 * 144
    assert len(set(alone)) == 144
    assert walk(4) == alone


@pytest.mark.usefixtures("division")
def test_errors_do_not_depend_on_the_worker_count(warning_callback):
    def fail(worker_count):
        messages = []
        crowd = Crowd(jps.SocialForceModel(), worker_count=worker_count)
        log_once_per_agent_and_step(crowd)
        before = crowd.positions()
        warning_callback(messages.append)
        # The second one fails for another reason than the first.
        for k in (77, 78, 140):
            crowd.agents[k].state.velocity = (1e3 * k, 0.0)
        with pytest.raises(jps.SimulationError) as error:
            crowd.sim.iterate()
        assert crowd.positions() == before
        return str(error.value), messages

    alone = fail(0)
    assert len(alone[1]) == 78
    for _ in range(5):
        assert fail(4) == alone


@pytest.mark.usefixtures("division")
def test_an_exception_of_a_callback_does_not_depend_on_the_worker_count(
    warning_callback,
):
    def fail(worker_count):
        messages = []

        def callback(message):
            messages.append(message)
            if len(messages) == 100:
                raise ZeroDivisionError(message)

        crowd = Crowd(jps.SocialForceModel(), worker_count=worker_count)
        log_once_per_agent_and_step(crowd)
        warning_callback(callback)
        with pytest.raises(ZeroDivisionError) as error:
            crowd.sim.iterate()
        return str(error.value), messages

    assert fail(4) == fail(0)


# Threads of Python


def test_other_threads_run_during_an_iteration():
    crowd = Crowd(jps.WarpDriverModel(num_samples=2000))
    duration = []

    def iterate():
        begin = time.perf_counter()
        # The native method: no Python code in between that lets others run.
        crowd.sim._obj.iterate()
        duration.append(time.perf_counter() - begin)

    longest_break, last = 0.0, time.perf_counter()
    thread = run_in_thread(iterate)
    while not duration:
        now = time.perf_counter()
        longest_break, last = max(longest_break, now - last), now
    finish(thread)
    assert longest_break < duration[0] / 2


def test_a_busy_thread_takes_no_more_than_its_share():
    """Getting the GIL back from it takes the switch interval. That must not
    happen after each iteration."""
    crowd = Crowd(jps.CollisionFreeSpeedModel(), agents=20)
    done = threading.Event()

    def keep_busy():
        while not done.is_set():
            pass

    interval = sys.getswitchinterval()
    sys.setswitchinterval(0.05)
    try:
        thread = run_in_thread(keep_busy)
        begin = time.perf_counter()
        for _ in range(300):
            crowd.sim.iterate()
        duration = time.perf_counter() - begin
    finally:
        sys.setswitchinterval(interval)
        done.set()
    finish(thread)
    assert duration < 300 * 0.05 / 2


@ALL_MODELS
@pytest.mark.usefixtures("division")
def test_simulations_in_threads_do_the_same_as_one_by_one(model):
    def walk(worker_count, results):
        crowd = Crowd(model(), MODELS[model], worker_count=worker_count)
        crowd.sim.iterate(30)
        results.append((crowd.positions(), crowd.states()))

    results = []
    walk(0, results)
    threads = [run_in_thread(walk, n, results) for n in (0, 0, 2, 2, 3)]
    finish(*threads)
    assert len(results) == 6
    assert all(result == results[0] for result in results)


@pytest.mark.usefixtures("frequent_thread_switches", "all_to_workers")
@pytest.mark.parametrize("worker_count", [0, 2])
def test_threads_wait_for_an_iteration_to_end(worker_count):
    """Whatever they do: without callbacks, there are no errors."""
    # Nobody gets far enough to leave.
    crowd = Crowd(
        jps.CollisionFreeSpeedModel(), worker_count=worker_count, dt=1e-5
    )
    sim, room = crowd.sim, crowd.room
    agent = crowd.agents[0]
    unexpected = []
    calls = [
        sim.iterate,
        sim.iterate,
        lambda: sim.iterate(3),
        sim.agent_locations,
        sim.reached_targets,
        lambda: [a.state.radius for a in sim.agents()],
        lambda: setattr(agent.state, "time_gap", 1.0),
        lambda: agent.reroute(route=crowd.route),
        lambda: sim.travel_time(crowd.exit, room.at(1, 1)),
        lambda: sim.travel_times(crowd.exit),
        lambda: sim.agents_in_range(room.at(5, 5), 3.0),
        lambda: sim.set_default_speed_field(
            room, sim.default_speed_fields()[room].values
        ),
        lambda: sim.add_target(jps.Waypoint([(shapely.box(1, 1, 2, 2), room)])),
        lambda: sim.timer.elapsed_time_us("Total Iteration"),
        lambda: sim.fork().iterate(),
    ]
    rounds = [0] * len(calls)
    end = time.monotonic() + 3

    def repeat(index, call):
        try:
            while time.monotonic() < end:
                call()
                rounds[index] += 1
        except BaseException as e:
            unexpected.append((index, e))

    finish(*(run_in_thread(repeat, *c) for c in enumerate(calls)))
    assert unexpected == []
    # Nobody is left out: threads take turns.
    assert min(rounds) > 0, rounds


def test_every_target_reached_is_reported_once():
    """Also if another thread adds agents that are at their target at once."""
    crowd = Crowd(jps.CollisionFreeSpeedModel(), agents=0)
    sim, room = crowd.sim, crowd.room
    end = threading.Event()

    def add():
        for k in range(10**9):
            if end.is_set():
                return
            try:
                sim.add_agent(
                    room.at(14.5, 5.2 + 0.45 * (k % 10)), route=crowd.route
                )
            except jps.SimulationError:
                pass  # There is somebody already.

    interval = sys.getswitchinterval()
    sys.setswitchinterval(1e-6)
    try:
        thread = run_in_thread(add)
        reported, removed = Counter(), Counter()
        while len(removed) < 1000:
            sim.iterate()
            reported.update(record.agent_id for record in sim.reached_targets())
            removed.update(record.agent_id for record in sim.removed_agents())
    finally:
        sys.setswitchinterval(interval)
        end.set()
    finish(thread)
    assert reported and set(reported.values()) == {1}
    assert set(removed.values()) == {1}


def used_by_another_thread(crowd):
    """What becomes of calls that another thread makes while this one waits for
    it."""
    outcomes = []

    def use():
        for call in (
            lambda: crowd.sim.agent_count(),
            lambda: crowd.agents[0].location.xy,
            lambda: len(crowd.sim.agents_in_range(crowd.room.at(1, 1), 0.5)),
            lambda: crowd.sim.iterate(),
            lambda: crowd.sim.fork(),
            lambda: crowd.sim.mark_agent_for_removal(crowd.agents[0]),
            lambda: crowd.sim.close(),
        ):
            try:
                outcomes.append(call())
            except jps.SimulationError as e:
                outcomes.append(str(e))

    finish(run_in_thread(use))
    return outcomes


OUTCOMES_DURING_AN_ITERATION = [
    3,
    (1.0, 1.0),
    1,
    "iterate is not allowed while iterate is running",
    "fork is not allowed while iterate is running",
    "mark_agent_for_removal is not allowed while iterate is running",
    "close is not allowed while iterate is running",
]


def test_a_model_can_wait_for_a_thread_that_uses_the_simulation():
    """Waiting for the end of the iteration would be a deadlock."""
    outcomes = []
    model = Walkers(lambda step: outcomes.append(used_by_another_thread(crowd)))
    crowd = Crowd(model, dict, agents=3)
    crowd.sim.iterate()
    assert outcomes == [OUTCOMES_DURING_AN_ITERATION] * 3


@pytest.mark.usefixtures("all_to_workers")
@pytest.mark.parametrize("worker_count", [0, 2])
def test_a_log_callback_can_wait_for_a_thread_that_uses_the_simulation(
    worker_count, warning_callback
):
    outcomes = []
    crowd = Crowd(jps.SocialForceModel(), agents=3, worker_count=worker_count)
    log_once_per_agent_and_step(crowd)
    warning_callback(
        lambda message: outcomes.append(used_by_another_thread(crowd))
    )
    crowd.sim.iterate()
    assert outcomes == [OUTCOMES_DURING_AN_ITERATION] * 3


def test_callbacks_can_use_the_simulation_of_each_other(warning_callback):
    """Two simulations in two threads, each used from the callback of the other."""
    crowds = [Crowd(jps.SocialForceModel(), agents=20) for _ in range(2)]
    for crowd in crowds:
        log_once_per_agent_and_step(crowd)
    other = {}
    warning_callback(
        lambda message: other[threading.get_ident()].sim.agent_locations()
    )

    def iterate(own, others):
        other[threading.get_ident()] = others
        own.sim.iterate(50)

    finish(
        run_in_thread(iterate, *crowds), run_in_thread(iterate, *crowds[::-1])
    )
    assert [crowd.sim.iteration_count() for crowd in crowds] == [50, 50]


def test_a_fork_lets_other_threads_use_the_simulation():
    """A model written in Python is copied by its own code."""
    outcomes = []

    class Model(Walkers):
        def __deepcopy__(self, memo):
            outcomes.extend(used_by_another_thread(crowd))
            return Model()

    crowd = Crowd(Model(), dict, agents=3)
    crowd.sim.fork().iterate()
    assert outcomes == [
        outcome.replace("iterate is running", "fork is running")
        if isinstance(outcome, str)
        else outcome
        for outcome in OUTCOMES_DURING_AN_ITERATION
    ]


def test_dropped_states_can_use_the_simulation():
    """`__del__` runs wherever the simulator drops the last reference, also
    where it is about to change the agents."""
    outcomes = []

    class State(dict):
        def __del__(self):
            outcomes.append(used_by_another_thread(crowd)[0])

    class Model(Walkers):
        def compute_next_state(self, state, step):
            return State(), (0.001, 0.0)

    crowd = Crowd(Model(), State, agents=3)
    crowd.sim.iterate(4)
    assert len(outcomes) >= 6
    assert set(outcomes) <= {
        3,
        "agent_count is not allowed while iterate is running",
    }


def test_close_lets_go_of_a_python_model_and_its_states():
    """They may refer to the simulation, and use it when they are dropped."""
    outcomes = []

    class State(dict):
        def __del__(self):
            outcomes.append(used_by_another_thread(crowd))

    class Model(Walkers):
        def __del__(self):
            outcomes.append(used_by_another_thread(crowd))

        def compute_next_state(self, state, step):
            return State(state), (0.001, 0.0)

    model = Model()
    crowd = Crowd(model, State, agents=3)
    model.sim = crowd.sim
    for agent in crowd.agents:
        agent.state["sim"] = crowd.sim
    crowd.sim.iterate(2)
    outcomes.clear()
    references = [weakref.ref(crowd.sim), weakref.ref(model)]
    del model, agent
    crowd.sim.close()
    # The model and two generations of states.
    assert outcomes == 7 * [
        [
            f"{operation} is not allowed in state Closed"
            for operation in (
                "agent_count",
                "agent",
                "agents_in_range",
                "iterate",
                "fork",
                "mark_agent_for_removal",
            )
        ]
        + [None]
    ]
    crowd = None
    gc.collect()
    assert [reference() for reference in references] == [None, None]


@pytest.mark.usefixtures("division")
@pytest.mark.parametrize("worker_count", [0, 2])
def test_a_simulation_may_be_dropped_in_a_callback(
    worker_count, warning_callback
):
    crowds = [
        Crowd(jps.SocialForceModel(), worker_count=worker_count)
        for _ in range(2)
    ]
    for crowd in crowds:
        log_once_per_agent_and_step(crowd)
        crowd.sim.iterate()
    del crowd
    sim = crowds[0].sim
    warning_callback(lambda message: crowds.clear())
    sim.iterate()
    assert crowds == []
    del sim


def test_several_threads_can_use_a_geometry_builder():
    builder = jps.GeometryBuilder()
    regions, errors = [], []

    def add(k):
        regions.append(
            builder.add_region(polygon=shapely.box(0, 0, 9, 9), height=3.0 * k)
        )

    def build():
        try:
            builder.build()
        except jps.SimulationError as e:
            errors.append(str(e))

    finish(*(run_in_thread(add, k) for k in range(20)))
    finish(*(run_in_thread(build) for _ in range(8)))
    assert len(regions) == 20
    assert len(errors) == 8
    assert all("in use" not in error for error in errors), errors


def test_ctrl_c_ends_iterate_after_an_iteration():
    crowd = Crowd(jps.CollisionFreeSpeedModel(), worker_count=2)
    undisturbed = Crowd(jps.CollisionFreeSpeedModel())
    timer = threading.Timer(0.2, signal.raise_signal, [signal.SIGINT])
    timer.start()
    with pytest.raises(KeyboardInterrupt):
        crowd.sim.iterate(10**9)
    timer.join()
    count = crowd.sim.iteration_count()
    assert count > 0
    crowd.sim.iterate(5)
    undisturbed.sim.iterate(count + 5)
    assert crowd.positions() == undisturbed.positions()


@pytest.mark.parametrize("worker_count", [0, 2])
def test_the_interpreter_can_end_during_an_iteration(worker_count):
    """With a simulation that still exists, and one that a thread works on."""
    code = f"""
crowds = [
    Crowd(jps.WarpDriverModel(), worker_count={worker_count}) for _ in range(2)
]
for crowd in crowds:
    crowd.sim.iterate(2)
run_in_thread(crowds[0].sim.iterate, 10**9)
time.sleep(0.2)
print("end", flush=True)
"""
    assert run_program(code) == "end\n"


# Copies of the process


needs_fork = pytest.mark.skipif(
    not sys.platform.startswith("linux"),
    reason="only Linux programs fork without starting another program",
)


def in_forked_process(function):
    """The result of ``function`` in a copy of this process."""
    context = multiprocessing.get_context("fork")
    queue = context.SimpleQueue()
    with warnings.catch_warnings():
        # Python warns about forks of processes with threads.
        warnings.simplefilter("ignore", DeprecationWarning)
        process = context.Process(target=lambda: queue.put(function()))
        process.start()
    process.join(timeout=60)
    hangs = process.is_alive()
    process.kill()
    assert not hangs
    assert process.exitcode == 0
    return queue.get()


@needs_fork
def test_a_forked_process_has_workers_of_its_own():
    def walk(crowd):
        crowd.sim.iterate(10)
        return crowd.positions()

    def new_crowd():
        return Crowd(jps.SocialForceModel(), worker_count=3)

    crowd = new_crowd()
    crowd.sim.iterate(10)
    go_on = in_forked_process(lambda: walk(crowd))
    begin = in_forked_process(lambda: walk(new_crowd()))
    assert go_on == walk(crowd)
    assert begin == walk(new_crowd())


@needs_fork
def test_a_fork_does_not_wait_for_threads_it_does_not_have():
    crowd = Crowd(jps.WarpDriverModel(num_samples=200), worker_count=2)
    crowd.sim.iterate()
    end = threading.Event()

    def iterate():
        while not end.is_set():
            crowd.sim._obj.iterate()

    def use():
        try:
            crowd.sim.iterate()
        except jps.SimulationError as e:
            return str(e)

    thread = run_in_thread(iterate)
    time.sleep(0.1)
    outcomes = {in_forked_process(use) for _ in range(5)}
    end.set()
    finish(thread)
    # None if the fork happened between two iterations.
    allowed = {None, "iterate is not allowed while iterate is running"}
    assert outcomes <= allowed
