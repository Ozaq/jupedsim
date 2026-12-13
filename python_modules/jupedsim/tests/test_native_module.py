# SPDX-License-Identifier: LGPL-3.0-or-later
"""The native module itself: its stubs, and that no misuse gets past it.

Whatever is passed in, whoever calls and whenever: the answer is an ordinary
exception, never a crash, a deadlock or an error that says "bug in JuPedSim".
"""

import ast
import gc
import inspect
import sys
import threading
import weakref
from pathlib import Path

import jupedsim as jps
import jupedsim.pyjupedsim as native
import numpy as np
import pytest
import shapely
from mypy import stubtest


def _documented(node, path=()):
    """The docstrings in the stubs, by the path to what they describe."""
    for child in ast.iter_child_nodes(node):
        if not isinstance(child, (ast.ClassDef, ast.FunctionDef)):
            continue
        child_path = (*path, child.name)
        if doc := ast.get_docstring(child):
            yield child_path, doc
        yield from _documented(child, child_path)


def test_stubs_describe_the_module(capsys):
    # All classes have a native layout, which matters to nobody who reads the
    # stubs.
    options = stubtest.parse_options(
        [native.__name__, "--ignore-disjoint-bases"]
    )
    assert stubtest.test_stubs(options) == 0, capsys.readouterr().out


def test_stubs_and_module_have_the_same_docstrings():
    stubs = ast.parse(
        Path(native.__file__)
        .with_name("pyjupedsim.pyi")
        .read_text(encoding="utf-8")
    )
    documented = dict(_documented(stubs))
    assert documented
    for path, doc in documented.items():
        described = native
        for name in path:
            described = getattr(described, name)
        assert inspect.getdoc(described) == doc, ".".join(path)


class _Raising:
    """Raises from all that the bindings may ask an argument for."""

    def __float__(self):
        raise ZeroDivisionError

    __index__ = __len__ = __iter__ = __repr__ = __array__ = __float__

    def __getitem__(self, _index):
        raise ZeroDivisionError


HOSTILE_VALUES = [
    None,
    -1,
    2**31,
    2**64,
    2**2000,
    float("nan"),
    float("inf"),
    "",
    "\ud800",
    b"x",
    (),
    (1.0, 2.0),
    (float("nan"), 1.0, 1.0),
    [None],
    [(0, 0), (1, 0), (1, 1)],
    _Raising(),
    [_Raising()],
    int,
    np.zeros((2, 2)),
    np.zeros((2, 2), dtype=object),
    shapely.Point(0, 0),
    shapely.Polygon(),
    shapely.box(1, 1, 2, 2),
]


class _Model(jps.CustomOperationalModel):
    def __init__(self, during_step=lambda step: None):
        super().__init__()
        self.during_step = during_step

    def compute_next_state(self, state, step):
        self.during_step(step)
        return dict(state), (0.01, 0.0)


def _simulation(model, state):
    builder = jps.GeometryBuilder()
    room = builder.add_region(polygon=shapely.box(0, 0, 10, 10), height=0.0)
    sim = jps.Simulation(model=model, geometry=builder.build())
    exit_ = sim.add_target(jps.Exit([(shapely.box(8, 1, 9, 9), room)]))
    route = sim.add_route([jps.FixedTransition(jps.AGENT_LOCATION, exit_)])
    for x in (1, 2, 3):
        sim.add_agent(room.at(x, 5), route=route, state=state())
    return sim, room, exit_


def _native_objects():
    sim, room, exit_ = _simulation(
        jps.CollisionFreeSpeedModel(), jps.CollisionFreeSpeedModelState
    )
    simulation = sim._obj
    geometry = simulation.get_geometry()
    return [
        simulation,
        simulation.agent(simulation.agent_ids()[0]),
        geometry,
        room,
        room.at(1, 1),
        *sim.travel_times(exit_).values(),
        *sim.default_speed_fields().values(),
        native.SurfaceMeshShortestPathRoutingEngine(geometry),
        native.make_portal_boundary_index(geometry),
        native.CollisionFreeSpeedModel(),
        native.GeometryBuilder(),
    ]


def test_hostile_arguments_raise_ordinary_exceptions():
    # Nothing can be tested after the one, and the other is for the process.
    skipped = {"close", "set_tracing"}
    for described in _native_objects():
        for name in dir(described):
            if name.startswith("__") or name in skipped:
                continue
            method = getattr(described, name)
            if not callable(method):
                continue
            for value in HOSTILE_VALUES:
                for arguments in ((value,), (0, value), (value, 0.0)):
                    try:
                        method(*arguments)
                    except native.JupedsimInternalError as e:
                        pytest.fail(f"{name}: {e}")
                    except Exception:
                        pass


@pytest.mark.parametrize(
    "class_",
    [
        c
        for c in vars(native).values()
        if isinstance(c, type)
        and not issubclass(c, Exception)
        and len(inspect.signature(c).parameters) > 0
        # A route without targets is an internal error: Route checks before.
        and not c.__name__.endswith("TransitionDescription")
    ],
    ids=lambda c: c.__name__,
)
def test_hostile_constructor_arguments_raise_ordinary_exceptions(class_):
    for parameter in inspect.signature(class_).parameters:
        for value in HOSTILE_VALUES:
            try:
                created = class_(**{parameter: value})
                setattr(created, parameter, value)
            except native.JupedsimInternalError as e:
                pytest.fail(f"{parameter}: {e}")
            except Exception:
                pass


def test_everything_kept_from_a_step_is_safe_to_use_afterwards():
    kept = []

    def keep(step):
        mapped = step.with_neighbor_state_mapping(lambda state: state)
        kept.extend([step, mapped])
        for view in (step, mapped):
            kept.extend(view.other_agents_in_range(5.0))
            kept.extend(view.walls_in_range(20.0))

    sim, _, _ = _simulation(_Model(keep), dict)
    sim.iterate()
    neighbors = [k for k in kept if isinstance(k, jps.NeighborView)]
    assert neighbors

    def use_all():
        for view in kept:
            for name in dir(view):
                if name.startswith("_"):
                    continue
                try:
                    value = getattr(view, name)
                    if callable(value):
                        value(1.0)
                except (jps.SimulationError, TypeError):
                    pass
        for neighbor in neighbors:
            with pytest.raises(jps.SimulationError, match="only valid during"):
                neighbor.state

    use_all()
    sim.close()
    del sim
    gc.collect()
    use_all()


def test_a_step_is_over_for_other_threads_too():
    errors = []

    def use_in_thread(step):
        def use():
            while True:
                try:
                    step.other_agents_in_range(5.0)
                except jps.SimulationError as e:
                    errors.append(str(e))
                    return

        threads.append(threading.Thread(target=use))
        threads[-1].start()

    threads = []
    sim, _, _ = _simulation(_Model(use_in_thread), dict)
    sim.iterate()
    for thread in threads:
        thread.join(timeout=30)
        assert not thread.is_alive()
    assert len(errors) == 3
    assert all("only valid during" in error for error in errors)


@pytest.fixture
def frequent_thread_switches():
    interval = sys.getswitchinterval()
    sys.setswitchinterval(1e-5)
    yield
    sys.setswitchinterval(interval)


@pytest.mark.usefixtures("frequent_thread_switches")
def test_threads_can_share_a_simulation():
    """Two that change it at once: one of them gets an exception."""
    sim, room, exit_ = _simulation(_Model(), dict)
    unexpected = []

    def call(method, *arguments):
        for _ in range(200):
            try:
                method(*arguments)
            except jps.SimulationError as e:
                if "is not allowed while" not in str(e):
                    unexpected.append(e)
            except BaseException as e:
                unexpected.append(e)

    calls = [
        (sim.iterate,),
        (sim.iterate,),
        (sim.agent_locations,),
        (lambda: [agent.state for agent in sim.agents()],),
        (sim.travel_time, exit_, room.at(1, 1)),
    ]
    threads = [threading.Thread(target=call, args=c) for c in calls]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=60)
        assert not thread.is_alive()
    assert unexpected == []


def test_a_simulation_is_freed_with_its_last_reference():
    model = _Model()
    # The room and the exit would keep it alive.
    sim = _simulation(model, dict)[0]
    sim.iterate()
    alive = weakref.ref(model)
    del model, sim
    assert alive() is None


@pytest.mark.parametrize(
    "base", [native.SocialForceModel, native.GeometryBuilder]
)
def test_forgotten_super_init_is_a_type_error(base):
    class Derived(base):
        def __init__(self):
            pass

    derived = Derived()
    with pytest.raises(TypeError, match="must be called when overriding"):
        if base is native.GeometryBuilder:
            derived.build()
        else:
            _simulation(derived, native.SocialForceModelState)


def _simulation_with_region():
    builder = jps.GeometryBuilder()
    region = builder.add_region(
        boundary=[(0, 0), (10, 0), (10, 10), (0, 10)], height=0.0
    )
    model = jps.CollisionFreeSpeedModel()
    return jps.Simulation(model=model, geometry=builder.build()), region


@pytest.mark.parametrize("huge", [1e301, -1e301, 1.7e308])
def test_huge_coordinates_of_a_target_are_an_error(huge):
    """CGAL crashes if the difference of two coordinates overflows."""
    simulation, region = _simulation_with_region()
    area = [(huge, 0), (1, 0), (1, 1)]
    with pytest.raises(jps.InvalidValueError, match="1e300"):
        simulation.add_target(jps.Exit([(area, region)]))


def test_the_largest_coordinates_of_a_target_work():
    simulation, region = _simulation_with_region()
    m = 1e300
    area = [(-m, -m), (m, -m), (m, m), (-m, m)]
    simulation.add_target(jps.Exit([(area, region)]))
