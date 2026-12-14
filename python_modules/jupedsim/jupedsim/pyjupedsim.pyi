# SPDX-License-Identifier: LGPL-3.0-or-later
"""The native module, see python_bindings_jupedsim.

Type checkers, editors and the API documentation know it only from here, so every
class, function and docstring of the bindings has to be repeated. The test of the
stubs compares both.
"""

from __future__ import annotations

import collections.abc
import typing

import numpy
import numpy.typing
import shapely

__all__: list = [
    "AgentStep",
    "AgentView",
    "AnticipationVelocityModel",
    "AnticipationVelocityModelState",
    "BoundaryIndex",
    "BuildInfo",
    "CollisionFreeSpeedModel",
    "CollisionFreeSpeedModelState",
    "CollisionFreeSpeedModelTordeux2016",
    "CollisionFreeSpeedModelTordeux2016State",
    "FloorfieldOptions",
    "GeneralizedCentrifugalForceModel",
    "GeneralizedCentrifugalForceModelState",
    "Geometry",
    "GeometryBuilder",
    "InvalidTypeError",
    "InvalidValueError",
    "JupedsimInternalError",
    "Location",
    "MotivationCollisionFreeSpeedModel",
    "MotivationCollisionFreeSpeedModelState",
    "NeighborView",
    "NotFoundError",
    "OperationalModel",
    "Polygon2D",
    "Region",
    "SimulationError",
    "SocialForceModel",
    "SocialForceModelState",
    "SpeedGrid",
    "SurfaceMeshShortestPathRoutingEngine",
    "TravelTimeGrid",
    "WallView",
    "WarpDriverModel",
    "WarpDriverModelState",
    "disable_tracing",
    "dump_traces",
    "enable_tracing",
    "end_trace_event",
    "get_build_info",
    "is_tracing_enabled",
    "make_naive_boundary_index",
    "make_portal_boundary_index",
    "set_debug_callback",
    "set_error_callback",
    "set_info_callback",
    "set_warning_callback",
    "start_trace_event",
]

class SimulationError(Exception):
    """
    Raised for simulation errors, e.g. when accessing an agent handle whose
    agent no longer exists or when calling mutating simulation methods from a
    custom-model callback.
    """

class NotFoundError(SimulationError, KeyError):
    """
    Raised when an id refers to nothing, e.g. an unknown region or agent id.
    It is both a :class:`SimulationError` and a :class:`KeyError`.
    """
    def __str__(self):
        """
        Return str(self).
        """

class InvalidValueError(SimulationError, ValueError):
    """
    Raised when a value is not allowed, e.g. an invalid polygon or a model
    parameter out of range. It is both a :class:`SimulationError` and a
    :class:`ValueError`.
    """

class InvalidTypeError(SimulationError, TypeError):
    """
    Raised when an object has the wrong type, e.g. a state that belongs to
    another model. It is both a :class:`SimulationError` and a
    :class:`TypeError`.
    """

class JupedsimInternalError(RuntimeError):
    """
    Raised when a check fails that should never fail. This is a bug in
    JuPedSim, please report it.
    """

class BuildInfo:
    """
    Build information about this jupedsim module.

    Printable, see :func:`get_build_info`.
    """
    def __init__(self) -> None: ...
    def __repr__(self) -> str: ...
    @property
    def compiler(self) -> str:
        """
        Compiler the native code was compiled with.
        """
    @property
    def compiler_version(self) -> str:
        """
        Version of the compiler the native code was compiled with.
        """
    @property
    def git_branch(self) -> str:
        """
        Git branch this module was built from.
        """
    @property
    def git_commit_date(self) -> str:
        """
        Date of the commit this module was built from.
        """
    @property
    def git_commit_hash(self) -> str:
        """
        SHA1 commit hash this module was built from.
        """
    @property
    def library_version(self) -> str:
        """
        Version of the jupedsim library, e.g. ``2.0.0``.
        """

class _CustomModelState:
    def __new__(cls, model: typing.Any, /) -> typing.Self: ...
    @property
    def model(self) -> typing.Any: ...

class OperationalModel:
    """
    Base of all built-in operational models.

    Every operational model is passed to a :class:`~jupedsim.Simulation` as a
    configured instance carrying its model-level parameters, e.g.
    :class:`~jupedsim.SocialForceModel`,
    :class:`~jupedsim.CollisionFreeSpeedModelTordeux2016` or
    :class:`~jupedsim.WarpDriverModel`. Custom Python models are passed as
    instances of a :class:`~jupedsim.CustomOperationalModel` subclass.
    """
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    def compute_next_state(
        self,
        state: GeneralizedCentrifugalForceModelState
        | CollisionFreeSpeedModelTordeux2016State
        | CollisionFreeSpeedModelState
        | MotivationCollisionFreeSpeedModelState
        | AnticipationVelocityModelState
        | SocialForceModelState
        | WarpDriverModelState
        | _CustomModelState,
        step: typing.Any,
    ) -> tuple[
        GeneralizedCentrifugalForceModelState
        | CollisionFreeSpeedModelTordeux2016State
        | CollisionFreeSpeedModelState
        | MotivationCollisionFreeSpeedModelState
        | AnticipationVelocityModelState
        | SocialForceModelState
        | WarpDriverModelState
        | _CustomModelState,
        tuple[float, float],
    ]:
        """
        Run this model for one step.

        Lets a custom model delegate to a built-in one. The agent's stored
        state is not touched.

        Args:
            state: Model state of this model's type to advance.
            step: The :class:`~jupedsim.AgentStep` the custom model was
                called with, optionally mapped with
                :meth:`~jupedsim.AgentStep.with_neighbor_state_mapping`.

        Returns:
            A pair ``(next_state, movement)``; ``movement`` is the offset
            ``(dx, dy)`` the agent wants to move by.

        Raises:
            SimulationError: If ``state`` is not of this model's type,
                ``step`` is not an :class:`~jupedsim.AgentStep`, a
                neighbor carries a state this model cannot read, or
                ``state`` draws random numbers and was never passed
                through :meth:`seed_state`.
        """
    def seed_state(
        self,
        state: GeneralizedCentrifugalForceModelState
        | CollisionFreeSpeedModelTordeux2016State
        | CollisionFreeSpeedModelState
        | MotivationCollisionFreeSpeedModelState
        | AnticipationVelocityModelState
        | SocialForceModelState
        | WarpDriverModelState
        | _CustomModelState,
    ) -> (
        GeneralizedCentrifugalForceModelState
        | CollisionFreeSpeedModelTordeux2016State
        | CollisionFreeSpeedModelState
        | MotivationCollisionFreeSpeedModelState
        | AnticipationVelocityModelState
        | SocialForceModelState
        | WarpDriverModelState
        | _CustomModelState
    ):
        """
        Give a new agent's state its random number stream.

        Lets a custom model delegating to a built-in one seed the states
        it delegates, from
        :meth:`~jupedsim.CustomOperationalModel.seed_agent_state`. Every
        call hands out the next stream of the sequence the model's seed
        starts, so call it exactly once per agent, in the order the
        agents are added. Models that draw no random numbers return the
        state unchanged.

        Args:
            state: Model state of this model's type to seed.

        Returns:
            A seeded copy of ``state``.

        Raises:
            SimulationError: If ``state`` is not of this model's type.
        """

class _PythonModel(OperationalModel):
    def __new__(cls, model: typing.Any) -> typing.Self: ...

class GeneralizedCentrifugalForceModel(OperationalModel):
    """
    Generalized Centrifugal Force Model.

    See the scientific publication for more details about this model:
    https://arxiv.org/abs/1008.4297

    The model-level repulsion parameters are carried by the model instance, which
    is passed to the simulation:

    .. code:: python

        sim = jupedsim.Simulation(
            model=jupedsim.GeneralizedCentrifugalForceModel(),
            geometry=...,
        )
        sim.add_agent(
            region.at(1.0, 1.0),
            route=route,
            state=jupedsim.GeneralizedCentrifugalForceModelState(desired_speed=1.0),
        )

    .. warning::

        The model instance is consumed by the ``Simulation`` constructor and must
        not be reused afterwards.

    Args:
        strength_neighbor_repulsion: Strength of the repulsion from neighbors.
        strength_wall_repulsion: Strength of the repulsion from geometry
            boundaries.
        max_neighbor_interaction_distance: Cut-off radius for the ped-ped
            repulsion [m] (r_c in FIG. 7 of the publication).
        max_geometry_interaction_distance: Cut-off radius for the ped-wall
            repulsion [m] (r_c in FIG. 7).
        max_neighbor_interpolation_distance: Distance below which the ped-ped
            repulsive force is interpolated [m] (r_eps in FIG. 7).
        max_geometry_interpolation_distance: Distance below which the ped-wall
            repulsive force is interpolated [m] (r_eps in FIG. 7).
        max_neighbor_repulsion_force: Maximum ped-ped repulsion force on contact
            of the ellipses (f_m in FIG. 7).
        max_geometry_repulsion_force: Maximum ped-wall repulsion force on contact
            of the ellipses (f_m in FIG. 7).
    """
    def __init__(
        self,
        *,
        strength_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.3,
        strength_wall_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.2,
        max_neighbor_interaction_distance: typing.SupportsFloat
        | typing.SupportsIndex = 2.0,
        max_geometry_interaction_distance: typing.SupportsFloat
        | typing.SupportsIndex = 2.0,
        max_neighbor_interpolation_distance: typing.SupportsFloat
        | typing.SupportsIndex = 0.1,
        max_geometry_interpolation_distance: typing.SupportsFloat
        | typing.SupportsIndex = 0.1,
        max_neighbor_repulsion_force: typing.SupportsFloat
        | typing.SupportsIndex = 9.0,
        max_geometry_repulsion_force: typing.SupportsFloat
        | typing.SupportsIndex = 3.0,
    ) -> None: ...

class GeneralizedCentrifugalForceModelState:
    """
    Per-agent state of the Generalized Centrifugal Force Model.

    All arguments are keyword-only with sensible defaults, and every argument is
    also a read/write attribute of the same name.

    Args:
        orientation: Unit vector the agent faces. Has to be normalized to length
            1.0.
        speed: Current speed of the agent [m/s].
        desired_direction: Desired direction of the agent (e0).
        orientation_delay: Number of steps since the agent was added; eases the
            initial turn toward the target. Managed by the model, rarely set by
            users.
        mass: Mass of the agent [kg].
        tau: Time constant that describes how fast the agent accelerates to its
            desired speed [s].
        desired_speed: Maximum speed of the agent [m/s] (v0).
        a_v: Stretch of the ellipse semi-axis along the movement vector.
        a_min: Minimum length of the ellipse semi-axis along the movement vector
            [m].
        b_min: Minimum length of the ellipse semi-axis orthogonal to the
            movement vector [m].
        b_max: Maximum length of the ellipse semi-axis orthogonal to the
            movement vector [m].
    """

    desired_direction: tuple[float, float]
    orientation: tuple[float, float]
    def __init__(
        self,
        *,
        orientation: tuple[float, float] = (1.0, 0.0),
        speed: typing.SupportsFloat | typing.SupportsIndex = 0.0,
        desired_direction: tuple[float, float] = (0.0, 0.0),
        orientation_delay: typing.SupportsInt | typing.SupportsIndex = 0,
        mass: typing.SupportsFloat | typing.SupportsIndex = 1.0,
        tau: typing.SupportsFloat | typing.SupportsIndex = 0.5,
        desired_speed: typing.SupportsFloat | typing.SupportsIndex = 1.2,
        a_v: typing.SupportsFloat | typing.SupportsIndex = 1.0,
        a_min: typing.SupportsFloat | typing.SupportsIndex = 0.2,
        b_min: typing.SupportsFloat | typing.SupportsIndex = 0.2,
        b_max: typing.SupportsFloat | typing.SupportsIndex = 0.4,
    ) -> None: ...
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    @property
    def a_min(self) -> float: ...
    @a_min.setter
    def a_min(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def a_v(self) -> float: ...
    @a_v.setter
    def a_v(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def b_max(self) -> float: ...
    @b_max.setter
    def b_max(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def b_min(self) -> float: ...
    @b_min.setter
    def b_min(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def desired_speed(self) -> float: ...
    @desired_speed.setter
    def desired_speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def mass(self) -> float: ...
    @mass.setter
    def mass(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def orientation_delay(self) -> int: ...
    @orientation_delay.setter
    def orientation_delay(
        self, value: typing.SupportsInt | typing.SupportsIndex
    ) -> None: ...
    @property
    def speed(self) -> float: ...
    @speed.setter
    def speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def tau(self) -> float: ...
    @tau.setter
    def tau(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class CollisionFreeSpeedModelTordeux2016(OperationalModel):
    """
    Collision Free Speed Model as published by Tordeux et al. (2016).

    This model is kept as published, so that results stay reproducible against
    the paper. For new simulations use :class:`~jupedsim.CollisionFreeSpeedModel`.

    A general description of the Collision Free Speed Model can be found in the
    originating publication https://arxiv.org/abs/1512.05597. A more detailed
    description can be found at
    https://pedestriandynamics.org/models/collision_free_speed_model/

    The model-level repulsion parameters are carried by the model instance, which
    is passed to the simulation:

    .. code:: python

        sim = jupedsim.Simulation(
            model=jupedsim.CollisionFreeSpeedModelTordeux2016(),
            geometry=...,
        )
        sim.add_agent(
            region.at(1.0, 1.0),
            route=route,
            state=jupedsim.CollisionFreeSpeedModelTordeux2016State(desired_speed=1.4),
        )

    .. warning::

        The model instance is consumed by the ``Simulation`` constructor and must
        not be reused afterwards.

    Args:
        strength_neighbor_repulsion: Strength of the repulsion from neighbors.
        range_neighbor_repulsion: Range of the repulsion from neighbors [m].
        strength_geometry_repulsion: Strength of the repulsion from geometry
            boundaries.
        range_geometry_repulsion: Range of the repulsion from geometry boundaries
            [m].
    """
    def __init__(
        self,
        *,
        strength_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 8.0,
        range_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.1,
        strength_geometry_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 5.0,
        range_geometry_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.02,
    ) -> None: ...

class CollisionFreeSpeedModelTordeux2016State:
    """
    Per-agent state of the Collision Free Speed Model.

    All arguments are keyword-only with sensible defaults, and every argument is
    also a read/write attribute of the same name.

    Args:
        orientation: Unit vector the agent faces.
        time_gap: Time constant that describes how fast a pedestrian closes gaps
            [s].
        desired_speed: Maximum (free) walking speed of the agent [m/s].
        radius: Radius of the agent [m].
    """

    orientation: tuple[float, float]
    def __init__(
        self,
        *,
        orientation: tuple[float, float] = (0.0, 0.0),
        time_gap: typing.SupportsFloat | typing.SupportsIndex = 1.0,
        desired_speed: typing.SupportsFloat | typing.SupportsIndex = 1.2,
        radius: typing.SupportsFloat | typing.SupportsIndex = 0.2,
    ) -> None: ...
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    @property
    def desired_speed(self) -> float: ...
    @desired_speed.setter
    def desired_speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def radius(self) -> float: ...
    @radius.setter
    def radius(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def time_gap(self) -> float: ...
    @time_gap.setter
    def time_gap(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class CollisionFreeSpeedModel(OperationalModel):
    """
    Collision Free Speed Model.

    The default collision-free speed model. It is based on the model of Tordeux
    et al. (2016) (https://arxiv.org/abs/1512.05597, available unchanged as
    :class:`~jupedsim.CollisionFreeSpeedModelTordeux2016`), with all repulsion
    parameters per agent instead of global, a vision factor on the neighbor
    repulsion (``neighbor_repulsion_anisotropy``) and calibrated default
    parameters.

    The model has no model-level parameters; all parameters are per agent, see
    :class:`~jupedsim.CollisionFreeSpeedModelState`. The model instance is
    passed to the simulation:

    .. code:: python

        sim = jupedsim.Simulation(
            model=jupedsim.CollisionFreeSpeedModel(),
            geometry=...,
        )
        sim.add_agent(
            region.at(1.0, 1.0),
            route=route,
            state=jupedsim.CollisionFreeSpeedModelState(strength_neighbor_repulsion=9.0),
        )

    .. warning::

        The model instance is consumed by the ``Simulation`` constructor and must
        not be reused afterwards.
    """
    def __init__(self) -> None: ...

class CollisionFreeSpeedModelState:
    """
    Per-agent state of the Collision Free Speed Model.

    All arguments are keyword-only with sensible defaults, and every argument is
    also a read/write attribute of the same name.

    Args:
        orientation: Unit vector the agent faces.
        strength_neighbor_repulsion: Strength of the repulsion from neighbors.
        range_neighbor_repulsion: Range of the repulsion from neighbors [m].
        strength_geometry_repulsion: Strength of the repulsion from geometry
            boundaries.
        range_geometry_repulsion: Range of the repulsion from geometry boundaries
            [m].
        neighbor_repulsion_anisotropy: Weight of the vision factor on the
            neighbor repulsion, in [0, 1]. A neighbor counts with the cosine
            of its angle to the desired direction and not at all when it is
            behind (as in the Generalized Centrifugal Force Model). 0 is
            isotropic repulsion, 1 is the full vision factor.
        time_gap: Time constant that describes how fast a pedestrian closes gaps
            [s].
        desired_speed: Maximum (free) walking speed of the agent [m/s].
        radius: Radius of the agent [m].
    """

    orientation: tuple[float, float]
    def __init__(
        self,
        *,
        orientation: tuple[float, float] = (0.0, 0.0),
        strength_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 3.34,
        range_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.129,
        strength_geometry_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 5.77,
        range_geometry_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.052,
        neighbor_repulsion_anisotropy: typing.SupportsFloat
        | typing.SupportsIndex = 0.5,
        time_gap: typing.SupportsFloat | typing.SupportsIndex = 1.01,
        desired_speed: typing.SupportsFloat | typing.SupportsIndex = 1.2,
        radius: typing.SupportsFloat | typing.SupportsIndex = 0.119,
    ) -> None: ...
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    @property
    def desired_speed(self) -> float: ...
    @desired_speed.setter
    def desired_speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def neighbor_repulsion_anisotropy(self) -> float: ...
    @neighbor_repulsion_anisotropy.setter
    def neighbor_repulsion_anisotropy(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def radius(self) -> float: ...
    @radius.setter
    def radius(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def range_geometry_repulsion(self) -> float: ...
    @range_geometry_repulsion.setter
    def range_geometry_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def range_neighbor_repulsion(self) -> float: ...
    @range_neighbor_repulsion.setter
    def range_neighbor_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def strength_geometry_repulsion(self) -> float: ...
    @strength_geometry_repulsion.setter
    def strength_geometry_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def strength_neighbor_repulsion(self) -> float: ...
    @strength_neighbor_repulsion.setter
    def strength_neighbor_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def time_gap(self) -> float: ...
    @time_gap.setter
    def time_gap(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class MotivationCollisionFreeSpeedModel(OperationalModel):
    """
    Motivation Collision Free Speed Model as published by Üsten et al. (2026)
    (https://arxiv.org/abs/2604.26858).

    Variant of the Collision Free Speed Model with anisotropic neighbor
    interaction and relaxed heading dynamics. The walking direction is obtained
    by rotating a reference direction (the desired direction bent by wall
    repulsion) away from the most relevant forward neighbor, while the walking
    speed follows from a scalar spacing via the optimal-velocity relation. The
    heading angle is relaxed in time to suppress jitter.

    The model has no model-level parameters; all parameters are per agent, see
    :class:`~jupedsim.MotivationCollisionFreeSpeedModelState`. The model instance is
    passed to the simulation:

    .. code:: python

        sim = jupedsim.Simulation(
            model=jupedsim.MotivationCollisionFreeSpeedModel(),
            geometry=...,
        )
        sim.add_agent(
            region.at(1.0, 1.0),
            route=route,
            state=jupedsim.MotivationCollisionFreeSpeedModelState(desired_speed=1.4),
        )

    .. warning::

        The model instance is consumed by the ``Simulation`` constructor and must
        not be reused afterwards.
    """
    def __init__(self) -> None: ...

class MotivationCollisionFreeSpeedModelState:
    """
    Per-agent state of the Motivation Collision Free Speed Model.

    All arguments are keyword-only with sensible defaults, and every argument is
    also a read/write attribute of the same name.

    Args:
        orientation: Unit vector the agent faces.
        strength_neighbor_repulsion: Maximum turning angle [rad], clamped against
            ``theta_max_upper_bound``.
        range_neighbor_repulsion: Base perception range [m]; combined with the
            scale factors below to form the anisotropic decay lengths
            ``r_x = range_neighbor_repulsion * range_x_scale`` and
            ``r_y = range_neighbor_repulsion * range_y_scale``.
        strength_geometry_repulsion: Strength of the wall repulsion that bends the
            reference direction.
        range_geometry_repulsion: Decay length of the wall repulsion [m].
        range_x_scale: Longitudinal aspect factor of the perception field.
        range_y_scale: Lateral aspect factor of the perception field.
        theta_max_upper_bound: Hard upper bound on the per-step turning angle
            [rad].
        agent_buffer: Buffer distance subtracted from the spacing in the
            optimal-velocity relation [m]; shifts the speed-zero point to a
            positive spacing.
        time_gap: Time gap in the optimal-velocity relation [s].
        desired_speed: Maximum (free) walking speed of the agent [m/s].
        radius: Radius of the agent [m].
        heading_angle: Persistent heading used by the temporal relaxation [rad].
            Managed by the model, rarely set by users.
    """

    orientation: tuple[float, float]
    def __init__(
        self,
        *,
        orientation: tuple[float, float] = (1.0, 0.0),
        strength_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 8.0,
        range_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.1,
        strength_geometry_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 5.0,
        range_geometry_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.02,
        range_x_scale: typing.SupportsFloat | typing.SupportsIndex = 20.0,
        range_y_scale: typing.SupportsFloat | typing.SupportsIndex = 8.0,
        theta_max_upper_bound: typing.SupportsFloat
        | typing.SupportsIndex = 1.57,
        agent_buffer: typing.SupportsFloat | typing.SupportsIndex = 0.0,
        time_gap: typing.SupportsFloat | typing.SupportsIndex = 1.0,
        desired_speed: typing.SupportsFloat | typing.SupportsIndex = 1.2,
        radius: typing.SupportsFloat | typing.SupportsIndex = 0.2,
        heading_angle: typing.SupportsFloat | typing.SupportsIndex = 0.0,
    ) -> None: ...
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    @property
    def agent_buffer(self) -> float: ...
    @agent_buffer.setter
    def agent_buffer(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def desired_speed(self) -> float: ...
    @desired_speed.setter
    def desired_speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def heading_angle(self) -> float: ...
    @heading_angle.setter
    def heading_angle(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def radius(self) -> float: ...
    @radius.setter
    def radius(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def range_geometry_repulsion(self) -> float: ...
    @range_geometry_repulsion.setter
    def range_geometry_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def range_neighbor_repulsion(self) -> float: ...
    @range_neighbor_repulsion.setter
    def range_neighbor_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def range_x_scale(self) -> float: ...
    @range_x_scale.setter
    def range_x_scale(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def range_y_scale(self) -> float: ...
    @range_y_scale.setter
    def range_y_scale(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def strength_geometry_repulsion(self) -> float: ...
    @strength_geometry_repulsion.setter
    def strength_geometry_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def strength_neighbor_repulsion(self) -> float: ...
    @strength_neighbor_repulsion.setter
    def strength_neighbor_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def theta_max_upper_bound(self) -> float: ...
    @theta_max_upper_bound.setter
    def theta_max_upper_bound(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def time_gap(self) -> float: ...
    @time_gap.setter
    def time_gap(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class AnticipationVelocityModel(OperationalModel):
    """
    Anticipation Velocity Model (AVM).

    The AVM incorporates pedestrian anticipation, divided into three phases:
    perception of the current situation, prediction of future situations and
    strategy selection leading to action. A general description of the AVM can be
    found in the originating publication
    https://doi.org/10.1016/j.trc.2021.103464

    The model-level parameters (``pushout_strength`` and ``rng_seed``) are carried
    by the model instance, which is passed to the simulation:

    .. code:: python

        sim = jupedsim.Simulation(
            model=jupedsim.AnticipationVelocityModel(rng_seed=1234),
            geometry=...,
        )
        sim.add_agent(
            region.at(1.0, 1.0),
            route=route,
            state=jupedsim.AnticipationVelocityModelState(),
        )

    .. warning::

        The model instance is consumed by the ``Simulation`` constructor and must
        not be reused afterwards.

    Args:
        pushout_strength: Scale of the outward component added to an agent's
            movement while it is within the critical wall distance. Combined with
            the parallel component of the agent's direction this keeps agents at
            a safe distance from walls and yields smooth gliding along them.
        rng_seed: Seed of the per-agent random numbers.
    """
    def __init__(
        self,
        *,
        pushout_strength: typing.SupportsFloat | typing.SupportsIndex = 0.3,
        rng_seed: typing.SupportsInt | typing.SupportsIndex = 42,
    ) -> None: ...

class AnticipationVelocityModelState:
    """
    Per-agent state of the Anticipation Velocity Model.

    All arguments are keyword-only with sensible defaults, and every argument is
    also a read/write attribute of the same name.

    Args:
        orientation: Unit vector the agent faces.
        strength_neighbor_repulsion: Strength of the repulsion from neighbors.
        range_neighbor_repulsion: Range of the repulsion from neighbors [m].
        wall_buffer_distance: Buffer distance the agent keeps to walls [m].
        anticipation_time: Time span over which the agent anticipates the
            movement of its neighbors [s].
        reaction_time: Time the agent needs to change its direction [s].
        velocity: Current velocity of the agent [m/s].
        time_gap: Time constant that describes how fast a pedestrian closes gaps
            [s].
        desired_speed: Maximum (free) walking speed of the agent [m/s].
        radius: Radius of the agent [m].
    """

    orientation: tuple[float, float]
    velocity: tuple[float, float]
    def __init__(
        self,
        *,
        orientation: tuple[float, float] = (0.0, 0.0),
        strength_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 8.0,
        range_neighbor_repulsion: typing.SupportsFloat
        | typing.SupportsIndex = 0.1,
        wall_buffer_distance: typing.SupportsFloat | typing.SupportsIndex = 0.1,
        anticipation_time: typing.SupportsFloat | typing.SupportsIndex = 1.0,
        reaction_time: typing.SupportsFloat | typing.SupportsIndex = 0.3,
        velocity: tuple[float, float] = (0.0, 0.0),
        time_gap: typing.SupportsFloat | typing.SupportsIndex = 1.06,
        desired_speed: typing.SupportsFloat | typing.SupportsIndex = 1.2,
        radius: typing.SupportsFloat | typing.SupportsIndex = 0.2,
    ) -> None: ...
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    @property
    def anticipation_time(self) -> float: ...
    @anticipation_time.setter
    def anticipation_time(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def desired_speed(self) -> float: ...
    @desired_speed.setter
    def desired_speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def radius(self) -> float: ...
    @radius.setter
    def radius(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def range_neighbor_repulsion(self) -> float: ...
    @range_neighbor_repulsion.setter
    def range_neighbor_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def reaction_time(self) -> float: ...
    @reaction_time.setter
    def reaction_time(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def strength_neighbor_repulsion(self) -> float: ...
    @strength_neighbor_repulsion.setter
    def strength_neighbor_repulsion(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def time_gap(self) -> float: ...
    @time_gap.setter
    def time_gap(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def wall_buffer_distance(self) -> float: ...
    @wall_buffer_distance.setter
    def wall_buffer_distance(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class SocialForceModel(OperationalModel):
    """
    Social Force Model.

    See the scientific publication for more details about this model:
    https://doi.org/10.1038/35035023

    The model-level parameters (``body_force`` and ``friction``) are carried by
    the model instance, which is passed to the simulation:

    .. code:: python

        sim = jupedsim.Simulation(
            model=jupedsim.SocialForceModel(
                body_force=120000, friction=240000
            ),
            geometry=...,
        )
        sim.add_agent(
            region.at(1.0, 1.0),
            route=route,
            state=jupedsim.SocialForceModelState(mass=75.0),
        )

    .. warning::

        The model instance is consumed by the ``Simulation`` constructor and must
        not be reused afterwards.

    Args:
        body_force: Strength with which an agent is influenced by pushing forces
            from obstacles and neighbors in its direct proximity [kg s^-2] (k).
        friction: Strength with which an agent is influenced by frictional forces
            from obstacles and neighbors in its direct proximity [kg m^-1 s^-1]
            (kappa).
    """
    def __init__(
        self,
        *,
        body_force: typing.SupportsFloat | typing.SupportsIndex = 120000.0,
        friction: typing.SupportsFloat | typing.SupportsIndex = 240000.0,
    ) -> None: ...

class SocialForceModelState:
    """
    Per-agent state of the Social Force Model.

    All arguments are keyword-only with sensible defaults, and every argument is
    also a read/write attribute of the same name.

    Args:
        velocity: Current velocity of the agent [m/s].
        mass: Mass of the agent [kg] (m).
        desired_speed: Desired speed of the agent [m/s] (v0).
        reaction_time: Reaction time of the agent [s] (tau).
        agent_scale: How strongly the agent is influenced by pushing forces from
            neighbors [N] (A).
        obstacle_scale: How strongly the agent is influenced by pushing forces
            from obstacles [N] (A).
        force_distance: How much the distance between the agent and obstacles or
            neighbors influences the social forces [m] (B).
        radius: Radius of the space the agent occupies [m] (r).

    The read-only attribute ``orientation`` is the normalized ``velocity``.
    """

    velocity: tuple[float, float]
    def __init__(
        self,
        *,
        velocity: tuple[float, float] = (0.0, 0.0),
        mass: typing.SupportsFloat | typing.SupportsIndex = 80.0,
        desired_speed: typing.SupportsFloat | typing.SupportsIndex = 0.8,
        reaction_time: typing.SupportsFloat | typing.SupportsIndex = 0.5,
        agent_scale: typing.SupportsFloat | typing.SupportsIndex = 2000.0,
        obstacle_scale: typing.SupportsFloat | typing.SupportsIndex = 2000.0,
        force_distance: typing.SupportsFloat | typing.SupportsIndex = 0.08,
        radius: typing.SupportsFloat | typing.SupportsIndex = 0.3,
    ) -> None: ...
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    @property
    def agent_scale(self) -> float: ...
    @agent_scale.setter
    def agent_scale(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def desired_speed(self) -> float: ...
    @desired_speed.setter
    def desired_speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def force_distance(self) -> float: ...
    @force_distance.setter
    def force_distance(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def mass(self) -> float: ...
    @mass.setter
    def mass(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def obstacle_scale(self) -> float: ...
    @obstacle_scale.setter
    def obstacle_scale(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def orientation(self) -> tuple[float, float]: ...
    @property
    def radius(self) -> float: ...
    @radius.setter
    def radius(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def reaction_time(self) -> float: ...
    @reaction_time.setter
    def reaction_time(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class WarpDriverModel(OperationalModel):
    """
    WarpDriver Model.

    Based on Wolinski, Lin, and Pettré (2016) -- probabilistic collision
    avoidance using warped intrinsic fields.

    The model-level parameters (the precomputed intrinsic collision-probability
    field controlled by ``sigma``, the sampling and look-ahead parameters and the
    ``rng_seed`` each agent's random numbers derive from) are carried by the
    model instance, which is passed to the simulation:

    .. code:: python

        sim = jupedsim.Simulation(
            model=jupedsim.WarpDriverModel(sigma=0.3, rng_seed=42),
            geometry=...,
        )
        sim.add_agent(
            region.at(1.0, 1.0),
            route=route,
            state=jupedsim.WarpDriverModelState(),
        )

    .. warning::

        The model instance is consumed by the ``Simulation`` constructor and must
        not be reused afterwards.

    Args:
        sigma: Gaussian spread of the intrinsic field. Larger values create
            smoother, wider collision zones.
        time_horizon: Look-ahead time for collision prediction [s]. Larger values
            detect collisions earlier but increase computation.
        step_size: Gradient descent step size (alpha). Controls how aggressively
            agents deviate from their projected trajectory.
        time_uncertainty: Time uncertainty parameter (lambda). Spreads the
            collision field along the time axis, so collisions further in the
            future are treated as less certain.
        velocity_uncertainty_x: Longitudinal velocity uncertainty. Compresses the
            collision field along the direction of motion.
        velocity_uncertainty_y: Lateral velocity uncertainty. Expands the
            collision field perpendicular to the direction of motion.
        num_samples: Number of evenly spaced sample points on the projected
            trajectory.
        rng_seed: Seed of the per-agent random numbers used for symmetry-breaking
            perturbations and detour side selection. A fixed seed gives
            reproducible runs.
    """
    def __init__(
        self,
        *,
        sigma: typing.SupportsFloat | typing.SupportsIndex = 0.3,
        time_horizon: typing.SupportsFloat | typing.SupportsIndex = 2.0,
        step_size: typing.SupportsFloat | typing.SupportsIndex = 0.5,
        time_uncertainty: typing.SupportsFloat | typing.SupportsIndex = 0.5,
        velocity_uncertainty_x: typing.SupportsFloat
        | typing.SupportsIndex = 0.2,
        velocity_uncertainty_y: typing.SupportsFloat
        | typing.SupportsIndex = 0.2,
        num_samples: typing.SupportsInt | typing.SupportsIndex = 20,
        rng_seed: typing.SupportsInt | typing.SupportsIndex = 42,
    ) -> None: ...

class WarpDriverModelState:
    """
    Per-agent state of the WarpDriver Model.

    All arguments are keyword-only with sensible defaults, and every argument is
    also a read/write attribute of the same name. The bookkeeping of the stuck
    detection (``stuck_time``, ``displacement_x``, ``displacement_y``,
    ``detour_time`` and ``detour_side``) is managed by the model and rarely set
    by users.

    Args:
        orientation: Unit vector the agent faces.
        radius: Physical radius of the agent [m]. Used in the Minkowski sum for
            collision detection and in the short-range repulsion.
        desired_speed: Free-flow speed the agent tries to maintain [m/s].
        stuck_time: Time the agent has stayed within the stuck radius of its
            anchor position [s].
        displacement_x: Net displacement from the anchor position along x [m].
        displacement_y: Net displacement from the anchor position along y [m].
        detour_time: Remaining duration of the current detour [s]; zero when
            the agent is not detouring.
        detour_side: Side of the lateral detour, ``1`` or ``-1``.
    """

    orientation: tuple[float, float]
    def __init__(
        self,
        *,
        orientation: tuple[float, float] = (0.0, 0.0),
        radius: typing.SupportsFloat | typing.SupportsIndex = 0.15,
        desired_speed: typing.SupportsFloat | typing.SupportsIndex = 1.2,
        stuck_time: typing.SupportsFloat | typing.SupportsIndex = 0.0,
        displacement_x: typing.SupportsFloat | typing.SupportsIndex = 0.0,
        displacement_y: typing.SupportsFloat | typing.SupportsIndex = 0.0,
        detour_time: typing.SupportsFloat | typing.SupportsIndex = 0.0,
        detour_side: typing.SupportsInt | typing.SupportsIndex = 1,
    ) -> None: ...
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    @property
    def desired_speed(self) -> float: ...
    @desired_speed.setter
    def desired_speed(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def detour_side(self) -> int: ...
    @detour_side.setter
    def detour_side(
        self, value: typing.SupportsInt | typing.SupportsIndex
    ) -> None: ...
    @property
    def detour_time(self) -> float: ...
    @detour_time.setter
    def detour_time(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def displacement_x(self) -> float: ...
    @displacement_x.setter
    def displacement_x(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def displacement_y(self) -> float: ...
    @displacement_y.setter
    def displacement_y(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def radius(self) -> float: ...
    @radius.setter
    def radius(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def stuck_time(self) -> float: ...
    @stuck_time.setter
    def stuck_time(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class NeighborView:
    """
    A neighboring agent as seen from the agent that asked for it.

    Obtained from :meth:`~jupedsim.AgentView.other_agents_in_range`. Only valid for the
    duration of the callback it was created in; never store it: reading
    :attr:`state` after the callback has returned raises
    :class:`~jupedsim.SimulationError`.
    """
    def __repr__(self) -> str: ...
    @property
    def relative_position(self) -> tuple[float, float]:
        """
        Vector from the querying agent to this neighbor.
        """
    @property
    def state(self) -> typing.Any:
        """
        Model state of this neighbor.

        Treat it as read-only: state may only be changed by returning a new
        state object from ``compute_next_state``.
        """

class WallView:
    """
    A wall segment as seen from the agent that asked for it.

    Obtained from :meth:`~jupedsim.AgentView.walls_in_range`. The view is always
    relative to the agent - as if the agent sits at the origin.
    """
    def __repr__(self) -> str: ...
    @property
    def closest_point(self) -> tuple[float, float]:
        """
        The point on the segment closest to the agent.
        """
    @property
    def distance(self) -> float:
        """
        Distance to that point.
        """
    @property
    def normal(self) -> tuple[float, float]:
        """
        Unit vector pointing from the wall towards the agent.

        This is the direction a repulsion acts in. It is ``(0.0, 0.0)`` for an
        agent standing exactly on the wall, where no direction exists.
        """
    @property
    def segment(self) -> tuple[tuple[float, float], tuple[float, float]]:
        """
        The part of the segment within the queried distance, relative to the agent.
        """

class AgentView:
    """
    What an agent perceives of its surroundings, relative to where it stands.

    Passed to
    :meth:`~jupedsim.CustomOperationalModel.check_model_constraint`
    and, as :class:`~jupedsim.AgentStep`, to
    :meth:`~jupedsim.CustomOperationalModel.compute_next_state`.
    Do not store instances beyond the callback they were created in:
    accessing a view after its callback has returned raises
    :class:`~jupedsim.SimulationError`.

    Example:
        Visibility-filtered neighborhood::

            def compute_next_state(self, state, step):
                boundaries = step.walls_in_range(1.0)
                neighbors = step.other_agents_in_range(
                    5.0,
                    lambda n: step.no_geometry_between(n),
                )
    """
    def no_geometry_between(
        self, target: tuple[float, float] | NeighborView
    ) -> bool:
        """
        Return ``True`` when nothing blocks the straight line to *target*.

        Given a :class:`~jupedsim.NeighborView`, this answers whether that
        neighbor can be seen. Given an offset, it answers whether the straight
        line to that point is free of geometry — which is also whether the agent
        can move there, as what blocks the line of sight blocks the step.

        Args:
            target: A :class:`~jupedsim.NeighborView`, or an offset from the
                agent as ``(dx, dy)``.

        Returns:
            ``True`` if no geometry intersects the line to *target*.
        """
    def other_agents_in_range(
        self,
        radius: typing.SupportsFloat | typing.SupportsIndex,
        predicate: collections.abc.Callable[[NeighborView], typing.Any]
        | None = None,
    ) -> list[NeighborView]:
        """
        Return agents within *radius*, excluding the agent itself.

        Args:
            radius: Search radius.
            predicate: Optional callable ``(neighbor) -> bool``. Only neighbors
                for which the predicate returns a true value are included. Use
                :meth:`no_geometry_between` to filter by line-of-sight, or
                compose multiple predicates with ``lambda n: p1(n) and p2(n)``.

        Returns:
            List of :class:`~jupedsim.NeighborView`. Only valid during the
            current callback.
        """
    def walls_in_range(
        self, distance: typing.SupportsFloat | typing.SupportsIndex
    ) -> list[WallView]:
        """
        Return the walls within *distance* of the agent.

        Args:
            distance: Maximum distance.

        Returns:
            List of :class:`~jupedsim.WallView`, each as seen from the agent.
        """
    def with_neighbor_state_mapping(
        self, repack: collections.abc.Callable[[typing.Any], typing.Any]
    ) -> AgentView:
        """
        Return this view with every neighbor seen through *repack*.

        Use this to delegate a view to a built-in model whose
        ``check_model_constraint`` expects neighbors to carry its own state type::

            def check_model_constraint(self, state, view):
                cfsm_view = view.with_neighbor_state_mapping(self.as_cfsm_state)
                return self._cfsm.check_model_constraint(state.sub, cfsm_view)

        This view is not modified, so the model keeps seeing its own states.

        Args:
            repack: Callable ``(neighbor_state) -> state``, called once per
                neighbor per query. It has to return a built-in model state.

        Returns:
            A new :class:`~jupedsim.AgentView`. Only valid during the current
            callback.
        """

class AgentStep(AgentView):
    """
    An :class:`~jupedsim.AgentView` plus what only holds for one step.

    Passed to
    :meth:`~jupedsim.CustomOperationalModel.compute_next_state`.
    Accessing a step after its callback has returned raises
    :class:`~jupedsim.SimulationError`.
    """
    def with_neighbor_state_mapping(
        self, repack: collections.abc.Callable[[typing.Any], typing.Any]
    ) -> AgentStep:
        """
        Return this step with every neighbor seen through *repack*.

        Use this to delegate a step to a built-in model whose
        ``compute_next_state`` expects neighbors to carry its own state type::

            def compute_next_state(self, state, step):
                cfsm_step = step.with_neighbor_state_mapping(self.as_cfsm_state)
                sub, movement = self._cfsm.compute_next_state(state.sub, cfsm_step)
                return replace(state, sub=sub), movement

        This step is not modified, so the model keeps seeing its own states.

        Args:
            repack: Callable ``(neighbor_state) -> state``, called once per
                neighbor per query. It has to return a built-in model state.

        Returns:
            A new :class:`~jupedsim.AgentStep`. Only valid during the current
            callback.
        """
    @property
    def dt(self) -> float:
        """
        Duration of this simulation step in seconds.
        """
    @property
    def route_orientation(self) -> tuple[float, float]:
        """
        Unit vector along the route to the agent's final target.

        Zero when the agent has already reached it.
        """

class Polygon2D:
    """
    A polygon with holes in the (x, y) plane, e.g. the walkable area of one region.
    """
    def as_wkt(self) -> str:
        """
        The polygon as WKT; every coordinate reads back to the exact same value.
        """

class Region:
    """
    Handle to a region of a geometry: a floor, or a connector such as a staircase.

    Returned by :meth:`~jupedsim.GeometryBuilder.add_region`,
    :meth:`~jupedsim.GeometryBuilder.connect_regions`, :meth:`~jupedsim.Geometry.region`,
    :meth:`~jupedsim.Geometry.regions` and :attr:`~jupedsim.Location.region`; never created
    directly. Handles are equal if they refer to the same region.
    """
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    def __eq__(self, other: typing.Any, /) -> typing.Any: ...
    def __hash__(self) -> int: ...
    def __repr__(self) -> str: ...
    def at(
        self,
        x: typing.SupportsFloat | typing.SupportsIndex,
        y: typing.SupportsFloat | typing.SupportsIndex,
    ) -> Location:
        """
        The location ``(x, y)`` in this region.

        Raises:
            SimulationError: If the geometry is not built yet, or ``(x, y)`` does not
                lie in this region.
        """
    def polygon(self) -> Polygon2D:
        """
        The 2D polygon of this region as given to the builder, projected onto
        ``(x, y)`` for connectors.

        Raises:
            SimulationError: If the geometry is not built yet.
        """
    @property
    def id(self) -> int:
        """
        Numeric id of the region in its geometry.
        """
    @property
    def name(self) -> str:
        """
        Name of the region; empty if it has none.
        """

class Geometry:
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    def is_valid_location(
        self, point: tuple[float, float, float], /
    ) -> bool: ...
    def region(self, key: typing.Any) -> Region:
        """
        Look a region up by id or by name.

        Raises:
            KeyError: If no region has this id or name.
            TypeError: If ``key`` is neither an int nor a str.
        """
    def region_count(self) -> int: ...
    def region_id_per_face(self) -> list[int]: ...
    def regions(self) -> list[Region]:
        """
        All regions, in ascending order of their ids.
        """
    def triangles(
        self,
    ) -> list[typing.Annotated[list[int], "FixedSize(3)"]]: ...
    def vertices(
        self,
    ) -> list[typing.Annotated[list[float], "FixedSize(3)"]]: ...

class FloorfieldOptions:
    """
    Parameters of the floor fields used to route agents to their stage areas.

    Args:
        cell_size: Edge length of a floor field grid cell [m]. Smaller cells give
            smoother routes at the cost of memory and setup time.
        wall_influence_radius: Distance from walls within which the default speed field
            is reduced, so agents are not routed too close to walls [m]. The speed falls
            linearly from 1 m/s at this distance to 0.01 m/s at the wall.
    """
    def __init__(
        self,
        *,
        cell_size: typing.SupportsFloat | typing.SupportsIndex = 0.2,
        wall_influence_radius: typing.SupportsFloat
        | typing.SupportsIndex = 0.3,
    ) -> None: ...
    def __repr__(self) -> str: ...
    @property
    def cell_size(self) -> float: ...
    @cell_size.setter
    def cell_size(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...
    @property
    def wall_influence_radius(self) -> float: ...
    @wall_influence_radius.setter
    def wall_influence_radius(
        self, value: typing.SupportsFloat | typing.SupportsIndex
    ) -> None: ...

class TravelTimeGrid:
    """
    Travel times and walking directions to one stage over the floor field grid of one
    region.

    Get one from :func:`~jupedsim.Simulation.travel_times`. All regions share one
    lattice, so the grids of neighbouring regions line up cell for cell. Plot one
    with matplotlib:

    .. code:: python

        grid = sim.travel_times(exit_id)[room]
        plt.imshow(
            numpy.ma.masked_invalid(grid.values),
            origin="lower",
            extent=grid.extent,
        )
    """
    def __repr__(self) -> str: ...
    @property
    def cell_size(self) -> float:
        """
        Edge length of a cell in metres.
        """
    @property
    def directions(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Walking directions as unit vectors ``(x, y)`` in an array of shape ``(height, width, 2)``, laid out like :attr:`values`: the direction an agent at a cell's centre is sent along. Zero inside the target's area, ``nan`` where a cell is not walkable. Each access returns a new copy.
        """
    @property
    def extent(self) -> tuple[float, float, float, float]:
        """
        ``(x_min, x_max, y_min, y_max)``
        """
    @property
    def height(self) -> int:
        """
        Number of cells along y.
        """
    @property
    def origin(self) -> tuple[float, float]:
        """
        Lower-left corner of cell (0, 0) in metres.
        """
    @property
    def values(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Travel times in seconds as an array of shape ``(height, width)``; row 0 is the lowest. Zero inside the target's area, ``inf`` where a cell is not walkable. Each access returns a new copy.
        """
    @property
    def width(self) -> int:
        """
        Number of cells along x.
        """

class SpeedGrid:
    """
    Walking speeds over the floor field grid of one region, the same grid as
    :class:`~jupedsim.TravelTimeGrid`'s.

    Get one from :func:`~jupedsim.Simulation.default_speed_fields` or
    :func:`~jupedsim.Simulation.custom_speed_fields`, change its values and hand them
    back with :func:`~jupedsim.Simulation.set_default_speed_field` or
    :func:`~jupedsim.Simulation.set_custom_speed_field`, for example to route agents
    around smoke:

    .. code:: python

        grid = sim.default_speed_fields()[room]
        x, y = grid.cell_centers
        sim.set_default_speed_field(room, grid.values * visibility(x, y))
    """
    def __repr__(self) -> str: ...
    @property
    def cell_centers(
        self,
    ) -> tuple[
        numpy.typing.NDArray[numpy.float64], numpy.typing.NDArray[numpy.float64]
    ]:
        """
        ``(x, y)``: the coordinates of every cell's centre in metres, two arrays laid out like :attr:`values`.
        """
    @property
    def cell_size(self) -> float:
        """
        Edge length of a cell in metres.
        """
    @property
    def extent(self) -> tuple[float, float, float, float]:
        """
        ``(x_min, x_max, y_min, y_max)``
        """
    @property
    def height(self) -> int:
        """
        Number of cells along y.
        """
    @property
    def origin(self) -> tuple[float, float]:
        """
        Lower-left corner of cell (0, 0) in metres.
        """
    @property
    def values(self) -> numpy.typing.NDArray[numpy.float64]:
        """
        Speeds in m/s as an array of shape ``(height, width)``; row 0 is the lowest. Positive where a cell is walkable, 0 elsewhere. Each access returns a new copy.
        """
    @property
    def width(self) -> int:
        """
        Number of cells along x.
        """

class Location:
    """
    A point on the walkable surface, together with the region it lies in.

    Locations cannot be created directly, get them from a region or an agent:

    .. code:: python

        upper_floor.at(x, y)
        sim.agent(agent_id).location

    A location is read-only. It does not move with an agent: read
    :attr:`~jupedsim.Agent.location` again to get the agent's current
    location.
    """
    def __deepcopy__(self, memo: dict[int, typing.Any], /) -> typing.Self: ...
    def __repr__(self) -> str: ...
    @property
    def region(self) -> Region:
        """
        Region this location lies in.
        """
    @property
    def region_id(self) -> int:
        """
        Id of the region this location lies in.
        """
    @property
    def x(self) -> float:
        """
        x coordinate in metres.
        """
    @property
    def xy(self) -> tuple[float, float]:
        """
        ``(x, y)`` in metres.
        """
    @property
    def y(self) -> float:
        """
        y coordinate in metres.
        """
    @property
    def z(self) -> float:
        """
        Height of the surface here, in metres.
        """

class SurfaceMeshShortestPathRoutingEngine:
    def __init__(self, geometry: Geometry) -> None: ...
    def get_orientation(
        self, source: Location, target: Location, /
    ) -> tuple[float, float]: ...
    def get_shortest_path(
        self,
        source: tuple[float, float, float],
        target: tuple[float, float, float],
        /,
    ) -> list[tuple[float, float, float]]: ...
    def is_valid_location(
        self, point: tuple[float, float, float], /
    ) -> bool: ...
    def wall_clearance(self) -> float: ...

class _Agent:
    @property
    def current_target(self) -> Location | None: ...
    @property
    def id(self) -> int: ...
    @property
    def leaving(self) -> bool: ...
    @property
    def location(self) -> Location: ...
    @property
    def name(self) -> str: ...
    @property
    def position(self) -> tuple[float, float]: ...
    @property
    def route_id(self) -> int | None: ...
    @property
    def route_orientation(self) -> tuple[float, float]: ...
    @property
    def state(
        self,
    ) -> (
        GeneralizedCentrifugalForceModelState
        | CollisionFreeSpeedModelTordeux2016State
        | CollisionFreeSpeedModelState
        | MotivationCollisionFreeSpeedModelState
        | AnticipationVelocityModelState
        | SocialForceModelState
        | WarpDriverModelState
        | _CustomModelState
    ): ...
    @property
    def target_id(self) -> int | None: ...

class _FixedTransitionDescription:
    def __new__(
        cls, next: typing.SupportsInt | typing.SupportsIndex, /
    ) -> typing.Self: ...

class _RoundRobinTransitionDescription:
    def __new__(
        cls,
        weighted_targets: collections.abc.Sequence[
            tuple[
                typing.SupportsInt | typing.SupportsIndex,
                typing.SupportsInt | typing.SupportsIndex,
            ]
        ],
        /,
    ) -> typing.Self: ...

class _LeastTargetedTransitionDescription:
    def __new__(
        cls,
        candidates: collections.abc.Sequence[
            typing.SupportsInt | typing.SupportsIndex
        ],
        /,
    ) -> typing.Self: ...

class _Simulation:
    def __new__(
        cls,
        *,
        model: OperationalModel,
        geometry: Geometry,
        dt: typing.SupportsFloat | typing.SupportsIndex,
        floorfield_options: FloorfieldOptions,
        worker_count: typing.SupportsInt | typing.SupportsIndex,
    ) -> typing.Self: ...
    def add_agent(
        self,
        *,
        location: Location,
        route_id: typing.SupportsInt | typing.SupportsIndex,
        first_target_id: typing.SupportsInt | typing.SupportsIndex | None,
        state: GeneralizedCentrifugalForceModelState
        | CollisionFreeSpeedModelTordeux2016State
        | CollisionFreeSpeedModelState
        | MotivationCollisionFreeSpeedModelState
        | AnticipationVelocityModelState
        | SocialForceModelState
        | WarpDriverModelState
        | _CustomModelState,
        name: str,
    ) -> int: ...
    def add_exit(
        self,
        areas: collections.abc.Sequence[
            tuple[
                shapely.Polygon | collections.abc.Sequence[tuple[float, float]],
                typing.SupportsInt | typing.SupportsIndex,
            ]
        ],
        name: str,
    ) -> int: ...
    def add_route(
        self,
        transitions: collections.abc.Sequence[
            tuple[typing.SupportsInt | typing.SupportsIndex | None, typing.Any]
        ],
        name: str,
    ) -> int: ...
    def add_steered_agent(
        self,
        *,
        location: Location,
        steer_to: Location,
        state: GeneralizedCentrifugalForceModelState
        | CollisionFreeSpeedModelTordeux2016State
        | CollisionFreeSpeedModelState
        | MotivationCollisionFreeSpeedModelState
        | AnticipationVelocityModelState
        | SocialForceModelState
        | WarpDriverModelState
        | _CustomModelState,
        name: str,
    ) -> int: ...
    def add_waypoint(
        self,
        areas: collections.abc.Sequence[
            tuple[
                shapely.Polygon | collections.abc.Sequence[tuple[float, float]],
                typing.SupportsInt | typing.SupportsIndex,
            ]
        ],
        name: str,
    ) -> int: ...
    def agent(
        self, agent_id: typing.SupportsInt | typing.SupportsIndex
    ) -> _Agent: ...
    def agent_count(self) -> int: ...
    def agent_ids(self) -> list[int]: ...
    def agent_locations(
        self,
    ) -> tuple[
        numpy.typing.NDArray[numpy.uint64],
        numpy.typing.NDArray[numpy.float64],
        numpy.typing.NDArray[numpy.uint64],
    ]: ...
    def agent_named(self, name: str) -> int | None: ...
    def agents_in_polygon(
        self,
        polygon: shapely.Polygon
        | collections.abc.Sequence[tuple[float, float]],
        region_id: typing.SupportsInt | typing.SupportsIndex,
    ) -> list[int]: ...
    def agents_in_range(
        self,
        location: Location,
        distance: typing.SupportsFloat | typing.SupportsIndex,
    ) -> list[int]: ...
    def check_can_enter(self, operation: str) -> None: ...
    def check_not_running(self, operation: str) -> None: ...
    def clear_custom_speed_field(
        self,
        target_id: typing.SupportsInt | typing.SupportsIndex,
        region_id: typing.SupportsInt | typing.SupportsIndex,
    ) -> None: ...
    def close(self) -> None: ...
    def custom_speed_fields(
        self, target_id: typing.SupportsInt | typing.SupportsIndex
    ) -> dict[int, SpeedGrid | None]: ...
    def default_speed_fields(self) -> dict[int, SpeedGrid]: ...
    def delta_time(self) -> float: ...
    def elapsed_time(self) -> float: ...
    def forget_records(self) -> None: ...
    def get_duration(self, name: str, /) -> int: ...
    def get_durations(self) -> dict[str, int]: ...
    def fork(
        self,
        copy: collections.abc.Callable[
            [tuple[typing.Any, list[typing.Any]]],
            tuple[typing.Any, list[typing.Any]],
        ],
    ) -> _Simulation: ...
    def get_geometry(self) -> Geometry: ...
    def has_agent(
        self, agent_id: typing.SupportsInt | typing.SupportsIndex
    ) -> bool: ...
    def has_custom_speed_field(
        self,
        target_id: typing.SupportsInt | typing.SupportsIndex,
        region_id: typing.SupportsInt | typing.SupportsIndex,
    ) -> bool: ...
    def iterate(self) -> None: ...
    def iteration_count(self) -> int: ...
    def mark_agent_for_removal(
        self, agent_id: typing.SupportsInt | typing.SupportsIndex, /
    ) -> None: ...
    def pop_timer(self, name: str, /) -> None: ...
    def push_timer(
        self,
        name: str,
        probe_log_level: typing.SupportsInt | typing.SupportsIndex,
        /,
    ) -> None: ...
    def reached_targets(
        self,
    ) -> list[tuple[int, int | Location, float, Location]]: ...
    def removed_agents(self) -> list[tuple[int, int | None, float]]: ...
    def reroute(
        self,
        agent_id: typing.SupportsInt | typing.SupportsIndex,
        route_id: typing.SupportsInt | typing.SupportsIndex,
        first_target_id: typing.SupportsInt | typing.SupportsIndex | None,
    ) -> None: ...
    def reroute_within_route(
        self,
        agent_id: typing.SupportsInt | typing.SupportsIndex,
        first_target_id: typing.SupportsInt | typing.SupportsIndex,
    ) -> None: ...
    def route_ids(self) -> list[int]: ...
    def route_name(
        self, route_id: typing.SupportsInt | typing.SupportsIndex
    ) -> str: ...
    def set_custom_speed_field(
        self,
        target_id: typing.SupportsInt | typing.SupportsIndex,
        region_id: typing.SupportsInt | typing.SupportsIndex,
        values: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
    ) -> None: ...
    def set_default_speed_field(
        self,
        region_id: typing.SupportsInt | typing.SupportsIndex,
        values: typing.Annotated[numpy.typing.ArrayLike, numpy.float64],
    ) -> None: ...
    def set_timer_log_level(
        self, level: typing.SupportsInt | typing.SupportsIndex, /
    ) -> None: ...
    def set_tracing(self, status: bool, /) -> None: ...
    def steer(
        self,
        agent_id: typing.SupportsInt | typing.SupportsIndex,
        steer_to: Location,
    ) -> None: ...
    def target_ids(self) -> list[int]: ...
    def target_name(
        self, target_id: typing.SupportsInt | typing.SupportsIndex
    ) -> str: ...
    def travel_time(
        self,
        target_id: typing.SupportsInt | typing.SupportsIndex,
        location: Location,
    ) -> float: ...
    def travel_times(
        self, target_id: typing.SupportsInt | typing.SupportsIndex
    ) -> dict[int, TravelTimeGrid]: ...
    def worker_count(self) -> int: ...

class BoundaryIndex:
    def query(
        self,
        location: Location,
        distance: typing.SupportsFloat | typing.SupportsIndex,
        /,
    ) -> list[tuple[tuple[float, float], tuple[float, float]]]: ...

class GeometryBuilder:
    """
    Assembles the walkable area of a simulation from regions.

    Flat regions (floors) are added with :meth:`add_region` and joined by inclined
    connectors (stairs, ramps) with :meth:`connect_regions`. :meth:`build` creates the
    :class:`~jupedsim.Geometry` that is passed to :class:`~jupedsim.Simulation`:

    .. code:: python

        geo_builder = jps.GeometryBuilder()
        room = geo_builder.add_region(
            boundary=[(0, 0), (10, 0), (10, 10), (0, 10)], height=0.0
        )
        simulation = jps.Simulation(
            model=jps.CollisionFreeSpeedModel(), geometry=geo_builder.build()
        )
    """
    def __init__(self) -> None: ...
    @typing.overload
    def add_region(
        self,
        *,
        polygon: shapely.Polygon,
        height: typing.SupportsFloat | typing.SupportsIndex,
        name: str = "",
    ) -> Region: ...
    @typing.overload
    def add_region(
        self,
        *,
        boundary: collections.abc.Sequence[tuple[float, float]],
        holes: collections.abc.Sequence[
            collections.abc.Sequence[tuple[float, float]]
        ] = [],
        height: typing.SupportsFloat | typing.SupportsIndex,
        name: str = "",
    ) -> Region:
        """
        Add a flat region.

        The region is given either as ``polygon`` or as ``boundary`` with optional
        ``holes``. Rings are closed automatically; repeating the first point at the end
        is optional.

        Args:
            polygon: Walkable area of the region; its interiors become holes.
            boundary: Points of the outer boundary.
            holes: Point lists of the holes, each strictly inside the boundary.
            height: Height (z coordinate) of the region [m].
            name: Unique among the regions of the geometry, unless empty, which
                means no name. Used in :meth:`~jupedsim.Geometry.region` and in
                messages.

        Returns:
            Handle to the new region.

        Raises:
            SimulationError: If the boundary or a hole is not simple or has fewer than
                three distinct points, a hole does not lie strictly inside the boundary
                or overlaps or touches another hole, walls of the region come closer
                than 2.5 cm to each other, a coordinate or the height is not finite
                or larger than 100 km in magnitude, or the region overlaps or touches a
                region at the same height, or overlaps one less than 1.5 m above or
                below it, or the name is already used.
        """
    def build(self) -> Geometry:
        """
        Create the geometry from the regions and connectors added so far.

        After success, the builder cannot be used any more, and its region handles
        refer to the geometry; after an error, it is left unchanged.

        Returns:
            The :class:`~jupedsim.Geometry` to pass to :class:`~jupedsim.Simulation`.

        Raises:
            SimulationError: If no region was added, two vertices of different
                regions are closer than 2.5 cm, or the regions do not form one
                connected walkable surface without parts passing through each other.
                Regions cannot be removed; where fixing the error needs that, add the
                geometry to a new builder.
        """
    def connect_regions(
        self,
        *,
        from_region: Region,
        from_edge: tuple[tuple[float, float], tuple[float, float]],
        to_region: Region,
        to_edge: tuple[tuple[float, float], tuple[float, float]],
        name: str = "",
    ) -> Region:
        """
        Join two regions by a connector, e.g. a stair or a ramp.

        The connector is the planar quadrilateral spanned by one edge of each region.
        It is a region of its own and cannot be connected again. Unlike
        :meth:`add_region`, it does not check the headroom to other regions; only
        :meth:`build` rejects a connector that passes through another region.

        Args:
            from_region: The first region.
            from_edge: Edge of the first region's boundary or of one of its holes,
                given by its two end points.
            to_region: The second region.
            to_edge: Edge of the second region's boundary or of one of its holes.
            name: Unique among the regions of the geometry, unless empty, which
                means no name.

        Returns:
            Handle to the connector region.

        Raises:
            SimulationError: If a region belongs to another builder or is a connector,
                both regions are the same, an edge is not an edge of its region or
                already carries a connector, the connector is not simple in the (x, y)
                plane, does not lie outside of both regions, is not planar (the edges of
                regions at different heights must be parallel), is too steep to walk, or
                its walls come closer than 2.5 cm to each other, or the name is already
                used.
        """

def _leave_all_to_workers(all: bool, /) -> None: ...
def disable_tracing() -> None:
    """
    Disable the profiler.

    The recorded trace is discarded; use :func:`dump_traces` to keep it.
    """

def dump_traces(filename: str) -> None:
    """
    Dump traces to file.

    Stops the tracing session, saves the trace to ``filename`` and resets
    the profiler so a new session can be started with
    :func:`enable_tracing`. Writes nothing if tracing is not enabled. If
    the trace cannot be saved, the trace is lost and the failure is
    reported through the error callback (see :func:`set_error_callback`);
    without one the failure is silent.

    Args:
        filename: Path of the trace file to write.
    """

def enable_tracing() -> None:
    """
    Enable the profiler.

    Starts a tracing session that records events from the simulator core and
    from Python into a temporary trace file. Does nothing if the profiler
    is already enabled.
    """

def end_trace_event() -> None:
    """
    Ends the last started trace event on the calling thread.
    """

def get_build_info() -> BuildInfo:
    """
    Get build information about jupedsim.

    The received :class:`BuildInfo` is printable, e.g.

    .. code:: python

        print(get_build_info())

    This will display a human-readable string stating
    basic information about this library.

    Returns:
        Build information of this module.
    """

def is_tracing_enabled() -> bool:
    """
    Check if the profiler is enabled.

    Returns:
        ``True`` while a tracing session is running.
    """

def make_naive_boundary_index(geometry: Geometry, /) -> BoundaryIndex: ...
def make_portal_boundary_index(geometry: Geometry, /) -> BoundaryIndex: ...
def set_debug_callback(fn: collections.abc.Callable[[str], None]) -> None:
    """
    Set receiver for debug messages.

    Args:
        fn: Callable that receives each message as a string.
    """

def set_error_callback(fn: collections.abc.Callable[[str], None]) -> None:
    """
    Set receiver for error messages.

    Args:
        fn: Callable that receives each message as a string.
    """

def set_info_callback(fn: collections.abc.Callable[[str], None]) -> None:
    """
    Set receiver for info messages.

    Args:
        fn: Callable that receives each message as a string.
    """

def set_warning_callback(fn: collections.abc.Callable[[str], None]) -> None:
    """
    Set receiver for warning messages.

    Args:
        fn: Callable that receives each message as a string.
    """

def start_trace_event(name: str) -> None:
    """
    Starts a named trace event.

    Close it with :func:`end_trace_event`; events nest.

    Args:
        name: Name of the trace event.
    """
