# SPDX-License-Identifier: LGPL-3.0-or-later
import re

from mypy import stubtest

MODULE = "jupedsim.pyjupedsim"

# Every bound class has metaclass pybind11_builtins.pybind11_type, which the
# stubs do not declare.
CLASSES = [
    "AgentStep",
    "AgentView",
    "AnticipationVelocityModel",
    "AnticipationVelocityModelState",
    "BoundaryIndex",
    "BuildInfo",
    "CollisionFreeSpeedModelTordeux2016",
    "CollisionFreeSpeedModelTordeux2016State",
    "CollisionFreeSpeedModel",
    "CollisionFreeSpeedModelState",
    "MotivationCollisionFreeSpeedModel",
    "MotivationCollisionFreeSpeedModelState",
    "FloorfieldOptions",
    "GeneralizedCentrifugalForceModel",
    "GeneralizedCentrifugalForceModelState",
    "Geometry",
    "GeometryBuilder",
    "Location",
    "NeighborView",
    "OperationalModel",
    "Polygon2D",
    "Region",
    "SocialForceModel",
    "SocialForceModelState",
    "SpeedGrid",
    "SurfaceMeshShortestPathRoutingEngine",
    "TravelTimeGrid",
    "WallView",
    "WarpDriverModel",
    "WarpDriverModelState",
    "_Agent",
    "_CustomModelState",
    "_FixedTransitionDescription",
    "_LeastTargetedTransitionDescription",
    "_PythonModel",
    "_RoundRobinTransitionDescription",
    "_Simulation",
]


def test_native_stubs_match_runtime(tmp_path, capsys):
    entries = [f"{MODULE}.{c}" for c in CLASSES]
    allowlist = tmp_path / "allowlist.txt"
    allowlist.write_text("\n".join(re.escape(e) for e in entries))
    options = stubtest.parse_options([MODULE, "--allowlist", str(allowlist)])
    rc = stubtest.test_stubs(options)
    assert rc == 0, capsys.readouterr().out
