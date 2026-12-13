# SPDX-License-Identifier: LGPL-3.0-or-later
"""Shows from which length on agents see through a wall on a grid line.

The C++ divides by zero for a wall exactly on a multiple of 4 m and sorts the
result, see C10 in RUST-PORT-LOG.md. How long a wall has to be to get a gap
depends on the sort function of the standard library.
"""

import dataclasses

import jupedsim as jps


@dataclasses.dataclass(kw_only=True, frozen=True)
class State:
    pass


class Probe(jps.CustomOperationalModel):
    """Notes whether the agents see a point behind the wall."""

    def __init__(self):
        super().__init__()
        self.sees_through = []

    def compute_next_state(self, state, step):
        self.sees_through.append(step.no_geometry_between((6.0, 0.0)))
        return State(), (0.0, 0.0)


def gaps(x, length):
    top = 20 + length
    builder = jps.GeometryBuilder()
    region = builder.add_region(
        boundary=[(0, 0), (80, 0), (80, top + 20), (0, top + 20)],
        holes=[[(x, 20), (x + 4, 20), (x + 4, top), (x, top)]],
        height=0.0,
    )
    probe = Probe()
    simulation = jps.Simulation(model=probe, geometry=builder.build(), dt=0.05)
    ys = range(21, top)
    for y in ys:
        place = region.at(x - 1.0, y)
        simulation.add_agent(place, steer_to=place, state=State())
    simulation.iterate()
    return [y for y, sees in zip(ys, probe.sees_through) if sees]


def main():
    print(jps.get_build_info())
    for x in (40.0, 41.0):
        lengths = range(8, 601, 4)
        found = {length: gaps(x, length) for length in lengths}
        found = {length: ys for length, ys in found.items() if ys}
        print(f"obstacle from x = {x}: {len(found)} of {len(lengths)} lengths")
        for length, ys in list(found.items())[:5]:
            print(f"  {length} m long: seen through at y = {ys}")


if __name__ == "__main__":
    main()
