#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Golden-trajectory harness for the Rust port of JuPedSim.

Records what a build of the ``jupedsim`` Python API does in a fixed set of
deterministic scenarios (every agent, every iteration, as exact float bits) and
a set of seeded API queries (results and error texts), and compares two such
recordings bit by bit.

    python golden.py list
    python golden.py record --out cpp.npz [--only PATTERN ...] [--jobs N]
                            [--worker-count N]
    python golden.py compare cpp.npz rust.npz

Only the public Python API is used. Which build is recorded is decided by
PYTHONPATH, see README.md. Every scenario is recorded in a fresh child
process, so process-wide counters (agent, target and route ids) start at the
same value for every scenario, whatever else is run before or beside it.
"""

from __future__ import annotations

import argparse
import base64
import dataclasses
import fnmatch
import json
import os
import platform
import re
import subprocess
import sys
import tempfile
import time
import traceback
import types
import zlib
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any

import numpy as np

FORMAT_VERSION = 1

# --------------------------------------------------------------------------
# Scenario registry
# --------------------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class Scenario:
    name: str
    group: str
    fn: Callable[[Ctx], None]
    description: str
    # Full per-agent state is recorded every `stride` iterations, positions
    # every iteration (only if stride > 1, otherwise they are part of it).
    stride: int = 1


SCENARIOS: list[Scenario] = []


def scenario(name: str, group: str, description: str, *, stride: int = 1):
    def register(fn):
        if any(s.name == name for s in SCENARIOS):
            raise RuntimeError(f"duplicate scenario {name}")
        SCENARIOS.append(Scenario(name, group, fn, description, stride))
        return fn

    return register


# --------------------------------------------------------------------------
# Exact value encoding for query logs
# --------------------------------------------------------------------------


def _jps():
    import jupedsim as jps

    return jps


def enc(v: Any) -> Any:
    """Encode a value as JSON data in which floats are exact."""
    jps = _jps()
    if v is None or isinstance(v, bool):
        return v
    if isinstance(v, str):
        return _ADDRESS.sub("0xADDR", v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        return {"f": float(v).hex()}
    if isinstance(v, np.ndarray):
        a = np.ascontiguousarray(v)
        return {
            "nd": a.dtype.str,
            "shape": list(a.shape),
            "b": base64.b64encode(a.tobytes()).decode("ascii"),
        }
    if isinstance(v, (tuple, list)):
        return [enc(x) for x in v]
    if isinstance(v, dict):
        return {"d": [[enc(k), enc(x)] for k, x in v.items()]}
    if isinstance(v, jps.Location):
        return {
            "loc": [enc(v.x), enc(v.y), enc(v.z), v.region_id],
        }
    if isinstance(v, jps.Region):
        return {"region": [v.id, v.name]}
    if isinstance(v, jps.Agent):
        return {"agent": v.id}
    if isinstance(v, jps.RouteTarget):
        return {"target": v.id}
    if isinstance(v, jps.Route):
        return {"route": v.id}
    if isinstance(v, jps.WallView):
        return {
            "wall": [
                enc(v.segment),
                enc(v.closest_point),
                enc(v.distance),
                enc(v.normal),
            ]
        }
    if isinstance(v, jps.NeighborView):
        return {"neighbor": enc(v.relative_position)}
    if isinstance(v, (jps.TravelTimeGrid, jps.SpeedGrid)):
        out = {
            "grid": type(v).__name__,
            "cell_size": enc(v.cell_size),
            "extent": enc(v.extent),
            "origin": enc(v.origin),
            "width": v.width,
            "height": v.height,
            "values": enc(v.values),
        }
        if isinstance(v, jps.TravelTimeGrid):
            out["directions"] = enc(v.directions)
        else:
            out["cell_centers"] = enc(v.cell_centers)
        return out
    if dataclasses.is_dataclass(v) and not isinstance(v, type):
        return {
            "dc": type(v).__name__,
            "fields": [
                [f.name, enc(getattr(v, f.name))] for f in dataclasses.fields(v)
            ],
        }
    if isinstance(v, (types.FunctionType, types.BuiltinFunctionType, type)):
        return {"obj": repr(v)}
    fields: list[tuple[str, Any]] = []
    flatten(v, "", fields)
    return {
        "obj": f"{type(v).__module__}.{type(v).__qualname__}",
        "fields": [[n, enc(x)] for n, x in fields],
    }


_ADDRESS = re.compile(r"0x[0-9a-fA-F]{6,}")


def enc_exception(e: BaseException) -> dict:
    """Type, bases, message and args of an exception.

    The only normalization: addresses in ``<... object at 0x...>`` become
    ``0xADDR``, they differ from process to process.
    """
    cls = type(e)
    return {
        "error": [
            f"{cls.__module__}.{cls.__qualname__}",
            [c.__name__ for c in cls.__mro__],
            _ADDRESS.sub("0xADDR", str(e)),
            _ADDRESS.sub("0xADDR", repr(e.args)),
        ]
    }


# --------------------------------------------------------------------------
# Flattening of model states into numeric columns
# --------------------------------------------------------------------------


def flatten(obj: Any, prefix: str, out: list[tuple[str, Any]]) -> None:
    """Append (column name, number) for every numeric field of ``obj``."""
    if isinstance(obj, (bool, int, float, np.integer, np.floating)):
        out.append((prefix, obj))
    elif isinstance(obj, (tuple, list)):
        for i, x in enumerate(obj):
            flatten(x, f"{prefix}[{i}]", out)
    elif isinstance(obj, np.ndarray):
        for i, x in enumerate(obj.ravel().tolist()):
            flatten(x, f"{prefix}[{i}]", out)
    elif isinstance(obj, str) or obj is None:
        return
    elif dataclasses.is_dataclass(obj) and not isinstance(obj, type):
        for f in dataclasses.fields(obj):
            flatten(getattr(obj, f.name), f"{prefix}.{f.name}", out)
    else:
        for name in dir(obj):
            if name.startswith("_"):
                continue
            value = getattr(obj, name)
            if callable(value):
                continue
            flatten(value, f"{prefix}.{name}", out)


def _num(v: Any) -> float:
    return float(v)


def _kind(v: Any) -> str:
    return "f" if isinstance(v, (float, np.floating)) else "i"


# --------------------------------------------------------------------------
# Recording context
# --------------------------------------------------------------------------

AGENT_BASE_COLS = [
    "iteration",
    "agent",
    "x",
    "y",
    "z",
    "region",
    "route_orientation[0]",
    "route_orientation[1]",
    "leaving",
    "route",
    "target",
    "target_x",
    "target_y",
    "target_z",
    "target_region",
]
AGENT_BASE_KINDS = "iifffiffiiifffi"  # one letter per base column
POS_COLS = ["iteration", "agent", "x", "y", "z", "region"]
POS_KINDS = "iifffi"
ITER_COLS = ["iteration", "agent_count", "elapsed_time", "iterations_done"]
ITER_KINDS = "iifi"
EVENT_COLS = [
    "iteration",
    "kind",  # 0 reached target, 1 removed
    "agent",
    "target",
    "time",
    "x",
    "y",
    "z",
    "region",
    "target_x",
    "target_y",
    "target_z",
]
EVENT_KINDS = "iiiiffffifff"


def _f64_bits(rows: list[list[float]], ncols: int) -> np.ndarray:
    if not rows:
        return np.zeros((0, ncols), dtype=np.uint64)
    return np.asarray(rows, dtype=np.float64).view(np.uint64)


class Ctx:
    """Collects everything one scenario does; passed to scenario functions."""

    def __init__(self, sc: Scenario, worker_count: int = 0):
        self.sc = sc
        self.worker_count = worker_count
        self.sim = None
        self.stride = sc.stride
        self._base: dict[str, int | None] = {
            "agent": None,
            "target": None,
            "route": None,
        }
        self._agent_cols: list[str] | None = None
        self._agent_kinds: str | None = None
        self._agents: list[list[float]] = []
        self._pos: list[list[float]] = []
        self._iters: list[list[float]] = []
        self._events: list[list[float]] = []
        self._log: list[Any] = []
        self._dirty = True
        self._seen_reached = 0
        self._last = (-1, -1, 0.0)
        self.iterate_s = 0.0
        self.error = ""
        self._t0 = time.perf_counter()

    # ---- ids relative to the first one of the scenario -------------------
    def rel(self, kind: str, ident: int | None) -> int:
        if ident is None:
            return -1
        base = self._base[kind]
        return int(ident) - (base if base is not None else 0)

    def _set_base(self, kind: str, ident: int) -> None:
        if self._base[kind] is None:
            self._base[kind] = int(ident)

    # ---- construction helpers --------------------------------------------
    def make_sim(self, **kw):
        jps = _jps()
        # Builds without workers can be recorded, too.
        if self.worker_count:
            kw["worker_count"] = self.worker_count
        self.sim = jps.Simulation(**kw)
        return self.sim

    def add_agent(self, location, **kw):
        a = self.sim.add_agent(location, **kw)
        self._set_base("agent", a.id)
        self._dirty = True
        self._drain_reached()
        return a

    def add_target(self, description, *, name=""):
        t = self.sim.add_target(description, name=name)
        self._set_base("target", t.id)
        return t

    def add_route(self, transitions, *, name=""):
        r = self.sim.add_route(transitions, name=name)
        self._set_base("route", r.id)
        return r

    # ---- logging of query results ----------------------------------------
    def log(self, label: str, value: Any) -> None:
        self._log.append([label, enc(value)])

    def call(self, label: str, fn: Callable, *args, **kw) -> Any:
        """Log the result of ``fn(*args)``, or the exception it raises."""
        try:
            result = fn(*args, **kw)
        except (Exception, SystemExit) as e:
            self._log.append([label, enc_exception(e)])
            return None
        self._log.append([label, enc(result)])
        return result

    # ---- stepping and recording --------------------------------------------
    def iterate(self, n: int = 1) -> None:
        sim = self.sim
        for _ in range(n):
            if self._dirty:
                self._snapshot(force=True)
                self._dirty = False
            t = time.perf_counter()
            sim.iterate()
            self.iterate_s += time.perf_counter() - t
            self._seen_reached = 0
            self._drain_reached()
            self._drain_removed()
            self._snapshot()
        self._dirty = False

    def _drain_reached(self) -> None:
        sim = self.sim
        records = sim.reached_targets()
        jps = _jps()
        it = sim.iteration_count()
        for r in records[self._seen_reached :]:
            if isinstance(r.target, jps.RouteTarget):
                tid = self.rel("target", r.target.id)
                tl = (0.0, 0.0, 0.0)
            else:
                tid = -1
                tl = (r.target.x, r.target.y, r.target.z)
            self._events.append(
                [
                    it,
                    0,
                    self.rel("agent", r.agent_id),
                    tid,
                    r.time,
                    r.location.x,
                    r.location.y,
                    r.location.z,
                    r.location.region_id,
                    *tl,
                ]
            )
        self._seen_reached = len(records)

    def _drain_removed(self) -> None:
        sim = self.sim
        it = sim.iteration_count()
        for r in sim.removed_agents():
            tid = -1 if r.exit is None else self.rel("target", r.exit.id)
            self._events.append(
                [
                    it,
                    1,
                    self.rel("agent", r.agent_id),
                    tid,
                    r.time,
                    0.0,
                    0.0,
                    0.0,
                    0,
                    0.0,
                    0.0,
                    0.0,
                ]
            )

    def snapshot(self) -> None:
        """Record the current state (done automatically around iterate)."""
        self._snapshot(force=True)
        self._dirty = False

    def _snapshot(self, force: bool = False) -> None:
        sim = self.sim
        it = sim.iteration_count()
        ids, xyz, regs = sim.agent_locations()
        order = np.argsort(ids, kind="stable")
        self._iters.append(
            [it, sim.agent_count(), sim.elapsed_time(), it],
        )
        self._last = (sim.agent_count(), it, sim.elapsed_time())
        if self.stride > 1:
            for k in order:
                self._pos.append(
                    [
                        it,
                        self.rel("agent", int(ids[k])),
                        xyz[k, 0],
                        xyz[k, 1],
                        xyz[k, 2],
                        int(regs[k]),
                    ]
                )
        if self.stride > 1 and not force and it % self.stride != 0:
            return
        jps = _jps()
        for k in order:
            aid = int(ids[k])
            a = sim.agent(aid)
            loc = a.location
            ro = a.route_orientation
            route = a.route
            tgt = a.current_target
            if isinstance(tgt, jps.RouteTarget):
                tid = self.rel("target", tgt.id)
                tl = (0.0, 0.0, 0.0, 0)
            else:
                tid = -1
                tl = (tgt.x, tgt.y, tgt.z, tgt.region_id)
            row: list[float] = [
                it,
                self.rel("agent", aid),
                loc.x,
                loc.y,
                loc.z,
                loc.region_id,
                ro[0],
                ro[1],
                1 if a.leaving else 0,
                -1 if route is None else self.rel("route", route.id),
                tid,
                tl[0],
                tl[1],
                tl[2],
                tl[3],
            ]
            fields: list[tuple[str, Any]] = []
            flatten(a.state, "state", fields)
            names = [n for n, _ in fields]
            if self._agent_cols is None:
                self._agent_cols = AGENT_BASE_COLS + names
                self._agent_kinds = AGENT_BASE_KINDS + "".join(
                    _kind(v) for _, v in fields
                )
            elif self._agent_cols[len(AGENT_BASE_COLS) :] != names:
                raise RuntimeError(
                    "state fields of agents differ: "
                    f"{self._agent_cols[len(AGENT_BASE_COLS) :]} vs {names}"
                )
            row.extend(_num(v) for _, v in fields)
            self._agents.append(row)

    # ---- result ----------------------------------------------------------------
    def finish(self) -> dict[str, np.ndarray]:
        if self.sim is not None and self._dirty and not self.error:
            try:
                self._snapshot(force=True)
            except Exception:
                pass
        n = self.sc.name
        cols = self._agent_cols or AGENT_BASE_COLS
        kinds = self._agent_kinds or AGENT_BASE_KINDS
        final = [-1, -1]
        elapsed = None
        if self.sim is not None:
            try:
                final = [self.sim.agent_count(), self.sim.iteration_count()]
                elapsed = self.sim.elapsed_time()
            except Exception:
                final = [self._last[0], self._last[1]]
                elapsed = self._last[2]
        out: dict[str, np.ndarray] = {
            f"{n}::agents": _f64_bits(self._agents, len(cols)),
            f"{n}::agent_cols": _str_array(cols),
            f"{n}::agent_kinds": _str_array([kinds]),
            f"{n}::pos": _f64_bits(self._pos, len(POS_COLS)),
            f"{n}::iters": _f64_bits(self._iters, len(ITER_COLS)),
            f"{n}::events": _f64_bits(self._events, len(EVENT_COLS)),
            f"{n}::log": _blob(
                "\n".join(
                    json.dumps(e, separators=(",", ":")) for e in self._log
                )
            ),
            f"{n}::error": _blob(self.error),
            f"{n}::final": np.asarray(final, dtype=np.int64),
            f"time::{n}": np.asarray(
                [self.iterate_s, time.perf_counter() - self._t0],
                dtype=np.float64,
            ),
        }
        if elapsed is not None:
            out[f"{n}::final_elapsed"] = np.asarray(
                [elapsed], dtype=np.float64
            ).view(np.uint64)
        return out


def _str_array(items: list[str]) -> np.ndarray:
    return np.asarray(items, dtype=np.str_)


def _blob(text: str) -> np.ndarray:
    return np.frombuffer(zlib.compress(text.encode("utf-8")), dtype=np.uint8)


def _unblob(a: np.ndarray) -> str:
    return zlib.decompress(a.tobytes()).decode("utf-8")


# --------------------------------------------------------------------------
# Running scenarios
# --------------------------------------------------------------------------


def run_scenario_here(name: str, worker_count: int) -> dict[str, np.ndarray]:
    sc = next(s for s in SCENARIOS if s.name == name)
    ctx = Ctx(sc, worker_count)
    try:
        sc.fn(ctx)
    except Exception as e:
        traceback.print_exc()
        ctx.error = f"{type(e).__module__}.{type(e).__qualname__}: {e}"
    return ctx.finish()


def build_meta() -> dict:
    jps = _jps()
    info = jps.get_build_info()
    return {
        "format": FORMAT_VERSION,
        "library_version": info.library_version,
        "git_commit_hash": info.git_commit_hash,
        "git_branch": info.git_branch,
        "compiler": info.compiler,
        "compiler_version": info.compiler_version,
        "jupedsim_module": jps.__file__,
        "python": sys.version.split()[0],
        "numpy": np.__version__,
        "platform": platform.platform(),
    }


def select(patterns: list[str] | None) -> list[Scenario]:
    if not patterns:
        return list(SCENARIOS)
    chosen = [
        s
        for s in SCENARIOS
        if any(fnmatch.fnmatchcase(s.name, p) or s.group == p for p in patterns)
    ]
    if not chosen:
        raise SystemExit(f"no scenario matches {patterns}; see `list`")
    return chosen


def cmd_list(args) -> int:
    width = max(len(s.name) for s in SCENARIOS)
    for s in SCENARIOS:
        print(f"{s.name:<{width}}  {s.group:<9} {s.description}")
    print(f"{len(SCENARIOS)} scenarios")
    return 0


def _run_child(
    name: str, tmp: str, worker_count: int
) -> tuple[str, dict | None, str, float]:
    out = os.path.join(tmp, name.replace("/", "_") + ".npz")
    t = time.perf_counter()
    proc = subprocess.run(
        [
            sys.executable,
            "-W",
            "ignore",
            os.path.abspath(__file__),
            "_child",
            name,
            out,
            str(worker_count),
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=os.environ.copy(),
    )
    wall = time.perf_counter() - t
    if proc.returncode != 0 or not os.path.exists(out):
        msg = f"child process failed with exit code {proc.returncode}"
        return name, None, msg + "\n" + proc.stderr[-2000:], wall
    with np.load(out) as z:
        data = {k: z[k] for k in z.files}
    return name, data, proc.stderr, wall


def cmd_record(args) -> int:
    scenarios = select(args.only)
    meta = build_meta()
    print(
        f"recording {len(scenarios)} scenarios with jupedsim "
        f"{meta['library_version']} ({meta['git_commit_hash'][:10]}) from "
        f"{meta['jupedsim_module']}"
    )
    results: dict[str, np.ndarray] = {}
    failed = 0
    t0 = time.perf_counter()
    with tempfile.TemporaryDirectory() as tmp:
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for name, data, stderr, wall in pool.map(
                lambda s: _run_child(s.name, tmp, args.worker_count), scenarios
            ):
                if data is None:
                    failed += 1
                    print(f"  {name:<44} CRASHED ({wall:6.1f}s)\n{stderr}")
                    data = _crash_record(name, stderr)
                else:
                    err = _unblob(data[f"{name}::error"])
                    t = data[f"time::{name}"]
                    state = f"ERROR {err}" if err else "ok"
                    if err:
                        failed += 1
                    n_it = int(data[f"{name}::final"][1])
                    print(
                        f"  {name:<44} {state}  iterate {t[0]:7.2f}s "
                        f"total {t[1]:7.2f}s  {n_it} its"
                    )
                    if err and stderr:
                        print(stderr)
                results.update(data)
    results["meta"] = _blob(json.dumps(meta))
    results["order"] = _blob(json.dumps([s.name for s in scenarios]))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(out, **results)
    print(
        f"wrote {out} ({out.stat().st_size / 1e6:.1f} MB) in "
        f"{time.perf_counter() - t0:.1f}s; {failed} scenario(s) with errors"
    )
    return 1 if failed else 0


def _crash_record(name: str, message: str) -> dict[str, np.ndarray]:
    empty = np.zeros((0, 1), dtype=np.uint64)
    return {
        f"{name}::error": _blob("CRASH " + message.splitlines()[0]),
        f"{name}::agents": empty,
        f"{name}::agent_cols": _str_array(AGENT_BASE_COLS),
        f"{name}::agent_kinds": _str_array([AGENT_BASE_KINDS]),
        f"{name}::pos": empty,
        f"{name}::iters": empty,
        f"{name}::events": empty,
        f"{name}::log": _blob(""),
        f"{name}::final": np.asarray([-1, -1], dtype=np.int64),
        f"time::{name}": np.asarray([0.0, 0.0]),
    }


def cmd_child(args) -> int:
    data = run_scenario_here(args.name, args.worker_count)
    np.savez(args.out, **data)
    return 0


# --------------------------------------------------------------------------
# Comparison
# --------------------------------------------------------------------------


def _ordered(u: np.ndarray) -> np.ndarray:
    i = u.view(np.int64)
    return np.where(i < 0, np.iinfo(np.int64).min - i, i)


def ulp_distance(a: int, b: int) -> int | None:
    """ULP distance of two float64 bit patterns; None if either is NaN."""
    fa = np.uint64(a).view(np.float64)
    fb = np.uint64(b).view(np.float64)
    if np.isnan(fa) or np.isnan(fb):
        return None
    oa = int(_ordered(np.asarray([a], dtype=np.uint64))[0])
    ob = int(_ordered(np.asarray([b], dtype=np.uint64))[0])
    return abs(oa - ob)


def _bits_to_float(u: int) -> float:
    return float(np.uint64(u).view(np.float64))


def _fmt_value(bits: int, kind: str) -> str:
    f = _bits_to_float(bits)
    if kind == "i":
        return f"{f:.0f}"
    return f"{f!r} (0x{bits:016x})"


class Diff:
    def __init__(self):
        self.lines: list[str] = []

    def add(self, text: str) -> None:
        self.lines.append(text)

    def __bool__(self) -> bool:
        return bool(self.lines)


def compare_matrix(
    label: str,
    a: np.ndarray,
    b: np.ndarray,
    cols: list[str],
    kinds: str,
    diff: Diff,
    stats: dict,
    key_cols: int = 2,
) -> None:
    """Compare two uint64 matrices of float bits, row by row."""
    if a.shape == b.shape and np.array_equal(a, b):
        return
    n = min(len(a), len(b))
    if a.shape[1:] != b.shape[1:]:
        diff.add(f"{label}: shape {a.shape} vs {b.shape}")
        return
    ka, kb = a[:n, :key_cols], b[:n, :key_cols]
    bad = np.nonzero((ka != kb).any(axis=1))[0]
    if len(bad):
        i = int(bad[0])
        diff.add(
            f"{label}: row sets differ at row {i}: iteration "
            f"{_bits_to_float(int(a[i, 0])):.0f} agent "
            f"{_bits_to_float(int(a[i, 1])):.0f} (A) vs iteration "
            f"{_bits_to_float(int(b[i, 0])):.0f} agent "
            f"{_bits_to_float(int(b[i, 1])):.0f} (B); rows {len(a)} vs {len(b)}"
        )
        n = i
    elif len(a) != len(b):
        longer = a if len(a) > len(b) else b
        who = "A" if len(a) > len(b) else "B"
        diff.add(
            f"{label}: {who} has extra rows from row {n}: iteration "
            f"{_bits_to_float(int(longer[n, 0])):.0f} agent "
            f"{_bits_to_float(int(longer[n, 1])):.0f} ({len(a)} vs {len(b)} rows)"
        )
    ma, mb = a[:n], b[:n]
    ne = ma != mb
    if not ne.any():
        return
    rows, cs = np.nonzero(ne)
    r, c = int(rows[0]), int(cs[0])
    # first by row, then by column: np.nonzero is row-major sorted
    va, vb = int(ma[r, c]), int(mb[r, c])
    kind = kinds[c] if c < len(kinds) else "f"
    ulp = ulp_distance(va, vb) if kind == "f" else None
    diff.add(
        f"{label}: first difference at iteration "
        f"{_bits_to_float(int(ma[r, 0])):.0f}, agent "
        f"{_bits_to_float(int(ma[r, 1])):.0f}, field {cols[c]}: "
        f"A={_fmt_value(va, kind)} B={_fmt_value(vb, kind)}"
        + (f" ulp={ulp}" if kind == "f" else "")
    )
    fa = ma.view(np.float64)[ne]
    fb = mb.view(np.float64)[ne]
    with np.errstate(invalid="ignore"):
        dev = np.abs(fa - fb)
    dev = dev[~np.isnan(dev)]
    oa = _ordered(ma)[ne]
    ob = _ordered(mb)[ne]
    with np.errstate(over="ignore"):
        d = oa - ob
    # int64 wraps for huge distances (opposite signs): use floats there
    wrapped = ((oa ^ ob) & (oa ^ d)) < 0
    exact = np.abs(d).astype(np.float64)
    approx = np.abs(oa.astype(np.float64) - ob.astype(np.float64))
    max_ulp = float(np.max(np.where(wrapped, approx, exact)))
    n_vals = int(ne.sum())
    first_it = _bits_to_float(int(ma[r, 0]))
    diff.add(
        f"{label}: {n_vals} of {ma.size} values differ, in "
        f"{len(np.unique(rows))} rows and {len(np.unique(cs))} fields "
        f"({', '.join(cols[int(x)] for x in np.unique(cs)[:6])}"
        f"{', ...' if len(np.unique(cs)) > 6 else ''}); "
        f"max abs deviation {dev.max() if len(dev) else float('nan'):.6g}, "
        f"max ulp {max_ulp:.6g}"
    )
    stats["max_ulp"] = max(stats.get("max_ulp", 0.0), max_ulp)
    stats["max_abs"] = max(
        stats.get("max_abs", 0.0), float(dev.max()) if len(dev) else 0.0
    )
    stats.setdefault("first_it", first_it)
    stats["first_it"] = min(stats["first_it"], first_it)


def _first_json_diff(a: Any, b: Any, path: str) -> tuple[str, Any, Any] | None:
    if type(a) is not type(b):
        return path, a, b
    if isinstance(a, dict):
        if "nd" in a and "b" in a:
            if a["nd"] != b["nd"] or a["shape"] != b["shape"]:
                return path, f"{a['nd']}{a['shape']}", f"{b['nd']}{b['shape']}"
            if a["b"] == b["b"]:
                return None
            dt = np.dtype(a["nd"])
            xa = np.frombuffer(base64.b64decode(a["b"]), dtype=dt)
            xb = np.frombuffer(base64.b64decode(b["b"]), dtype=dt)
            idx = int(
                np.nonzero(
                    xa.view(np.uint8).reshape(len(xa), -1)
                    != xb.view(np.uint8).reshape(len(xb), -1)
                )[0][0]
            )
            ndi = np.unravel_index(idx, a["shape"]) if a["shape"] else ()
            return (
                f"{path}[{','.join(map(str, ndi))}]",
                xa[idx].item(),
                xb[idx].item(),
            )
        if "f" in a and len(a) == 1:
            if a["f"] == b["f"]:
                return None
            return path, a, b
        if a.keys() != b.keys():
            return path, sorted(a), sorted(b)
        for k in a:
            r = _first_json_diff(a[k], b[k], f"{path}.{k}")
            if r:
                return r
        return None
    if isinstance(a, list):
        for i, (x, y) in enumerate(zip(a, b)):
            r = _first_json_diff(x, y, f"{path}[{i}]")
            if r:
                return r
        if len(a) != len(b):
            return f"{path} (length)", len(a), len(b)
        return None
    if a != b:
        return path, a, b
    return None


def _show_leaf(v: Any) -> str:
    if isinstance(v, dict) and "f" in v and len(v) == 1:
        return f"{float.fromhex(v['f'])!r}"
    if isinstance(v, dict) and "error" in v:
        return f"error {v['error'][0]}: {v['error'][2]!r}"
    s = json.dumps(v)
    return s if len(s) < 200 else s[:200] + "..."


def _show_pair(a: Any, b: Any) -> tuple[str, str]:
    if (
        isinstance(a, str)
        and isinstance(b, str)
        and (len(a) > 120 or len(b) > 120)
    ):
        i = next(
            (k for k, (p, q) in enumerate(zip(a, b)) if p != q),
            min(len(a), len(b)),
        )
        lo = max(0, i - 40)
        return (
            f"{a[lo : i + 60]!r} (from char {lo})",
            f"{b[lo : i + 60]!r} (from char {lo})",
        )
    return _show_leaf(a), _show_leaf(b)


def _leaf_ulp(a: Any, b: Any) -> str:
    if (
        isinstance(a, dict)
        and isinstance(b, dict)
        and "f" in a
        and "f" in b
        and len(a) == len(b) == 1
    ):
        fa, fb = float.fromhex(a["f"]), float.fromhex(b["f"])
        ba = int(np.float64(fa).view(np.uint64))
        bb = int(np.float64(fb).view(np.uint64))
        u = ulp_distance(ba, bb)
        return f" ulp={u}"
    if isinstance(a, float) and isinstance(b, float):
        u = ulp_distance(
            int(np.float64(a).view(np.uint64)),
            int(np.float64(b).view(np.uint64)),
        )
        return f" ulp={u}"
    return ""


def compare_logs(a_text: str, b_text: str, diff: Diff, stats: dict) -> None:
    if a_text == b_text:
        return
    la = [json.loads(x) for x in a_text.split("\n")] if a_text else []
    lb = [json.loads(x) for x in b_text.split("\n")] if b_text else []
    n_diff = 0
    first = None
    for i, (x, y) in enumerate(zip(la, lb)):
        if x != y:
            n_diff += 1
            if first is None:
                first = i
    if first is None and len(la) != len(lb):
        diff.add(f"log: {len(la)} vs {len(lb)} entries")
        return
    if first is not None:
        x, y = la[first], lb[first]
        if x[0] != y[0]:
            diff.add(f"log: entry {first} labels differ: {x[0]!r} vs {y[0]!r}")
        else:
            d = _first_json_diff(x[1], y[1], "")
            path, va, vb = d if d else ("", x[1], y[1])
            sa, sb = _show_pair(va, vb)
            diff.add(
                f"log: first difference at entry {first} {x[0]!r}{path}: "
                f"A={sa} B={sb}{_leaf_ulp(va, vb)}"
            )
        diff.add(f"log: {n_diff} of {len(la)} entries differ")
    if len(la) != len(lb):
        diff.add(f"log: {len(la)} vs {len(lb)} entries")


def compare_scenario(za, zb, name: str, stats: dict) -> Diff:
    diff = Diff()
    ea, eb = _unblob(za[f"{name}::error"]), _unblob(zb[f"{name}::error"])
    if ea != eb:
        diff.add(f"error: A={ea!r} B={eb!r}")
    fa, fb = za[f"{name}::final"], zb[f"{name}::final"]
    if not np.array_equal(fa, fb):
        diff.add(
            f"final (agent count, iteration count): A={fa.tolist()} "
            f"B={fb.tolist()}"
        )
    cols_a = [str(c) for c in za[f"{name}::agent_cols"]]
    cols_b = [str(c) for c in zb[f"{name}::agent_cols"]]
    if cols_a != cols_b:
        diff.add(f"agent fields differ: A={cols_a} B={cols_b}")
    else:
        kinds = str(za[f"{name}::agent_kinds"][0])
        compare_matrix(
            "agents",
            za[f"{name}::agents"],
            zb[f"{name}::agents"],
            cols_a,
            kinds,
            diff,
            stats,
        )
    compare_matrix(
        "positions",
        za[f"{name}::pos"],
        zb[f"{name}::pos"],
        POS_COLS,
        POS_KINDS,
        diff,
        stats,
    )
    compare_matrix(
        "iterations",
        za[f"{name}::iters"],
        zb[f"{name}::iters"],
        ITER_COLS,
        ITER_KINDS,
        diff,
        stats,
        key_cols=1,
    )
    compare_matrix(
        "events (reached/removed)",
        za[f"{name}::events"],
        zb[f"{name}::events"],
        EVENT_COLS,
        EVENT_KINDS,
        diff,
        stats,
        key_cols=3,
    )
    key = f"{name}::final_elapsed"
    if (key in za.files) != (key in zb.files) or (
        key in za.files and not np.array_equal(za[key], zb[key])
    ):
        diff.add("final elapsed time differs")
    compare_logs(
        _unblob(za[f"{name}::log"]), _unblob(zb[f"{name}::log"]), diff, stats
    )
    return diff


def cmd_compare(args) -> int:
    za, zb = np.load(args.a), np.load(args.b)
    ma, mb = (json.loads(_unblob(z["meta"])) for z in (za, zb))
    print(f"A: {args.a}: {_meta_line(ma)}")
    print(f"B: {args.b}: {_meta_line(mb)}")
    oa = json.loads(_unblob(za["order"]))
    ob = json.loads(_unblob(zb["order"]))
    names = oa + [n for n in ob if n not in oa]
    if args.common:
        names = [n for n in names if n in oa and n in ob]
    n_ident = n_diff = 0
    timings = []
    width = max(len(n) for n in names)
    for name in names:
        if name not in oa or name not in ob:
            where = "B" if name not in oa else "A"
            print(f"{name:<{width}}  DIFFERENT: only recorded in {where}")
            n_diff += 1
            continue
        stats: dict = {}
        diff = compare_scenario(za, zb, name, stats)
        if diff:
            n_diff += 1
            print(f"{name:<{width}}  DIFFERENT")
            for line in diff.lines:
                print(f"    {line}")
            if stats:
                print(
                    f"    max deviation: {stats['max_abs']:.6g} absolute, "
                    f"{stats['max_ulp']:.6g} ulp"
                )
        else:
            n_ident += 1
            print(f"{name:<{width}}  identical")
        ta, tb = za[f"time::{name}"], zb[f"time::{name}"]
        timings.append((name, ta, tb))
    print(f"\n{n_ident} identical, {n_diff} different")
    if args.timings:
        print("\niterate wall-clock (s), not compared:")
        for name, ta, tb in timings:
            ratio = tb[0] / ta[0] if ta[0] > 0 else float("nan")
            print(
                f"  {name:<{width}} A {ta[0]:8.3f}  B {tb[0]:8.3f}  "
                f"B/A {ratio:6.2f}"
            )
        sa = sum(t[1][0] for t in timings)
        sb = sum(t[2][0] for t in timings)
        print(
            f"  {'total':<{width}} A {sa:8.3f}  B {sb:8.3f}  B/A {sb / sa:6.2f}"
        )
    return 1 if n_diff else 0


def _plain(v: Any) -> Any:
    """Decode the exact encoding of ``enc`` for printing."""
    if isinstance(v, dict):
        if set(v) == {"f"}:
            return float.fromhex(v["f"])
        if "nd" in v:
            a = np.frombuffer(base64.b64decode(v["b"]), dtype=np.dtype(v["nd"]))
            return a.reshape(v["shape"]).tolist()
        if "d" in v and len(v) == 1:
            return {json.dumps(_plain(k)): _plain(x) for k, x in v["d"]}
        return {k: _plain(x) for k, x in v.items()}
    if isinstance(v, list):
        return [_plain(x) for x in v]
    return v


def cmd_show(args) -> int:
    """Print the query log of one scenario of a recording."""
    z = np.load(args.file)
    text = _unblob(z[f"{args.name}::log"])
    for line in text.split("\n") if text else []:
        label, value = json.loads(line)
        if args.grep and args.grep not in label:
            continue
        out = json.dumps(_plain(value))
        print(
            f"{label}: {out if len(out) < args.width else out[: args.width] + '...'}"
        )
    return 0


def _meta_line(m: dict) -> str:
    return (
        f"jupedsim {m['library_version']} {m['git_commit_hash'][:10]} "
        f"{m['compiler']} {m['compiler_version']} python {m['python']} "
        f"numpy {m['numpy']}"
    )


def main(argv: list[str] | None = None) -> int:
    import golden_scenarios  # noqa: F401  (registers the scenarios)

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="list scenarios").set_defaults(fn=cmd_list)
    r = sub.add_parser("record", help="run the scenarios and store the bits")
    r.add_argument("--out", required=True, help="output .npz file")
    r.add_argument(
        "--only",
        action="append",
        metavar="NAME",
        help="scenario name, glob or group (repeatable); default: all",
    )
    r.add_argument(
        "--jobs",
        type=int,
        default=1,
        help="scenarios in parallel (wall-clock values get noisy)",
    )
    r.add_argument(
        "--worker-count",
        type=int,
        default=0,
        metavar="N",
        help="worker_count of the simulations; must not change the results",
    )
    r.set_defaults(fn=cmd_record)
    c = sub.add_parser("compare", help="compare two recordings bit by bit")
    c.add_argument("a")
    c.add_argument("b")
    c.add_argument(
        "--timings", action="store_true", help="also print wall-clock times"
    )
    c.add_argument(
        "--common",
        action="store_true",
        help="only compare scenarios recorded in both files",
    )
    c.set_defaults(fn=cmd_compare)
    sh = sub.add_parser("show", help="print the query log of a scenario")
    sh.add_argument("file")
    sh.add_argument("name")
    sh.add_argument("--grep", help="only labels containing this text")
    sh.add_argument("--width", type=int, default=240)
    sh.set_defaults(fn=cmd_show)
    ch = sub.add_parser("_child")
    ch.add_argument("name")
    ch.add_argument("out")
    ch.add_argument("worker_count", type=int)
    ch.set_defaults(fn=cmd_child)
    args = p.parse_args(argv)
    return args.fn(args)


if __name__ == "__main__":
    # Run the importable module, not __main__: golden_scenarios registers its
    # scenarios in the module "golden".
    import golden

    sys.exit(golden.main())
