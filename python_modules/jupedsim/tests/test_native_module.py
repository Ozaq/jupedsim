# SPDX-License-Identifier: LGPL-3.0-or-later
import ast
import inspect
from pathlib import Path

import jupedsim.pyjupedsim as native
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
        Path(native.__file__).with_name("pyjupedsim.pyi").read_text()
    )
    documented = dict(_documented(stubs))
    assert documented
    for path, doc in documented.items():
        described = native
        for name in path:
            described = getattr(described, name)
        assert inspect.getdoc(described) == doc, ".".join(path)
