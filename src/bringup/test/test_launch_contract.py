"""Check that the launch contract exposes and forwards VIO settings."""

import ast
from pathlib import Path

LAUNCH_DIR = Path(__file__).resolve().parents[2] / "bringup/launch"


def _names(tree, call_name, position=0):
    names = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        function = node.func
        target = function.id if isinstance(function, ast.Name) else (
            function.attr if isinstance(function, ast.Attribute) else None)
        if target != call_name:
            continue
        if len(node.args) <= position:
            continue
        argument = node.args[position]
        if isinstance(argument, ast.Constant) and isinstance(argument.value, str):
            names.add(argument.value)
        elif isinstance(argument, ast.JoinedStr):
            names.add("<f-string>")
    return names


def _declared_arguments(tree):
    return _names(tree, "DeclareLaunchArgument")


def _forwarded(source, name):
    """A declared argument is forwarded when its literal appears again.

    Forwarding happens inside dict comprehensions over tuples of parameter names,
    so an AST search for LaunchConfiguration("name") cannot see it.
    """
    return source.count(f'"{name}"') >= 2


def test_vio_parameters_are_reachable_from_the_launch_file():
    source = (LAUNCH_DIR / "vio_las2_mapping_launch.py").read_text(encoding="utf-8")
    declared = _declared_arguments(ast.parse(source))
    expected = {
        "propagation_max_age_ms", "rotation_bridge_enabled", "separate_stereo_ingress",
        "aliked_query_topic", "aliked_query_min_features", "aliked_query_max_features",
        "aliked_query_wait_ms", "aliked_query_cache_seconds", "aliked_query_cache_size",
    }
    assert not (expected - declared), f"not declared: {sorted(expected - declared)}"
    not_forwarded = {name for name in expected if not _forwarded(source, name)}
    assert not not_forwarded, f"declared but never forwarded: {sorted(not_forwarded)}"


def test_every_declared_argument_is_forwarded():
    """A settled launch file should not carry arguments nobody consumes."""
    source = (LAUNCH_DIR / "vio_las2_mapping_launch.py").read_text(encoding="utf-8")
    declared = _declared_arguments(ast.parse(source))
    unused = {name for name in declared
              if not name.startswith("_") and not _forwarded(source, name)}
    assert not unused, f"declared but unused: {sorted(unused)}"
