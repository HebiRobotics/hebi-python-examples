"""Regression tests for Issue #29: pass mkdirs=True when calling start_log with a directory."""

import ast

from conftest import REPO_ROOT


def test_start_log_passes_mkdirs_true():
    """Every start_log call specifying a directory should pass mkdirs=True."""
    missing = []
    for path in sorted(REPO_ROOT.rglob("*.py")):
        if path.parent.name == "tests":
            continue
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and node.func.attr == "start_log"
                and (node.args or any(kw.arg == "dir" for kw in node.keywords))
            ):
                has_mkdirs_true = any(
                    kw.arg == "mkdirs" and isinstance(kw.value, ast.Constant) and kw.value.value is True for kw in node.keywords
                )
                if not has_mkdirs_true:
                    missing.append(f"{path.relative_to(REPO_ROOT)}:{node.lineno}")
    assert not missing, f"start_log calls missing mkdirs=True: {missing}"
