"""Command-line config handling shared by the kit demos.

Each system a demo uses (a base, an arm, a camera mast, ...) gets its own
config file argument, so configs stay single-purpose and the command line
shows what's being combined. An argument is a path, or a file name found in
one of the demo's config directories (searched in order).
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import TYPE_CHECKING

import hebi

if TYPE_CHECKING:
    from collections.abc import Sequence


def _available(config_dirs: Sequence[str | Path]) -> str:
    names = sorted({p.name for d in config_dirs for p in Path(d).glob("*.cfg.yaml")})
    return ", ".join(names)


def config_arg_parser(description: str, *config_dirs: str | Path) -> argparse.ArgumentParser:
    """An ``ArgumentParser`` whose help lists the configs in ``config_dirs``. Add config arguments with ``add_config_argument``."""
    dirs = ", ".join(str(d) for d in config_dirs)
    return argparse.ArgumentParser(
        description=description,
        epilog=f"Config arguments are paths, or names in: {dirs}. Available: {_available(config_dirs)}",
    )


def add_config_argument(parser: argparse.ArgumentParser, name: str, help: str, *, option: bool = False, nargs: int | None = None):
    """Add a config file argument: positional ``name``, or ``--name`` if ``option`` (then it may be omitted)."""
    if option:
        parser.add_argument(f"--{name.replace('_', '-')}", dest=name, metavar=name.upper(), nargs=nargs, help=help)
    else:
        parser.add_argument(name, metavar=name.upper(), nargs=nargs, help=help)


def add_log_argument(parser: argparse.ArgumentParser, directory: str | Path) -> None:
    """Add ``--no-log``: demos write HEBI logs to ``directory`` unless it's given. Read it with ``log_dir``."""
    repo = Path(__file__).absolute().parents[2]
    shown = Path(directory).absolute()
    shown = shown.relative_to(repo) if shown.is_relative_to(repo) else directory
    parser.add_argument("--no-log", action="store_true", help=f"Don't write HEBI logs to {shown}")


def log_dir(args: argparse.Namespace, directory: str | Path) -> Path | None:
    """The directory to pass ``run(log_dir=...)``: ``directory``, or ``None`` (no logs) with ``--no-log``."""
    return None if args.no_log else Path(directory)


def find_config(name: str | Path, *config_dirs: str | Path) -> Path:
    """Path of a config given by path, or by file name from the first of ``config_dirs`` that has it."""
    path = Path(name)
    if path.exists():
        return path
    for config_dir in config_dirs:
        if (candidate := Path(config_dir) / name).exists():
            return candidate
    raise FileNotFoundError(f"No config file '{name}' (looked in {', '.join(str(d) for d in config_dirs)})")


def load_config(name: str | Path, *config_dirs: str | Path) -> hebi.config.HebiConfig:
    """Load a config by path, or by file name from the first of ``config_dirs`` that has it."""
    return hebi.config.load_config(str(find_config(name, *config_dirs)))


def user_data(cfg: hebi.config.HebiConfig, *keys: str, default=None):
    """``cfg.user_data`` for the first of ``keys`` it has, or ``default``.

    Several keys are for a setting that different configs name differently.
    """
    values = cfg.user_data or {}
    for key in keys:
        if key in values:
            return values[key]
    return default


def required_user_data(cfg: hebi.config.HebiConfig, key: str):
    """``cfg.user_data[key]``; raises ``KeyError`` naming the config if it's missing."""
    if (value := user_data(cfg, key)) is None:
        raise KeyError(f"Config for {cfg.families} {cfg.names} needs user_data '{key}'")
    return value
