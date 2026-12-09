"""Planner plug-in interface for closed-loop evaluation.

A planner is a class derived from :class:`PlannerBase`. The simulator calls

    planner = MyPlanner(config_path)    # once per process; config_path may be None
    planner.reset(map_name)             # before each map
    result = planner.plan(observation)  # every cycle (10 Hz)

and turns ``result.path`` (+ optional boundaries or widths) into an ``fsg_eval`` Trajectory.

Discovery: every ``planners/*.py`` (not starting with ``_``) is imported and its PlannerBase subclasses
are registered under their ``name``. A planner living elsewhere can be referenced as
``path/to/file.py:ClassName``.
"""
from __future__ import annotations

import importlib
import importlib.util
import inspect
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CONFIG_DIR = HERE / "configs"

# Cone colours in observations (same as fsg_eval.ConeColor)
BLUE, YELLOW, ORANGE_SMALL, ORANGE_BIG, UNKNOWN = 1, 2, 3, 4, 0


@dataclass
class Observation:
    """What the car knows at one planning cycle (world frame, SI units, yaw CCW from +x)."""
    x: float
    y: float
    yaw: float
    cones: np.ndarray              # (N, 2) visible cone positions
    colors: np.ndarray             # (N,) int: BLUE=1, YELLOW=2, ORANGE_SMALL=3, ORANGE_BIG=4, UNKNOWN=0
    t: float = 0.0                 # seconds since start
    frame: int = 0                 # planning cycle index
    speed: float = 0.0             # m/s (ideal tracker: step / dt)


@dataclass
class PlanResult:
    """Planner output for one cycle. Only ``path`` is required.

    path      (M, 2) ordered points the car should follow, world frame. Points behind the car or closer
              than 2 m are dropped by the simulator (like the TH11 profiler does); the rest is splined
              from the car pose, so a sparse midline (1-3 m spacing) is fine.
    left/right  optional (K, 2) boundary polylines the planner believes in. If given, the corridor
              widths are measured from the path to them, which enables the corridor gates and metrics
              (width plausibility, cone intrusion, normal folding, corridor accuracy).
    w_left/w_right  optional per-path-point widths instead of boundaries (same length as ``path``).
    source    short label for which internal mode produced the path (e.g. "bs", "fallback").
    ms        planning time; if None the simulator measures the wall time of ``plan()``.
    info      anything else (shown in the UI frame panel).
    """
    path: np.ndarray
    left: Optional[np.ndarray] = None
    right: Optional[np.ndarray] = None
    w_left: Optional[np.ndarray] = None
    w_right: Optional[np.ndarray] = None
    source: str = "main"
    ms: Optional[float] = None
    info: dict = field(default_factory=dict)

    @staticmethod
    def empty(source: str = "none", **info) -> "PlanResult":
        return PlanResult(path=np.zeros((0, 2)), source=source, info=info)


class PlannerBase:
    """Subclass this. Class attributes describe the planner for the UI / CLI."""

    name: str = ""                 # unique id used on the CLI / UI (required)
    description: str = ""
    #: where config files for this planner live (listed in the UI); default planners/configs/<name>/ (ROS 2 nodes: their package's config/)
    config_dir: Optional[Path] = None
    config_glob: str = "*.yaml"
    #: optional perception defaults this planner expects (the run can override them)
    sense_range: Optional[float] = None

    def __init__(self, config_path: Optional[str] = None):
        self.config_path = config_path
        self.config = load_config(config_path)

    def reset(self, map_name: str) -> None:
        """Called before each map. Clear any memory (cone map, previous path, ...)."""

    def plan(self, obs: Observation) -> PlanResult:
        raise NotImplementedError

    # -- helpers ---------------------------------------------------------------------------------------
    @classmethod
    def config_files(cls) -> list[Path]:
        d = Path(cls.config_dir) if cls.config_dir else CONFIG_DIR / cls.name
        return sorted(d.glob(cls.config_glob)) if d.is_dir() else []

    @classmethod
    def default_config(cls) -> Optional[str]:
        files = cls.config_files()
        for f in files:
            if f.stem in ("default", cls.name):
                return str(f)
        return str(files[0]) if files else None


def load_config(path: Optional[str]) -> dict:
    if not path:
        return {}
    p = Path(path)
    if p.suffix in (".yaml", ".yml"):
        import yaml
        return yaml.safe_load(p.read_text()) or {}
    if p.suffix == ".json":
        import json
        return json.loads(p.read_text())
    return {}


# ------------------------------------------------------------------------------------------------ registry
_REGISTRY: dict[str, type] = {}
_ERRORS: dict[str, str] = {}


def _register_module(mod) -> None:
    for _, obj in inspect.getmembers(mod, inspect.isclass):
        if issubclass(obj, PlannerBase) and obj is not PlannerBase and obj.name and obj.__module__ == mod.__name__:
            _REGISTRY[obj.name] = obj


NOT_PLANNERS = {"base", "ros2_node"}


def discover(refresh: bool = False) -> dict[str, type]:
    """Import every planners/*.py once and return {name: class}. ``refresh`` re-imports them (picks up
    new files and code changes without restarting the UI server)."""
    if refresh:
        _REGISTRY.clear()
        _ERRORS.clear()
    elif _REGISTRY or _ERRORS:
        return _REGISTRY
    for f in sorted(HERE.glob("*.py")):
        if f.stem.startswith("_") or f.stem in NOT_PLANNERS:
            continue
        try:
            modname = f"planners.{f.stem}"
            if refresh and modname in sys.modules:
                importlib.reload(sys.modules[modname])
                _register_module(sys.modules[modname])
                continue
            _register_module(importlib.import_module(modname))
        except Exception as e:                       # keep other planners usable
            _ERRORS[f.stem] = f"{type(e).__name__}: {e}"
    return _REGISTRY


def planner_errors() -> dict[str, str]:
    discover()
    return dict(_ERRORS)


def get_planner_class(spec: str) -> type:
    """``name`` from the registry, or ``path/to/file.py:ClassName`` for a planner outside planners/."""
    if ":" in spec and spec.split(":")[0].endswith(".py"):
        path, cls = spec.rsplit(":", 1)
        mspec = importlib.util.spec_from_file_location(Path(path).stem, path)
        mod = importlib.util.module_from_spec(mspec)
        sys.modules[mspec.name] = mod
        mspec.loader.exec_module(mod)
        return getattr(mod, cls)
    reg = discover()
    if spec not in reg:
        err = _ERRORS.get(spec)
        raise KeyError(f"unknown planner {spec!r}" + (f" (failed to import: {err})" if err else "")
                       + f"; available: {sorted(reg)}")
    return reg[spec]


def create(spec: str, config_path: Optional[str] = None) -> PlannerBase:
    cls = get_planner_class(spec)
    return cls(config_path if config_path else cls.default_config())


class Timer:
    def __enter__(self):
        self.t0 = time.perf_counter()
        return self

    def __exit__(self, *a):
        self.ms = 1000 * (time.perf_counter() - self.t0)
