"""Typed tool descriptions for the NAO tools (orbit_ros/nao/humanoid.py HUMANOID_TOOLS) and the meta-tool built on them.

Arg checks one argument value; ToolSpec describes one tool: category, arguments, preconditions, side effects, retry safety,
timeout and its planner prompt line.
"""
from __future__ import annotations
from dataclasses import dataclass, field

@dataclass(frozen=True)
class Arg:
    kind: str                    # int | enum | any | text | intlike | cells
    required: bool = True
    min: int | None = None
    max: int | None = None
    values: tuple = ()
    doc: str = ""

    def check(self, v):
        """-> error message or None."""
        if self.kind == "int":
            if not isinstance(v, int) or isinstance(v, bool): return "must be an integer"
            if (self.min is not None and v < self.min) or (self.max is not None and v > self.max): return f"must be in {self.min}..{self.max}"
        elif self.kind == "enum":
            if v not in self.values: return f"must be one of {'|'.join(map(str, self.values))}"
        elif self.kind == "any":
            if v is None: return "must not be null"
        elif self.kind == "intlike":
            try: int(v)
            except (TypeError, ValueError): return "must be an integer"
        elif self.kind == "cells":
            try: {(int(c[0]), int(c[1])) for c in (v or [])}
            except (TypeError, ValueError, IndexError, KeyError): return "must be a list of [x, y] cells"
        return None

@dataclass(frozen=True)
class ToolSpec:
    name: str
    category: str                # motion | sensing | effector | answer | safety | agent | macro | control
    args: dict = field(default_factory=dict)
    pre: tuple = ()              # names of RegistryContext predicates that must hold
    side_effect: bool = False    # changes the world or the robot state
    retry_safe: bool = False     # may be repeated after a transient failure without changing the outcome
    timeout_s: float = 10.0      # wall-clock limit per call for adapters that can block (Webots, ROS 2)
    robot: bool = True           # sent to the robot adapter (False: handled by the agent runtime)
    prompt: str = ""             # the tool's line in a planner prompt (M6 prompts are generated from these)
