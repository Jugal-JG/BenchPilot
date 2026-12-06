"""Loading and checking a step plan (the YAML file in plans/)."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml
from pydantic import BaseModel, Field, field_validator, model_validator

PREFLIGHT_MACHINE = "orchestrator"
PREFLIGHT_ACTION = "preflight"


class Step(BaseModel):
    id: str = Field(min_length=1)
    machine: str  # which driver runs it: "arm", "ot2", "reader" (or "orchestrator" for preflight)
    action: str  # what to do, e.g. "move_plate"
    params: dict[str, Any] = Field(default_factory=dict)
    timeout_s: float = Field(gt=0)  # hard limit per attempt; past this the run safe-stops
    # How many extra tries after a "try again" failure. Only allowed on
    # retry-safe actions (checked in preflight). On the preflight step it
    # means: how many times to re-check a machine's status before giving up.
    retries: int = Field(default=0, ge=0, le=5)
    retry_delay_s: float = Field(default=0.5, ge=0)  # pause between tries
    description: str = ""

    @property
    def is_preflight(self) -> bool:
        return self.machine == PREFLIGHT_MACHINE and self.action == PREFLIGHT_ACTION


class Plan(BaseModel):
    name: str
    description: str = ""
    steps: list[Step] = Field(min_length=1)

    @field_validator("steps")
    @classmethod
    def _unique_ids(cls, steps: list[Step]) -> list[Step]:
        seen: set[str] = set()
        for s in steps:
            if s.id in seen:
                raise ValueError(f"duplicate step id '{s.id}'")
            seen.add(s.id)
        return steps

    @model_validator(mode="after")
    def _preflight_first(self) -> "Plan":
        if not self.steps[0].is_preflight:
            raise ValueError("the first step must be the preflight (machine: orchestrator, action: preflight)")
        if any(s.is_preflight for s in self.steps[1:]):
            raise ValueError("only the first step may be a preflight")
        if any(s.machine == PREFLIGHT_MACHINE for s in self.steps[1:]):
            raise ValueError("'orchestrator' steps other than the first preflight are not supported")
        return self

    @property
    def machines(self) -> set[str]:
        return {s.machine for s in self.steps if not s.is_preflight}

    def with_timing(self, *, timeout_s: float | None = None, retry_delay_s: float | None = None) -> "Plan":
        """A copy with every step's timeout and/or retry delay replaced.
        Used to squeeze hundreds of test runs into seconds."""
        update = {k: v for k, v in (("timeout_s", timeout_s), ("retry_delay_s", retry_delay_s)) if v is not None}
        return self.model_copy(update={"steps": [s.model_copy(update=update) for s in self.steps]})


def load_plan(path: str | Path) -> Plan:
    with open(path, encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    return Plan.model_validate(raw)
