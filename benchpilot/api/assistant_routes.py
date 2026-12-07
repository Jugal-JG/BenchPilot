"""The plan assistant's routes (milestone 10).

    GET  /api/assistant                        on or off (and why), the labware and pipettes it knows
    POST /api/assistant/drafts                 {"text": "..."}: the model drafts a plan; the validator checks it
    POST /api/assistant/check                  {"draft": {...}}: check a draft a person edited (no model needed)
    POST /api/assistant/drafts/{id}/approve    {"approve": true}: save plans/<name>.yaml and protocols/<name>.py

Approving only saves the two files. Nothing here starts a run: the person starts it
from Launch like any other plan. A draft with errors can't be approved.
"""

from __future__ import annotations

import itertools
import threading
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel

from ..assistant import LABWARE, PIPETTES, AssistantUnavailable, PlanAssistant, assistant_from_env
from ..assistant.draft import DraftPlan, Issue, check_draft, has_errors, render_plan_yaml, render_protocol
from ..assistant.model import ENV_VAR, DraftResult

MAX_DRAFTS = 50


class AssistantService:
    """The assistant plus the drafts waiting for a person's review (kept in memory)."""

    def __init__(self, assistant: PlanAssistant, *, plans_dir: Path, protocols_dir: Path, root: Path) -> None:
        self.assistant = assistant
        self.plans_dir, self.protocols_dir, self.root = plans_dir, protocols_dir, root
        self._drafts: dict[str, dict[str, Any]] = {}
        self._ids = itertools.count(1)
        self._lock = threading.Lock()

    @property
    def available(self) -> bool:
        return self.assistant.available

    def existing_plans(self) -> set[str]:
        return {p.stem for p in self.plans_dir.glob("*.yaml")} | {p.stem for p in self.protocols_dir.glob("*.py")}

    def keep(self, result: DraftResult, source: str) -> dict[str, Any]:
        with self._lock:
            draft_id = f"d{next(self._ids)}"
            self._drafts[draft_id] = {"draft": result.draft, "issues": result.issues, "source": source,
                                      "approved": None}
            while len(self._drafts) > MAX_DRAFTS:
                self._drafts.pop(next(iter(self._drafts)))
        return self.view(draft_id)

    def view(self, draft_id: str) -> dict[str, Any]:
        entry = self._drafts[draft_id]
        draft: DraftPlan = entry["draft"]
        issues: list[Issue] = entry["issues"]
        ok = not has_errors(issues)
        out = {"draft_id": draft_id, "source": entry["source"], "draft": draft.model_dump(),
               "issues": [i.to_dict() for i in issues], "ok": ok, "approved": entry["approved"],
               "simulated": True}
        if ok:  # previews of exactly what approving would save
            out["files"] = {"plan": f"plans/{draft.name}.yaml", "protocol": f"protocols/{draft.name}.py"}
            out["plan_yaml"] = render_plan_yaml(draft, out["files"]["protocol"])
            out["protocol"] = render_protocol(draft)
        return out

    def approve(self, draft_id: str) -> dict[str, Any]:
        with self._lock:
            entry = self._drafts.get(draft_id)
            if entry is None:
                raise LookupError(f"no draft '{draft_id}' (drafts are kept until the API restarts)")
            if entry["approved"]:
                raise FileExistsError(f"draft {draft_id} was already approved and saved as {entry['approved']['plan']}")
            draft: DraftPlan = entry["draft"]
            issues = check_draft(draft, existing_plans=self.existing_plans())  # check again, right now
            entry["issues"] = issues
            if has_errors(issues):
                raise ValueError("the draft has errors, so it can't be approved: "
                                 + "; ".join(str(i) for i in issues if i.level == "error"))
            plan_file = self.plans_dir / f"{draft.name}.yaml"
            proto_file = self.protocols_dir / f"{draft.name}.py"
            rel_proto = proto_file.relative_to(self.root).as_posix()
            self.protocols_dir.mkdir(parents=True, exist_ok=True)
            with open(proto_file, "x", encoding="utf-8") as f:  # "x": never overwrite a file
                f.write(render_protocol(draft))
            try:
                with open(plan_file, "x", encoding="utf-8") as f:
                    f.write(render_plan_yaml(draft, rel_proto))
            except FileExistsError:
                proto_file.unlink()
                raise
            entry["approved"] = {"plan": draft.name, "plan_file": plan_file.relative_to(self.root).as_posix(),
                                 "protocol_file": rel_proto}
            return {**entry["approved"], "started": False,
                    "note": "Saved. Nothing has run: pick the plan under Launch to start it."}


class DraftRequest(BaseModel):
    text: str


class CheckRequest(BaseModel):
    draft: dict[str, Any]


class ApproveRequest(BaseModel):
    approve: bool = False


def make_assistant(manager: Any) -> AssistantService:
    """The assistant for the API, set up from BENCHPILOT_LLM (off if it isn't set)."""
    return AssistantService(assistant_from_env(), plans_dir=manager.plans_dir,
                            protocols_dir=manager.root / "protocols", root=manager.root)


def add_assistant_routes(app: FastAPI, service: AssistantService) -> None:
    @app.get("/api/assistant")
    def status() -> dict[str, Any]:
        a = service.assistant
        return {"available": a.available, "model": a.model_name, "reason": a.reason, "env_var": ENV_VAR,
                "labware": {k: {"kind": v.kind, "max_ul": v.max_ul, "wells": v.n_wells, "text": v.text}
                            for k, v in LABWARE.items()},
                "pipettes": {k: {"min_ul": v.min_ul, "max_ul": v.max_ul, "tips": list(v.tips)}
                             for k, v in PIPETTES.items()}}

    @app.post("/api/assistant/drafts")
    def draft(req: DraftRequest) -> dict[str, Any]:
        try:
            result = service.assistant.draft(req.text, existing_plans=service.existing_plans())
        except AssistantUnavailable as exc:
            raise HTTPException(503, {"error": "assistant_off", "message": str(exc)}) from None
        except ValueError as exc:
            raise HTTPException(400, {"error": "bad_request", "message": str(exc)}) from None
        except Exception as exc:  # the provider failed (network, key, quota...)
            raise HTTPException(502, {"error": "model_failed",
                                      "message": f"the model call failed: {type(exc).__name__}: {exc}"}) from None
        return service.keep(result, "model")

    @app.post("/api/assistant/check")
    def check(req: CheckRequest) -> dict[str, Any]:
        try:
            d = DraftPlan.model_validate(req.draft)
        except Exception as exc:
            raise HTTPException(400, {"error": "bad_draft", "message": f"not a draft: {exc}"}) from None
        return service.keep(DraftResult(d, check_draft(d, existing_plans=service.existing_plans())), "edited")

    @app.get("/api/assistant/drafts/{draft_id}")
    def get_draft(draft_id: str) -> dict[str, Any]:
        if draft_id not in service._drafts:
            raise HTTPException(404, {"error": "no_draft", "message": f"no draft '{draft_id}'"})
        return service.view(draft_id)

    @app.post("/api/assistant/drafts/{draft_id}/approve")
    def approve(draft_id: str, req: ApproveRequest) -> dict[str, Any]:
        if not req.approve:
            raise HTTPException(400, {"error": "not_approved",
                                      "message": 'a person must approve: send {"approve": true}'})
        try:
            return service.approve(draft_id)
        except LookupError as exc:
            raise HTTPException(404, {"error": "no_draft", "message": str(exc)}) from None
        except FileExistsError as exc:
            raise HTTPException(409, {"error": "exists", "message": str(exc)}) from None
        except ValueError as exc:
            raise HTTPException(409, {"error": "draft_has_errors", "message": str(exc)}) from None
