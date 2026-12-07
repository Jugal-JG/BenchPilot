"""The plan assistant (milestone 10): pasted protocol text -> a draft plan.

A language model (any LangChain chat model) fills in a DraftPlan through
structured output. A plain-Python validator then checks it against facts the
model can't be trusted with: which labware exists, which deck slots are free,
how much a well holds and what a pipette can measure. Only a draft with no
errors can be approved, only a person approves it, and approving only saves
plans/<name>.yaml and protocols/<name>.py. Nothing here ever starts a run.
"""

from .catalog import LABWARE, PIPETTES
from .draft import DraftPlan, Issue, check_draft, render_plan_yaml, render_protocol
from .model import AssistantUnavailable, PlanAssistant, assistant_from_env

__all__ = ["LABWARE", "PIPETTES", "AssistantUnavailable", "DraftPlan", "Issue", "PlanAssistant",
           "assistant_from_env", "check_draft", "render_plan_yaml", "render_protocol"]
