"""Run an inventory workflow against an isolated backend test listener."""
import json
import os
import sys

os.environ.pop("LIBOT_BACKEND_URL", None)
from core.workflow_engine import WorkflowEngine
from steps.move import MoveStep
from steps.scan import ScanStep

data = json.load(sys.stdin)
frames = iter(data["frames"])
MoveStep.execute = lambda self, context: {"status": "ok", "move_status": "COMPLETED"}
ScanStep._inspect_live_frame = lambda self, **kwargs: {
    "status": "ok", "tiers": {"coverage_complete": True}, "books": next(frames)
}
engine = WorkflowEngine({})
engine.context.update_variables({"execution_mode": "real", "job_id": data["job_id"], "backend_base_url": data["url"]})
result = engine.run_steps(data["steps"])
print(json.dumps({"status": result["status"], "error": result.get("error")}))
sys.exit(0 if result["status"] == "ok" else 1)
