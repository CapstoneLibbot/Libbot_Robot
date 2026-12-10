from __future__ import annotations

import threading
from typing import Any, Dict

from hal.audio import AudioHAL
from hal.display import DisplayHAL
from skills.base_skill import BaseSkill
from state.blackboard import Blackboard


def make_skill_step_adapter(skill: BaseSkill):
    """Adapts a BaseSkill into a thin WorkflowRunner step handler."""

    def _handle(
        step: Dict[str, Any],
        blackboard: Blackboard,
        cancel_ev: threading.Event,
        preempt_ev: threading.Event,
    ) -> Dict[str, Any]:
        params = step.get("params") if isinstance(step.get("params"), dict) else step
        return skill.execute(
            blackboard,
            params,
            cancel_event=cancel_ev,
            preempt_event=preempt_ev,
        ).to_dict()

    return _handle


def make_move_step_adapter(navigate_skill: BaseSkill, patrol_skill: BaseSkill | None = None):
    """Route MOVE steps to PatrolSkill when patrol policy/speed is active, else NavigateSkill."""

    def _handle(
        step: Dict[str, Any],
        blackboard: Blackboard,
        cancel_ev: threading.Event,
        preempt_ev: threading.Event,
    ) -> Dict[str, Any]:
        params = step.get("params") if isinstance(step.get("params"), dict) else step
        skill_name = str(params.get("skill") or "").strip().lower()
        obstacle_policy = str(params.get("obstacle_policy") or "").strip().upper()
        speed_mode = str(params.get("speed_mode") or "").strip().upper()
        use_patrol = patrol_skill is not None and (
            skill_name == "patrol"
            or obstacle_policy == "DETECT_AND_WAIT"
            or speed_mode == "PATROL"
        )
        selected = patrol_skill if use_patrol else navigate_skill
        return selected.execute(
            blackboard,
            params,
            cancel_event=cancel_ev,
            preempt_event=preempt_ev,
        ).to_dict()

    return _handle


def make_display_adapter(display: DisplayHAL):
    def _handle(
        step: Dict[str, Any],
        blackboard: Blackboard,
        cancel_ev: threading.Event,
        preempt_ev: threading.Event,
    ) -> Dict[str, Any]:
        screen = str(step.get("ui_screen") or step.get("params", {}).get("ui_screen") or "MESSAGE")
        data = step.get("params") if isinstance(step.get("params"), dict) else step
        display.show_screen(screen, data=data)
        return {"status": "SUCCEEDED", "screen": screen}

    return _handle


def make_notify_adapter(audio: AudioHAL):
    def _handle(
        step: Dict[str, Any],
        blackboard: Blackboard,
        cancel_ev: threading.Event,
        preempt_ev: threading.Event,
    ) -> Dict[str, Any]:
        params = step.get("params") if isinstance(step.get("params"), dict) else step
        message = str(params.get("message") or "")
        if message:
            audio.say(message)
        return {"status": "SUCCEEDED", "message": message}

    return _handle
