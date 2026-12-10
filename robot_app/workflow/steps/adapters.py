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
