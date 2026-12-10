from __future__ import annotations

from typing import Any, Dict, Optional

from hardware.speaker import SpeakerController


class AudioHAL:
    """Unified audio/TTS interface wrapping SpeakerController."""

    def __init__(self, settings: Optional[Dict[str, Any]] = None) -> None:
        self._speaker = SpeakerController(settings)

    def say(self, message: str) -> None:
        self._speaker.say(message)
