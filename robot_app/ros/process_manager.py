from __future__ import annotations

import os
import signal
import subprocess
from typing import Any, Dict, Optional


class ProcessManager:
    """Manages ROS 2 launch subprocesses (mapping, navigation) cleanly."""

    def __init__(self) -> None:
        self._processes: Dict[str, subprocess.Popen[Any]] = {}

    def start(self, name: str, cmd: list[str], *, env: Optional[Dict[str, str]] = None) -> subprocess.Popen[Any]:
        self.stop(name)
        proc = subprocess.Popen(
            cmd,
            env=env,
            start_new_session=True,
        )
        self._processes[name] = proc
        return proc

    def get(self, name: str) -> Optional[subprocess.Popen[Any]]:
        return self._processes.get(name)

    def is_running(self, name: str) -> bool:
        proc = self._processes.get(name)
        return proc is not None and proc.poll() is None

    def stop(self, name: str, *, timeout_sec: float = 5.0) -> None:
        proc = self._processes.pop(name, None)
        self.terminate_process(proc, timeout_sec=timeout_sec)

    def stop_all(self, *, timeout_sec: float = 5.0) -> None:
        for name in list(self._processes.keys()):
            self.stop(name, timeout_sec=timeout_sec)

    @staticmethod
    def terminate_process(process: Optional[subprocess.Popen[Any]], *, timeout_sec: float = 5.0) -> None:
        if process is None or process.poll() is not None:
            return
        try:
            pgid = os.getpgid(process.pid)
            os.killpg(pgid, signal.SIGINT)
        except OSError:
            process.terminate()
        try:
            process.wait(timeout=timeout_sec)
            return
        except subprocess.TimeoutExpired:
            pass
        try:
            pgid = os.getpgid(process.pid)
            os.killpg(pgid, signal.SIGKILL)
        except OSError:
            process.kill()
        try:
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            pass
