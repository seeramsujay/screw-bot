"""Client for the DUM-E (dum-eevee) arm's RGC/1 executor, plus a mock arm.

DUM-E exposes a WebSocket on :8765. We send one RGC/1 program per pick; the
arm validates, plans and safety-checks it before any servo moves. Skills are
joint-space macros at *taught locations* (`pick_front`, `place_right`, ...), so
the rover's job is to park with the object on one of those locations.

DUM-E v1 has no grasp sensor: `ok` means "program completed without a fault",
not "object in hand". Verification is done by the caller (ToF re-sweep).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import threading
import time
from typing import Protocol


@dataclass(frozen=True)
class ArmResult:
    ok: bool
    message: str
    duration_s: float = 0.0


class Manipulator(Protocol):
    def pick_and_stow(self, location: str, stow: str) -> ArmResult: ...
    def estop(self) -> None: ...
    def close(self) -> None: ...


def pick_program(location: str, stow: str) -> str:
    """RGC/1 program: pick at a taught location, drop at the stow location, fold to neutral."""
    for name in (location, stow):
        if name not in ("front", "left", "right"):
            raise ValueError(f"unknown taught location {name!r}")
    return f'G90\nM98 P"pick_{location}"\nM98 P"place_{stow}"\nG28\nM400\n'


class DumeArmClient:
    """Blocking client. Sends the 500 ms heartbeat the executor requires while connected."""

    def __init__(self, url: str = "ws://localhost:8765", timeout_s: float = 60.0, heartbeat_s: float = 0.5) -> None:
        from websockets.sync.client import connect

        self.url = url
        self.timeout_s = timeout_s
        self._conn_cm = connect(url, max_size=8 * 1024 * 1024, open_timeout=5)
        self._ws = self._conn_cm.__enter__()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._hb = threading.Thread(target=self._heartbeat, args=(heartbeat_s,), daemon=True, name="dume-hb")
        self._hb.start()
        self._seq = 0

    def _send(self, frame: dict) -> None:
        with self._lock:
            self._ws.send(json.dumps(frame))

    def _heartbeat(self, period: float) -> None:
        while not self._stop.wait(period):
            try:
                self._send({"type": "ping"})
            except Exception:  # noqa: BLE001
                return

    def pick_and_stow(self, location: str, stow: str = "right") -> ArmResult:
        self._seq += 1
        pid = f"pick{self._seq}"
        t0 = time.monotonic()
        self._send({"type": "program", "id": pid, "gcode": pick_program(location, stow), "confirm": False})
        deadline = t0 + self.timeout_s
        while time.monotonic() < deadline:
            try:
                raw = self._ws.recv(timeout=max(0.05, deadline - time.monotonic()))
            except TimeoutError:
                break
            frame = json.loads(raw)
            kind = frame.get("type")
            if frame.get("id") not in (None, pid) and kind != "fault":
                continue
            if kind == "done":
                return ArmResult(True, "done", float(frame.get("elapsed_s", time.monotonic() - t0)))
            if kind == "rejected":
                return ArmResult(False, f"rejected: {frame.get('code')} {frame.get('message')}")
            if kind == "fault":
                return ArmResult(False, f"fault: {frame.get('code')} {frame.get('message')}")
        self.estop()
        return ArmResult(False, "timeout")

    def estop(self) -> None:
        try:
            self._send({"type": "estop"})
        except Exception:  # noqa: BLE001
            pass

    def close(self) -> None:
        self._stop.set()
        try:
            self._conn_cm.__exit__(None, None, None)
        except Exception:  # noqa: BLE001
            pass


class MockArm:
    """In-memory arm for sim and tests. `fail_every` makes every n-th pick fail."""

    def __init__(self, fail_every: int = 0, pick_time_s: float = 8.5) -> None:
        self.fail_every = fail_every
        self.pick_time_s = pick_time_s
        self.calls: list[tuple[str, str]] = []
        self.estopped = False

    def pick_and_stow(self, location: str, stow: str = "right") -> ArmResult:
        pick_program(location, stow)  # same validation as the real client
        self.calls.append((location, stow))
        if self.fail_every and len(self.calls) % self.fail_every == 0:
            return ArmResult(False, "mock grasp miss", self.pick_time_s)
        return ArmResult(True, "done", self.pick_time_s)

    def estop(self) -> None:
        self.estopped = True

    def close(self) -> None:
        pass
