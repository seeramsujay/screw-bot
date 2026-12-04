"""Real-hardware `RoverIO`: UDP link to the ESP32 rover for the pickup mission.

Listens for telemetry (5005), bin drops (5007), FPV chunks (5008), clock pongs
(5009) and ToF frames (5010); sends velocity commands (5006). Rover timestamps
are converted to dock time with the existing LAN clock sync, and every ToF
frame / FPV detection is paired with the EKF pose *at its capture time* via
`DelayCompensatedEKF.interpolate_pose`.

Pose: wheel odometry + gyro drive `ekf.predict`; CCTV fixes are fed into the
same EKF by the CCTV tracker (not by this class).
"""

from __future__ import annotations

import math
import select
import socket
import struct
import time
from typing import Dict, List, Optional, Tuple

from dock_server.comms.udp_protocol import (
    FMT_CLK_PING,
    HDR_CLK_PING,
    BinDropPacket,
    ClockProbeSample,
    ClockSynchronizer,
    TelemetryPacket,
    ToFFramePacket,
    VelocityCommandPacket,
    pack_bin_ack,
)
from dock_server.estimation.dc_ekf import DelayCompensatedEKF

Pose = Tuple[float, float, float]


class RoverLink:
    def __init__(
        self,
        ekf: DelayCompensatedEKF,
        rover_ip: str,
        ports: Dict[str, int],
        wheel_radius_m: float = 0.030,
        ticks_per_rev: int = 700,
        control_hz: float = 50.0,
        fpv_detector=None,
        bind_ip: str = "0.0.0.0",
    ) -> None:
        self.ekf = ekf
        self.rover_ip = rover_ip
        self.ports = ports
        self.m_per_tick = 2 * math.pi * wheel_radius_m / ticks_per_rev
        self.period = 1.0 / control_hz
        self.clock = ClockSynchronizer()
        self.fpv_detector = fpv_detector

        self._socks: Dict[str, socket.socket] = {}
        for name in ("telemetry_port", "bin_drop_port", "fpv_port", "clock_sync_port", "tof_port"):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind((bind_ip, ports[name]))
            s.setblocking(False)
            self._socks[name] = s
        self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self._cmd_seq = 0
        self._last_enc: Optional[Tuple[int, int]] = None
        self._last_telem_t: Optional[float] = None
        self._bumper = False
        self._tof: List[Tuple[ToFFramePacket, float, Pose]] = []
        self._fpv: List[Tuple[str, float, float, float, Pose]] = []
        self._drops: List[int] = []
        self._seen_drop_ids: set[int] = set()
        self._probes: List[ClockProbeSample] = []
        self._last_ping = 0.0
        self._ping_seq = 0
        self._next_tick = time.monotonic()
        self._reassembler = None
        if fpv_detector is not None:
            from dock_server.vision.fpv_detector import UDPFrameReassembler
            self._reassembler = UDPFrameReassembler()

    # -- RoverIO ------------------------------------------------------------------
    def now(self) -> float:
        return time.monotonic()

    def get_pose(self) -> Pose:
        return float(self.ekf.x[0]), float(self.ekf.x[1]), float(self.ekf.x[2])

    def drive(self, v: float, w: float, drum_pwm: int) -> None:
        self._cmd_seq += 1
        pkt = VelocityCommandPacket(self._cmd_seq, float(v), float(w), int(drum_pwm)).pack()
        self._tx.sendto(pkt, (self.rover_ip, self.ports["cmd_port"]))

    def step(self) -> None:
        """Pump sockets until the next control period. Keeps the rover watchdog fed
        as long as the mission keeps calling `drive` every tick."""
        self._next_tick += self.period
        while True:
            timeout = self._next_tick - time.monotonic()
            if timeout <= 0:
                break
            ready, _, _ = select.select(list(self._socks.values()), [], [], timeout)
            for s in ready:
                self._drain(s)
        if time.monotonic() - self._next_tick > 0.5:   # we fell far behind: resync, don't burst
            self._next_tick = time.monotonic()
        self._clock_ping()

    def wait(self, seconds: float) -> None:
        """No-op on hardware: the arm call already blocked for real. While it ran no
        velocity commands went out, so the rover's 500 ms watchdog held the base
        stopped, which is what we want while the arm moves."""
        self.drive(0.0, 0.0, 0)
        self._next_tick = time.monotonic()

    def bumper(self) -> bool:
        return self._bumper

    def pose_sigma(self) -> float:
        return float(self.ekf.sigma_xy_m)

    def poll_tof(self):
        q, self._tof = self._tof, []
        return q

    def poll_fpv(self):
        q, self._fpv = self._fpv, []
        return q

    def poll_bin_drops(self) -> List[int]:
        q, self._drops = self._drops, []
        return q

    def wait_for_sync(self, timeout_s: float = 10.0) -> bool:
        """Block until a clock-sync pong arrived (rover timestamps are meaningless before)."""
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            self._last_ping = 0.0
            self.drive(0.0, 0.0, 0)
            self.step()
            if self._probes:
                return True
        return False

    def close(self) -> None:
        self.drive(0.0, 0.0, 0)
        for s in self._socks.values():
            s.close()
        self._tx.close()

    # -- receive paths ---------------------------------------------------------------
    def _rover_to_dock_s(self, rover_us: int) -> float:
        # ClockSynchronizer gives dock-monotonic microseconds when the ping used time.monotonic_ns()//1000.
        return self.clock.esp_us_to_dock_s(rover_us)

    def _drain(self, s: socket.socket) -> None:
        while True:
            try:
                raw, addr = s.recvfrom(4096)
            except BlockingIOError:
                return
            name = next(k for k, v in self._socks.items() if v is s)
            if name == "telemetry_port":
                self._on_telemetry(raw)
            elif name == "tof_port":
                self._on_tof(raw)
            elif name == "bin_drop_port":
                self._on_bin_drop(raw, addr)
            elif name == "clock_sync_port":
                self._on_pong(raw)
            elif name == "fpv_port" and self._reassembler is not None:
                frame = self._reassembler.push_packet(raw)
                if frame is not None:
                    pose = self.get_pose()
                    for det in self.fpv_detector.detect(frame):
                        rx, ry = det.floor_rel_xy_m
                        self._fpv.append((det.visual_class, det.confidence, rx, ry, pose))

    def _on_telemetry(self, raw: bytes) -> None:
        pkt = TelemetryPacket.unpack(raw)
        if pkt is None:
            return
        t = self._rover_to_dock_s(pkt.rover_timestamp_us)
        self._bumper = pkt.bumper_triggered
        if self._last_enc is not None and self._last_telem_t is not None:
            dl = (pkt.enc_l_ticks - self._last_enc[0]) * self.m_per_tick
            dr = (pkt.enc_r_ticks - self._last_enc[1]) * self.m_per_tick
            dt = max(1e-4, t - self._last_telem_t)
            self.ekf.predict(t, 0.5 * (dl + dr), pkt.gyro_z_rads, dt)
        self._last_enc = (pkt.enc_l_ticks, pkt.enc_r_ticks)
        self._last_telem_t = t

    def _on_tof(self, raw: bytes) -> None:
        pkt = ToFFramePacket.unpack(raw)
        if pkt is None:
            return
        t = self._rover_to_dock_s(pkt.rover_timestamp_us)
        try:
            x, y, th, _ = self.ekf.interpolate_pose(t)
            pose = (x, y, th)
        except Exception:  # noqa: BLE001 - outside the ring buffer: use the latest estimate
            pose = self.get_pose()
        self._tof.append((pkt, t, pose))

    def _on_bin_drop(self, raw: bytes, addr) -> None:
        pkt = BinDropPacket.unpack(raw)
        if pkt is None:
            return
        self._socks["bin_drop_port"].sendto(pack_bin_ack(pkt.event_id), (addr[0], self.ports["bin_drop_port"]))
        if pkt.event_id in self._seen_drop_ids:   # the rover retransmits until acked
            return
        self._seen_drop_ids.add(pkt.event_id)
        self._drops.append(pkt.bin_id)

    def _clock_ping(self) -> None:
        now = time.monotonic()
        if now - self._last_ping < 1.0:
            return
        self._last_ping = now
        self._ping_seq += 1
        t1 = time.monotonic_ns() // 1000
        self._tx.sendto(struct.pack(FMT_CLK_PING, HDR_CLK_PING, self._ping_seq, t1),
                        (self.rover_ip, self.ports["clock_sync_port"]))

    def _on_pong(self, raw: bytes) -> None:
        if len(raw) != 30:
            return
        _, _, t1, t2, t3 = struct.unpack("<HIQQQ", raw)
        t4 = time.monotonic_ns() // 1000
        self._probes = (self._probes + [ClockProbeSample(t1, t2, t3, t4)])[-8:]
        self.clock.update_from_probes(self._probes)
