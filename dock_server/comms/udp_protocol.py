"""Binary UDP packet definitions, CRC-8, and microsecond clock synchronization."""

from dataclasses import dataclass
import struct
import time
from typing import Iterable, Optional, Tuple


# Packet headers
HDR_TELEMETRY = 0xAA55
HDR_CMD = 0x55AA
HDR_BIN_DROP = 0xCC33
HDR_BIN_ACK = 0x33CC
HDR_CLK_PING = 0xA55A
HDR_CLK_PONG = 0x5AA5
HDR_TOF = 0x7EF0

# Struct formats (little-endian)
FMT_TELEMETRY = "<HIQii ffBB".replace(" ", "")  # 32 bytes
FMT_CMD = "<HIffBB"                              # 16 bytes
FMT_BIN_DROP = "<HIQBHHB"                        # 20 bytes
FMT_BIN_ACK = "<HI"                              # 6 bytes
FMT_CLK_PING = "<HIQ"                            # 14 bytes (hdr, seq, t1_us)
FMT_CLK_PONG = "<HIQQQ"                          # 30 bytes (hdr, seq, t1, t2, t3)
FMT_TOF_HEAD = "<HIQhB"                          # 17 bytes + n_zones * 2 + crc8
FMT_FPV_CHUNK = "<HBB"                           # 4 bytes (frame_id, chunk_idx, total_chunks)

FLAG_BUMPER = 0x01
FLAG_DRUM_STALL = 0x02

BIN_ID_TO_NAME = {
    1: "Small_M3_M4",
    2: "Medium_M5_M6",
    3: "Large_M8_Plus",
}


def crc8_maxim(data: bytes) -> int:
    """Compute 8-bit CRC (poly 0x07, init 0x00) over packet payload."""
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


@dataclass(frozen=True)
class TelemetryPacket:
    seq: int
    rover_timestamp_us: int
    enc_l_ticks: int
    enc_r_ticks: int
    gyro_z_rads: float
    accel_z_ms2: float
    flags: int

    @property
    def bumper_triggered(self) -> bool:
        return bool(self.flags & FLAG_BUMPER)

    @property
    def drum_stall(self) -> bool:
        return bool(self.flags & FLAG_DRUM_STALL)

    def pack(self) -> bytes:
        body = struct.pack(
            "<HIQiiffB",
            HDR_TELEMETRY,
            self.seq,
            self.rover_timestamp_us,
            self.enc_l_ticks,
            self.enc_r_ticks,
            self.gyro_z_rads,
            self.accel_z_ms2,
            self.flags,
        )
        return body + bytes([crc8_maxim(body)])

    @classmethod
    def unpack(cls, raw: bytes) -> Optional["TelemetryPacket"]:
        if len(raw) != 32:
            return None
        if crc8_maxim(raw[:-1]) != raw[-1]:
            return None
        hdr, seq, ts, el, er, gz, az, flags, _ = struct.unpack(FMT_TELEMETRY, raw)
        if hdr != HDR_TELEMETRY:
            return None
        return cls(seq, ts, el, er, gz, az, flags)


@dataclass(frozen=True)
class VelocityCommandPacket:
    seq: int
    linear_v_ms: float
    angular_w_rads: float
    drum_pwm: int = 200

    def pack(self) -> bytes:
        body = struct.pack(
            "<HIffB",
            HDR_CMD,
            self.seq,
            self.linear_v_ms,
            self.angular_w_rads,
            max(0, min(255, self.drum_pwm)),
        )
        return body + bytes([crc8_maxim(body)])

    @classmethod
    def unpack(cls, raw: bytes) -> Optional["VelocityCommandPacket"]:
        if len(raw) != 16:
            return None
        if crc8_maxim(raw[:-1]) != raw[-1]:
            return None
        hdr, seq, v, w, pwm, _ = struct.unpack(FMT_CMD, raw)
        if hdr != HDR_CMD:
            return None
        return cls(seq, v, w, pwm)


@dataclass(frozen=True)
class BinDropPacket:
    event_id: int
    drop_timestamp_us: int
    bin_id: int
    peak_piezo_mv: int
    frame_noise_mv: int

    def pack(self) -> bytes:
        body = struct.pack(
            "<HIQBHH",
            HDR_BIN_DROP,
            self.event_id,
            self.drop_timestamp_us,
            self.bin_id,
            self.peak_piezo_mv,
            self.frame_noise_mv,
        )
        return body + bytes([crc8_maxim(body)])

    @classmethod
    def unpack(cls, raw: bytes) -> Optional["BinDropPacket"]:
        if len(raw) != 20:
            return None
        if crc8_maxim(raw[:-1]) != raw[-1]:
            return None
        hdr, eid, ts, bid, peak, noise, _ = struct.unpack(FMT_BIN_DROP, raw)
        if hdr != HDR_BIN_DROP:
            return None
        return cls(eid, ts, bid, peak, noise)


TOF_MAX_ZONES = 64


@dataclass(frozen=True)
class ToFFramePacket:
    """One frame from the rotating ToF head (single-zone or multizone sensor).

    angle_cdeg: head angle relative to rover forward, centi-degrees, CCW positive,
    sampled at the middle of the integration window.
    zones_mm: ranges in sensor zone order (row-major, row 0 = top of the field of
    view after the dock-side flip settings); 0 means "no valid target".
    Wire: <H hdr, I seq, Q t_us, h angle_cdeg, B n_zones, n*H dist_mm, B crc8>.
    """

    seq: int
    rover_timestamp_us: int
    angle_cdeg: int
    zones_mm: Tuple[int, ...]

    @property
    def angle_rad(self) -> float:
        return self.angle_cdeg * 0.01 * 3.141592653589793 / 180.0

    def pack(self) -> bytes:
        n = len(self.zones_mm)
        if not 1 <= n <= TOF_MAX_ZONES:
            raise ValueError("1..64 zones")
        body = struct.pack(f"<HIQhB{n}H", HDR_TOF, self.seq, self.rover_timestamp_us, self.angle_cdeg, n,
                           *(max(0, min(65535, int(z))) for z in self.zones_mm))
        return body + bytes([crc8_maxim(body)])

    @classmethod
    def unpack(cls, raw: bytes) -> Optional["ToFFramePacket"]:
        if len(raw) < 20:
            return None
        hdr, seq, ts, ang, n = struct.unpack_from(FMT_TOF_HEAD, raw)
        if hdr != HDR_TOF or not 1 <= n <= TOF_MAX_ZONES or len(raw) != 17 + 2 * n + 1:
            return None
        if crc8_maxim(raw[:-1]) != raw[-1]:
            return None
        zones = struct.unpack_from(f"<{n}H", raw, 17)
        return cls(seq, ts, ang, tuple(zones))


def pack_bin_ack(event_id: int) -> bytes:
    return struct.pack(FMT_BIN_ACK, HDR_BIN_ACK, event_id)


def unpack_bin_ack(raw: bytes) -> Optional[int]:
    if len(raw) != 6:
        return None
    hdr, eid = struct.unpack(FMT_BIN_ACK, raw)
    return eid if hdr == HDR_BIN_ACK else None


@dataclass(frozen=True)
class ClockProbeSample:
    t1_dock_us: int
    t2_esp_rx_us: int
    t3_esp_tx_us: int
    t4_dock_rx_us: int

    @property
    def rtt_us(self) -> int:
        return (self.t4_dock_rx_us - self.t1_dock_us) - (self.t3_esp_tx_us - self.t2_esp_rx_us)

    @property
    def offset_us(self) -> float:
        """Offset delta_clk such that t_dock ~= t_esp - delta_clk."""
        return ((self.t2_esp_rx_us - self.t1_dock_us) + (self.t3_esp_tx_us - self.t4_dock_rx_us)) / 2.0


class ClockSynchronizer:
    """Maintains LAN microsecond offset between Dock PC and ESP32 rover."""

    def __init__(self) -> None:
        self.offset_us: float = 0.0
        self.last_rtt_us: int = 0
        self.last_sync_wall_s: float = 0.0

    def update_from_probes(self, probes: Iterable[ClockProbeSample]) -> float:
        valid = [p for p in probes if p.rtt_us >= 0]
        if not valid:
            return self.offset_us
        best = min(valid, key=lambda p: p.rtt_us)
        self.offset_us = best.offset_us
        self.last_rtt_us = best.rtt_us
        self.last_sync_wall_s = time.monotonic()
        return self.offset_us

    def esp_us_to_dock_s(self, esp_timestamp_us: int, dock_epoch_base_s: float = 0.0) -> float:
        """Convert synchronized ESP timestamp (us) to Dock time (seconds)."""
        dock_us = esp_timestamp_us - self.offset_us
        return dock_epoch_base_s + (dock_us * 1e-6)


def unpack_fpv_chunk(raw: bytes) -> Optional[Tuple[int, int, int, bytes]]:
    """Unpack 512B UDP MJPEG chunk: (frame_id, chunk_idx, total_chunks, payload)."""
    if len(raw) < 4:
        return None
    frame_id, chunk_idx, total_chunks = struct.unpack(FMT_FPV_CHUNK, raw[:4])
    return frame_id, chunk_idx, total_chunks, raw[4:]
