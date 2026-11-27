"""Tests for binary UDP packets, CRC-8, and microsecond LAN clock sync."""

from dock_server.comms.udp_protocol import (
    BinDropPacket,
    ClockProbeSample,
    ClockSynchronizer,
    FLAG_BUMPER,
    TelemetryPacket,
    VelocityCommandPacket,
    pack_bin_ack,
    unpack_bin_ack,
)


def test_telemetry_pack_unpack_and_crc():
    pkt = TelemetryPacket(
        seq=42,
        rover_timestamp_us=1_234_567,
        enc_l_ticks=512,
        enc_r_ticks=518,
        gyro_z_rads=0.125,
        accel_z_ms2=9.81,
        flags=FLAG_BUMPER,
    )
    raw = pkt.pack()
    assert len(raw) == 32
    decoded = TelemetryPacket.unpack(raw)
    assert decoded is not None
    assert decoded.seq == 42
    assert decoded.bumper_triggered is True
    assert decoded.drum_stall is False

    corrupted = bytearray(raw)
    corrupted[10] ^= 0xFF
    assert TelemetryPacket.unpack(bytes(corrupted)) is None


def test_velocity_cmd_and_bin_drop_packets():
    cmd = VelocityCommandPacket(seq=7, linear_v_ms=0.25, angular_w_rads=-0.4, drum_pwm=210)
    raw_cmd = cmd.pack()
    assert len(raw_cmd) == 16
    dec_cmd = VelocityCommandPacket.unpack(raw_cmd)
    assert dec_cmd is not None
    assert abs(dec_cmd.linear_v_ms - 0.25) < 1e-6

    drop = BinDropPacket(event_id=99, drop_timestamp_us=9_000_000, bin_id=2, peak_piezo_mv=2400, frame_noise_mv=80)
    raw_drop = drop.pack()
    assert len(raw_drop) == 20
    dec_drop = BinDropPacket.unpack(raw_drop)
    assert dec_drop is not None
    assert dec_drop.bin_id == 2

    ack_raw = pack_bin_ack(99)
    assert len(ack_raw) == 6
    assert unpack_bin_ack(ack_raw) == 99


def test_clock_synchronizer_picks_min_rtt():
    sync = ClockSynchronizer()
    # True ESP clock is +5000 us ahead of Dock
    probes = [
        ClockProbeSample(1000, 6200, 6250, 1450),  # RTT 400 us
        ClockProbeSample(2000, 7050, 7060, 2110),  # RTT 100 us (best)
        ClockProbeSample(3000, 8400, 8500, 3900),  # RTT 800 us
    ]
    offset = sync.update_from_probes(probes)
    assert abs(offset - 5000.0) <= 5.0
    assert abs(sync.esp_us_to_dock_s(15000) - 0.010) < 1e-5
