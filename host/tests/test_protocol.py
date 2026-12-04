from pendulum_telemetry.protocol import (TYPE_LOG, TYPE_TELEMETRY_V2, FrameParser, SeqTracker,
                                         TelemetryV2, VelocityEstimator, counts_to_deg, crc16_ccitt,
                                         encode_frame)

SAMPLE = TelemetryV2(123456, -5, 8192, 100, 0, 0x01, 2048, 200)


def feed_in_chunks(parser, stream, size=7):
    frames = []
    for i in range(0, len(stream), size):
        frames += parser.feed(stream[i:i + size])
    return frames


def test_crc_check_value():
    assert crc16_ccitt(b"123456789") == 0x29B1


def test_telemetry_roundtrip():
    assert len(SAMPLE.encode()) == 25
    assert TelemetryV2.decode(SAMPLE.encode()) == SAMPLE


def test_telemetry_degrees_use_the_ppr_from_the_frame():
    sample = TelemetryV2(0, 4 * 2048 // 4, -4 * 200, 0, 0, 0, 2048, 200)
    assert sample.pend_deg == 90.0   # a quarter turn at 2048 PPR
    assert sample.fly_deg == -360.0  # one turn backwards at 200 PPR
    assert counts_to_deg(-200, 200) == -90.0


def test_parser_recovers_from_junk_corruption_and_false_sync():
    payload = SAMPLE.encode()
    good = [encode_frame(TYPE_TELEMETRY_V2, s, payload) for s in range(3)]
    log = encode_frame(TYPE_LOG, 3, b"hello")
    corrupt = bytearray(encode_frame(TYPE_TELEMETRY_V2, 4, payload))
    corrupt[10] ^= 0xFF
    false_sync = b"\x00\xA5\x5A\x03"  # telemetry header with a wrong length byte (0xA5)
    stream = b"junk" + good[0] + false_sync + good[1] + bytes(corrupt) + good[2] + log

    parser = FrameParser()
    frames = feed_in_chunks(parser, stream)

    assert [f.seq for f in frames] == [0, 1, 2, 3]
    assert TelemetryV2.decode(frames[0].payload) == SAMPLE
    assert frames[3].type == TYPE_LOG and frames[3].payload == b"hello"
    assert parser.crc_errors >= 1
    assert parser.false_syncs >= 1


def test_false_sync_of_unknown_type_only_delays_decoding():
    parser = FrameParser()
    late = encode_frame(TYPE_TELEMETRY_V2, 9, SAMPLE.encode())
    assert parser.feed(b"\xA5\x5A\x7F\x40" + late) == []  # type 0x7F announcing 64 bytes
    frames = parser.feed(b"\x00" * 64)  # more stream data arrives
    assert [f.seq for f in frames] == [9]


def test_velocity_estimator_constant_speed_and_timestamp_wrap():
    est = VelocityEstimator(window_s=0.05)
    t0 = 0xFFFFFFFF - 20_000  # timestamps wrap during the test
    results = []
    for k in range(40):  # 200 Hz, 1 count per frame at 200 PPR -> 0.45 deg / 5 ms = 90 deg/s
        results.append(est.update((t0 + k * 5000) & 0xFFFFFFFF, k, 200))
    assert results[:10] == [None] * 10  # window (50 ms = 10 frames) not filled yet
    assert all(abs(v - 90.0) < 1e-9 for v in results[10:])


def test_velocity_estimator_resolves_below_one_count_per_frame():
    est = VelocityEstimator(window_s=0.05)
    v = None
    for k in range(20):  # 1 count every 2 frames -> 45 deg/s, invisible frame by frame
        v = est.update(k * 5000, k // 2, 200)
    assert abs(v - 45.0) < 5.0


def test_velocity_estimator_window_zero_differences_consecutive_frames():
    est = VelocityEstimator(window_s=0)
    assert est.update(0, 0, 200) is None  # no previous sample yet
    # 1 count every 2 frames: frame-by-frame speed jumps between 90 and 0 deg/s
    values = [est.update(k * 5000, k // 2, 200) for k in range(1, 7)]
    assert values == [0.0, 90.0, 0.0, 90.0, 0.0, 90.0]


def test_seq_tracker_counts_gaps_across_wraparound():
    tracker = SeqTracker()
    for seq in [0xFFFE, 0xFFFF, 0x0002]:  # 0x0000 and 0x0001 missing
        tracker.update(seq)
    assert tracker.lost == 2


def test_telemetry_v3_roundtrip_and_decode_telemetry():
    from pendulum_telemetry.protocol import TYPE_TELEMETRY_V3, TelemetryV3, decode_telemetry
    s = TelemetryV3(t_us=42, pend_counts=4096, fly_counts=-2048, pend_ppr=2048, fly_ppr=2048,
                    theta=0.25, theta_dot=-0.5, phi=1.5, phi_dot=2.0, tau=0.125, u_q=-1.5,
                    mode=2, flags=0b1101)
    payload = s.encode()
    assert len(payload) == 42
    frames = FrameParser().feed(encode_frame(TYPE_TELEMETRY_V3, 1, payload) + encode_frame(TYPE_LOG, 2, b"x"))
    decoded = decode_telemetry(frames[0])
    assert decoded == s  # all float values are exact in float32
    assert decoded.mode_name == "BALANCING"
    assert decoded.zeroed and decoded.saturated and decoded.pend_index_seen and not decoded.fly_index_seen
    assert decoded.pend_deg == 180.0 and decoded.fly_deg == -90.0
    assert decode_telemetry(frames[1]) is None
    v2 = decode_telemetry(FrameParser().feed(encode_frame(TYPE_TELEMETRY_V2, 3, SAMPLE.encode()))[0])
    assert v2 == SAMPLE


def test_command_frames():
    import struct

    import pytest

    from pendulum_telemetry.protocol import TYPE_ARM, TYPE_SET_GAINS, TYPE_ZERO, arm_frame, set_gains_frame, zero_frame
    frames = FrameParser().feed(set_gains_frame([-2.5, -0.25, -0.0625, -0.125]) + arm_frame(True)
                                + arm_frame(False) + zero_frame())
    assert [f.type for f in frames] == [TYPE_SET_GAINS, TYPE_ARM, TYPE_ARM, TYPE_ZERO]
    assert struct.unpack("<4f", frames[0].payload) == (-2.5, -0.25, -0.0625, -0.125)
    assert [f.payload for f in frames[1:]] == [b"\x01", b"\x00", b""]
    with pytest.raises(ValueError):
        set_gains_frame([1.0, float("nan"), 0.0, 0.0])
    with pytest.raises(ValueError):
        set_gains_frame([1.0, 2.0, 3.0])


def test_esc_status_roundtrip_and_summary():
    from pendulum_telemetry.protocol import TYPE_ESC_STATUS, EscStatus
    st = EscStatus(esc_state=4, esc_faults=0b0100_0001, link=0b11, vbus_mv=12050,
                   velocity=3.5, i_q=0.0, status_rx=1234, link_errors=2)
    payload = st.encode()
    assert len(payload) == 19
    frames = FrameParser().feed(encode_frame(TYPE_ESC_STATUS, 7, payload))
    decoded = EscStatus.decode(frames[0].payload)
    assert decoded.state_name == "RUN"
    assert decoded.fault_names == ["timeout", "overspeed"]
    assert decoded.link_ok and decoded.enable
    assert "12.05 V" in decoded.summary()
    assert EscStatus(3, 0, 0, 0, 0.0, 0.0, 0, 0).summary() == "ESC: no link"


def test_imu_roundtrip_and_si_units():
    import math

    from pendulum_telemetry.protocol import IMU_TEMPERATURE_INVALID, TYPE_IMU, Imu
    m = Imu(t_us=1234, acc_x=8192, acc_y=-4096, acc_z=0, gyr_x=32800 // 4, gyr_y=-328, gyr_z=0,
            temperature=512, sensor_time=0xABCDEF, gyr_fs_dps=1000, acc_fs_g=4, read_errors=3)
    payload = m.encode()
    assert len(payload) == 27
    frames = FrameParser().feed(encode_frame(TYPE_IMU, 5, payload))
    assert frames[0].type == TYPE_IMU
    decoded = Imu.decode(frames[0].payload)
    assert decoded == m
    fx, fy, fz = decoded.acc_ms2
    assert math.isclose(fx, 9.80665)            # 8192 LSB = 1 g at +-4 g
    assert math.isclose(fy, -9.80665 / 2) and fz == 0.0
    wx, wy, _ = decoded.gyr_rad_s
    assert math.isclose(wx, math.radians(250))  # a quarter of 32800 LSB at +-1000 deg/s
    assert math.isclose(wy, -math.radians(10))  # 32.8 LSB/(deg/s) at +-1000 deg/s
    assert decoded.temperature_c == 24.0
    invalid = Imu(**{**m.__dict__, "temperature": IMU_TEMPERATURE_INVALID})
    assert invalid.temperature_c is None


def test_time_unwrapper_out_of_order_wrap_and_restart():
    from pendulum_telemetry.protocol import TimeUnwrapper
    clock = TimeUnwrapper(max_gap_us=1_000_000, step_s=0.01)
    t0 = 0xFFFFFFFF - 5000  # the 32-bit timestamp wraps during the test
    assert clock.update(t0) == (0.0, False)
    t, restarted = clock.update((t0 + 10_000) & 0xFFFFFFFF)  # across the wrap
    assert abs(t - 0.010) < 1e-12 and not restarted
    t, _ = clock.update((t0 + 9_000) & 0xFFFFFFFF)  # IMU frame stamped a little earlier
    assert abs(t - 0.009) < 1e-12
    assert abs(clock.t_s - 0.010) < 1e-12           # the axis does not move back
    t, restarted = clock.update(3_000_000)         # firmware restart: a jump of more than 1 s
    assert restarted and abs(t - 0.020) < 1e-12
    t, _ = clock.update(3_010_000)
    assert abs(t - 0.030) < 1e-12


def test_imu_angle_roundtrip():
    from pendulum_telemetry.protocol import TYPE_IMU_ANGLE, ImuAngle
    a = ImuAngle(t_us=99, theta=0.25, theta_dot=-1.5, theta_acc=0.125, bias=0.0625)
    payload = a.encode()
    assert len(payload) == 20
    frames = FrameParser().feed(encode_frame(TYPE_IMU_ANGLE, 7, payload))
    assert frames[0].type == TYPE_IMU_ANGLE and ImuAngle.decode(frames[0].payload) == a
