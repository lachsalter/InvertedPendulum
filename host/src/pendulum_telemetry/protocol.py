"""Host protocol of the pendulum firmware (see firmware/main/spec.md, "Host protocol").

Frame: sync 0xA5 0x5A | type u8 | len u8 | seq u16 | payload | crc16 (little-endian).
CRC-16/CCITT-FALSE over type..payload.

    parser = FrameParser()
    for frame in parser.feed(chunk_of_bytes):
        sample = decode_telemetry(frame)     # TelemetryV3 (or V2 from old recordings), else None
        if sample:
            sample.pend_deg, sample.fly_deg

        elif frame.type == TYPE_IMU:
            imu = Imu.decode(frame.payload)  # BMX160 raw values, SI units as properties
            imu.acc_ms2, imu.gyr_rad_s, imu.temperature_c

    ser.write(set_gains_frame([-2.74, -0.286, -0.0063, -0.0083]))   # commands to the F4

The encoder resolutions (PPR) come with every telemetry frame, so the host has no copy
of its own that could drift from the firmware.
"""
import binascii
import math
import struct
from collections import deque
from dataclasses import dataclass

HOST_BAUD = 230400  # Nucleo's virtual COM port (firmware/main/spec.md, "Host protocol")

SYNC = b"\xA5\x5A"
HEADER = struct.Struct("<BBH")  # type, len, seq (after the sync word)
CRC_SIZE = 2

# F4 -> PC
# 0x01: telemetry v1, retired (no PPR fields)
TYPE_LOG = 0x02
TYPE_TELEMETRY_V2 = 0x03  # retired in the firmware, still decoded for old recordings
TYPE_ESC_STATUS = 0x04
TYPE_TELEMETRY_V3 = 0x05
TYPE_IMU = 0x06
TYPE_IMU_ANGLE = 0x07

# PC -> F4
TYPE_SET_GAINS = 0x20
TYPE_ARM = 0x21
TYPE_ZERO = 0x22

# Payload length of types with a fixed size: a header announcing anything else is a
# false sync and is rejected immediately instead of waiting for len bytes.
FIXED_LENGTH = {TYPE_TELEMETRY_V2: 25, TYPE_ESC_STATUS: 19, TYPE_TELEMETRY_V3: 42, TYPE_IMU: 27, TYPE_IMU_ANGLE: 20,
                TYPE_SET_GAINS: 16, TYPE_ARM: 1, TYPE_ZERO: 0}


def counts_to_deg(counts: int, ppr: int) -> float:
    """Convert raw x4 encoder counts to degrees (unbounded, multiple turns accumulate)."""
    return counts * 360.0 / (4 * ppr)


def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR."""
    return binascii.crc_hqx(data, 0xFFFF)


@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes


@dataclass
class TelemetryV2:
    t_us: int
    pend_counts: int
    fly_counts: int
    pend_idx_counts: int
    fly_idx_counts: int
    flags: int
    pend_ppr: int
    fly_ppr: int

    FORMAT = struct.Struct("<IiiiiBHH")  # 25 bytes

    @classmethod
    def decode(cls, payload: bytes) -> "TelemetryV2":
        return cls(*cls.FORMAT.unpack(payload))

    def encode(self) -> bytes:
        return self.FORMAT.pack(self.t_us, self.pend_counts, self.fly_counts,
                                self.pend_idx_counts, self.fly_idx_counts, self.flags,
                                self.pend_ppr, self.fly_ppr)

    @property
    def pend_index_seen(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def fly_index_seen(self) -> bool:
        return bool(self.flags & 0x02)

    @property
    def pend_deg(self) -> float:
        return counts_to_deg(self.pend_counts, self.pend_ppr)

    @property
    def fly_deg(self) -> float:
        return counts_to_deg(self.fly_counts, self.fly_ppr)


MODES = {0: "OFF", 1: "ARMED", 2: "BALANCING"}


@dataclass
class TelemetryV3:
    """Encoders and balance controller, one snapshot of a control step (100 Hz)."""
    t_us: int
    pend_counts: int
    fly_counts: int
    pend_ppr: int
    fly_ppr: int
    theta: float       # rad, from upright (valid once zeroed)
    theta_dot: float   # rad/s
    phi: float         # rad, wheel relative to the pendulum, 0 at the last capture
    phi_dot: float     # rad/s
    tau: float         # N m, -K x
    u_q: float         # V, setpoint sent to the ESC
    mode: int
    flags: int

    FORMAT = struct.Struct("<IiiHHffffffBB")  # 42 bytes

    @classmethod
    def decode(cls, payload: bytes) -> "TelemetryV3":
        return cls(*cls.FORMAT.unpack(payload))

    def encode(self) -> bytes:
        return self.FORMAT.pack(self.t_us, self.pend_counts, self.fly_counts, self.pend_ppr, self.fly_ppr,
                                self.theta, self.theta_dot, self.phi, self.phi_dot, self.tau, self.u_q,
                                self.mode, self.flags)

    @property
    def pend_index_seen(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def fly_index_seen(self) -> bool:
        return bool(self.flags & 0x02)

    @property
    def zeroed(self) -> bool:
        return bool(self.flags & 0x04)

    @property
    def saturated(self) -> bool:
        return bool(self.flags & 0x08)

    @property
    def mode_name(self) -> str:
        return MODES.get(self.mode, f"?{self.mode}")

    @property
    def pend_deg(self) -> float:
        return counts_to_deg(self.pend_counts, self.pend_ppr)

    @property
    def fly_deg(self) -> float:
        return counts_to_deg(self.fly_counts, self.fly_ppr)


def decode_telemetry(frame: "Frame") -> "TelemetryV3 | TelemetryV2 | None":
    """Telemetry sample of a frame (v3, or v2 from older firmware), None for other types.

    Both have t_us, pend_counts, fly_counts, pend_ppr, fly_ppr, pend_deg and fly_deg.
    """
    if frame.type == TYPE_TELEMETRY_V3:
        return TelemetryV3.decode(frame.payload)
    if frame.type == TYPE_TELEMETRY_V2:
        return TelemetryV2.decode(frame.payload)
    return None


STANDARD_GRAVITY = 9.80665  # m/s^2 per g
IMU_TEMPERATURE_INVALID = -32768
IMU_SENSOR_TIME_US = 39.0625  # per LSB of the 24-bit sensor clock


@dataclass
class Imu:
    """BMX160 accelerometer and gyroscope, raw values of one burst read (100 Hz).

    acc is the specific force f = a - g in the sensor's axes (at rest and flat: z = +1 g),
    gyr the angular rate of the sensor (right-hand rule). The full scales come with every
    frame, like the encoder PPR, so the host needs no copy of the firmware's configuration.
    """
    t_us: int
    acc_x: int
    acc_y: int
    acc_z: int
    gyr_x: int
    gyr_y: int
    gyr_z: int
    temperature: int     # 23 degC + raw / 512, IMU_TEMPERATURE_INVALID: no value
    sensor_time: int     # 24-bit sensor clock, IMU_SENSOR_TIME_US per LSB
    gyr_fs_dps: int      # gyro full scale, 125 .. 2000 deg/s
    acc_fs_g: int        # accel full scale, 2 .. 16 g
    read_errors: int     # failed I2C reads since power-up

    FORMAT = struct.Struct("<I3h3hhIHBH")  # 27 bytes

    @classmethod
    def decode(cls, payload: bytes) -> "Imu":
        return cls(*cls.FORMAT.unpack(payload))

    def encode(self) -> bytes:
        return self.FORMAT.pack(self.t_us, self.acc_x, self.acc_y, self.acc_z, self.gyr_x, self.gyr_y, self.gyr_z,
                                self.temperature, self.sensor_time, self.gyr_fs_dps, self.acc_fs_g, self.read_errors)

    @property
    def acc_ms2(self) -> tuple[float, float, float]:
        """Specific force in m/s^2: 32768 LSB = full scale."""
        k = self.acc_fs_g * STANDARD_GRAVITY / 32768
        return self.acc_x * k, self.acc_y * k, self.acc_z * k

    @property
    def gyr_rad_s(self) -> tuple[float, float, float]:
        """Angular rate in rad/s: 32800 LSB = full scale (16.4 LSB/(deg/s) at 2000 deg/s)."""
        k = math.radians(self.gyr_fs_dps / 32800)
        return self.gyr_x * k, self.gyr_y * k, self.gyr_z * k

    @property
    def temperature_c(self) -> float | None:
        if self.temperature == IMU_TEMPERATURE_INVALID:
            return None
        return 23.0 + self.temperature / 512


@dataclass
class ImuAngle:
    """Pendulum angle estimated on the F4 from one IMU sample (firmware ImuTheta, imu_theta.md)."""
    t_us: int          # same stamp as the IMU frame it was computed from
    theta: float       # rad, fused, 0 upright, wrapped to +-pi
    theta_dot: float   # rad/s, gyro about the pivot axis
    theta_acc: float   # rad, motion-compensated accelerometer angle
    bias: float        # rad/s, remaining gyro bias estimated by the filter

    FORMAT = struct.Struct("<Iffff")  # 20 bytes

    @classmethod
    def decode(cls, payload: bytes) -> "ImuAngle":
        return cls(*cls.FORMAT.unpack(payload))

    def encode(self) -> bytes:
        return self.FORMAT.pack(self.t_us, self.theta, self.theta_dot, self.theta_acc, self.bias)


ESC_STATES = {0: "BOOT", 1: "WAIT_HOST", 2: "ALIGN", 3: "IDLE", 4: "RUN", 5: "FAULT"}
ESC_FAULTS = ("timeout", "overvoltage", "undervoltage", "overtemperature", "overcurrent", "encoder", "overspeed")


@dataclass
class EscStatus:
    """Flywheel ESC state relayed by the F4 (firmware/common/host_protocol.hpp)."""
    esc_state: int
    esc_faults: int
    link: int
    vbus_mv: int
    velocity: float    # rad/s, from the ESC's encoder
    i_q: float         # A
    status_rx: int     # status frames the F4 received from the ESC
    link_errors: int   # frames on the ESC link rejected by the F4

    FORMAT = struct.Struct("<BBBHffIH")  # 19 bytes

    @classmethod
    def decode(cls, payload: bytes) -> "EscStatus":
        return cls(*cls.FORMAT.unpack(payload))

    def encode(self) -> bytes:
        return self.FORMAT.pack(self.esc_state, self.esc_faults, self.link, self.vbus_mv,
                                self.velocity, self.i_q, self.status_rx, self.link_errors)

    @property
    def link_ok(self) -> bool:
        return bool(self.link & 0x01)

    @property
    def enable(self) -> bool:
        return bool(self.link & 0x02)

    @property
    def state_name(self) -> str:
        return ESC_STATES.get(self.esc_state, f"?{self.esc_state}")

    @property
    def fault_names(self) -> list[str]:
        return [name for bit, name in enumerate(ESC_FAULTS) if self.esc_faults & (1 << bit)]

    def summary(self) -> str:
        if not self.link_ok:
            return "ESC: no link"
        faults = ",".join(self.fault_names) or "-"
        return (f"ESC {self.state_name}  faults {faults}  {self.vbus_mv / 1000:.2f} V  "
                f"{'enable' if self.enable else 'off'}  rx {self.status_rx}  err {self.link_errors}")


class FrameParser:
    """Incremental frame parser: feed arbitrary byte chunks, get complete, CRC-checked frames.

    On a CRC mismatch the candidate frame is discarded and the search resumes one byte
    after its sync word, so a false sync inside a payload costs nothing but a re-scan.
    A false sync of a fixed-length type with the wrong len is rejected right away; one
    of an unknown type only delays decoding until its announced length has arrived.
    """

    def __init__(self):
        self._buf = bytearray()
        self.crc_errors = 0
        self.false_syncs = 0  # headers rejected for a length that does not fit their type
        self.skipped_bytes = 0  # bytes discarded while searching for a sync word

    def feed(self, data: bytes) -> list[Frame]:
        self._buf += data
        frames = []
        while True:
            start = self._buf.find(SYNC)
            if start < 0:
                # keep a trailing 0xA5, it may be the first half of the next sync word
                keep = 1 if self._buf[-1:] == SYNC[:1] else 0
                self.skipped_bytes += len(self._buf) - keep
                del self._buf[:len(self._buf) - keep]
                break
            if start:
                self.skipped_bytes += start
                del self._buf[:start]

            if len(self._buf) < len(SYNC) + HEADER.size:
                break
            ftype, length, seq = HEADER.unpack_from(self._buf, len(SYNC))
            if FIXED_LENGTH.get(ftype, length) != length:
                self.false_syncs += 1
                del self._buf[:1]  # resume the search after this sync byte
                continue
            total = len(SYNC) + HEADER.size + length + CRC_SIZE
            if len(self._buf) < total:
                break

            body = bytes(self._buf[len(SYNC):total - CRC_SIZE])
            (crc,) = struct.unpack_from("<H", self._buf, total - CRC_SIZE)
            if crc16_ccitt(body) != crc:
                self.crc_errors += 1
                del self._buf[:1]  # resume the search after this sync byte
                continue

            frames.append(Frame(ftype, seq, body[HEADER.size:]))
            del self._buf[:total]
        return frames


class VelocityEstimator:
    """Speed from raw counts by differencing over a sliding time window.

    One count at a short frame interval is a large speed step (flywheel: 0.45 deg per count,
    so 90 deg/s at 5 ms), so the difference is taken across the oldest sample that is at
    least window_s old: resolution 360 / (4 * ppr * window_s) deg/s, delay ~window_s / 2.
    window_s = 0 differences consecutive samples (no averaging beyond one frame).
    """

    def __init__(self, window_s: float = 0.05):
        self.window_us = int(window_s * 1e6)
        self._samples = deque()  # (t_us, counts)

    def update(self, t_us: int, counts: int, ppr: int) -> float | None:
        """Add a sample and return the speed in deg/s, or None until the window is filled."""
        self._samples.append((t_us, counts))
        # Drop samples as long as the next-oldest one still spans the full window
        while len(self._samples) > 2 and ((t_us - self._samples[1][0]) & 0xFFFFFFFF) >= self.window_us:
            self._samples.popleft()
        t0, c0 = self._samples[0]
        dt_us = (t_us - t0) & 0xFFFFFFFF  # t_us wraps after 2^32 us
        if dt_us == 0 or dt_us < self.window_us:
            return None
        return counts_to_deg(counts - c0, ppr) / (dt_us * 1e-6)


class TimeUnwrapper:
    """Continuous time axis in seconds from the firmware's wrapping 32-bit microsecond timestamps.

    All frame types stamp with the same clock (TIM5), but they do not arrive in timestamp
    order: an IMU frame carries the start of its I2C read, a little before the telemetry
    frame sent just ahead of it. So a timestamp may lie slightly behind the newest one;
    it gets its own place on the axis without moving the axis back. A jump of more than
    max_gap_us in either direction is a firmware restart (timestamps start over): the
    axis continues one step_s after the newest point instead of jumping.
    """

    def __init__(self, max_gap_us: int = 1_000_000, step_s: float = 0.01):
        self.max_gap_us = max_gap_us
        self.step_s = step_s
        self.last_us = None
        self.t_s = 0.0  # time of the newest timestamp

    def update(self, t_us: int) -> tuple[float, bool]:
        """Seconds on the axis for t_us, and whether a restart was detected just now."""
        if self.last_us is None:
            self.last_us = t_us
            return self.t_s, False
        d_us = ((t_us - self.last_us + 0x80000000) & 0xFFFFFFFF) - 0x80000000  # signed, across the wrap
        if abs(d_us) > self.max_gap_us:
            self.t_s += self.step_s
            self.last_us = t_us
            return self.t_s, True
        t = self.t_s + d_us * 1e-6
        if d_us > 0:
            self.t_s, self.last_us = t, t_us
        return t, False

    def reset(self):
        """Continue the axis from here with the next timestamp (e.g. after a reconnect)."""
        self.last_us = None


class SeqTracker:
    """Counts frames lost on the link from gaps in the 16-bit sequence number."""

    def __init__(self):
        self.last = None
        self.lost = 0

    def update(self, seq: int):
        if self.last is not None:
            self.lost += (seq - self.last - 1) & 0xFFFF
        self.last = seq


def encode_frame(ftype: int, seq: int, payload: bytes) -> bytes:
    """Build a frame like the firmware does (commands to the F4, tests, simulations)."""
    body = HEADER.pack(ftype, len(payload), seq & 0xFFFF) + payload
    return SYNC + body + struct.pack("<H", crc16_ccitt(body))


# ---------------------------------------------------------------- commands PC -> F4
# The F4 ignores the sequence number of commands; it answers with log lines.

def set_gains_frame(k, seq: int = 0) -> bytes:
    """K = (k1, k2, k3, k4) in SI units, tau = -(k1 theta + k2 theta_dot + k3 phi + k4 phi_dot)."""
    k = [float(v) for v in k]
    if len(k) != 4 or not all(math.isfinite(v) for v in k):
        raise ValueError("need four finite gains")
    return encode_frame(TYPE_SET_GAINS, seq, struct.pack("<4f", *k))


def arm_frame(on: bool, seq: int = 0) -> bytes:
    return encode_frame(TYPE_ARM, seq, bytes([1 if on else 0]))


def zero_frame(seq: int = 0) -> bytes:
    """Pendulum hangs at rest: the F4 takes this position as theta = 180 deg."""
    return encode_frame(TYPE_ZERO, seq, b"")
