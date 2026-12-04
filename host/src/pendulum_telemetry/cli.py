"""Command line client: read frames from the Nucleo's virtual COM port, decode them, send commands.

    pendulum-telemetry COM11                      print decoded frames
    pendulum-telemetry COM11 --stats 5            only statistics after 5 s
    pendulum-telemetry COM11 --csv out.csv --seconds 10
    pendulum-telemetry COM11 --csv tel.csv --imu-csv imu.csv --seconds 60
    pendulum-telemetry COM11 --zero               pendulum hangs at rest: set the angle zero
    pendulum-telemetry COM11 --gains -2.74 -0.286 -0.0063 -0.0083 --arm
    pendulum-telemetry COM11 --disarm

Commands are sent once after the port is opened, in the order zero, gains, arm/disarm;
the F4 confirms them with log lines. The F4 keeps balancing when this program exits.
"""
import argparse
import csv
import math
import sys
import time

import serial

from .protocol import (HOST_BAUD, TYPE_ESC_STATUS, TYPE_IMU, TYPE_IMU_ANGLE, TYPE_LOG, EscStatus, FrameParser, Imu,
                       ImuAngle, SeqTracker, TelemetryV3, VelocityEstimator, arm_frame, decode_telemetry,
                       set_gains_frame, zero_frame)

CSV_HEADER = ["t_us", "pend_counts", "fly_counts", "pend_ppr", "fly_ppr", "theta", "theta_dot", "phi", "phi_dot",
              "tau", "u_q", "mode", "flags"]
IMU_CSV_HEADER = ["t_us", "acc_x", "acc_y", "acc_z", "gyr_x", "gyr_y", "gyr_z", "temperature", "sensor_time",
                  "gyr_fs_dps", "acc_fs_g", "read_errors"]  # raw values as in the IMU frame


def _print_sample(seq: int, s, fly_dps):
    if isinstance(s, TelemetryV3):
        flags = (("Z" if s.zeroed else "-") + ("S" if s.saturated else "-")
                 + ("P" if s.pend_index_seen else "-") + ("F" if s.fly_index_seen else "-"))
        print(f"#{seq:5d} t={s.t_us / 1e6:10.6f} s  {s.mode_name:<9} "
              f"theta={math.degrees(s.theta):+8.2f} deg {math.degrees(s.theta_dot):+8.1f} deg/s  "
              f"phi={s.phi:+8.2f} rad {s.phi_dot:+7.2f} rad/s  tau={s.tau:+7.4f} N m  u_q={s.u_q:+6.2f} V  "
              f"pend={s.pend_counts:8d} fly={s.fly_counts:8d}  {flags}")
    else:  # telemetry v2 from older firmware
        fly_text = f"{fly_dps:8.1f}" if fly_dps is not None else f"{'-':>8}"
        print(f"#{seq:5d} t={s.t_us / 1e6:10.6f} s  pend={s.pend_counts:8d} ({s.pend_deg:9.2f} deg)  "
              f"fly={s.fly_counts:8d} ({s.fly_deg:10.2f} deg, {fly_text} deg/s)  v2")


def _print_imu(seq: int, m: Imu):
    f = m.acc_ms2
    w = m.gyr_rad_s
    temp = m.temperature_c
    print(f"#{seq:5d} t={m.t_us / 1e6:10.6f} s  imu  f=({f[0]:+7.3f}, {f[1]:+7.3f}, {f[2]:+7.3f}) m/s2  "
          f"w=({w[0]:+7.3f}, {w[1]:+7.3f}, {w[2]:+7.3f}) rad/s  "
          f"T={'-' if temp is None else f'{temp:.1f}'} C  errors {m.read_errors}")


def main():
    ap = argparse.ArgumentParser(prog="pendulum-telemetry", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="serial port, e.g. COM11")
    ap.add_argument("--baud", type=int, default=HOST_BAUD)
    ap.add_argument("--seconds", type=float, default=None, help="stop after this time")
    ap.add_argument("--stats", type=float, metavar="SECONDS", help="only print statistics after SECONDS")
    ap.add_argument("--csv", help="write telemetry samples to this CSV file")
    ap.add_argument("--imu-csv", help="write IMU frames (raw values and full scales) to this CSV file")
    ap.add_argument("--vel-window", type=float, default=0.05, metavar="SECONDS",
                    help="time window for the flywheel speed of v2 frames (default 0.05 s)")
    cmd = ap.add_argument_group("commands to the F4")
    cmd.add_argument("--zero", action="store_true", help="pendulum hangs at rest: take it as theta = 180 deg")
    cmd.add_argument("--gains", type=float, nargs=4, metavar=("K1", "K2", "K3", "K4"),
                     help="LQR gains in SI units (as printed by pendulum-lqr)")
    arm = cmd.add_mutually_exclusive_group()
    arm.add_argument("--arm", action="store_true", help="arm: balance once the pendulum is within 8 deg")
    arm.add_argument("--disarm", action="store_true")
    args = ap.parse_args()

    commands = []
    if args.zero:
        commands.append(zero_frame())
    if args.gains:
        commands.append(set_gains_frame(args.gains))
    if args.arm or args.disarm:
        commands.append(arm_frame(args.arm))

    duration = args.stats if args.stats else args.seconds
    parser, seq = FrameParser(), SeqTracker()
    fly_vel = VelocityEstimator(args.vel_window)
    last_esc_line, last_esc_time = None, 0.0
    counts = {}
    n_tel = 0
    first_t = last_t = None
    writer = None
    csv_file = open(args.csv, "w", newline="") if args.csv else None
    if csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(CSV_HEADER)
    imu_writer = None
    imu_file = open(args.imu_csv, "w", newline="") if args.imu_csv else None
    if imu_file:
        imu_writer = csv.writer(imu_file)
        imu_writer.writerow(IMU_CSV_HEADER)

    t_end = time.time() + duration if duration else None
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
            ser.reset_input_buffer()
            for frame in commands:
                ser.write(frame)
            while t_end is None or time.time() < t_end:
                for f in parser.feed(ser.read(4096)):
                    seq.update(f.seq)
                    counts[f.type] = counts.get(f.type, 0) + 1
                    s = decode_telemetry(f)
                    if s is not None:
                        n_tel += 1
                        first_t = s.t_us if first_t is None else first_t
                        last_t = s.t_us
                        if writer and isinstance(s, TelemetryV3):
                            writer.writerow([s.t_us, s.pend_counts, s.fly_counts, s.pend_ppr, s.fly_ppr,
                                             s.theta, s.theta_dot, s.phi, s.phi_dot, s.tau, s.u_q, s.mode, s.flags])
                        fly_dps = fly_vel.update(s.t_us, s.fly_counts, s.fly_ppr)
                        if not args.stats:
                            _print_sample(f.seq, s, fly_dps)
                    elif f.type == TYPE_ESC_STATUS:
                        line = EscStatus.decode(f.payload).summary()
                        changed = line.split('  rx ')[0] != (last_esc_line or '').split('  rx ')[0]
                        if not args.stats and (changed or time.time() - last_esc_time >= 1.0):
                            print(f"[esc] {line}")
                            last_esc_line, last_esc_time = line, time.time()
                    elif f.type == TYPE_IMU:
                        m = Imu.decode(f.payload)
                        if imu_writer:
                            imu_writer.writerow([m.t_us, m.acc_x, m.acc_y, m.acc_z, m.gyr_x, m.gyr_y, m.gyr_z,
                                                 m.temperature, m.sensor_time, m.gyr_fs_dps, m.acc_fs_g,
                                                 m.read_errors])
                        if not args.stats:
                            _print_imu(f.seq, m)
                    elif f.type == TYPE_IMU_ANGLE:
                        if not args.stats:
                            a = ImuAngle.decode(f.payload)
                            print(f"#{f.seq:5d} t={a.t_us / 1e6:10.6f} s  imu angle  theta={math.degrees(a.theta):+8.2f} deg "
                                  f"{math.degrees(a.theta_dot):+8.1f} deg/s  theta_acc={math.degrees(a.theta_acc):+8.2f} deg  "
                                  f"bias={math.degrees(a.bias):+6.3f} deg/s")
                    elif f.type == TYPE_LOG:
                        print(f"[log] {f.payload.decode(errors='replace')}")
                    elif not args.stats:
                        print(f"[type 0x{f.type:02X}] {len(f.payload)} bytes")
    except KeyboardInterrupt:
        pass
    finally:
        for f in (csv_file, imu_file):
            if f:
                f.close()

    span = ((last_t - first_t) & 0xFFFFFFFF) / 1e6 if n_tel > 1 else 0.0
    rate = (n_tel - 1) / span if span > 0 else 0.0
    print(f"frames: {sum(counts.values())} (telemetry {n_tel}, imu {counts.get(TYPE_IMU, 0)}, imu angle {counts.get(TYPE_IMU_ANGLE, 0)}, esc {counts.get(TYPE_ESC_STATUS, 0)}, log {counts.get(TYPE_LOG, 0)}), "
          f"rate {rate:.1f} Hz, lost {seq.lost}, crc errors {parser.crc_errors}, "
          f"false syncs {parser.false_syncs}, skipped bytes {parser.skipped_bytes}", file=sys.stderr)


if __name__ == "__main__":
    main()
