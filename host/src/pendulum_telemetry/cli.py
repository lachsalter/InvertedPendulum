"""Command line client: read frames from the Nucleo's virtual COM port and decode them.

    pendulum-telemetry COM11                      print decoded frames
    pendulum-telemetry COM11 --stats 5            only statistics after 5 s
    pendulum-telemetry COM11 --csv out.csv --seconds 10
"""
import argparse
import csv
import sys
import time

import serial

from .protocol import (TYPE_ESC_STATUS, TYPE_LOG, TYPE_TELEMETRY_V2, EscStatus, FrameParser, SeqTracker,
                       TelemetryV2, VelocityEstimator)


def main():
    ap = argparse.ArgumentParser(prog="pendulum-telemetry", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="serial port, e.g. COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=None, help="stop after this time")
    ap.add_argument("--stats", type=float, metavar="SECONDS", help="only print statistics after SECONDS")
    ap.add_argument("--csv", help="write telemetry samples (raw counts and PPR) to this CSV file")
    ap.add_argument("--vel-window", type=float, default=0.05, metavar="SECONDS",
                    help="time window for the flywheel speed (default 0.05 s)")
    args = ap.parse_args()

    duration = args.stats if args.stats else args.seconds
    parser, seq = FrameParser(), SeqTracker()
    fly_vel = VelocityEstimator(args.vel_window)
    last_esc_line, last_esc_time = None, 0.0
    counts = {}
    first_t = last_t = None
    writer = None
    csv_file = open(args.csv, "w", newline="") if args.csv else None
    if csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(["t_us", "pend_counts", "fly_counts", "pend_idx_counts", "fly_idx_counts", "flags",
                         "pend_ppr", "fly_ppr"])

    t_end = time.time() + duration if duration else None
    try:
        with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
            ser.reset_input_buffer()
            while t_end is None or time.time() < t_end:
                for f in parser.feed(ser.read(4096)):
                    seq.update(f.seq)
                    counts[f.type] = counts.get(f.type, 0) + 1
                    if f.type == TYPE_TELEMETRY_V2:
                        s = TelemetryV2.decode(f.payload)
                        first_t = s.t_us if first_t is None else first_t
                        last_t = s.t_us
                        if writer:
                            writer.writerow([s.t_us, s.pend_counts, s.fly_counts,
                                             s.pend_idx_counts, s.fly_idx_counts, s.flags,
                                             s.pend_ppr, s.fly_ppr])
                        fly_dps = fly_vel.update(s.t_us, s.fly_counts, s.fly_ppr)
                        if not args.stats:
                            fly_dps_text = f"{fly_dps:8.1f}" if fly_dps is not None else f"{'-':>8}"
                            print(f"#{f.seq:5d} t={s.t_us / 1e6:10.6f} s  "
                                  f"pend={s.pend_counts:8d} ({s.pend_deg:9.2f} deg)  "
                                  f"fly={s.fly_counts:8d} ({s.fly_deg:10.2f} deg, {fly_dps_text} deg/s)  "
                                  f"idx={'P' if s.pend_index_seen else '-'}"
                                  f"{'F' if s.fly_index_seen else '-'}")
                    elif f.type == TYPE_ESC_STATUS:
                        line = EscStatus.decode(f.payload).summary()
                        changed = line.split('  rx ')[0] != (last_esc_line or '').split('  rx ')[0]
                        if not args.stats and (changed or time.time() - last_esc_time >= 1.0):
                            print(f"[esc] {line}")
                            last_esc_line, last_esc_time = line, time.time()
                    elif f.type == TYPE_LOG:
                        print(f"[log] {f.payload.decode(errors='replace')}")
                    elif not args.stats:
                        print(f"[type 0x{f.type:02X}] {len(f.payload)} bytes")
    except KeyboardInterrupt:
        pass
    finally:
        if csv_file:
            csv_file.close()

    n_tel = counts.get(TYPE_TELEMETRY_V2, 0)
    span = ((last_t - first_t) & 0xFFFFFFFF) / 1e6 if n_tel > 1 else 0.0
    rate = (n_tel - 1) / span if span > 0 else 0.0
    print(f"frames: {sum(counts.values())} (telemetry {n_tel}, esc {counts.get(TYPE_ESC_STATUS, 0)}, log {counts.get(TYPE_LOG, 0)}), "
          f"rate {rate:.1f} Hz, lost {seq.lost}, crc errors {parser.crc_errors}, "
          f"false syncs {parser.false_syncs}, skipped bytes {parser.skipped_bytes}", file=sys.stderr)


if __name__ == "__main__":
    main()
