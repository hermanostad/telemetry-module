#!/usr/bin/env python3
"""Continuous slave -> master throughput test with the slave's built-in traffic generator, logged to CSV.

Only the master needs to be on Ethernet: the slave only needs power.

How it works: this script sends "gen on" to the master's status port (UDP 5002). The master then
asks the slave, in every frame, to fill its replies with numbered dummy data. The master counts
what arrives (bytes, numbered segments, gaps in the numbering) and drops it; this script reads
those counters every --interval seconds and writes one CSV row per sample. The request stays on
through link dropouts (the slave resumes when it is back) until "gen off", which this script
sends when it stops (Ctrl+C), unless --keep-on.

Columns (per interval unless noted):
  time_unix, elapsed_s, connected, gen_active
  throughput_kbps        generator payload received by the master
  capacity_kbps          max slave -> master payload rate at the current modem settings
  use_percent            throughput / capacity
  gen_segments, gen_lost, gen_loss_percent
                         generator segments received / missing from the numbering (= slave frames lost)
  frames_rx, frames_expected, link_quality_percent
                         frames received from the slave vs one per hop
  frames_lost, crc_errors, lbt_busy, tx_timeouts
  rssi_dbm, snr_db       averages over all frames received in the interval
  tx_dbm, sf, bw_khz, cr, master_payload, slave_payload, hop_ms   (current settings)
  total_kbytes, total_segments, total_lost                       (since the start, cumulative)

Plot with:  python tools/gen_plot.py            (newest log, live)

Examples:
    python tools/gen_logger.py                          # until Ctrl+C, 1 s samples
    python tools/gen_logger.py --duration 600 --interval 0.5
    python tools/gen_logger.py --csv received/range_500m.csv
    python tools/gen_logger.py --no-gen                 # only log the link (generator not touched)
"""

import argparse
import csv
import datetime
import os
import socket
import sys
import time

from telemetry_status import STATUS_PORT, get_status

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

COLUMNS = ["time_unix", "elapsed_s", "connected", "gen_active", "throughput_kbps", "capacity_kbps", "use_percent",
           "gen_segments", "gen_lost", "gen_loss_percent", "frames_rx", "frames_expected", "link_quality_percent",
           "frames_lost", "crc_errors", "lbt_busy", "tx_timeouts", "rssi_dbm", "snr_db", "tx_dbm", "sf", "bw_khz",
           "cr", "master_payload", "slave_payload", "hop_ms", "total_kbytes", "total_segments", "total_lost"]


def command(host, text):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(1.0)
        s.sendto(text.encode(), (host, STATUS_PORT))
        return s.recvfrom(512)[0].decode().strip()


def delta(cur, prev, key):
    """Counter change, None if unavailable or the board rebooted (counter went down)."""
    if prev is None or key not in cur or key not in prev:
        return None
    d = cur[key] - prev[key]
    return d if d >= 0 else None


def blank(v, spec=".2f"):
    return "" if v is None else format(v, spec)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="192.168.1.50", help="the master's address")
    parser.add_argument("--interval", type=float, default=1.0, help="seconds between samples (default 1)")
    parser.add_argument("--duration", type=float, help="seconds to run (default: until Ctrl+C)")
    parser.add_argument("--csv", help="output file (default: received/gen_<date_time>.csv)")
    parser.add_argument("--no-gen", action="store_true", help="do not switch the generator on/off, only log")
    parser.add_argument("--keep-on", action="store_true", help="leave the generator on when the script stops")
    args = parser.parse_args()

    _, st = get_status(args.host)
    if st is None:
        raise SystemExit(f"The master ({args.host}) does not answer on UDP {STATUS_PORT}. Check the cable, the "
                         f"laptop's IP (192.168.1.x, mask 255.255.255.0) and that the board is powered.")
    if st.get("role") != "master":
        raise SystemExit(f"{args.host} is the {st.get('role')}: the generator is controlled through the master")
    if "gen.rx_bytes" not in st:
        raise SystemExit("This firmware has no traffic generator: flash both boards with the current build.")
    print(f"Master {args.host}: link {'UP' if st.get('connected') else 'DOWN'}, SF{st.get('modem.sf')} "
          f"{st.get('modem.bw')} kHz CR4/{st.get('modem.cr')}, frames {st.get('modem.mp')}/{st.get('modem.sp')} B, "
          f"hop {st.get('frame_us', 0) / 1000:.1f} ms, TX {st.get('tx_dbm')} dBm")
    if not st.get("connected"):
        print("  The slave is not connected yet (is it powered?). Logging anyway: data starts when it connects.")

    path = args.csv or os.path.join(REPO_ROOT, "received",
                                    f"gen_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    f = open(path, "w", newline="", encoding="utf-8")
    writer = csv.writer(f)
    writer.writerow(COLUMNS)

    if not args.no_gen:
        reply = command(args.host, "gen on")
        if not reply.startswith("ok"):
            raise SystemExit(f"Master refused 'gen on': {reply}")
        print("Slave generator ON")
    print(f"Logging to {path}  (Ctrl+C to stop)\n")
    print(f"{'time':>6} {'link':>5} {'kbit/s':>7} {'use%':>5} {'segs':>5} {'lost':>5} {'LQ%':>5} "
          f"{'RSSI':>5} {'SNR':>4} {'crc':>4} {'lbt':>4}")

    start = time.time()
    prev, prev_t = st, start
    totals = {"bytes": 0, "segs": 0, "lost": 0}
    samples = 0
    rates = []
    try:
        while args.duration is None or time.time() - start < args.duration:
            next_t = start + (samples + 1) * args.interval
            time.sleep(max(0.0, next_t - time.time()))
            samples += 1
            t, cur = get_status(args.host)
            if cur is None:
                print(f"{t - start:6.1f}  master does not answer")
                continue
            dt = t - prev_t

            # Master rebooted: the generator request is gone, ask again
            if not args.no_gen and not cur.get("gen.active"):
                try:
                    command(args.host, "gen on")
                except OSError:
                    pass

            rx_bytes = delta(cur, prev, "gen.rx_bytes")
            segs = delta(cur, prev, "gen.rx_segments")
            lost = delta(cur, prev, "gen.lost")
            if lost is not None and segs is not None and lost > 100 * (segs + 1):
                lost = None  # slave rebooted: its numbering restarted
            frames = delta(cur, prev, "frames.rx")
            frame_us = cur.get("frame_us") or 0
            expected = dt * 1e6 / frame_us if frame_us else None
            sp = cur.get("modem.sp") or 0
            capacity = (sp - 9) * 8e3 / frame_us if frame_us and sp else None  # kbit/s
            kbps = rx_bytes * 8 / dt / 1000 if rx_bytes is not None and dt > 0 else None
            use = 100 * kbps / capacity if kbps is not None and capacity else None
            loss_pct = 100 * lost / (segs + lost) if lost is not None and segs is not None and segs + lost else None
            lq = min(100.0, 100 * frames / expected) if frames is not None and expected else None
            rssi = (cur["rssi_sum"] - prev["rssi_sum"]) / frames if frames else None
            snr = (cur["snr_sum"] - prev["snr_sum"]) / frames if frames else None
            if rx_bytes:
                totals["bytes"] += rx_bytes
            totals["segs"] += segs or 0
            totals["lost"] += lost or 0
            if kbps is not None and cur.get("connected"):
                rates.append(kbps)

            writer.writerow([f"{t:.3f}", f"{t - start:.2f}", cur.get("connected"), cur.get("gen.active"),
                             blank(kbps, ".3f"), blank(capacity, ".3f"), blank(use, ".1f"), blank(segs, "d"),
                             blank(lost, "d"), blank(loss_pct, ".2f"), blank(frames, "d"), blank(expected, ".1f"),
                             blank(lq, ".1f"), blank(delta(cur, prev, "frames.lost"), "d"),
                             blank(delta(cur, prev, "frames.crc_err"), "d"),
                             blank(delta(cur, prev, "frames.lbt_busy"), "d"),
                             blank(delta(cur, prev, "frames.tx_timeout"), "d"), blank(rssi, ".1f"), blank(snr, ".1f"),
                             cur.get("tx_dbm"), cur.get("modem.sf"), cur.get("modem.bw"), cur.get("modem.cr"),
                             cur.get("modem.mp"), cur.get("modem.sp"), f"{frame_us / 1000:.1f}",
                             f"{totals['bytes'] / 1000:.3f}", totals["segs"], totals["lost"]])
            f.flush()

            def col(v, w, spec):
                return ("-" if v is None else format(v, spec)).rjust(w)
            print(f"{t - start:6.1f} {'UP' if cur.get('connected') else 'DOWN':>5} {col(kbps, 7, '.2f')} "
                  f"{col(use, 5, '.0f')} {col(segs, 5, 'd')} {col(lost, 5, 'd')} {col(lq, 5, '.0f')} "
                  f"{col(rssi, 5, '.0f')} {col(snr, 4, '.0f')} {col(delta(cur, prev, 'frames.crc_err'), 4, 'd')} "
                  f"{col(delta(cur, prev, 'frames.lbt_busy'), 4, 'd')}", flush=True)
            prev, prev_t = cur, t
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        f.close()
        if not args.no_gen and not args.keep_on:
            try:
                command(args.host, "gen off")
                print("Slave generator OFF")
            except OSError:
                print("Could not switch the generator off: run again with --duration 1, or power-cycle the master.")

    elapsed = time.time() - start
    print(f"\n{elapsed:.0f} s, {totals['bytes'] / 1000:.1f} kB received, "
          f"{totals['segs']} segments, {totals['lost']} lost "
          f"({100 * totals['lost'] / max(1, totals['segs'] + totals['lost']):.2f} %)")
    if rates:
        print(f"Throughput while connected: average {sum(rates) / len(rates):.2f} kbit/s, "
              f"min {min(rates):.2f}, max {max(rates):.2f}")
    print(f"Saved {path}\nPlot:  python tools/gen_plot.py \"{path}\"")


if __name__ == "__main__":
    sys.exit(main())
