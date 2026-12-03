#!/usr/bin/env python3
"""Plot a generator test logged by gen_logger.py: throughput, loss, RSSI, SNR and errors over time.

By default the newest received/gen_*.csv is shown and the plot follows the file while the logger
is still writing it (refreshed every second). Close the window to stop.

Panels (shared time axis; periods with the link down are shaded red):
  1. Throughput, kbit/s, with the capacity at the current modem settings (dashed)
  2. Loss, %: generator data lost, and frames missing (100 - link quality)
  3. RSSI, dBm
  4. SNR, dB
  5. Errors per sample: CRC errors, transmissions skipped by LBT (channel busy)

Needs matplotlib (pip install matplotlib).

Examples:
    python tools/gen_plot.py                                   # newest log, live
    python tools/gen_plot.py received/gen_20261203_140000.csv  # a given log
    python tools/gen_plot.py --static --save result.png        # draw once and save a PNG
    python tools/gen_plot.py --window 120                      # live: only the last 120 s
"""

import argparse
import csv
import glob
import math
import os
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Reference palette (dataviz skill, light mode)
SURFACE = "#fcfcfb"
TEXT = "#0b0b0b"
TEXT_2 = "#52514e"
GRID = "#e4e3df"
SERIES_1 = "#2a78d6"  # blue
SERIES_2 = "#eb6834"  # orange
REFERENCE = "#8c8b86"  # neutral gray for the capacity reference line
CRITICAL = "#d03b3b"  # status: link down


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def read(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    cols = {}
    for key in ("elapsed_s", "connected", "throughput_kbps", "capacity_kbps", "gen_loss_percent",
                "link_quality_percent", "rssi_dbm", "snr_db", "crc_errors", "lbt_busy", "total_kbytes",
                "total_segments", "total_lost", "sf", "bw_khz", "cr", "slave_payload", "hop_ms", "tx_dbm"):
        cols[key] = [num(r.get(key)) for r in rows]
    cols["missing_pct"] = [100 - v if not math.isnan(v) else math.nan for v in cols["link_quality_percent"]]
    return rows, cols


def down_spans(t, connected):
    """[(start, end)] where the link was down."""
    spans, start = [], None
    for i, (x, c) in enumerate(zip(t, connected)):
        if c != 1 and start is None:
            start = t[i - 1] if i > 0 else x
        elif c == 1 and start is not None:
            spans.append((start, x))
            start = None
    if start is not None:
        spans.append((start, t[-1]))
    return spans


def summary(rows, c):
    if not rows:
        return "Waiting for data..."
    last = rows[-1]
    up = [k for k, conn in zip(c["throughput_kbps"], c["connected"]) if conn == 1 and not math.isnan(k)]
    segs, lost = c["total_segments"][-1], c["total_lost"][-1]
    avg = f"{sum(up) / len(up):.2f} kbit/s avg (while connected)" if up else "no data yet"
    loss = f"{100 * lost / (segs + lost):.2f} % lost" if segs + lost > 0 else ""
    modem = (f"SF{last.get('sf')} · {last.get('bw_khz')} kHz · CR 4/{last.get('cr')} · "
             f"slave frames {last.get('slave_payload')} B · hop {last.get('hop_ms')} ms · TX {last.get('tx_dbm')} dBm")
    return f"{c['elapsed_s'][-1]:.0f} s · {avg} · {c['total_kbytes'][-1]:.1f} kB · {loss}\n{modem}"


def setup_axes(plt):
    fig, axes = plt.subplots(5, 1, sharex=True, figsize=(11, 10),
                             gridspec_kw={"height_ratios": [1.4, 1, 1, 1, 0.8]})
    fig.patch.set_facecolor(SURFACE)
    return fig, axes


def style(ax, ylabel):
    ax.set_facecolor(SURFACE)
    ax.set_ylabel(ylabel, color=TEXT_2, fontsize=9)
    ax.grid(True, axis="y", color=GRID, linewidth=0.8)
    ax.tick_params(colors=TEXT_2, labelsize=8, length=0)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)


def draw(fig, axes, path, rows, c, window):
    t = c["elapsed_s"]
    for ax in axes:
        ax.clear()
    lw = 2 if len(t) < 300 else 1.2
    marker = dict(marker="o", markersize=3) if len(t) < 60 else {}

    a = axes[0]
    a.plot(t, c["throughput_kbps"], color=SERIES_1, linewidth=lw, label="throughput", **marker)
    a.plot(t, c["capacity_kbps"], color=REFERENCE, linewidth=1.2, linestyle="--", label="capacity")
    style(a, "Throughput\nkbit/s")
    a.set_ylim(bottom=0)

    a = axes[1]
    a.plot(t, c["gen_loss_percent"], color=SERIES_1, linewidth=lw, label="data lost", **marker)
    a.plot(t, c["missing_pct"], color=SERIES_2, linewidth=lw, label="frames missing (100 − LQ)", **marker)
    style(a, "Loss\n%")
    a.set_ylim(bottom=0)

    a = axes[2]
    a.plot(t, c["rssi_dbm"], color=SERIES_1, linewidth=lw, **marker)
    style(a, "RSSI\ndBm")

    a = axes[3]
    a.plot(t, c["snr_db"], color=SERIES_1, linewidth=lw, **marker)
    style(a, "SNR\ndB")

    a = axes[4]
    a.step(t, c["crc_errors"], where="post", color=SERIES_1, linewidth=lw, label="CRC errors")
    a.step(t, c["lbt_busy"], where="post", color=SERIES_2, linewidth=lw, label="LBT skips")
    style(a, "Errors\nper sample")
    a.set_ylim(bottom=0)
    a.set_xlabel("Time since start [s]", color=TEXT_2, fontsize=9)

    spans = down_spans(t, c["connected"]) if t else []
    for ax in axes:
        for s, e in spans:
            ax.axvspan(s, e, color=CRITICAL, alpha=0.12, linewidth=0)
    if spans:  # legend entry for the shading, once
        axes[0].axvspan(math.nan, math.nan, color=CRITICAL, alpha=0.12, label="link down")
    # Legends sit above the data: give those panels 35 % headroom
    for ax, keys in ((axes[0], ("throughput_kbps", "capacity_kbps")), (axes[1], ("gen_loss_percent", "missing_pct")),
                     (axes[4], ("crc_errors", "lbt_busy"))):
        top = max([v for k in keys for v in c[k] if not math.isnan(v)] or [1])
        ax.set_ylim(0, max(top, 1) * 1.35)
        ax.legend(loc="upper left", fontsize=8, frameon=False, labelcolor=TEXT_2, ncol=3)

    if t and window:
        axes[0].set_xlim(max(0, t[-1] - window), t[-1] + 1)
    fig.suptitle(f"Slave → master generator test · {os.path.basename(path)}", color=TEXT, fontsize=11,
                 x=0.01, ha="left", y=0.995)
    axes[0].set_title(summary(rows, c), color=TEXT_2, fontsize=8.5, loc="left")
    fig.tight_layout(rect=(0, 0, 1, 0.985), h_pad=0.6)


def newest_log():
    logs = sorted(glob.glob(os.path.join(REPO_ROOT, "received", "gen_*.csv")), key=os.path.getmtime)
    return logs[-1] if logs else None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("csv", nargs="?", help="log file (default: newest received/gen_*.csv)")
    parser.add_argument("--static", action="store_true", help="draw once instead of following the file")
    parser.add_argument("--window", type=float, help="live: show only the last N seconds")
    parser.add_argument("--save", help="save the plot as an image (PNG/PDF/SVG) and exit")
    args = parser.parse_args()

    path = args.csv or newest_log()
    if not path or not os.path.exists(path):
        raise SystemExit("No log found: run tools/gen_logger.py first, or give the CSV path")

    try:
        import matplotlib
        if args.save:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        raise SystemExit("matplotlib is missing: pip install matplotlib")

    fig, axes = setup_axes(plt)
    rows, c = read(path)
    draw(fig, axes, path, rows, c, args.window)

    if args.save:
        fig.savefig(args.save, dpi=150, facecolor=SURFACE)
        print(f"Saved {args.save}")
        return
    if args.static:
        plt.show()
        return

    print(f"Following {path} (close the window to stop)")
    size = os.path.getsize(path)
    while plt.fignum_exists(fig.number):
        plt.pause(1.0)
        new_size = os.path.getsize(path)
        if new_size != size:
            size = new_size
            rows, c = read(path)
            draw(fig, axes, path, rows, c, args.window)
            fig.canvas.draw_idle()


if __name__ == "__main__":
    sys.exit(main())
