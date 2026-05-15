#!/usr/bin/env python3
"""Offline decoder for the ATK-DNESP32S3 IMU+Mic Sync text capture.

Per-line format (ASCII, one IMU sample per line):

    <ts_ms:%u>,<ax_g:%f>,<ay_g:%f>,<az_g:%f>

All values are decimal; ax_g/ay_g/az_g are acceleration in g.

Usage:

    python imu_mic_decoder.py dump.txt --out out/

Produces:

    out/imu.csv     ts_ms, ax_g, ay_g, az_g

Blank/comment lines are ignored. Malformed data lines are counted as `bad_lines`.

Since the firmware now emits plain decimal CSV, the simplest alternative is:

    pandas.read_csv('dump.txt', header=None,
                    names=['ts_ms','ax_g','ay_g','az_g'], comment='#')
"""

from __future__ import annotations

import argparse
import csv
import os
import sys
from typing import Iterable, List, Tuple


def parse_lines(lines: Iterable[str]) -> Tuple[List[Tuple[int, float, float, float]], int]:
    """Parse text lines. Returns (rows, bad_lines)."""
    rows: List[Tuple[int, float, float, float]] = []
    bad = 0
    for raw in lines:
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        parts = line.split(',')
        if len(parts) != 4:
            bad += 1
            continue
        try:
            ts_ms = int(parts[0])
            ax_g = float(parts[1])
            ay_g = float(parts[2])
            az_g = float(parts[3])
        except ValueError:
            bad += 1
            continue
        rows.append((ts_ms, ax_g, ay_g, az_g))
    return rows, bad


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('input', help='Captured text dump (one CSV line per sample)')
    ap.add_argument('--out', default='out', help='Output directory (default: out/)')
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)

    with open(args.input, 'rb') as fb:
        raw = fb.read()
    text = raw.decode('ascii', errors='ignore')
    rows, bad = parse_lines(text.splitlines())

    # Sort defensively in case of any out-of-order reception (the firmware
    # emits monotonically, but boot noise or USB-UART buffering can shuffle).
    rows.sort(key=lambda r: r[0])

    out_path = os.path.join(args.out, 'imu.csv')
    with open(out_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['ts_ms', 'ax_g', 'ay_g', 'az_g'])
        w.writerows(rows)

    print(f"parsed {len(rows)} samples, {bad} bad lines -> {out_path}",
          file=sys.stderr)


if __name__ == '__main__':
    main()
