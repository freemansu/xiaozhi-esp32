#!/usr/bin/env python3
"""Real-time receiver for ATK-DNESP32S3 IMU+Mic Sync — text CSV mode.

Wire-protocol reference: docs/imu_mic_sync_protocol.md

Per-line format (ASCII, one IMU sample per line, LF-terminated):

    <ts_us:%u>,<ax:%d>,<ay:%d>,<az:%d>

All values are DECIMAL. ts_us is the low 32 bits of the device timer in
microseconds (wraps every ~71 minutes). ax/ay/az are signed int16.

Example:

    100884214,100,0,16384

Quick start:

    pip install pyserial
    python3 tools/imu_mic_sync_receiver.py /dev/ttyUSB0

As a library:

    from imu_mic_sync_receiver import ImuMicSyncReceiver, ImuFrame

    with ImuMicSyncReceiver('/dev/ttyUSB0') as rx:
        for frame in rx.stream():
            print(frame.ts_us, frame.ax, frame.ay, frame.az)
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from typing import Iterator, Optional, Tuple

try:
    import serial
except ImportError:
    print("Install pyserial first:  pip install pyserial", file=sys.stderr)
    sys.exit(1)


IMU_G_PER_COUNT = 1.0 / 16384.0   # ±2g @ 14-bit


@dataclass(frozen=True)
class ImuFrame:
    """One QMA6100P 3-axis accelerometer sample parsed from a text line."""
    ts_us: int
    ax: int
    ay: int
    az: int

    @property
    def g(self) -> Tuple[float, float, float]:
        return (self.ax * IMU_G_PER_COUNT,
                self.ay * IMU_G_PER_COUNT,
                self.az * IMU_G_PER_COUNT)


def _parse_line(line: str) -> Optional[ImuFrame]:
    """Parse one CSV line. Returns None for blank/comment/malformed lines.

    Fields are decimal: ts_us (u32), ax/ay/az (signed int16).
    """
    line = line.strip()
    if not line or line.startswith('#'):
        return None
    parts = line.split(',')
    if len(parts) != 4:
        return None
    try:
        ts_us = int(parts[0])
        ax = int(parts[1])
        ay = int(parts[2])
        az = int(parts[3])
    except ValueError:
        return None
    return ImuFrame(ts_us=ts_us, ax=ax, ay=ay, az=az)


class ImuMicSyncReceiver:
    """Streaming line-oriented parser over a serial port.

    Reads ASCII text from the device, splits on LF, and yields `ImuFrame`
    objects via `stream()`. Tracks `bad_lines` (parse failures) as a
    stream-quality metric.
    """

    def __init__(self,
                 port: str,
                 baud: int = 115200,
                 read_chunk: int = 4096,
                 timeout: float = 1.0):
        self._port_name = port
        self._baud = baud
        self._read_chunk = read_chunk
        self._timeout = timeout
        self._ser: Optional[serial.Serial] = None
        self._buf = bytearray()
        self.bad_lines: int = 0
        self.frames_parsed: int = 0

    # -- lifecycle ----------------------------------------------------------

    def open(self) -> None:
        if self._ser is None:
            self._ser = serial.Serial(self._port_name, self._baud,
                                      timeout=self._timeout)

    def close(self) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def __enter__(self) -> 'ImuMicSyncReceiver':
        self.open()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    # -- iteration ----------------------------------------------------------

    def stream(self) -> Iterator[ImuFrame]:
        """Yield frames forever (until the caller stops or the port closes)."""
        if self._ser is None:
            self.open()
        ser = self._ser
        assert ser is not None
        while True:
            chunk = ser.read(self._read_chunk)
            if chunk:
                self._buf.extend(chunk)
            yield from self._drain()

    def feed(self, data: bytes) -> Iterator[ImuFrame]:
        """Push pre-captured bytes (file/socket/test) and yield ready frames."""
        if data:
            self._buf.extend(data)
        yield from self._drain()

    def _drain(self) -> Iterator[ImuFrame]:
        while True:
            nl = self._buf.find(b'\n')
            if nl < 0:
                # No complete line yet; cap buffer growth in case of garbage.
                if len(self._buf) > 4096:
                    self._buf.clear()
                    self.bad_lines += 1
                return
            line_bytes = bytes(self._buf[:nl])
            del self._buf[:nl + 1]
            try:
                line = line_bytes.decode('ascii', errors='strict').rstrip('\r')
            except UnicodeDecodeError:
                self.bad_lines += 1
                continue
            frame = _parse_line(line)
            if frame is None:
                if line:    # blank lines silently ignored
                    self.bad_lines += 1
                continue
            self.frames_parsed += 1
            yield frame


# ---------------------------------------------------------------------------
# Demo CLI
# ---------------------------------------------------------------------------

def _demo(port: str, baud: int) -> None:
    count = 0
    last_imu: Optional[ImuFrame] = None
    last_print = time.time()
    print(f"Connecting to {port} @ {baud} bps...")
    with ImuMicSyncReceiver(port, baud) as rx:
        print("Streaming. Ctrl-C to stop.\n")
        try:
            for frame in rx.stream():
                count += 1
                last_imu = frame
                now = time.time()
                if now - last_print < 1.0:
                    continue
                last_print = now
                gx, gy, gz = last_imu.g
                print(f"frames={count:6d}  bad_lines={rx.bad_lines:4d}  "
                      f"ts_us={last_imu.ts_us:>16d}  "
                      f"g=({gx:+.3f},{gy:+.3f},{gz:+.3f})")
        except KeyboardInterrupt:
            print()
            print(f"final: frames={count}  bad_lines={rx.bad_lines}")


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Real-time receiver for ATK-DNESP32S3 IMU+Mic Sync (text mode).")
    ap.add_argument('port', help='Serial port path, e.g. /dev/ttyUSB0 or COM3')
    ap.add_argument('--baud', type=int, default=115200,
                    help='Baud rate (default 115200)')
    args = ap.parse_args()
    _demo(args.port, args.baud)


if __name__ == '__main__':
    main()
