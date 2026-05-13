#!/usr/bin/env python3
"""Real-time receiver for the ATK-DNESP32S3 IMU+Mic Sync UART protocol.

Wire-protocol reference: docs/imu_mic_sync_protocol.md
Offline decoder (file → wav/csv): tools/imu_mic_decoder.py

Quick start:

    pip install pyserial
    python3 tools/imu_mic_sync_receiver.py /dev/ttyUSB0

As a library:

    from imu_mic_sync_receiver import (
        ImuMicSyncReceiver, AudioFrame, ImuFrame, StatFrame,
    )

    with ImuMicSyncReceiver('/dev/ttyUSB0') as rx:
        for frame in rx.stream():
            if isinstance(frame, AudioFrame):
                # frame.pcm is a tuple of 80 int16 samples (10 ms @ 8 kHz)
                ...
            elif isinstance(frame, ImuFrame):
                # frame.ax/ay/az are raw int16; frame.g is (gx, gy, gz) in g units
                ...
            elif isinstance(frame, StatFrame):
                # cumulative-since-boot drop counters and uptime_ms
                ...
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from dataclasses import dataclass
from typing import Iterator, Optional, Tuple, Union

try:
    import serial
except ImportError:
    print("Install pyserial first:  pip install pyserial", file=sys.stderr)
    sys.exit(1)


# ---------------------------------------------------------------------------
# Protocol constants — must match docs/imu_mic_sync_protocol.md
# ---------------------------------------------------------------------------

SYNC0, SYNC1 = 0xA5, 0x5A
TYPE_AUDIO, TYPE_IMU, TYPE_STAT = 0x01, 0x02, 0xFF
HEADER_LEN = 15
CRC_LEN = 2
MAX_PAYLOAD = 480  # protocol upper bound; any larger value is treated as noise

AUDIO_SAMPLE_RATE = 8000
AUDIO_SAMPLES_PER_FRAME = 80
AUDIO_PAYLOAD_BYTES = AUDIO_SAMPLES_PER_FRAME * 2   # 160
IMU_PAYLOAD_BYTES = 6
STAT_PAYLOAD_BYTES = 16
AUDIO_FRAME_US = AUDIO_SAMPLES_PER_FRAME * 1_000_000 // AUDIO_SAMPLE_RATE  # 10_000

IMU_G_PER_COUNT = 1.0 / 16384.0  # ±2g @ 14-bit


# ---------------------------------------------------------------------------
# CRC-16/CCITT-FALSE
# ---------------------------------------------------------------------------

def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE.

    Parameters: poly=0x1021, init=0xFFFF, no reflection, no xorout.
    Test vectors:
      crc16_ccitt(b'')          == 0xFFFF
      crc16_ccitt(b'A')         == 0xB915
      crc16_ccitt(b'123456789') == 0x29B1
    """
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


# ---------------------------------------------------------------------------
# Frame dataclasses
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class AudioFrame:
    """One 10 ms PCM block @ 8 kHz / 16-bit / mono.

    `ts_us` is the timestamp of the LAST sample (firmware captures it after
    `i2s_channel_read` returns). For the first sample, use
    `first_sample_ts_us`.
    """
    ts_us: int
    seq: int
    pcm: Tuple[int, ...]   # 80 int16 samples, oldest first

    @property
    def first_sample_ts_us(self) -> int:
        return self.ts_us - AUDIO_FRAME_US


@dataclass(frozen=True)
class ImuFrame:
    """One QMA6100P 3-axis accelerometer sample.

    Raw 14-bit signed values, range ±2g. Convert to g units with `g` property.
    """
    ts_us: int
    seq: int
    ax: int
    ay: int
    az: int

    @property
    def g(self) -> Tuple[float, float, float]:
        return (self.ax * IMU_G_PER_COUNT,
                self.ay * IMU_G_PER_COUNT,
                self.az * IMU_G_PER_COUNT)


@dataclass(frozen=True)
class StatFrame:
    """1 Hz device heartbeat with cumulative-since-boot drop counters."""
    ts_us: int
    seq: int
    audio_drop: int
    imu_drop: int
    uart_drop: int
    uptime_ms: int


Frame = Union[AudioFrame, ImuFrame, StatFrame]


# ---------------------------------------------------------------------------
# Receiver
# ---------------------------------------------------------------------------

class ImuMicSyncReceiver:
    """Streaming parser over a serial port.

    Implements the state machine from docs/imu_mic_sync_protocol.md §7.1:
    sliding 1-byte resync on SYNC mismatch, LEN-bound check, and CRC
    validation. Unknown TYPE frames with a valid CRC are skipped (not
    reported as bad bytes).

    Attributes:
        bad_bytes: cumulative count of bytes skipped during resync. Treat
            as a stream-quality metric — a few hundred at boot is normal
            (bootloader noise), thereafter it should grow very slowly.
        frames_parsed: total successful frame decodes since open.
    """

    def __init__(self,
                 port: str,
                 baud: int = 921600,
                 read_chunk: int = 4096,
                 timeout: float = 1.0):
        self._port_name = port
        self._baud = baud
        self._read_chunk = read_chunk
        self._timeout = timeout
        self._ser: Optional[serial.Serial] = None
        self._buf = bytearray()
        self.bad_bytes: int = 0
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

    # -- public iteration ---------------------------------------------------

    def stream(self) -> Iterator[Frame]:
        """Yield frames forever. Returns when the serial port closes.

        Caller controls termination by breaking the loop or calling close().
        """
        if self._ser is None:
            self.open()
        ser = self._ser
        assert ser is not None
        while True:
            chunk = ser.read(self._read_chunk)
            if chunk:
                self._buf.extend(chunk)
            for frame in self._drain():
                yield frame

    def feed(self, data: bytes) -> Iterator[Frame]:
        """Push pre-captured bytes (e.g. from a file or socket) and yield
        any complete frames.

        Useful for testing, replay, or integrating into an asyncio event
        loop where the caller owns the read side.
        """
        if data:
            self._buf.extend(data)
        yield from self._drain()

    # -- internal -----------------------------------------------------------

    def _drain(self) -> Iterator[Frame]:
        buf = self._buf
        ptr = 0
        n = len(buf)

        while ptr + HEADER_LEN + CRC_LEN <= n:
            # SYNC
            if buf[ptr] != SYNC0 or buf[ptr + 1] != SYNC1:
                ptr += 1
                self.bad_bytes += 1
                continue

            # LEN sanity
            plen = buf[ptr + 3] | (buf[ptr + 4] << 8)
            if plen > MAX_PAYLOAD:
                ptr += 1
                self.bad_bytes += 1
                continue

            total = HEADER_LEN + plen + CRC_LEN
            if ptr + total > n:
                break   # incomplete frame — wait for more bytes

            # CRC
            crc_in = bytes(buf[ptr + 2: ptr + HEADER_LEN + plen])
            crc_actual = crc16_ccitt(crc_in)
            crc_expected = (buf[ptr + HEADER_LEN + plen]
                            | (buf[ptr + HEADER_LEN + plen + 1] << 8))
            if crc_actual != crc_expected:
                ptr += 1
                self.bad_bytes += 1
                continue

            frame = self._decode(buf, ptr, plen)
            ptr += total
            self.frames_parsed += 1
            if frame is not None:
                yield frame

        # Drop consumed prefix; keep tail for next round
        if ptr > 0:
            del buf[:ptr]

    def _decode(self, buf: bytearray, ptr: int, plen: int) -> Optional[Frame]:
        ftype = buf[ptr + 2]
        ts_us = struct.unpack_from('<Q', buf, ptr + 5)[0]
        seq = struct.unpack_from('<H', buf, ptr + 13)[0]
        payload_view = memoryview(buf)[ptr + HEADER_LEN: ptr + HEADER_LEN + plen]

        if ftype == TYPE_AUDIO and plen == AUDIO_PAYLOAD_BYTES:
            pcm = struct.unpack(f'<{AUDIO_SAMPLES_PER_FRAME}h',
                                payload_view.tobytes())
            return AudioFrame(ts_us=ts_us, seq=seq, pcm=pcm)

        if ftype == TYPE_IMU and plen == IMU_PAYLOAD_BYTES:
            ax, ay, az = struct.unpack('<hhh', payload_view.tobytes())
            return ImuFrame(ts_us=ts_us, seq=seq, ax=ax, ay=ay, az=az)

        if ftype == TYPE_STAT and plen == STAT_PAYLOAD_BYTES:
            a, i, u, up = struct.unpack('<IIII', payload_view.tobytes())
            return StatFrame(ts_us=ts_us, seq=seq, audio_drop=a,
                             imu_drop=i, uart_drop=u, uptime_ms=up)

        # Valid CRC but unrecognized TYPE/plen combo — skip without
        # penalizing bad_bytes (forward-compatible per protocol §11).
        return None


# ---------------------------------------------------------------------------
# Demo CLI: print frame counts and latest IMU sample once per second
# ---------------------------------------------------------------------------

def _demo(port: str, baud: int) -> None:
    audio_count = imu_count = stat_count = 0
    last_imu: Optional[ImuFrame] = None
    last_stat: Optional[StatFrame] = None
    prev_stat: Optional[StatFrame] = None
    last_print = time.time()

    print(f"Connecting to {port} @ {baud} bps...")
    with ImuMicSyncReceiver(port, baud) as rx:
        print("Streaming. Ctrl-C to stop.\n")
        try:
            for frame in rx.stream():
                if isinstance(frame, AudioFrame):
                    audio_count += 1
                elif isinstance(frame, ImuFrame):
                    imu_count += 1
                    last_imu = frame
                elif isinstance(frame, StatFrame):
                    stat_count += 1
                    prev_stat = last_stat
                    last_stat = frame

                now = time.time()
                if now - last_print < 1.0:
                    continue
                last_print = now

                line = (f"audio={audio_count:6d}  imu={imu_count:6d}  "
                        f"stat={stat_count:3d}  bad_bytes={rx.bad_bytes:5d}")
                if last_imu is not None:
                    gx, gy, gz = last_imu.g
                    line += f"  g=({gx:+.2f},{gy:+.2f},{gz:+.2f})"
                if last_stat is not None and prev_stat is not None:
                    da = last_stat.audio_drop - prev_stat.audio_drop
                    di = last_stat.imu_drop - prev_stat.imu_drop
                    du = last_stat.uart_drop - prev_stat.uart_drop
                    line += f"  Δdrops a={da} i={di} u={du}"
                if last_stat is not None:
                    line += f"  up={last_stat.uptime_ms/1000:.1f}s"
                print(line)
        except KeyboardInterrupt:
            print()
            print(f"final: audio={audio_count}  imu={imu_count}  "
                  f"stat={stat_count}  bad_bytes={rx.bad_bytes}")


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Real-time receiver for ATK-DNESP32S3 IMU+Mic Sync.")
    ap.add_argument('port', help='Serial port path, e.g. /dev/ttyUSB0 or COM3')
    ap.add_argument('--baud', type=int, default=921600,
                    help='Baud rate (default 921600)')
    args = ap.parse_args()
    _demo(args.port, args.baud)


if __name__ == '__main__':
    main()
