#!/usr/bin/env python3
"""Decode an ATK-DNESP32S3 IMU+Mic Sync binary capture.

Usage:
    python imu_mic_decoder.py dump.bin --out out/

Produces:
    out/audio.wav  (24 kHz / 16-bit / mono)
    out/imu.csv    (ts_us, seq, ax, ay, az)
    out/stat.csv   (ts_us, audio_drop, imu_drop, uart_drop, uptime_ms)

Strategy: scan for the 2-byte sync 0xA5 0x5A; validate CRC16; skip 1 byte
and retry on failure. Out-of-order frames are sorted by ts_us at the end.
"""

import argparse
import csv
import os
import struct
import sys
import wave

SYNC0, SYNC1 = 0xA5, 0x5A
TYPE_AUDIO, TYPE_IMU, TYPE_STAT = 0x01, 0x02, 0xFF
HEADER_LEN, CRC_LEN = 15, 2
SAMPLE_RATE = 24000


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def parse(buf: bytes):
    audio, imu, stat = [], [], []
    i, n = 0, len(buf)
    bad = 0
    while i + HEADER_LEN + CRC_LEN <= n:
        if buf[i] != SYNC0 or buf[i + 1] != SYNC1:
            i += 1
            bad += 1
            continue
        ftype = buf[i + 2]
        plen = struct.unpack_from('<H', buf, i + 3)[0]
        if plen > 480 or i + HEADER_LEN + plen + CRC_LEN > n:
            i += 1
            bad += 1
            continue
        ts = struct.unpack_from('<Q', buf, i + 5)[0]
        seq = struct.unpack_from('<H', buf, i + 13)[0]
        payload = buf[i + HEADER_LEN: i + HEADER_LEN + plen]
        crc_got = struct.unpack_from('<H', buf, i + HEADER_LEN + plen)[0]
        crc_exp = crc16_ccitt(buf[i + 2: i + HEADER_LEN + plen])
        if crc_got != crc_exp:
            i += 1
            bad += 1
            continue
        if ftype == TYPE_AUDIO and plen == 480:
            samples = struct.unpack_from('<240h', payload, 0)
            audio.append((ts, seq, samples))
        elif ftype == TYPE_IMU and plen == 6:
            ax, ay, az = struct.unpack_from('<hhh', payload, 0)
            imu.append((ts, seq, ax, ay, az))
        elif ftype == TYPE_STAT and plen == 16:
            ad, idr, ud, up = struct.unpack_from('<IIII', payload, 0)
            stat.append((ts, ad, idr, ud, up))
        i += HEADER_LEN + plen + CRC_LEN
    return audio, imu, stat, bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('input')
    ap.add_argument('--out', default='out')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    with open(args.input, 'rb') as f:
        buf = f.read()

    audio, imu, stat, bad = parse(buf)
    audio.sort(key=lambda r: r[0])
    imu.sort(key=lambda r: r[0])

    print(f"audio frames: {len(audio)}  imu frames: {len(imu)}  "
          f"stat frames: {len(stat)}  bad bytes: {bad}")

    # WAV: concatenate PCM in ts order. Gaps are filled with silence based on
    # ts spacing vs nominal 10 ms / 240 samples.
    wav_path = os.path.join(args.out, 'audio.wav')
    with wave.open(wav_path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(SAMPLE_RATE)
        prev_ts = None
        for ts, _seq, samples in audio:
            if prev_ts is not None:
                gap_us = ts - prev_ts - (240 * 1_000_000 // SAMPLE_RATE)
                if gap_us > 0:
                    silent = int(gap_us * SAMPLE_RATE / 1_000_000)
                    if silent > 0:
                        w.writeframes(b'\x00\x00' * silent)
            w.writeframes(struct.pack('<' + 'h' * 240, *samples))
            prev_ts = ts

    with open(os.path.join(args.out, 'imu.csv'), 'w', newline='') as f:
        c = csv.writer(f)
        c.writerow(['ts_us', 'seq', 'ax', 'ay', 'az'])
        c.writerows(imu)

    with open(os.path.join(args.out, 'stat.csv'), 'w', newline='') as f:
        c = csv.writer(f)
        c.writerow(['ts_us', 'audio_drop', 'imu_drop', 'uart_drop', 'uptime_ms'])
        c.writerows(stat)

    print(f"wrote {wav_path} + imu.csv + stat.csv")


if __name__ == '__main__':
    main()
