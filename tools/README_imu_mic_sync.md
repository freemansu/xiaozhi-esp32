# IMU+Mic Sync — How to Run

Current mode: **IMU-only, ASCII CSV over UART0 @ 115200 8N1.** One sample per
line. See [`../docs/imu_mic_sync_protocol.md`](../docs/imu_mic_sync_protocol.md)
for the full wire format.

## Build

```
idf.py set-target esp32s3
idf.py menuconfig    # Board Type → "正点原子DNESP32S3 (IMU+Mic Sync 调试固件)"

# Chain the imu-sync defaults explicitly — IDF does not auto-merge
# sdkconfig.defaults.<board>; without this override the bootloader logs
# leak into the stream during the first ~200 ms.
SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.esp32s3;sdkconfig.defaults.atk-dnesp32s3-imu-sync" \
  idf.py build
```

## Flash

```
idf.py -p /dev/ttyUSB0 flash
```

⚠️ This firmware **disables all logging**. After flashing, the serial port
emits only the CSV data lines (`idf.py monitor` will look like a torrent
of `<ts_us>,<ax>,<ay>,<az>` lines — that's normal).

## Watch the live stream

```
screen /dev/ttyUSB0 115200
# or
stty -F /dev/ttyUSB0 115200 raw -echo
cat /dev/ttyUSB0
```

Expected (one line every ~10 ms):

```
000000000001E848,0064,0000,4000
000000000001ECA0,0063,FFFF,3FFE
000000000001F0F8,FF9C,8000,0001
...
```

## Capture to file

```
python -c "
import serial, sys
s = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)
with open('dump.txt', 'wb') as f:
    for _ in range(20):
        f.write(s.read(8192))
        sys.stdout.write('.'); sys.stdout.flush()
"
```

## Decode

```
python3 tools/imu_mic_decoder.py dump.txt --out out/
# → out/imu.csv  (decimal, signed: ts_us, ax, ay, az)
```

Or one-line via pandas (no script needed):

```python
import pandas as pd
df = (pd.read_csv('dump.txt', header=None,
                  names=['ts_us','ax','ay','az'],
                  dtype=str, comment='#')
        .apply(lambda c: c.map(lambda x: int(x, 16))))
for c in ('ax', 'ay', 'az'):
    df[c] = df[c].where(df[c] < 0x8000, df[c] - 0x10000)
```

## Realtime Python receiver

```
pip install pyserial
python3 tools/imu_mic_sync_receiver.py /dev/ttyUSB0
```

Prints one status line per second:

```
frames=  3000  bad_lines=  12  ts_us=         30000000  g=(+0.02,-0.01,+1.00)
```

As a library:

```python
from imu_mic_sync_receiver import ImuMicSyncReceiver

with ImuMicSyncReceiver('/dev/ttyUSB0') as rx:
    for f in rx.stream():
        print(f.ts_us, f.g)
```

## Sanity checks

- Lines arrive at ~100 Hz; relative `ts_us` diff between consecutive samples is ~10 000 µs.
- Static board: `az ≈ +16384` (1 g in raw 14-bit counts) → roughly 1.0 g.
- Shake/tap the board: all three axes show clear excursions.
- `bad_lines` should stay below ~50 over a 60 s session (boot noise + occasional malformed line).

## Re-enabling audio (binary protocol revert)

Audio output is compiled out via `AUDIO_CAPTURE_ENABLED=0` in
`main/boards/atk-dnesp32s3-imu-sync/config.h`. The current firmware
emits text-mode IMU only. If you want binary AUDIO + IMU + STAT back:

1. See `docs/imu_mic_sync_protocol.md` — Appendix C.
2. Flip `AUDIO_CAPTURE_ENABLED` to `1`.
3. Revert `frame_muxer.cc` to the pre-text-mode revision.

## Reverting to voice-assistant firmware

```
idf.py menuconfig    # Board Type → revert to your normal board
idf.py build flash
```
