# IMU+Mic Sync — How to Run

Current mode: **IMU CSV over UART0 @ 115200 8N1 + microphone WAV recording to SD card.**
One IMU sample per line. Audio is written to `/sdcard/audio/*.wav`. See
[`../docs/imu_mic_sync_protocol.md`](../docs/imu_mic_sync_protocol.md) for the
UART wire format.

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
emits only IMU CSV data plus occasional `# rec,...` recorder status lines.

## Watch the live stream

```
screen /dev/ttyUSB0 115200
# or
stty -F /dev/ttyUSB0 115200 raw -echo
cat /dev/ttyUSB0
```

Expected (one line every ~10 ms):

```
100884,0.024414,0.000000,1.000000
100894,0.024170,-0.000244,0.999512
100904,-0.024414,-0.050049,0.966553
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
# -> out/imu.csv  (ts_ms, ax_g, ay_g, az_g)
```

Or one-line via pandas (no script needed):

```python
import pandas as pd
df = pd.read_csv('dump.txt', header=None,
                 names=['ts_ms','ax_g','ay_g','az_g'],
                 comment='#')
```

## Realtime Python receiver

```
pip install pyserial
python3 tools/imu_mic_sync_receiver.py /dev/ttyUSB0
```

Prints one status line per second:

```
frames=  3000  bad_lines=  12  ts_ms=       30000  g=(+0.02,-0.01,+1.00)
```

As a library:

```python
from imu_mic_sync_receiver import ImuMicSyncReceiver

with ImuMicSyncReceiver('/dev/ttyUSB0') as rx:
    for f in rx.stream():
        print(f.ts_ms, f.g)
```

## Sanity checks

- Lines arrive at ~100 Hz; relative `ts_ms` diff between consecutive samples is about 10 ms.
- Static board: one axis should be near `±1.0` g.
- Shake/tap the board: all three axes show clear excursions.
- `bad_lines` should stay below ~50 over a 60 s session (boot noise + occasional malformed line).

## Audio recording

The board now captures microphone PCM at `16 kHz / 16-bit / mono` and writes
60-second WAV chunks to `/sdcard/audio/mic_*.wav`.

Recorder status is printed as comment lines, for example:

```
# rec,sd_mount=ok
# rec,file=/sdcard/audio/mic_00000000.wav,rate=16000,bits=16,ch=1
# rec,sec=12,rms=421,peak=3940,clipped=0,dropped=0,bytes=384044,file=/sdcard/audio/mic_00000000.wav
```

## Reverting to voice-assistant firmware

```
idf.py menuconfig    # Board Type → revert to your normal board
idf.py build flash
```
