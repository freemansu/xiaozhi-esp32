# IMU+Mic Sync — How to Run

## Build

```
idf.py set-target esp32s3
idf.py menuconfig    # Board Type → "正点原子DNESP32S3 (IMU+Mic Sync 调试固件)"
idf.py build
```

## Flash

```
idf.py -p /dev/ttyUSB0 flash
```

⚠️ This firmware **disables all logging**. After flashing, the serial port
will emit only binary data — your normal `idf.py monitor` will show garbage.

## Capture

```
python -c "
import serial
s=serial.Serial('/dev/ttyUSB0', 921600, timeout=2)
open('dump.bin','wb').write(b''.join(s.read(4096) for _ in range(2000)))
"
```

## Decode

```
python3 tools/imu_mic_decoder.py dump.bin --out out/
# → out/audio.wav, out/imu.csv, out/stat.csv
```

## Sanity checks

- `out/stat.csv`: all `*_drop` columns should be 0 after the first row.
- `out/audio.wav`: open in Audacity; you should hear room noise.
- `out/imu.csv`: static board → `az ≈ ±16384` (1 g in raw 14-bit counts).
- Tap the microphone: an audio RMS spike and an IMU `az` spike should appear
  within ~5 ms of each other when comparing timestamps in their respective CSVs.

## Reverting to voice-assistant firmware

```
idf.py menuconfig    # Board Type → revert to your normal board
idf.py build flash
```
