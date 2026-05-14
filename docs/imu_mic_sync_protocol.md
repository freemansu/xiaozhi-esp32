# IMU + Microphone Sync — UART Wire Protocol

> 版本 2.1 · 2026-05-14 · ATK-DNESP32S3 IMU+Mic Sync 调试固件
> 参考实现：[`tools/imu_mic_decoder.py`](../tools/imu_mic_decoder.py)（离线）
> · [`tools/imu_mic_sync_receiver.py`](../tools/imu_mic_sync_receiver.py)（实时）

设备通过 UART0 推送 **ASCII 文本流**：每行一个 IMU 样本，**十进制**字段以逗号分隔，LF 结尾。本文档定义了行格式、字段语义和接收端解析策略。

> ⚠️ **v2.0 重大变更**
> 之前的二进制帧协议（SYNC + TLV + CRC）已废弃。改为单一文本格式后：
> - 可以直接用 `screen`、`minicom`、`cat /dev/ttyUSB0` 肉眼观察流
> - 任何语言都能用 5 行代码解析
> - 没有 AUDIO 帧、没有 STAT 帧、没有 CRC（错误检测靠"行结构是否合法"）
> 二进制协议的代码（`frame_codec.{h,cc}`、`frame_muxer.cc` 之前的 emit 路径）仍保留在仓库中以备回退；要切回去，参见本文档结尾的"附录 C — 回退到二进制协议"。

---

## 1. 传输层

| 属性 | 值 |
|---|---|
| 端口 | UART0（板载 USB-UART 桥） |
| 波特率 | 115200 bps |
| 数据格式 | 8N1（8 数据位、无校验、1 停止位） |
| 流控 | 无 |
| 字符编码 | ASCII（高位永远为 0） |
| 行结束符 | `\n`（LF / 0x0A）单字符 |
| 推流方式 | 上电即开始；无握手；无 START/STOP |

---

## 2. 行格式

```
<ts_us><,><ax><,><ay><,><az><LF>
```

| 字段 | 类型 | 编码 | 值范围 |
|---|---|---|---|
| `ts_us` | u32 | 十进制，**无符号** | 0 .. 4294967295 |
| `ax` | int16 | 十进制，**有符号**（负值带 `-` 前缀） | -32768 .. 32767 |
| `ay` | int16 | 十进制，有符号 | -32768 .. 32767 |
| `az` | int16 | 十进制，有符号 | -32768 .. 32767 |
| 分隔符 | ASCII 逗号 `,` | — | 字段间共 3 个 |
| 行尾 | ASCII LF (`\n`) | — | — |

**字段宽度可变**（无零填充），典型行长 18–28 字节，最长 32 字节（`4294967295,-32768,-32768,-32768\n`）。

### 2.1 实例

```
100884214,100,0,16384
100894214,99,-1,16382
100904214,-100,-32768,1
```

第三行解读：
- `ts_us` = 100,904,214 µs（≈ 100.9 秒）
- `ax` = −100
- `ay` = −32768
- `az` = +1

### 2.2 字段语义

#### `ts_us`
- 来源：固件 `esp_timer_get_time()` 的 **低 32 位**，单调微秒
- **回卷**：每约 71.6 分钟（4,294 秒）回到 0；bench 调试场景通常不会触发。如需更长会话不回卷，可让固件用手动 uint64→decimal 转换（nano printf 不支持 `%llu`，必须自己写 ~15 行 helper）
- 行内单调递增 —— 若观察到回退或大跳，说明回卷发生或读到了非样本行

#### `ax / ay / az`
- 来自 QMA6100P 三轴加速度计，±2g 量程，14-bit 原始读数已展开到 int16
- **直接十进制有符号**，无需任何位运算还原
- 物理换算：`g = value / 16384.0`，1 g ≈ 16384
- 静止平放时 `az ≈ 16384`（重力沿 z 轴）

---

## 3. 解析逻辑

### 3.1 推荐状态机

```text
loop:
    read bytes from UART until newline (LF, 0x0A)
    decode the line as ASCII (stripping trailing \r if present)
    if line is empty: continue
    if line starts with '#': continue                # comment, future-proof
    split line by ','
    if part count != 4: bad_lines += 1; continue
    try parse each part as base-10 signed int
    if any parse fails: bad_lines += 1; continue
    yield ImuSample(ts_us, ax, ay, az)
```

### 3.2 错误恢复

- **行结构错（字段数、十进制解析失败）**：丢弃该行，`bad_lines++`，继续读下一行
- **启动期 ROM/bootloader 字节**：自然不会被解析为 4 个十进制数字段，会被"格式不对"分支吃掉
- **缓冲区无限增长保护**：单行不会超过 32 字节；如果连续读到 > 4096 字节仍没看到 `\n`，说明设备已挂或线路断了，建议清空缓冲并 `bad_lines++`

### 3.3 不需要的能力

相比 v1.x 协议，**移除**了：
- SYNC 字节扫描
- LEN 字段验证
- CRC16 计算与校验
- 多种帧 TYPE 分发
- 两位补码符号还原（直接十进制有符号）

正面副作用：
- 接收端代码量从约 250 行降到约 60 行
- 不再需要协议规范才能编写接收端 —— `pandas.read_csv` 一行搞定
- 失去 CRC 错误检测，但 ASCII 文本对单 bit 翻转有天然容忍

---

## 4. 带宽

| 项 | 值 |
|---|---|
| 行长 | 32 字节 |
| 行率 | 100 Hz |
| 总速率 | **3.2 KB/s ≈ 26 kbps** |
| UART 容量 | 115200 bps ≈ 11.52 KB/s |
| 占用率 | **≈ 28%** |

占用率虽不低，但稳态可控（3.2 KB/s 是平均也是峰值；100 Hz IMU 单一来源无突发）。
如果未来再增加数据源（陀螺仪/温度/压力等），需要回升到 230400 或 460800 bps。

---

## 5. 多语言参考实现

### 5.1 Python（最小骨架）

```python
import serial

def parse(line: str):
    parts = line.strip().split(',')
    if len(parts) != 4:
        return None
    try:
        return tuple(int(p) for p in parts)
    except ValueError:
        return None

with serial.Serial('/dev/ttyUSB0', 115200, timeout=1) as s:
    while True:
        line = s.readline().decode('ascii', errors='ignore')
        sample = parse(line)
        if sample:
            ts_us, ax, ay, az = sample
            print(ts_us, ax, ay, az)
```

完整版（含 dataclass、健康统计、CLI demo）：[`tools/imu_mic_sync_receiver.py`](../tools/imu_mic_sync_receiver.py)。

### 5.2 Pandas 一行加载离线 dump

```python
import pandas as pd

df = pd.read_csv('dump.txt', header=None,
                 names=['ts_us', 'ax', 'ay', 'az'],
                 comment='#')
# 完成。已是十进制有符号，无需后处理。
```

### 5.3 C 接收端骨架

```c
#include <stdio.h>
#include <stdint.h>

int parse_line(const char* line, uint32_t* ts, int16_t* ax, int16_t* ay, int16_t* az) {
    int x, y, z;
    if (sscanf(line, "%u,%d,%d,%d", ts, &x, &y, &z) != 4) return 0;
    *ax = (int16_t)x; *ay = (int16_t)y; *az = (int16_t)z;
    return 1;
}
```

### 5.4 命令行（无脚本，只看流是否健康）

```bash
# 实时观察
screen /dev/ttyUSB0 115200
# 或
cat /dev/ttyUSB0     # 配合 stty 设波特率

# 抓一段
stty -F /dev/ttyUSB0 115200 raw -echo
head -c 100000 /dev/ttyUSB0 > dump.txt
```

---

## 6. 启动期噪声

设备上电后，在 `debug_app_main` 执行前 UART 上可能有：
1. ROM bootloader 日志（< 50 ms，约 200 字节 ASCII）
2. 2nd-stage bootloader 日志（根据 sdkconfig，通常已抑制；若未通过 `SDKCONFIG_DEFAULTS` 显式合并 `sdkconfig.defaults.atk-dnesp32s3-imu-sync`，则会有数 KB）

这些噪声**不会**意外被解析为合法行，因为：
- 它们一般包含非数字字符（字母、空格、冒号、ANSI 转义等）
- 即便偶然由数字构成，字段数 != 4 也会被拒
- ROM 日志通常以非 LF 结尾或多行长度不一

接收端 `bad_lines` 累加几个到几十个是正常的；超过 100 建议检查 sdkconfig 是否生效。

---

## 7. 协议演进与版本兼容

- **当前版本 v2.1**：单一十进制文本行格式，IMU-only
- 未来若新增数据源（陀螺仪、温度等），可扩展为：
  - 添加额外字段（向后不兼容：旧接收端会因字段数变化而 `bad_lines++`）
  - 或：用不同行前缀分类（如 `I,…` 表示 IMU，`G,…` 表示 gyro）
- 注释行约定：以 `#` 开头的行接收端必须忽略，留给未来作 in-band metadata（如 STAT 心跳）
- 如需切回 v1.x 二进制协议：见附录 C

---

## 附录 A — 接收端自检清单

对一段 60 秒抓包跑以下检查：

- [ ] 总样本数 ≈ 6000 ± 30（100 Hz × 60 s）
- [ ] `bad_lines < 50`（启动期噪声 + 偶发坏行）
- [ ] 任意相邻样本 `(ts_us_next − ts_us_prev)` 在 8000–12000 µs 范围（10 ms ± 20% 抖动）
- [ ] 静止时 `az` 均值在 +16000 ~ +17000（约 1 g）
- [ ] `ax` 和 `ay` 静止时接近 0（±200 内）
- [ ] 拍击/晃动板子时三轴有明显变化

---

## 附录 B — Pandas 后处理示例

```python
import numpy as np
import pandas as pd

# 加载（已是十进制有符号，无需后处理）
df = pd.read_csv('dump.txt', header=None,
                 names=['ts_us', 'ax', 'ay', 'az'],
                 comment='#')

# 时间换算（注意 32-bit 回卷：若区间跨越 71 分钟，需要 numpy.unwrap-like 处理）
df['t_s'] = (df['ts_us'] - df['ts_us'].iloc[0]) / 1e6
df['ax_g'] = df['ax'] / 16384.0
df['ay_g'] = df['ay'] / 16384.0
df['az_g'] = df['az'] / 16384.0

# 检测丢样
dt_us = df['ts_us'].diff().dropna()
print(f"sample period mean={dt_us.mean():.0f}µs  std={dt_us.std():.0f}µs  "
      f"max={dt_us.max()}µs  drops≈{(dt_us > 15000).sum()}")

# 简单的呼吸率估计（如果板子贴在胸口）
import scipy.signal as sg
sig = df['az_g'].values - df['az_g'].mean()
fs = 100  # Hz
peaks, _ = sg.find_peaks(sig, distance=fs*1.5, prominence=0.005)
breath_rate = len(peaks) / df['t_s'].iloc[-1] * 60
print(f"~{breath_rate:.1f} breaths/min over {df['t_s'].iloc[-1]:.1f}s")
```

---

## 附录 C — 回退到二进制协议（v1.x）

如果需要恢复 SYNC + TLV + CRC + AUDIO + STAT 的二进制格式：

1. `git log --all --oneline -- main/boards/atk-dnesp32s3-imu-sync/frame_muxer.cc | grep -i "binary\|drop audio"`
2. 找到 text-mode 改造之前的 commit（关键词 `tune(imu-sync): drop audio to 8 kHz` 是最后一个二进制版）
3. `git checkout <sha> -- main/boards/atk-dnesp32s3-imu-sync/frame_muxer.cc tools/`
4. 也将本文档恢复到 v1.1：`git checkout <sha> -- docs/imu_mic_sync_protocol.md`
5. 重新 `idf.py build flash`

二进制协议 `frame_codec.{h,cc}` 仍在仓库中，未被删除；text-mode 只是绕开了它们的调用。
