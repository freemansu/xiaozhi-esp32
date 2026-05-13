# IMU + Microphone Sync — UART Wire Protocol

> 版本 1.1 · 2026-05-13 · ATK-DNESP32S3 IMU+Mic Sync 调试固件
> 参考实现：[`tools/imu_mic_decoder.py`](../tools/imu_mic_decoder.py)（离线）
> · [`tools/imu_mic_sync_receiver.py`](../tools/imu_mic_sync_receiver.py)（实时）

本文档定义设备通过 UART0 推流的二进制协议，包含字节级帧格式、CRC 算法、解析状态机和错误恢复策略，足够任何语言独立实现接收端。

> **重要约定 — 帧类型均为可选**
> 协议定义了 AUDIO、IMU、STAT 三种帧类型，但**任何子集**都是合法的运行模式。
> 接收端**不得**假设某类帧必定出现，也不得因为某类帧长时间未出现而判定为故障。
> 当前固件提供编译期开关，例如：
> - **IMU-only 模式**（当前默认）：`AUDIO_CAPTURE_ENABLED=0`，只输出 IMU + STAT
> - **完整模式**：`AUDIO_CAPTURE_ENABLED=1`，输出 AUDIO + IMU + STAT
> 接收端只需对收到的帧按 TYPE 分发；未收到的类型保持空状态即可。

---

## 1. 传输层

| 属性 | 值 |
|---|---|
| 端口 | UART0（板载 USB-UART 桥） |
| 波特率 | 921600 bps |
| 数据格式 | 8N1（8 数据位、无校验、1 停止位） |
| 流控 | 无（HW flow control 关闭） |
| 字节序 | **所有多字节字段均为 little-endian** |
| 推流方式 | 上电即开始；无握手；无 START/STOP |
| 噪声容忍 | 解码器需对未识别字节做 SYNC 重对齐（见 §6） |

---

## 2. 帧总览

每帧统一结构：

```
┌──────┬──────┬─────┬──────────┬─────┬──────────────┬───────┐
│ SYNC │ TYPE │ LEN │  TS_US   │ SEQ │   PAYLOAD    │ CRC16 │
│  2B  │  1B  │ 2B  │   8B     │ 2B  │   LEN bytes  │  2B   │
└──────┴──────┴─────┴──────────┴─────┴──────────────┴───────┘
   └──────────────── 15 B header ────────────────┘
                              └─── CRC scope (TYPE..PAYLOAD) ───┘
```

总帧长 = `15 + LEN + 2` 字节。

---

## 3. Header 字段（15 字节）

| 偏移 | 字段 | 类型 | 字节数 | 说明 |
|---:|---|---|---:|---|
| 0 | `SYNC0` | `u8` | 1 | 固定 `0xA5` |
| 1 | `SYNC1` | `u8` | 1 | 固定 `0x5A` |
| 2 | `TYPE` | `u8` | 1 | 帧类型，见 §4 |
| 3 | `LEN` | `u16 LE` | 2 | payload 长度（**不**含 header 与 CRC） |
| 5 | `TS_US` | `u64 LE` | 8 | 微秒时间戳，单调递增（见 §5） |
| 13 | `SEQ` | `u16 LE` | 2 | 同 TYPE 内自增序号（见 §5） |

---

## 4. 帧类型与 Payload

### 4.1 AUDIO — `TYPE = 0x01`

PCM 麦克风数据。**可选帧类型**：当固件 `AUDIO_CAPTURE_ENABLED=0` 时本类型完全不出现；接收端必须能在 AUDIO 缺席下正常工作。

| 属性 | 值 |
|---|---|
| 采样率 | 8000 Hz |
| 量化 | 16-bit signed |
| 声道 | 单声道（ES8388 left channel） |
| 单帧时长 | 10 ms |
| 单帧样本数 | 80 |
| `LEN` | **160** （= 80 × 2） |
| 帧率 | ~100 帧/s（启用时） |
| 单帧总字节 | 15 + 160 + 2 = **177 B** |

**Payload 布局**：连续 80 个 `int16 LE`，按时间先后排列（第 0 个样本是本帧最早采样点）。

```
offset 0..1   : sample[0]  (int16 LE)
offset 2..3   : sample[1]
...
offset 158..159: sample[79]
```

> **时间戳语义**：`TS_US` 由固件在 `i2s_channel_read()` 返回后立刻写入，因此**对应本帧最后一个样本（offset 159）的采样时刻**。回溯第 0 个样本时刻 = `TS_US − 80 × (1_000_000 / 8000) = TS_US − 10_000 µs`。

### 4.2 IMU — `TYPE = 0x02`

QMA6100P 三轴加速度计读数。

| 属性 | 值 |
|---|---|
| 采样率 | 100 Hz |
| 量程 | ±2 g |
| 分辨率 | 14-bit signed（已展开为 int16） |
| `LEN` | **6** |
| 帧率 | ~100 帧/s |
| 单帧总字节 | 15 + 6 + 2 = **23 B** |

**Payload 布局**：

| 偏移 | 字段 | 类型 |
|---:|---|---|
| 0 | `ax` | `int16 LE` |
| 2 | `ay` | `int16 LE` |
| 4 | `az` | `int16 LE` |

**物理量换算**：14-bit `±2g` 量程下，原始值 → g 的标定为：

```
g_value = raw / 16384.0
```

静止时 `az ≈ +16384`（1 g 重力沿 z 轴）。

> **时间戳语义**：`TS_US` 是 IMU 工作任务读取 I2C 的瞬时时间（采样起点）。

### 4.3 STAT — `TYPE = 0xFF`

设备健康心跳，每秒 1 帧。

| 属性 | 值 |
|---|---|
| 帧率 | 1 Hz |
| `LEN` | **16** |
| 单帧总字节 | 15 + 16 + 2 = **33 B** |

**Payload 布局**：

| 偏移 | 字段 | 类型 | 说明 |
|---:|---|---|---|
| 0 | `audio_drop` | `u32 LE` | AudioCapture 累计丢帧数 |
| 4 | `imu_drop` | `u32 LE` | ImuCapture 累计丢帧/抖动事件数 |
| 8 | `uart_drop` | `u32 LE` | UartSink 累计丢帧数（TX 缓冲溢出） |
| 12 | `uptime_ms` | `u32 LE` | 开机以来毫秒数（由 `esp_timer_get_time() / 1000` 截断为 32 位） |

**累计语义**：四个 `*_drop` 字段是**开机以来累计计数**，不在固件侧清零。接收端对相邻 STAT 帧取差值得到本区间丢帧数。`uptime_ms` 在约 49.7 天后 32 位回卷，调试场景不构成问题。

**禁用模式下的字段含义**：若某采集源在固件中被禁用（如 IMU-only 模式下 audio 被禁），对应的 `*_drop` 字段恒为 `0`。STAT 帧本身仍按 1 Hz 正常输出（心跳不依赖于其他采集源）。

---

## 5. 时间戳与序号

### 5.1 `TS_US`

- 来源：`esp_timer_get_time()`，单调微秒，开机为零点
- 类型：`u64 LE`，最大表示 ~58 万年，不存在实际回卷风险
- 跨帧关系：**AUDIO、IMU、STAT 三类帧的 `TS_US` 共享同一时基**，可直接做减法对齐
- 排序：固件 muxer 任务按 `TS_US` 升序输出，但**接收端不应依赖严格单调**——两路并行采集任务可能产生轻微乱序（< 5 ms 窗口）。建议接收端按 `TS_US` 自行排序。

### 5.2 `SEQ`

- 每类帧独立自增（AUDIO 的 SEQ 与 IMU 的 SEQ 互不相关）
- `u16` 范围 0–65535，**回卷为正常行为**（连续）
- 用于检测同类帧的丢失：若上一帧 SEQ=N，本帧 SEQ ≠ (N+1) mod 65536，则期间有 `(received - N - 1) mod 65536` 帧丢失
- 注意：丢失既可能发生在固件侧（已计入对应 `*_drop`），也可能发生在 UART 传输/接收端缓冲

---

## 6. CRC16 校验

### 6.1 算法参数

**CRC-16/CCITT-FALSE**（也称 CRC-16/IBM-3740 或 XMODEM 变体）：

| 参数 | 值 |
|---|---|
| 多项式 | `0x1021` (x¹⁶ + x¹² + x⁵ + 1) |
| 初始值 | `0xFFFF` |
| 输入反射 | 否 |
| 输出反射 | 否 |
| XorOut | `0x0000` |
| 字节序写出 | little-endian（CRC 高位在后） |

### 6.2 计算范围

CRC 覆盖 **TYPE + LEN + TS_US + SEQ + PAYLOAD** 共 `13 + LEN` 字节，从帧 offset 2 开始。**不**包含 SYNC（offset 0–1）和 CRC 自身。

### 6.3 参考实现（C）

```c
uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
        }
    }
    return crc;
}
```

### 6.4 测试向量

| 输入（ASCII） | 期望 CRC |
|---|---|
| 空字符串 | `0xFFFF` |
| `"A"` (`0x41`) | `0xB915` |
| `"123456789"` | `0x29B1` |

---

## 7. 解析状态机

### 7.1 推荐算法

接收端在一个滑窗缓冲区上跑以下循环：

```
state: ptr = 0
while ptr + 17 <= buf_len:   # 最小帧长 = header(15) + min_payload(0) + crc(2)
    if buf[ptr] != 0xA5 or buf[ptr+1] != 0x5A:
        ptr += 1                           # SYNC 不匹配，前进 1 字节重扫
        bad_byte_count += 1
        continue

    type    = buf[ptr+2]
    len     = u16_le(buf, ptr+3)
    if len > 480:                          # 协议最大 payload
        ptr += 1
        bad_byte_count += 1
        continue

    total = 15 + len + 2
    if ptr + total > buf_len:
        break                              # 等待更多字节

    crc_expected = u16_le(buf, ptr + 15 + len)
    crc_actual   = crc16_ccitt(buf, ptr+2, 13+len)
    if crc_expected != crc_actual:
        ptr += 1                           # CRC 错，前进 1 字节重扫
        bad_byte_count += 1
        continue

    # 帧有效
    ts_us = u64_le(buf, ptr+5)
    seq   = u16_le(buf, ptr+13)
    payload = buf[ptr+15 : ptr+15+len]
    dispatch(type, ts_us, seq, payload)

    ptr += total
```

### 7.2 关键设计点

- **SYNC 失配时前进 1 字节**而不是跳过整帧。原因：负载里可能恰好包含 `0xA5 0x5A` 字节序列，若按"伪帧长"跳进就会错过真帧。1 字节滑窗扫描最稳健。
- **不做 SLIP/COBS 转义**。代价是个别 AUDIO 帧中的随机字节可能误触发 SYNC，但 CRC 校验会过滤掉所有伪帧。100 Hz 帧率提供天然重对齐锚点。
- **`kMaxPayload = 480` 历史上限**。当前协议下最大有效 `LEN` 是 AUDIO 的 160（8 kHz × 10 ms × 2 B）。`LEN > 480` 直接判为坏帧，避免遇到极端噪声把缓冲区耗尽。

### 7.3 重对齐保证

最坏情况：连续 N 字节随机噪声 + 偶然出现 `0xA5 0x5A` 序列。CRC 16 位 = 1/65536 误检率。即使发生：
- 假定将噪声解码为 IMU 帧（23 B），下一次 SYNC 扫描从 `ptr + 23` 开始
- 真实 AUDIO 帧（177 B）每 10 ms 出现一次 = 100 次/秒
- IMU 帧每 10 ms 出现一次 = 100 次/秒
- STAT 帧每秒 1 次

任何坏帧最多让 1 个真实帧被"吃掉"，下一帧 100% 重新对齐。

---

## 8. 启动期噪声

设备上电后，在 `debug_app_main` 执行前会有以下噪声：

1. **ROM bootloader 日志**（< 50 ms，约 200 字节 ASCII）：无法完全静音，必然出现在 UART 上
2. **2nd-stage bootloader 日志**（如 `sdkconfig.defaults.atk-dnesp32s3-imu-sync` 未通过 `SDKCONFIG_DEFAULTS` 显式合并）：可达数 KB
3. **应用程序首个有效帧**：约开机后 200–500 ms

**接收端建议**：
- 抓包前可"温暖"几百毫秒丢弃前置数据
- 或：依赖 §6.3 的 SYNC + CRC 重对齐机制自动吞掉噪声，**`bad_byte_count` 计数会反映出来**（典型 500–2000 之间是正常的）

第一帧 STAT（约开机后 1 秒）可作为"流已稳定"的标志。

---

## 9. 带宽估算

按固件配置不同，实际带宽分两档：

### 9.1 完整模式（`AUDIO_CAPTURE_ENABLED=1`）

| 帧类型 | 帧大小 | 帧率 | 带宽 |
|---|---:|---:|---:|
| AUDIO | 177 B | 100/s | 17.7 KB/s |
| IMU | 23 B | 100/s | 2.3 KB/s |
| STAT | 33 B | 1/s | 0.033 KB/s |
| **合计** | — | — | **~20 KB/s** |

UART0 @ 921600 8N1 实际有效吞吐 ≈ 92 KB/s。协议占用率约 **22%**。

### 9.2 IMU-only 模式（`AUDIO_CAPTURE_ENABLED=0`，当前默认）

| 帧类型 | 帧大小 | 帧率 | 带宽 |
|---|---:|---:|---:|
| IMU | 23 B | 100/s | 2.3 KB/s |
| STAT | 33 B | 1/s | 0.033 KB/s |
| **合计** | — | — | **~2.3 KB/s** |

协议占用率约 **2.5%**。理论上可降波特率到 115200（占用 20%）仍跑得动，但保持 921600 让突发抓取/未来切回完整模式无需重新对接。

---

## 10. 多语言参考实现

### 10.1 Python（已实现）

完整解析器：[`tools/imu_mic_decoder.py`](../tools/imu_mic_decoder.py)。约 130 行，包含 CRC、帧扫描、WAV/CSV 输出。

### 10.2 接收端最小骨架（任何语言）

实现要点：
1. 维护一个 ring buffer 或滑窗
2. 持续从 UART 读字节追加到 buffer
3. 跑 §7.1 的状态机
4. 对成功帧按 `TYPE` dispatch
5. 上报 `bad_byte_count` 作为流质量指标

### 10.3 实时显示场景

如果接收端要做实时 UI（不是离线解码）：
- 不要等整个 buffer 满，每读 4 KB 跑一次扫描即可
- 维护 `ptr` 在缓冲区内推进，已消费数据可丢弃
- AUDIO 帧 10 ms 节拍稳定，可直接喂音频回放队列；IMU 同步更新姿态显示
- 若 `audio_drop` / `imu_drop` 增长，说明设备侧有压力（一般是 UART 写不出去）；UI 上提示即可，不要中断采集

---

## 11. 协议演进与版本兼容

当前版本 **1.0**。未来若调整，遵循以下原则：

- `SYNC` `0xA5 0x5A` 不会变
- 新增帧类型走未使用的 `TYPE` 编码（例如 `0x03` = 麦克风 + 立体声、`0x04` = 陀螺仪等）
- 旧接收端遇到未知 `TYPE` 应跳过（按 `LEN` 计算 total 推进），**不要**当坏帧从 SYNC 重扫
- 任何已定义的 `TYPE` 都可能因固件配置而完全缺席（见前文"重要约定"）；接收端不得依赖具体某类帧的存在判断设备状态——`STAT` 是唯一的心跳指标
- 如果协议确实需要破坏性变更（例如 header 结构变化），将启用新的 SYNC 字节序列 `0xA5 0x5B`，老接收端会自然不识别

---

## 附录 A — 实际帧抓包示例（HEX）

> 这些字节序列由参考固件实际输出，可作为接收端实现的自检材料。

### A.1 STAT 帧（开机后 1.0 秒，初始零计数）

```
A5 5A  FF  10 00  40 42 0F 00 00 00 00 00  00 00  \
00 00 00 00  00 00 00 00  00 00 00 00  E8 03 00 00  CC 92
└──┘  └┘  └───┘  └───────── TS_US ──────────┘  SEQ  └────────── PAYLOAD ──────────────┘  CRC
SYNC  TYPE LEN   1000000 µs = 1 s                   audio   imu     uart    1000ms      
```

### A.2 IMU 帧（静止 ATK 板）

```
A5 5A  02  06 00  80 E8 36 00 00 00 00 00  17 00  64 00  00 00  00 40  XX XX
└──┘  └┘  └───┘  └───────── TS_US ──────────┘  SEQ   ax     ay      az    CRC
SYNC  TYPE LEN   3,598,464 µs                  =23   100  0    16384
```

（CRC 值取决于具体字节，可用 §6.3 的 C 函数或 Python `tools/imu_mic_decoder.py:crc16_ccitt` 计算）

### A.3 AUDIO 帧头（80 PCM 样本省略）

```
A5 5A  01  A0 00  ...TS_US...  ...SEQ...  [160 bytes PCM]  XX XX
└──┘  └┘  └───┘                                              CRC
SYNC  TYPE LEN=160
```

---

## 附录 B — 接收端自检清单

实现完成后，对一段 60 秒抓包跑以下检查。**勾选项按固件模式适用**：

**两种模式都应满足：**

- [ ] `imu_frame_count ≈ 6000 ± 30`（100 Hz × 60 s）
- [ ] `stat_frame_count ≈ 60 ± 2`
- [ ] `bad_byte_count < 3000`（启动期噪声 + 偶发 CRC 失败）
- [ ] 最后一帧 STAT 的 `imu_drop + uart_drop` 接近 0
- [ ] 任意两个相邻 IMU 帧 `(TS_US_next - TS_US_prev)` 应在 8000–12000 µs 范围（10 ms ± 20% 抖动）
- [ ] 静止时 IMU `az` 均值在 `+16000 ~ +17000`（约 1 g）

**仅完整模式应满足：**

- [ ] `audio_frame_count ≈ 6000 ± 30`
- [ ] 录到的 WAV 听感正常，无明显 click/丢字
- [ ] STAT 的 `audio_drop` 接近 0

**仅 IMU-only 模式应满足（也是反向自检）：**

- [ ] `audio_frame_count == 0`
- [ ] STAT 的 `audio_drop == 0`（恒为零，非"接近零"）
