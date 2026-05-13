# IMU + 麦克风同步采集（ATK-DNESP32S3 调试固件）

> 状态：草案 · 2026-05-13

## 1. 目标与范围

在正点原子 ATK-DNESP32S3 开发板上构建一个**独立的调试固件**，同步采集
QMA6100P 三轴加速度计与 ES8388 麦克风信号，通过 UART0 以二进制帧形式持续推送到
上位机，供离线分析使用。

**非目标：**
- 不复用 `Application` / `Protocol` / `audio_service` / Opus 等语音助手代码
- 不做云端上行、不做事件触发、不做实时显示
- 不做单元/集成/E2E 自动化测试

## 2. 硬件假设

| 部件 | 接口 | 引脚 / 地址 |
|---|---|---|
| ES8388 麦克风 | I2S0 + I2C0 | MCLK=3, BCLK=46, WS=9, DIN=14；I2C 地址 0x10 |
| XL9555 IO 扩展 | I2C0 | 0x20 |
| QMA6100P 加速度计 | I2C0 | 0x12（与上述设备不冲突） |
| I2C0 总线 | — | SDA=GPIO41, SCL=GPIO42 |
| 调试串口 | UART0 | 板载 USB-UART 桥 |

## 3. 关键设计选择

- **时基**：`esp_timer_get_time()`，单调微秒。
- **IMU 采样率**：100 Hz，由 esp_timer 周期回调驱动 worker 任务读 I2C。
- **音频采样率**：24 kHz / 16-bit / 单声道，每 10 ms 一帧（240 samples）。
- **同步策略**：软件时间戳。两路独立采集，FrameMuxer 按 `ts_us` 升序输出。
  100 Hz 下软同步误差 < 5 ms。
- **运行方式**：独立调试固件（独立 board 目录 + Kconfig 切换），语音助手不参与链接。
- **传输**：UART0，921600 bps。ESP_LOG 全部关闭，bootloader 日志通过 sdkconfig
  尽量静音，残余噪声靠解码器的 SYNC 重对齐消化。
- **上电策略**：**上电即推流**，无握手。

## 4. 架构总览

```
                       ┌──────────────────────────────────┐
                       │  atk_dnesp32s3_imu_mic_sync APP  │
                       │  (Kconfig 切到此入口)            │
                       └────────────┬─────────────────────┘
                                    │
       ┌────────────────────────────┼─────────────────────────────┐
       │                            │                             │
┌──────▼───────┐           ┌────────▼────────┐          ┌─────────▼─────────┐
│ AudioCapture │           │  ImuCapture     │          │  UartFrameWriter  │
│  (I2S RX)    │           │ (esp_timer      │          │   (UART0, binary) │
│  ES8388      │           │  100Hz tick)    │          │                   │
└──────┬───────┘           └────────┬────────┘          └─────────▲─────────┘
       │ AudioFrame                 │ ImuFrame                    │
       ▼                            ▼                             │
  RingBuffer<AudioFrame>      RingBuffer<ImuFrame>                │
       │                            │                             │
       └─────────────┬──────────────┘                             │
                     ▼                                            │
              FrameMuxer  ──────────────────────────────────────────
              (按 ts_us 升序输出 + 丢帧统计)
```

三个 FreeRTOS 任务：`audio_task`、`imu_worker_task`、`muxer_task`，仅通过
StreamBuffer/RingBuffer 通信（高内聚低耦合）。

## 5. 文件布局

```
main/boards/atk-dnesp32s3-imu-sync/
  config.h                            # 沿用原 atk-dnesp32s3 引脚 + IMU 地址
  atk_dnesp32s3_imu_sync.cc           # 入口
  qma6100p.h / qma6100p.cc            # I2C 驱动
  audio_capture.h / .cc               # I2S 读循环 + 时间戳
  imu_capture.h / .cc                 # esp_timer 周期 + worker
  frame_muxer.h / .cc                 # 双源排序
  frame_codec.h / .cc                 # SYNC/CRC16 帧编码
  uart_sink.h / .cc                   # UART0 TX
main/Kconfig.projbuild                # 添加 BOARD_TYPE_ATK_DNESP32S3_IMU_SYNC
sdkconfig.defaults.atk-dnesp32s3-imu-sync
tools/imu_mic_decoder.py              # 上位机解码脚本
```

## 6. 组件接口

### 6.1 Qma6100p

继承 `I2cDevice`：

```cpp
class Qma6100p : public I2cDevice {
public:
    Qma6100p(i2c_master_bus_handle_t bus, uint8_t addr = 0x12);
    struct Sample { int16_t ax, ay, az; };
    Sample Read();
    void   SetRange(uint8_t g);     // ±2g/±4g/±8g/±16g
    void   SetOdr(uint16_t hz);     // 100Hz
private:
    bool VerifyChipId();            // 0x00 寄存器读 0x90
};
```

不使用 FIFO + 中断引脚（100 Hz 软轮询足够）。

### 6.2 AudioCapture

```cpp
class AudioCapture {
public:
    struct Frame {
        uint64_t ts_us;       // 本帧首样本时间
        uint16_t seq;         // 自增，用于丢帧检测
        int16_t  pcm[240];    // 10ms @ 24kHz
    };
    struct Pins { gpio_num_t mclk, bclk, ws, din; };
    AudioCapture(const Pins& pins, int sample_rate = 24000);
    bool Pop(Frame& out, TickType_t timeout);
    uint32_t DropCount() const;
};
```

直接使用 IDF v5 的 `i2s_channel_*` API，配合一段 ES8388 I2C 初始化（约 30 行）。
不复用 `Es8388AudioCodec`：避免 AEC/codec 上层钩子。

### 6.3 ImuCapture

```cpp
class ImuCapture {
public:
    struct Frame {
        uint64_t ts_us;
        int16_t  ax, ay, az;
        uint16_t seq;
    };
    ImuCapture(Qma6100p* dev, int hz = 100);
    bool Pop(Frame& out, TickType_t timeout);
    uint32_t DropCount() const;
};
```

`esp_timer` 周期回调里**只对 worker task handle 调用 `vTaskNotifyGiveFromISR`**，
I2C 读放在 worker 任务（`ulTaskNotifyTake(pdTRUE, portMAX_DELAY)`），避免阻塞
esp_timer 系统任务。

ES8388 的 I2C 初始化代码（约 30 行）由 `AudioCapture` 构造函数自管，**不**新建
单独的 codec 类，避免和现有 `Es8388AudioCodec` 路径混淆。

### 6.4 FrameMuxer + UartSink

`FrameMuxer` 起一个任务循环 peek 两个 ringbuffer 的 head，取 `ts_us` 较小者
编码成帧推给 `UartSink`。`UartSink` 内部用 `xStreamBuffer`，TX 由 UART DMA + ISR
消费，写入侧不阻塞。

## 7. 帧格式

每帧统一头：

```
偏移  字段         字节  说明
0     SYNC         2    0xA5 0x5A
2     TYPE         1    0x01=AUDIO, 0x02=IMU, 0xFF=STAT
3     LEN          2    payload 长度，little-endian
5     TS_US        8    esp_timer_get_time()，little-endian uint64
13    SEQ          2    本类型自增序号，little-endian
15    PAYLOAD      LEN  见下
15+L  CRC16        2    CCITT-FALSE，覆盖 TYPE..PAYLOAD
```

| 类型 | Payload | 大小 |
|---|---|---|
| AUDIO | `int16 pcm[240]`（小端） | 480 B |
| IMU | `int16 ax, ay, az`（小端） | 6 B |
| STAT | `u32 audio_drop, imu_drop, uart_drop, uptime_ms` | 16 B |

`uptime_ms` = `esp_timer_get_time() / 1000`。`*_drop` 字段为**开机以来累计**计数
（不在固件侧清零，避免跨任务原子语义）；上位机对相邻 STAT 帧取差值即可得到
本区间丢帧数。

**单帧最大** = 495 B。**带宽估算** ≈ 51.8 KB/s（414 kbps），UART0 @ 921600 bps
（≈ 92 KB/s）余量约 44%。

**不做 SLIP/COBS 转义**：CRC 失败时上位机搜索下一个 SYNC 重对齐；100 Hz IMU
+ 1 Hz STAT 提供天然重同步锚点。

## 8. 错误处理

### 8.1 启动期（panic + 重启）

- QMA6100P ChipID 校验失败 → `abort()`
- ES8388 I2C 初始化失败 → `abort()`
- I2S channel 初始化失败 → `abort()`

### 8.2 运行期（计数 + 继续）

| 故障 | 行为 |
|---|---|
| AudioCapture 环形缓冲溢出 | 丢最旧帧，`audio_drop++` |
| ImuCapture 环形缓冲溢出 | 丢最旧帧，`imu_drop++` |
| UartSink stream buffer 溢出 | 整帧丢弃（不发半帧），`uart_drop++` |
| I2C 读 IMU 超时 | 跳过本次采样，`imu_drop++` |
| esp_timer 周期错过（>15ms） | `imu_drop++`（统一计在 imu_drop） |

**STAT 帧每秒一次**广播全部计数器并清零，供上位机评估采集质量。

### 8.3 UART 输出冲突保护

- `main.cc` 第一行：`esp_log_set_vprintf` 重定向 + `esp_log_level_set("*", NONE)`
- `sdkconfig.defaults` 关 `CONFIG_BOOTLOADER_LOG_LEVEL` 与默认 LOG level
- 残余 bootloader 噪声由解码器搜索 SYNC 字节自然丢弃

## 9. 上位机解码

`tools/imu_mic_decoder.py`（约 80 行）：

```
python imu_mic_decoder.py dump.bin --out out/
# 产物：
#   out/audio.wav   24kHz / 16bit / mono
#   out/imu.csv     ts_us, seq, ax, ay, az
#   out/stat.csv    ts_us, audio_drop, imu_drop, uart_drop, uptime_ms
```

解码器策略：流式扫描 SYNC → 校验 CRC16 → 失败则跳 1 字节继续搜索。
按 `ts_us` 排序输出，落 wav 时按 24 kHz 时基填充缺帧位置（静音）。

## 10. 测试

不做自动化测试。烟测靠：
1. 上电抓 60 s
2. `imu_mic_decoder.py` 解码
3. Audacity 听音 + Python 画 IMU 曲线
4. 拍麦克风 → IMU z 轴尖峰与音频 RMS 尖峰时差 < 5 ms
5. STAT 帧 `*_drop` 为 0
