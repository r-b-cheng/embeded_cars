# TM4C123 驾驶口令实板测量

TM4C123GH6PM 的 16 MHz 晶振经 PLL 配置为 80 MHz。每次请求均读取到 80,000,000 Hz。使用 Cortex-M4 的 DWT CYCCNT 记录周期，80,000 周期为 1 ms。两条留出录音交替回放，各 12 次。直行 9,680 个 PCM 采样，倒车 9,120 个 PCM 采样。控制器分别回报 12 次 STRAIGHT/F 和 12 次 REVERSE/B，UART 错误计数均为 0。

| 实板计时区间 | 样本数 | 中位数（周期） | 最大值（周期） | 中位数（ms） | 最大值（ms） |
|---|---:|---:|---:|---:|---:|
| 单帧提取特征 | 1,776 帧 | 61,286 | 61,296 | 0.766075 | 0.766200 |
| 收到最后一个非空音频块 → 分类结束 | 24 条 | 725,306 | 738,337 | 9.066325 | 9.229213 |
| 收到 CRC 尾包 → 分类结束 | 24 条 | 710,640 | 712,069 | 8.883000 | 8.900863 |
| 收到 CRC 尾包 → 控制器接收指令 | 24 条 | 713,907 | 715,309 | 8.923838 | 8.941363 |

[逐请求周期和控制指令](requests.csv) · [逐帧周期](frames.csv)

## 测量边界

- 单帧从进入前端的 `analyze()` 到写入频带特征和帧能量，覆盖加窗、256 点 FFT、功率谱、20 带 mel 汇聚与对数编码。统计包含每条命令结束时补算的最后一帧。两条录音每次分别产生 76 和 72 帧。
- 板上 UART 接收中断从硬件 FIFO 读出字节时取时间戳，随字节保留到前台解析。最后一个非空块的最后一个 μ-law 字节和五字节尾包的最后一个 CRC 字节各有独立时间戳。FIFO 可将多个字节合并到同一次中断，线上到达至中断读取之前的等待处于测量区间之外。
- 分类结束在 `voice_finish()` 返回时取点，包含末帧、整句特征处理、推理和拒识判定。控制器接收指令在 `apply_request()` 入口取点，包含标签到控制请求的转换。表中各行对同一批回放分别统计。
- 使用 ICDI 虚拟串口接入 UART0，115200 baud、8N1。主机每 20 ms 发一个 160 采样块，最后一个非空块与 CRC 尾包连续发送。板上运行项目的 UART 队列、ESP-AT 解析、语音模型和控制请求代码。测试期间外设断电，夹具只服务串口和 1 ms SysTick；Wi-Fi、传感器轮询、PWM 输出和车轮动作均在测试范围之外。最大值是本批次的观测峰值。

## 内存

项目资源记录对应的 v3 语音镜像（提交 `c870bf6`）的 SRAM **链接预算为 19,056 B（18.61 KiB）**，由 13,932 B 静态区域、4 B 对齐、1,024 B 堆预留和 4,096 B 栈预留组成。当前仓库的 `voice/dist/patrol-voice.bin` 初始 SP 为 `0x20004c00`，相应链接预算为 19,456 B（19.00 KiB）。两者均为构建预算。本次未测实板栈高水位。[发布镜像资源记录](../resources.json)

## 复现条件

从仓库根目录执行以下命令。绘图脚本校验两份 MP3 的哈希，并在 `voice/build/clips/test` 写出实板回放使用的 WAV。绘图依赖 FFmpeg、NumPy、Matplotlib；串口回放依赖 pySerial。实测构建使用 GCC Arm 13.2.1、TivaWare 2.2.0.295、Cortex-M4F 硬浮点和 `-O2 -ffp-contract=off`。

```sh
python3 voice/tools/plot_heldout.py /path/to/mp3 --annotations voice/results/phonetics/regions.csv --write-clips
make -C patrol -f Makefile -f ../voice/tests/board/bench.mk board-timing
```

采集版本为 [b461f97](https://github.com/r-b-cheng/embeded_cars/tree/b461f97fdd363c682148430d6589e7f2dff1167f/voice/tests/board)，测试镜像 SHA-256 为 `6c85a9d837c84e809e6384fae557bea779c27da239c6b7175c27af49caa735a1`。后续夹具在每条新录音开始时清空帧计数，支持中断后重试。

此次夹具链接地址为 `0x20000`。烧录前按仓库 AGENTS.md 确认断电，备份全片 256 KiB。CCS 的 ICDI 二进制装载操作可能擦除原程序区。装载校验测试镜像后，通过调试器将 VTOR 指向 `0x20000`，用该处的前两个向量设置初始 SP 和 Thumb PC，在复位状态下启动。串口启动标识为 `#VOICE_BOARD_TIMING 1`。夹具只需调试 USB。回放命令如下，其中输出目录应为空。测试完成后恢复并全片核对先前备份。

```sh
python3 voice/tests/board/replay.py /dev/ttyACM0 /tmp/voice-board-run --repeats 12
```
