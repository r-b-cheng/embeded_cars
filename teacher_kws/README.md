# 老师与助教双问句识别

每段录音经过同一套 8 kHz 音频前端和一个量化神经网络。三个输出分别表示无匹配、老师问句和助教问句。模型可单独运行或链接到 TM4C123 固件。

| 返回值 | 命令行输出 | 完整口令 |
|---:|---|---|
| 0 | `UNKNOWN` | 无匹配或置信度不足 |
| 1 | `BEST_TEACHER` | Who is the best **teacher** in the world? |
| 2 | `BEST_TEACHING_ASSISTANT` | Who is the best **teaching assistant** in the world? |

每次送入一句，整段（含首尾静音）需超过 2 秒且最多 5 秒。单独说 “best teacher” 或 “best teaching assistant” 不属于这两条完整口令。

## 在巡逻项目中显式选择

从仓库根目录运行。默认的 `make -C patrol` 生成普通巡逻固件。五条驾驶口令使用 `VOICE=1`，双问句使用独立的 `TEACHER_KWS=1`。两种模型各有独立镜像和权重，同时指定两个开关会报错。

| 用途 | 命令 | 产物 |
|---|---|---|
| 双问句固件，ESP 车载热点 | `make -C patrol TEACHER_KWS=1` | [teacher_kws/dist/patrol-teacher.bin](dist/patrol-teacher.bin) |
| 双问句固件，ESP 加入手机热点 | `make -C patrol TEACHER_KWS=1 personal` | `patrol/build/personal/patrol-teacher.bin` |
| 只编译 Cortex-M4F 模型库 | `make -C teacher_kws arm` | `teacher_kws/build/libteacher-kws-m4f.a` |

仓库中的车载热点双问句固件为 78,952 B，链接时整车 RAM 预算为 18,032 B（含 1 KiB 堆和 4 KiB 栈）。上述命令只编译。只有明确要求烧录双问句固件时才选择 `patrol-teacher.bin`。实板烧录遵循仓库 [AGENTS.md](../AGENTS.md) 的断电确认流程。个人热点配置沿用[巡逻项目说明](../patrol/README.md)。

### 通过 ESP 测试已运行的双问句固件

使用同一个控制连接发起停车握手，再提交一段问句。电脑连上车载热点后，在仓库根目录执行：

```sh
python3 teacher_kws/tools/send_audio.py "我的问句.wav" --host 192.168.4.1
```

工具通过 FFmpeg 转码后发送 8 kHz 单声道 μ-law。车端在开始问句时停车，识别结果仅回传标签。五口令 App 的驾驶按钮使用它自己的协议。双问句客户端按下列顺序在 TCP 7070 上交互，每条文本行以 LF 结束。

1. 发送 `0 U S`，等待序号为 0 的停车遥测。
2. 发送 `!T1`，等到 `T1 READY` 才上传音频。
3. 重复发送一个字节的块长度和相应的 μ-law 数据。最后发送长度零及全部音频的 CRC32（IEEE、小端）。每段有效长度为 16,001–40,000 个采样。
4. 读取 `T1 BEST_TEACHER`、`T1 BEST_TEACHING_ASSISTANT` 或 `T1 UNKNOWN`。CRC 错误和过短录音返回 UNKNOWN，超限或断流触发链路复位。

### 在电脑上离线试用

在 WSL 或 Linux 中，运行以下命令，将文件名换成自己的一段 WAV 或 MP3。运行需要宿主 C 编译器、Python 3 和 FFmpeg。

```sh
make -C teacher_kws preview
python3 teacher_kws/tools/recognize.py "我的问句.wav"
```

## 训练数据

| 来源 | 训练 | 验证 | 测试 |
|---|---:|---:|---:|
| 原老师录音，40 段 | 26 | 6 | 8 |
| 新助教录音，54 段 | 36 | 8 | 10 |

新 MP3 大小 10,591,130 B，成功解码 264.384 秒。两份录音逐段核对本地 Whisper base.en 转写，均匹配各自文件对应的完整问句。根据停顿切分，在长停顿附近合并了被单独分出的短尾词。时间边界和来源 SHA-256 随包提供。[分段清单](results/segments.csv) · [录音校验值](results/source.json)

每个原文件按录制顺序划分。所有截短、语速变化、加噪和拼接跟随原片段的划分，角色词互换时两段素材来自同一划分。用合成语音补充完整句和错句，并保持不同的训练、验证和测试发音预设。单模型有 32 个时间卷积通道和 48 个隐藏单元，输出三个整数分数。推理比较两个目标分数的差距，并分别检查各目标相对无关声音的分差。最终模型来自随机种子 433 的第 56 轮，使用验证数据选取阈值。

## 识别效果

| 真人原始留出录音 | 判为老师 | 判为助教 | 拒识 |
|---|---:|---:|---:|
| 老师 | 8 | 0 | 0 |
| 助教 | 0 | 10 | 0 |

原单问句模型在相同的 10 条助教录音上全部输出了老师。联合训练后，在这 18 段原声上，两类都识别正确。[同一片段的两版逐项对照](results/held_out_comparison.csv)

| 压力测试 | 结果 |
|---|---|
| 18 条真人录音统一调整到 3.4 秒 | 17 条正确，1 条助教被拒识 |
| 叠加留出环境声 | +15 dB 时正确 15/18，+8 dB 时正确 10/18；其余均拒识 |
| 截到角色词处即结束 | 18/18 拒识 |
| 按自动对齐边界截去 world | 17/18 拒识，1 条被判为老师 |
| 合成的相似错句 | 112/114 拒识，两次把 “who is the worst teaching assistant in the world” 判为助教 |
| 留出录音之间交换中间角色词（近似词边界） | 33/36 按被换入的角色分对，1 次判成相反角色，2 次拒识 |
| 留出区电机声与聊天 | 355 个重叠长窗口全部拒识 |

录音为每个类别各一个源文件。这些数字反映同一录音内的留出结果，开发中还比较过初版；独立场次或换人后的准确率需要另录检验。合成和剪接是受控诊断。额外的正确合成句首与真人后半句拼接实验仅接受 1/18，提示跨音色、跨设备或异常分词边界的组合可能被拒识。[混淆矩阵](results/metrics.json) · [逐例结果](results/predictions.csv)

## 板端资源和接入

| 项目 | 本版 |
|---|---:|
| 单套模型参数，含偏置、缩放和阈值 | 20,848 B（20.36 KiB） |
| 独立测试程序 Flash，含前端、网络和测试入口 | 27,292 B |
| 测试程序的静态 SRAM | 4,852 B |
| 测试栈高水位 | 1,636 B |
| 静态 RAM 加实测栈高水位 | 6,488 B（6.34 KiB） |
| 收齐音频后推理最长耗时 | 5.74 ms |

Renode 以 80 MIPS Cortex-M4F 和 80 MHz SysTick 回放，205 个测试输入的 ARM 输出与宿主 C 实现全部一致。另用巡逻 UART1 和 ESP-AT 夹具验证了两条真实问句的 T1 分类回包、错误 CRC、短包、传输中断、应答交错及查询时的停车状态。表中数值来自独立识别测试程序，不含手机、Wi-Fi、整车外设或其他任务的资源开销。[资源明细](results/resources.json) · [逐例 ARM 回放](results/renode.json)

在启用了 FPU 的 Cortex-M4F 工程中包含 `teacher.h`，链接 `build/libteacher-kws-m4f.a`（Thumb、hard-float、FPv4-SP-D16）。每段依次调用 `teacher_begin()`、每采样一次 `teacher_sample_pcm16(sample)`、最后 `teacher_finish()`。µ-law 字节输入可直接调用 `teacher_sample(byte)`。枚举值依次是 `TEACHER_UNKNOWN`、`TEACHER_MATCH` 和 `TEACHING_ASSISTANT_MATCH`。48 ms 步长的频谱序列复用一个静态实例。预训练权重内置于库中。

也可单独使用 C 源码。二进制参数 `teacher_weights.bin` 中卷积权重形状为 32×3×20，隐藏全连接权重为 48×384，输出权重为 3×48。各层依次存储 int8 权重和 int32 小端偏置，前两层各跟一个 float32 缩放，最后是三个 int32 阈值，分别用于两角色的最小分差、老师相对无关声音的最小分差、助教相对无关声音的最小分差。

## 构建与复现

```sh
make preview
make arm
make test
```

复现训练需两个原始问句 MP3、电机声和聊天录音 `negative.mp3`，以及原有短口令切片作负例。把“口令录音-v2-125个分段.zip”解压到 `build/other`，其中应包含 `segments.csv` 和 `clips/`。使用 Python、NumPy、SciPy、PyTorch、FFmpeg、eSpeak NG 1.51 和 C 编译器。

```sh
python3 tools/prepare.py /embedded --field /embedded/negative.mp3
python3 tools/train.py --other-clips build/other
python3 tests/renode.py --other-clips build/other
```

从本目录运行上面的模型验证命令。仓库根目录还可运行 `make -C patrol teacher-kws-renode` 验证整车 UART 接收路径，默认读取准备阶段切出的两条留出录音，可用 `TEACHER_WAV`、`ASSISTANT_WAV` 指定对应类别的 8 kHz 单声道 PCM16 WAV。仿真需要 Arm GNU 工具链和 Renode。`build/teacher-test.elf` 供模拟器注入音频使用，应用接入时使用静态库或源码。
