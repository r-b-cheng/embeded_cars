# TM4C123 小车语音遥控 v3

手机按住说话，经 ESP-01S 实时上传音频。TM4C123GH6PM 提取特征、识别口令，并调用巡逻车已有的动作控制器。固件和 Android 客户端在 [dist](dist/)。已安装 v1 或 v2 语音 App 的手机可以继续使用，同一块开发板只需更新 `patrol-voice.bin`。

| 说出的口令 | 车端动作 |
|---|---|
| go straight | 普通直行，PWM 上限 55% |
| turn left | 从当前航向左转 90°，PWM 上限 60% |
| turn right | 从当前航向右转 90°，PWM 上限 60% |
| reversing | 沿用巡逻车的限距倒车，上限 300 mm、50% PWM |
| stop | 停车 |
| 未识别、静音或校验失败 | 停车 |

## 使用

1. 只有明确要求在开发板上烧录语音功能时，才用 TI UniFlash 或项目现有的烧录工具，把 `dist/patrol-voice.bin` 写到 TM4C123GH6PM 的 Flash 起始地址 `0x00000000`。固件已内置模型。最后两页属于原项目的车辆日志。若要保留日志，仅擦除程序占用的页。
2. ESP-01S 接原项目的 UART1，115200、8N1，使用 ESP AT 固件。启动语音版后，Android 手机连接 `Patrol-Car` 热点，默认密码 `SurveyCar01`。接线见[巡逻车接线表](../patrol/WIRING.md)。
3. 安装 `dist/car-voice.apk`，授予麦克风权限，点击“连接小车”。默认地址为 `192.168.4.1:7070`。现有巡逻 App 与语音 App 共享同一个控制连接，使用语音前先断开另一客户端。
4. 按住按钮，说一句口令，松手确认；每次最多 2 秒。开始新一段录音时车端先停车。手机收到已执行的指令后，每约 120 ms 加一个往返时间续约。按“停车并断开”或离开应用会关闭连接；车辆沿用原固件的断连处理和 650 ms 运动租约。B 指令沿用原倒车协议及限距，车上没有后向测距数据。

## 模型与数据

使用 8 kHz 单声道 G.711 μ-law。每 16 ms 更新一帧 256 点 FFT，计算 20 个 log-mel 频带。板上保留短时频谱，按能量定位词段并扣减每带背景。整句重采样为 24 帧，时间卷积、逐通道卷积和逐点卷积负责识别大类。方向分支另取词尾的 16 帧，区分 left 和 right。最后一帧收到后即可计算结果。卷积和全连接权重为 int8，点积使用 Cortex-M4 DSP 指令及 int32 累加，频谱使用 M4F 单精度运算。结构参考了 Arm 的深度可分离卷积关键词识别方案。[Arm ML-KWS-for-MCU](https://github.com/ARM-software/ML-KWS-for-MCU)

7 个口令 MP3 共切出 125 个候选片段。第二批录音中的 turn left2 有 17 次发音，turn right2 有 16 次。每个新文件的最后 4 次专用于测试，之前的 2 次用于选择模型，其余 11 次左转、10 次右转进入训练。原有 19 条留出口令和两个已确认的嘶声 A、B 沿用原来的划分。总体包含 74 条训练口令、17 条验证口令、27 条测试口令、2 条参与训练的困难负例，以及 5 条排除的待定片段。训练增强仅使用训练片段及其背景。验证增强只用于评估验证口令在音量、语速和底噪变化下的稳定性。另取两份新录音测试区内的 6 段停顿做环境声检查。[分段清单](results/segments.csv) · [停顿位置](results/pauses.csv)

在相同网络结构下训练三次，通过验证集选择整数模型与拒识阈值。判定时同时检查候选口令和次选的差距、候选大类和“无关声音”的差距。停车与运动有各自的拒识阈值。沿用的 v2 五分类模型对应随机种子 1236 的第 44 轮，训练权重使用训练集，阈值和轮次使用验证集。

训练加入 Google Mini Speech Commands 的真实单词，以及由训练片段中的 turn 和外部 left/right 单词拼成的语音。无关语音使用 FSDD，训练、验证和测试分别使用不同的数字发音人。常规测试负例由 lucas 的 500 段英语数字和 64 段合成静音、噪声、音调组成。额外从 Mini Speech Commands 的 down、go、no、up、yes 五个词中，各取 40 段做测试；这些词不是本车口令。附加验证和测试由不同说话人录制，并排除了供给 Mini 训练样本的说话人。Mini Speech Commands 来自 Pete Warden 等贡献者的 Speech Commands 数据集，按 CC BY 4.0 提供。FSDD 来自 Zohar Jackson 等贡献者，录音采用 CC BY-SA 4.0。外部录音需在本地获取。[Google 数据说明](https://www.tensorflow.org/tutorials/audio/simple_audio) · [Speech Commands 论文](https://arxiv.org/abs/1804.03209) · [FSDD 项目与许可](https://github.com/Jakobovski/free-spoken-digit-dataset)

| 留出口令 | 正确 / 数量 | 拒识 | 发出其他动作 |
|---|---:|---:|---:|
| 直行 | 2 / 2 | 0 | 0 |
| 左转 90° | 7 / 7 | 0 | 0 |
| 右转 90° | 8 / 9 | 1 | 0 |
| 倒车 | 5 / 5 | 0 | 0 |
| 停车 | 4 / 4 | 0 | 0 |
| 合计 | 26 / 27 | 1 | 0 |

在两份新文件预留的 8 段上，v1 正确 3 段，拒识 4 段，把 1 段右转判成左转。v2 和 v3 的左、右转各 4 段全部正确。原有 19 条留出口令正确数从 14 提高到 18。两份新录音均来自同一说话人，每个方向各来自一个连续文件，仍缺少独立录音场次和实车行驶噪声下的准确率。[两版逐段对照](results/command_comparison.csv)

常规 564 个测试负例全部拒识。额外 200 段无关英语单词中，v3 拒识 199 段，1 段 “up” 误判为停车。v2 将另一段 “up” 判为左转，v3 已拒识。原有 6 段录音间隙及 2 段参与训练的嘶声都返回 UNKNOWN。[混淆矩阵](results/evaluation.json) · [逐例预测](results/predictions.csv)

## 电机与聊天录音

本次新增的 `negative.mp3` 全部按无口令处理。FFmpeg 在文件尾报告无效 MP3 帧，实际解码 312.792 秒。按 8 kHz 单声道音频模拟手机按下、松开时的单次请求。每分钟 0–32 秒用于训练，34–44 秒用于选模型和阈值，46–58 秒留作测试。相邻集合间留 2 秒空隙，每个训练、验证或测试窗口完整落在其区间内。最终测试覆盖 5 段各 12 秒的现场音频。实际使用的录音与解码 PCM 的哈希已写入结果。

v3 在 v2 接受口令后加一次二分类。它复用 20 个 log-mel 频带，把相邻帧相加后得到 240 个输入，再经 32 个 int8 隐单元判断是否放行原动作。训练使用用户的环境声、原有语音及训练区内合成的带噪口令，并给曾骗过 v2 的训练负例更高权重。验证时优先保留原有清晰口令和混合口令。最终采用随机种子 914、第 35 轮、整数阈值 235。放行后执行原动作，低于阈值返回 UNKNOWN，车端停车。

| 命令缺席时的测试 | 窗口数 | v2 误识 | v3 误识 |
|---|---:|---:|---:|
| 整份录音，按秒不重叠切分，末段 0.792 秒 | 313 | 22（直行 13、左转 6、右转 3） | 0 |
| 仅留出区，按秒不重叠切分 | 60 | 1 次直行 | 0 |
| 仅留出区，每 0.25 秒起一组不同长度的窗口 | 1,120 | 39（运动 37、停车 2） | 0 |

多长度窗口分别为 0.25、0.5、1、1.5 和 2 秒，存在重叠。整份录音共测试 6,240 个窗口，包含训练区和验证区；留出区数据独立计算。时间戳从解码音频的首个采样点算起。App 只在按住说话时接收音频，表中数字衡量模拟按键录音的误识，无法直接换算成每小时实车误触发率。[逐秒误识时间](results/environment_triggers.csv) · [全部窗口的逐例输出](results/environment_windows.csv) · [分区统计](results/field_evaluation.json)

另将 27 条留出口令与留出区的环境声配对，在两个信噪比下复测。+15 dB 时 v2 和 v3 都为 20 条正确、4 条拒识、3 条错误动作。+8 dB 时 v2 为 12 条正确、13 条拒识、2 条错误动作，v3 为 11 条正确、14 条拒识、2 条错误动作。这是数字混音压力测试，真实电机开启时的口令准确率仍需另录测量。[混合口令逐段结果](results/mixed_command_test.csv)

## 留出口令频谱

两张共用色标的时频图标出了直行和倒车录音中的 /s/ 及相邻元音。表中同时给出切片内和原录音的时间位置。[频谱图和音素频段表](results/phonetics/README.md)

## 资源与时延

下表沿用 v3 资源记录（提交 `c870bf6`）和当时的 Renode 测试。

| 项目 | v3 记录 |
|---|---:|
| 部署参数，含所有权重、偏置、量化系数和拒识阈值 | 33,800 B，33.01 KiB |
| 完整巡逻车语音版固件 | 88,380 B |
| 整车静态 SRAM 区域，包含对齐空隙和 RAM 向量表 | 13,932 B |
| 加上对齐、1,024 B 有界 libc 堆和 4,096 B 栈的整车 SRAM 总预算 | 19,056 B，18.61 KiB |
| Renode 夹具主线程及异常栈实测高水位 | 1,552 B |
| 每帧特征处理，仿真最大值 | 0.458 ms |
| 合法尾包完成后，末端分类最大值 | 5.887 ms |
| 尾包进入末端分类至车辆控制器处理完动作，仿真最大值 | 5.918 ms |
| 音频传输期间仿真控制循环最大间隔 | 15 ms |

时延基于 Renode 1.17、Cortex-M4、80 MIPS、80 MHz SysTick。手机每包 160 个样本，即 20 ms，录音过程中同步发送。表中的末端耗时另加手机松键采集块、Wi-Fi 和 ESP 排队时间才构成用户感受到的延迟。该版整车镜像的初始栈指针为 `0x20004a70`。语音构建在链接时检查 20 KiB 上限，并限制 libc 堆为 1 KiB。本次仿真中堆高水位为 0 B。无线传输时延仍需实测。[镜像资源核对](results/resources.json)

TM4C123GH6PM 在 80 MHz 下实测 1,776 帧、24 次口令回放。单帧特征提取中位数为 0.766 ms，最后一个非空音频块至分类结束为 9.066 ms，CRC 尾包至控制器接收命令为 8.924 ms。[实板中位数、最大值及逐次记录](results/board-timing/README.md)

## 构建与复现

在仓库根目录运行。训练使用 Python 3.10、NumPy 2.2、SciPy 1.15、PyTorch 2.10、FFmpeg、宿主 C 编译器。现成的权重已随源码提供。直接编译语音版可执行下方带 `VOICE=1` 的 make 命令，也可用 `make -C patrol voice`。默认编译入口 `make -C patrol` 生成普通巡逻镜像。两种镜像使用独立的输出路径。

```bash
git clone https://github.com/Jakobovski/free-spoken-digit-dataset /tmp/car-fsdd
git -C /tmp/car-fsdd checkout 26eb9aaf76e81b692f806f9140c2d2777410d7a1
curl -fL https://storage.googleapis.com/download.tensorflow.org/data/mini_speech_commands.zip -o /tmp/car-mini.zip
echo '49650f2341b26d886b46b3f4fb8fed59e30300b17550f1ee4a768b3106cf93a0  /tmp/car-mini.zip' | sha256sum -c -
unzip -qo /tmp/car-mini.zip -d /tmp/car-mini
python voice/tools/prepare.py /embedded
python voice/tools/train.py /tmp/car-fsdd /tmp/car-mini/mini_speech_commands
python voice/tools/train_gate.py /embedded/negative.mp3 /tmp/car-fsdd /tmp/car-mini/mini_speech_commands
make -C patrol VOICE=1 TIVAWARE=/path/to/TivaWare
make -C patrol voice-renode TIVAWARE=/path/to/TivaWare
ANDROID_HOME=/path/to/Android/Sdk bash voice/android/build.sh
```

本次使用 GCC Arm Embedded 13.2.1 和 TI DriverLib 2.1.4.178。工程默认也支持配置原仓库指定的 TivaWare 路径。Android 构建使用 platform 35、build-tools 35、JDK，输出调试签名 APK。编译脚本支持用 `AAPT2` 指定 Linux 版本 aapt2。[本次使用的 DriverLib 快照](https://github.com/Igor-Misic/TivaWare_C_Series_Driverlib/tree/56725ef246ca2bf524a69f5f2167c1b286492828)

`voice-weights.bin` 依次包含六层的 int8 行优先权重、int32 小端偏置、float32 小端量化系数，随后依次是三个 float32 小端阈值，分别为候选与次选的最小分差、运动大类相对无关声音的最小分差、停车大类相对无关声音的最小分差。权重形状依次为 32×3×20、32×5、48×32、5×192、64×320、2×64。板上数组来自 `firmware/weights.inc`。之后追加 7,848 B 的环境声判别参数，依次为 32×240 个 int8 输入权重、32 个 int32 偏置、32 个 int8 输出权重、1 个 float32 缩放系数和 1 个 int32 判别阈值，来自 `firmware/gate_weights.inc`。

## 传输与 Renode 验证

客户端先用原协议的 `0 U S\n` 握手（实际序号可变），等待同序号遥测。然后发 `!K1\n`，后续为多个长度字节和对应的 μ-law 数据。长度 0 表示结束，紧跟全部音频字节的 IEEE CRC32，小端。长度可以跨越 ESP 的任意 `+IPD` 边界，单次总上限 16,000 字节。CRC 失败、短片段和低置信度返回 `K UNKNOWN S\n`，断流超过 550 ms 触发链路复位。正常响应如 `K LEFT90 A 1 90 60 0\n`。手机使用同一任务号续约，避免重复启动 90° 任务。该入口只在语音版编译时启用。

Renode 加载仓库已有的 Cortex-M4、256 KiB Flash、32 KiB SRAM 和 UART1 平台。夹具执行与发布固件相同的 UART 中断、ESP-AT 解析、音频前端、量化网络及车辆控制代码，传感器由原项目测试夹具提供。测试使用 APK 共用的 Java 封包代码生成手机载荷，刻意将 TCP 片段和音频块切在不同位置，再通过模拟 UART 接收。检查 27 条口令、6 段实际录音停顿、两条已知嘶声、60 个留出区按秒片段、5 个旧版误识的额外窗口、静音、错误 CRC、过短和中途截断，并从普通遥测验证控制器收到的动作和有符号角度。实际无线射频、传感器和车轮角度需要在实车测量。[仿真逐例记录](results/renode.json)
