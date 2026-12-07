# TM4C123 小车语音遥控 v2

手机按住说话，经 ESP-01S 实时上传音频。TM4C123GH6PM 提取特征、识别口令，并调用巡逻车已有的动作控制器。固件和 Android 客户端在 [dist](dist/)。已安装第一版语音 App 的手机可以继续使用，同一块开发板只需更新 `patrol-voice.bin`。

| 说出的口令 | 车端动作 |
|---|---|
| go straight | 普通直行，PWM 上限 55% |
| turn left | 从当前航向左转 90°，PWM 上限 60% |
| turn right | 从当前航向右转 90°，PWM 上限 60% |
| reversing | 沿用巡逻车的限距倒车，上限 300 mm、50% PWM |
| stop | 停车 |
| 未识别、静音或校验失败 | 停车 |

## 使用

1. 用 TI UniFlash 或项目现有的烧录工具，把 `dist/patrol-voice.bin` 写到 TM4C123GH6PM 的 Flash 起始地址 `0x00000000`。固件已内置模型。最后两页属于原项目的车辆日志。若要保留日志，仅擦除程序占用的页。
2. ESP-01S 接原项目的 UART1，115200、8N1，使用 ESP AT 固件。启动语音版后，Android 手机连接 `Patrol-Car` 热点，默认密码 `SurveyCar01`。接线见[巡逻车接线表](../patrol/WIRING.md)。
3. 安装 `dist/car-voice.apk`，授予麦克风权限，点击“连接小车”。默认地址为 `192.168.4.1:7070`。现有巡逻 App 与语音 App 共享同一个控制连接，使用语音前先断开另一客户端。
4. 按住按钮，说一句口令，松手确认；每次最多 2 秒。开始新一段录音时车端先停车。手机收到已执行的指令后，每约 120 ms 加一个往返时间续约。按“停车并断开”或离开应用会关闭连接；车辆沿用原固件的断连处理和 650 ms 运动租约。B 指令沿用原倒车协议及限距，车上没有后向测距数据。

## 模型与数据

使用 8 kHz 单声道 G.711 μ-law。每 16 ms 更新一帧 256 点 FFT，计算 20 个 log-mel 频带。板上保留短时频谱，按能量定位词段并扣减每带背景。整句重采样为 24 帧，时间卷积、逐通道卷积和逐点卷积负责识别大类。方向分支另取词尾的 16 帧，区分 left 和 right。最后一帧收到后即可计算结果。卷积和全连接权重为 int8，点积使用 Cortex-M4 DSP 指令及 int32 累加，频谱使用 M4F 单精度运算。结构参考了 Arm 的深度可分离卷积关键词识别方案。[Arm ML-KWS-for-MCU](https://github.com/ARM-software/ML-KWS-for-MCU)

7 个 MP3 共切出 125 个候选片段。本次新增的 turn left2 有 17 次发音，turn right2 有 16 次。每个新文件的最后 4 次专用于测试，之前的 2 次用于选择模型，其余 11 次左转、10 次右转进入训练。原有 19 条留出口令和两个已确认的嘶声 A、B 沿用原来的划分。总体包含 74 条训练口令、17 条验证口令、27 条测试口令、2 条参与训练的困难负例，以及 5 条排除的待定片段。训练增强仅使用训练片段及其背景。验证增强只用于评估验证口令在音量、语速和底噪变化下的稳定性。另取两份新录音测试区内的 6 段停顿做环境声检查。[分段清单](results/segments.csv) · [停顿位置](results/pauses.csv)

在相同网络结构下训练三次，通过验证集选择整数模型与拒识阈值。判定时同时检查候选口令和次选的差距、候选大类和“无关声音”的差距。停车与运动有各自的拒识阈值。部署模型对应随机种子 1236 的第 44 轮，训练权重使用训练集，阈值和轮次使用验证集。

训练加入 Google Mini Speech Commands 的真实单词，以及由训练片段中的 turn 和外部 left/right 单词拼成的语音。无关语音使用 FSDD，训练、验证和测试分别使用不同的数字发音人。常规测试负例由 lucas 的 500 段英语数字和 64 段合成静音、噪声、音调组成。额外从 Mini Speech Commands 的 down、go、no、up、yes 五个词中，各取 40 段做测试；这些词不是本车口令。附加验证和测试由不同说话人录制，并排除了供给 Mini 训练样本的说话人。Mini Speech Commands 来自 Pete Warden 等贡献者的 Speech Commands 数据集，按 CC BY 4.0 提供。FSDD 来自 Zohar Jackson 等贡献者，录音采用 CC BY-SA 4.0。外部录音需在本地获取。[Google 数据说明](https://www.tensorflow.org/tutorials/audio/simple_audio) · [Speech Commands 论文](https://arxiv.org/abs/1804.03209) · [FSDD 项目与许可](https://github.com/Jakobovski/free-spoken-digit-dataset)

| 留出口令 | 正确 / 数量 | 拒识 | 发出其他动作 |
|---|---:|---:|---:|
| 直行 | 2 / 2 | 0 | 0 |
| 左转 90° | 7 / 7 | 0 | 0 |
| 右转 90° | 8 / 9 | 1 | 0 |
| 倒车 | 5 / 5 | 0 | 0 |
| 停车 | 4 / 4 | 0 | 0 |
| 合计 | 26 / 27 | 1 | 0 |

在两份新文件预留的 8 段上，v1 正确 3 段，拒识 4 段，把 1 段右转判成左转。v2 左、右转各 4 段全部正确。原有 19 条留出口令正确数从 14 提高到 18。两份新录音均来自同一说话人，每个方向各来自一个连续文件，仍缺少独立录音场次和实车行驶噪声下的准确率。[两版逐段对照](results/command_comparison.csv)

常规的 564 个测试负例全部拒识。在额外的 200 段无关英语单词中，198 段拒识，两段 “up” 分别触发了左转和停车。六段录音间隙和用户确认的两段嘶声均返回 UNKNOWN；两段嘶声参与过训练，属于回归检查。上述离散片段的数字不能换算成日常连续录音每小时的误触发次数。[混淆矩阵](results/evaluation.json) · [逐例预测](results/predictions.csv)

## 资源与时延

| 项目 | 本次构建 |
|---|---:|
| 部署参数，含所有权重、偏置、量化系数和拒识阈值 | 25,952 B，25.34 KiB |
| 完整巡逻车语音版固件 | 80,220 B |
| 整车静态 SRAM 区域，包含对齐空隙和 RAM 向量表 | 13,932 B |
| 加上对齐、1,024 B 有界 libc 堆和 4,096 B 栈的整车 SRAM 总预算 | 19,056 B，18.61 KiB |
| Renode 夹具主线程及异常栈实测高水位 | 1,552 B |
| 每帧特征处理，仿真最大值 | 0.458 ms |
| 合法尾包完成后，末端分类最大值 | 5.628 ms |
| 尾包进入末端分类至车辆控制器处理完动作，仿真最大值 | 5.659 ms |
| 音频传输期间仿真控制循环最大间隔 | 14 ms |

时延基于 Renode 1.17、Cortex-M4、80 MIPS、80 MHz SysTick。手机每包 160 个样本，即 20 ms，录音过程中同步发送。表中的末端耗时另加手机松键采集块、Wi-Fi 和 ESP 排队时间才构成用户感受到的延迟。整车镜像的初始栈指针为 `0x20004a70`。语音构建在链接时检查 20 KiB 上限，并限制 libc 堆为 1 KiB。本次仿真中堆高水位为 0 B。实板 CPU 周期和实际无线时延仍需实测。[镜像资源核对](results/resources.json)

## 构建与复现

在仓库根目录运行。训练使用 Python 3.10、NumPy 2.2、SciPy 1.15、PyTorch 2.10、FFmpeg、宿主 C 编译器。现成的权重已随源码提供；只编译固件时无需训练环境。

```bash
git clone https://github.com/Jakobovski/free-spoken-digit-dataset /tmp/car-fsdd
git -C /tmp/car-fsdd checkout 26eb9aaf76e81b692f806f9140c2d2777410d7a1
curl -fL https://storage.googleapis.com/download.tensorflow.org/data/mini_speech_commands.zip -o /tmp/car-mini.zip
echo '49650f2341b26d886b46b3f4fb8fed59e30300b17550f1ee4a768b3106cf93a0  /tmp/car-mini.zip' | sha256sum -c -
unzip -qo /tmp/car-mini.zip -d /tmp/car-mini
python voice/tools/prepare.py /embedded
python voice/tools/train.py /tmp/car-fsdd /tmp/car-mini/mini_speech_commands
make -C patrol -f Makefile -f ../voice/patrol.mk voice TIVAWARE=/path/to/TivaWare
make -C patrol -f Makefile -f ../voice/patrol.mk voice-renode TIVAWARE=/path/to/TivaWare
ANDROID_HOME=/path/to/Android/Sdk bash voice/android/build.sh
```

本次使用 GCC Arm Embedded 13.2.1 和 TI DriverLib 2.1.4.178。工程默认也支持配置原仓库指定的 TivaWare 路径。Android 构建使用 platform 35、build-tools 35、JDK，输出调试签名 APK。编译脚本支持用 `AAPT2` 指定 Linux 版本 aapt2。[本次使用的 DriverLib 快照](https://github.com/Igor-Misic/TivaWare_C_Series_Driverlib/tree/56725ef246ca2bf524a69f5f2167c1b286492828)

`voice-weights.bin` 依次包含六层的 int8 行优先权重、int32 小端偏置、float32 小端量化系数，最后依次是三个 float32 小端阈值，分别为候选与次选的最小分差、运动大类相对无关声音的最小分差、停车大类相对无关声音的最小分差。权重形状依次为 32×3×20、32×5、48×32、5×192、64×320、2×64。板上数组来自 `firmware/weights.inc`。该文本文件用十进制写出系数，Flash 占用以二进制参数计。

## 传输与 Renode 验证

客户端先用原协议的 `0 U S\n` 握手（实际序号可变），等待同序号遥测。然后发 `!K1\n`，后续为多个长度字节和对应的 μ-law 数据。长度 0 表示结束，紧跟全部音频字节的 IEEE CRC32，小端。长度可以跨越 ESP 的任意 `+IPD` 边界，单次总上限 16,000 字节。CRC 失败、短片段和低置信度返回 `K UNKNOWN S\n`，断流超过 550 ms 触发链路复位。正常响应如 `K LEFT90 A 1 90 60 0\n`。手机使用同一任务号续约，避免重复启动 90° 任务。该入口只在语音版编译时启用。

Renode 加载仓库已有的 Cortex-M4、256 KiB Flash、32 KiB SRAM 和 UART1 平台。夹具执行与发布固件相同的 UART 中断、ESP-AT 解析、音频前端、量化网络及车辆控制代码，传感器由原项目测试夹具提供。测试使用 APK 共用的 Java 封包代码生成手机载荷，刻意将 TCP 片段和音频块切在不同位置，再通过模拟 UART 接收。检查 27 条口令、6 段实际录音停顿、两条已知嘶声、静音、错误 CRC、过短和中途截断，并从普通遥测验证控制器收到的动作和有符号角度。实际无线射频、传感器和车轮角度需要在实车测量。[仿真逐例记录](results/renode.json)
