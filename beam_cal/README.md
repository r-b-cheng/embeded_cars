# beam_cal — SG90 + HC-SR04 波束标定

用实测数据得到检测概率模型 `P_detect(d, θ)`，再据此生成**带角度权重的扇形概率栅格**，
替代现有代码里「声束均匀、固定 7.5° 半角、全局丢测率」的假设。

- `d`：目标距离，单位 cm；实验取 20、50、100、150、200 cm。
- `θ`：目标相对传感器中心轴的偏角，单位度；实验取 −45°…+45°，步长 2°。
- `P_detect`：同一 (d, θ) 下，**回波有效且距离在容差内**的次数 ÷ 总采样次数。

> 注意：θ 是**下发给 SG90 的指令角**。SG90 没有角度反馈，脉宽到真实角度的换算
> 默认按标准 11.11 µs/deg、中心 1500 µs 处理。换舵机、重装舵臂或发现左右不对称后，
> 必须重新标定角度基准（见第 6 节）。

## 1. 目录

```text
beam_cal/
├── firmware/
│   ├── main.c              # 标定固件：收到 's' 后扫一遍并逐行输出
│   └── beam_cal_config.h   # 角度范围/步长/采样数/间隔/脉宽映射
├── Makefile                # ARM 固件构建（复用 patrol 的驱动与启动文件）
├── tools/
│   ├── collect.py          # PC 串口采集（也支持离线回放日志）
│   ├── beam_model.py       # 解析、统计、查表 + 双线性插值
│   ├── fit_beam.py         # 原始 CSV -> 模型表/JSON/高斯摘要/图
│   ├── fan_grid.py         # 角度加权扇形概率栅格
│   └── build_fan_grid.py   # 用模型 + 扫描生成 PGM/CSV
├── examples/
│   └── make_demo_data.py   # 无硬件时生成合成数据，跑通全流程
├── tests/                  # 纯 Python 单元测试
└── data/                   # 采集与输出（默认被 .gitignore 忽略）
```

## 2. 硬件与接线

沿用现有已验证接线，不要重新发明：

- 舵机与供电：[servo_sg90/WIRING.md](../servo_sg90/WIRING.md)
- 整车针脚：[patrol/WIRING.md](../patrol/WIRING.md)

标定固件使用的引脚：

| 信号 | 引脚 | 说明 |
|---|---|---|
| SG90 信号 | **PC7 / WT1CCP1** | Wide Timer 1B，20 ms 帧 |
| HC-SR04 TRIG | **PA2** | 20 µs 触发 |
| HC-SR04 ECHO | **PB2** | 输入，固件轮询计时 |
| 调试串口 | **UART0 PA0/PA1** | 板载 DEBUG USB 虚拟串口，115200 8N1 |
| 电机 | PB4–PB7 | 标定期间固件保持停车；建议断开电机电源或架空 |

安全要求：

1. **SG90 红线接外部降压模块的固定 5 V，不要接开发板 3.3 V / VBUS。**
2. 舵机地、HC-SR04 地、开发板地必须共地。
3. 第一次上电先不要装车头、不要顶住任何东西，确认 ±45°（1000–2000 µs）没有机械顶死或持续嗡响。
4. 标定只在静止状态进行，车轮不会转；但仍建议断开电机支路，避免误动作。
5. HC-SR04 的 ECHO 是 5 V 电平，沿用现有 PB2 接法；不要额外加未知分压/上拉。

## 3. 编译与烧录

需要 Arm GNU 工具链和 TivaWare（与 `patrol/` 相同）。在本目录：

```bash
make TIVAWARE=/path/to/TivaWare_C_Series-2.2.0.295
# 输出 build/beam_cal.bin
```

Windows 若已在 PATH 中：

```powershell
make TIVAWARE='C:\ti\TivaWare_C_Series-2.2.0.295'
# 或使用 PowerShell 脚本（可指定工具链目录）
.\build.ps1 -TivaWare 'C:\ti\TivaWare_C_Series-2.2.0.295'
```

### 无 TivaWare 的裸机版本（本次台架实测使用）

如果只装了 `arm-none-eabi-gcc`、没有 TivaWare，可以构建自包含的
`firmware/main_bare.c`（16 MHz PIOSC、UART0、PC7 舵机、PA2/PB2 超声）：

```bash
make bare
# 输出 build/beam_cal_bare.bin
```

该版本已于 2026-12-07 在 EK-TM4C123GXL 上烧录并完成真实扫描；
串口输出格式与 `build/beam_cal.bin` 相同。TivaWare 版本在本开发机未烧录。

烧录：用 LM Flash Programmer（ICDI，`EK-TM4C123GXL`）、CCS/UniFlash，
或 CCS Scripting 把 `build/beam_cal_bare.bin` 写到 **0x00000000**，
擦除必要页并校验后复位。烧录会覆盖板上现有固件，先按现有流程备份。

> 本次实测数据与生成的栅格保存在 [`data/measured/`](data/measured/README.md)，
> 包含原始串口日志、扫描 CSV、单距离模型和扇形栅格。

## 4. 串口与快速自检

用任意串口工具打开板载 DEBUG USB 的 COM 口（115200 8N1），应看到：

```text
#BEAMCAL 1 firmware=beam_cal_bare
# Output: S <sweep> <sample> <angle_mdeg> <valid> <echo_us> <distance_mm>
# commands: s=sweep  t=single  d=diag  c=center  h=help  ?=parameters
# PARAM range=-45..45 step=2 samples=20 period_ms=70 settle_ms=150 angles=46 center_us=1500 per_deg_us=11.11
#READY
```

发 `s` 后开始一次扫描，约 **70 秒**（46 角 × 20 次 × 70 ms + 稳定时间）：

```text
#START 1 12345
S 1 0 -45000 1 1164 199
S 1 1 -45000 0 0 -1
...
#END 1 75000 920
#READY
```

- 每行 7 个字段：`S 扫描号 样本号 角度(毫度) 有效 回波µs 距离mm`。
- `有效=1` 仅表示回波宽度在 116–23320 µs 内；是否「距离正确」由 PC 端按已知目标距离判断。
- `c` 回中，`t` 中心单次测量，`d` 回波诊断，`h` 帮助，`?` 打印参数。
- **注意**：从 −45° 起、步长 2° 得到的是 −45,−43,…,−1,+1,…,+45，**没有 0°**。
  下一次固件会在中心补一个 0° 采样点，再做干净波束标定。

采样间隔在固件里是 **70 ms**（实验下限 60 ms，留 10 ms 余量）；如需更慢，
改 `beam_cal_config.h` 的 `BEAMCAL_SAMPLE_PERIOD_MS` 后重新编译。

## 5. 实验步骤

一次完整实验建议 30–40 分钟：

1. 把 HC-SR04 固定在小车中心轴前方，舵机装好；车静止，探头高度对准目标中心。
2. 目标用平整、面积大于声束覆盖面的硬板（约 A4 以上），垂直立在量好的距离上，
   左右居中于探头中心轴。地面/墙面/桌椅不要形成更强反射。
3. 记录目标距离（卷尺量探头面到板面），跑一个距离：
   ```bash
   python -m pip install -r requirements.txt   # 只做一次
   python tools/collect.py --port COM5 --distance-cm 20 --sweeps 3 --out data/d020.csv
   ```
   - `--sweeps 3` 表示重复扫 3 遍，拟合时会合并；每遍约 70 s。
   - 串口名：Windows 例 `COM5`，Linux 例 `/dev/ttyACM0`。
4. 依次完成 50、100、150、200 cm（`data/d050.csv` … `data/d200.csv`）。
5. 每次换距离后，先发 `c` 回中并确认目标在中心，再开始采集。
6. 建议先空采一遍检查：中心角回波稳定、±45° 没有机械异响。

实验环境要求：

- 环境温度变化大时，声速会变；本流程用固件固定的 0.0343 cm/µs 换算，跨温度实验要记录室温。
- 目标太小、太斜、吸声材料会导致「角度还没偏多少就丢回波」，这是真实的波束/反射特性，
  但解释时要和目标尺寸一起记录。
- 每个 (d, θ) 至少 20 次；重复 3 遍可看批次间波动。

## 6. 角度基准（重要）

固件按标准 SG90 线性映射：

```text
pulse_us = 1500 + angle_mdeg * 100 / 9000
-45° -> 1000 µs,  0° -> 1500 µs,  +45° -> 2000 µs
```

现有资料只现场确认过 **1100–1900 µs** 两轮试摆，**没有量过真实角度**。
因此：

- 如果 ±45° 处舵机顶死/嗡响，先把 `BEAMCAL_MAX_DEG` 降到 ±35° 或调整脉宽范围；
  不要为了凑范围牺牲舵机。
- 若要做「真实 θ」模型，用角度尺/量角器在 0°、±15°、±30°、±45° 处标记舵臂实际指向，
  算出实际 `µs/deg` 和中心偏移，再改 `beam_cal_config.h` 的映射。否则模型横轴是**指令角**，
  左右不对称会直接进入 `P_detect`。
- 舵机回差（齿轮间隙）会让「同一指令角」在正反行程略有差异。固定单向扫描
  （本固件从 −45° 单调扫到 +45°）可以减小这项影响；不要来回抖动。

## 7. 拟合模型

```bash
python tools/fit_beam.py data/d020.csv data/d050.csv data/d100.csv \
    data/d150.csv data/d200.csv --out-dir data --prefix beam_model --plot
```

输出：

| 文件 | 内容 |
|---|---|
| `beam_model_table.csv` | 每个 (距离, 角度) 的样本数、有效数、正确数、`p_valid`、`p_detect` |
| `beam_model_pivot.csv` | 距离×角度 的 `p_detect` 矩阵，方便 Excel 查看 |
| `beam_model.json` | 可被 `beam_model.DetectionModel` 加载的查表模型 |
| `beam_model_gaussian.csv` | 可选的高斯/超高斯摘要（仅报告用） |
| `beam_model.png` | `--plot` 时的热图与各距离角度响应 |

距离正确判据（默认）：`|实测 − 目标| ≤ max(30 mm, 5% × 目标)`。
可用 `--tol-abs-mm` / `--tol-rel` 调整。命令行还会打印每个距离的
`peak` 和 `half-angle@50% / @10%`，可直接用来替换旧的 7.5° 常数。

模型 JSON 结构：

```json
{
  "kind": "hc-sr04-detection-model",
  "distance_unit": "cm",
  "angle_unit": "deg",
  "distances_cm": [20, 50, 100, 150, 200],
  "angles_deg": [-45, -43, "...", 45],
  "p_detect": [[...], ["..."]]
}
```

`DetectionModel.p_detect(d_cm, theta_deg)` 做双线性插值：
距离超出范围按端点钳位，角度超出实测 ±45° 返回 0（不凭空假设旁瓣）。

## 8. 扇形概率栅格

```bash
# 用模型 + 一个扫描生成栅格；--demo 会用矩形房间做理想回波演示
python tools/build_fan_grid.py --model data/beam_model.json --demo \
    --pose 500,1250,0 --out-prefix data/fan_grid

# 或用真实扫描：CSV 三列 bearing_deg,distance_mm,hit
python tools/build_fan_grid.py --model data/beam_model.json \
    --scan data/scan.csv --pose 1000,1000,0 --out-prefix data/fan_grid
```

更新规则（`fan_grid.py`）：

- **有回波**：沿中心射线标记 free，权重乘该 (d, θ) 的 `P_detect`；
  端点在一个扇形内铺开，每个栅格的占据权重直接取
  `P_detect(d, 该栅格相对本射线的偏角)`。角度越偏、模型概率越低，证据越弱。
- **无回波**：只有在模型认为「这个方向本来应该收到回波」时才标记 free
  （权重同样乘 `P_detect`）。模型概率接近 0 的旁瓣方向，沉默不提供信息。
- 所有证据累加到 log-odds，输出概率 `p = 1 − 1/(1+e^{logodds})`。

输出：

- `.pgm`：0=占据，205=未知，254=空闲；可直接给常见栅格地图工具。
- `.csv`：`x_mm,y_mm,p_occupied,logodds`。

坐标约定：长度 mm，yaw 弧度，方位角相对车头、左正（与 `envs/`、`map_nav/` 一致）。

## 9. 如何接回现有代码

现有假设的位置：

- `map_nav/host/Navigator.java` 的 `Math.toRadians(7.5)`（约 115、152、189–190 行）
- `map_nav/host/NavMap.java` 的 `half=Math.toRadians(7.5)`（约 151 行）
- `envs/robot_sim/config.py` 的 `beam_width_deg: 15.0` 与
  `envs/robot_sim/sensors.py` 的全局 `dropout_probability`

两种替换方式：

1. **最小改动（单一半角）**：把 7.5° 换成
   `DetectionModel.effective_half_angle_deg(d, 0.5)` 的实测值。
   每个距离一个值，按当前扫描距离选最近的。这是保守近似，仍假设扇形内均匀。
2. **完整改动（推荐）**：不再用「一个半角 + 均匀丢测」，
   直接用 `FanGrid.update_scan(pose, scan, model)` 累积角度加权证据。
   这样旁瓣弱、远距离窄、中心可靠的实测特性都进入地图，而不是被一个 15° 常数抹平。

Python 侧直接：

```python
from beam_model import DetectionModel
from fan_grid import FanGrid, FanGridConfig

model = DetectionModel.load_json("data/beam_model.json")
grid = FanGrid(FanGridConfig(cell_mm=50, nx=80, ny=50))
grid.update_scan((1000, 1000, 0.0), [(0, 1200, True), (20, 1200, False)], model)
```

## 10. 无硬件先跑通

```bash
python examples/make_demo_data.py
python tools/fit_beam.py data/demo_d020.csv data/demo_d050.csv data/demo_d100.csv \
    data/demo_d150.csv data/demo_d200.csv --out-dir data --prefix demo_model --plot
python tools/build_fan_grid.py --model data/demo_model.json --demo \
    --pose 500,1250,0 --out-prefix data/demo_fan
```

合成数据只用于验证工具链，形状是「看起来像 HC-SR04」的高斯瓣，
**不是实验结果**。真实结论必须用 `collect.py` 采到的数据。

## 11. 测试

```bash
python -m unittest discover -s tests -v
# 或 make test
```

覆盖：固件行解析、距离容差、概率统计、双线性插值、模型存取、
扇形加权（中心 > 偏轴、无回波 free、旁瓣沉默）、PGM 导出。

## 12. 误差与限制

- **单次 60 ms 不是万能**：HC-SR04 的余响、附近强反射体和多径仍会造成偶发错误距离，
  所以统计的是「有效且距离正确」，不是「有回波」。
- **波束不是平面扇形**：真实声束是三维的，目标高度、倾角、材料都影响回波；
  本实验只给某一高度、某一目标板下的平面近似。
- **θ 是指令角**：未做机械角度标定前，不要把横轴当成绝对物理角。
- **探头不在转轴上**：舵机转动会让探头走一小段圆弧，真实距离随角度有毫米级到厘米级变化，
  这部分会混进对应距离档。安装时让 HC-SR04 尽量靠近舵机转轴，并在报告中说明。
- **舵机回差/温漂**：会进入同一角度的重复性误差，建议固定单向扫描、记录室温。
- **距离插值**：模型对 20–200 cm 之间插值，超出按端点钳位；
  超过 200 cm 的远场结论需要补测，不能外推。
- **未做电气/声学计量**：没有示波器测脉宽、没有声级计，脉宽映射和声速都是标称值。
