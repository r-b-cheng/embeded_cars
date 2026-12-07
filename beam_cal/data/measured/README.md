# 实测数据（2026-12-07）

台架：EK-TM4C123GXL + SG90（PC7）+ HC-SR04（TRIG=PA2，ECHO=PB2），
板载 DEBUG USB 虚拟串口 **COM11**，固件 `beam_cal_bare`（16 MHz PIOSC）。
扫描参数：−45…+45°、步长 2°、每角 20 次、间隔 70 ms。
注意该序列是 −45,−43,…,−1,+1,…,+45，**不包含 0°**。

## 文件

| 文件 | 说明 |
|---|---|
| `no_echo_before_power.log` | 外部 5 V 开关未打开时的完整扫描：920 样本，0 有效 |
| `scene_sweep.log` | 打开 5 V 后的真实场景扫描：920 样本，911 有效 |
| `box45_sweep.log` | 在 +45° 放置盒子后的扫描：920 样本，671 有效 |
| `real66.csv` | `scene_sweep.log` 转成的 CSV，距离门限标签 66.3 cm |
| `real66_model.json` | 66.3 cm 门限下的 P_detect 查表模型（被场景杂物污染） |
| `real66_model_table.csv` / `_pivot.csv` / `_gaussian.csv` | 上述模型的统计表 |
| `real66_model.png` | 上述模型的热图/角度响应 |
| `real_scan.csv` | 场景扫描的每角中位距离与 hit 标记 |
| `real_scan_model.json` | 场景扫描的单距离角度有效率模型（距离标签 66.3 cm） |
| `real_fan.pgm` / `.csv` / `.png` | 场景扇形概率栅格及可视化 |
| `box_scan.csv` | 盒子扫描的每角中位距离与 hit 标记 |
| `box_model.json` | 盒子扫描的单距离角度有效率模型 |
| `box_fan.pgm` / `.csv` / `.png` | 盒子场景扇形概率栅格及可视化 |

## 关键读数

- 场景扫描中心 ±1° 距离约 **661–682 mm**；其他角度看到约 59–238 mm、
  690–718 mm、1356–1364 mm 的物体，说明是杂物场景。
- 盒子扫描 +45° 中位距离约 **712 mm**；栅格在机器人前方约
  `(1500, 1500) mm` 处出现占据块。
- 栅格统一位姿 `(1000, 1000, 0)` mm，50 mm 栅格，2500×2000 mm，
  最大量程 2000 mm；场景用 `min-valid=10`，盒子用 `min-valid=5`。

## 重要限制

1. **这不是干净的波束标定**。`real66_model` 的距离门限会被场景中不同距离的
   物体污染（±45° 打到别的东西），只能说明流程跑通。
2. `real_scan_model` / `box_model` 的角度权重是**各角度实测有效回波率**
   （大多 20/20），所以扇形的角度衰减接近均匀；真正 `P_detect(d,θ)` 需要
   固定平整目标、清空两侧，并按 20/50/100/150/200 cm 分别扫描。
3. 当前扫描缺 0°；下一版固件会在中心补一个采样点。
4. 盒子扫描有效数从 911 降到 671，说明盒子改变/遮挡了部分方向，属预期。

## 复现

```bash
# 用日志重新生成扫描与角度权重模型
python tools/sweep_to_scan.py --input data/measured/scene_sweep.log \
    --model-distance-cm 66.3 --scan-out data/scene_scan.csv \
    --model-out data/scene_model.json --min-valid 10

# 重新生成栅格
python tools/build_fan_grid.py --model data/scene_model.json \
    --scan data/scene_scan.csv --pose 1000,1000,0 \
    --width-mm 2500 --height-mm 2000 --max-range-mm 2000 \
    --out-prefix data/scene_fan --plot

# 距离门限模型（探索用）
python tools/collect.py --input data/measured/scene_sweep.log \
    --distance-cm 66.3 --out data/scene66.csv
python tools/fit_beam.py data/scene66.csv --out-dir data \
    --prefix scene66_model --plot
```
