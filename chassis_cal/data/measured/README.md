# 底盘旋转实测数据（2026-12-07）

## 文件

| 文件 | 说明 |
|---|---|
| `flash_log.bin` | 从板载 Flash 0x30000 读出的原始日志（63.5 KiB，650 条记录） |
| `turn.csv` | `parse_flash_log.py` 转出的逐样本 CSV（陀螺/航向/轮程/目标/相位） |
| `summary.csv` | `analyze_turn.py` 的逐次转向指标 |
| `errors.png` | 每次转向的陀螺/编码器/heading 误差 |
| `icr.png` | 编码器运动学 ICR 估计（仅作参考，见下方限制） |

## 测试

- 车：EK-TM4C123GXL + L298N + 两轮差速 + GY-521 + 20 脉冲/圈单通道编码器。
- 固件：`chassis_cal/firmware/test_main.c`，SW1 启动，70% PWM，
  姿态/轮程写入 Flash（0x30000 起）。
- 序列：`+45, -45, +90, -90, +180, -180, +180, +180`
  （最后两个 +180 合起来是 360°）。
- 结果：8/8 个转向完成、无 fault；最后融合航向 **360.2°**。
- 采样：控制环 10 ms，日志约 50 Hz；`parse_flash_log.py` 得到 650 条记录。

## 关键结果

- 陀螺积分角误差：**RMSE 0.41°**，最大 **0.75°**（180° 段）。
- 车端 heading 误差：**RMSE 0.50°**，最大 1°（整数度量化）。
- 360°（最后两段 +180 相加）：陀螺 **359.96°**（−0.04°），
  heading **359°**（−1°），最终融合航向 360.2°。
- 编码器角度：45°/90° 只有约 1 个脉冲差（10.4 mm/脉冲），
  且左右轮标签疑似接反，编码器角度误差达几十到两百度，**不可用**。
- 运动学 ICR：±600…±1280 mm，量级明显不合理，**不可信**。

## 重要限制（报告已写明）

1. 陀螺同时参与控制，原始陀螺积分不是独立真值；没有外部角度基准。
2. 20 脉冲/圈编码器对 45°/90° 的量化太粗，且左右标签疑似反；
   旋转中心偏移和编码器 yaw 不能由这套硬件可靠估计。
3. 日志没有记录车体 x/y，360° 的累积位置误差未测；只报告航向。
4. 单次实验；电池、地面、轮胎和万向轮状态都会影响结果，建议重复 5–10 次。

## 复现

```bash
# 从 CCS 读 Flash（0x30000, 0x3E00 words = 63.5 KiB）
# session.memory.saveBinary(0x30000n, 0x3E00, "flash_log.bin")

python tools/parse_flash_log.py data/measured/flash_log.bin data/measured/turn.csv
python tools/analyze_turn.py data/measured/turn.csv --out-dir data/measured
```
