# chassis_cal — 底盘原地旋转误差

在 `patrol` 固件 + ESP-01S WiFi 遥测上，自动执行 45/90/180/360° 原地转向，
记录原始 IMU、编码器和车端航向，计算：

- 角度误差：`measured - commanded`，分别用陀螺积分、编码器差分、车端 heading。
- 360° 累积航向/位置：车端 odometry 与陀螺/编码器的漂移。
- 旋转中心偏移：**编码器运动学估计**（不是地面真值）。

## 1. 连接

- 板上运行 `patrol/dist/patrol.bin`（默认 AP：`Patrol-Car`，密码 `SurveyCar01`）。
- ESP-01S 接好并上电；等热点出现。
- 电脑可以同时用两个网卡：
  - 主网卡保持联网；
  - USB 2.4 GHz 网卡连 `Patrol-Car`（本机为 `WLAN 7`）。
- 确认 `Test-NetConnection 192.168.4.1 -Port 7070` 为 `True`。

## 2. 运行

```bash
# 默认 45/-45/90/-90/180/-180，约 1 分钟；默认 --pwm 55
python tools/turn_test.py

# 只要 90°/180°
python tools/turn_test.py --angles 90,-90,180,-180

# 360°（会绕 USB 线；建议用充电宝或分两次 180°）
python tools/turn_test.py --angles 360,-360 --settle 2.0
```

`--pwm` 默认 55，脚本用 `U A <task> <angle> 55 0` 下发。不要用 `--pwm 0`：
那会走固件默认的 40%，低于 46% 起转死区，实测会卡住。

测试前把车放在**平整硬地**、四周至少 0.5 m 净空。脚本会先检查三向声呐：
前/左/右任一 < `--min-clearance-mm`（默认 400 mm）就拒绝启动。
`patrol` 固件在侧向 <200 mm 净空时会把原地转向判为 `BLOCKED`，这是正常保护。

数据写到 `data/turn_<时间>.csv`。然后分析：

```bash
python tools/analyze_turn.py data/turn_20261207_xxxx.csv
```

输出：
- 终端逐次与按角度汇总表；
- `summary.csv`；
- `errors.png`（陀螺/编码器/heading 误差）；
- `icr.png`（运动学 ICR 估计）。

## 3. 指标定义

- `gyro_angle`：静止段中位数作为零偏，`(gz - bias)/131` 积分（MPU6050 ±250°/s）。
- `encoder_angle`：`(s_R - s_L) / 135 mm`，由左右轮累计 mm 差分；轮距 135 mm。
- `heading_delta`：车端整数航向，左转为正。
- `err_* = measured - commanded`。
- `icr_kinematic = (b/2)(s_L+s_R)/(s_R-s_L)`：
  - 正号表示 ICR 在几何中心左侧（左转时）；
  - 假设无打滑、轮子在同一条轴上，**不是真实 ICR**；
  - 只反映左右轮半径/增益不一致和轮程差。

## 4. 重要限制

1. **陀螺也参与控制**：`patrol` 的 `A` 任务用同一颗 MPU6050 闭环，
   所以陀螺积分不是完全独立的真值；编码器角度是另一路交叉检查。
2. **没有地面真值**：真实旋转中心偏移、真实位置误差需要纸笔、相机或外部标记。
   当前只给编码器运动学估计，报告里必须写明。
3. **遥测速率有限**：`W` 遥测约 10–20 Hz，`imu_stamp` 去重后积分；
   转动越快，积分误差越大。建议用默认 50–55% 转向速度，不要追求高速。
4. **360° 绕线**：车端 USB 供电时 360° 会把线绕一圈；用充电宝或分两次 180°。
5. **电池与地面**：电量、地面摩擦、灰尘、万向轮阻力都会进入结果；每次测试前记录电压。

## 5. 数据字段

`turn_test.py` 每行是一次 `W` 遥测，关键列：

```text
phase,turn_id,cmd_angle,state,heading,sonar_front_mm,sonar_left_mm,sonar_right_mm,
ax,ay,az,gx,gy,gz,left_pulses,right_pulses,wheel_left_mm,wheel_right_mm,
pwm_left,pwm_right,command,target,imu_stamp,fault
```

`phase` 为 `handshake / pre_settle / turn / post_settle`；`pre_settle` 和
`post_settle` 用来估陀螺零偏。`turn_id` 是固件任务号。

## 6. 当前状态

- 2026-12-07：`patrol.bin` 已烧录，`Patrol-Car` 热点和 TCP 7070 已验证；
  `1 W S` 握手返回 64 字段，`imu_ready=1`。
- 10° 试转时声呐左向 222 mm，固件判 `BLOCKED`（state=2，PWM=0），
  15 s 后 `fault=4`；需要把车移到更空旷的位置再测。
- 当前 Flash 备份：`C:\Users\Renbc\AppData\Local\Temp\opencode\tm4c_beamcal_backup.bin`
  （烧 patrol 前的 64 KiB；需要恢复 beam_cal 时使用）。

## 7. 独立按钮固件（2026-12-07 实测）

不依赖 WiFi/主机：`firmware/test_main.c` 在板上独立运行，**SW1 启动**，
按 `+45,-45,+90,-90,+180,-180,+180,+180`（最后两段 = 360°）自动转向，
70% PWM，把原始陀螺、融合航向、左右轮程、目标和相位写入 Flash
（0x30000 起 16 字节/条）。跑完后用调试器读 Flash：

```text
session.memory.saveBinary(0x30000n, 0x3E00, "flash_log.bin")   # 0x3E00 words = 63.5 KiB
```

然后：

```bash
python tools/parse_flash_log.py data/measured/flash_log.bin data/measured/turn.csv
python tools/analyze_turn.py data/measured/turn.csv --out-dir data/measured
```

本次结果（650 条记录，8/8 完成，最终融合航向 360.2°）：

- 陀螺角误差 RMSE **0.41°**，最大 0.75°；heading 误差 RMSE **0.50°**，最大 1°。
- 360°（最后两段 180° 相加）：陀螺 **359.96°**，heading **359°**。
- 编码器只有 20 脉冲/圈（10.4 mm/脉冲），45°/90° 只有约 1 个脉冲差，
  且左右标签疑似接反：编码器角度和运动学 ICR **不可信**。
- 70% PWM 下右轮完成全部动作；早前 55% 时右轮在约 38° 后停转。

完整报告见 [`reports/2026-12-07_rotation_test.md`](reports/2026-12-07_rotation_test.md)，
数据说明见 [`data/measured/README.md`](data/measured/README.md)。

本次还修复了两个影响数据的固件问题：

- `Board_Init()` 未使能 GPIOF，独立固件访问 LED/SW1 时总线错误；
  已在 `led_init()` 中使能 GPIOF 并配置 PF4 上拉。
- TivaWare 镜像 `SysCtlClockGet()` 返回 66.67 MHz（实际 80 MHz），
  导致 UART0 实际 138240 波特、SysTick 快 1.2 倍；`wheel_drive/board_tm4c123g.c`
  的 UART0/SysTick/延时已改用固定 `SYS_CLK_HZ = 80 MHz`。
