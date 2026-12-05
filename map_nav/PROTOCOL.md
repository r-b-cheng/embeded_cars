# Map Nav N 协议 v1

传输沿用 `patrol/firmware/radio.c` 的 ESP-AT/TCP 收发与重连。N 协议仅与 Map Nav App 配套，旧 W/V/v1 遥测不兼容。单控制连接，ASCII、单空格、LF 行尾；请求长度最多 38 字符（不含 LF），响应缓冲 896 字节。一次请求等待同序号响应后再发送下一条。

## 请求与幂等任务

| 请求 | 语义 |
|---|---|
| `0 N S` | 取消运动、停车并读取遥测；新连接第一条必须停车握手 |
| `1 N Q 1` | 任务 1：确认停稳后扫描七个方位 |
| `2 N A 2 -90000` | 任务 2：向右转 90°；单位**毫度**，允许 ±1…180000 |
| `3 N D 3 300` | 任务 3：沿任务初始航向前进 300 mm；允许 10…1000 mm |

请求序号 0…65535 循环；任务号 1…65535，顺序前进并按 16 位环绕比较。续约时动作、任务号和目标必须一致，只增加请求序号；同一任务在 DONE 后保持完成，不重启。活动任务不能被另一个移动任务覆盖。`S` 会取消当前动作，随后重启或重新扫描必须使用**新任务号**。

650 ms 没有有效续约时车端停车。应用约每 100 ms（加计算/通信时间）发送一次。握手/遥测/扫描期间仍保持连接；较慢规划只在停车状态进行。无效请求经传输层撤销运动，不应按正常应答继续导航。CRC 不叠加在 TCP 文本帧上；必须校验长度、数值范围、响应序号、板上时间和任务号。

## 响应

共 **50 个以空格分隔的字段**，下表索引从 0 开始；最后一个字段后接 LF。所有字段为整数，0 为字符 `N`。

| 索引 | 字段 | 单位/范围 |
|---|---|---|
| 0…5 | N、seq、state、fault、now_ms、task_id | 板端毫秒为 uint32；任务号为 uint16 |
| 6…8 | odom_x、odom_y、odom_yaw | mm、mm、毫度；里程计系 x 初始向前，y 向左 |
| 9…12 | left_ticks、right_ticks、imu_ready、imu_stamp | 无符号累计计数、0/1、最近完整 IMU 帧毫秒 |
| 13…15 | pwm_left、pwm_right、center_travel | 有符号百分比、有符号累计 mm |
| 16…21 | scan_id、scan_complete、scan_stamp、scan_x、scan_y、scan_yaw | 批次编号、0/1、扫描开始毫秒、扫描的里程计位姿 |
| 22…25 | front_mm、front_stamp、servo_target、max_tick_ms | 最近有效前距或 -1、时间戳、毫度、最大状态机间隔 |
| 26…28 | speed_left、speed_right、yaw_rate | 无符号轮速幅值 mm/s、角速度毫度/s |
| 29…32 | front_misses、sensor_x、body_radius、max_loop_us | 连续失败计数、探头前向偏移 mm、车体外接圆半径 mm、固件实测最长主循环 µs |
| 33…39 | scan_range[7] | 各方向距离 mm；-1 为无有效回波 |
| 40…46 | scan_quality[7] | 各方向三次尝试中的有效次数 0…3 |
| 47…49 | flash_event_id、flash_event_code、flash_log_failed | 复用原关键事件日志；末项 0/1 |

七个扫描方向按 `−35000, −23000, −12000, 0, 12000, 23000, 35000` 毫度排列。协议中角度为标定后的目标角度，SG90 没有独立的舵轴角度反馈。`scan_complete=1` 且 `scan_id` 等于当前 Q 任务时才使用整个批次；单个方向需要 `quality>=2` 才参与当前定位算法。地图匹配不得重复消费同一批次。

前向测量失败时保留最近有效值与其原时间戳；读取者必须检查年龄，不能把旧值当新观测。时间差使用 `(uint32_t)(now - then)`，不要按普通有符号大小比较跨回绕时间。板上复位或会话重建后需要重新确认初始位姿。

## 状态和故障

状态：`0 IDLE`、`1 PREPARE`、`2 DRIVE`、`3 TURN`、`4 SETTLE`、`5 SCAN`、`6 DONE`、`7 WAIT_RANGE`、`8 BLOCKED`、`9 FAULT`。

故障：`0 OK`、`1 IMU_STALE`、`2 LEFT_STALL`、`3 RIGHT_STALL`、`4 TASK_TIMEOUT`、`5 BAD_COMMAND`、`6 OUTPUT_FAULT`、`7 LINK_LOST`、`8 ESTOP`、`9 RANGE_STALE`、`10 UNEXPECTED_MOTION`、`11 SCHEDULER_FAULT`、`12 NOT_STILL`。

App 对 1/9/12 采用停车、限时等待、重新扫描和新任务号恢复，最多三次；其他故障要求人工确认。输出故障被锁定至复位。SW1 按住期间不允许 S 清除急停。控制状态机任何阶段的安全停车优先于 PI 输出。
