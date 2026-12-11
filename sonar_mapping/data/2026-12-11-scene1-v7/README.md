# 场景一 · 直墙与墙角 · V7 首轮实车采集

2026 年 12 月 11 日，同一场景按 A、B、C 顺序试跑。三个地面停车点分别距 S 点 30、60、90 cm。每段定距前进指令为 29 cm，给滑行预留约 1 cm，PWM 上限为 60%。三种方法使用 RBC 的 V7 手机端。采集时车上使用回线及提前停车固件，后续加入的停车里程过滤只做了离线回放。

| 方法 | 本趟结果 | 记录入口 |
|---|---|---|
| A · 固定停车 | 三段完成，累计码盘轮程 30.2、61.0、91.2 cm，共 4 个关键帧。现场确认与统计一致，未另外报告尺量值。 | [停车记录](scene1-A-pilot01/measurement-summary.csv) · [地图](scene1-A-pilot01/map.png) |
| B · 原地转向补扫 | 三个点各安排 +15°、−30°、+15°。P2 最后一次回正触发故障码 3，实测转角为 +14°（车端航向）。P3 的三次转向在独立会话补采。 | [完整动作表](scene1-B-pilot01/all-actions.csv) · [补采与重建说明](scene1-B-pilot01/coverage.json) |
| C · 自主移动补扫 | P1、P2 均因转向空间不足而中止，人工接回。P3 自主返回，App 报告与起点相差 0.6 cm、3°；现场目测车头向右偏约 20°，其余正常，未量取位置误差。 | [三站结果和现场观察](scene1-C-pilot01/run.json) · [P3 地图](scene1-C-pilot01/P3-map.png) |

B 的原始会话和 P3 补采分别保存在 [B 趟目录](scene1-B-pilot01) 和 [P3 补采目录](scene1-B-pilot01/P3-supplement)。原始会话的 run.json 记录当时的中止状态；整套覆盖情况见 coverage.json。离线重建使用“补采前后车身在同一 P3 位置、同一朝向”的假设。停车期间右轮出现误计数，里程与回放结果见[停车诊断](scene1-B-pilot01/parked-odometry-replay.json)。

C 的 P1 结束后手机 App 切到后台，建图会话中断。[P1 数据](scene1-C-pilot01)和 [P2、P3 续采数据](scene1-C-pilot01/continuation)分别保留了原始日志、轨迹及地图。run.json 中的各点耗时只统计各自的自主任务。跨会话等待和人工接回也保留在日志中，比较整趟耗时时须单独处理。

[原始采集方案和方法定义](https://github.com/r-b-cheng/embeded_cars/blob/d74342f/sonar_mapping/java/REAL_CAR_NO_EXTRA_HARDWARE.md)
