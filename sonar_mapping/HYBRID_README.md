# 手动 + 局部自主超声建图（P5–P7 实验版）

基于主分支 f051c15 与 P0–P4 / P5.1 Java 移植的双父合并 43c00e2。
保留原有语音、手动、导航、探索、旧建图入口及主分支 5 cm 近障保护。
新入口「混合图」为独立实验会话。手机计算，MCU 使用现有 K 协议。
Mode C 直接使用 MCU 已融合的 x/y/航向，复用 Mapping.Grid 的概率扇形模型，
不重复融合原始 gyro，不使用估计回位作为真实闭环约束。

## 获取、编译与安装

```sh
# JDK17+、Android SDK platform 35 / build-tools 35.0.0、可访问 ARCore 依赖
bash patrol/android/build.sh
```

本地 main 中的 [当前遥控安装包](../patrol/dist/patrol-debug.apk) 同时包含「混合图」、原遥控和红金彩蛋入口。以上构建命令会在同一路径生成同包名 APK。使用原签名覆盖安装可保留现有数据。开发分支的 CI 另有独立包名的 patrol-hybrid-debug 测试包。
不需要为本功能重新烧录已有匹配 K 协议和融合里程计固件。

## 使用

1. 连接小车，确认 IMU 就绪、坐标起点、自动扫描及超声开启。使用平整地面，保持目视监护。
2. 点「混合图」→「开始新的人工建图会话」。会话使用当前 MCU 坐标，8 m × 8 m / 5 cm 格，
   原有 20 cm 地图仍用于原功能。新会话不会载入原 20 cm 地图。
3. 正常使用原 App 按键人工驾驶，按需转向并停车约 4 秒，采集各方向有效回波。
4. 在需要补扫的地方停稳，点「混合图」→「在当前位置自主补图并返回」。
   确认初始 40 cm 净空，活动中心半径 50 cm、120 秒总预算、最多 5 个观测位置（含起点）。
   默认使用原 App PWM（限制在 K 近障模式的 60% 内）。任务起点不重置会话地图。
   超时/无效回波只跳过该观测；任务继续扫描或选点。返回不保证真实绝对位置。
5. 自主模式完成后继续人工移动并重复步骤 4。可点「查看共享概率地图」查看当前快照。
   旧「建图」「自主探索」功能保持独立，不会将其观测误写入混合图。
6. 「停止自主任务（保留地图）」或原停车按钮可以退出。发生实际障碍、SW1、车端故障或
   返程无法规划时，不强行继续运动。局部结果保留，必要时人工取回。
7. 「结束会话并导出 CSV」保存 25,600 行格子中心坐标、概率、seen 和占据状态。
   100 占据、0 空闲、-1 未知。原「导出日志」可保留原始遥测。
   当前会话在内存中，断开、切后台、坐标归零会结束采集；退出进程前请导出。

## 手动建图途中的朝向校正

0.44 起，混合建图采用主地图纠正后的码盘/IMU 位姿。使用以前确认的有限墙段自动校正时，必须有分开的车位、足够的观测跨度和一致的墙线方向。运动过程中回波冲突、轮子打滑或换向时会跳过不可靠观测。遥测中可查看本次地图的各类航向校正计数。

车头偏移时，停稳后在「混合图 → 校正车头方向 / 车位」确认真实朝向。与建图起点同向为 0°（左正右负）；X、Y 同时留空则保留当前位置。此前的关键帧保留在原位。正在自主补图或执行路线时须先结束运动，再进行人工校正。

## 起点靠墙校准

1. 在一段直墙旁停稳，车头与墙平行。点「混合图 → 起点靠墙校准」，选左墙或右墙。用尺量探头中心到墙面的**垂直距离**，输入厘米，再点「记录本点」。这会开始新会话；已有地图需要保留时请先导出。
2. 等 App 确认已记录。沿同一面墙向前至少 20 cm，停稳并把车头摆回与墙平行的方向。重新尺量本点垂距，在「混合图 → 记录靠墙参考点」输入。再向前至少 20 cm，重复一次。各点可有不同垂距。若读数不稳或与其他点不一致，App 会要求重录当前点。
3. 完成三点后，App 显示该侧有效声束角和最大拟合误差，按校正后的位姿重绘三个测点，再继续普通人工建图或自主补图。拟合误差反映三点的一致性；若要实测精度，可在第四个独立位置用尺复核。
4. 左右角度分开保存在本机，后续混合建图会话自动使用。位置和航向参照只属于当前会话；沿墙方向的距离仍由里程计估计。更换探头安装位置后重新标定。板端在停车、码盘无新增脉冲且陀螺残差持续很小的情况下抑制静止航向漂移。

## 验证

```sh
mkdir -p sonar_mapping/hybrid-build
javac --release 8 -encoding UTF-8 -d sonar_mapping/hybrid-build \
 sonar_mapping/java/Mapping.java sonar_mapping/java/MappingTest.java \
 patrol/android/src/org/embeddedcars/patrol/Frame.java \
 patrol/android/src/org/embeddedcars/patrol/WallCalibration.java patrol/android/src/org/embeddedcars/patrol/HybridSonar.java patrol/tests/HybridSonarTest.java patrol/tests/HybridAblation.java
java -ea -cp sonar_mapping/hybrid-build org.embeddedcars.sonarmapping.MappingTest
java -ea -cp sonar_mapping/hybrid-build org.embeddedcars.patrol.HybridSonarTest sonar_mapping/hybrid-build/results
java -ea -cp sonar_mapping/hybrid-build org.embeddedcars.patrol.HybridAblation sonar_mapping/hybrid-build/results/ablation.csv
python sonar_mapping/java/hybrid_ablation_summary.py sonar_mapping/hybrid-build/results/ablation.csv
python -m pip install numpy shapely matplotlib reportlab
# Linux: install the embedded Chinese PDF font
sudo apt-get install -y fonts-wqy-zenhei
python sonar_mapping/java/hybrid_protocol.py
python sonar_mapping/java/hybrid_report.py sonar_mapping/hybrid-build/results sonar_mapping/hybrid-build/protocol_scenes.json --variant 6 --commit "$(git rev-parse HEAD)"
```

默认 V6：V1 的未绕回航向返程 + 15 mm 位置目标，恢复朝向后复核位移。51 个 Java 闭环试验：五场景 × 独立种子 300–304 × 两噪声档 + 无回波专项；手动前缀相同，另有等有效关键帧数量的原地扫描对照。
实际控制器接合成遥测，输出概率地图、轨迹和指标。另用实际 C 控制/协议与独立几何模型测试。
这些测试不同于真实声学、Android 运行时或外部测量的真实回位。先在监督下测试。

报告目录：[算法实验报告](reports/hybrid_algorithm_report.pdf) · [操作说明](reports/hybrid_operation_guide.pdf)。开发种子 200–202（7 策略 × 30 任务）；最终独立种子 300–304。报告中 3 cm/3° 使用模拟真值评价，非实车保证。

## 实验数据与构建记录

- [独立实验逐次指标](reports/hybrid_metrics.csv)
- [V0–V6 开发对照汇总](reports/hybrid_ablation_summary.csv)
- [最终验证 CI（host 与 Android 均通过）](https://github.com/r-b-cheng/embeded_cars/actions/runs/48085467127)，包含原始栅格、完整消融结果、协议联动数据和独立测试 APK。

独立种子 50 次有回波任务均达到仿真真值 30 mm / 3° 阈值；全无回波专项 90 s 结束，新增有效关键帧 0。生产 C 协议联动 4/5 达到真值阈值，room 场景 31.3 mm，仍需实车验收。模型角度误差为系统性比例误差假设，不能据此保证真车零角度误差。
