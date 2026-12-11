# 手动 + 局部自主超声建图（V8 实验版）

基于主分支 f051c15 与 P0–P4 / P5.1 Java 移植的双父合并 43c00e2。
保留原有语音、手动、导航、探索、旧建图入口及主分支 5 cm 近障保护。
支持手动近障提示的车端在按键遥控时只提示，自动任务保留近障停车。「混合图」为独立实验会话。手机计算，MCU 使用现有 K 协议。
Mode C 直接使用 MCU 已融合的 x/y/航向，复用 Mapping.Grid 的概率扇形模型，
不重复融合原始 gyro，不使用估计回位作为真实闭环约束。

## 获取、编译与安装

```sh
# JDK17+、Android SDK platform 35 / build-tools 35.0.0、可访问 ARCore 依赖
bash patrol/android/build.sh
```

此分支的 [0.63-compress 安装包](../patrol/dist/patrol-debug.apk) 同时包含「混合图」、原遥控和红金彩蛋入口。以上构建命令会在同一路径生成同包名 APK。使用原签名覆盖安装可保留现有数据。开发分支的 CI 另有独立包名的 patrol-hybrid-debug 测试包。
不需要为本功能重新烧录已有匹配 K 协议和融合里程计固件。

## 使用

主屏巡逻图默认每格 10 cm，格距可直接在「地图 → 巡逻图格子大小」中调整，改判条件和权重可在「地图 → 建图设置」中调整。连接并停稳后，点「地图 → 开始新测区 → 开始」创建空白巡逻图。以下步骤用于独立的混合图实验。

1. 连接小车，确认 IMU 就绪、车身停稳、自动扫描及超声开启。使用平整地面，保持目视监护。
2. 点「混合图」→「开始新的人工建图会话」→「开始」。旧巡逻图处于「待确认巡逻图起点」时也可创建。会话以当前车位为原点、车头朝向为正 X、左侧为正 Y，8 m × 8 m / 5 cm 格，
   原有 10 cm 地图仍用于原功能。新会话不会载入原 10 cm 地图。
3. 正常使用原 App 按键人工驾驶，按需转向并停车约 4 秒，采集各方向有效回波。在试验版固件上，连续完成的手动定距前进沿用第一段直线，通过估计横向偏差修正目标航向。转向、倒车、中途取消、断连或开始新会话后重新建立直线。
4. 在需要补扫的地方停稳，点「混合图」→「在当前位置自主补图并返回」。
   确认初始 40 cm 净空，活动中心半径 50 cm、120 秒总预算、在时间预算内连续选择可达观测位置。
   默认使用原 App PWM（限制在 K 近障模式的 60% 内）。任务起点不重置会话地图。
   超时/无效回波只跳过该观测；任务继续扫描或选点。返回不保证真实绝对位置。
5. 自主模式完成后继续人工移动并重复步骤 4。可点「查看共享概率地图」查看每秒刷新的会话地图。
   旧「建图」「自主探索」功能保持独立，不会将其观测误写入混合图。
6. 「停止自主任务（保留地图）」或原停车按钮可以退出。发生实际障碍、SW1、车端故障或
   返程无法规划时，不强行继续运动。局部结果保留，必要时人工取回。
7. 「结束会话并导出 CSV」保存 25,600 行格子中心坐标、概率、seen 和占据状态。
   100 占据、0 空闲、-1 未知。原「导出日志」可保留原始遥测。
   当前会话在内存中，断开、切后台、坐标归零会结束采集；退出进程前请导出。

## 手动建图途中的朝向校正

0.44 起，混合建图采用主地图纠正后的码盘/IMU 位姿。使用以前确认的有限墙段自动校正时，必须有分开的车位、足够的观测跨度和一致的墙线方向。运动过程中回波冲突、轮子打滑或换向时会跳过不可靠观测。遥测中可查看本次地图的各类航向校正计数。

车头偏移时，停稳后在「混合图 → 校正车头方向 / 车位」确认真实朝向。与建图起点同向为 0°（左正右负）；X、Y 同时留空则保留当前位置。此前的关键帧保留在原位。正在自主补图或执行路线时须先结束运动，再进行人工校正。
### V8 地图更新与选点

5 cm 活动地图按格累计占据和空闲证据。相同方向的证据需要传感器所在车位相距至少 12 cm 才能再次加权。已建立的墙或空闲区遇到反向证据时，先暂存第一个观测位置，再用不同位置复核。新鲜位姿经过的位置会清空车体中心半径 7 cm 内的栅格。10 cm 巡逻图可在同一车位用连续稳定回波复核 25 cm 内的障碍与空闲，并把估计车体中心格标为可通行。会话内比较位置应在同一坐标系中；手提搬车时码盘无法记录实际位移。

「自主探索」按已知可达路径选择接壤未知格或弱回波的边界。V8 局部补图同时对可见未知格和待核实障碍评分，从新车位选择观测朝向；超声束到达占据格即结束。起点净空区以外的路径中心必须已有空闲证据，沿途检查车身与已知障碍的距离。按键、持续前进和定距/定角手动操作使用板端支持的近障提示模式；自动任务继续使用 5 cm 停车模式。

### 场景一实车日志回放

将 [场景一的 A、B、C 和两段补采](data/2026-12-11-scene1-v7/) 分别作为独立会话，以日志中的手机时间及原始遥测驱动观测更新。V8 在估计车体中心进入新格时检查了 98 次（含各段起点），98 次均为空闲。按关键帧追踪每格上一次明确分类，忽略中间的未知状态；距当前车位格中心超过 10 cm 的格子由占据翻为空闲或反向翻转，现场 V7 版本合计 8 次，V8 合计 0 次。V7 使用板端坐标方向，V8 使用会话起点方向。用相同会话坐标重放旧证据规则时有 9 次翻转。这些指标描述地图一致性，现场日志没有逐格障碍物真值。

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

```

历史 V6 结果：V1 的未绕回航向返程 + 15 mm 位置目标，恢复朝向后复核位移。51 个 Java 闭环试验：五场景 × 独立种子 300–304 × 两噪声档 + 无回波专项；手动前缀相同，另有等有效关键帧数量的原地扫描对照。
实际控制器接合成遥测，输出概率地图、轨迹和指标。另用实际 C 控制/协议与独立几何模型测试。
这些测试不同于真实声学、Android 运行时或外部测量的真实回位。先在监督下测试。

报告目录：[算法实验报告](reports/hybrid_algorithm_report.pdf) · [操作说明](reports/hybrid_operation_guide.pdf)。开发种子 200–202（7 策略 × 30 任务）；最终独立种子 300–304。报告中 3 cm/3° 使用模拟真值评价，非实车保证。

## 实验数据与构建记录

- [独立实验逐次指标](reports/hybrid_metrics.csv)
- [V0–V6 开发对照汇总](reports/hybrid_ablation_summary.csv)
- [最终验证 CI（host 与 Android 均通过）](https://github.com/r-b-cheng/embeded_cars/actions/runs/48085467127)，包含原始栅格、完整消融结果、协议联动数据和独立测试 APK。

独立种子 50 次有回波任务均达到仿真真值 30 mm / 3° 阈值；全无回波专项 90 s 结束，新增有效关键帧 0。生产 C 协议联动 4/5 达到真值阈值，room 场景 31.3 mm，仍需实车验收。模型角度误差为系统性比例误差假设，不能据此保证真车零角度误差。

在 0.63 的人工会话中，主屏「自主补图」及「混合图 → 在当前位置自主补图并返回」沿用当前概率图。短暂断线会停止自主任务；同一小车的运行时间连续时，重连后可以在原图上继续。若车端已重启或换车，原图仍可查看和导出，新任务须确认新图。
