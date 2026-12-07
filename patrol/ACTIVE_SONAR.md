# 手机端有界主动超声建图（实验版）

## 安装与开始

1. 打开本分支的 [Active Sonar Android Actions](https://github.com/r-b-cheng/embeded_cars/actions/workflows/active-sonar-android.yml)，选择成功的运行，在 Artifacts 下载 `patrol-active-sonar-debug`，解压并安装 `patrol-active-sonar-debug.apk`。已通过 Java 与 C 固件协议联动的成功构建：[39442ae](https://github.com/r-b-cheng/embeded_cars/actions/runs/47787406815)。
2. CI 测试包为独立 Android 应用 `org.embeddedcars.patrol.activesonar`，显示名「小车主动建图」。保留原巡逻 App 及其地图、日志；启动前关闭原 App，避免占用热点 TCP 7071。CI 每次生成独立 debug 签名，后续试验包若签名不同，只能卸载旧的**试验包**再安装（先导出其日志）；不要卸载原 App。
3. 使用原有热点和最新双轮 IMU 固件连接。支持 K/I 完整遥测。停车后在「外设」选自动扫描、开启超声，关闭「仅保留 5 cm 停车保护」；如提示待确认地图起点，先完成确认。等待 IMU 就绪和停车确认。无需更改本次建图 MCU 固件。
4. 在平整封闭地面测试。以两驱动轮轴中点标记起点和车头角度；确认车身中心周围半径 40 cm 的全高及地面无遮挡（包括后方），远离楼梯、宠物和人员。保持目视监护，随时可按车端 SW1 或 App「停车」。HC-SR04 存在盲区，程序不能保证真实安全。
5. 点击「建图」→「确认净空并开始」。此任务使用 55% PWM 上限、50 cm 估计中心活动半径、90 s 总预算（含返程）；采用原地逐方向扫描、候选点选择、短定距/定角动作和返程。任务不满足安全条件时会停止探索，故可能原地完成或异常停止在外部；不能强制自动返回。
6. 停稳后「建图」→「查看上次局部图」，也可通过「地图」→「局部超声地图」。5 cm/格，红色为占据、黄色为弱占据、白色为空闲证据、灰色为未知或证据不足，绿线为估计轨迹，蓝点为起点。显示有效扫描视角、采样位置数、估计返程误差、手机端每次栅格更新/选点的最大墙钟耗时。当前局部图独立保存，不融合至原 20 cm 全局图。坐标轴采用车端上电方向，原点为此次任务开始时的车身中心。
7. 导出 TSV 日志，保留局部图截图及尺量的实际位置/朝向误差。目标 ≤3 cm/3°，不是实车已验证的保证。

## 建议专项验收

- 第一轮先用空旷平整区域及有有效回波的远墙，核对任务启动、停止、回位、估计与尺量误差。
- 第二轮使用近远错位的两块硬质板：近板距离探头约 60 cm，边缘偏离初始中心轴 5–15 cm（根据实测波束调整）；远板约 140–150 cm。近板不挡住中心轴，但其边缘位于声束内。保持起点 40 cm 净空。标记两板实际位置，观察虚假中心占据是否减少、两墙能否分别辨识。
- 第三轮测试停止按钮和连接中断，确认不再发运动续约且车端停车保护正常。不要用突然放置障碍物或人员阻挡的方式验收。
- 若「原地建图结束」且无平移，说明选点或返程检查不满足；保留地图及日志，不能降低车端超声保护来强行移动。
- 若提示无有效回波、外设异常、返程通道不足或超时，立即确认停车并人工接管。当前没有车端后向感知，也没有外部绝对定位。

## 实现

- `android/src/org/embeddedcars/patrol/ActiveSonar.java`：8 m × 8 m、5 cm 栅格，宽波束占据、窄波束空闲证据，独立观测去重、Arc Carving 式两次空闲证据裁剪、遮挡感知信息收益代理、候选点和往返扫掠检查、状态机。角度范围和 60 mm 探头安装偏移是初始假设，需实测。
- `MainActivity.java`：手机端按钮、任务互锁、K/I 通信、保留超声保护、局部地图保存和显示。通信超时、后台、急停或操作切换中止任务；车端 650 ms 运动续约保护沿用现有固件。
- `Grid.java`：任务期间保持全局图位姿更新，不写单射线、不做旧墙端点匹配。完成后恢复常规逻辑。
- 安全规划使用 225 mm 扫掠半径、420 mm 候选中心半径、500 mm 估计中心停止上限，并要求往返通道均通过检查。400 mm 人工确认净空是独立运动先验，不直接写成地图的观测证据。未知区域不能作为一般的可通行证据。
- 实际 MCU 只提供已确认的三个扫描方向。初始用车身定角转动获得 6 个航向，随后最多两个追加观测位置；初次实车若回波/转向不足，应修改标定或扫描策略，而不是旁路超声保护。

## 可重复测试与局限

```sh
make -C patrol active-sonar-test
make -C patrol build/java/org/embeddedcars/patrol/NavigationTest.class
java -ea -cp patrol/build/java org.embeddedcars.patrol.NavigationTest
make -C patrol sim
javac --release 8 -encoding UTF-8 -cp patrol/build/java -d patrol/build/java patrol/tests/ActiveSonarProtocolTest.java
python3 patrol/tests/active_sonar_protocol.py
```

成功构建 0c752c0 的同观测对照：24 组（4 场景、15/30°、3 个随机种子），墙体匹配容差 100 mm、半径 2.5 m；单射线 F1 0.2903，扇形 0.4210，扇形+圆弧裁剪 0.4210。24 组都移动并在模型内返回，零模拟碰撞，实际最大平移约 100 mm。专项测试验证两次独立空闲证据可删除虚假圆弧点，同时保留真实候选；综合场景中没有证明裁剪额外提高 F1。运动模型没有真实地面打滑、安装误差、镜面反射或多径；宿主 JVM/CI APK 构建不能代替实际手机、真车测试。当前按用户要求将实验功能合入主分支，仍不得用于无人监管场景。

参考：
- Moravec, Elfes, [High Resolution Maps from Wide Angle Sonar](https://publications.ri.cmu.edu/high-resolution-maps-from-wide-angle-sonar), ICRA 1985.
- Silver et al., [Arc Carving: Obtaining Accurate, Low Latency Maps from Ultrasonic Range Sensors](https://publications.ri.cmu.edu/arc-carving-obtaining-accurate-low-latency-maps-from-ultrasonic-range-sensors), ICRA 2004.
- Yamauchi, *A Frontier-Based Approach for Autonomous Exploration*, CIRA 1997. 本实现仅使用可达候选和可见不确定格的近似信息收益，非完整互信息优化。

联动验收（39442ae）：K 协议 Java 控制器接现有 C 固件模拟器，3 个观测位置、12 个扫描视角，模拟真值返程 (1,-1) mm，最大活动半径 99.8 mm、碰撞 0；APK 编译和签名通过。真实手机与实车尚未验收。主分支已有的波束实测标定资料未自动改变本版声束参数。

## v0.2 融合定位分支

`fusion/README.md` 说明带符号转弯里程计、手机端协方差预测、原始声束墙面匹配及五场景验证。
该版本初始四向扫描（12个标称测距方向），转向70%/直行55%且不旁路超声；需要配套更新 MCU 固件。
原 v0.1 的性能数字及55%统一限速不适用于 v0.2。真实误差须以外部尺量/相机复核。
