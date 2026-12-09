# AGENTS.md

## 本机工具链位置（Windows）

- CCS 12.8.1 安装根目录：`D:\2026_2027Semastor\embeded\IDE\ccs`
  - CCS Scripting 运行器：`D:\2026_2027Semastor\embeded\IDE\ccs\scripting\run.bat`
  - CCS 安装包目录（含安装器，非安装根目录）：`D:\2026_2027Semastor\embeded\CCS12.8.1.00005_win64`
- TivaWare：`D:\2026_2027Semastor\embeded\TivaWare`
  - 构建 patrol 固件时用 `make -C patrol TIVAWARE=D:/2026_2027Semastor/embeded/TivaWare`
  - 该目录自带 `driverlib`；按需先编译 `driverlib/gcc/libdriver.a`（参考
    `.github/workflows/sonar-fusion-validation.yml` 的编译命令）。
- 本机未安装 LM Flash Programmer / UniFlash，烧录走 CCS Scripting。
- 其余工具：mingw64 的 make/gcc（`C:\mingw64\mingw64\bin`）、JDK 26。

## 烧录与断电流程（必须遵守）

- **任何烧录前**（CCS scripting、LM Flash Programmer、UniFlash 等），先停下来，
  提醒用户关闭外部电机/舵机/传感器电源（L298N 电机电池、SG90/HC-SR04、
  GY-521 与编码器供电），并**等待用户明确确认已断电**。
- 调试 USB 保持连接，用于烧录和串口；不要改用外部电源给 LaunchPad 供电。
- 烧录并校验完成后，明确提醒用户**重新打开外部电源**（或把 USB 接到
  电源线/充电宝），然后再按 SW1 或运行测试。
- **用户没有确认断电前，不要开始烧录。**
- 烧录后先确认串口启动信息（如 `#CHASSIS_TEST 1`），再让用户运行。
- 使用电池/充电宝做 360° 测试时，提前提醒用户 USB 线会绕线，必要时改用
  充电宝或分两次 180°。

## 固件改动规则（必须遵守）

- **不要擅自修改固件**：包括 `patrol/firmware/`、`wheel_drive/`、
  `library/`、`servo_sg90/` 等参与固件构建的 C/H/汇编/链接脚本，以及
  Makefile 构建配置和热点等构建参数。
- 任何固件改动前**必须先跟用户商量**，说明改什么、为什么改、影响面，
  得到用户明确同意后才动手。
- 烧录固件（包括重新构建后烧录）同样要先经用户同意，并遵守上面的
  断电流程。Java/手机端代码和测试脚本不受此条限制。
