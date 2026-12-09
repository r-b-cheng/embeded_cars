---
name: tm4c-flash
description: TM4C123 patrol car firmware flashing (烧录/刷机/flash/burn) on Windows via TI CCS Scripting. Use when the user asks to flash the patrol car MCU, program firmware, burn a .bin, or update the board; also when a flashed board misbehaves and needs re-flashing or rollback.
---

# TM4C123 Patrol 固件烧录（CCS Scripting）

在 Windows 上用 CCS Scripting 烧录巡逻小车 TM4C123GH6PM 固件。本机没有
LM Flash Programmer / UniFlash，所有烧录走 `patrol/tools/flash_patrol.js`。

## 0. 烧录前强制确认（AGENTS.md 硬性要求）

1. **先停下来**，提醒用户关闭外部供电：L298N 电机电池、SG90/HC-SR04、
   GY-521 与编码器供电。调试 USB 保持连接。
2. **等待用户明确确认已断电后**才允许继续。用户未确认前不要开始烧录。
3. 烧录完成后，提醒用户**重新打开外部电源**再运行测试。

## 1. 确认板卡在线上

```powershell
Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match "VID_1CBE" }
```

应看到 Stellaris ICDI JTAG/SWD Interface（VID 1CBE PID 00FD）和虚拟串口
（如 COM11）。没有则检查 USB 线/接口。

## 2. 选择要烧录的镜像

| 场景 | 镜像 | 说明 |
|---|---|---|
| 融合版默认车载热点 | `patrol/dist/patrol-fusion-ap.bin` | CI artifact 下载，SHA256 见 `fusion/VALIDATION.md`/artifact SHA256SUMS |
| 其他自建镜像 | 任意 .bin | 用 `PATROL_IMAGE=<路径>` 覆盖 |

- 车当前用**手机热点（personal）**模式时，不要直接刷默认 AP 镜像；
  需要先用 `python3 patrol/tools/hotspot.py` 重新生成 personal 镜像
  （本机无 arm-none-eabi-gcc，本地重建不可行，需要 CI 或安装工具链）。
- 烧录前检查镜像前 8 字节：SP 应在 0x20000000–0x20008000，Reset 向量
  最低位为 1（Thumb）。

## 3. 烧录

```powershell
& "D:\2026_2027Semastor\embeded\IDE\ccs\scripting\run.bat" "D:\...\organized\patrol\tools\flash_patrol.js"
```

脚本自动完成：DID1 校验 → 整片 256 KiB 备份到 `patrol/local/backups/` →
multiLoad 写入镜像 + 恢复最后两个日志页（0x3F800–0x40000）→ 整片读回
比对 → 复位运行 → 检查 CFSR/HFSR=0 且 SysTick 在计数 → 写
`patrol/local/last_flash.json`。成功标志：输出 `FLASH_VERIFIED={...}`。

## 4. 三个已踩过的坑（改脚本时勿回退）

1. **CCS 调试服务器打不开含中文的路径**：仓库路径含中文。`flash_patrol.js`
   已把 ccxml/镜像/备份/读回全部镜像到 `%TEMP%\patrol-flash-*`（纯 ASCII）
   再交给 DS；Node 侧 fs 才写回仓库的 `patrol/local/`。不要直接传中文路径。
2. **每次 `loadBinaryProgram` 都会整片擦除 Flash**：必须用
   `session.flash.multiLoadStart()` / `multiLoadEnd()` 包住多次加载，
   否则第二次加载会把第一次写的镜像擦掉（症状：读回全 0xFF 但 verify 通过）。
3. **CCS 12.8 scripting 没有全局 `sleep`**：脚本里用
   `Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms)` 同步阻塞。

诊断需要时，可临时用 `session.memory.read(0n, 16, 32)` 直接读 Flash 前 16
个字（向量表）确认写入是否生效。

## 5. 烧录后

- 读 `patrol/local/last_flash.json`：`status` 应为 `verified_boot`，
  `boot.cfsr/hfsr` 为 0，两次 `systick_cvr` 不同（内核在跑）。
- patrol 固件启动**不发串口信息**（没有 boot printf），不要等串口；
  用手机连 `Patrol-Car` 热点（密码 SurveyCar01，TCP 7070）看遥测确认。
- 融合版要配套安装 `patrol-fusion-debug.apk`（包名
  `org.embeddedcars.patrol.fusion`，装前先卸载旧试验包）。
- 回滚：从 `patrol/local/backups/` 取备份 bin，用
  `PATROL_IMAGE=备份路径` 重新执行 flash 脚本（脚本仍会先备份当前内容）。

## 6. 工具链位置（Windows）

- CCS 12.8.1：`D:\2026_2027Semastor\embeded\IDE\ccs`
  - Scripting 运行器：`...\IDE\ccs\scripting\run.bat`
  - 安装包目录（非安装根）：`D:\2026_2027Semastor\embeded\CCS12.8.1.00005_win64`
- TivaWare：`D:\2026_2027Semastor\embeded\TivaWare`（自带 driverlib，
  本地已有 `driverlib/gcc/libdriver.a`）
- mingw64 make/gcc：`C:\mingw64\mingw64\bin`；JDK 26。
- 本地可跑的回归：`gcc ... patrol/tests/control_test.c ...`、
  `fusion/tests/pose_delta_test.c`、Java `FusionTest`/`ActiveSonarTest`。
