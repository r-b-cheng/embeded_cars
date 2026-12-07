#ifndef BEAM_CAL_CONFIG_H
#define BEAM_CAL_CONFIG_H

/*
 * 波束标定实验参数。改这里后重新 make，不要只改 main.c。
 *
 * 角度是「下发给 SG90 的指令角」，不是舵轴实测角。SG90 没有角度反馈，
 * 脉宽->真实角度必须另做机械标定（见 ../README.md「角度基准」一节）。
 */

/* 扫描范围 / 步长 / 每角采样次数（与实验参数表一致） */
#define BEAMCAL_MIN_DEG        (-45)
#define BEAMCAL_MAX_DEG         45
#define BEAMCAL_STEP_DEG        2
#define BEAMCAL_SAMPLES_PER_DEG 20

/* 两次触发的最小间隔，实验要求 >= 60 ms；默认留余量到 70 ms */
#define BEAMCAL_SAMPLE_PERIOD_MS 70u

/* 每换一个角度后的稳定时间；2° 小步进，150 ms 足够。
   第一次从中心跳到起点用更长的 500 ms。 */
#define BEAMCAL_SETTLE_MS       150u
#define BEAMCAL_FIRST_SETTLE_MS 500u

/* HC-SR04 回波有效窗口。116 us ≈ 2 cm，23320 us ≈ 400 cm（与整车固件一致）。 */
#define BEAMCAL_ECHO_TIMEOUT_US 30000u
#define BEAMCAL_MIN_ECHO_US     116u
#define BEAMCAL_MAX_ECHO_US     23320u

/* SG90 脉宽映射。标准 180° 舵机约 11.11 us/deg：
 *   pulse_us = 1500 + angle_mdeg * 100 / 9000
 * 45° -> 2000 us，-45° -> 1000 us。车端实机曾只验证 1100..1900 us，
 * 到 ±45° 前先在断电/架空条件下确认没有机械顶死或持续嗡响。 */
#define SERVO_US_CENTER  1500
#define SERVO_US_MIN     1000
#define SERVO_US_MAX     2000

#endif /* BEAM_CAL_CONFIG_H */
