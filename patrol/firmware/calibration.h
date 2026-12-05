#ifndef PATROL_CALIBRATION_H
#define PATROL_CALIBRATION_H
/* Each wheel, one qualified pulse per slot. Measure on the assembled chassis. */
#define WHEEL_CIRCUMFERENCE_MM 204.2
#define PULSES_PER_WHEEL_REV 20
#define RIGHT_WHEEL_CIRCUMFERENCE_MM 204.2
#define RIGHT_PULSES_PER_WHEEL_REV 20
/* Loaded travel estimate from the 150 cm and 240 cm floor trials. */
#define WHEEL_DISTANCE_SCALE 1.037
/* Trial balance for powered forward motion, in PWM percentage points at 55%. */
#define FORWARD_LEFT_PWM_TRIM_AT_55 4.0
#define TRACK_MM 135.0
#define GYRO_Z_SIGN 1
#endif
