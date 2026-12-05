#ifndef MAP_NAV_IMU_FILTER_H
#define MAP_NAV_IMU_FILTER_H
#include <stdbool.h>
#include <stdint.h>
/* Accumulate distinct, acceptable stationary samples; missing frames do not
 * erase progress. No heap. After a long gap preserve bias, but do not integrate
 * through unknown motion. Caller must invoke imu_filter_missing every cycle. */
typedef struct {
    float mean, m2, bias;
    uint32_t stamp, accepted, rejected;
    bool calibrated, ready, have_stamp;
} ImuFilter;
void imu_filter_init(ImuFilter *f);
void imu_filter_missing(ImuFilter *f, uint32_t now);
float imu_filter_sample(ImuFilter *f, uint32_t now, const int16_t axes[6], bool stationary);
#endif
