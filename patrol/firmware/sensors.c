#include "sensors.h"
#include "calibration.h"
#include "inc/hw_i2c.h"
#include "inc/hw_memmap.h"
#include "driverlib/gpio.h"
#include "driverlib/i2c.h"
#include "driverlib/pin_map.h"
#include "driverlib/sysctl.h"
#include "driverlib/timer.h"
#include "clib_port.h"
#include <math.h>
#include <stdlib.h>

enum {
    MPU_I2C_ADDRESS = 0x68, MPU6050_ID = 0x68, MPU6500_ID = 0x70,
    MPU_INT_PIN_CFG = 0x37, MPU_INT_ENABLE = 0x38, MPU_INT_STATUS = 0x3a,
    MPU_DATA_START = 0x3b, MPU_DATA_READY = 1,
    I2C_STEP_TIMEOUT_US = 1800, I2C_TRANSACTION_TIMEOUT_US = 4000,
    I2C_STOP_TIMEOUT_US = 250, I2C_STUCK_BUS_MS = 100, I2C_RESIDUAL_BUSY_MS = 30,
    I2C_CLEAR_PULSES = 9, I2C_CLEAR_HALF_PERIOD_US = 5, I2C_CLEAR_SCL_TIMEOUT_US = 100,
    IMU_POLL_MS = 10, IMU_SETTLE_MS = 100, IMU_MAX_AGE_MS = 100,
    IMU_RECONFIGURE_AGE_MS = 300, IMU_RETRY_MS = 500,
    IMU_RATE_FILTER_MS = 25, IMU_IDLE_CONFIRM_MS = 300, IMU_IDLE_MEAN_MS = 80,
    IMU_CALIBRATION_SAMPLES = 100, IMU_GYRO_LSB_PER_DEG_S = 131,
    IMU_IDLE_MAX_RESIDUAL = IMU_GYRO_LSB_PER_DEG_S
};
enum { ENCODER_SAMPLE_US = 200, ENCODER_MAX_SAMPLE_GAP_US = 350,
       ENCODER_MIN_LEVEL_US = 1000, ENCODER_MIN_PERIOD_US = 3000 };
typedef struct {
    uint32_t candidate_since, high_started, last_counted_start;
    bool candidate_high, stable_high, stable_known, pending_high, have_counted;
} EncoderInput;

static volatile uint32_t edges[WHEELS];
static volatile uint32_t rises[WHEELS], same_level_irqs[WHEELS];
static EncoderInput encoder[WHEELS];
static uint32_t encoder_irq_levels, encoder_sampled_at;
static const uint8_t pins[WHEELS] = {GPIO_PIN_5, GPIO_PIN_4};

static void encoder_edge(void) {
    const uint32_t pending = GPIOIntStatus(GPIO_PORTA_BASE, true) & (GPIO_PIN_4 | GPIO_PIN_5);
    GPIOIntClear(GPIO_PORTA_BASE, pending);
    const uint32_t levels = GPIOPinRead(GPIO_PORTA_BASE, GPIO_PIN_4 | GPIO_PIN_5);
    const uint32_t changed = (levels ^ encoder_irq_levels) & pending;
    for (unsigned i = 0; i < WHEELS; ++i) {
        if (!(pending & pins[i]))
            continue;
        if (!(changed & pins[i]))
            ++same_level_irqs[i];
        else if (levels & pins[i])
            ++rises[i];
    }
    encoder_irq_levels ^= changed;
}

static void encoder_sample(void) {
    TimerIntClear(TIMER3_BASE, TIMER_TIMA_TIMEOUT);
    const uint32_t levels = GPIOPinRead(GPIO_PORTA_BASE, GPIO_PIN_4 | GPIO_PIN_5);
    const uint32_t now = clib_micros();
    const bool sampling_gap = now - encoder_sampled_at > ENCODER_MAX_SAMPLE_GAP_US;
    encoder_sampled_at = now;
    for (unsigned i = 0; i < WHEELS; ++i) {
        EncoderInput *input = &encoder[i];
        const bool high = (levels & pins[i]) != 0;
        if (sampling_gap || high != input->candidate_high) {
            input->candidate_high = high;
            input->candidate_since = now;
            continue;
        }
        if (now - input->candidate_since < ENCODER_MIN_LEVEL_US ||
            (input->stable_known && high == input->stable_high))
            continue;

        /* A short dip cannot close a qualified high. Count once when low is confirmed. */
        if (high) {
            input->high_started = input->candidate_since;
            input->pending_high = input->stable_known;
        } else {
            if (input->pending_high && (!input->have_counted ||
                input->high_started - input->last_counted_start >= ENCODER_MIN_PERIOD_US)) {
                ++edges[i];
                input->last_counted_start = input->high_started;
                input->have_counted = true;
            }
            input->pending_high = false;
        }
        input->stable_high = high;
        input->stable_known = true;
    }
}

static void imu_bus_pins(void) {
    GPIOPinConfigure(GPIO_PA6_I2C1SCL);
    GPIOPinConfigure(GPIO_PA7_I2C1SDA);
    GPIOPinTypeI2CSCL(GPIO_PORTA_BASE, GPIO_PIN_6);
    GPIOPinTypeI2C(GPIO_PORTA_BASE, GPIO_PIN_7);
}

void sensors_init(void) {
    GPIOPinTypeGPIOInput(GPIO_PORTA_BASE, (GPIO_PIN_4 | GPIO_PIN_5));
    GPIOPadConfigSet(GPIO_PORTA_BASE, (GPIO_PIN_4 | GPIO_PIN_5), GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);
    GPIOIntTypeSet(GPIO_PORTA_BASE, (GPIO_PIN_4 | GPIO_PIN_5), GPIO_BOTH_EDGES);
    GPIOIntRegister(GPIO_PORTA_BASE, encoder_edge);
    GPIOIntClear(GPIO_PORTA_BASE, (GPIO_PIN_4 | GPIO_PIN_5));
    encoder_irq_levels = GPIOPinRead(GPIO_PORTA_BASE, GPIO_PIN_4 | GPIO_PIN_5);
    const uint32_t now = clib_micros();
    for (unsigned i = 0; i < WHEELS; ++i)
        encoder[i] = (EncoderInput){.candidate_since = now, .candidate_high = (encoder_irq_levels & pins[i]) != 0};
    GPIOIntEnable(GPIO_PORTA_BASE, (GPIO_PIN_4 | GPIO_PIN_5));
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER3);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_TIMER3)) {}
    TimerConfigure(TIMER3_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER3_BASE, TIMER_A, SysCtlClockGet() / 1000000 * ENCODER_SAMPLE_US - 1);
    TimerIntClear(TIMER3_BASE, TIMER_TIMA_TIMEOUT);
    TimerIntRegister(TIMER3_BASE, TIMER_A, encoder_sample);
    TimerIntEnable(TIMER3_BASE, TIMER_TIMA_TIMEOUT);
    encoder_sampled_at = clib_micros();
    TimerEnable(TIMER3_BASE, TIMER_A);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_I2C1);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_I2C1)) {}
    imu_bus_pins();
    SysCtlPeripheralReset(SYSCTL_PERIPH_I2C1);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_I2C1)) {}
    I2CMasterInitExpClk(I2C1_BASE, SysCtlClockGet(), false);
}

static bool finish_pending_transfer(void) {
    if (I2CMasterBusy(I2C1_BASE))
        return false;
    if (!I2CMasterBusBusy(I2C1_BASE))
        return true;
    I2CMasterControl(I2C1_BASE, I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
    const uint32_t started = clib_micros();
    while (I2CMasterBusy(I2C1_BASE) || I2CMasterBusBusy(I2C1_BASE))
        if (clib_micros() - started >= I2C_STOP_TIMEOUT_US)
            return false;
    return true;
}

static void imu_issue(Car *car, unsigned reason, uint32_t lines) {
    car->imu_diag = reason | ((I2CMasterErr(I2C1_BASE) & 0xff) << 8) | ((lines & 3) << 16);
}

static void imu_bus_delay(void) {
    const uint32_t start = clib_micros();
    while (clib_micros() - start < I2C_CLEAR_HALF_PERIOD_US) {}
}

static bool imu_release_scl(void) {
    GPIODirModeSet(GPIO_PORTA_BASE, GPIO_PIN_6, GPIO_DIR_MODE_IN);
    const uint32_t start = clib_micros();
    while (!GPIOPinRead(GPIO_PORTA_BASE, GPIO_PIN_6))
        if (clib_micros() - start >= I2C_CLEAR_SCL_TIMEOUT_US)
            return false;
    imu_bus_delay();
    return true;
}

static bool imu_clear_bus(void) {
    const uint8_t bus = GPIO_PIN_6 | GPIO_PIN_7;
    I2CMasterDisable(I2C1_BASE);
    GPIOPinTypeGPIOInput(GPIO_PORTA_BASE, bus);
    GPIOPadConfigSet(GPIO_PORTA_BASE, bus, GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_OD);
    GPIODirModeSet(GPIO_PORTA_BASE, bus, GPIO_DIR_MODE_OUT);
    GPIOPinWrite(GPIO_PORTA_BASE, bus, 0);
    GPIODirModeSet(GPIO_PORTA_BASE, GPIO_PIN_7, GPIO_DIR_MODE_IN);

    bool cleared = false;
    for (unsigned pulse = 0; pulse < I2C_CLEAR_PULSES; ++pulse) {
        GPIODirModeSet(GPIO_PORTA_BASE, GPIO_PIN_6, GPIO_DIR_MODE_OUT);
        imu_bus_delay();
        if (!imu_release_scl())
            break;
        if (GPIOPinRead(GPIO_PORTA_BASE, GPIO_PIN_7)) {
            /* A STOP releases SDA while SCL is high. Both pins stay open-drain. */
            GPIODirModeSet(GPIO_PORTA_BASE, GPIO_PIN_6, GPIO_DIR_MODE_OUT);
            GPIODirModeSet(GPIO_PORTA_BASE, GPIO_PIN_7, GPIO_DIR_MODE_OUT);
            imu_bus_delay();
            if (imu_release_scl()) {
                GPIODirModeSet(GPIO_PORTA_BASE, GPIO_PIN_7, GPIO_DIR_MODE_IN);
                imu_bus_delay();
                cleared = GPIOPinRead(GPIO_PORTA_BASE, bus) == bus;
            }
            break;
        }
    }
    GPIOPinTypeGPIOInput(GPIO_PORTA_BASE, bus);
    imu_bus_pins();
    return cleared;
}

static bool imu_bus_ready(Car *car, uint32_t now) {
    static bool awaiting_reset, tracking_stall, tracking_sda, tried_clear;
    static bool tracking_residual_busy;
    static uint32_t stalled_since, sda_low_since, last_clear;
    if (awaiting_reset) {
        if (!SysCtlPeripheralReady(SYSCTL_PERIPH_I2C1))
            return false;
        I2CMasterInitExpClk(I2C1_BASE, SysCtlClockGet(), false);
        awaiting_reset = false;
    }

    const uint32_t both_high = I2C_MBMON_SDA | I2C_MBMON_SCL;
    const bool idle = finish_pending_transfer();
    const uint32_t lines = I2CMasterLineStateGet(I2C1_BASE) & both_high;
    const bool released = lines == both_high;
    bool reset = false;
    if (lines == I2C_MBMON_SCL) {
        tracking_stall = false;
        if (!tracking_sda) {
            tracking_sda = true;
            sda_low_since = now;
            imu_issue(car, IMU_ISSUE_LINES_LOW, lines);
        }
        if (!car->imu_ready && !car->left && !car->right && now - sda_low_since >= I2C_STUCK_BUS_MS &&
            (!tried_clear || now - last_clear >= IMU_RETRY_MS)) {
            const bool cleared = imu_clear_bus();
            imu_issue(car, cleared ? IMU_ISSUE_BUS_CLEARED : IMU_ISSUE_BUS_CLEAR_FAILED,
                      I2CMasterLineStateGet(I2C1_BASE));
            tried_clear = true;
            last_clear = now;
            reset = true;
        }
    } else {
        tracking_sda = false;
        const bool master_busy = I2CMasterBusy(I2C1_BASE);
        const bool residual_busy = released && !master_busy;
        if (!idle || !released)
            imu_issue(car, released ? IMU_ISSUE_BUS_BUSY : IMU_ISSUE_LINES_LOW, lines);
        if (idle || (!released && !master_busy)) {
            tracking_stall = false;
        } else if (!tracking_stall || tracking_residual_busy != residual_busy) {
            tracking_stall = true;
            tracking_residual_busy = residual_busy;
            stalled_since = now;
        } else if (now - stalled_since >= (residual_busy ? I2C_RESIDUAL_BUSY_MS : I2C_STUCK_BUS_MS)) {
            /* Reinitialize an idle master with stale BUSBSY before the last IMU frame expires. */
            reset = true;
        }
    }
    if (reset) {
        SysCtlPeripheralReset(SYSCTL_PERIPH_I2C1);
        ++car->imu_bus_resets;
        awaiting_reset = true;
        tracking_stall = false;
    }
    return !reset && idle && released;
}

static bool transfer(uint32_t command, uint32_t transaction_start) {
    const uint32_t step_start = clib_micros();
    if (step_start - transaction_start >= I2C_TRANSACTION_TIMEOUT_US)
        return false;
    I2CMasterIntClear(I2C1_BASE);
    I2CMasterControl(I2C1_BASE, command);
    while (!I2CMasterIntStatus(I2C1_BASE, false)) {
        const uint32_t now = clib_micros();
        if (now - step_start >= I2C_STEP_TIMEOUT_US ||
            now - transaction_start >= I2C_TRANSACTION_TIMEOUT_US)
            return false;
    }
    return I2CMasterErr(I2C1_BASE) == I2C_MASTER_ERR_NONE;
}

static bool select_register(uint8_t reg, uint32_t started) {
    I2CMasterSlaveAddrSet(I2C1_BASE, MPU_I2C_ADDRESS, false);
    I2CMasterDataPut(I2C1_BASE, reg);
    return transfer(I2C_MASTER_CMD_BURST_SEND_START, started);
}

static bool write_register(uint8_t reg, uint8_t value, uint32_t started) {
    if (!select_register(reg, started))
        return false;
    I2CMasterDataPut(I2C1_BASE, value);
    return transfer(I2C_MASTER_CMD_BURST_SEND_FINISH, started);
}

static bool read_registers(uint8_t reg, uint8_t *bytes, unsigned length, uint32_t started) {
    if (!select_register(reg, started))
        return false;
    I2CMasterSlaveAddrSet(I2C1_BASE, MPU_I2C_ADDRESS, true);
    for (unsigned i = 0; i < length; ++i) {
        uint32_t command = I2C_MASTER_CMD_BURST_RECEIVE_CONT;
        if (length == 1) command = I2C_MASTER_CMD_SINGLE_RECEIVE;
        else if (!i) command = I2C_MASTER_CMD_BURST_RECEIVE_START;
        else if (i + 1 == length) command = I2C_MASTER_CMD_BURST_RECEIVE_FINISH;
        if (!transfer(command, started))
            return false;
        bytes[i] = (uint8_t)I2CMasterDataGet(I2C1_BASE);
    }
    return true;
}

static bool imu_configure(uint32_t started) {
    uint8_t id;
    return read_registers(0x75, &id, 1, started) &&
        (id == MPU6050_ID || id == MPU6500_ID) &&
        write_register(0x6b, 1, started) && write_register(0x1a, 3, started) &&
        write_register(0x1b, 0, started) && write_register(0x1c, 0, started) &&
        write_register(MPU_INT_PIN_CFG, 0, started) &&
        write_register(MPU_INT_ENABLE, MPU_DATA_READY, started);
}

enum ImuSample { IMU_ERROR, IMU_WAITING, IMU_FRAME };
static enum ImuSample imu_read_frame(uint8_t *bytes, unsigned length, uint32_t started) {
    uint8_t status;
    if (!read_registers(MPU_INT_STATUS, &status, 1, started))
        return IMU_ERROR;
    if (!(status & MPU_DATA_READY))
        return IMU_WAITING;
    return read_registers(MPU_DATA_START, bytes, length, started) ? IMU_FRAME : IMU_ERROR;
}

/* A parked gyro can report a single large impulse even while both encoders
   are still. Hold that interval for one frame. A comparable following rate
   in the same direction confirms rotation and restores its original area. */
static bool defer_parked_yaw(bool parked, bool stopped, double rate, uint32_t age, double *yaw) {
    static double previous_rate, pending_yaw;
    const bool consistent = age <= 2 * IMU_POLL_MS && rate * previous_rate > 0 &&
        fabs(rate) >= .5 * fabs(previous_rate) && fabs(previous_rate) >= .5 * fabs(rate);
    if (consistent && stopped)
        *yaw = pending_yaw;
    pending_yaw = 0;
    previous_rate = rate;
    if (parked && stopped && !consistent && fabs(rate) >= 5.0) {
        pending_yaw = rate * age / 1000;
        return true;
    }
    return false;
}

void sensors_sample(Car *car, uint32_t now) {
    static bool configured, calibrated;
    static uint32_t next, calibration_edges, configured_at, idle_ms;
    static unsigned samples;
    static int32_t sum;
    static double bias, parked_mean_z;
    static bool parked_mean_valid;
    uint8_t bytes[14];
    double yaw = 0;
    const uint32_t age = now - car->imu_stamp;
    if (age > IMU_MAX_AGE_MS) {
        car->imu_ready = false;
        car->imu_yaw_rate = 0;
        idle_ms = 0;
        parked_mean_valid = false;
        sum = samples = 0;
    }
    if ((int32_t)(now - next) >= 0) {
        next = now + IMU_POLL_MS;
        enum ImuSample result = IMU_WAITING;
        if (imu_bus_ready(car, now)) {
            const uint32_t started = clib_micros();
            if (configured) {
                result = imu_read_frame(bytes, sizeof bytes, started);
                if (result == IMU_WAITING && age > IMU_MAX_AGE_MS)
                    imu_issue(car, IMU_ISSUE_NO_FRAME, I2CMasterLineStateGet(I2C1_BASE));
                if (result != IMU_FRAME && age >= IMU_RECONFIGURE_AGE_MS && now - configured_at >= IMU_RETRY_MS) {
                    configured = calibrated = false;
                    sum = samples = 0;
                    calibration_edges = edges[0] + edges[1];
                    ++car->imu_reconfigs;
                }
            } else if (imu_configure(started)) {
                configured = true;
                configured_at = now;
                next = now + IMU_SETTLE_MS;
            } else {
                result = IMU_ERROR;
                next = now + IMU_SETTLE_MS;
            }
        }

        if (result == IMU_ERROR) {
            imu_issue(car, IMU_ISSUE_TRANSFER, I2CMasterLineStateGet(I2C1_BASE));
            finish_pending_transfer();
        }
        if (result == IMU_FRAME) {
            for (int i = 0; i < 6; i++) {
                int j = 2 * (i + (i >= 3)); /* skip temperature */
                car->imu[i] = (int16_t)((bytes[j] << 8) | bytes[j + 1]);
            }
            const uint32_t counts = edges[0] + edges[1];
            const bool wheels_still = !car->left && !car->right && counts == calibration_edges;
            const bool quiet_boot = wheels_still && abs(car->imu[3]) < 655 &&
                abs(car->imu[4]) < 655 && abs(car->imu[5]) < 655;
            const bool stopped = car->command == 'S' && !car->left && !car->right;
            const double raw_rate = GYRO_Z_SIGN * (car->imu[5] - bias) / IMU_GYRO_LSB_PER_DEG_S;
            const bool settled = calibrated && age <= IMU_MAX_AGE_MS &&
                (idle_ms >= IMU_IDLE_CONFIRM_MS || car->odometry_parked);
            const bool deferred = defer_parked_yaw(settled, stopped, raw_rate, age, &yaw);
            // Use the signed mean when estimating bias across servo vibration peaks.
            const bool parked_sample = calibrated && wheels_still && car->command == 'S' &&
                age <= IMU_MAX_AGE_MS && abs(car->imu[3]) < 1310 && abs(car->imu[4]) < 1310 &&
                fabs(car->imu[5] - bias) < 5 * IMU_GYRO_LSB_PER_DEG_S;
            if (parked_sample) {
                if (!parked_mean_valid) parked_mean_z = car->imu[5];
                else parked_mean_z += (car->imu[5] - parked_mean_z) * age / (age + IMU_IDLE_MEAN_MS);
            }
            if (!deferred) parked_mean_valid = parked_sample;
            const bool update_bias = calibrated ?
                (parked_sample && fabs(parked_mean_z-bias) <= IMU_IDLE_MAX_RESIDUAL) : quiet_boot;
            // Keep coasting and commanded turns measurable. Suppress slow residual yaw
            // only after a continuous stationary interval with fresh samples.
            if (calibrated && update_bias && car->command == 'S' && age <= IMU_MAX_AGE_MS) {
                if (idle_ms < IMU_IDLE_CONFIRM_MS) idle_ms += age;
            } else if (!deferred) {
                idle_ms = 0;
            }
            if (update_bias) {
                sum += car->imu[5];
                if (++samples == IMU_CALIBRATION_SAMPLES) {
                    bias = sum / (double)IMU_CALIBRATION_SAMPLES;
                    calibrated = true;
                    sum = samples = 0;
                }
            } else {
                sum = samples = 0;
            }
            calibration_edges = counts;
            if (calibrated && age <= IMU_MAX_AGE_MS) {
                const double rate = deferred || idle_ms >= IMU_IDLE_CONFIRM_MS ? 0.0 : GYRO_Z_SIGN * (car->imu[5] - bias) / IMU_GYRO_LSB_PER_DEG_S;
                yaw += rate * age / 1000;
                car->imu_yaw_rate += (rate - car->imu_yaw_rate) * age / (age + IMU_RATE_FILTER_MS);
            }
            car->imu_ready = calibrated;
            car->imu_stamp = now;
        }
    }
    car_feedback(car, edges[0], edges[1], yaw, now);
    for (unsigned i = 0; i < WHEELS; ++i) {
        car->encoder_rises[i] = rises[i];
        car->encoder_same_level_irqs[i] = same_level_irqs[i];
    }
}
