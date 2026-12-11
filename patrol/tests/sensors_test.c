#include <math.h>
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "inc/hw_i2c.h"
#include "inc/hw_memmap.h"
#include "driverlib/gpio.h"
#include "driverlib/i2c.h"
#include "driverlib/sysctl.h"
#include "driverlib/timer.h"
#include "clib_port.h"
#include "sensors.h"

enum { INT_STATUS = 0x3a, FRAME = 0x3b, WHO_AM_I = 0x75 };
enum { SCL_PIN = GPIO_PIN_6, SDA_PIN = GPIO_PIN_7, BUS_PINS = SCL_PIN | SDA_PIN };
static uint8_t registers[128] = {[WHO_AM_I] = 0x70, [0x3f] = 0x40};
static uint8_t reg, tx, rx;
static bool reading, busy, bus_busy, hang_next;
static bool stop_releases_bus = true, master_initialized = true, peripheral_ready = true;
static bool peripheral_ready_on_reset;
static uint32_t line_state = I2C_MBMON_SDA | I2C_MBMON_SCL;
static uint32_t micros, error, complete_at, transfer_delay;
static unsigned stop_commands, resets, frame_reads, id_reads, nack_count;
static int nack_reg = -1, nack_read_reg = -1;

uint32_t clib_micros(void) { return ++micros; }

void I2CMasterSlaveAddrSet(uint32_t base, uint8_t addr, bool receive) {
    (void)base;
    assert(addr == 0x68);
    reading = receive;
}

void I2CMasterDataPut(uint32_t base, uint8_t byte) { (void)base; tx = byte; }
uint32_t I2CMasterDataGet(uint32_t base) { (void)base; return rx; }
void I2CMasterIntClear(uint32_t base) { (void)base; }
bool I2CMasterBusy(uint32_t base) { (void)base; return busy || micros < complete_at; }
bool I2CMasterIntStatus(uint32_t base, bool masked) { (void)masked; return !I2CMasterBusy(base); }
bool I2CMasterBusBusy(uint32_t base) { (void)base; return bus_busy; }
uint32_t I2CMasterLineStateGet(uint32_t base) { (void)base; return line_state; }
uint32_t I2CMasterErr(uint32_t base) { (void)base; return error; }

void I2CMasterControl(uint32_t base, uint32_t command) {
    (void)base;
    assert(master_initialized);
    error = I2C_MASTER_ERR_NONE;
    if (command == I2C_MASTER_CMD_BURST_SEND_ERROR_STOP) {
        ++stop_commands;
        if (stop_releases_bus)
            bus_busy = false;
        return;
    }
    complete_at = micros + transfer_delay;
    if (hang_next) {
        hang_next = false;
        busy = bus_busy = true;
        return;
    }
    bus_busy = !(command & 4);
    if (!reading && command == I2C_MASTER_CMD_BURST_SEND_START) {
        reg = tx;
        if (reg == nack_reg && nack_count) {
            --nack_count;
            error = I2C_MASTER_ERR_ADDR_ACK;
        }
    } else if (!reading) {
        assert(command == I2C_MASTER_CMD_BURST_SEND_FINISH);
        registers[reg] = tx;
    } else if (reg == nack_read_reg) {
        nack_read_reg = -1;
        error = I2C_MASTER_ERR_DATA_ACK;
    } else {
        if (reg == FRAME)
            ++frame_reads;
        if (reg == WHO_AM_I)
            ++id_reads;
        rx = registers[reg];
        if (reg == INT_STATUS)
            registers[reg] = 0;
        ++reg;
    }
}

void SysCtlPeripheralReset(uint32_t peripheral) {
    assert(peripheral == SYSCTL_PERIPH_I2C1);
    ++resets;
    busy = bus_busy = false;
    complete_at = micros;
    master_initialized = false;
    peripheral_ready = peripheral_ready_on_reset;
}

void SysCtlPeripheralEnable(uint32_t peripheral) {
    assert(peripheral == SYSCTL_PERIPH_I2C1 || peripheral == SYSCTL_PERIPH_TIMER3);
}

bool SysCtlPeripheralReady(uint32_t peripheral) {
    if (peripheral == SYSCTL_PERIPH_TIMER3)
        return true;
    assert(peripheral == SYSCTL_PERIPH_I2C1);
    return peripheral_ready;
}

uint32_t SysCtlClockGet(void) { return 80000000; }

void I2CMasterInitExpClk(uint32_t base, uint32_t clock, bool fast) {
    (void)base;
    assert(peripheral_ready && clock == 80000000 && !fast);
    master_initialized = true;
}

void I2CMasterDisable(uint32_t base) {
    assert(base == I2C1_BASE);
    master_initialized = false;
}

static void (*encoder_isr)(void), (*sample_isr)(void);
static uint32_t next_encoder_sample;
static uint32_t pending_encoder_edges, encoder_levels;
static uint8_t bus_outputs;
static bool bus_open_drain;
static unsigned clocks, stop_conditions, release_sda_at, hold_scl_at;

void TimerConfigure(uint32_t base, uint32_t config) {
    assert(base == TIMER3_BASE && config == TIMER_CFG_PERIODIC);
}

void TimerLoadSet(uint32_t base, uint32_t timer, uint32_t load) {
    assert(base == TIMER3_BASE && timer == TIMER_A && load == 15999);
}

void TimerIntRegister(uint32_t base, uint32_t timer, void (*handler)(void)) {
    assert(base == TIMER3_BASE && timer == TIMER_A);
    sample_isr = handler;
}

void TimerIntEnable(uint32_t base, uint32_t flags) {
    assert(base == TIMER3_BASE && flags == TIMER_TIMA_TIMEOUT);
}

void TimerIntClear(uint32_t base, uint32_t flags) {
    assert(base == TIMER3_BASE && flags == TIMER_TIMA_TIMEOUT);
}

void TimerEnable(uint32_t base, uint32_t timer) {
    assert(base == TIMER3_BASE && timer == TIMER_A && sample_isr);
    next_encoder_sample = micros + 200;
}

void GPIOPinTypeGPIOInput(uint32_t port, uint8_t pins) {
    assert(port == GPIO_PORTA_BASE);
    if (pins == BUS_PINS) {
        bus_outputs = 0;
        bus_open_drain = false;
    }
}
void GPIOPinConfigure(uint32_t pin) { (void)pin; }
void GPIOPinTypeI2CSCL(uint32_t port, uint8_t pins) { (void)port; (void)pins; }
void GPIOPinTypeI2C(uint32_t port, uint8_t pins) { (void)port; (void)pins; }

void GPIOPadConfigSet(uint32_t port, uint8_t pins, uint32_t strength, uint32_t type) {
    assert(port == GPIO_PORTA_BASE && strength == GPIO_STRENGTH_2MA);
    if (pins == BUS_PINS) {
        assert(!master_initialized && type == GPIO_PIN_TYPE_OD);
        bus_open_drain = true;
    }
}

void GPIOPinWrite(uint32_t port, uint8_t pins, uint8_t value) {
    assert(port == GPIO_PORTA_BASE && pins == BUS_PINS && bus_open_drain && bus_outputs == pins && !value);
}

void GPIODirModeSet(uint32_t port, uint8_t pins, uint32_t mode) {
    assert(port == GPIO_PORTA_BASE && bus_open_drain && (pins & BUS_PINS) == pins);
    if (mode == GPIO_DIR_MODE_OUT) {
        bus_outputs |= pins;
        return;
    }
    assert(mode == GPIO_DIR_MODE_IN);
    if ((pins & bus_outputs & SCL_PIN) && (line_state & I2C_MBMON_SCL)) {
        if (++clocks == release_sda_at)
            line_state |= I2C_MBMON_SDA;
        if (clocks == hold_scl_at)
            line_state &= ~I2C_MBMON_SCL;
    }
    if ((pins & bus_outputs & SDA_PIN) && !(bus_outputs & SCL_PIN) &&
        line_state == (I2C_MBMON_SCL | I2C_MBMON_SDA))
        ++stop_conditions;
    bus_outputs &= ~pins;
}

void GPIOIntTypeSet(uint32_t port, uint8_t pins, uint32_t type) {
    assert(port == GPIO_PORTA_BASE && pins == (GPIO_PIN_4 | GPIO_PIN_5) && type == GPIO_BOTH_EDGES);
}

void GPIOIntRegister(uint32_t port, void (*handler)(void)) {
    assert(port == GPIO_PORTA_BASE);
    encoder_isr = handler;
}

void GPIOIntEnable(uint32_t port, uint32_t pins) {
    assert(port == GPIO_PORTA_BASE && pins == (GPIO_PIN_4 | GPIO_PIN_5));
}

uint32_t GPIOIntStatus(uint32_t port, bool masked) {
    assert(port == GPIO_PORTA_BASE && masked);
    return pending_encoder_edges;
}

void GPIOIntClear(uint32_t port, uint32_t pins) {
    assert(port == GPIO_PORTA_BASE);
    pending_encoder_edges &= ~pins;
}

int32_t GPIOPinRead(uint32_t port, uint8_t pins) {
    assert(port == GPIO_PORTA_BASE);
    const uint32_t bus_levels = ((line_state & I2C_MBMON_SCL) ? SCL_PIN : 0) |
        ((line_state & I2C_MBMON_SDA) ? SDA_PIN : 0);
    return (encoder_levels | (bus_levels & ~bus_outputs)) & pins;
}

static void encoder_advance(uint32_t end_us) {
    while ((int32_t)(end_us - next_encoder_sample) >= 0) {
        micros = next_encoder_sample - 1; /* clib_micros() advances one microsecond. */
        sample_isr();
        next_encoder_sample += 200;
    }
}

static void encoder_set_levels(uint32_t levels, uint32_t at_us) {
    encoder_advance(at_us - 1);
    encoder_levels = levels;
}

static void encoder_transition(uint32_t levels, uint32_t at_us) {
    pending_encoder_edges = encoder_levels ^ levels;
    encoder_set_levels(levels, at_us);
    encoder_isr();
    assert(pending_encoder_edges == 0);
}

static void unobserved_right_edges(uint32_t at_us) {
    encoder_advance(at_us - 1);
    pending_encoder_edges = GPIO_PIN_4;
    encoder_isr();
    assert(pending_encoder_edges == 0);
}

static void encoder_pulse_width(Car *car) {
    peripheral_ready_on_reset = true;
    const uint32_t base = UINT32_MAX - 2400;
    micros = base - 1;
    sensors_init();
    assert(encoder_isr);

    /* The right 500 us spike crosses wrap. The left 1.1 ms pulse is real. */
    encoder_transition(GPIO_PIN_4 | GPIO_PIN_5, base + 2000);
    encoder_transition(GPIO_PIN_5, base + 2500);
    encoder_transition(0, base + 3100);
    encoder_advance(base + 4400);
    sensors_sample(car, 1721);
    assert(car->wheels[WHEEL_LEFT].pulses == 1 && car->wheels[WHEEL_RIGHT].pulses == 0);

    /* Count the valid right pulse once, even with a brief low dip. */
    encoder_transition(GPIO_PIN_4, base + 4600);
    encoder_transition(0, base + 5900);
    encoder_transition(GPIO_PIN_4, base + 6200);
    encoder_transition(0, base + 7500);
    encoder_advance(base + 8800);
    sensors_sample(car, 1722);
    assert(car->wheels[WHEEL_RIGHT].pulses == 1 && car->wheels[WHEEL_LEFT].pulses == 1);

    /* A rejected pulse does not restart the 3 ms window from the last counted pulse. */
    encoder_transition(GPIO_PIN_4, base + 9600);
    encoder_transition(0, base + 10800);
    encoder_transition(GPIO_PIN_4, base + 12100);
    encoder_transition(0, base + 13200);
    encoder_transition(GPIO_PIN_4, base + 14500);
    encoder_transition(0, base + 15700);

    /* Check an isolated glitch after a long quiet interval. */
    encoder_transition(GPIO_PIN_4, base + 24000);
    encoder_transition(0, base + 24350);
    unobserved_right_edges(base + 26000);
    sensors_sample(car, 1723);
    assert(car->wheels[WHEEL_LEFT].pulses == 1 && car->wheels[WHEEL_RIGHT].pulses == 3);
    assert(car->encoder_rises[WHEEL_LEFT] == 1 && car->encoder_rises[WHEEL_RIGHT] == 7);
    assert(car->encoder_same_level_irqs[WHEEL_LEFT] == 0 && car->encoder_same_level_irqs[WHEEL_RIGHT] == 1);

    /* Periodic sampling sees a low gap hidden from the GPIO edge handler. */
    encoder_transition(GPIO_PIN_4, base + 30000);
    encoder_set_levels(0, base + 30650);
    encoder_set_levels(GPIO_PIN_4, base + 30900);
    unobserved_right_edges(base + 30950);
    encoder_transition(0, base + 31100);
    encoder_advance(base + 32400);
    sensors_sample(car, 1724);
    assert(car->wheels[WHEEL_RIGHT].pulses == 3);

    encoder_transition(GPIO_PIN_4, base + 34000);
    encoder_transition(0, base + 35200);
    encoder_set_levels(GPIO_PIN_4, base + 35850);
    encoder_set_levels(0, base + 36050);
    unobserved_right_edges(base + 36180);
    encoder_transition(GPIO_PIN_4, base + 36300);
    encoder_transition(0, base + 37500);
    encoder_advance(base + 38800);
    sensors_sample(car, 1725);
    assert(car->wheels[WHEEL_RIGHT].pulses == 4);

    encoder_transition(GPIO_PIN_4, base + 40000);
    encoder_transition(0, base + 41200);
    encoder_advance(base + 42500);
    sensors_sample(car, 1726);
    assert(car->wheels[WHEEL_RIGHT].pulses == 5 && car->wheels[WHEEL_LEFT].pulses == 1);
    assert(car->encoder_rises[WHEEL_RIGHT] == 11 && car->encoder_same_level_irqs[WHEEL_RIGHT] == 3);

    /* A short hidden glitch at the tail of a long valid pulse must not erase it. */
    encoder_transition(GPIO_PIN_4, base + 45000);
    encoder_set_levels(0, base + 48400);
    encoder_set_levels(GPIO_PIN_4, base + 48700);
    unobserved_right_edges(base + 48800);
    encoder_transition(0, base + 49000);
    encoder_advance(base + 50300);
    sensors_sample(car, 1727);
    assert(car->wheels[WHEEL_RIGHT].pulses == 6);

    /* An interrupt delay alone cannot qualify a level we did not observe. */
    encoder_transition(GPIO_PIN_4, base + 52000);
    encoder_advance(base + 52250);
    next_encoder_sample = base + 53800;
    encoder_transition(0, base + 54100);
    encoder_advance(base + 55400);
    sensors_sample(car, 1728);
    assert(car->wheels[WHEEL_RIGHT].pulses == 6);

    /* Twenty pulses per revolution for ten turns, with diagnostic IRQ bursts. */
    uint32_t started_at = base + 57000;
    for (unsigned i = 0; i < 200; ++i) {
        const uint32_t half_period = i % 2 ? 4000 : 15000;
        encoder_transition(GPIO_PIN_4, started_at);
        unobserved_right_edges(started_at + half_period - 400);
        unobserved_right_edges(started_at + half_period - 200);
        encoder_transition(0, started_at + half_period);
        unobserved_right_edges(started_at + 2 * half_period - 200);
        started_at += 2 * half_period;
    }
    encoder_advance(started_at);
    sensors_sample(car, 1729);
    assert(car->wheels[WHEEL_RIGHT].pulses == 206 && car->wheels[WHEEL_LEFT].pulses == 1);
}

static void sample(Car *car, uint32_t now, bool ready) {
    registers[INT_STATUS] = ready;
    sensors_sample(car, now);
}

static void sample_z(Car *car, uint32_t *now, int16_t z) {
    registers[FRAME + 12] = (uint16_t)z >> 8;
    registers[FRAME + 13] = (uint8_t)z;
    *now += 10;
    sample(car, *now, true);
}

static void parked_spikes_and_turns(Car *car, uint32_t now) {
    const int bias = 76;
    car->command = 'S';
    for (int i = 0; i < 220; ++i) sample_z(car, &now, bias);
    const double start = car->yaw_deg;
    for (int turn = 0; turn < 4; ++turn) {
        car->command = 'A';
        int direction = turn % 2 ? -1 : 1;
        for (int i = 0; i < 100; ++i) sample_z(car, &now, bias + direction * 90 * 131);
        car->command = 'S';
        for (int i = 0; i < 100; ++i) sample_z(car, &now, bias);
        const double before = car->yaw_deg;
        const int16_t spike = turn == 3 ? INT16_MIN : INT16_MAX;
        sample_z(car, &now, spike);
        assert(car->imu[5] == spike && car->imu_ready && car->imu_stamp == now);
        sample_z(car, &now, bias);
        assert(car->yaw_deg == before);
        assert(fabs(car->yaw_deg - start - (direction > 0 ? 90 : 0)) < .01);
    }
    // Turning a settled, unpowered chassis by hand still integrates both intervals.
    sample_z(car, &now, bias - 100 * 131);
    assert(fabs(car->yaw_deg - start) < .01);
    sample_z(car, &now, bias - 100 * 131);
    assert(fabs(car->yaw_deg - start + 2.0) < .01);
}

int main(void) {
    Car car = {.command = 'S'};
    sample(&car, 0, false);
    assert(registers[0x38] == 1);
    sample(&car, 100, false);
    assert(frame_reads == 0 && car.imu_stamp == 0 && !car.imu_ready && resets == 0);

    for (uint32_t now = 110; now <= 1100; now += 10)
        sample(&car, now, true);
    assert(car.imu_ready && car.imu_stamp == 1100 && frame_reads == 100);

    nack_reg = INT_STATUS;
    nack_count = 1;
    sample(&car, 1110, true);
    assert(car.imu_ready && car.imu_stamp == 1100 && stop_commands == 1 && resets == 0);
    sample(&car, 1120, true);
    assert(car.imu_ready && car.imu_stamp == 1120);

    nack_read_reg = 0x43;
    sample(&car, 1130, true);
    assert(car.imu_ready && car.imu_stamp == 1120 && stop_commands == 2 && resets == 0);
    sample(&car, 1140, true);
    assert(car.imu_ready && car.imu_stamp == 1140);

    unsigned frames = frame_reads;
    for (uint32_t now = 1150; now <= 1240; now += 10)
        sample(&car, now, false);
    assert(car.imu_ready && car.imu_stamp == 1140 && frame_reads == frames && resets == 0);
    for (int i = FRONT; i < SECTORS; ++i)
        car_measure(&car, i, 900, 1240);
    assert(car_command(&car, 'F', 1240));
    car_tick(&car, 1240, false);
    assert(car.state == DRIVING && car.left && car.right);
    sample(&car, 1250, false);
    car_tick(&car, 1250, false);
    assert(!car.imu_ready && car.state == FEEDBACK_FAULT && !car.left && !car.right);
    assert(car_command(&car, 'S', 1250));

    /* Failed frames do not count toward calibration or discard valid recent samples. */
    sample(&car, 1260, true);
    assert(car.imu_ready);
    nack_count = 3;
    for (uint32_t now = 1270; now <= 1290; now += 10)
        sample(&car, now, true);
    assert(nack_count == 0 && car.imu_ready && car.imu_stamp == 1260 && resets == 0 && stop_commands == 5);
    sample(&car, 1300, true);
    assert(car.imu_ready && car.imu_stamp == 1300);

    /* While a transfer remains busy, keep checking without starting another. */
    hang_next = true;
    uint32_t started = micros;
    sample(&car, 1310, true);
    assert(micros - started < 2100 && car.imu_stamp == 1300);
    frames = frame_reads;
    for (uint32_t now = 1320; now <= 1410; now += 10)
        sample(&car, now, true);
    assert(busy && resets == 0 && frame_reads == frames && !car.imu_ready);
    busy = false;
    sample(&car, 1420, true);
    assert(resets == 0 && id_reads == 1 && car.imu_stamp == 1420 && frame_reads == frames + 1);
    assert(car.imu_ready); /* A fresh frame reuses the previous stationary calibration. */

    /* Individually responsive bytes must still fit in the full-frame deadline. */
    transfer_delay = 350;
    started = micros;
    sample(&car, 1430, true);
    assert(resets == 0 && car.imu_stamp == 1420 && micros - started >= 4000 && micros - started < 4300);

    /* BUSBSY can stay set with both wires released and STOP having no effect. */
    transfer_delay = 0;
    complete_at = micros;
    bus_busy = true;
    stop_releases_bus = false;
    line_state = I2C_MBMON_SCL;
    for (uint32_t now = 1440; now <= 1530; now += 10)
        sample(&car, now, true);
    assert(resets == 0 && !car.imu_ready && car.imu_stamp == 1420);

    line_state = I2C_MBMON_SDA | I2C_MBMON_SCL;
    for (uint32_t now = 1600; now < 1630; now += 10)
        sample(&car, now, true);
    assert(resets == 0 && car.imu_stamp == 1420);
    sample(&car, 1630, true);
    assert(resets == 1 && !car.imu_ready && car.imu_stamp == 1420);
    sample(&car, 1710, true);
    assert(!master_initialized && !car.imu_ready && car.imu_stamp == 1420);
    peripheral_ready = true;
    sample(&car, 1720, true);
    assert(resets == 1 && master_initialized && id_reads == 1);
    assert(car.imu_ready && car.imu_stamp == 1720);

    encoder_pulse_width(&car);

    /* A sensor-only reset leaves the bus responsive but clears DATA_RDY_EN. */
    registers[0x6b] = 0x40;
    registers[0x38] = 0;
    for (uint32_t now = 1730; now <= 2020; now += 10)
        sample(&car, now, false);
    assert(!car.imu_ready && car.imu_reconfigs == 1 && (car.imu_diag & 0xff) == IMU_ISSUE_NO_FRAME);
    sample(&car, 2030, false);
    assert(id_reads == 2 && registers[0x6b] == 1 && registers[0x38] == 1);
    for (uint32_t now = 2130; now <= 3110; now += 10)
        sample(&car, now, true);
    assert(!car.imu_ready);
    sample(&car, 3120, true);
    assert(car.imu_ready && car.imu_stamp == 3120);

    const unsigned resets_before_hang = resets;
    const uint32_t counted_before_hang = car.imu_bus_resets;
    hang_next = true;
    sample(&car, 3130, true);
    for (uint32_t now = 3140; now <= 3240; now += 10)
        sample(&car, now, true);
    assert(resets == resets_before_hang + 1 && car.imu_bus_resets == counted_before_hang + 1 &&
        (car.imu_diag & 0xff) == IMU_ISSUE_BUS_BUSY);
    sample(&car, 3250, true);
    assert(car.imu_ready && car.imu_stamp == 3250 && id_reads == 2);
    registers[0x47] = 5;
    registers[0x48] = 30; /* 1310 LSB = 10 deg/s in the configured range. */
    sample(&car, 3260, true);
    assert(car.imu_yaw_rate > 2 && car.imu_yaw_rate < 4);
    line_state = 0;
    for (uint32_t now = 3270; now <= 3440; now += 10)
        sample(&car, now, true);
    assert(resets == resets_before_hang + 1 && !car.imu_ready && car.imu_yaw_rate == 0 &&
        (car.imu_diag & 0xff) == IMU_ISSUE_LINES_LOW);

    line_state = I2C_MBMON_SDA | I2C_MBMON_SCL;
    registers[FRAME + 12] = 0;
    registers[FRAME + 13] = 76; /* A residual of roughly 0.58 degrees per second. */
    car.command = 'D';
    const double before_task = car.yaw_deg;
    for (uint32_t now = 3450; now <= 5450; now += 10)
        sample(&car, now, true);
    assert(car.imu_ready && car.yaw_deg - before_task > 1.1);

    car.command = 'S';
    const double parked_yaw = car.yaw_deg;
    for (uint32_t now = 5460; now <= 6550; now += 10)
        sample(&car, now, true);
    const double after_rebias = car.yaw_deg;
    assert(fabs(after_rebias - parked_yaw) < .2);
    for (uint32_t now = 6560; now <= 7550; now += 10)
        sample(&car, now, true);
    assert(car.imu_ready && car.yaw_deg == after_rebias && car.imu_yaw_rate < .01);

    // Bench sweep peaks exceed the old per-sample 1 degree/s gate.
    // Balanced vibration alone must not rotate a parked map between samples.
    for (uint32_t now = 7560; now <= 8550; now += 10) {
        const int16_t z = (now / 10) % 2 ? 76 + 160 : 76 - 160;
        registers[FRAME + 12] = (uint16_t)z >> 8;
        registers[FRAME + 13] = (uint8_t)z;
        sample(&car, now, true);
        assert(car.yaw_deg == after_rebias);
    }
    registers[FRAME + 12] = 0;
    registers[FRAME + 13] = 250;
    for (uint32_t now = 8560; now <= 10550; now += 10)
        sample(&car, now, true);
    assert(car.yaw_deg - after_rebias > 2.5);

    /* Recover a held SDA even when the I2C controller says idle. Wait for motor stop first. */
    const unsigned resets_before_clear = resets;
    line_state = I2C_MBMON_SCL;
    release_sda_at = 3;
    car.left = car.right = 30;
    for (uint32_t now = 10560; now <= 10660; now += 10)
        sample(&car, now, true);
    assert(!car.imu_ready && clocks == 0 && resets == resets_before_clear);
    car.left = car.right = 0;
    sample(&car, 10670, true);
    assert(!car.imu_ready && car.imu_stamp == 10550 && resets == resets_before_clear + 1);
    assert(clocks == 4 && stop_conditions == 1 && !bus_outputs && !bus_open_drain);
    assert((car.imu_diag & 0xff) == IMU_ISSUE_BUS_CLEARED);
    sample(&car, 10680, true);
    assert(car.imu_ready && car.imu_stamp == 10680);

    line_state = I2C_MBMON_SCL;
    for (uint32_t now = 10690; now < 11170; now += 10)
        sample(&car, now, true);
    assert(!car.imu_ready && clocks == 4 && resets == resets_before_clear + 1);
    sample(&car, 11170, true);
    assert(clocks == 13 && stop_conditions == 1 && !car.imu_ready && !bus_outputs);
    assert(resets == resets_before_clear + 2 && (car.imu_diag & 0xff) == IMU_ISSUE_BUS_CLEAR_FAILED);
    for (uint32_t now = 11180; now < 11670; now += 10)
        sample(&car, now, true);
    assert(clocks == 13 && (car.imu_diag & 0xff) == IMU_ISSUE_BUS_CLEAR_FAILED);

    /* If SCL is held low during recovery, exit the bounded wait and release both pins. */
    hold_scl_at = 14;
    started = micros;
    sample(&car, 11670, true);
    assert(clocks == 14 && stop_conditions == 1 && !bus_outputs && micros - started < 150);
    assert(resets == resets_before_clear + 3 && !car.imu_ready &&
        (car.imu_diag & 0xff) == IMU_ISSUE_BUS_CLEAR_FAILED);

    /* A residual BUSBSY with both lines high must recover within the freshness budget. */
    line_state = I2C_MBMON_SDA | I2C_MBMON_SCL;
    sample(&car, 11680, true);
    assert(car.imu_ready && car.imu_stamp == 11680);
    const unsigned resets_before_residual = resets;
    bus_busy = true;
    for (uint32_t now = 11690; now <= 11710; now += 10) {
        sample(&car, now, true);
        assert(car.imu_ready && resets == resets_before_residual);
    }
    sample(&car, 11720, true);
    assert(resets == resets_before_residual + 1 && car.imu_ready && car.imu_stamp == 11680);
    sample(&car, 11730, true);
    assert(car.imu_ready && car.imu_stamp == 11730 && (car.imu_diag & 0xff) == IMU_ISSUE_BUS_BUSY);
    parked_spikes_and_turns(&car, 11730);
    puts("IMU bus clear, reconfiguration, parked bias refresh, stale-feedback stop, and encoder filtering passed");
}
