#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "inc/hw_i2c.h"
#include "inc/hw_memmap.h"
#include "driverlib/gpio.h"
#include "driverlib/i2c.h"
#include "driverlib/sysctl.h"
#include "clib_port.h"
#include "sensors.h"

enum { INT_STATUS = 0x3a, FRAME = 0x3b, WHO_AM_I = 0x75 };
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

void SysCtlPeripheralEnable(uint32_t peripheral) { assert(peripheral == SYSCTL_PERIPH_I2C1); }

bool SysCtlPeripheralReady(uint32_t peripheral) {
    assert(peripheral == SYSCTL_PERIPH_I2C1);
    return peripheral_ready;
}

uint32_t SysCtlClockGet(void) { return 80000000; }

void I2CMasterInitExpClk(uint32_t base, uint32_t clock, bool fast) {
    (void)base;
    assert(peripheral_ready && clock == 80000000 && !fast);
    master_initialized = true;
}

static void (*encoder_isr)(void);
static uint32_t pending_encoder_edges, encoder_levels;

void GPIOPinTypeGPIOInput(uint32_t port, uint8_t pins) { (void)port; (void)pins; }
void GPIOPinConfigure(uint32_t pin) { (void)pin; }
void GPIOPinTypeI2CSCL(uint32_t port, uint8_t pins) { (void)port; (void)pins; }
void GPIOPinTypeI2C(uint32_t port, uint8_t pins) { (void)port; (void)pins; }

void GPIOPadConfigSet(uint32_t port, uint8_t pins, uint32_t strength, uint32_t type) {
    (void)port; (void)pins; (void)strength; (void)type;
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
    return (int32_t)(encoder_levels & pins);
}

static void encoder_transition(uint32_t levels, uint32_t at_us) {
    pending_encoder_edges = encoder_levels ^ levels;
    encoder_levels = levels;
    micros = at_us - 1; /* The clib_micros() stub advances one microsecond. */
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
    sensors_sample(car, 1721);
    assert(car->wheels[WHEEL_LEFT].pulses == 1 && car->wheels[WHEEL_RIGHT].pulses == 0);

    /* Count the valid right pulse once, even with a brief low dip. */
    encoder_transition(GPIO_PIN_4, base + 4600);
    encoder_transition(0, base + 5900);
    encoder_transition(GPIO_PIN_4, base + 6200);
    encoder_transition(0, base + 7500);
    sensors_sample(car, 1722);
    assert(car->wheels[WHEEL_RIGHT].pulses == 1 && car->wheels[WHEEL_LEFT].pulses == 1);

    /* Two individually long phases still need 3 ms between pulse starts. */
    encoder_transition(GPIO_PIN_4, base + 9600);
    encoder_transition(0, base + 10800);
    encoder_transition(GPIO_PIN_4, base + 12100);
    encoder_transition(0, base + 13200);
    encoder_transition(GPIO_PIN_4, base + 15100);
    encoder_transition(0, base + 16100);

    /* Check an isolated glitch after a long quiet interval. */
    encoder_transition(GPIO_PIN_4, base + 24000);
    encoder_transition(0, base + 24350);
    sensors_sample(car, 1723);
    assert(car->wheels[WHEEL_LEFT].pulses == 1 && car->wheels[WHEEL_RIGHT].pulses == 3);
}

static void sample(Car *car, uint32_t now, bool ready) {
    registers[INT_STATUS] = ready;
    sensors_sample(car, now);
}

/* The bus tests record feedback without running a motor controller. Core
 * safety is tested independently, with the same readiness/timestamp contract. */
void car_feedback(Car *car, uint32_t left, uint32_t right, double yaw, uint32_t now) {
    car->wheels[0].pulses=left;car->wheels[1].pulses=right;
    car->yaw_deg+=yaw;car->last_tick=now;
}
int main(void) {
    Car car={.command='S'};
    sample(&car,0,false);assert(registers[0x38]==1);
    sample(&car,100,false);assert(frame_reads==0);
    for(uint32_t now=110;now<=600;now+=10)sample(&car,now,true);
    assert(!car.imu_ready);
    /* Single NACK and brief physical disturbances preserve accepted samples. */
    nack_reg=INT_STATUS;nack_count=1;sample(&car,610,true);
    assert(car.imu_stamp==600 && !car.imu_ready);
    car.left=10;for(uint32_t now=620;now<=910;now+=10)sample(&car,now,true);car.left=0;
    for(uint32_t now=920;now<=1410;now+=10)sample(&car,now,true);
    assert(car.imu_ready && car.imu_stamp==1410);
    nack_read_reg=0x43;sample(&car,1420,true);assert(car.imu_ready && car.imu_stamp==1410);
    sample(&car,1430,true);assert(car.imu_ready && car.imu_stamp==1430);
    sample(&car,1540,false);assert(!car.imu_ready);
    sample(&car,1550,true);assert(car.imu_ready && car.imu_stamp==1550);
    uint32_t before=micros;hang_next=true;sample(&car,1560,true);
    assert(micros-before>=1800 && micros-before<2200);
    sample(&car,1670,false);assert(!car.imu_ready);
    busy=false;bus_busy=false;sample(&car,1680,true);assert(car.imu_ready);
    /* A bus whose wires are both released but BUSBSY stays set must recover. */
    stop_releases_bus=false;bus_busy=true;unsigned oldresets=resets;
    sample(&car,1690,true);sample(&car,1790,true);
    assert(resets==oldresets+1 && !master_initialized);
    sample(&car,1800,true);assert(!master_initialized);
    peripheral_ready=true;stop_releases_bus=true;sample(&car,1810,true);
    assert(master_initialized && car.imu_ready);
    /* Five consecutive NACKs lead to bounded reconfiguration, retaining bias. */
    nack_reg=INT_STATUS;nack_count=5;
    for(uint32_t now=1820;now<=1860;now+=10)sample(&car,now,true);
    unsigned ids=id_reads;
    sample(&car,1960,false);assert(id_reads==ids+1);
    sample(&car,2060,true);assert(car.imu_ready);
    /* Data-ready disappeared after sensor power loss: reconfigure, not deadlock. */
    registers[0x38]=0;sample(&car,3100,false);
    ids=id_reads;sample(&car,3200,false);assert(id_reads==ids+1 && registers[0x38]==1);
    sample(&car,3300,true);assert(car.imu_ready);
    encoder_pulse_width(&car);
    puts("sensor fault tests passed: intermittent calibration, NACK, timeout, stale frame, stuck bus, delayed reset, sensor power loss, encoder bounce/wrap");
    return 0;
}
