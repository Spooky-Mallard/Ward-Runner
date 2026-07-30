#define F_CPU 16000000UL
#include "../mpu_stall_ramp.h"
#include "drivers/i2c.h"
#include "drivers/mpu6050.h"
#include "drivers/motor.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include "drivers/watchdog.h"
#include <util/delay.h>

// Usage example: boot-time calibration, then a stall-ramp call at the START
// of a forward driving segment only -- NOT called every main-loop
// iteration, since mpu_stall_ramp() can block for up to
// MPU_STALL_MAX_ATTEMPTS * MPU_STALL_WINDOW_MS (worst case: 8 * 60ms =
// 480ms) while it retries. Fine once per driving segment, would visibly
// stutter line-following if called every loop tick.

#define DRIVE_START_DUTY 150

static mpu_stall_calib_t g_stall_calib;

// Call this once, right before commanding a forward drive segment to begin
// (e.g. leaving a junction, or starting a delivery leg) -- not mid-segment.
static void start_forward_segment(void) {
    uint8_t confirmed_duty = mpu_stall_ramp(motor_forward, DRIVE_START_DUTY, &g_stall_calib);

    if (confirmed_duty == 0) {
        // Hard fault: ramp exhausted MPU_STALL_MAX_ATTEMPTS up to
        // MPU_STALL_DUTY_CEILING with no confirmed motion. This means the
        // motors genuinely cannot move the chassis (mechanically stuck,
        // battery critically depleted, etc) -- NOT ordinary sag, since
        // ordinary sag would have been absorbed by the ramp already.
        // Caller's responsibility to stop motors, per mpu_stall_ramp()'s
        // contract -- it doesn't know which motors/directions to stop.
        motor_stop();
        uart_print_str("STALL FAULT: no motion after max ramp attempts, motors stopped.");
        uart_println();
        return;
    }

    uart_print_str("Forward confirmed at duty=");
    uart_print_int((int16_t)confirmed_duty);
    uart_println();
    // Motors are already commanded at confirmed_duty by mpu_stall_ramp()
    // itself -- no need to call motor_forward() again here.
}

int main(void) {
    watchdog_boot_safe();

    usart_init(9600);
    motor_init();
    i2c_init(100000);
    mpu6050_init(); // wakes the MPU6050 -- must run before any accel/gyro read

    watchdog_init();

    uart_println();
    uart_print_str("=== Stall ramp test ===");
    uart_println();
    uart_print_str("Keep rover STATIONARY and level for calibration...");
    uart_println();
    _delay_ms(500);

    // Axis 0=X placeholder per header's notes -- confirm empirically which
    // axis reads a clear jolt for this chassis's actual mounting, same way
    // Z was confirmed as yaw for the gyro.
    mpu_stall_calibrate(0, &g_stall_calib);

    uart_print_str("Calibrated: baseline=");
    uart_print_int(g_stall_calib.baseline);
    uart_print_str(" threshold=");
    uart_print_int(g_stall_calib.threshold);
    uart_println();

    uart_print_str("Starting forward segment in 2s...");
    uart_println();
    for (uint16_t i = 0; i < 200; i++) { // 2s in 10ms chunks, watchdog is 1s
        watchdog_pet();
        _delay_ms(10);
    }

    start_forward_segment();

    // Let it run a moment so the ramp's effect (or the fault stop) is
    // visible, then halt -- this is a bench test, not a full drive loop.
    for (uint16_t i = 0; i < 300; i++) {
        watchdog_pet();
        _delay_ms(10);
    }
    motor_stop();

    while (1) {
        watchdog_pet();
        _delay_ms(100);
    }
}
