#define F_CPU 16000000UL
#include "drivers/i2c.h"
#include "drivers/motor.h"
#include "drivers/mpu6050.h"
#include "drivers/timer_ms.h"
#include "drivers/turn_gyro.h"
#include "drivers/watchdog.h"
#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/delay.h>

#define FORWARD_MS 1000
#define REVERSE_MS 500
#define TEST_SPEED 200

// Delays >1s (the WDT timeout) in the main loop, so the watchdog stays
// serviced instead of tripping on ordinary drive/pause blocks.
static inline void delay_ms_petted(uint16_t ms) {
    for (uint16_t i = 0; i < ms / 10; i++) {
        _delay_ms(10);
        watchdog_pet();
    }
}

int main(void) {
    watchdog_boot_safe(); // must be first: avoids boot-loop if a WDT reset just happened

    usart_init(9600); // <-- new: must init before any uart_print_* call
    motor_init();
    i2c_init(100000); // <-- was missing: enables TWI at 100kHz
    mpu6050_init();   // <-- was missing: wakes sensor + sets gyro range
    timer_ms_init();  // Timer0 1ms tick, used by turn_to_angle_gyro for real dt
    sei();            // enable global interrupts so the Timer0 ISR fires
    _delay_ms(100);   // let sensor settle after wake, before first read

    // Robot must be still here — calibrates out the resting bias (~-1.5 to -2 dps
    // observed) so it doesn't compound into accumulated_angle during every turn.
    float gyro_bias_z = mpu6050_calibrate_bias_z(200);

    watchdog_init(); // arm now that init is done

    delay_ms_petted(2000);

    while (1) {
        motor_forward(TEST_SPEED);
        delay_ms_petted(FORWARD_MS);
        motor_stop();

        delay_ms_petted(1000);

        turn_to_angle_gyro(90, 1, gyro_bias_z); // pets the watchdog internally each sample

        delay_ms_petted(
            1000); // pause before loop repeats — otherwise it turns continuously forever
    }
}
