#define F_CPU 16000000UL
#include "drivers/i2c.h"
#include "drivers/mpu6050.h"
#include "drivers/timer_ms.h"
#include "drivers/uart_print.h"
#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/delay.h>

int main(void) {
    usart_init(9600); // match this baud in Serial Monitor's dropdown
    i2c_init(100000);
    uint8_t init_err = mpu6050_init();
    timer_ms_init();
    sei();

    _delay_ms(100); // let sensor settle after wake

    uart_print_str("init_err=");
    uart_print_int(init_err);
    uart_println();

    uint8_t cfg_reg = 0xFF; // sentinel: stays 0xFF if the read itself fails
    uint8_t cfg_err = mpu6050_read_gyro_config_reg(&cfg_reg);
    uart_print_str("GYRO_CONFIG read_err=");
    uart_print_int(cfg_err);
    uart_print_str(" value=0x");
    uart_print_int(cfg_reg); // decimal is fine for diagnosis; 0 = +-250dps as expected
    uart_println();

    // Robot must be still here — measure resting bias before any hand motion.
    float gyro_bias_z = mpu6050_calibrate_bias_z(200);
    uart_print_str("gyro_bias_z=");
    uart_print_float(gyro_bias_z, 3);
    uart_println();

    // CALIBRATION TEST: free-running integration, same formula as turn_gyro.h's
    // turn_to_angle_gyro(), but never stops. Mark a physical start orientation,
    // rotate the sensor by hand through a KNOWN angle (e.g. exactly 360 deg),
    // mark the end, and compare that real angle to the "accum" printed here.
    // dt is measured from timer_ms_now(), not assumed — a fixed-10ms assumption
    // previously ignored real I2C+UART time per iteration (~30-50ms), which was
    // the actual root cause of undercounting angle, not a sensor sensitivity bug.
    float accum = 0.0f;
    uint32_t last_ms = timer_ms_now();

    while (1) {
        float dps;
        uint8_t ok = (mpu6050_read_gyro_z_dps(&dps) == 0);

        uint32_t now_ms = timer_ms_now();
        uint16_t dt_ms = (uint16_t)(now_ms - last_ms);
        last_ms = now_ms;

        if (ok) {
            float corrected_dps = dps - gyro_bias_z;
            float abs_dps = (corrected_dps < 0 ? -corrected_dps : corrected_dps);
            accum += abs_dps * ((float)dt_ms / 1000.0f);

            uart_print_str("dps=");
            uart_print_float(dps, 2);
            uart_print_str(" dt=");
            uart_print_int((int16_t)dt_ms);
            uart_print_str(" accum=");
            uart_print_float(accum, 2);
        } else {
            uart_print_str("READ FAILED");
        }

        uart_print_str(" t=");
        uart_print_int((int16_t)(now_ms % 30000)); // wraps every 30s so it stays in int16 range
        uart_println();
    }
}
