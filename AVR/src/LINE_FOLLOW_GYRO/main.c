#define F_CPU 16000000UL

#include "drivers/i2c.h"
#include "drivers/ir_line.h"
#include "drivers/motor.h"
#include "drivers/mpu6050.h"
#include "drivers/timer_ms.h"
#include "drivers/turn_gyro.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include "drivers/watchdog.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdint.h>
#include <util/delay.h>

#define LINE_SPEED 200
#define TURN_ANGLE_JUNCTION 90    // degrees to turn at a junction
#define SEARCH_STEP_ANGLE 10      // degrees to turn per search step
#define MAX_SEARCH_ANGLE 90       // max angle to search in one direction before trying the other
#define ADVANCE_AFTER_TURN_MS 200 // forward time after junction turn to clear it
#define LOST_TIMEOUT_MS 100       // time before treating as line lost
#define JUNCTION_TIMEOUT_MS 50    // time before treating as junction

typedef enum { STATE_FOLLOW, STATE_TURN_JUNCTION, STATE_SEARCH } state_t;

static uint8_t last_curve_direction = 0; // 1 = left, 2 = right, 0 = unknown

static inline void delay_ms_petted(uint16_t ms) {
    for (uint16_t i = 0; i < ms / 10; i++) {
        _delay_ms(10);
        watchdog_pet();
    }
}

// Check if the centre sensor is on the line (good enough to resume)
static inline uint8_t line_acquired(void) { return ir_mid_active(); }

int main(void) {
    watchdog_boot_safe();

    // Init all peripherals
    usart_init(9600);
    motor_init();
    ir_line_init();
    i2c_init(100000);
    mpu6050_init();
    timer_ms_init();
    sei();
    _delay_ms(100);

    // Calibrate gyro bias (robot must be still)
    float gyro_bias_z = mpu6050_calibrate_bias_z(200);
    uart_print_str("Gyro bias Z = ");
    uart_print_float(gyro_bias_z, 3);
    uart_println();

    watchdog_init();

    state_t state = STATE_FOLLOW;
    uint32_t lost_start_ms = 0;
    uint32_t junction_start_ms = 0;
    uint8_t all_active_prev = 0;
    uint8_t all_inactive_prev = 0;

    while (1) {
        uint8_t l = ir_left_active();
        uint8_t m = ir_mid_active();
        uint8_t r = ir_right_active();
        watchdog_pet();

        // Track last curve direction (only when one side is active)
        if (l && !r) {
            last_curve_direction = 1; // left
        } else if (r && !l) {
            last_curve_direction = 2; // right
        }

        uint8_t all_active = l && m && r;
        uint8_t all_inactive = !l && !m && !r;

        switch (state) {
        case STATE_FOLLOW:
            // Normal line following
            if (!m && l && r) {
                // Should not happen for a single line; go forward
                motor_forward(LINE_SPEED);
            } else if (l && !r) {
                // Line drifted left -> steer left
                motor_a_stop();
                motor_b_forward(LINE_SPEED);
            } else if (r && !l) {
                // Line drifted right -> steer right
                motor_a_forward(LINE_SPEED);
                motor_b_stop();
            } else if (m) {
                // Centered
                motor_forward(LINE_SPEED);
            } else {
                // Neither side nor middle – wait for timeout to decide
            }

            // Check for junction (all sensors active)
            if (all_active) {
                if (!all_active_prev) {
                    junction_start_ms = timer_ms_now();
                }
                all_active_prev = 1;
                if ((uint32_t)(timer_ms_now() - junction_start_ms) >= JUNCTION_TIMEOUT_MS) {
                    state = STATE_TURN_JUNCTION;
                    motor_stop();
                    uart_print_str("Junction detected, turning 90°\r\n");
                }
            } else {
                all_active_prev = 0;
            }

            // Check for line lost (all sensors inactive)
            if (all_inactive) {
                if (!all_inactive_prev) {
                    lost_start_ms = timer_ms_now();
                }
                all_inactive_prev = 1;
                if ((uint32_t)(timer_ms_now() - lost_start_ms) >= LOST_TIMEOUT_MS) {
                    state = STATE_SEARCH;
                    motor_stop();
                    uart_print_str("Line lost, searching...\r\n");
                }
            } else {
                all_inactive_prev = 0;
            }
            break;

        case STATE_TURN_JUNCTION: {
            // Determine turn direction
            int8_t dir = 1; // clockwise
            if (last_curve_direction == 1)
                dir = -1; // counter-clockwise
            else if (last_curve_direction == 2)
                dir = 1;

            // Perform the gyro turn
            turn_to_angle_gyro(TURN_ANGLE_JUNCTION, dir, gyro_bias_z);

            // Move forward a short distance to clear the junction
            motor_forward(LINE_SPEED);
            delay_ms_petted(ADVANCE_AFTER_TURN_MS);
            motor_stop();

            // Return to FOLLOW
            state = STATE_FOLLOW;
            // Reset timers to avoid immediate re‑trigger
            lost_start_ms = 0;
            junction_start_ms = 0;
            all_active_prev = 0;
            all_inactive_prev = 0;
            break;
        }

        case STATE_SEARCH: {
            // Incremental search: turn by SEARCH_STEP_ANGLE in the direction
            // of last curve, then check for line.
            int8_t dir = 1; // clockwise
            if (last_curve_direction == 1)
                dir = -1;
            else if (last_curve_direction == 2)
                dir = 1;

            float total_turned = 0.0f;
            uint8_t found = 0;
            uint8_t direction_tried = 0; // 0 = first direction, 1 = opposite

            while (!found && total_turned < MAX_SEARCH_ANGLE) {
                // Turn one step
                turn_to_angle_gyro(SEARCH_STEP_ANGLE, dir, gyro_bias_z);
                total_turned += SEARCH_STEP_ANGLE;

                // Check if line is now visible (centre sensor active)
                if (line_acquired()) {
                    found = 1;
                    uart_print_str("Line found after ");
                    uart_print_float(total_turned, 1);
                    uart_print_str("°\r\n");
                    break;
                }

                // If we've turned too far without success, try the opposite direction
                if (total_turned >= MAX_SEARCH_ANGLE && !found && direction_tried == 0) {
                    // Reverse direction: turn back to original angle, then go the other way
                    // We need to return to starting orientation (turn back total_turned)
                    turn_to_angle_gyro(total_turned, -dir, gyro_bias_z); // rotate back
                    total_turned = 0;
                    dir = -dir; // opposite direction
                    direction_tried = 1;
                    uart_print_str("Trying opposite direction\r\n");
                }
            }

            // If still not found, we give up and stop
            if (!found) {
                uart_print_str("Search failed, stopping\r\n");
                motor_stop();
            } else {
                // Line found – return to FOLLOW
                state = STATE_FOLLOW;
            }

            // Reset timers
            lost_start_ms = 0;
            junction_start_ms = 0;
            all_active_prev = 0;
            all_inactive_prev = 0;
            break;
        }
        }

        _delay_ms(10);
    }
}
