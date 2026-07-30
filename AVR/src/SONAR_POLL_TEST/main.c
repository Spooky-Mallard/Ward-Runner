#define F_CPU 16000000UL
#include "../sonar_poll.h"
#include "drivers/motor.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include "drivers/watchdog.h"
#include <avr/io.h>
#include <util/delay.h>

// Phase 2 proving ground: the riskiest, most novel piece of the plan is
// "sonar_poll.h never disturbs motor.h's Timer1 PWM configuration." This
// sketch runs the motors continuously at a fixed duty cycle while polling
// sonar_distance_cm_blocking() on an interval, so a duty-cycle glitch would
// be audible/visible (motor speed change) and the printed distance readings
// prove the poll itself is functioning. If this sketch runs the motors at a
// steady, unchanging speed indefinitely while distance readings keep
// updating, the Timer1-safety fix is validated.

#define TEST_SPEED 180
#define POLL_INTERVAL_MS 200

static inline void delay_ms_petted(uint16_t ms) {
    for (uint16_t i = 0; i < ms / 10; i++) {
        _delay_ms(10);
        watchdog_pet();
    }
}

int main(void) {
    watchdog_boot_safe();

    usart_init(9600);
    motor_init();
    sonar_init();

    watchdog_init();

    uart_println();
    uart_print_str("=== Sonar poll / motor Timer1 safety test ===");
    uart_println();
    uart_print_str("Motors run continuously at fixed speed; distance polled every 200ms.");
    uart_println();
    uart_print_str("Watch for: motor speed staying steady (no glitch) while readings update.");
    uart_println();

    motor_forward(TEST_SPEED);

    uint16_t elapsed_since_poll = 0;
    while (1) {
        delay_ms_petted(10);
        elapsed_since_poll += 10;

        if (elapsed_since_poll >= POLL_INTERVAL_MS) {
            elapsed_since_poll = 0;
            uint16_t dist = sonar_distance_cm_blocking();
            uart_print_str("dist_cm=");
            if (dist == 0xFFFF) {
                uart_print_str("(timeout)");
            } else {
                uart_print_int((int16_t)dist);
            }
            uart_print_str(" OCR1A=");
            uart_print_int((int16_t)OCR1A);
            uart_print_str(" OCR1B=");
            uart_print_int((int16_t)OCR1B);
            uart_println();
        }
    }
}
