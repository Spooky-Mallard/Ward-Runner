#define F_CPU 16000000UL
#include "drivers/ir_line.h"
#include "drivers/uart_print.h"
#include <avr/io.h>
#include <util/delay.h>

// No watchdog here on purpose: calibration is an open-ended, human-in-the-loop
// pot-tuning session (turning each sensor's onboard trimmer while watching this
// printout), not something that should race a 1s WDT timeout.
int main(void) {
    usart_init(9600);
    ir_line_init();

    while (1) {
        uart_print_str("L=");
        uart_print_int(ir_left_active());
        uart_print_str(" M=");
        uart_print_int(ir_mid_active());
        uart_print_str(" R=");
        uart_print_int(ir_right_active());
        uart_println();

        _delay_ms(150);
    }
}
