// I2C bus scanner — confirms wiring + finds device address(es) over UART.
// Flash this, open serial monitor at 9600, power-cycle/reset the board.
// Prints every address that ACKs. Nothing printed after "Scan done" = no
// device is responding at all (wiring, power, or bus fault, not software).
#define F_CPU 16000000UL
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include "drivers/i2c.h"
#include <util/delay.h>

int main(void) {
    usart_init(9600);
    _delay_ms(500); // let the LCD/other I2C devices finish power-on reset
    i2c_init(100000);

    uart_print_str("I2C scan starting...\r\n");

    uint8_t found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
        uint8_t status = i2c_start((uint8_t)((addr << 1) | 0)); // write direction
        i2c_stop();
        if (status == 0) {
            uart_print_str("Found device at 0x");
            // print hex manually, uart_print_int is decimal-only
            const char hex[] = "0123456789ABCDEF";
            usart_send_byte((uint8_t)hex[(addr >> 4) & 0x0F]);
            usart_send_byte((uint8_t)hex[addr & 0x0F]);
            uart_println();
            found++;
        }
        _delay_ms(5);
    }

    uart_print_str("Scan done. Devices found: ");
    uart_print_int((int16_t)found);
    uart_println();

    while (1) {
        // idle forever, scan already printed
    }
}
