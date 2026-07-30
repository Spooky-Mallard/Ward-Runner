// Button resistor-ladder calibration — prints raw ADC (0-1023) from A3
// continuously. Press each button one at a time, note the settled raw
// value, hardcode into ui.h's BTN_THRESH_* constants as midpoints between
// adjacent buttons' values. Idle (no button) should read near 1023.
#define F_CPU 16000000UL
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include <avr/io.h>
#include <util/delay.h>

#define BTN_ADC_CHANNEL 3 // A3/ADC3/PC3

static void adc_init(void) {
    ADMUX = (1 << REFS0); // AVCC reference, right-adjusted
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // /128
}

static uint16_t adc_read(void) {
    ADMUX = (uint8_t)((ADMUX & 0xF0) | (BTN_ADC_CHANNEL & 0x0F));
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}

int main(void) {
    usart_init(9600);
    adc_init();

    uart_println();
    uart_print_str("=== Button ladder calibration (A3) ===");
    uart_println();
    uart_print_str("Press and hold each button one at a time, note the raw value.");
    uart_println();
    uart_print_str("Idle (nothing pressed) should read near 1023.");
    uart_println();

    while (1) {
        uint16_t raw = adc_read();
        uart_print_str("raw=");
        uart_print_int((int16_t)raw);
        uart_println();
        _delay_ms(150);
    }
}
