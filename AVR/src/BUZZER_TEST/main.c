#define F_CPU 16000000UL
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/delay.h>

// Buzzer bring-up on D7/PD7, isolated from the rest of the firmware.
//
// The combined build drives the piezo from a Timer2 CTC interrupt and gets
// nothing audible, while Arduino's tone() on the same pin and the same
// wiring plays music. Rather than keep guessing at the difference, this
// sketch walks up through four drive methods from the crudest to the most
// like tone(), announcing each over UART. Whichever one you can HEAR
// identifies where the real firmware goes wrong:
//
//   TEST 1  blocking software toggle, no timer, no interrupts at all.
//           If this is silent the problem is not the timer -- it is the
//           pin, the wiring, or the device.
//   TEST 2  frequency sweep, still blocking. A piezo disc has a sharp
//           mechanical resonance (often 2-4kHz) and can be nearly
//           inaudible away from it, so a fixed 2500Hz guess may simply be
//           the wrong note for this element.
//   TEST 3  Timer2 CTC + ISR -- exactly what the real driver does. If 1
//           and 2 sound but this does not, the fault is in the timer
//           setup or the interrupt, not the hardware.
//   TEST 4  Timer2 hardware toggle on OC2A. NOTE this is pin D11/PB3, NOT
//           D7 -- OC2A is the only pin Timer2 can drive directly, with no
//           software involved at all. Only useful as a control: if D11
//           sounds and D7 never does, the ISR path is at fault.
//
// Wiring: piezo between D7 and GND for tests 1-3; move it to D11 for
// test 4 if you get that far.

#define BUZZ_DDR  DDRD
#define BUZZ_PORT PORTD
#define BUZZ_BIT  PD7

// --- TEST 3 state: ISR-driven toggle -------------------------------------
static volatile uint8_t isr_active = 0;

ISR(TIMER2_COMPA_vect) {
    if (isr_active) BUZZ_PORT ^= (1 << BUZZ_BIT);
}

// Blocking square wave, generated purely in software. half_us is half the
// period, so the tone is 500000/half_us Hz.
static void beep_blocking(uint16_t half_us, uint16_t cycles) {
    for (uint16_t i = 0; i < cycles; i++) {
        BUZZ_PORT |= (1 << BUZZ_BIT);
        for (uint16_t u = 0; u < half_us; u++) _delay_us(1);
        BUZZ_PORT &= (uint8_t)~(1 << BUZZ_BIT);
        for (uint16_t u = 0; u < half_us; u++) _delay_us(1);
    }
    BUZZ_PORT &= (uint8_t)~(1 << BUZZ_BIT);
}

static void banner(const char *s) {
    uart_println();
    uart_print_str(s);
    uart_println();
    _delay_ms(400);
}

int main(void) {
    usart_init(9600);

    BUZZ_DDR |= (1 << BUZZ_BIT);
    BUZZ_PORT &= (uint8_t)~(1 << BUZZ_BIT);

    uart_println();
    uart_print_str("=== Buzzer bring-up test (D7/PD7) ===");
    uart_println();
    uart_print_str("Listen after each announcement. Report which ones you hear.");
    uart_println();
    _delay_ms(1500);

    while (1) {
        // --- TEST 1: crude software toggle, no timer, no interrupts ------
        // 2500Hz => 200us half-period. If the pin and piezo are sound this
        // MUST make a noise; nothing here can be misconfigured.
        banner("TEST 1: software toggle @ 2500Hz, 1 second");
        beep_blocking(200, 2500);
        _delay_ms(800);

        // --- TEST 2: sweep, to find the element's resonance --------------
        // Steps roughly 500Hz -> 5kHz. A piezo disc is far louder at its
        // resonant frequency than anywhere else; if exactly one step in
        // this sweep is audible, that step is the frequency to use.
        banner("TEST 2: sweep 500Hz -> 5kHz (listen for a loud spot)");
        {
            static const uint16_t half_us_steps[] = {1000, 500, 333, 250, 200, 166, 142, 125, 111, 100};
            for (uint8_t s = 0; s < sizeof(half_us_steps) / sizeof(half_us_steps[0]); s++) {
                uint16_t half_us = half_us_steps[s];
                uint16_t hz = (uint16_t)(500000UL / half_us);
                uart_print_str("  step ");
                uart_print_int((int16_t)hz);
                uart_print_str(" Hz");
                uart_println();
                // ~300ms per step regardless of frequency
                beep_blocking(half_us, (uint16_t)(150000UL / half_us));
                _delay_ms(150);
            }
        }
        _delay_ms(800);

        // --- TEST 3: Timer2 CTC + ISR (what the real driver does) --------
        // /64 prescaler => 250kHz timebase. OCR2A=49 gives a 5kHz compare
        // rate, and one toggle per compare is a 2500Hz square wave.
        banner("TEST 3: Timer2 CTC + ISR @ 2500Hz, 1 second");
        TCCR2A = (1 << WGM21);
        TCCR2B = (1 << CS22); // /64 on Timer2
        OCR2A = 49;
        TCNT2 = 0;
        isr_active = 1;
        TIMSK2 |= (1 << OCIE2A);
        sei();
        _delay_ms(1000);
        isr_active = 0;
        TIMSK2 &= (uint8_t)~(1 << OCIE2A);
        BUZZ_PORT &= (uint8_t)~(1 << BUZZ_BIT);
        _delay_ms(800);

        // --- TEST 4: hardware toggle on OC2A -- D11/PB3, NOT D7 ----------
        // No software in the loop at all: the timer drives the pin itself.
        // Move the piezo to D11 to hear this one. It is a control test --
        // if D11 sounds while D7 never does, the problem is the ISR path
        // rather than the timer or the element.
        banner("TEST 4: hardware OC2A toggle -- MOVE PIEZO TO D11/PB3");
        DDRB |= (1 << PB3);
        TCCR2A = (1 << WGM21) | (1 << COM2A0); // CTC + toggle OC2A on match
        TCCR2B = (1 << CS22);
        OCR2A = 49;
        TCNT2 = 0;
        _delay_ms(2000);
        TCCR2A = (1 << WGM21); // stop driving the pin
        PORTB &= (uint8_t)~(1 << PB3);

        banner("--- cycle complete, repeating in 3s ---");
        _delay_ms(3000);
    }
}
