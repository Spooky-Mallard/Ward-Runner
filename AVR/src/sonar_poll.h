#pragma once
// Timer1-safe HC-SR04 replacement for this project only.
//
// drivers/hcsr04.h uses Timer1's input-capture unit (ICP1/TIMER1_CAPT_vect)
// for precise echo timing, and drivers/motor.h uses Timer1 in Fast-PWM mode
// for motor speed control — both reconfigure TCCR1A/TCCR1B wholesale, so
// they cannot coexist. Worse, hcsr04.h's "blocking" convenience function is
// not actually standalone: it depends on hcsr04_init() having armed the
// input-capture interrupt, so even the blocking call would silently break
// motor PWM the moment hcsr04_init() runs. This file sidesteps the whole
// problem by bit-banging TRIG and busy-waiting on ECHO's raw pin level
// (PINB read), never touching TCCR1A/TCCR1B — safe to use alongside
// motor.h. Same TRIG/ECHO pins as hcsr04.h (PD6/PB0), so no rewiring.
//
// Trade-off: busy-wait polling blocks the CPU for the pulse duration
// (~worst case ~38ms), so callers must poll on an interval (e.g. every
// 200ms), not every main-loop iteration.

#include <avr/io.h>
#include <util/delay.h>
#include <stdint.h>

#define SONAR_TRIG_DDR  DDRD
#define SONAR_TRIG_PORT PORTD
#define SONAR_TRIG_BIT  PD6
#define SONAR_ECHO_DDR  DDRB
#define SONAR_ECHO_PIN  PINB
#define SONAR_ECHO_BIT  PB0

static inline void sonar_init(void) {
    SONAR_TRIG_DDR |= (1 << SONAR_TRIG_BIT);
    SONAR_TRIG_PORT &= (uint8_t)~(1 << SONAR_TRIG_BIT);
    SONAR_ECHO_DDR &= (uint8_t)~(1 << SONAR_ECHO_BIT); // input, no pull-up needed (driven signal)
}

// Returns distance in cm, or 0xFFFF on timeout (no echo / out of range).
// Blocking, ~<40ms worst case at max sensor range (~6.5m).
static inline uint16_t sonar_distance_cm_blocking(void) {
    SONAR_TRIG_PORT |= (1 << SONAR_TRIG_BIT);
    _delay_us(10);
    SONAR_TRIG_PORT &= (uint8_t)~(1 << SONAR_TRIG_BIT);

    uint16_t timeout = 0;
    while (!(SONAR_ECHO_PIN & (1 << SONAR_ECHO_BIT))) {
        if (++timeout > 3000) return 0xFFFF; // ~30ms, no rising edge seen
        _delay_us(10);
    }

    uint32_t pulse_us = 0;
    while (SONAR_ECHO_PIN & (1 << SONAR_ECHO_BIT)) {
        _delay_us(10);
        pulse_us += 10;
        if (pulse_us > 38000UL) return 0xFFFF; // out of range
    }

    return (uint16_t)(pulse_us / 58UL);
}
