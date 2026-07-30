#define F_CPU 16000000UL
#include "../marker.h"
#include "drivers/ir_line.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include <avr/io.h>
#include <util/delay.h>

// Phase 3 proving ground: bring up marker.h against real IR sensor reads
// (no motor/gyro dependencies -- the robot can be manually rolled by hand
// over a taped test marker for this test). Narrates the decode as it
// happens: START reached, each bit as it's read, END reached, final ID.
//
// No watchdog: human-supervised bench test.

int main(void) {
    usart_init(9600);
    ir_line_init();

    uart_println();
    uart_print_str("=== Marker decode test ===");
    uart_println();
    uart_print_str("Roll robot by hand over a taped marker, either direction.");
    uart_println();
    uart_print_str("Expect (worked example, ID=23): forward tape order R L R L L L,");
    uart_println();
    uart_print_str("framed by START=LLR / END=RRL.");
    uart_println();

    marker_state_t last_state = MARKER_STATE_IDLE;
    uint8_t last_bits_collected = 0;

    while (1) {
        uint8_t l = ir_left_active();
        uint8_t m = ir_mid_active();
        uint8_t r = ir_right_active();

        marker_update(l, m, r);

        // START reached: IDLE -> DECODING
        if (last_state == MARKER_STATE_IDLE && marker_dec.state == MARKER_STATE_DECODING) {
            uart_print_str(">>> START sequence reached, direction=");
            uart_print_str(marker_direction() == 1 ? "forward" : "backward");
            uart_print_str(" -- reading bits...");
            uart_println();
            last_bits_collected = 0;
        }

        // Each bit as it's collected, printed the instant bits_collected
        // increments (still mid-DECODING, before the END check consumes it).
        if (marker_dec.state == MARKER_STATE_DECODING &&
            marker_dec.bits_collected > last_bits_collected) {
            last_bits_collected = marker_dec.bits_collected;
            uart_print_str("    bit ");
            uart_print_int((int16_t)last_bits_collected);
            uart_print_str("/");
            uart_print_int((int16_t)MARKER_ID_BITS);
            uart_print_str(" read -- buffer so far = 0b");
            for (int8_t b = (int8_t)last_bits_collected - 1; b >= 0; b--) {
                uart_print_str((marker_dec.bit_buffer >> b) & 0x01 ? "1" : "0");
            }
            uart_println();
        }

        // END reached + fully decoded: DECODING -> DONE
        if (last_state == MARKER_STATE_DECODING && marker_dec.state == MARKER_STATE_DONE) {
            uart_print_str(">>> END sequence reached. decoded_id=");
            uart_print_int((int16_t)marker_get_id());
            uart_print_str(" direction=");
            uart_print_str(marker_direction() == 1 ? "forward" : "backward");
            uart_println();
            marker_reset();
            last_state = MARKER_STATE_IDLE;
            _delay_ms(5);
            continue;
        }

        last_state = marker_dec.state;
        _delay_ms(5); // fast poll -- tab events are brief, don't want to miss an edge
    }
}
