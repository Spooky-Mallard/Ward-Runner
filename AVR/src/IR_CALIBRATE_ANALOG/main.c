#define F_CPU 16000000UL
#include "drivers/ir_line_analog.h"
#include "drivers/uart_print.h"
#include <avr/io.h>
#include <util/delay.h>

#define CAL_WINDOW_MS 3000
#define SAMPLE_MS 20

static void print_readings(const char *label, uint16_t l, uint16_t m, uint16_t r) {
    uart_print_str(label);
    uart_print_str(" L=");
    uart_print_int((int16_t)l);
    uart_print_str(" M=");
    uart_print_int((int16_t)m);
    uart_print_str(" R=");
    uart_print_int((int16_t)r);
    uart_println();
}

// Samples all 3 channels for CAL_WINDOW_MS, printing live readings, and
// returns the per-channel average over that window.
static void sample_window(const char *label, uint16_t *avg_l, uint16_t *avg_r, uint16_t *avg_m) {
    uint32_t sum_l = 0, sum_m = 0, sum_r = 0;
    uint16_t count = 0;

    for (uint16_t elapsed = 0; elapsed < CAL_WINDOW_MS; elapsed += SAMPLE_MS) {
        uint16_t l = ir_read_adc(IR_LEFT_ADC_CH);
        uint16_t m = ir_read_adc(IR_MID_ADC_CH);
        uint16_t r = ir_read_adc(IR_RIGHT_ADC_CH);
        sum_l += l;
        sum_m += m;
        sum_r += r;
        count++;
        print_readings(label, l, m, r);
        _delay_ms(SAMPLE_MS);
    }

    *avg_l = (uint16_t)(sum_l / count);
    *avg_m = (uint16_t)(sum_m / count);
    *avg_r = (uint16_t)(sum_r / count);
}

// No watchdog here on purpose: this is an open-ended, human-in-the-loop
// calibration session (moving the sensor between two surfaces on cue), not
// something that should race a 1s WDT timeout.
int main(void) {
    usart_init(9600);
    ir_line_analog_init();

    uart_println();
    uart_print_str("=== IR analog calibration ===");
    uart_println();
    uart_print_str("Raw values print continuously below. 0=darkest/most IR absorbed, 1023=brightest.");
    uart_println();

    uart_println();
    uart_print_str(">>> place sensors over BARE SURFACE now <<<");
    uart_println();
    uint16_t surf_l, surf_m, surf_r;
    sample_window("surface", &surf_l, &surf_r, &surf_m);

    uart_println();
    uart_print_str(">>> now place sensors over TAPE <<<");
    uart_println();
    uint16_t tape_l, tape_m, tape_r;
    sample_window("tape", &tape_l, &tape_r, &tape_m);

    uint16_t thresh_l = (uint16_t)((surf_l + tape_l) / 2);
    uint16_t thresh_m = (uint16_t)((surf_m + tape_m) / 2);
    uint16_t thresh_r = (uint16_t)((surf_r + tape_r) / 2);

    uart_println();
    uart_print_str("=== results ===");
    uart_println();
    print_readings("surface avg", surf_l, surf_m, surf_r);
    print_readings("tape avg   ", tape_l, tape_m, tape_r);
    print_readings("threshold  ", thresh_l, thresh_m, thresh_r);
    uart_println();
    uart_print_str("Hardcode these three threshold values into LINE_FOLLOW/main.c");
    uart_println();

    // Keep printing live raw values afterward so the thresholds above can be
    // sanity-checked against fresh readings without re-running calibration.
    while (1) {
        uint16_t l = ir_read_adc(IR_LEFT_ADC_CH);
        uint16_t m = ir_read_adc(IR_MID_ADC_CH);
        uint16_t r = ir_read_adc(IR_RIGHT_ADC_CH);
        print_readings("live", l, m, r);
        _delay_ms(150);
    }
}
