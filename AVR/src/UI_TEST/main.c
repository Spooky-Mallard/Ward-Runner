#define F_CPU 16000000UL
#include "../ui.h"
#include "drivers/i2c.h"
#include "drivers/timer_ms.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/delay.h>

// Phase 5 proving ground: bring up ui.h alone against lcd_i2c.h + the
// resistor-ladder button read, no motors engaged at all. Isolates "did the
// port introduce a UI bug" from "did the driving logic introduce a bug" --
// menu navigation, long-press-for-Settings, and screen transitions should
// match sketch_jul13a's behavior exactly.
//
// Hook stubs below print to UART instead of doing real motor/SD/gyro work,
// since this test has none of those subsystems wired up.

void ui_hook_stop_motors(void) { uart_print_str("[hook] stop_motors"); uart_println(); }
void ui_hook_start_leg(void) { uart_print_str("[hook] start_leg"); uart_println(); }
void ui_hook_turn_and_start_next_leg(void) { uart_print_str("[hook] turn_and_start_next_leg"); uart_println(); }
void ui_hook_resume_motors(void) { uart_print_str("[hook] resume_motors"); uart_println(); }
void ui_hook_stop_and_interrupt(void) { uart_print_str("[hook] stop_and_interrupt"); uart_println(); }
void ui_hook_enter_teach_drive(void) { uart_print_str("[hook] enter_teach_drive"); uart_println(); }
uint8_t ui_hook_compute_all_routes(void) { uart_print_str("[hook] compute_all_routes"); uart_println(); return 1; }
void ui_hook_erase_site(void) { uart_print_str("[hook] erase_site"); uart_println(); }
void ui_hook_get_time_ms(uint32_t *out) { *out = timer_ms_now(); }

// Added when the linker demanded them (ui.h's Set Speed and Name
// Destinations flows call these unconditionally, not just when reached
// through button presses -- earlier stubbing pass missed these two).
static uint8_t s_fake_base_speed = 200;
static uint8_t s_fake_speed_level = 3;
uint8_t ui_hook_get_base_speed(void) { return s_fake_base_speed; }
uint8_t ui_hook_get_speed_level(void) { return s_fake_speed_level; }
void ui_hook_set_base_speed(uint8_t level) {
    s_fake_speed_level = level;
    s_fake_base_speed = (uint8_t)(170 + (uint16_t)level * 8);
    uart_print_str("[hook] set_base_speed level="); uart_print_int((int16_t)level); uart_println();
}
uint8_t ui_hook_get_junction_count(void) { return 2; } // matches this test's 2 fake destinations
uint8_t ui_hook_add_destination(uint8_t j) {
    uart_print_str("[hook] add_destination j="); uart_print_int((int16_t)j); uart_println();
    return 1;
}
void ui_hook_teach_start_turn(void) { uart_print_str("[hook] teach_start_turn"); uart_println(); }
void ui_hook_teach_finish_turn(void) { uart_print_str("[hook] teach_finish_turn"); uart_println(); }
void ui_hook_delivery_turn_done(void) { uart_print_str("[hook] delivery_turn_done"); uart_println(); }
void ui_hook_delete_destination(uint8_t dest_idx) {
    uart_print_str("[hook] delete_destination idx="); uart_print_int((int16_t)dest_idx); uart_println();
}
void ui_hook_teach_junction_picked(void) { uart_print_str("[hook] teach_junction_picked cursor="); uart_print_int((int16_t)ui.teach_pick_cursor); uart_println(); }
void ui_hook_teach_pass_through_picked(void) { uart_print_str("[hook] teach_pass_through_picked cursor="); uart_print_int((int16_t)ui.teach_pass_cursor); uart_println(); }

int main(void) {
    usart_init(9600);
    i2c_init(100000);
    lcd_init();
    ui_init();
    timer_ms_init();
    sei();

    uart_println();
    uart_print_str("=== UI test (no motors) ===");
    uart_println();
    uart_print_str("Buttons via resistor ladder on A3. Watch LCD + UART hook logs.");
    uart_println();

    // Seed a couple of fake destination names so DEST_MENU has something
    // to show (in the real build these come from eeprom_storage_read_destname).
    ui.dest_count = 2;
    strncpy(ui.dest_names[0], "WardA", DEST_NAME_LEN);
    strncpy(ui.dest_names[1], "Pharm", DEST_NAME_LEN);

    ui_show_hello();

    uint8_t last_state = 0xFF;
    while (1) {
        ui_poll_buttons();

        if ((uint8_t)ui.state != last_state) {
            uart_print_str("ui.state -> ");
            uart_print_int((int16_t)ui.state);
            uart_println();
            last_state = (uint8_t)ui.state;
        }

        // Original sketch's HELLO -> DEST_MENU auto-advance after 2s
        static uint32_t hello_start = 0;
        static uint8_t hello_started = 0;
        if (ui.state == UI_HELLO) {
            if (!hello_started) { hello_start = timer_ms_now(); hello_started = 1; }
            if (timer_ms_now() - hello_start > 2000) {
                ui.state = UI_DEST_MENU;
                ui_show_dest_menu();
            }
        } else {
            hello_started = 0;
        }

        _delay_ms(20);
    }
}
