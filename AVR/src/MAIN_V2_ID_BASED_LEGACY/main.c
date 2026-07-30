// Historical reference only -- the ID-decode-based delivery algorithm this
// file implements was replaced by counting-based navigation (see the
// top-level src/main.c). eeprom_storage.h's route storage functions were
// renamed/reshaped (eeprom_storage_read_route/write_route ->
// eeprom_storage_read_turnplan/write_turnplan) for the new approach, so
// this file no longer compiles against the current headers as-is -- kept
// for reading/diffing, not as a buildable sketch.
#define F_CPU 16000000UL
#include "../graph.h"
#include "../marker.h"
#include "../sonar_poll.h"
#include "../ui.h"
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
#include <string.h>
#include <util/delay.h>

#define LINE_SPEED_DEFAULT 210
#define JUNCTION_DEBOUNCE_LOOPS 5
#define OBSTACLE_DISTANCE_CM 15
#define SONAR_POLL_INTERVAL_MS 200

static uint8_t g_line_speed = LINE_SPEED_DEFAULT;
static uint8_t g_slow_steer_speed;
static uint8_t g_scan_speed;
static uint8_t g_teach_drive_speed;

static Junction s_junction_scratch;
static char s_lcd_line1[17];
static char s_lcd_line2[17];
static char s_lcd_numbuf[8];
static GraphHeader s_hdr_scratch;
static uint8_t s_route_path_scratch[MAX_JUNCTIONS];
static char s_destname_scratch[DEST_NAME_LEN];

static void recompute_derived_speeds(void) {
    g_slow_steer_speed = (uint8_t)(((uint16_t)g_line_speed * 180) / 210);
    g_scan_speed        = (uint8_t)(((uint16_t)g_line_speed * 190) / 210);
    g_teach_drive_speed = (uint8_t)(((uint16_t)g_line_speed * 160) / 210);
}

uint8_t ui_hook_get_base_speed(void) {
    uint8_t saved = eeprom_storage_read_base_speed();
    return (saved == EEPROM_BASE_SPEED_UNSET) ? LINE_SPEED_DEFAULT : saved;
}

void ui_hook_set_base_speed(uint8_t speed) {
    eeprom_storage_write_base_speed(speed);
    g_line_speed = speed;
    recompute_derived_speeds();
}

typedef enum { TRACK_CENTER, TRACK_LEFT, TRACK_RIGHT } TrackHistory;
static TrackHistory g_last_active = TRACK_CENTER;

static float g_gyro_bias_z = 0.0f;

static uint8_t g_route[MAX_JUNCTIONS];
static uint8_t g_route_len = 0;
static uint8_t g_route_idx = 0;

static uint8_t g_current_junction_id = 0xFF;
static uint8_t g_entry_arm = 0xFF;

static uint8_t g_all_active_count = 0;

static uint8_t junction_arrival_update(uint8_t l, uint8_t m, uint8_t r) {
    if (l && m && r) {
        g_all_active_count++;
        if (g_all_active_count == JUNCTION_DEBOUNCE_LOOPS) return 1;
    } else {
        g_all_active_count = 0;
    }
    return 0;
}

static void line_follow_step(uint8_t l, uint8_t m, uint8_t r) {
    if (!l && !m && !r) {
        motor_forward(g_slow_steer_speed);
        g_last_active = TRACK_CENTER;
    } else if (!m && l && r) {
        motor_forward(g_line_speed);
        g_last_active = TRACK_CENTER;
    } else if (l && !r) {
        motor_a_forward(g_line_speed);
        motor_b_forward(g_slow_steer_speed);
        g_last_active = TRACK_RIGHT;
    } else if (r && !l) {
        motor_a_forward(g_slow_steer_speed);
        motor_b_forward(g_line_speed);
        g_last_active = TRACK_LEFT;
    } else if (l && m && r) {
        if (g_last_active == TRACK_LEFT) {
            motor_a_reverse(g_scan_speed);
            motor_b_forward(g_scan_speed);
        } else if (g_last_active == TRACK_RIGHT) {
            motor_a_forward(g_scan_speed);
            motor_b_reverse(g_scan_speed);
        } else {
            motor_forward(g_slow_steer_speed);
        }
    }
}

static uint32_t g_last_heading_sample_ms = 0;
static float g_leg_heading_accum = 0.0f;

static void teach_heading_integrate_step(void) {
    float dps;
    uint8_t ok = (mpu6050_read_gyro_z_dps(&dps) == 0);
    uint32_t now_ms = timer_ms_now();
    uint16_t dt_ms = (uint16_t)(now_ms - g_last_heading_sample_ms);
    g_last_heading_sample_ms = now_ms;
    if (ok) {
        float corrected_dps = dps - g_gyro_bias_z;
        g_leg_heading_accum += corrected_dps * ((float)dt_ms / 1000.0f);
    }
}

static void teach_heading_reset(void) {
    g_leg_heading_accum = 0.0f;
    g_last_heading_sample_ms = timer_ms_now();
}

static void teach_hdr_note_new_junction(void) {
    if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK) return;
    if (s_hdr_scratch.junctionCount >= MAX_JUNCTIONS) return;
    s_hdr_scratch.junctionCount++;
    eeprom_storage_write_header(&s_hdr_scratch);
}

static uint8_t g_teach_pending_junction_id = 0xFF;

static void teach_handle_junction_arrival(uint8_t decoded_id, uint8_t marker_ok) {
    motor_stop();

    if (!marker_ok) {
        uart_print_str("!! Teach: junction reached but marker did not decode.");
        uart_println();
        ui_show_status("Marker fault", "CANCEL to exit");
        return;
    }

    uint8_t cur_exists = (eeprom_storage_read_junction(decoded_id, &s_junction_scratch) == EEPROM_OK);
    uint8_t cur_is_new = !cur_exists || (s_junction_scratch.numArms == 0);

    if (cur_is_new) {
        memset(&s_junction_scratch, 0, sizeof(s_junction_scratch));
        s_junction_scratch.id = decoded_id;
        s_junction_scratch.numArms = 0;
        s_junction_scratch.name[0] = 'J'; s_junction_scratch.name[1] = '-';
        utoa(decoded_id, &s_junction_scratch.name[2], 10);
        for (uint8_t a = 0; a < MAX_ARMS; a++) { s_junction_scratch.destJunction[a] = ARM_UNSET; s_junction_scratch.destArm[a] = ARM_UNSET; }
        eeprom_storage_write_junction(decoded_id, &s_junction_scratch);
        teach_hdr_note_new_junction();
    }

    uint8_t cur_num_arms = s_junction_scratch.numArms;
    g_teach_pending_junction_id = decoded_id;

    if (ui.teach_prev_junction_id == 0xFF) {
        ui.teach_new_junction_id = decoded_id;

        uart_print_str("Teach: first junction of session, id=");
        uart_print_int((int16_t)decoded_id);
        uart_println();

        utoa(decoded_id, s_lcd_numbuf, 10);
        strcpy(s_lcd_line2, "id=");
        strcat(s_lcd_line2, s_lcd_numbuf);
        strcat(s_lcd_line2, " OK=continue");
        ui_show_status("New junction", s_lcd_line2);

        ui.state = UI_TEACH_NEW_JUNCTION_PROMPT;
        ui.teach_prev_junction_id = decoded_id;
        ui.teach_prev_exit_arm = 0;
        g_teach_pending_junction_id = 0xFF;
        return;
    }

    if (cur_num_arms >= MAX_ARMS) {
        uart_print_str("!! Teach: junction already has MAX_ARMS taught.");
        uart_println();
        ui_show_status("Junction full", "CANCEL to exit");
        g_teach_pending_junction_id = 0xFF;
        return;
    }

    uart_print_str("Teach: arrived id=");
    uart_print_int((int16_t)decoded_id);
    uart_print_str(", OK to start pivot measurement");
    uart_println();

    utoa(decoded_id, s_lcd_numbuf, 10);
    strcpy(s_lcd_line2, "id=");
    strcat(s_lcd_line2, s_lcd_numbuf);
    strcat(s_lcd_line2, " OK=start");
    ui_show_status("Arrived", s_lcd_line2);

    ui.state = UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT;
}

static void teach_start_turn_measure(void) {
    teach_heading_reset();
    ui.state = UI_TEACH_TURN_MEASURE;
    ui_show_status("Pivot now", "OK when done");
    uart_print_str("Teach: pivot window started");
    uart_println();
}

static void teach_finish_turn_measure(void) {
    int16_t heading_delta = (int16_t)(g_leg_heading_accum + (g_leg_heading_accum >= 0 ? 0.5f : -0.5f));
    uint8_t decoded_id = g_teach_pending_junction_id;

    if (eeprom_storage_read_junction(decoded_id, &s_junction_scratch) != EEPROM_OK) {
        uart_print_str("!! Teach: pending junction vanished from EEPROM.");
        uart_println();
        ui_show_status("Internal error", "CANCEL to exit");
        return;
    }

    uint8_t new_arm = s_junction_scratch.numArms;
    s_junction_scratch.armHeading[new_arm] = heading_delta;
    s_junction_scratch.destJunction[new_arm] = ui.teach_prev_junction_id;
    s_junction_scratch.destArm[new_arm] = ui.teach_prev_exit_arm;
    s_junction_scratch.numArms++;
    eeprom_storage_write_junction(decoded_id, &s_junction_scratch);

    if (eeprom_storage_read_junction(ui.teach_prev_junction_id, &s_junction_scratch) == EEPROM_OK) {
        s_junction_scratch.destJunction[ui.teach_prev_exit_arm] = decoded_id;
        s_junction_scratch.destArm[ui.teach_prev_exit_arm] = new_arm;
        if (ui.teach_prev_exit_arm >= s_junction_scratch.numArms) s_junction_scratch.numArms = (uint8_t)(ui.teach_prev_exit_arm + 1);
        eeprom_storage_write_junction(ui.teach_prev_junction_id, &s_junction_scratch);
    }

    uart_print_str("Leg logged: J");
    uart_print_int((int16_t)ui.teach_prev_junction_id);
    uart_print_str(" arm"); uart_print_int((int16_t)ui.teach_prev_exit_arm);
    uart_print_str(" -> J"); uart_print_int((int16_t)decoded_id);
    uart_print_str(" arm"); uart_print_int((int16_t)new_arm);
    uart_print_str(" heading_delta="); uart_print_int(heading_delta);
    uart_println();

    strcpy(s_lcd_line1, "J");
    utoa(ui.teach_prev_junction_id, s_lcd_numbuf, 10);
    strcat(s_lcd_line1, s_lcd_numbuf);
    strcat(s_lcd_line1, "->J");
    utoa(decoded_id, s_lcd_numbuf, 10);
    strcat(s_lcd_line1, s_lcd_numbuf);
    strcat(s_lcd_line1, " a");
    utoa(new_arm, s_lcd_numbuf, 10);
    strcat(s_lcd_line1, s_lcd_numbuf);

    strcpy(s_lcd_line2, "deg=");
    itoa(heading_delta, s_lcd_numbuf, 10);
    strcat(s_lcd_line2, s_lcd_numbuf);

    ui_show_status(s_lcd_line1, s_lcd_line2);
    ui.state = UI_TEACH_LEG_LOGGED;

    ui.teach_prev_junction_id = decoded_id;
    ui.teach_prev_exit_arm = new_arm;
    g_teach_pending_junction_id = 0xFF;
    teach_heading_reset();
}

static void delivery_handle_junction_arrival(uint8_t decoded_id, uint8_t marker_ok) {
    motor_stop();

    if (!marker_ok) {
        uart_print_str("!! Delivery: marker did not decode at junction.");
        uart_println();
        ui_show_status("Marker fault", "halted");
        ui.state = UI_INTERRUPTED;
        return;
    }

    if (decoded_id != g_current_junction_id) {
        uart_print_str("!! Delivery: expected J");
        uart_print_int((int16_t)g_current_junction_id);
        uart_print_str(" but marker read J");
        uart_print_int((int16_t)decoded_id);
        uart_println();
        ui_show_status("Route mismatch", "halted");
        ui.state = UI_INTERRUPTED;
        return;
    }

    if (g_route_idx + 1 >= g_route_len) {
        motor_stop();
        ui.state = UI_ARRIVED_CONFIRM;
        ui_show_arrived_confirm();
        return;
    }

    if (eeprom_storage_read_junction(g_current_junction_id, &s_junction_scratch) != EEPROM_OK) {
        uart_print_str("!! Delivery: SD read failed at junction.");
        uart_println();
        ui_show_status("SD fault", "halted");
        ui.state = UI_INTERRUPTED;
        return;
    }

    uint8_t next_id = g_route[g_route_idx + 1];
    uint8_t exit_arm = find_exit_arm(&s_junction_scratch, next_id);
    if (exit_arm == 0xFF) {
        uart_print_str("!! Delivery: no arm to next route hop -- graph/route mismatch.");
        uart_println();
        ui_show_status("Route fault", "halted");
        ui.state = UI_INTERRUPTED;
        return;
    }

    int16_t turn_deg = resolve_turn_degrees(&s_junction_scratch, g_entry_arm, exit_arm);
    uint16_t target_degrees = (uint16_t)(turn_deg < 0 ? -turn_deg : turn_deg);
    int8_t direction = (turn_deg < 0) ? -1 : 1;

    uart_print_str("Turning at J"); uart_print_int((int16_t)g_current_junction_id);
    uart_print_str(" entry_arm="); uart_print_int((int16_t)g_entry_arm);
    uart_print_str(" exit_arm="); uart_print_int((int16_t)exit_arm);
    uart_print_str(" turn_deg="); uart_print_int(turn_deg);
    uart_println();

    turn_to_angle_gyro(target_degrees, direction, g_gyro_bias_z);

    g_entry_arm = s_junction_scratch.destArm[exit_arm];
    g_current_junction_id = next_id;
    g_route_idx++;
}

void ui_hook_get_time_ms(uint32_t *out) { *out = timer_ms_now(); }

void ui_hook_stop_motors(void) { motor_stop(); }

void ui_hook_stop_and_interrupt(void) {
    motor_stop();
}

void ui_hook_resume_motors(void) {
}

void ui_hook_enter_teach_drive(void) {
    teach_heading_reset();
}

void ui_hook_start_leg(void) {
    uint8_t junction_id, arm_idx;
    if (eeprom_storage_read_destname(ui.selected[ui.current_leg], s_destname_scratch, &junction_id, &arm_idx) != EEPROM_OK) {
        uart_print_str("!! start_leg: destname read failed.");
        uart_println();
        ui.state = UI_INTERRUPTED;
        return;
    }

    if (eeprom_storage_read_route(ui.selected[ui.current_leg], g_route, &g_route_len) != EEPROM_OK || g_route_len == 0) {
        uart_print_str("!! start_leg: no precomputed route for this destination -- run Compute Routes first.");
        uart_println();
        ui_show_status("No route", "run Compute Routes");
        ui.state = UI_INTERRUPTED;
        return;
    }

    g_route_idx = 0;
    g_current_junction_id = g_route[0];
    g_entry_arm = 0;

    ui_show_status("From: Home", s_destname_scratch);
    motor_forward(g_line_speed);
}

uint8_t ui_hook_compute_all_routes(void) {
    if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK) return 0;

    uint8_t all_ok = 1;
    uint8_t dest_count = s_hdr_scratch.destCount;
    for (uint8_t d = 0; d < dest_count; d++) {
        watchdog_pet();

        uint8_t junction_id, arm_idx;
        if (eeprom_storage_read_destname(d, s_destname_scratch, &junction_id, &arm_idx) != EEPROM_OK) { all_ok = 0; continue; }

        uint8_t path_len = 0;
        uint8_t found = bfs_find_route(s_hdr_scratch.homeJunctionId, junction_id, s_route_path_scratch, &path_len);
        if (!found) { all_ok = 0; continue; }

        if (eeprom_storage_write_route(d, s_route_path_scratch, path_len) != EEPROM_OK) all_ok = 0;
    }
    return all_ok;
}

void ui_hook_erase_site(void) {
    eeprom_storage_format();
}

uint8_t ui_hook_get_junction_count(void) {
    return (eeprom_storage_read_header(&s_hdr_scratch) == EEPROM_OK) ? s_hdr_scratch.junctionCount : 0;
}

uint8_t ui_hook_add_destination(uint8_t junction_id) {
    if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK) return 0;
    if (s_hdr_scratch.destCount >= MAX_DESTINATIONS) return 0;

    uint8_t idx = s_hdr_scratch.destCount;
    memset(s_destname_scratch, 0, sizeof(s_destname_scratch));
    s_destname_scratch[0] = 'D'; s_destname_scratch[1] = 'e'; s_destname_scratch[2] = 's'; s_destname_scratch[3] = 't';
    s_destname_scratch[4] = (char)('1' + idx);
    s_destname_scratch[5] = '\0';

    if (eeprom_storage_write_destname(idx, s_destname_scratch, junction_id, 0) != EEPROM_OK) return 0;

    s_hdr_scratch.destCount = (uint8_t)(idx + 1);
    if (eeprom_storage_write_header(&s_hdr_scratch) != EEPROM_OK) return 0;

    ui.dest_count = s_hdr_scratch.destCount;
    memcpy(ui.dest_names[idx], s_destname_scratch, DEST_NAME_LEN);
    return 1;
}

void ui_hook_teach_start_turn(void) { teach_start_turn_measure(); }
void ui_hook_teach_finish_turn(void) { teach_finish_turn_measure(); }

int main(void) {
    watchdog_boot_safe();

    usart_init(9600);
    motor_init();
    ir_line_init();
    sonar_init();

    i2c_init(100000);
    mpu6050_init();
    lcd_init();

    timer_ms_init();
    sei();
    _delay_ms(100);

    g_gyro_bias_z = mpu6050_calibrate_bias_z(200);

    g_line_speed = ui_hook_get_base_speed();
    recompute_derived_speeds();

    watchdog_init();
    ui_init();

    uart_println();
    uart_print_str("=== Ward Runner combined firmware ===");
    uart_println();

    uint8_t graph_ok = (eeprom_storage_read_header(&s_hdr_scratch) == EEPROM_OK);
    if (!graph_ok) {
        uart_print_str("EEPROM graph header missing/invalid -- treating as unformatted, not a fault.");
        uart_println();
        uart_print_str("Use Settings -> Configure New Site to format, or Settings -> Name Junctions to teach.");
        uart_println();
        ui.dest_count = 0;
    } else {
        ui.dest_count = s_hdr_scratch.destCount;
        for (uint8_t d = 0; d < s_hdr_scratch.destCount && d < UI_MAX_DEST; d++) {
            uint8_t jid, aidx;
            eeprom_storage_read_destname(d, ui.dest_names[d], &jid, &aidx);
        }
    }

    ui_show_hello();
    uint8_t hello_started = 0;
    uint32_t hello_start_ms = 0;

    uint32_t last_sonar_poll_ms = 0;

    while (1) {
        watchdog_pet();
        uint8_t l = ir_left_active();
        uint8_t m = ir_mid_active();
        uint8_t r = ir_right_active();

        ui_poll_buttons();

        if (ui.state == UI_HELLO) {
            if (!hello_started) { hello_start_ms = timer_ms_now(); hello_started = 1; }
            if (timer_ms_now() - hello_start_ms > 2000) {
                ui.state = UI_DEST_MENU;
                ui_show_dest_menu();
            }
        } else {
            hello_started = 0;
        }

        if (ui.state == UI_RUNNING) {
            marker_update(l, m, r);
            uint8_t arrived = junction_arrival_update(l, m, r);

            if (marker_is_idle()) {
                line_follow_step(l, m, r);
            } else if (m) {
                motor_forward(g_line_speed);
            }

            uint32_t now = timer_ms_now();
            if (now - last_sonar_poll_ms >= SONAR_POLL_INTERVAL_MS) {
                last_sonar_poll_ms = now;
                uint16_t dist = sonar_distance_cm_blocking();
                if (dist != 0xFFFF && dist < OBSTACLE_DISTANCE_CM) {
                    motor_stop();
                    ui_hook_stop_and_interrupt();
                    ui.state = UI_INTERRUPTED;
                    ui_show_interrupted();
                }
            }

            if (arrived) {
                uint8_t marker_ok = marker_has_result();
                uint8_t id = marker_ok ? marker_get_id() : 0xFF;
                delivery_handle_junction_arrival(id, marker_ok);
                marker_reset();
                if (ui.state == UI_RUNNING) motor_forward(g_line_speed);
            }
        } else if (ui.state == UI_TEACH_MODE_DRIVE) {
            teach_heading_integrate_step();

            static uint8_t s_trace_last_l = 0, s_trace_last_m = 0, s_trace_last_r = 0;
            static marker_state_t s_trace_last_marker_state = MARKER_STATE_IDLE;
            if (l != s_trace_last_l || m != s_trace_last_m || r != s_trace_last_r) {
                uart_print_str("sensors L=");
                uart_print_int((int16_t)l);
                uart_print_str(" M=");
                uart_print_int((int16_t)m);
                uart_print_str(" R=");
                uart_print_int((int16_t)r);
                uart_println();
                s_trace_last_l = l; s_trace_last_m = m; s_trace_last_r = r;
            }

            marker_update(l, m, r);

            if (marker_dec.state != s_trace_last_marker_state) {
                uart_print_str("  marker_state -> ");
                switch (marker_dec.state) {
                    case MARKER_STATE_IDLE: uart_print_str("IDLE"); break;
                    case MARKER_STATE_DECODING:
                        uart_print_str("DECODING dir=");
                        uart_print_int((int16_t)marker_direction());
                        break;
                    case MARKER_STATE_DONE:
                        uart_print_str("DONE id=");
                        uart_print_int((int16_t)marker_get_id());
                        break;
                }
                uart_println();
                s_trace_last_marker_state = marker_dec.state;
            }

            uint8_t arrived = junction_arrival_update(l, m, r);
            if (arrived) {
                uart_print_str(">>> junction arrival debounced. marker_dec.state=");
                uart_print_int((int16_t)marker_dec.state);
                uart_print_str(" (0=IDLE 1=DECODING 2=DONE) bits_collected=");
                uart_print_int((int16_t)marker_dec.bits_collected);
                uart_println();
                s_trace_last_marker_state = MARKER_STATE_IDLE;
            }

            uint8_t btn = ui.btn_debounced;
            static uint8_t s_teach_paused_shown = 0;
            if (btn == BTN_ADC_UP) {
                motor_forward(g_teach_drive_speed);
                if (s_teach_paused_shown) ui_show_status("Teach: driving", "UP/DN OK=stop");
                s_teach_paused_shown = 0;
            } else if (btn == BTN_ADC_DOWN) {
                motor_reverse(g_teach_drive_speed);
                if (s_teach_paused_shown) ui_show_status("Teach: driving", "UP/DN OK=stop");
                s_teach_paused_shown = 0;
            }
            else if (btn == BTN_ADC_OK) {
                motor_stop();
                if (!s_teach_paused_shown) {
                    ui_show_status("Teach paused", "CANCEL=exit");
                    s_teach_paused_shown = 1;
                }
            } else { motor_stop(); s_teach_paused_shown = 0; }

            if (arrived) {
                uint8_t marker_ok = marker_has_result();
                uint8_t id = marker_ok ? marker_get_id() : 0xFF;
                teach_handle_junction_arrival(id, marker_ok);
                marker_reset();
            }

            if (btn == BTN_ADC_CANCEL) {
                motor_stop();
                ui.state = UI_SETTINGS_MENU;
                ui_show_settings_menu();
            }
        }

        _delay_ms(10);
    }
}
