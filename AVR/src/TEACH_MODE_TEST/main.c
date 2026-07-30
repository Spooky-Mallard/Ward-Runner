#define F_CPU 16000000UL
#include "../graph.h"
#include "../marker.h"
#include "../ui.h"
#include "drivers/i2c.h"
#include "drivers/ir_line.h"
#include "drivers/motor.h"
#include "drivers/mpu6050.h"
#include "drivers/timer_ms.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include "drivers/watchdog.h"
#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/delay.h>

// Phase 6 proving ground: combines phases 1/3/4/5 (storage + marker + graph
// + UI) plus manual drive control -- no autonomous line-following yet,
// since teach mode's manual UP/DOWN drive doesn't need it. Proves the full
// teach-mode flow end-to-end against a real 2-3 junction test track:
// junctions log correctly to EEPROM, armHeadings look sane, and a computed
// route between two taught junctions is correct.
//
// Storage backend is internal EEPROM (eeprom_storage.h, via graph.h), not
// SD -- SD proved too hard to guarantee reliable power/timing for on this
// build's shared, unregulated supply.
//
// This is also where the teach-mode junction-arrival handler (described in
// the plan's Section 7 prose but not yet coded anywhere) gets its first
// concrete implementation.

#define JUNCTION_DEBOUNCE_LOOPS 5 // consecutive all-3-active loop iterations before "arrived"
#define TEACH_DRIVE_SPEED 180
#define LINE_SPEED 200

static float g_gyro_bias_z = 0.0f;
static uint32_t g_last_heading_sample_ms = 0;
static float g_leg_heading_accum = 0.0f; // signed running heading since last reference point

// Continuously integrates SIGNED heading change (unlike turn_to_angle_gyro,
// which accumulates unsigned magnitude for a single discrete pivot). Call
// once per main-loop iteration while driving a leg, so gentle line-follow
// steering wobble nets out correctly over the whole leg by the time the
// next junction is reached, exactly as a discrete pivot would if the same
// net reorientation happened all at once.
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

// --- Junction-arrival debounce (reused pattern from LINE_FOLLOW_GYRO,
// which the user confirmed was structurally sound even though that
// sketch's search-based turn recovery was rejected). ---
static uint8_t g_all_active_count = 0;

static uint8_t junction_arrival_update(uint8_t l, uint8_t m, uint8_t r) {
    if (l && m && r) {
        g_all_active_count++;
        if (g_all_active_count == JUNCTION_DEBOUNCE_LOOPS)
            return 1; // fires once per arrival
    } else {
        g_all_active_count = 0;
    }
    return 0;
}

// --- Teach-mode junction-arrival handler ---
// On arrival: if the decoded marker ID is new (blank record in EEPROM, all
// arms ARM_UNSET), log it as a new junction and a new arm on the PREVIOUS
// junction, writing the armHeading captured since the last reference point
// on BOTH ends of the edge (undirected graph -- brief §8). If the ID is
// already known, this is a "new leg into a known junction" case (a second
// or further arm arriving at the same physical junction from a different
// direction) -- same armHeading-recording logic, applied as an additional
// arm slot.
static void teach_handle_junction_arrival(uint8_t decoded_id, uint8_t marker_ok) {
    motor_stop();

    if (!marker_ok) {
        uart_print_str("!! Junction reached but marker did not decode -- fault, halting drive.");
        uart_println();
        ui_show_status("Marker fault", "at junction");
        ui.state = UI_SETTINGS_MENU; // bail out of teach drive back to a safe menu state
        return;
    }

    int16_t heading_delta =
        (int16_t)(g_leg_heading_accum +
                  (g_leg_heading_accum >= 0 ? 0.5f : -0.5f)); // round to nearest degree

    Junction cur;
    uint8_t cur_is_new =
        (eeprom_storage_read_junction(decoded_id, &cur) != EEPROM_OK) ||
        (cur.numArms == 0 && cur.destJunction[0] == ARM_UNSET && cur.destJunction[1] == ARM_UNSET);

    if (ui.teach_prev_junction_id == 0xFF) {
        // First junction crossed this teach session -- nothing to link back
        // to yet. Just ensure it exists in EEPROM (arm 0 = "the direction we
        // continue from here", filled in on the NEXT arrival).
        if (cur_is_new) {
            memset(&cur, 0, sizeof(cur));
            cur.id = decoded_id;
            cur.numArms = 0;
            for (uint8_t a = 0; a < MAX_ARMS; a++) {
                cur.destJunction[a] = ARM_UNSET;
                cur.destArm[a] = ARM_UNSET;
            }
            eeprom_storage_write_junction(decoded_id, &cur);
            uart_print_str("First junction of session: id=");
            uart_print_int((int16_t)decoded_id);
            uart_print_str(" (recorded, no edge yet)");
            uart_println();
        }
        ui.teach_new_junction_id = decoded_id;
        ui_show_status("New junction", "OK to continue");
        ui.state = UI_TEACH_NEW_JUNCTION_PROMPT;
        ui.teach_prev_junction_id = decoded_id;
        ui.teach_prev_exit_arm = 0; // arm 0 reserved as this junction's reference arm
        teach_heading_reset();
        return;
    }

    // We have a previous junction -- this arrival completes a leg. Record
    // the new arm on THIS junction pointing back at teach_prev_junction_id,
    // and symmetrically add/confirm the matching arm on the PREVIOUS
    // junction pointing at this one (undirected graph, both ends written).
    if (cur_is_new) {
        memset(&cur, 0, sizeof(cur));
        cur.id = decoded_id;
        cur.numArms = 0;
        for (uint8_t a = 0; a < MAX_ARMS; a++) {
            cur.destJunction[a] = ARM_UNSET;
            cur.destArm[a] = ARM_UNSET;
        }
        for (uint8_t e = 0; e < MAX_ARMS; e++)
            for (uint8_t x = 0; x < MAX_ARMS; x++) cur.turn[e][x] = TURN_UNSET;
    }

    uint8_t new_arm = cur.numArms;
    if (new_arm >= MAX_ARMS) {
        uart_print_str("!! Junction already has MAX_ARMS taught, cannot add another.");
        uart_println();
        return;
    }
    cur.destJunction[new_arm] = ui.teach_prev_junction_id;
    cur.destArm[new_arm] = ui.teach_prev_exit_arm;
    cur.numArms++;
    eeprom_storage_write_junction(decoded_id, &cur);

    Junction prev;
    if (eeprom_storage_read_junction(ui.teach_prev_junction_id, &prev) == EEPROM_OK) {
        prev.destJunction[ui.teach_prev_exit_arm] = decoded_id;
        prev.destArm[ui.teach_prev_exit_arm] = new_arm;
        // The pivot is performed at the PREVIOUS junction (arrive, turn,
        // then drive), so it is stored there as turn[entry][exit] -- see
        // Junction.turn in graph.h.
        if (ui.teach_prev_entry_arm != ARM_UNSET && ui.teach_prev_entry_arm < MAX_ARMS &&
            ui.teach_prev_exit_arm < MAX_ARMS) {
            prev.turn[ui.teach_prev_entry_arm][ui.teach_prev_exit_arm] = heading_delta;
        }
        if (ui.teach_prev_exit_arm >= prev.numArms)
            prev.numArms = (uint8_t)(ui.teach_prev_exit_arm + 1);
        eeprom_storage_write_junction(ui.teach_prev_junction_id, &prev);
    }
    ui.teach_prev_entry_arm = new_arm;

    uart_print_str("Leg logged: J");
    uart_print_int((int16_t)ui.teach_prev_junction_id);
    uart_print_str(" arm");
    uart_print_int((int16_t)ui.teach_prev_exit_arm);
    uart_print_str(" -> J");
    uart_print_int((int16_t)decoded_id);
    uart_print_str(" arm");
    uart_print_int((int16_t)new_arm);
    uart_print_str(" heading_delta=");
    uart_print_int(heading_delta);
    uart_println();

    ui_show_status("Leg logged", "OK to continue");
    ui.state = UI_TEACH_LEG_LOGGED;

    // Ready to continue driving onward from here: next leg's reference arm
    // on this junction is whichever new arm the technician drives out via
    // next -- for this simple test we always continue via arm (new_arm+1)
    // if present, else arm 0 (loops back); a fuller UI would ask.
    ui.teach_prev_junction_id = decoded_id;
    ui.teach_prev_exit_arm = new_arm; // simplification for this proving-ground test
    teach_heading_reset();
}

int main(void) {
    watchdog_boot_safe();

    usart_init(9600);
    motor_init();
    ir_line_init();

    i2c_init(100000);
    mpu6050_init();
    lcd_init();

    // No SD-card-style init/settle-delay needed: internal EEPROM is part of
    // the ATmega328P itself, always ready.

    timer_ms_init();
    sei();
    _delay_ms(100);

    g_gyro_bias_z = mpu6050_calibrate_bias_z(200);

    watchdog_init();
    ui_init();

    uart_println();
    uart_print_str("=== Teach mode integration test ===");
    uart_println();

    // UP=forward, DOWN=reverse (manual drive during TEACH_MODE_DRIVE only,
    // driven directly here rather than through ui.h's button dispatch,
    // since ui.h's UP is reserved for the long-press-into-Settings gesture
    // in every OTHER state; teach-drive repurposes it while active).
    ui.state = UI_TEACH_MODE_DRIVE;
    ui.teach_prev_junction_id = 0xFF;
    ui_show_status("Teach: driving", "UP/DN OK=stop");
    teach_heading_reset();

    uint8_t last_l = 0, last_m = 0, last_r = 0;
    marker_state_t last_marker_state = MARKER_STATE_IDLE;

    while (1) {
        watchdog_pet();
        uint8_t l = ir_left_active();
        uint8_t m = ir_mid_active();
        uint8_t r = ir_right_active();

        // Verbose sensor trace: only prints on an actual change, so it
        // doesn't flood UART every 20ms while sensors are steady.
        if (l != last_l || m != last_m || r != last_r) {
            uart_print_str("sensors L=");
            uart_print_int((int16_t)l);
            uart_print_str(" M=");
            uart_print_int((int16_t)m);
            uart_print_str(" R=");
            uart_print_int((int16_t)r);
            uart_println();
            last_l = l; last_m = m; last_r = r;
        }

        uint16_t btn_adc_raw = 0;
        (void)btn_adc_raw;
        uint8_t btn = ui_read_button_();

        if (ui.state == UI_TEACH_MODE_DRIVE) {
            teach_heading_integrate_step();
            marker_update(l, m, r);

            // Marker state machine trace: shows START detection, direction,
            // and DONE/failure so a fault at arrival can be traced back to
            // exactly what the decoder saw (or didn't) along the way.
            if (marker_dec.state != last_marker_state) {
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
                last_marker_state = marker_dec.state;
            }

            uint8_t arrived = junction_arrival_update(l, m, r);

            if (marker_is_idle()) {
                if (btn == BTN_ADC_UP)
                    motor_forward(TEACH_DRIVE_SPEED);
                else if (btn == BTN_ADC_DOWN)
                    motor_reverse(TEACH_DRIVE_SPEED);
                else
                    motor_stop();
            } else {
                // Mid-marker-decode: keep moving at TEACH_DRIVE_SPEED (the
                // same speed the human was already manually driving at via
                // UP), not LINE_SPEED -- using the autonomous cruise speed
                // here caused a real, confirmed-on-hardware sudden speed
                // jump the instant decode started, with no way to slow back
                // down via button release until the marker session ended.
                if (m)
                    motor_forward(TEACH_DRIVE_SPEED);
            }

            if (arrived) {
                // Snapshot the marker's result NOW, before
                // teach_handle_junction_arrival()/marker_reset() below can
                // change it -- this is the exact state that caused the
                // fault-or-not decision, not a stale later read.
                uart_print_str(">>> junction arrival debounced. marker_dec.state=");
                uart_print_int((int16_t)marker_dec.state);
                uart_print_str(" (0=IDLE 1=DECODING 2=DONE) bits_collected=");
                uart_print_int((int16_t)marker_dec.bits_collected);
                uart_println();

                uint8_t marker_ok = marker_has_result();
                uint8_t id = marker_ok ? marker_get_id() : 0xFF;
                teach_handle_junction_arrival(id, marker_ok);
                marker_reset();
                last_marker_state = MARKER_STATE_IDLE;
            }

            if (btn == BTN_ADC_OK) {
                motor_stop();
                ui_show_status("Teach paused", "CANCEL=exit");
            }
            if (btn == BTN_ADC_CANCEL) {
                motor_stop();
                uart_print_str("Teach session ended.");
                uart_println();

                // Exercise BFS against whatever was just taught, if at
                // least 2 junctions exist.
                if (ui.teach_prev_junction_id != 0xFF &&
                    ui.teach_new_junction_id != ui.teach_prev_junction_id) {
                    uint8_t path[MAX_JUNCTIONS];
                    uint8_t path_len = 0;
                    uint8_t found = bfs_find_route(ui.teach_new_junction_id,
                                                   ui.teach_prev_junction_id, path, &path_len);
                    uart_print_str("bfs_find_route(");
                    uart_print_int((int16_t)ui.teach_new_junction_id);
                    uart_print_str(",");
                    uart_print_int((int16_t)ui.teach_prev_junction_id);
                    uart_print_str("): found=");
                    uart_print_int((int16_t)found);
                    uart_print_str(" len=");
                    uart_print_int((int16_t)path_len);
                    uart_println();
                }

                ui_show_status("Teach ended", "see UART log");
                while (1)
                    _delay_ms(1000);
            }
        }

        _delay_ms(20);
    }
}
