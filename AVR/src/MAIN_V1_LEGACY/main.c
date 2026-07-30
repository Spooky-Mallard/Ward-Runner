// Historical reference only -- this was the comment-free ID-decode-based
// rewrite that fixed the SRAM/stack-overflow bug (predates counting-based
// navigation). eeprom_storage.h's route storage was later renamed/reshaped
// for the counting approach (see src/MAIN_V2_ID_BASED_LEGACY and the
// current top-level src/main.c), so this file no longer links against the
// current headers -- kept for reading/diffing, not as a buildable sketch.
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

// Ward Runner combined firmware: line-following (from LINE_FOLLOW, proven
// on real hardware) + junction marker decode (marker.h) + gyro turn
// execution at junctions (armHeading lookup via graph.h + turn_gyro.h) +
// taught-graph BFS routing (graph.h) + internal-EEPROM-backed storage
// (eeprom_storage.h, replacing the project's original SD-over-SPI storage
// after SD proved too hard to guarantee reliable power/timing for) +
// the full LCD/button UI including teach mode (ui.h). See
// docs/superpowers/... design doc / project plan for the full rationale.

// Base speed is now user-settable at runtime (Settings -> Set Speed),
// stored in EEPROM -- see eeprom_storage_read/write_base_speed() and
// ui_hook_get/set_base_speed() below. LINE_SPEED_DEFAULT is only the
// fallback used the very first time (EEPROM_BASE_SPEED_UNSET). The other
// speeds (SLOW_STEER, SCAN, TEACH_DRIVE) scale proportionally off whatever
// the current base is, so setting one number tunes the whole robot instead
// of needing several hand-tuned constants -- this replaces the earlier
// accelerometer-based auto-ramp attempt (mpu_stall_ramp.h), which was never
// actually wired into this combined build and, in the standalone sketch it
// WAS wired into, proved unreliable in practice (confirmed on hardware:
// "automatically changing speed just doesn't work").
#define LINE_SPEED_DEFAULT 210
#define JUNCTION_DEBOUNCE_LOOPS 5
#define OBSTACLE_DISTANCE_CM 15
#define SONAR_POLL_INTERVAL_MS 200

static uint8_t g_line_speed = LINE_SPEED_DEFAULT;
static uint8_t g_slow_steer_speed;
static uint8_t g_scan_speed;
static uint8_t g_teach_drive_speed;

// Derives the other three speeds from g_line_speed using the same ratios
// as the original hardcoded constants (180/210, 190/210, 160/210), so
// changing the base speed keeps the relative feel of steering/scan/teach
// speeds consistent instead of them drifting out of proportion.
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

// --- Debounced button read for teach-mode manual driving ---
// Confirmed on hardware: UI_TEACH_MODE_DRIVE was the only place in the
// codebase calling ui_read_button_() raw (single ADC sample, no debounce)
// every 20ms loop tick, unlike every other UI state which goes through
// ui_poll_buttons()'s debounced edge-detection. The OK threshold band is
// only ~68 raw ADC counts wide (726-794 of 0-1023) -- brief noise/settling
// jitter while a different button was actually held, or during a
// press/release transition, could land in that band for one sample and
// spuriously trigger "Teach paused" mid-drive. Requiring N consecutive
// identical reads before acting filters that out, same principle as
// junction_arrival_update()'s debounce.
#define TEACH_BTN_DEBOUNCE_COUNT 3
static uint8_t g_teach_btn_candidate = BTN_ADC_NONE;
static uint8_t g_teach_btn_count = 0;
static uint8_t g_teach_btn_debounced = BTN_ADC_NONE;

static uint8_t read_teach_btn_debounced(void) {
    uint8_t raw = ui_read_button_();
    if (raw == g_teach_btn_debounced) {
        g_teach_btn_count = 0;
    } else if (raw == g_teach_btn_candidate) {
        g_teach_btn_count++;
        if (g_teach_btn_count >= TEACH_BTN_DEBOUNCE_COUNT) {
            g_teach_btn_debounced = raw;
            g_teach_btn_count = 0;
        }
    } else {
        g_teach_btn_candidate = raw;
        g_teach_btn_count = 1;
    }
    return g_teach_btn_debounced;
}

typedef enum { TRACK_CENTER, TRACK_LEFT, TRACK_RIGHT } TrackHistory;
static TrackHistory g_last_active = TRACK_CENTER;

static float g_gyro_bias_z = 0.0f;

// --- Delivery route state ---
// The robot never searches or re-derives a route mid-delivery; BFS runs
// once, offline, in "Compute Routes." At runtime this is a plain walk
// through an already-computed junction-id sequence, one hop per arrival.
static uint8_t g_route[MAX_JUNCTIONS];
static uint8_t g_route_len = 0;
static uint8_t g_route_idx = 0; // index of the junction we most recently arrived at (or are heading toward)

// entry_arm/current_junction_id tracking: known from the robot's own last
// movement, never sensed. Set once when a leg starts, updated at every
// junction arrival from the PREVIOUS junction's resolved exit arm — see
// resolve_turn_degrees()'s doc comment in graph.h.
static uint8_t g_current_junction_id = 0xFF;
static uint8_t g_entry_arm = 0xFF;

// --- Junction-arrival debounce (ported from LINE_FOLLOW_GYRO's proven
// timing pattern; that sketch's search-based turn recovery was rejected,
// but this debounce logic was confirmed sound). ---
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

// --- Line-follow steering (ported from LINE_FOLLOW/main.c, unmodified
// logic) ---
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

// --- Teach mode: continuous signed heading integration since the last
// reference point (distinct from turn_gyro.h's unsigned single-pivot
// accumulation) ---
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

// Bumps and persists GraphHeader.junctionCount whenever teach mode creates
// a genuinely new Junction record. Previously only eeprom_storage_format()
// ("Configure New Site") ever wrote junctionCount -- teach mode wrote
// individual Junction records but never touched the header, so
// ui_hook_get_junction_count() (Name Destinations' picker) always reported
// however many junctions existed right after the last format, usually 0,
// even immediately after teaching in the same session. No-ops silently if
// the header isn't formatted yet (read fails on bad magic) or the table is
// already full, matching eeprom_storage_write_junction()'s own MAX_JUNCTIONS
// bound.
static void teach_hdr_note_new_junction(void) {
    GraphHeader hdr;
    if (eeprom_storage_read_header(&hdr) != EEPROM_OK) return;
    if (hdr.junctionCount >= MAX_JUNCTIONS) return;
    hdr.junctionCount++;
    eeprom_storage_write_header(&hdr);
}

// Junction just decoded, waiting for the technician to hand-pivot the
// chassis and press OK twice (start pivot, then end pivot) before the leg
// gets written -- see teach_start_turn_measure()/teach_finish_turn_measure()
// below. Set by teach_handle_junction_arrival(), consumed by both.
static uint8_t g_teach_pending_junction_id = 0xFF;

// Junction reached: identify/create the record, decide whether there's a
// previous junction to link back to, but do NOT touch armHeading or write
// any edge yet. That happens later, in teach_finish_turn_measure(), once an
// explicit measurement window has bounded exactly the technician's hand
// pivot -- see the UI_TEACH_TURN_MEASURE comment in ui.h for why a window
// is needed at all (confirmed on hardware: continuous background
// integration through arrival + dwell + button presses + the pivot itself
// produced angles that didn't match the real turn).
static void teach_handle_junction_arrival(uint8_t decoded_id, uint8_t marker_ok) {
    motor_stop();

    if (!marker_ok) {
        uart_print_str("!! Teach: junction reached but marker did not decode.");
        uart_println();
        ui_show_status("Marker fault", "CANCEL to exit");
        return;
    }

    Junction cur;
    uint8_t cur_exists = (eeprom_storage_read_junction(decoded_id, &cur) == EEPROM_OK);
    uint8_t cur_is_new = !cur_exists || (cur.numArms == 0);

    if (cur_is_new) {
        memset(&cur, 0, sizeof(cur));
        cur.id = decoded_id;
        cur.numArms = 0;
        // Auto-label so the record carries a human-visible name --
        // "Name Junctions" previously never actually captured a name
        // (Junction.name[] stayed zero forever). A character-picker UI
        // isn't warranted on 4 buttons/16x2 for a cosmetic field
        // (routing keys on id, never name); "J-<id>" fits
        // JUNCTION_NAME_LEN=8 for every valid id (0-31).
        cur.name[0] = 'J'; cur.name[1] = '-';
        utoa(decoded_id, &cur.name[2], 10);
        for (uint8_t a = 0; a < MAX_ARMS; a++) { cur.destJunction[a] = ARM_UNSET; cur.destArm[a] = ARM_UNSET; }
        eeprom_storage_write_junction(decoded_id, &cur);
        teach_hdr_note_new_junction();
    }

    g_teach_pending_junction_id = decoded_id;

    if (ui.teach_prev_junction_id == 0xFF) {
        // First junction of the session -- nothing to measure a turn
        // against yet, so skip straight to the pivot-window states
        // entirely and just acknowledge arrival.
        ui.teach_new_junction_id = decoded_id;

        uart_print_str("Teach: first junction of session, id=");
        uart_print_int((int16_t)decoded_id);
        uart_println();
        {
            char line2[17];
            char numbuf[4];
            utoa(decoded_id, numbuf, 10);
            strcpy(line2, "id=");
            strcat(line2, numbuf);
            strcat(line2, " OK=continue");
            ui_show_status("New junction", line2);
        }

        ui.state = UI_TEACH_NEW_JUNCTION_PROMPT;
        ui.teach_prev_junction_id = decoded_id;
        ui.teach_prev_exit_arm = 0;
        g_teach_pending_junction_id = 0xFF;
        return;
    }

    if (cur.numArms >= MAX_ARMS) {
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
    {
        char line2[17], numbuf[4];
        utoa(decoded_id, numbuf, 10);
        strcpy(line2, "id=");
        strcat(line2, numbuf);
        strcat(line2, " OK=start");
        ui_show_status("Arrived", line2);
    }
    ui.state = UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT;
}

// OK pressed on the "Arrived" screen: the technician is about to start
// physically pivoting the chassis by hand. This is the ONLY place
// g_leg_heading_accum gets reset for a real turn measurement -- everything
// before this point (arrival, dwell time, the OK press itself) is
// deliberately excluded from the integrated angle.
static void teach_start_turn_measure(void) {
    teach_heading_reset();
    ui.state = UI_TEACH_TURN_MEASURE;
    ui_show_status("Pivot now", "OK when done");
    uart_print_str("Teach: pivot window started");
    uart_println();
}

// OK pressed on the "Pivot now" screen: the technician just finished
// hand-turning the chassis. Compute heading_delta from exactly the window
// between teach_start_turn_measure() and here, then perform the edge
// writes that the old single-shot design used to do immediately at
// arrival (armHeading/destJunction/destArm/EEPROM logic unchanged from
// before, just moved to fire at the end of a bounded window instead of at
// an ambiguous moment).
static void teach_finish_turn_measure(void) {
    int16_t heading_delta = (int16_t)(g_leg_heading_accum + (g_leg_heading_accum >= 0 ? 0.5f : -0.5f));
    uint8_t decoded_id = g_teach_pending_junction_id;

    Junction cur;
    if (eeprom_storage_read_junction(decoded_id, &cur) != EEPROM_OK) {
        uart_print_str("!! Teach: pending junction vanished from EEPROM.");
        uart_println();
        ui_show_status("Internal error", "CANCEL to exit");
        return;
    }

    uint8_t new_arm = cur.numArms;
    cur.armHeading[new_arm] = heading_delta;
    cur.destJunction[new_arm] = ui.teach_prev_junction_id;
    cur.destArm[new_arm] = ui.teach_prev_exit_arm;
    cur.numArms++;
    eeprom_storage_write_junction(decoded_id, &cur);

    Junction prev;
    if (eeprom_storage_read_junction(ui.teach_prev_junction_id, &prev) == EEPROM_OK) {
        prev.destJunction[ui.teach_prev_exit_arm] = decoded_id;
        prev.destArm[ui.teach_prev_exit_arm] = new_arm;
        if (ui.teach_prev_exit_arm >= prev.numArms) prev.numArms = (uint8_t)(ui.teach_prev_exit_arm + 1);
        eeprom_storage_write_junction(ui.teach_prev_junction_id, &prev);
    }

    uart_print_str("Leg logged: J");
    uart_print_int((int16_t)ui.teach_prev_junction_id);
    uart_print_str(" arm"); uart_print_int((int16_t)ui.teach_prev_exit_arm);
    uart_print_str(" -> J"); uart_print_int((int16_t)decoded_id);
    uart_print_str(" arm"); uart_print_int((int16_t)new_arm);
    uart_print_str(" heading_delta="); uart_print_int(heading_delta);
    uart_println();

    {
        char line1[17], line2[17], numbuf[6];
        strcpy(line1, "J");
        utoa(ui.teach_prev_junction_id, numbuf, 10);
        strcat(line1, numbuf);
        strcat(line1, "->J");
        utoa(decoded_id, numbuf, 10);
        strcat(line1, numbuf);
        strcat(line1, " a");
        utoa(new_arm, numbuf, 10);
        strcat(line1, numbuf);

        strcpy(line2, "deg=");
        itoa(heading_delta, numbuf, 10);
        strcat(line2, numbuf);

        ui_show_status(line1, line2);
    }
    ui.state = UI_TEACH_LEG_LOGGED;

    ui.teach_prev_junction_id = decoded_id;
    ui.teach_prev_exit_arm = new_arm; // continuing onward from the arm just arrived via, for this simple flow
    g_teach_pending_junction_id = 0xFF;
    teach_heading_reset();
}

// --- Delivery: junction arrival during a real route ---
// Resolves the turn via armHeading (graph.h), executes it via
// turn_to_angle_gyro (already validated standalone in MOTOR_DRIVER), then
// advances route bookkeeping. If the marker's decoded ID doesn't match the
// junction the route expected to be at, this is a real fault (wrong
// junction reached, or a misread) -- halt rather than guess, matching the
// brief's obstacle-handling philosophy of signaling faults instead of
// forcing through.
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

    Junction j;
    if (eeprom_storage_read_junction(g_current_junction_id, &j) != EEPROM_OK) {
        uart_print_str("!! Delivery: SD read failed at junction.");
        uart_println();
        ui_show_status("SD fault", "halted");
        ui.state = UI_INTERRUPTED;
        return;
    }

    uint8_t next_id = g_route[g_route_idx + 1];
    uint8_t exit_arm = find_exit_arm(&j, next_id);
    if (exit_arm == 0xFF) {
        uart_print_str("!! Delivery: no arm to next route hop -- graph/route mismatch.");
        uart_println();
        ui_show_status("Route fault", "halted");
        ui.state = UI_INTERRUPTED;
        return;
    }

    int16_t turn_deg = resolve_turn_degrees(&j, g_entry_arm, exit_arm);
    uint16_t target_degrees = (uint16_t)(turn_deg < 0 ? -turn_deg : turn_deg);
    int8_t direction = (turn_deg < 0) ? -1 : 1;

    uart_print_str("Turning at J"); uart_print_int((int16_t)g_current_junction_id);
    uart_print_str(" entry_arm="); uart_print_int((int16_t)g_entry_arm);
    uart_print_str(" exit_arm="); uart_print_int((int16_t)exit_arm);
    uart_print_str(" turn_deg="); uart_print_int(turn_deg);
    uart_println();

    turn_to_angle_gyro(target_degrees, direction, g_gyro_bias_z);

    // Advance bookkeeping for the NEXT arrival: entry_arm at next_id is
    // whichever arm of next_id connects back to this junction (destArm),
    // known in software, no sensing required.
    g_entry_arm = j.destArm[exit_arm];
    g_current_junction_id = next_id;
    g_route_idx++;
}

// --- ui.h hooks ---

void ui_hook_get_time_ms(uint32_t *out) { *out = timer_ms_now(); }

void ui_hook_stop_motors(void) { motor_stop(); }

void ui_hook_stop_and_interrupt(void) {
    motor_stop();
    // Route state (g_route/g_route_idx/g_current_junction_id/g_entry_arm)
    // is left as-is so ui_hook_resume_motors() can continue the same leg.
}

void ui_hook_resume_motors(void) {
    // Line-following resumes naturally next main-loop iteration once
    // ui.state == UI_RUNNING again; nothing to explicitly restart here
    // beyond what the state transition already implies.
}

void ui_hook_enter_teach_drive(void) {
    teach_heading_reset();
}

void ui_hook_start_leg(void) {
    // ui.selected[ui.current_leg] is a destination index; routes are
    // precomputed offline by "Compute Routes" (brief §8: the robot never
    // searches/guesses during an actual delivery), so this reads the
    // already-computed route rather than calling bfs_find_route() here.
    uint8_t junction_id, arm_idx;
    char name[DEST_NAME_LEN];
    if (eeprom_storage_read_destname(ui.selected[ui.current_leg], name, &junction_id, &arm_idx) != EEPROM_OK) {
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
    g_current_junction_id = g_route[0]; // == hdr.homeJunctionId, since every route is computed FROM home
    // ASSUMPTION: the robot always starts a delivery physically docked at
    // home in the same orientation it was in during teach mode when home's
    // arm 0 was first taught. Arm 0 is therefore always the correct
    // entry_arm for the very first hop of any route. If the physical home
    // dock ever allows the robot to sit in more than one orientation, this
    // assumption breaks and entry_arm would need to be selected by the
    // technician rather than hardcoded here.
    g_entry_arm = 0;

    ui_show_status("From: Home", name);
    motor_forward(g_line_speed);
}

uint8_t ui_hook_compute_all_routes(void) {
    GraphHeader hdr;
    if (eeprom_storage_read_header(&hdr) != EEPROM_OK) return 0;

    uint8_t all_ok = 1;
    for (uint8_t d = 0; d < hdr.destCount; d++) {
        watchdog_pet(); // one full BFS (+ its own internal SD reads) per
                         // destination -- multiple destinations back-to-back
                         // can exceed the 1s watchdog without this.

        char name[DEST_NAME_LEN];
        uint8_t junction_id, arm_idx;
        if (eeprom_storage_read_destname(d, name, &junction_id, &arm_idx) != EEPROM_OK) { all_ok = 0; continue; }

        uint8_t path[MAX_JUNCTIONS];
        uint8_t path_len = 0;
        uint8_t found = bfs_find_route(hdr.homeJunctionId, junction_id, path, &path_len);
        if (!found) { all_ok = 0; continue; }

        if (eeprom_storage_write_route(d, path, path_len) != EEPROM_OK) all_ok = 0;
    }
    return all_ok;
}

void ui_hook_erase_site(void) {
    eeprom_storage_format();
}

uint8_t ui_hook_get_junction_count(void) {
    GraphHeader hdr;
    return (eeprom_storage_read_header(&hdr) == EEPROM_OK) ? hdr.junctionCount : 0;
}

// Persists an auto-named destination ("Dest<n>") pointing at junction_id.
// Was previously impossible to do at all through the UI -- confirmed on
// hardware, eeprom_storage_write_destname() was never called anywhere
// despite existing. armIdx is stored as 0: delivery only uses the
// destination's junctionId to route (see ui_hook_start_leg()/BFS below),
// armIdx here is vestigial and 0 matches "arrive at that junction."
// Requires a formatted EEPROM header (magic present, written by "Configure
// New Site") -- teach mode itself never writes hdr.junctionCount/magic, so
// naming a destination before ever running Configure New Site correctly
// fails here rather than corrupting anything; see docs/teach_mode_usage.md
// for the required order of operations.
uint8_t ui_hook_add_destination(uint8_t junction_id) {
    GraphHeader hdr;
    if (eeprom_storage_read_header(&hdr) != EEPROM_OK) return 0;
    if (hdr.destCount >= MAX_DESTINATIONS) return 0;

    uint8_t idx = hdr.destCount;
    char name[DEST_NAME_LEN];
    memset(name, 0, sizeof(name));
    name[0] = 'D'; name[1] = 'e'; name[2] = 's'; name[3] = 't';
    // idx < MAX_DESTINATIONS(4) so '1'+idx is '1'..'4', single digit safe
    // within DEST_NAME_LEN=8 ("Dest1\0").
    name[4] = (char)('1' + idx);
    name[5] = '\0';

    if (eeprom_storage_write_destname(idx, name, junction_id, 0) != EEPROM_OK) return 0;

    hdr.destCount = (uint8_t)(idx + 1);
    if (eeprom_storage_write_header(&hdr) != EEPROM_OK) return 0;

    // Refresh the in-RAM dest list the delivery menu reads, so the new
    // destination shows up immediately without a reboot.
    ui.dest_count = hdr.destCount;
    memcpy(ui.dest_names[idx], name, DEST_NAME_LEN);
    return 1;
}

void ui_hook_teach_start_turn(void) { teach_start_turn_measure(); }
void ui_hook_teach_finish_turn(void) { teach_finish_turn_measure(); }

// --- Boot sequence ---
// Extends MOTOR_DRIVER/main.c's proven init order with LCD/SD/UI inserted
// at their correct dependency points.
int main(void) {
    watchdog_boot_safe();

    usart_init(9600);
    motor_init();
    ir_line_init();
    sonar_init();

    i2c_init(100000);
    mpu6050_init();
    lcd_init();

    // No SD-card-style init/settle-delay/retry needed here: internal EEPROM
    // is part of the ATmega328P itself, always ready, no external power
    // rail or bring-up sequence to wait on. This replaces the project's
    // original SD-over-SPI storage, which proved too hard to guarantee
    // reliable power/timing for on this build's shared, unregulated supply.

    timer_ms_init();
    sei();
    _delay_ms(100);

    g_gyro_bias_z = mpu6050_calibrate_bias_z(200);

    // Load the user-configured base speed (Settings -> Set Speed) if one
    // was ever saved; otherwise g_line_speed keeps its LINE_SPEED_DEFAULT
    // initializer. Must run before ui_init() so the Settings screen reads
    // back a real value the first time it's opened, not a stale default.
    g_line_speed = ui_hook_get_base_speed();
    recompute_derived_speeds();

    watchdog_init();
    ui_init();

    uart_println();
    uart_print_str("=== Ward Runner combined firmware ===");
    uart_println();

    GraphHeader hdr;
    uint8_t graph_ok = (eeprom_storage_read_header(&hdr) == EEPROM_OK);
    if (!graph_ok) {
        // A genuinely fresh/first-boot EEPROM has no magic header -- this
        // is the EXPECTED state before "Configure New Site" has ever run,
        // not a hardware fault (unlike the old SD-card version of this
        // check, where a missing header more plausibly meant a bad/missing
        // card). Do NOT halt here: that would make Settings/"Configure New
        // Site" permanently unreachable, since the only way to fix a
        // missing header is through that same UI a halt would block --
        // confirmed as a real lockout bug on hardware. Boot continues
        // normally into the UI; ui_hook_start_leg() below already refuses
        // to run a delivery with no precomputed route, so an unformatted
        // graph can't be driven blind even without an explicit gate here.
        uart_print_str("EEPROM graph header missing/invalid -- treating as unformatted, not a fault.");
        uart_println();
        uart_print_str("Use Settings -> Configure New Site to format, or Settings -> Name Junctions to teach.");
        uart_println();
        ui.dest_count = 0;
    } else {
        ui.dest_count = hdr.destCount;
        for (uint8_t d = 0; d < hdr.destCount && d < UI_MAX_DEST; d++) {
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
                motor_forward(g_line_speed); // suspend steering mid-marker-decode; middle sensor still drives forward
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

            // Verbose teach-mode trace (sensor changes + marker state
            // transitions), requested to diagnose exactly what the marker
            // decoder saw at each step -- only active in teach mode, not
            // UI_RUNNING, to avoid flooding UART during normal delivery
            // driving. Mirrors TEACH_MODE_TEST's instrumentation.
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
                s_trace_last_marker_state = MARKER_STATE_IDLE; // arrival always resets decode below
            }

            uint8_t btn = read_teach_btn_debounced();
            static uint8_t s_teach_paused_shown = 0;
            // Buttons always win in teach mode -- unlike UI_RUNNING's
            // autonomous line-following (where marker reads are meant to
            // never interrupt committed forward travel), here a human is
            // directly driving via UP/DOWN. The old "else if (m)
            // motor_forward(...)" marker-override branch fired continuously
            // whenever decode wasn't idle, completely ignoring button state
            // -- confirmed on hardware as the cause of motors buzzing
            // against a stall with "Teach: driving" never showing, no
            // matter what button was pressed. marker_update() above still
            // runs every tick regardless, so decode keeps progressing in
            // the background; it just no longer drives the motors itself.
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
        // Any other UI state: menus/screens only, driving logic does not
        // run at all -- motors already stopped by whatever transition
        // entered this state.

        _delay_ms(10);
    }
}
