#pragma once
// LCD/button UI state machine — ported from the validated Arduino reference
// sketch_jul13a.ino onto lcd_i2c.h + raw GPIO buttons (bare-metal, no
// LiquidCrystal_I2C/digitalRead). Preserves every screen/state from the
// original: destination menu, add-another, confirm, running, interrupt +
// one-job queue, arrived confirm, and the long-press-5s Settings menu — and
// replaces its four placeholder Settings screens ("Needs teach mode") with
// real teach mode / naming / route computation / site reset flows.
//
// Full digital pin budget on this build (Arduino Uno numbering):
//   D0/D1 UART, D2/D3/D4 IR sensors, D5 motor IN4 (moved here, see below),
//   D6 sonar TRIG, D7 SD CS, D8(PB0) sonar ECHO, D9/D10 motor PWM,
//   D11/D12/D13 SPI, A0-A2(PC0-PC2) motor IN1-IN3, A4/A5 I2C (LCD+gyro).
//
// NOTE: the ATmega328P's 28-pin DIP package (the one on an Arduino Uno)
// only bonds out ADC0-ADC5 (A0-A5) -- ADC6/ADC7 physically do not exist on
// this package (they're TQFP/QFN-only pins, present on boards like the
// Nano but not the Uno). An earlier version of this driver assumed a
// nonexistent "A6" was available for a button resistor ladder -- it isn't.
//
// RESOLUTION (changes the physical BOM/wiring, not just this file): motor
// driver's IN4 (drivers/motor.h, Motor B's second direction pin) was moved
// from A3/PC3 to D5/PD5, freeing A3 for use here. All four buttons share
// A3 via a resistor-ladder network: each button, when pressed, connects a
// different-value resistor between A3 and GND (pull-DOWN ladder, matching
// how the user's other inputs are wired -- no button pressed reads near 0,
// each button pulls the ADC reading up by a different amount). Same
// principle as common LCD-shield keypads (which typically pull UP
// instead), just inverted for pull-down wiring.
#include "drivers/lcd_i2c.h"
#include "graph.h" // MAX_DESTINATIONS, DEST_NAME_LEN
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdint.h>
#include <stdlib.h> // utoa()
#include <string.h>

#define BTN_ADC_CHANNEL 3 // A3/ADC3/PC3 -- freed by moving motor.h's IN4 to D5

#define BTN_ADC_NONE   0
#define BTN_ADC_UP     1
#define BTN_ADC_DOWN   2
#define BTN_ADC_OK     3
#define BTN_ADC_CANCEL 4

// ADC threshold bands for a VCC-referenced resistor-ladder keypad: fixed
// resistor from VCC to the ADC node, each button ties a different resistance
// from that node to GND when pressed. Rest state (no button pressed) floats
// near VCC (measured ~1023 raw); each button pulls the reading DOWN by a
// different amount. Measured directly on real hardware via BTN_CALIBRATE
// (raw ADC counts, not volts):
//   UP     -> ~512
//   DOWN   -> ~683
//   CANCEL -> ~768
//   OK     -> ~820
// Sorted ascending: UP < DOWN < CANCEL < OK < NONE(idle~1023). Bands must be
// checked in this exact sorted order — an if-chain only works when each
// button's value is strictly below every threshold that follows it; the
// button identities do NOT sort in UP/DOWN/OK/CANCEL order, so the return
// values below are deliberately out of enum order to match measured reality.
// Thresholds are the midpoint between adjacent measured values. Assumes
// AVCC reference, 10-bit right-adjusted reads (same ADMUX/ADCSRA setup as
// ir_line_analog.h, duplicated here since this is a single always-on
// channel, not a 3-channel sensor array).
#define BTN_THRESH_UP_MAX     598  // < this: UP (below UP/DOWN midpoint)
#define BTN_THRESH_DOWN_MAX   726  // < this: DOWN (below DOWN/CANCEL midpoint)
#define BTN_THRESH_CANCEL_MAX 794  // < this: CANCEL (below CANCEL/OK midpoint)
#define BTN_THRESH_OK_MAX     910  // < this: OK; >= this: NONE (idle near 1023)

static inline void ui_buttons_init(void) {
    ADMUX = (1 << REFS0); // AVCC reference, right-adjusted
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // /128
}

static inline uint16_t ui_read_button_adc_(void) {
    ADMUX = (uint8_t)((ADMUX & 0xF0) | (BTN_ADC_CHANNEL & 0x0F));
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    return ADC;
}

static inline uint8_t ui_read_button_(void) {
    uint16_t v = ui_read_button_adc_();
    if (v < BTN_THRESH_UP_MAX) return BTN_ADC_UP;
    if (v < BTN_THRESH_DOWN_MAX) return BTN_ADC_DOWN;
    if (v < BTN_THRESH_CANCEL_MAX) return BTN_ADC_CANCEL;
    if (v < BTN_THRESH_OK_MAX) return BTN_ADC_OK;
    return BTN_ADC_NONE; // idle, floating near VCC (~1023)
}

// --- UI state machine (mirrors sketch_jul13a's AppState) ---

typedef enum {
    UI_HELLO,
    // Point-to-point routing: pick the START anchor before picking the
    // destination(s). Reuses the exact same picker mechanics as
    // UI_DEST_MENU (cursor_index cycling over a name list, OK to confirm),
    // just over a different list -- index 0 is a synthetic "Home" entry
    // (Home has no destname record of its own, just s_hdr_scratch.
    // homeJunctionId), indices 1..dest_count map to ui.dest_names[i-1].
    // Defaults to Home so the common case (start from Home, same as
    // before this feature existed) is a single OK press, not an extra
    // required choice every time.
    UI_START_MENU,
    UI_DEST_MENU, UI_ADD_ANOTHER, UI_CONFIRM, UI_RUNNING,
    UI_INTERRUPTED, UI_INTERRUPT_ADD_ANOTHER, UI_INTERRUPT_DEST_MENU,
    UI_ARRIVED_CONFIRM, UI_ARRIVED_ADD_ANOTHER,
    UI_SETTINGS_MENU, UI_SETTINGS_INFO,
    // New states replacing the four placeholder Settings screens:
    UI_TEACH_MODE_DRIVE,
    // Junction crossings during teach mode no longer decode a marker id --
    // this screen lets the operator pick "New" (auto-assign the next
    // sequential id) or an already-taught junction (close a loop back to
    // it), since the robot has no way to tell those apart on its own
    // without a marker.
    UI_TEACH_JUNCTION_PICK,
    // Entered after picking Link on a junction that already has arms:
    // choosing "New arm here" from this sub-picker goes on to
    // UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT exactly as before. Choosing one
    // of the junction's EXISTING arms means the robot is just physically
    // PASSING THROUGH this junction on the way to teaching something
    // else -- e.g. driving back over an already-taught junction to reach
    // an unexplored branch beyond it, not creating a new connection here.
    // Writes nothing to this junction's EEPROM record at all (no new arm,
    // numArms unchanged) -- it only tells the state machine which
    // already-known exit was taken, so the NEXT junction's turn is
    // recorded against the correct arm index.
    UI_TEACH_PASS_THROUGH_PICK,
    UI_TEACH_NEW_JUNCTION_PROMPT, UI_TEACH_NAME_JUNCTION_PROMPT,
    UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT, UI_TEACH_LEG_LOGGED,
    // Explicit turn-measurement window: entered after acknowledging arrival
    // at a junction that has a previous junction to link back to. The
    // technician physically pivots the chassis by hand (no motor-driven
    // turn exists yet) during this state; OK here is the signal that marks
    // the END of the pivot, not just another "continue" acknowledgement.
    // Added because the original design integrated heading continuously in
    // the background with no clear "this is the turn, not just travel"
    // boundary -- confirmed on hardware as producing wrong/unpredictable
    // recorded angles.
    UI_TEACH_TURN_MEASURE,
    UI_NAME_DEST_SELECT_JUNCTION, UI_NAME_DEST_ENTER_NAME,
    // Settings -> "Delete Destination": cycles over EXISTING destinations
    // (by name), OK deletes and compacts the list. Previously there was no
    // way to remove a destination at all once named.
    UI_DELETE_DEST_SELECT,
    UI_COMPUTE_ROUTES_RUNNING, UI_COMPUTE_ROUTES_DONE,
    UI_CONFIGURE_NEW_SITE_CONFIRM, UI_CONFIGURE_NEW_SITE_ERASING,
    UI_SETTINGS_SET_SPEED
    // Delivery turns are motor+gyro driven (turn_to_angle_gyro(), inside
    // delivery_handle_junction_hit()) and complete synchronously within
    // one main-loop call -- no separate wait-for-human state needed here,
    // unlike teach mode's UI_TEACH_TURN_MEASURE. Manual hand pivots are
    // teach-mode only.
} ui_state_t;

#define UI_MAX_DEST MAX_DESTINATIONS // from graph.h, 16

typedef struct {
    ui_state_t state;

    uint8_t last_btn;
    uint8_t btn_debounced;
    uint32_t btn_press_start_ms;
    uint8_t up_long_press_triggered;

    // destination menu / route selection (mirrors sketch_jul13a's cursorIndex etc.)
    uint8_t dest_count;                 // how many named destinations exist (from SD header)
    char dest_names[UI_MAX_DEST][DEST_NAME_LEN];
    uint8_t cursor_index;

    uint8_t selected[UI_MAX_DEST];
    uint8_t selected_count;
    uint8_t current_leg;

    // Point-to-point routing: which anchor the FIRST leg starts from.
    // 0 = Home (the default), 1..dest_count = ui.dest_names[start_anchor_index-1].
    // Only applies to leg 0 -- main.c resolves each subsequent chained
    // leg's start to wherever the robot actually finished the previous
    // leg (see ui_hook_start_leg()), since that's the robot's real
    // physical position, not a separate operator choice.
    uint8_t start_anchor_index;

    uint8_t yes_no_toggle;

    // Set by main.c whenever UI_INTERRUPTED was entered because the leg
    // itself can never succeed (no route computed, destname read failed,
    // etc.) rather than a temporary/recoverable stop (obstacle detected).
    // UI_INTERRUPTED's OK handler checks this before offering "resume" --
    // confirmed on hardware as a real bug: resuming a leg that had no
    // valid turn plan at all restarted the motor anyway and immediately
    // produced garbage delivery behavior (an empty plan's hopCount==0 made
    // the very first junction hit look like "already arrived").
    uint8_t leg_fatal;

    uint8_t has_queued_job;
    uint8_t queued_dest_index;

    uint8_t settings_cursor;

    // "Set Speed" screen: live-adjusted value before OK commits it to
    // EEPROM; CANCEL discards without touching the saved value.
    uint8_t pending_speed;

    // "Name Destinations" junction picker: cycles over TAUGHT JUNCTIONS
    // (via ui_hook_get_junction_count()), not existing destinations --
    // deliberately separate from cursor_index/dest_count, which are the
    // destination-menu's own domain.
    uint8_t name_pick_junction_count;
    uint8_t name_pick_cursor;

    // Teach mode's own junction picker: cursor 0 = "New", 1..count =
    // existing junction id (cursor-1). Refreshed every time
    // UI_TEACH_JUNCTION_PICK is entered, not just once, since junctions
    // taught earlier in the same session must appear in later pickers too.
    uint8_t teach_pick_junction_count;
    uint8_t teach_pick_cursor;

    // UI_TEACH_PASS_THROUGH_PICK sub-picker: cursor 0 = "New arm here"
    // (falls through to the normal pivot-and-create-arm flow, today's
    // only behavior), cursor 1..arm_count = pass through via that
    // existing arm (arm_count's own index space, cursor-1). Which
    // junction this is picking arms FOR is teach_pick's own chosen
    // existing id, not stored separately -- see
    // ui_hook_teach_junction_picked() (main.c).
    uint8_t teach_pass_arm_count;
    uint8_t teach_pass_cursor;

    // teach mode scratch
    uint8_t teach_prev_junction_id;
    uint8_t teach_prev_exit_arm;
    // Which arm the robot ARRIVED on at teach_prev_junction_id. Needed
    // because the pivot the operator performs is measured at that junction,
    // between the arm arrived on and the arm departed on -- it is stored as
    // Junction.turn[entry][exit] there, not as a property of the junction
    // reached next. ARM_UNSET when the session started at that junction and
    // the robot was simply placed there facing outward, in which case there
    // is no meaningful entry arm and no turn is recorded.
    uint8_t teach_prev_entry_arm;
    // The pivot measured at teach_prev_junction_id, held until the next leg
    // completes and reveals which arm the robot actually departed by.
    //
    // The angle has to be buffered because of the order the operator works
    // in: they arrive at a junction, pivot to face the next branch, press
    // OK, and only THEN drive -- so at the moment of measurement the
    // departing arm does not exist yet. An earlier version sidestepped this
    // by writing the angle onto the PREVIOUS junction, where both arms were
    // already known, but that attributed every turn one junction too early
    // (the pivot performed at J2 was stored as J1's) and left the last
    // junction before a dead end with no turn at all -- confirmed on
    // hardware as both the wrong-direction turns and the turn_deg=0 that
    // made the robot drive straight through J2 instead of turning.
    int16_t teach_pending_turn;
    uint8_t teach_pending_turn_valid;
    uint8_t teach_new_junction_id;
} ui_ctx_t;

static ui_ctx_t ui;

#define UI_BTN_DEBOUNCE_MS 200
#define UI_LONGPRESS_MS 5000
// Set Speed operates in 1-10 levels, not a raw 0-255 PWM value -- a raw
// slider would let the operator land on a duty cycle below the chassis's
// real motor stall floor, which silently does nothing (confirmed on
// hardware). One level per UP/DOWN press.
#define UI_SPEED_LEVEL_MIN 1
#define UI_SPEED_LEVEL_MAX 10

static const char ui_settings_item_0[] PROGMEM = "Name Junctions";
static const char ui_settings_item_1[] PROGMEM = "Name Destinations";
static const char ui_settings_item_2[] PROGMEM = "Delete Destination";
static const char ui_settings_item_3[] PROGMEM = "Compute Routes";
static const char ui_settings_item_4[] PROGMEM = "Configure New Site";
static const char ui_settings_item_5[] PROGMEM = "Set Speed";
static const char *const ui_settings_items[] PROGMEM = {
    ui_settings_item_0, ui_settings_item_1, ui_settings_item_2,
    ui_settings_item_3, ui_settings_item_4, ui_settings_item_5
};

static inline void ui_print_settings_item(uint8_t idx) {
    lcd_print_P((const char *)pgm_read_word(&ui_settings_items[idx]));
}
#define UI_SETTINGS_COUNT 6

// --- Screens ---

static inline void ui_show_hello(void) {
    lcd_clear();
    lcd_set_cursor(0, 0); lcd_print_P(PSTR("Hello"));
    lcd_set_cursor(0, 1); lcd_print_P(PSTR("Ward Runner v1"));
}

static inline void ui_show_start_menu(void) {
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print_P(PSTR("Start from:"));
    lcd_set_cursor(0, 1);
    lcd_print_P(PSTR("> "));
    if (ui.start_anchor_index == 0) lcd_print_P(PSTR("Home"));
    else lcd_print(ui.dest_names[ui.start_anchor_index - 1]);
}

static inline void ui_show_dest_menu(void) {
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print_P(PSTR("Select dest"));
    lcd_set_cursor(0, 1);
    lcd_print_P(PSTR("> "));
    if (ui.dest_count > 0) lcd_print(ui.dest_names[ui.cursor_index]);
    else lcd_print_P(PSTR("(none taught)"));
}

static inline void ui_show_delete_dest(void) {
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print_P(PSTR("Delete dest:"));
    lcd_set_cursor(0, 1);
    lcd_print_P(PSTR("> "));
    if (ui.dest_count > 0) lcd_print(ui.dest_names[ui.cursor_index]);
    else lcd_print_P(PSTR("(none saved)"));
}

static inline void ui_show_add_another(void) {
    lcd_clear();
    lcd_set_cursor(0, 0); lcd_print_P(PSTR("Add destination?"));
    lcd_set_cursor(0, 1); lcd_print_P(PSTR("> "));
    lcd_print_P(ui.yes_no_toggle ? PSTR("Yes") : PSTR("No"));
}

static inline void ui_show_confirm(void) {
    lcd_clear();
    lcd_set_cursor(0, 0); lcd_print_P(PSTR("Confirm route:"));
    lcd_set_cursor(0, 1);
    lcd_print(ui.dest_names[ui.selected[0]]); // 16x2 display: show first leg, matches original's truncation approach
}

static inline void ui_show_status(const char *line1, const char *line2) {
    lcd_clear();
    lcd_set_cursor(0, 0); lcd_print(line1);
    lcd_set_cursor(0, 1); lcd_print(line2);
}

// Same as ui_show_status(), but for two string literals stored in flash
// via PSTR() -- avoids the AVR toolchain's default behavior of copying
// every string literal into RAM (.data) at boot on top of the copy that
// already exists in flash. Use this wherever both lines are known constant
// text (the common case for menu/status screens); keep ui_show_status()
// for screens that display a runtime buffer (destination names, numbers).
static inline void ui_show_status_P(const char *line1, const char *line2) {
    lcd_clear();
    lcd_set_cursor(0, 0); lcd_print_P(line1);
    lcd_set_cursor(0, 1); lcd_print_P(line2);
}

static inline void ui_show_interrupted(void) {
    lcd_clear();
    lcd_set_cursor(0, 0); lcd_print_P(PSTR("Stopped mid-route"));
    lcd_set_cursor(0, 1); lcd_print_P(PSTR("OK=resume opts"));
}

static inline void ui_show_arrived_confirm(void) {
    lcd_clear();
    lcd_set_cursor(0, 0); lcd_print_P(PSTR("Received"));
    lcd_set_cursor(0, 1); lcd_print_P(PSTR("OK to confirm"));
}

static inline void ui_show_settings_menu(void) {
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print_P(PSTR("Settings"));
    lcd_set_cursor(0, 1);
    lcd_print_P(PSTR("> "));
    ui_print_settings_item(ui.settings_cursor);
}

// Forward declaration -- ui_show_name_dest_pick() is defined further down
// (needs ui_hook_get_junction_count(), declared with the other hooks), but
// ui_refresh_current_screen() is used above that point by ui_handle_up/down.
static inline void ui_show_name_dest_pick(void);

static inline void ui_refresh_current_screen(void) {
    switch (ui.state) {
        case UI_START_MENU:
            ui_show_start_menu(); break;
        case UI_DEST_MENU: case UI_INTERRUPT_DEST_MENU:
            ui_show_dest_menu(); break;
        case UI_DELETE_DEST_SELECT:
            ui_show_delete_dest(); break;
        case UI_NAME_DEST_SELECT_JUNCTION:
            ui_show_name_dest_pick(); break;
        case UI_ADD_ANOTHER: case UI_INTERRUPT_ADD_ANOTHER: case UI_ARRIVED_ADD_ANOTHER:
            ui_show_add_another(); break;
        case UI_CONFIGURE_NEW_SITE_CONFIRM:
            // Redraw on Yes/No toggle -- previously missing, so UP/DOWN
            // flipped the internal value but the LCD kept showing stale
            // text (confirmed on hardware).
            ui_show_status_P(PSTR("Erase all data?"), ui.yes_no_toggle ? PSTR("> Yes") : PSTR("> No"));
            break;
        case UI_SETTINGS_MENU:
            ui_show_settings_menu(); break;
        default:
            break;
    }
}

// --- Forward declarations for hooks main.c must provide ---
// (teach mode / route computation touch graph.h + sd_storage.h + gyro +
// motor state that ui.h itself does not own; main.c wires these in.)
void ui_hook_stop_motors(void);
void ui_hook_enter_teach_drive(void);
uint8_t ui_hook_compute_all_routes(void); // returns 1 on success
void ui_hook_erase_site(void);
uint8_t ui_hook_get_base_speed(void);        // main.c: current effective base speed, raw PWM (saved or default)
uint8_t ui_hook_get_speed_level(void);       // main.c: current speed as a 1-10 level, for the Set Speed screen
void ui_hook_set_base_speed(uint8_t level);  // main.c: takes a 1-10 level, converts+persists+applies immediately
uint8_t ui_hook_get_junction_count(void);   // main.c: taught junction count (0 if graph unformatted)
uint8_t ui_hook_add_destination(uint8_t junction_id); // main.c: persist a new auto-named destination, 1=ok
void ui_hook_delete_destination(uint8_t dest_idx); // main.c: remove a destination and compact the list
void ui_hook_teach_start_turn(void);  // main.c: reset heading accumulator, begin pivot measurement window
void ui_hook_teach_finish_turn(void); // main.c: compute heading_delta from the window, write the leg to EEPROM
void ui_hook_teach_junction_picked(void); // main.c: reads ui.teach_pick_cursor, assigns/links the id accordingly
void ui_hook_teach_pass_through_picked(void); // main.c: reads ui.teach_pass_cursor, either starts a new-arm pivot or records a write-nothing pass-through

static inline void ui_enter_settings(void) {
    ui_hook_stop_motors();
    ui.settings_cursor = 0;
    ui.state = UI_SETTINGS_MENU;
    ui_show_settings_menu();
}

static inline void ui_show_settings_info(void) {
    lcd_clear();
    lcd_set_cursor(0, 0);
    ui_print_settings_item(ui.settings_cursor);
    lcd_set_cursor(0, 1);
    lcd_print_P(PSTR("OK to start"));
}

static inline void ui_show_set_speed(void) {
    char numbuf[4];
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print_P(PSTR("Speed level:"));
    lcd_set_cursor(0, 1);
    lcd_print_P(PSTR("> "));
    utoa(ui.pending_speed, numbuf, 10);
    lcd_print(numbuf);
    lcd_print_P(PSTR("/10 OK=save"));
}

static inline void ui_show_name_dest_pick(void) {
    char numbuf[4];
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print_P(PSTR("Name dest at J:"));
    lcd_set_cursor(0, 1);
    if (ui.name_pick_junction_count == 0) {
        lcd_print_P(PSTR("(none taught)"));
        return;
    }
    lcd_print_P(PSTR("> J"));
    utoa(ui.name_pick_cursor, numbuf, 10);
    lcd_print(numbuf);
    lcd_print_P(PSTR(" OK=save"));
}

// cursor 0 = "New junction" (auto-assign next id), cursor 1..count =
// link this crossing to already-taught junction (cursor-1) -- closes a
// loop back to it. No marker to decode anymore, so this is the only way
// the operator can tell the robot "you've been here before."
static inline void ui_show_teach_junction_pick(void) {
    char numbuf[4];
    lcd_clear();
    lcd_set_cursor(0, 0);
    // Count/position indicator (e.g. "Pick (2/3):") so the operator always
    // knows how many junctions are already taught and doesn't lose track
    // mid-session -- confirmed on hardware as a real gap: the picker used
    // to show one line at a time with no sense of "how many are there,"
    // which led to creating a duplicate junction instead of linking back
    // to an already-taught one.
    lcd_print_P(PSTR("Pick ("));
    utoa((uint8_t)ui.teach_pick_cursor, numbuf, 10);
    lcd_print(numbuf);
    lcd_print_P(PSTR("/"));
    utoa((uint8_t)ui.teach_pick_junction_count, numbuf, 10);
    lcd_print(numbuf);
    lcd_print_P(PSTR("):"));
    lcd_set_cursor(0, 1);
    if (ui.teach_pick_cursor == 0) {
        lcd_print_P(PSTR("> New OK=confirm"));
    } else {
        lcd_print_P(PSTR("> Link J"));
        utoa((uint8_t)(ui.teach_pick_cursor - 1), numbuf, 10);
        lcd_print(numbuf);
    }
}

// Sub-picker shown after Link-ing to a junction that already has arms
// (see teach_handle_junction_pick_confirmed(), main.c). cursor 0 = "New
// arm here" (today's create-a-new-arm-and-pivot flow); cursor
// 1..teach_pass_arm_count = pass through via that EXISTING arm
// (cursor-1), for the case where the robot is just physically driving
// back over an already-fully-taught junction to reach unexplored track
// beyond it, not creating a new connection here at all.
static inline void ui_show_teach_pass_through_pick(void) {
    char numbuf[4];
    lcd_clear();
    lcd_set_cursor(0, 0);
    lcd_print_P(PSTR("Arm ("));
    utoa((uint8_t)ui.teach_pass_cursor, numbuf, 10);
    lcd_print(numbuf);
    lcd_print_P(PSTR("/"));
    utoa((uint8_t)ui.teach_pass_arm_count, numbuf, 10);
    lcd_print(numbuf);
    lcd_print_P(PSTR("):"));
    lcd_set_cursor(0, 1);
    if (ui.teach_pass_cursor == 0) {
        lcd_print_P(PSTR("> New arm here"));
    } else {
        lcd_print_P(PSTR("> Pass via arm"));
        utoa((uint8_t)(ui.teach_pass_cursor - 1), numbuf, 10);
        lcd_print(numbuf);
    }
}

// --- Button handlers (mirror sketch_jul13a's handleUp/Down/Ok/Cancel) ---

static inline void ui_handle_up(void) {
    if (ui.state == UI_START_MENU) {
        // Range is 0("Home")..dest_count(named anchors), so the modulus
        // base is dest_count+1 -- same pattern as UI_TEACH_JUNCTION_PICK's
        // "New" + existing-ids range just below.
        uint8_t range = (uint8_t)(ui.dest_count + 1);
        ui.start_anchor_index = (uint8_t)((ui.start_anchor_index + range - 1) % range);
        ui_show_start_menu();
    } else if (ui.state == UI_DEST_MENU || ui.state == UI_INTERRUPT_DEST_MENU || ui.state == UI_DELETE_DEST_SELECT) {
        ui.cursor_index = (uint8_t)((ui.cursor_index + ui.dest_count - 1) % (ui.dest_count ? ui.dest_count : 1));
        ui_refresh_current_screen();
    } else if (ui.state == UI_NAME_DEST_SELECT_JUNCTION) {
        if (ui.name_pick_junction_count) {
            ui.name_pick_cursor = (uint8_t)((ui.name_pick_cursor + ui.name_pick_junction_count - 1) %
                                             ui.name_pick_junction_count);
            ui_show_name_dest_pick();
        }
    } else if (ui.state == UI_TEACH_JUNCTION_PICK) {
        // Cursor range is 0("New")..count(existing ids 0..count-1) inclusive,
        // so the modulus base is count+1, not count.
        uint8_t range = (uint8_t)(ui.teach_pick_junction_count + 1);
        ui.teach_pick_cursor = (uint8_t)((ui.teach_pick_cursor + range - 1) % range);
        ui_show_teach_junction_pick();
    } else if (ui.state == UI_TEACH_PASS_THROUGH_PICK) {
        uint8_t range = (uint8_t)(ui.teach_pass_arm_count + 1);
        ui.teach_pass_cursor = (uint8_t)((ui.teach_pass_cursor + range - 1) % range);
        ui_show_teach_pass_through_pick();
    } else if (ui.state == UI_ADD_ANOTHER || ui.state == UI_INTERRUPT_ADD_ANOTHER ||
               ui.state == UI_ARRIVED_ADD_ANOTHER || ui.state == UI_CONFIGURE_NEW_SITE_CONFIRM) {
        ui.yes_no_toggle = !ui.yes_no_toggle;
        ui_refresh_current_screen();
    } else if (ui.state == UI_SETTINGS_MENU) {
        ui.settings_cursor = (uint8_t)((ui.settings_cursor + UI_SETTINGS_COUNT - 1) % UI_SETTINGS_COUNT);
        ui_show_settings_menu();
    } else if (ui.state == UI_SETTINGS_SET_SPEED) {
        // Clamp rather than wrap -- one level per press, capped at
        // UI_SPEED_LEVEL_MAX.
        if (ui.pending_speed < UI_SPEED_LEVEL_MAX) ui.pending_speed++;
        ui_show_set_speed();
    }
}

static inline void ui_handle_down(void) {
    if (ui.state == UI_START_MENU) {
        uint8_t range = (uint8_t)(ui.dest_count + 1);
        ui.start_anchor_index = (uint8_t)((ui.start_anchor_index + 1) % range);
        ui_show_start_menu();
    } else if (ui.state == UI_DEST_MENU || ui.state == UI_INTERRUPT_DEST_MENU || ui.state == UI_DELETE_DEST_SELECT) {
        ui.cursor_index = (uint8_t)((ui.cursor_index + 1) % (ui.dest_count ? ui.dest_count : 1));
        ui_refresh_current_screen();
    } else if (ui.state == UI_NAME_DEST_SELECT_JUNCTION) {
        if (ui.name_pick_junction_count) {
            ui.name_pick_cursor = (uint8_t)((ui.name_pick_cursor + 1) % ui.name_pick_junction_count);
            ui_show_name_dest_pick();
        }
    } else if (ui.state == UI_TEACH_JUNCTION_PICK) {
        uint8_t range = (uint8_t)(ui.teach_pick_junction_count + 1);
        ui.teach_pick_cursor = (uint8_t)((ui.teach_pick_cursor + 1) % range);
        ui_show_teach_junction_pick();
    } else if (ui.state == UI_TEACH_PASS_THROUGH_PICK) {
        uint8_t range = (uint8_t)(ui.teach_pass_arm_count + 1);
        ui.teach_pass_cursor = (uint8_t)((ui.teach_pass_cursor + 1) % range);
        ui_show_teach_pass_through_pick();
    } else if (ui.state == UI_ADD_ANOTHER || ui.state == UI_INTERRUPT_ADD_ANOTHER ||
               ui.state == UI_ARRIVED_ADD_ANOTHER || ui.state == UI_CONFIGURE_NEW_SITE_CONFIRM) {
        ui.yes_no_toggle = !ui.yes_no_toggle;
        ui_refresh_current_screen();
    } else if (ui.state == UI_SETTINGS_MENU) {
        ui.settings_cursor = (uint8_t)((ui.settings_cursor + 1) % UI_SETTINGS_COUNT);
        ui_show_settings_menu();
    } else if (ui.state == UI_SETTINGS_SET_SPEED) {
        if (ui.pending_speed > UI_SPEED_LEVEL_MIN) ui.pending_speed--;
        ui_show_set_speed();
    }
}

// main.c provides the actual "start driving toward selected[0]" action —
// ui.h owns the menu/state transitions, not line-following/turn execution.
void ui_hook_start_leg(void);
void ui_hook_resume_motors(void);

// Every destination anchor is a dead end -- arriving there means the robot
// is facing INTO it, with the tape for the next leg behind it. Chained
// multi-destination legs (see UI_ARRIVED_CONFIRM below) need a ~180 degree
// turn to face back down the track before BFS can even be computed for the
// next leg, let alone driven -- ui_hook_start_leg() alone (used for leg 0,
// which starts from a stationary robot already facing the right way) isn't
// enough here. main.c's version pivots via the same motor+gyro+sensor-
// interrupt-stop turn already used for in-route turns, then calls
// ui_hook_start_leg() once the tape is reacquired.
void ui_hook_turn_and_start_next_leg(void);

static inline void ui_handle_ok(void) {
    switch (ui.state) {
        case UI_START_MENU:
            ui.state = UI_DEST_MENU;
            ui.cursor_index = 0;
            ui_show_dest_menu();
            break;

        case UI_DEST_MENU:
            if (ui.dest_count > 0 && ui.selected_count < UI_MAX_DEST) {
                ui.selected[ui.selected_count++] = ui.cursor_index;
            }
            ui.state = UI_ADD_ANOTHER;
            ui.yes_no_toggle = 1;
            ui_show_add_another();
            break;

        case UI_ADD_ANOTHER:
            if (ui.yes_no_toggle) {
                ui.state = UI_DEST_MENU;
                ui_show_dest_menu();
            } else {
                ui.state = UI_CONFIRM;
                ui_show_confirm();
            }
            break;

        case UI_CONFIRM:
            ui.current_leg = 0;
            ui.state = UI_RUNNING;
            ui_hook_start_leg();
            break;

        case UI_INTERRUPT_ADD_ANOTHER:
            if (ui.yes_no_toggle) {
                ui.state = UI_INTERRUPT_DEST_MENU;
                ui.cursor_index = 0;
                ui_show_dest_menu();
            } else {
                ui.state = UI_RUNNING;
                ui_hook_resume_motors();
                ui_show_status("Resuming...", ui.dest_names[ui.selected[ui.current_leg]]);
            }
            break;

        case UI_INTERRUPT_DEST_MENU:
            ui.has_queued_job = 1;
            ui.queued_dest_index = ui.cursor_index;
            ui_show_status("Job queued:", ui.dest_names[ui.queued_dest_index]);
            // brief confirmation flash handled by main.c's timing (no delay() in bare-metal main loop)
            ui.state = UI_RUNNING;
            ui_hook_resume_motors();
            break;

        case UI_ARRIVED_CONFIRM:
            // Multi-destination chaining: if more pre-selected destinations
            // remain from the original UI_DEST_MENU/UI_ADD_ANOTHER pick,
            // automatically continue to the next leg instead of asking
            // "add another?" -- that prompt is only for genuinely starting
            // a brand-new, separately-selected run once every pre-selected
            // leg is done. Fixes: current_leg was previously never
            // incremented anywhere, so a 2+ destination run always treated
            // arrival at leg 0 as the end of the whole job.
            if ((uint8_t)(ui.current_leg + 1) < ui.selected_count) {
                ui.current_leg++;
                ui.state = UI_RUNNING;
                // Not ui_hook_start_leg() directly -- the robot is facing
                // into the dead-end it just arrived at (every destination
                // is a dead end) and needs to turn around and reacquire
                // the tape before BFS for the next leg is even meaningful.
                // See ui_hook_turn_and_start_next_leg()'s comment (main.c).
                ui_hook_turn_and_start_next_leg();
            } else {
                ui.state = UI_ARRIVED_ADD_ANOTHER;
                ui.yes_no_toggle = 1;
                ui_show_add_another();
            }
            break;

        case UI_ARRIVED_ADD_ANOTHER:
            if (ui.yes_no_toggle) {
                ui.selected_count = 0;
                ui.cursor_index = 0;
                ui.state = UI_DEST_MENU;
                ui_show_dest_menu();
            } else if (ui.has_queued_job) {
                ui.selected[0] = ui.queued_dest_index;
                ui.selected_count = 1;
                ui.has_queued_job = 0;
                ui.current_leg = 0;
                ui.state = UI_RUNNING;
                ui_hook_start_leg();
            } else {
                ui.state = UI_HELLO;
                ui_show_hello();
            }
            break;

        case UI_INTERRUPTED:
            // Screen says "OK=resume opts" -- was previously unhandled here
            // (fell to default:break, a real dead-end confirmed on
            // hardware: an interrupted delivery could only be abandoned via
            // CANCEL, never resumed). The resume/queue flow already exists
            // and works; route state is preserved by
            // ui_hook_stop_and_interrupt() (main.c), so this just needs to
            // route into it -- EXCEPT when the leg itself is unrecoverable
            // (ui.leg_fatal), in which case "resume" would restart driving
            // against a route that was never valid to begin with. Confirmed
            // on hardware as a real bug: resuming a "no route" abort still
            // called ui_hook_resume_motors(), which blindly restarted the
            // motor and then ran the delivery loop against an empty/zeroed
            // turn plan -- the very first junction hit looked like an
            // instant "arrived" with hopCount==0. Fatal aborts go straight
            // back to Hello instead, same as abandoning via CANCEL.
            if (ui.leg_fatal) {
                ui.leg_fatal = 0;
                ui.selected_count = 0;
                ui.cursor_index = 0;
                ui.has_queued_job = 0;
                ui.state = UI_HELLO;
                ui_show_hello();
                break;
            }
            ui.state = UI_INTERRUPT_ADD_ANOTHER;
            ui.yes_no_toggle = 0; // default No = straight resume, not add-a-job
            ui_show_add_another();
            break;

        case UI_NAME_DEST_SELECT_JUNCTION:
            // Was previously a total dead-end: no case here (fell to
            // default:break), UI_NAME_DEST_ENTER_NAME was never entered by
            // any code path, and eeprom_storage_write_destname() was never
            // called anywhere -- confirmed on hardware, a destination could
            // never actually be created through the UI. No text-entry
            // screen is built (4-button/16x2 constraint, and the name is
            // cosmetic -- routing keys on junction id, not name); instead
            // auto-name and persist immediately via the hook.
            if (ui.name_pick_junction_count == 0) {
                ui_show_settings_menu();
                ui.state = UI_SETTINGS_MENU;
                break;
            }
            if (ui_hook_add_destination(ui.name_pick_cursor)) {
                ui_show_status_P(PSTR("Dest saved"), PSTR(""));
            } else {
                ui_show_status_P(PSTR("Dest save FAIL"), PSTR("(full/no graph)"));
            }
            ui_show_settings_menu();
            ui.state = UI_SETTINGS_MENU;
            break;

        case UI_SETTINGS_MENU:
            ui_show_settings_info();
            ui.state = UI_SETTINGS_INFO;
            break;

        case UI_SETTINGS_INFO:
            // Dispatch into the real flow for whichever item is selected —
            // replaces the four "Needs teach mode" placeholders.
            if (ui.settings_cursor == 0) { // Name Junctions (teach mode)
                ui.state = UI_TEACH_MODE_DRIVE;
                ui.teach_prev_junction_id = 0xFF; // no previous junction yet this session
                ui.teach_prev_entry_arm = ARM_UNSET;
                ui.teach_pending_turn_valid = 0;
                ui_show_status_P(PSTR("Teach: driving"), PSTR("UP/DN OK=stop"));
                ui_hook_enter_teach_drive();
            } else if (ui.settings_cursor == 1) { // Name Destinations
                ui.name_pick_junction_count = ui_hook_get_junction_count();
                ui.name_pick_cursor = 0;
                ui.state = UI_NAME_DEST_SELECT_JUNCTION;
                ui_show_name_dest_pick();
            } else if (ui.settings_cursor == 2) { // Delete Destination
                ui.cursor_index = 0;
                ui.state = UI_DELETE_DEST_SELECT;
                ui_show_delete_dest();
            } else if (ui.settings_cursor == 3) { // Compute Routes
                ui.state = UI_COMPUTE_ROUTES_RUNNING;
                ui_show_status_P(PSTR("Computing..."), PSTR(""));
                uint8_t ok = ui_hook_compute_all_routes();
                ui.state = UI_COMPUTE_ROUTES_DONE;
                ui_show_status_P(ok ? PSTR("Routes computed") : PSTR("Compute FAILED"), PSTR("OK to continue"));
            } else if (ui.settings_cursor == 4) { // Configure New Site
                ui.state = UI_CONFIGURE_NEW_SITE_CONFIRM;
                ui.yes_no_toggle = 0; // default No -- destructive action
                ui_show_status_P(PSTR("Erase all data?"), ui.yes_no_toggle ? PSTR("> Yes") : PSTR("> No"));
            } else { // Set Speed
                ui.state = UI_SETTINGS_SET_SPEED;
                ui.pending_speed = ui_hook_get_speed_level();
                ui_show_set_speed();
            }
            break;

        case UI_DELETE_DEST_SELECT:
            if (ui.dest_count == 0) {
                ui_show_settings_menu();
                ui.state = UI_SETTINGS_MENU;
                break;
            }
            ui_hook_delete_destination(ui.cursor_index);
            ui.cursor_index = 0;
            ui_show_status_P(PSTR("Dest deleted"), PSTR(""));
            ui_show_settings_menu();
            ui.state = UI_SETTINGS_MENU;
            break;

        case UI_COMPUTE_ROUTES_DONE:
            ui_show_settings_menu();
            ui.state = UI_SETTINGS_MENU;
            break;

        case UI_CONFIGURE_NEW_SITE_CONFIRM:
            if (ui.yes_no_toggle) {
                ui.state = UI_CONFIGURE_NEW_SITE_ERASING;
                ui_show_status_P(PSTR("Erasing..."), PSTR(""));
                ui_hook_erase_site();
                ui_show_settings_menu();
                ui.state = UI_SETTINGS_MENU;
            } else {
                ui_show_settings_menu();
                ui.state = UI_SETTINGS_MENU;
            }
            break;

        case UI_SETTINGS_SET_SPEED:
            ui_hook_set_base_speed(ui.pending_speed);
            ui_show_status_P(PSTR("Speed saved"), PSTR(""));
            ui_show_settings_menu();
            ui.state = UI_SETTINGS_MENU;
            break;

        // Junction-hit picker: OK confirms whichever cursor position is
        // selected ("New" or an existing junction id) -- see
        // ui_hook_teach_junction_picked() in main.c, which reads
        // ui.teach_pick_cursor itself and drives the rest of the arrival
        // flow (same acknowledgement/pivot states as before).
        case UI_TEACH_JUNCTION_PICK:
            ui_hook_teach_junction_picked();
            break;

        // Pass-through sub-picker: cursor 0 falls through to the normal
        // new-arm pivot flow; cursor 1..arm_count picks an EXISTING arm to
        // treat this crossing as -- see ui_hook_teach_pass_through_picked()
        // (main.c), which reads ui.teach_pass_cursor itself.
        case UI_TEACH_PASS_THROUGH_PICK:
            ui_hook_teach_pass_through_picked();
            break;

        // Teach-mode acknowledgement screens: main.c's
        // teach_handle_junction_pick_confirmed() lands here after logging a
        // junction/leg, showing "New junction"/"Leg logged" + "OK to
        // continue" -- OK's job is just to return to manual driving so the
        // technician can keep going. Confirmed on hardware as a real gap:
        // these 4 states previously fell through to `default: break`,
        // meaning OK did nothing at all here and teach mode was stuck
        // right after the first successful junction decode.
        case UI_TEACH_NEW_JUNCTION_PROMPT:
        case UI_TEACH_NAME_JUNCTION_PROMPT:
        case UI_TEACH_LEG_LOGGED:
            ui.state = UI_TEACH_MODE_DRIVE;
            ui_show_status_P(PSTR("Teach: driving"), PSTR("UP/DN OK=stop"));
            break;

        // "Arrived" screen (junction has a previous one to link back to):
        // OK here does NOT return to driving -- it starts the explicit
        // pivot-measurement window instead, since the technician is about
        // to hand-turn the chassis and the heading accumulator must be
        // reset at exactly this moment, not at arrival or at the end of
        // driving. See ui_hook_teach_start_turn() in main.c.
        case UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT:
            ui_hook_teach_start_turn();
            break;

        // "Pivot now" screen: OK marks the END of the hand pivot. Compute
        // the heading delta from exactly this window and write the leg --
        // see ui_hook_teach_finish_turn() in main.c. That call itself sets
        // ui.state to UI_TEACH_LEG_LOGGED and redraws the screen, so
        // nothing further happens here.
        case UI_TEACH_TURN_MEASURE:
            ui_hook_teach_finish_turn();
            break;

        default:
            break;
    }
}

void ui_hook_stop_and_interrupt(void); // main.c: stop motors, snapshot state for resume

static inline void ui_handle_cancel(void) {
    if (ui.state == UI_RUNNING) {
        ui_hook_stop_and_interrupt();
        ui.state = UI_INTERRUPTED;
        ui_show_interrupted();
    } else if (ui.state == UI_SETTINGS_MENU) {
        // Top of Settings: CANCEL exits Settings entirely, back to Hello.
        ui.selected_count = 0;
        ui.cursor_index = 0;
        ui.has_queued_job = 0;
        ui.state = UI_HELLO;
        ui_show_hello();
    } else if (ui.state == UI_SETTINGS_INFO ||
               ui.state == UI_NAME_DEST_SELECT_JUNCTION ||
               ui.state == UI_DELETE_DEST_SELECT ||
               ui.state == UI_COMPUTE_ROUTES_DONE ||
               ui.state == UI_CONFIGURE_NEW_SITE_CONFIRM) {
        // Any Settings sub-screen goes back to the Settings menu, not all
        // the way to Hello -- confirmed on hardware as a real problem:
        // CANCEL used to eject to Hello (full reset) from anywhere,
        // including screens reached from inside Settings, which felt
        // broken/disorienting. None of these states own motors, so no
        // ui_hook_stop_motors() call is needed (unlike the teach branch
        // below).
        ui.state = UI_SETTINGS_MENU;
        ui_show_settings_menu();
    } else if (ui.state == UI_SETTINGS_SET_SPEED) {
        // Discard pending_speed without saving -- ui.pending_speed is
        // scratch, never written to EEPROM until ui_hook_set_base_speed()
        // is called from OK, so simply abandoning it here is sufficient.
        ui_show_settings_menu();
        ui.state = UI_SETTINGS_MENU;
    } else if (ui.state == UI_TEACH_MODE_DRIVE || ui.state == UI_TEACH_JUNCTION_PICK ||
               ui.state == UI_TEACH_PASS_THROUGH_PICK ||
               ui.state == UI_TEACH_NEW_JUNCTION_PROMPT ||
               ui.state == UI_TEACH_NAME_JUNCTION_PROMPT || ui.state == UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT ||
               ui.state == UI_TEACH_LEG_LOGGED || ui.state == UI_TEACH_TURN_MEASURE) {
        // Teach-mode sub-screens go back to Settings, not all the way to
        // HELLO -- confirmed on hardware as a real problem: the generic
        // catch-all below sent CANCEL from anywhere straight to HELLO
        // regardless of how deep the technician was into teaching, which
        // felt broken/disorienting mid-session. main.c's own CANCEL check
        // inside UI_TEACH_MODE_DRIVE (motor_stop + go to UI_SETTINGS_MENU)
        // already does the right thing for that specific state; this
        // covers the other teach sub-states main.c doesn't check directly.
        ui_hook_stop_motors();
        ui_show_settings_menu();
        ui.state = UI_SETTINGS_MENU;
    } else {
        ui.selected_count = 0;
        ui.cursor_index = 0;
        ui.has_queued_job = 0;
        ui.state = UI_HELLO;
        ui_show_hello();
    }
}

// Call once per main-loop iteration. Debounces + edge-detects the
// resistor-ladder button read, including UP's 5s-hold-for-Settings
// behavior (ported verbatim from sketch_jul13a's millis()-based logic,
// substituting timer_ms_now() for millis()).
void ui_hook_get_time_ms(uint32_t *out); // main.c supplies timer_ms_now()

// Single shared debounce for the resistor-ladder button read, used by both
// ui_poll_buttons() below and main.c's UI_TEACH_MODE_DRIVE loop (via
// ui.btn_debounced) -- previously these were two independent debounced
// state machines sampling the same physical ADC signal every tick, which
// could disagree and race (confirmed root cause of "press DOWN, get
// CANCEL" and worsened jitter). Now there is exactly one debounce
// computation per tick, called once from ui_poll_buttons(), consumed by
// both. Module-static, not ui_ctx_t, to keep growth off the SRAM-tight
// struct.
#define UI_BTN_DEBOUNCE_COUNT 3
static uint8_t s_btn_debounced = BTN_ADC_NONE;
static uint8_t s_btn_candidate = BTN_ADC_NONE;
static uint8_t s_btn_candidate_count = 0;

static inline uint8_t ui_btn_read_debounced(void) {
    uint8_t raw = ui_read_button_();
    if (raw == s_btn_debounced) {
        s_btn_candidate_count = 0;
    } else if (raw == s_btn_candidate) {
        s_btn_candidate_count++;
        if (s_btn_candidate_count >= UI_BTN_DEBOUNCE_COUNT) {
            s_btn_debounced = raw;
            s_btn_candidate_count = 0;
        }
    } else {
        s_btn_candidate = raw;
        s_btn_candidate_count = 1;
    }
    return s_btn_debounced;
}

static inline void ui_poll_buttons(void) {
    uint32_t now;
    ui_hook_get_time_ms(&now);

    uint8_t btn = ui_btn_read_debounced();
    ui.btn_debounced = btn;

    if (btn == BTN_ADC_UP) {
        if (ui.last_btn != BTN_ADC_UP) {
            ui.btn_press_start_ms = now;
            ui.up_long_press_triggered = 0;
        } else if (!ui.up_long_press_triggered) {
            if (now - ui.btn_press_start_ms >= UI_LONGPRESS_MS) {
                if (ui.state != UI_RUNNING && ui.state != UI_TEACH_MODE_DRIVE) {
                    ui_enter_settings();
                }
                ui.up_long_press_triggered = 1;
            }
        }
    } else {
        if (ui.last_btn == BTN_ADC_UP && !ui.up_long_press_triggered) {
            if (ui.state != UI_TEACH_MODE_DRIVE) ui_handle_up();
        }
    }

    // UI_TEACH_MODE_DRIVE owns button semantics exclusively via main.c's
    // own loop (reads ui.btn_debounced directly) -- this dispatch used to
    // fire unconditionally here too, racing main.c's own CANCEL check with
    // an independently-timed debounce. Only the ADC sampling/debounce
    // above still runs unconditionally every tick (needed for consistent
    // timing); dispatch is suppressed for this one state.
    if (ui.state != UI_TEACH_MODE_DRIVE) {
        if (btn != ui.last_btn && btn != BTN_ADC_NONE && btn != BTN_ADC_UP) {
            if (btn == BTN_ADC_DOWN) ui_handle_down();
            else if (btn == BTN_ADC_OK) ui_handle_ok();
            else if (btn == BTN_ADC_CANCEL) ui_handle_cancel();
        }
    }

    ui.last_btn = btn;
}

static inline void ui_init(void) {
    memset(&ui, 0, sizeof(ui));
    ui_buttons_init();
    ui.state = UI_HELLO;
    ui.yes_no_toggle = 1;
}
