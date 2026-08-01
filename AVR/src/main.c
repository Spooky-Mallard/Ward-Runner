#define F_CPU 16000000UL
#include "drivers/buzzer.h"
#include "drivers/i2c.h"
#include "drivers/ir_line.h"
#include "drivers/motor.h"
#include "drivers/mpu6050.h"
#include "drivers/timer_ms.h"
#include "drivers/turn_gyro.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include "drivers/watchdog.h"
#include "graph.h"
#include "sonar_poll.h"
#include "ui.h"
#include <avr/interrupt.h>
#include <avr/io.h>
#include <string.h>
#include <util/delay.h>

// Bounded retry for mpu6050_init() at boot -- see the call site (main())
// for why: the gyro's I2C wake-from-sleep write can fail if power/I2C
// aren't fully settled yet, and previously nothing ever retried it.
// 20 attempts * 100ms = up to 2s of retrying before giving up and
// surfacing a clear failure, rather than either trying exactly once or
// hanging indefinitely on genuinely dead hardware.
#define MPU6050_INIT_MAX_ATTEMPTS 20
#define MPU6050_INIT_RETRY_DELAY_MS 100

// Hardware fact, not tunable: this chassis's motors simply do not turn at
// all below this PWM duty cycle -- confirmed on hardware across a wide
// speed sweep, and the threshold drifts UP as the battery drains, so it
// must be respected as a hard floor, never treated as just "slow." Every
// derived speed below is clamped to never cross under this.
#define SPEED_FLOOR 170

// Settings -> "Set Speed" exposes 10 discrete levels instead of a raw
// 0-255 PWM value, precisely BECAUSE the usable range only starts at
// SPEED_FLOOR -- a raw 0-255 slider would let the operator pick a dead
// value that silently does nothing. Level 1 = SPEED_FLOOR, level 10 = 255
// (the ceiling), evenly stepped in between.
#define SPEED_LEVEL_MIN 1
#define SPEED_LEVEL_MAX 10
#define SPEED_LEVEL_STEP ((255 - SPEED_FLOOR) / (SPEED_LEVEL_MAX - SPEED_LEVEL_MIN))
#define LINE_SPEED_DEFAULT_LEVEL 3 // -> 188, a reasonable default within the safe range

static uint8_t speed_level_to_raw(uint8_t level) {
    if (level < SPEED_LEVEL_MIN) level = SPEED_LEVEL_MIN;
    if (level > SPEED_LEVEL_MAX) level = SPEED_LEVEL_MAX;
    uint16_t raw = (uint16_t)SPEED_FLOOR + (uint16_t)(level - SPEED_LEVEL_MIN) * SPEED_LEVEL_STEP;
    return (raw > 255) ? 255 : (uint8_t)raw;
}

// Inverse of speed_level_to_raw() -- used only to initialize the Set Speed
// screen's cursor to whatever level the currently-saved raw speed nearest
// matches, so re-opening the screen shows something sensible rather than
// always resetting to the default level.
static uint8_t speed_raw_to_level(uint8_t raw) {
    if (raw <= SPEED_FLOOR) return SPEED_LEVEL_MIN;
    uint16_t level = SPEED_LEVEL_MIN + ((uint16_t)(raw - SPEED_FLOOR) + (SPEED_LEVEL_STEP / 2)) / SPEED_LEVEL_STEP;
    return (level > SPEED_LEVEL_MAX) ? SPEED_LEVEL_MAX : (uint8_t)level;
}

#define JUNCTION_DEBOUNCE_LOOPS 5
#define JUNCTION_SWEEP_MAX_LOOPS 40
#define OBSTACLE_DISTANCE_CM 15
#define SONAR_POLL_INTERVAL_MS 200

// Bug fix: g_slow_steer_speed/g_scan_speed used to be a large fraction of
// g_line_speed -- at any real base speed this put them low enough to sit
// at or below the motor's real stall threshold under actual wheel/ground
// friction (a differential pivot needs more torque than straight-line
// rolling). Confirmed on hardware across multiple base speeds: the slow
// side would audibly try to turn but not actually move without a manual
// nudge, even though full-speed turns worked fine -- proving the motors
// were never the problem, only these specific duty cycles being too low.
// Fix: small FIXED offsets below full speed, both clamped to SPEED_FLOOR,
// never a percentage.
#define SLOW_STEER_OFFSET 8
#define SCAN_SPEED_OFFSET 8

// Teach mode is manually driven (UP/DOWN), same as normal line-following
// driving -- there is no reason for it to run at a different speed, so it
// no longer has its own derived value; every former g_teach_drive_speed
// use now reads g_line_speed directly.
static uint8_t g_line_speed;
static uint8_t g_slow_steer_speed;
static uint8_t g_scan_speed;

static Junction s_junction_scratch;
static char s_lcd_line1[17];
static char s_lcd_line2[17];
static char s_lcd_numbuf[8];
static GraphHeader s_hdr_scratch;
static char s_destname_scratch[DEST_NAME_LEN];

static void recompute_derived_speeds(void) {
    g_slow_steer_speed = (g_line_speed > SPEED_FLOOR + SLOW_STEER_OFFSET) ? (uint8_t)(g_line_speed - SLOW_STEER_OFFSET) : SPEED_FLOOR;
    g_scan_speed = (g_line_speed > SPEED_FLOOR + SCAN_SPEED_OFFSET) ? (uint8_t)(g_line_speed - SCAN_SPEED_OFFSET) : SPEED_FLOOR;
}

// EEPROM still stores a single raw byte (unchanged layout) -- levels are a
// UI-layer concept only, converted at this boundary, so eeprom_storage.h
// needed no changes.
uint8_t ui_hook_get_base_speed(void) {
    uint8_t saved = eeprom_storage_read_base_speed();
    return (saved == EEPROM_BASE_SPEED_UNSET) ? speed_level_to_raw(LINE_SPEED_DEFAULT_LEVEL) : saved;
}

// The Set Speed screen operates in levels (1-10), not raw PWM values --
// this is what it reads to initialize its cursor when entered.
uint8_t ui_hook_get_speed_level(void) {
    uint8_t saved = eeprom_storage_read_base_speed();
    return (saved == EEPROM_BASE_SPEED_UNSET) ? LINE_SPEED_DEFAULT_LEVEL : speed_raw_to_level(saved);
}

void ui_hook_set_base_speed(uint8_t level) {
    uint8_t raw = speed_level_to_raw(level);
    eeprom_storage_write_base_speed(raw);
    g_line_speed = raw;
    recompute_derived_speeds();
}

typedef enum { TRACK_CENTER, TRACK_LEFT, TRACK_RIGHT } TrackHistory;
static TrackHistory g_last_active = TRACK_CENTER;

static float g_gyro_bias_z = 0.0f;

// Junction-hit debounce: all-3-sensors held for JUNCTION_DEBOUNCE_LOOPS
// consecutive ticks counts as one hit. Also bounds how long the all-3
// window is allowed to run before being reset uncounted -- a real
// junction crossing is short (robot drives straight through it); a wide
// physical turn can briefly saturate all three sensors too, but that
// saturation lasts much longer. Anything held past
// JUNCTION_SWEEP_MAX_LOOPS is treated as a turn artifact, not a hit.
static uint16_t g_all_active_count = 0;

static uint8_t junction_arrival_update(uint8_t l, uint8_t m, uint8_t r) {
    if (l && m && r) {
        g_all_active_count++;
        if (g_all_active_count == JUNCTION_DEBOUNCE_LOOPS)
            return 1;
        if (g_all_active_count > JUNCTION_SWEEP_MAX_LOOPS) {
            g_all_active_count = JUNCTION_SWEEP_MAX_LOOPS;
        }
    } else {
        g_all_active_count = 0;
    }
    return 0;
}

static void junction_arrival_reset(void) { g_all_active_count = 0; }

static void line_follow_trace(uint8_t l, uint8_t m, uint8_t r) {
    static uint8_t s_trace_last_l = 0xFF, s_trace_last_m = 0xFF, s_trace_last_r = 0xFF;
    static TrackHistory s_trace_last_active = TRACK_CENTER;
    if (l != s_trace_last_l || m != s_trace_last_m || r != s_trace_last_r ||
        g_last_active != s_trace_last_active) {
        uart_print_str_P(PSTR("lf L="));
        uart_print_int((int16_t)l);
        uart_print_str_P(PSTR(" M="));
        uart_print_int((int16_t)m);
        uart_print_str_P(PSTR(" R="));
        uart_print_int((int16_t)r);
        uart_print_str_P(PSTR(" last_active="));
        uart_print_int((int16_t)g_last_active);
        uart_println();
        s_trace_last_l = l;
        s_trace_last_m = m;
        s_trace_last_r = r;
        s_trace_last_active = g_last_active;
    }
}

// Proportional line-follow error, replacing the old fixed two-speed
// (full/slow) bang-bang steering. Confirmed on hardware as necessary: a
// fixed correction is either too weak to actually turn (motors stall
// below SPEED_FLOOR) or, once strong enough to move, too strong to stop
// AT center -- the robot overshoots past the tape and ends up drifting to
// the opposite side, then overcorrects back, oscillating across the tape
// instead of tracking it. With only 3 binary sensors there is no
// continuous error signal, but the 5 physically meaningful on-track
// patterns still form a coarse gradient from "hard right of tape" to
// "hard left of tape" -- scaling the correction by how far off-center the
// CURRENT pattern indicates (not just its direction) fixes both failure
// modes at once: small error -> gentle nudge that's still above the motor
// stall floor once combined with base speed, large error -> a stronger
// pull that still fits under the 255 ceiling.
//
// Error sign convention: negative = the LEFT sensor sees tape (robot has
// drifted RIGHT of the tape); positive = the RIGHT sensor sees tape
// (robot has drifted LEFT of the tape). Magnitude scales with how far off
// center the current reading indicates. line_follow_apply_error() below
// is what actually maps this sign to motor_a/motor_b -- see its own
// comment for the hardware-confirmed direction check.
#define LINE_FOLLOW_ERROR_GAIN 18 // PWM units of correction per unit of error

// D term: reacts to how fast the error is changing, on top of the existing
// P term above -- lets the controller correct harder on a fast drift (e.g.
// a curve) without needing a permanently higher P gain that would make it
// twitchy when centered.
#define LINE_FOLLOW_D_GAIN 6 // PWM units of correction per unit of error/tick

// I term: accumulates persistent error so a long sweeping curve, where P
// alone settles at a steady offset and never quite pulls back to centre,
// keeps building correction until it does. This is the case that sent the
// robot off the tape on wide bends at higher speeds -- P's output was
// simply too small to finish the turn, and D contributes nothing while the
// error is constant.
//
// The integrator needs bounding, hard: the error signal is only 5 discrete
// values, so a robot sitting at error=2 through a long curve would wind the
// accumulator up without limit and then overshoot wildly on the way out.
// Two guards, both necessary:
//   - the accumulator itself is clamped to +/-LINE_FOLLOW_I_CLAMP, so its
//     contribution can never exceed roughly one P step;
//   - it is reset to 0 whenever the error crosses zero or the line is lost
//     (see line_follow_step()), since accumulated history from before a
//     direction change is actively misleading afterwards.
// Gain is deliberately small relative to P -- I is a slow trim, not a
// primary response.
#define LINE_FOLLOW_I_GAIN 1    // PWM units per accumulated error-tick
#define LINE_FOLLOW_I_CLAMP 20  // max |accumulator|, bounds I's authority

// Nominal main loop period. Matches the old flat _delay_ms(10) this
// replaces, so JUNCTION_DEBOUNCE_LOOPS/JUNCTION_SWEEP_MAX_LOOPS (tuned in
// units of loop ticks, not ms) keep meaning the same real-world duration.
#define LINE_FOLLOW_TICK_MS 10

static int8_t line_follow_error(uint8_t l, uint8_t m, uint8_t r) {
    if (!l && m && !r) return 0;  // centered
    if (l && m && !r) return -1;  // drifted slightly right of tape (left sensor sees it)
    if (!l && m && r) return 1;   // drifted slightly left of tape (right sensor sees it)
    if (l && !m && !r) return -2; // drifted hard right of tape
    if (!l && !m && r) return 2;  // drifted hard left of tape
    return 0; // l&&m&&r and all-dark are handled as special cases by the caller, never reach here
}

static int8_t g_line_follow_prev_error = 0;
static int16_t g_line_follow_integral = 0;

// How many consecutive all-white ticks count as a genuinely lost line,
// rather than a momentary dropout (tape gap, sensor bouncing over a seam,
// crossing a junction patch at an angle). At LINE_FOLLOW_TICK_MS this is
// ~120ms of continuous blindness before the in-place search is triggered.
// Tuned to be well clear of the transient dropouts seen on hardware, which
// lasted one or two ticks.
#define LINE_LOST_TICKS 12
static uint8_t g_line_lost_ticks = 0;

// Defined further down, next to the other gyro-pivot routines (it needs
// mpu6050 + g_gyro_bias_z, declared below), but called from
// line_follow_step() above them.
static void line_search_for_tape(void);

static void line_follow_apply_error(int8_t error) {
    // Sign check against the two branches confirmed correct on hardware
    // earlier this session: l&&!r (drifted right, error=-2 here) needs
    // motor_a=slow/motor_b=fast; r&&!l (drifted left, error=+2 here)
    // needs motor_a=fast/motor_b=slow. So motor_a moves WITH the error's
    // sign (negative error -> a decreases) and motor_b moves AGAINST it.
    //
    // D term: derivative = error - previous tick's error. Only meaningful
    // because the main loop now runs line_follow_step() on a fixed
    // LINE_FOLLOW_TICK_MS cadence (see main loop below) -- with a constant
    // dt, "change per tick" scaled by a gain already stands in for
    // "change per second" scaled by a smaller gain, no division needed.
    // Deadband is implicit: error == prev_error (most ticks, since the
    // signal only has 5 possible values) gives derivative == 0, so D only
    // ever fires on an actual state transition, not on repeated identical
    // readings.
    int8_t derivative = (int8_t)(error - g_line_follow_prev_error);
    g_line_follow_prev_error = error;

    // I term: accumulate, but zero the history the moment the error changes
    // sign -- what was accumulated while drifting one way is worse than
    // useless once the robot has crossed the tape and is drifting the other.
    if ((error > 0 && g_line_follow_integral < 0) || (error < 0 && g_line_follow_integral > 0) ||
        error == 0) {
        g_line_follow_integral = 0;
    }
    g_line_follow_integral += error;
    if (g_line_follow_integral > LINE_FOLLOW_I_CLAMP) g_line_follow_integral = LINE_FOLLOW_I_CLAMP;
    if (g_line_follow_integral < -LINE_FOLLOW_I_CLAMP) g_line_follow_integral = -LINE_FOLLOW_I_CLAMP;

    int16_t correction = (int16_t)error * LINE_FOLLOW_ERROR_GAIN +
                         (int16_t)derivative * LINE_FOLLOW_D_GAIN +
                         g_line_follow_integral * LINE_FOLLOW_I_GAIN;
    int16_t a = (int16_t)g_line_speed + correction;
    int16_t b = (int16_t)g_line_speed - correction;
    if (a < SPEED_FLOOR) a = SPEED_FLOOR;
    if (a > 255) a = 255;
    if (b < SPEED_FLOOR) b = SPEED_FLOOR;
    if (b > 255) b = 255;
    motor_a_forward((uint8_t)a);
    motor_b_forward((uint8_t)b);
    // g_last_active tracks which side the tape was last seen on, and is
    // what the dropout and search paths steer by. It is updated ONLY when
    // the sensors actually indicate a side: a centred reading leaves it
    // alone rather than clearing it to TRACK_CENTER. Clearing on centre
    // threw away the direction information exactly when it was about to be
    // needed -- a brief centred tick between drifting off one side and
    // losing the line entirely would erase the only clue about which way
    // the tape went, and the recovery would then guess.
    if (error > 0) g_last_active = TRACK_LEFT;
    else if (error < 0) g_last_active = TRACK_RIGHT;
}

static void line_follow_step(uint8_t l, uint8_t m, uint8_t r) {
    line_follow_trace(l, m, r);
    if (l && m && r) {
        // Leaving the proportional branch -- reset the D term's memory so
        // the first tick back doesn't compute a derivative against a
        // stale error from before the scan-recovery detour (which would
        // read as an artificially huge, meaningless "fast drift").
        g_line_follow_prev_error = 0;
        g_line_follow_integral = 0;
        if (g_last_active == TRACK_LEFT) {
            motor_a_forward(g_scan_speed);
            motor_b_reverse(g_scan_speed);
        } else if (g_last_active == TRACK_RIGHT) {
            motor_a_reverse(g_scan_speed);
            motor_b_forward(g_scan_speed);
        } else {
            motor_forward(g_slow_steer_speed);
        }
    } else if (!l && !m && !r) {
        // D history is reset (a derivative measured across a gap in the
        // signal is meaningless), but the INTEGRATOR is deliberately kept:
        // losing the tape mid-curve is exactly when the accumulated
        // correction matters most.
        g_line_follow_prev_error = 0;

        // A momentary dropout is NOT a lost line. Tape gaps, a sensor
        // bouncing over a seam, or crossing a junction patch at an angle
        // all produce one or two all-white ticks while the robot is
        // perfectly on track. Searching on the first such tick made the
        // robot stop and pivot constantly on straights -- confirmed on
        // hardware, with most searches reporting the tape found at
        // accum=0.00, i.e. before the sweep had moved at all.
        //
        // So: keep steering the way we already were for a short grace
        // period, and only fall back to the in-place search once the tape
        // has genuinely been absent for LINE_LOST_TICKS consecutive ticks.
        g_line_lost_ticks++;
        if (g_line_lost_ticks < LINE_LOST_TICKS) {
            // Hold the previous correction rather than driving straight:
            // snapping to straight during a gap is what used to walk the
            // robot off a bend. Inner-wheel speed scales with the retained
            // integrator, so the harder it was working, the harder it
            // keeps pulling.
            int16_t recovery_inner = (int16_t)g_slow_steer_speed -
                                     (g_line_follow_integral < 0 ? -g_line_follow_integral
                                                                 : g_line_follow_integral);
            if (recovery_inner < SPEED_FLOOR) recovery_inner = SPEED_FLOOR;

            if (g_last_active == TRACK_RIGHT) {
                motor_a_forward((uint8_t)recovery_inner);
                motor_b_forward(g_line_speed);
            } else if (g_last_active == TRACK_LEFT) {
                motor_a_forward(g_line_speed);
                motor_b_forward((uint8_t)recovery_inner);
            } else {
                motor_forward(g_slow_steer_speed);
            }
        } else {
            // Genuinely lost. Driving on while blind only compounds the
            // error -- on a wide bend this chassis cannot corner tightly
            // enough at a usable speed, so every further centimetre puts
            // the tape further away. Stop and sweep in place instead; a
            // pivot costs no forward travel, so a wrong guess stays
            // recoverable.
            motor_stop();
            line_search_for_tape();
            g_line_lost_ticks = 0;
        }
    } else {
        g_line_lost_ticks = 0;
        // All 5 remaining on-track patterns (centered, slight/hard drift
        // either side) go through the proportional controller.
        line_follow_apply_error(line_follow_error(l, m, r));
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
        // Sign is used as measured. The MPU6050's Z convention already
        // matches delivery's (positive = clockwise = rotate_clockwise()).
        // A negation was added here when turns played back mirrored, but
        // the real cause was that pivots were being attributed to the
        // wrong junction entirely -- with that fixed, the negation itself
        // became the thing inverting them. Confirmed on hardware both
        // ways.
        g_leg_heading_accum += corrected_dps * ((float)dt_ms / 1000.0f);
    } else {
        // Visibility fix: this failure was previously silent -- a dead/
        // disconnected I2C read would produce exactly "always reads 0
        // degrees no matter how far you actually turned it," identical to
        // the symptom already fixed once (integrate_step not being called
        // at all). Distinguishing the two needs this to be visible.
        uart_print_str_P(PSTR("!! gyro read failed during heading integration"));
        uart_println();
    }
}

static void teach_heading_reset(void) {
    g_leg_heading_accum = 0.0f;
    g_last_heading_sample_ms = timer_ms_now();
}

static void teach_hdr_note_new_junction(uint8_t new_junction_id) {
    if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK)
        return;
    if (s_hdr_scratch.junctionCount >= MAX_JUNCTIONS)
        return;
    s_hdr_scratch.junctionCount++;
    if (new_junction_id == 0) {
        // Fixed home design: the very first junction ever taught for this
        // graph (id 0, which can only be assigned once -- ids are never
        // reused) is permanently the robot's home/start position, the
        // point every route's BFS/turn-plan is computed FROM. Made
        // explicit here rather than left as an unstated coincidence of
        // auto-numbering -- confirmed on hardware as a real point of
        // confusion ("where does it start counting from?").
        s_hdr_scratch.homeJunctionId = 0;
        uart_print_str_P(PSTR("Teach: junction 0 recorded as HOME (route start point)."));
        uart_println();
    }
    eeprom_storage_write_header(&s_hdr_scratch);
}

static uint8_t g_teach_pending_junction_id = 0xFF;

// chosen_id/is_new come from ui_hook_teach_junction_picked() below, which
// reads ui.teach_pick_cursor (0 = "New", 1..count = existing id cursor-1)
// -- no marker to decode, no possible "did not decode" fault anymore: a
// junction hit is always valid once the operator confirms a pick.
static void teach_handle_junction_pick_confirmed(uint8_t chosen_id, uint8_t is_new) {
    motor_stop();

    if (is_new) {
        memset(&s_junction_scratch, 0, sizeof(s_junction_scratch));
        s_junction_scratch.id = chosen_id;
        s_junction_scratch.numArms = 0;
        s_junction_scratch.name[0] = 'J';
        s_junction_scratch.name[1] = '-';
        utoa(chosen_id, &s_junction_scratch.name[2], 10);
        for (uint8_t a = 0; a < MAX_ARMS; a++) {
            s_junction_scratch.destJunction[a] = ARM_UNSET;
            s_junction_scratch.destArm[a] = ARM_UNSET;
        }
        // TURN_UNSET, not the memset's 0 -- 0 is a legitimate taught turn
        // (straight through), so it cannot double as "never taught."
        for (uint8_t e = 0; e < MAX_ARMS; e++)
            for (uint8_t x = 0; x < MAX_ARMS; x++) s_junction_scratch.turn[e][x] = TURN_UNSET;
        eeprom_storage_write_junction(chosen_id, &s_junction_scratch);
        teach_hdr_note_new_junction(chosen_id);
    } else {
        eeprom_storage_read_junction(chosen_id, &s_junction_scratch);
    }

    uint8_t cur_num_arms = s_junction_scratch.numArms;
    g_teach_pending_junction_id = chosen_id;

    if (ui.teach_prev_junction_id == 0xFF) {
        // Bug fix: resuming a session by Link-ing to an existing junction
        // that already has arms used to always assume a brand NEW arm was
        // about to be taught (teach_prev_exit_arm = cur_num_arms, next
        // free slot) -- there was no way to instead say "I'm just
        // resuming here via an already-known arm, don't burn a new slot."
        // Confirmed on hardware as a real bug: re-entering teach mode (or
        // Cancel + restart) and Link-ing to an already-taught junction as
        // the FIRST crossing always created a duplicate arm pointing at
        // the same neighbor, exactly the same failure the mid-session
        // pass-through picker (below) already fixes -- this path just
        // never routed into it. Same fix here: offer the sub-picker
        // whenever the junction has existing arms, regardless of whether
        // this is the first or a later crossing.
        if (!is_new && cur_num_arms > 0) {
            ui.teach_pass_arm_count = cur_num_arms;
            ui.teach_pass_cursor = 0;
            ui.state = UI_TEACH_PASS_THROUGH_PICK;
            ui_show_teach_pass_through_pick();
            return;
        }

        ui.teach_new_junction_id = chosen_id;

        uart_print_str_P(PSTR("Teach: first junction of session, id="));
        uart_print_int((int16_t)chosen_id);
        uart_println();

        utoa(chosen_id, s_lcd_numbuf, 10);
        strcpy(s_lcd_line2, "id=");
        strcat(s_lcd_line2, s_lcd_numbuf);
        strcat(s_lcd_line2, " OK=continue");
        // "New junction" text is only literally accurate when is_new is
        // true. When resuming a session at an already-taught junction
        // (operator picked "Link" as the very first crossing, to extend
        // an existing junction with another arm -- e.g. adding a second
        // branch off J2 after an earlier session already taught J0-J1-J2),
        // this is really "resuming at" that junction, not creating one.
        ui_show_status(is_new ? "New junction" : "Resume at Jn", s_lcd_line2);

        ui.state = UI_TEACH_NEW_JUNCTION_PROMPT;
        ui.teach_prev_junction_id = chosen_id;
        // Bug fix: this used to hardcode arm 0 unconditionally, correct
        // only for a genuinely new junction (which has no arms yet). When
        // resuming at an EXISTING junction to add another arm, the next
        // leg driven from here must land in that junction's actual next
        // free slot, not always slot 0 -- otherwise a second arm taught
        // this way would collide with (and overwrite) an arm the junction
        // already has, corrupting the graph. cur_num_arms was already read
        // above from the existing record.
        ui.teach_prev_exit_arm = is_new ? 0 : cur_num_arms;
        // Session started here -- the robot was placed at this junction
        // rather than driven into it, so there is no arm it arrived on and
        // no through-turn to record when it departs.
        ui.teach_prev_entry_arm = ARM_UNSET;
        ui.teach_pending_turn_valid = 0;
        g_teach_pending_junction_id = 0xFF;
        return;
    }

    // Junction has existing arms (whether full or not): offer the
    // pass-through sub-picker instead of assuming a new arm is being
    // created. This is the ONLY way to get past a MAX_ARMS-full junction
    // that lies on the physical path to somewhere still unexplored --
    // confirmed on hardware as a real dead-end otherwise (e.g. a junction
    // with 4 real neighbors that must also be physically re-crossed to
    // reach a fifth region of the track). Pass-through writes nothing to
    // this junction's record, so MAX_ARMS does not apply to it at all.
    if (cur_num_arms > 0) {
        ui.teach_pass_arm_count = cur_num_arms;
        ui.teach_pass_cursor = 0; // default to "New arm here"
        ui.state = UI_TEACH_PASS_THROUGH_PICK;
        ui_show_teach_pass_through_pick();
        return;
    }

    if (cur_num_arms >= MAX_ARMS) {
        uart_print_str_P(PSTR("!! Teach: junction already has MAX_ARMS taught."));
        uart_println();
        ui_show_status("Junction full", "CANCEL to exit");
        g_teach_pending_junction_id = 0xFF;
        return;
    }

    uart_print_str_P(PSTR("Teach: arrived id="));
    uart_print_int((int16_t)chosen_id);
    uart_print_str_P(PSTR(", OK to start pivot measurement"));
    uart_println();

    utoa(chosen_id, s_lcd_numbuf, 10);
    strcpy(s_lcd_line2, "id=");
    strcat(s_lcd_line2, s_lcd_numbuf);
    strcat(s_lcd_line2, " OK=start");
    ui_show_status("Arrived", s_lcd_line2);

    ui.state = UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT;
}

void ui_hook_teach_pass_through_picked(void) {
    uint8_t junction_id = g_teach_pending_junction_id;

    if (ui.teach_pass_cursor == 0) {
        // "New arm here" -- fall through to exactly the flow that would
        // have run if the junction hadn't had existing arms at all
        // (re-reads the record fresh rather than trusting whatever
        // s_junction_scratch currently holds, since the sub-picker screen
        // itself may have run other code in between).
        if (eeprom_storage_read_junction(junction_id, &s_junction_scratch) != EEPROM_OK) {
            uart_print_str_P(PSTR("!! Teach: pass-through junction vanished from EEPROM."));
            uart_println();
            ui_show_status("Internal error", "CANCEL to exit");
            g_teach_pending_junction_id = 0xFF;
            return;
        }
        if (s_junction_scratch.numArms >= MAX_ARMS) {
            uart_print_str_P(PSTR("!! Teach: junction already has MAX_ARMS taught."));
            uart_println();
            ui_show_status("Junction full", "CANCEL to exit");
            g_teach_pending_junction_id = 0xFF;
            return;
        }

        // First-crossing-of-session case only (teach_prev_junction_id was
        // still 0xFF before this sub-picker was entered): must be set
        // here so the eventual pivot's teach_finish_turn_measure() has a
        // valid "coming from" junction to write into the new arm's
        // destJunction/destArm, instead of leaving it at 0xFF. The
        // mid-session case (teach_prev_junction_id already pointing at
        // the PREVIOUS junction) must NOT be touched here -- overwriting
        // it with junction_id would corrupt that already-correct value.
        if (ui.teach_prev_junction_id == 0xFF) {
            ui.teach_prev_junction_id = junction_id;
            ui.teach_prev_exit_arm = s_junction_scratch.numArms;
            ui.teach_prev_entry_arm = ARM_UNSET; // resumed here, not driven in
            ui.teach_pending_turn_valid = 0;
        }

        uart_print_str_P(PSTR("Teach: arrived id="));
        uart_print_int((int16_t)junction_id);
        uart_print_str_P(PSTR(", OK to start pivot measurement"));
        uart_println();

        utoa(junction_id, s_lcd_numbuf, 10);
        strcpy(s_lcd_line2, "id=");
        strcat(s_lcd_line2, s_lcd_numbuf);
        strcat(s_lcd_line2, " OK=start");
        ui_show_status("Arrived", s_lcd_line2);

        ui.state = UI_TEACH_KNOWN_JUNCTION_LEG_PROMPT;
        return;
    }

    // Pass through via an EXISTING arm -- writes nothing to this
    // junction's record at all. Just tells the state machine "the robot
    // is now at junction_id, having exited via arm (cursor-1)", so the
    // NEXT junction's leg gets logged against the correct arm index, the
    // same way teach_finish_turn_measure() already consumes
    // teach_prev_junction_id/teach_prev_exit_arm for a freshly-taught leg.
    uint8_t exit_arm = (uint8_t)(ui.teach_pass_cursor - 1);

    uart_print_str_P(PSTR("Teach: passing through J"));
    uart_print_int((int16_t)junction_id);
    uart_print_str_P(PSTR(" via existing arm"));
    uart_print_int((int16_t)exit_arm);
    uart_println();

    utoa(junction_id, s_lcd_numbuf, 10);
    strcpy(s_lcd_line1, "Pass J");
    strcat(s_lcd_line1, s_lcd_numbuf);
    strcat(s_lcd_line1, " a");
    utoa(exit_arm, s_lcd_numbuf, 10);
    strcat(s_lcd_line1, s_lcd_numbuf);
    ui_show_status(s_lcd_line1, "OK to continue");

    // If the robot drove here from a known junction, the arm pointing back
    // at that junction is the arm it arrived on -- record it so a pivot
    // performed here can be stored as turn[entry][exit]. If instead the
    // session started at this junction (nothing driven in), there is no
    // entry arm.
    if (ui.teach_prev_junction_id != 0xFF &&
        eeprom_storage_read_junction(junction_id, &s_junction_scratch) == EEPROM_OK) {
        uint8_t entry = find_exit_arm(&s_junction_scratch, ui.teach_prev_junction_id);
        ui.teach_prev_entry_arm = entry; // 0xFF (ARM_UNSET) if no such arm
    } else {
        ui.teach_prev_entry_arm = ARM_UNSET;
    }

    ui.teach_prev_junction_id = junction_id;
    ui.teach_prev_exit_arm = exit_arm;
    g_teach_pending_junction_id = 0xFF;
    ui.state = UI_TEACH_LEG_LOGGED;
}

void ui_hook_teach_junction_picked(void) {
    if (ui.teach_pick_cursor == 0) {
        uint8_t next_id = eeprom_storage_read_header(&s_hdr_scratch) == EEPROM_OK
                              ? s_hdr_scratch.junctionCount
                              : 0;
        teach_handle_junction_pick_confirmed(next_id, 1);
    } else {
        uint8_t existing_id = (uint8_t)(ui.teach_pick_cursor - 1);
        teach_handle_junction_pick_confirmed(existing_id, 0);
    }
}

static void teach_start_turn_measure(void) {
    teach_heading_reset();
    ui.state = UI_TEACH_TURN_MEASURE;
    ui_show_status("Pivot now", "OK when done");
    uart_print_str_P(PSTR("Teach: pivot window started"));
    uart_println();
}

static void teach_finish_turn_measure(void) {
    int16_t heading_delta =
        (int16_t)(g_leg_heading_accum + (g_leg_heading_accum >= 0 ? 0.5f : -0.5f));
    uint8_t decoded_id = g_teach_pending_junction_id;

    if (eeprom_storage_read_junction(decoded_id, &s_junction_scratch) != EEPROM_OK) {
        uart_print_str_P(PSTR("!! Teach: pending junction vanished from EEPROM."));
        uart_println();
        ui_show_status("Internal error", "CANCEL to exit");
        return;
    }

    // Reuse an arm that already points back at the junction we came from,
    // rather than blindly appending a new one. Re-crossing an
    // already-taught edge (unavoidable on any track where reaching an
    // unexplored branch means driving back over known junctions) used to
    // append a SECOND arm to the same neighbour every time -- confirmed on
    // hardware: J1 ended up with arm0->J0 and arm2->J0 both live. Since
    // find_exit_arm() (graph.h) resolves purely on destJunction and returns
    // the FIRST match, the duplicate's freshly-measured armHeading was
    // silently dead data, and the two junctions' views of the same edge
    // drifted out of sync (J4.destArm said J1's arm2, J1 recorded arm3).
    // Reusing makes re-teaching the same physical edge idempotent: the arm
    // is found, its heading refreshed with the new measurement, no slot
    // consumed.
    uint8_t new_arm = find_exit_arm(&s_junction_scratch, ui.teach_prev_junction_id);
    uint8_t arriving_arm_is_new = (new_arm == 0xFF);
    if (arriving_arm_is_new) {
        if (s_junction_scratch.numArms >= MAX_ARMS) {
            uart_print_str_P(PSTR("!! Teach: arriving junction has MAX_ARMS taught."));
            uart_println();
            ui_show_status("Junction full", "CANCEL to exit");
            return;
        }
        new_arm = s_junction_scratch.numArms;
        s_junction_scratch.numArms++;
    }
    s_junction_scratch.destJunction[new_arm] = ui.teach_prev_junction_id;
    s_junction_scratch.destArm[new_arm] = ui.teach_prev_exit_arm;
    eeprom_storage_write_junction(decoded_id, &s_junction_scratch);

    // Captured for the LCD status line below -- without a laptop connected
    // to watch the UART "Leg logged:" line, the operator previously had no
    // way to see which arm slot just got auto-assigned on the junction
    // they departed from. Defaults to teach_prev_exit_arm (the resume-link
    // case, where the departing junction already had this arm from a
    // previous session and isn't being touched here) unless the block
    // below actually assigns a fresh one.
    uint8_t prev_new_arm = ui.teach_prev_exit_arm;

    if (eeprom_storage_read_junction(ui.teach_prev_junction_id, &s_junction_scratch) == EEPROM_OK) {
        // Same reuse rule as the arriving side above: if the departing
        // junction already has an arm pointing at the junction we just
        // arrived at, that arm IS this edge -- update it in place rather
        // than appending a duplicate. This is what keeps the two records'
        // view of one physical edge consistent (prev.destArm[x] == new_arm
        // and arriving.destArm[new_arm] == x), which the old
        // always-append behaviour broke every time an edge was re-crossed.
        //
        prev_new_arm = find_exit_arm(&s_junction_scratch, decoded_id);
        if (prev_new_arm == 0xFF) {
            if (s_junction_scratch.numArms >= MAX_ARMS) {
                uart_print_str_P(PSTR("!! Teach: departing junction has MAX_ARMS taught."));
                uart_println();
                ui_show_status("Junction full", "CANCEL to exit");
                return;
            }
            prev_new_arm = s_junction_scratch.numArms;
            s_junction_scratch.numArms++;
        }
        s_junction_scratch.destJunction[prev_new_arm] = decoded_id;
        s_junction_scratch.destArm[prev_new_arm] = new_arm;
        // Flush the pivot that was measured AT this junction on the previous
        // arrival. Its departing arm was unknown then -- it is prev_new_arm,
        // resolved just above -- so the angle was buffered until now.
        // Requires an entry arm too: if the session started here (robot
        // placed at the junction rather than driven in) there was no
        // through-turn to record.
        if (ui.teach_pending_turn_valid && ui.teach_prev_entry_arm != ARM_UNSET &&
            ui.teach_prev_entry_arm < MAX_ARMS && prev_new_arm < MAX_ARMS) {
            s_junction_scratch.turn[ui.teach_prev_entry_arm][prev_new_arm] =
                ui.teach_pending_turn;
            uart_print_str_P(PSTR("Teach: turn stored at J"));
            uart_print_int((int16_t)ui.teach_prev_junction_id);
            uart_print_str_P(PSTR(" entry arm"));
            uart_print_int((int16_t)ui.teach_prev_entry_arm);
            uart_print_str_P(PSTR(" -> exit arm"));
            uart_print_int((int16_t)prev_new_arm);
            uart_print_str_P(PSTR(" = "));
            uart_print_int(ui.teach_pending_turn);
            uart_println();
        }
        eeprom_storage_write_junction(ui.teach_prev_junction_id, &s_junction_scratch);
        ui.teach_prev_exit_arm = prev_new_arm;
    }

    // Buffer THIS pivot for the junction just reached. It is the turn the
    // operator physically performed while standing at decoded_id, entering
    // on new_arm; the exit arm is not known until the next leg completes.
    ui.teach_pending_turn = heading_delta;
    ui.teach_pending_turn_valid = 1;

    uart_print_str_P(PSTR("Leg logged: J"));
    uart_print_int((int16_t)ui.teach_prev_junction_id);
    uart_print_str_P(PSTR(" arm"));
    uart_print_int((int16_t)ui.teach_prev_exit_arm);
    uart_print_str_P(PSTR(" -> J"));
    uart_print_int((int16_t)decoded_id);
    uart_print_str_P(PSTR(" arm"));
    uart_print_int((int16_t)new_arm);
    uart_print_str_P(PSTR(" heading_delta="));
    uart_print_int(heading_delta);
    uart_println();

    // Line 1 shows both arm indices -- the departing junction's newly (or
    // previously) assigned arm in parens, then the arriving junction's own
    // arm -- since without a laptop connected to watch the UART "Leg
    // logged:" line, the LCD used to be the operator's only way to verify
    // routing, and it was previously missing the departing side entirely.
    strcpy(s_lcd_line1, "J");
    utoa(ui.teach_prev_junction_id, s_lcd_numbuf, 10);
    strcat(s_lcd_line1, s_lcd_numbuf);
    strcat(s_lcd_line1, "(a");
    utoa(prev_new_arm, s_lcd_numbuf, 10);
    strcat(s_lcd_line1, s_lcd_numbuf);
    strcat(s_lcd_line1, ")->J");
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
    // The robot is now standing at decoded_id, having driven in along
    // new_arm -- that is the entry arm for whatever pivot happens here next.
    ui.teach_prev_entry_arm = new_arm;
    g_teach_pending_junction_id = 0xFF;
    teach_heading_reset();
}

// --- Delivery: counting-based navigation, no id decoding ---
// g_turn_plan is computed on-demand by ui_hook_start_leg() (BFS +
// build_turn_plan(), graph.h) at the moment each leg starts, not read from
// a precomputed EEPROM record -- this is what makes point-to-point routing
// (any anchor to any anchor, not just Home to a destination) possible
// without a combinatorial all-pairs precompute. Delivery itself never
// touches marker.h or a Junction record by id -- it only counts all-3-
// sensor hits (junction_arrival_update()) and indexes into g_turn_plan.
static TurnPlan g_turn_plan;
static uint8_t g_hop_count = 0;

// Tracks the robot's actual physical position by junction id, across an
// entire multi-leg run. Leg 0 starts from ui.start_anchor_index (the
// operator's explicit choice, defaulting to Home); every leg after that
// starts from wherever the PREVIOUS leg's route actually ended -- that's
// the robot's real position, not a separate choice, so it's tracked here
// rather than re-asked via the UI. Updated at the end of each successful
// ui_hook_start_leg() route computation.
static uint8_t g_current_position_junction_id = 0xFF;

// How long to keep driving straight after the junction-hit debounce fires,
// before stopping to pivot. junction_arrival_update() fires as soon as the
// SENSORS cross the junction patch, but the wheels sit ~10cm further back
// on this chassis -- pivoting immediately would turn with the wheels still
// short of the junction center, not on it. Tuned against this chassis's
// sensor-to-wheel offset and delivery drive speed; if the robot still
// overshoots or undershoots the center, adjust this first before touching
// anything else.
#define JUNCTION_COAST_MS 300

// Same gyro-pivot mechanics as the shared turn_gyro.h HAL driver
// (turn_to_angle_gyro()), reimplemented here rather than modified in place
// because it needs to poll the IR line sensors mid-turn, and the HAL
// driver is generic/project-agnostic (no IR pin knowledge, shared across
// projects). Confirmed on hardware: the taught armHeading angle gets the
// robot CLOSE to realigned with the tape, but small teach/calibration
// error means it doesn't reliably land exactly back on the line -- once
// off by even a few degrees, plain gyro dead-reckoning has no way to
// correct itself. Polling the sensors mid-turn and stopping the instant
// the tape is found fixes that by using the same ground-truth signal
// line-following already trusts, rather than trusting the angle alone
// all the way to the end.
//
// MIN_ANGLE_FRACTION guards against stopping almost instantly on the OLD
// tape segment the robot just arrived on, before it has actually swung
// clear of it -- sensors are ignored until at least this fraction of the
// commanded angle has been turned.
#define TURN_MIN_ANGLE_FRACTION 3 // ignore sensors until 1/this of the target angle is reached

static void delivery_turn_with_line_reacquire(uint16_t target_degrees, int8_t direction,
                                              float gyro_bias_z) {
    float accumulated_angle = 0.0f;
    uint16_t min_angle_before_sensor_check = (uint16_t)(target_degrees / TURN_MIN_ANGLE_FRACTION);

    if (direction > 0)
        rotate_clockwise(TURN_SPEED);
    else
        rotate_counterclockwise(TURN_SPEED);

    uint32_t turn_start_ms = timer_ms_now();
    uint32_t last_sample_ms = turn_start_ms;

    while (accumulated_angle < (float)target_degrees - ANGLE_TOLERANCE) {
        float dps;
        uint8_t ok = (mpu6050_read_gyro_z_dps(&dps) == 0);
        watchdog_pet();

        uint32_t now_ms = timer_ms_now();
        uint16_t dt_ms = (uint16_t)(now_ms - last_sample_ms);
        last_sample_ms = now_ms;

        if (ok) {
            float corrected_dps = dps - gyro_bias_z;
            float abs_dps = (corrected_dps < 0 ? -corrected_dps : corrected_dps);
            accumulated_angle += abs_dps * ((float)dt_ms / 1000.0f);
        }

        if (accumulated_angle >= (float)min_angle_before_sensor_check) {
            // Bug fix: this used to stop on ANY sensor (l || m || r), which
            // meant an outer sensor catching the tape at a shallow, barely-
            // grazing angle -- far from actually centered -- was enough to
            // end the turn. Confirmed on hardware: line_follow_step()'s
            // gentle differential correction from that far off-axis wasn't
            // strong enough to recover, and the robot drifted the rest of
            // the way off the tape instead of settling onto it. Requiring
            // the MIDDLE sensor specifically means the turn keeps spinning
            // at full gyro power until the tape is roughly centered under
            // the robot, not just glancingly visible to one side -- much
            // closer to how line-following expects to find the tape.
            if (ir_mid_active()) {
                uart_print_str_P(PSTR("Delivery: line reacquired at accum="));
                uart_print_float(accumulated_angle, 2);
                uart_println();
                motor_stop();
                return;
            }
        }

        if ((uint16_t)(now_ms - turn_start_ms) >= TURN_TIMEOUT_MS) {
            uart_print_str_P(PSTR("!!! Delivery turn timeout, line never reacquired"));
            uart_println();
            break;
        }
    }

    motor_stop();
    uart_print_str_P(PSTR("Delivery: turn finished by angle, final accum="));
    uart_print_float(accumulated_angle, 2);
    uart_println();
}

// Lost-line recovery: pivot in place, scanning for the tape.
//
// Called when ALL THREE sensors read white. Driving onward while blind is
// what actually loses the track for good -- on a wide bend this chassis
// cannot corner tightly enough at any speed it has the traction to use, so
// once it leaves the tape every further centimetre travelled compounds the
// error. Pivoting costs no forward travel, so a wrong guess is cheap.
//
// Sweep pattern, per the operator's description of what recovers by hand:
// first a 90 degree sweep toward whichever side last saw tape (the most
// likely direction, since the robot was mid-correction that way), then
// alternating 180 degree sweeps that re-cover the same ground from the
// opposite side, widening the effective search each time. Sensors are
// polled every tick throughout; the instant the MIDDLE sensor sees tape
// the sweep stops, matching delivery_turn_with_line_reacquire()'s
// stop condition (an outer sensor grazing the tape is not centred enough
// for line-following to take over cleanly).
// Sweep widths, in degrees, applied in order and alternating direction.
//
// Starts deliberately small. The tape is usually only just outside the
// sensors when the line is lost, so a narrow first sweep finds it with
// almost no displacement; going straight to 90 degrees (as an earlier
// version did) threw the chassis far past the tape and often ended up
// facing the wrong branch of a junction entirely. Each subsequent pass
// widens, so the search only opens up as far as it actually needs to.
//
// Cumulative coverage, alternating sides: 15 right, 30 left, 60 right,
// 110 left, 180 right -- by the last pass the robot has swept a full
// circle and then some, so anything reachable has been seen.
static const uint16_t line_search_sweep_deg[] = {15, 30, 60, 110, 180};
#define LINE_SEARCH_MAX_SWEEPS \
    (sizeof(line_search_sweep_deg) / sizeof(line_search_sweep_deg[0]))
#define LINE_SEARCH_SWEEP_TIMEOUT_MS 4000

static void line_search_for_tape(void) {
    // Direction of the first sweep: toward the side that last saw tape.
    // TRACK_LEFT means the tape was last off to the left, so sweep
    // counter-clockwise (direction < 0) to bring it back under the sensors.
    int8_t direction = (g_last_active == TRACK_LEFT) ? -1 : 1;

    uart_print_str_P(PSTR("Line lost -- searching, first sweep "));
    uart_print_str_P(direction < 0 ? PSTR("left") : PSTR("right"));
    uart_println();

    for (uint8_t sweep = 0; sweep < LINE_SEARCH_MAX_SWEEPS; sweep++) {
        uint16_t target = line_search_sweep_deg[sweep];
        float accumulated_angle = 0.0f;

        if (direction > 0)
            rotate_clockwise(TURN_SPEED);
        else
            rotate_counterclockwise(TURN_SPEED);

        uint32_t sweep_start_ms = timer_ms_now();
        uint32_t last_sample_ms = sweep_start_ms;

        while (accumulated_angle < (float)target) {
            float dps;
            uint8_t ok = (mpu6050_read_gyro_z_dps(&dps) == 0);
            watchdog_pet();

            uint32_t now_ms = timer_ms_now();
            uint16_t dt_ms = (uint16_t)(now_ms - last_sample_ms);
            last_sample_ms = now_ms;

            if (ok) {
                float corrected_dps = dps - g_gyro_bias_z;
                float abs_dps = (corrected_dps < 0 ? -corrected_dps : corrected_dps);
                accumulated_angle += abs_dps * ((float)dt_ms / 1000.0f);
            }

            if (ir_mid_active()) {
                motor_stop();
                uart_print_str_P(PSTR("Line found after sweep "));
                uart_print_int((int16_t)sweep);
                uart_print_str_P(PSTR(" at accum="));
                uart_print_float(accumulated_angle, 2);
                uart_println();
                // Clear the controller's history: the error either side of
                // a full re-acquisition sweep is unrelated, so carrying the
                // old integral or derivative in would fight the new line.
                g_line_follow_prev_error = 0;
                g_line_follow_integral = 0;
                // g_last_active is deliberately NOT cleared: it records
                // which side the tape was last on, and that is still the
                // best available hint if the line is lost again shortly
                // after. Clearing it here left the next recovery with no
                // information to steer by.
                // The sweep blocks for seconds while the sensors sit on
                // whatever they happen to see; junction_arrival_update()
                // counts consecutive all-three-active LOOP TICKS, so a
                // partial count left over from before the search would fire
                // a phantom junction hit on the next tick.
                junction_arrival_reset();
                return;
            }

            if ((uint16_t)(now_ms - sweep_start_ms) >= LINE_SEARCH_SWEEP_TIMEOUT_MS) break;
        }

        motor_stop();
        // Reverse for the next sweep so it re-covers the same arc from the
        // other side rather than continuing to spin one way forever.
        direction = (int8_t)-direction;
    }

    motor_stop();
    uart_print_str_P(PSTR("!!! Line search exhausted -- tape not found"));
    uart_println();
    // Leave the controller reset so whatever the caller does next starts
    // from a clean slate rather than acting on pre-loss history.
    g_line_follow_prev_error = 0;
    g_line_follow_integral = 0;
    junction_arrival_reset();
}

// Turns are always motor+gyro driven at delivery time -- manual hand
// pivots are teach mode ONLY. g_turn_plan.turnDegrees[] holds the angle
// build_turn_plan() (graph.h) read out of the taught turn matrix, so no
// marker/id lookup is needed here -- just the angle already in the plan.
static void delivery_handle_junction_hit(void) {
    motor_forward(g_line_speed);
    _delay_ms(JUNCTION_COAST_MS);
    motor_stop();

    // Bug fix: this used to only check g_hop_count >= hopCount BEFORE
    // executing a turn -- but the LAST hop's junction IS the destination
    // (build_turn_plan() computes a turn for every hop including that
    // one, since turnDegrees[i] means "the turn upon arriving at
    // path[i+1]", and path[hopCount] is always the destination). So the
    // robot would turn AT the destination, then keep driving and wait for
    // a whole extra junction hit before ever recognizing arrival.
    // Confirmed on hardware: selecting J2 as the destination, the robot
    // turned at J2 and only stopped after reaching a THIRD junction.
    // Reaching the last hop's junction should be treated as arrival
    // immediately, with no turn executed there at all.
    if (g_hop_count >= (uint8_t)(g_turn_plan.hopCount - 1)) {
        ui.state = UI_ARRIVED_CONFIRM;
        ui_show_arrived_confirm();
        return;
    }

    if (g_turn_plan.isAnchor[g_hop_count]) {
        uart_print_str_P(PSTR("Delivery: anchor confirmed at hop "));
        uart_print_int((int16_t)g_hop_count);
        uart_print_str_P(PSTR(" (junction "));
        uart_print_int((int16_t)g_turn_plan.anchorJunctionId[g_hop_count]);
        uart_print_str_P(PSTR(")"));
        uart_println();
    }

    int16_t turn_deg = g_turn_plan.turnDegrees[g_hop_count];
    uint16_t target_degrees = (uint16_t)(turn_deg < 0 ? -turn_deg : turn_deg);
    int8_t direction = (turn_deg < 0) ? -1 : 1;

    uart_print_str_P(PSTR("Delivery: hop "));
    uart_print_int((int16_t)g_hop_count);
    uart_print_str_P(PSTR(" -> turn_deg="));
    uart_print_int(turn_deg);
    uart_println();

    ui_show_status("Turning...", "");
    delivery_turn_with_line_reacquire(target_degrees, direction, g_gyro_bias_z);

    g_hop_count++;
    ui.state = UI_RUNNING;
    ui_show_status("Delivering...", "");
    // Deliberately not calling motor_forward() here -- the turn may have
    // stopped with the line only partially under one sensor (an edge
    // trigger, not necessarily centered), so the very next main-loop tick's
    // line_follow_step(l, m, r) call should make the first steering
    // decision based on which sensor actually sees the tape, rather than
    // this function guessing "straight" and potentially driving away from
    // a line it only just barely reacquired.
}

void ui_hook_get_time_ms(uint32_t *out) { *out = timer_ms_now(); }

void ui_hook_stop_motors(void) { motor_stop(); }

void ui_hook_stop_and_interrupt(void) {
    // A real, currently-in-progress delivery being stopped (obstacle
    // detected) is always resumable, unlike ui_hook_start_leg()'s fatal
    // aborts (no route, destname read failure) -- explicitly clear the
    // flag here so a stale leg_fatal from an earlier failed attempt can
    // never leak into a genuinely-recoverable interrupt.
    ui.leg_fatal = 0;
    motor_stop();
}

void ui_hook_resume_motors(void) {
    // Bug fix: this hook was previously a no-op -- "Resuming..." showed on
    // the LCD but the robot never actually moved. Two causes, both fixed
    // here: (1) nothing ever called motor_forward() again after the
    // obstacle stop, so unless line_follow_step()'s next tick happened to
    // see a valid line under the sensors, nothing restarted it; (2) if the
    // robot was stopped for several ticks with all 3 sensors already
    // reading active (e.g. it stopped mid-junction right as the obstacle
    // was seen), junction_arrival_update()'s debounce counter kept
    // accumulating while stationary and interrupted, so the instant
    // driving resumed it could immediately re-fire a junction hit,
    // stopping the robot again and looking indistinguishable from "never
    // resumes." Reset that counter before resuming.
    junction_arrival_reset();
    motor_forward(g_line_speed);
}

void ui_hook_enter_teach_drive(void) { teach_heading_reset(); }

// Point-to-point routing: computes this leg's route on-demand via BFS
// instead of reading a precomputed EEPROM turn plan. bfs_find_route() +
// build_turn_plan() (graph.h) already do the real work and are already
// used together this way in ui_hook_compute_all_routes() below -- this
// just calls them right before driving instead of ahead of time, which is
// what makes any-anchor-to-any-anchor routing possible without
// precomputing every anchor pair (grows with anchor count squared).
static uint8_t s_route_path[MAX_JUNCTIONS];

// Every destination anchor is a dead end (build_turn_plan() marks it
// is_dead_end when numArms==1) -- the robot arrives facing INTO the
// dead-end arm, with the tape it needs for the next leg behind it. A
// chained multi-destination run therefore can't just call
// ui_hook_start_leg() again the way leg 0 does (leg 0 starts from a
// stationary robot already facing the right way, e.g. Home). This pivots
// ~180 degrees first -- reusing delivery_turn_with_line_reacquire(), the
// same motor+gyro+sensor-interrupt-stop turn already used for every
// mid-route turn, which stops the instant the tape is found rather than
// trusting the angle alone -- and only calls ui_hook_start_leg() (i.e.
// runs BFS for the next leg) once the tape is actually reacquired.
// Direction is arbitrary for a dead-end U-turn (either way faces the
// robot back down the same arm); clockwise is just a fixed, consistent
// choice.
void ui_hook_turn_and_start_next_leg(void) {
    delivery_turn_with_line_reacquire(180, /*direction=*/1, g_gyro_bias_z);
    ui_hook_start_leg();
}

void ui_hook_start_leg(void) {
    ui.leg_fatal = 0;

    uint8_t dest_junction_id, dest_arm_idx;
    if (eeprom_storage_read_destname(ui.selected[ui.current_leg], s_destname_scratch,
                                     &dest_junction_id, &dest_arm_idx) != EEPROM_OK) {
        uart_print_str_P(PSTR("!! start_leg: destname read failed."));
        uart_println();
        ui.leg_fatal = 1;
        ui.state = UI_INTERRUPTED;
        ui_show_interrupted();
        return;
    }

    // Leg 0 starts from the operator-chosen start anchor; every later
    // chained leg starts from wherever the robot actually ended up after
    // the previous leg (g_current_position_junction_id), not a separate
    // choice -- see its declaration above for why.
    uint8_t start_junction_id;
    if (ui.current_leg == 0) {
        if (ui.start_anchor_index == 0) {
            if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK) {
                uart_print_str_P(PSTR("!! start_leg: header read failed (graph not formatted?)."));
                uart_println();
                ui.leg_fatal = 1;
                ui.state = UI_INTERRUPTED;
                ui_show_interrupted();
                return;
            }
            start_junction_id = s_hdr_scratch.homeJunctionId;
        } else {
            uint8_t start_arm_idx;
            char s_start_name_scratch[DEST_NAME_LEN];
            if (eeprom_storage_read_destname((uint8_t)(ui.start_anchor_index - 1), s_start_name_scratch,
                                             &start_junction_id, &start_arm_idx) != EEPROM_OK) {
                uart_print_str_P(PSTR("!! start_leg: start anchor destname read failed."));
                uart_println();
                ui.leg_fatal = 1;
                ui.state = UI_INTERRUPTED;
                ui_show_interrupted();
                return;
            }
        }
    } else {
        start_junction_id = g_current_position_junction_id;
    }

    uint8_t path_len = 0;
    if (!bfs_find_route(start_junction_id, dest_junction_id, s_route_path, &path_len) ||
        !build_turn_plan(s_route_path, path_len, &g_turn_plan) || g_turn_plan.hopCount == 0) {
        uart_print_str_P(PSTR("!! start_leg: no route found from J"));
        uart_print_int((int16_t)start_junction_id);
        uart_print_str_P(PSTR(" to J"));
        uart_print_int((int16_t)dest_junction_id);
        uart_println();
        ui.leg_fatal = 1;
        ui.state = UI_INTERRUPTED;
        ui_show_status("No route found", "graph disconnected?");
        return;
    }

    g_hop_count = 0;
    g_current_position_junction_id = dest_junction_id;

    ui_show_status("Routing...", s_destname_scratch);
    motor_forward(g_line_speed);
}

uint8_t ui_hook_compute_all_routes(void) {
    if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK) {
        uart_print_str_P(PSTR("!! compute_all_routes: header read failed (graph not formatted?)"));
        uart_println();
        return 0;
    }

    uart_print_str_P(PSTR("Compute Routes: home=J"));
    uart_print_int((int16_t)s_hdr_scratch.homeJunctionId);
    uart_print_str_P(PSTR(" destCount="));
    uart_print_int((int16_t)s_hdr_scratch.destCount);
    uart_println();

    uint8_t all_ok = 1;
    uint8_t dest_count = s_hdr_scratch.destCount;
    for (uint8_t d = 0; d < dest_count; d++) {
        watchdog_pet();

        uint8_t junction_id, arm_idx;
        if (eeprom_storage_read_destname(d, s_destname_scratch, &junction_id, &arm_idx) !=
            EEPROM_OK) {
            uart_print_str_P(PSTR("!! compute_all_routes: destname read failed for dest "));
            uart_print_int((int16_t)d);
            uart_println();
            all_ok = 0;
            continue;
        }

        static uint8_t s_bfs_path_scratch[MAX_JUNCTIONS];
        uint8_t path_len = 0;
        uint8_t found = bfs_find_route(s_hdr_scratch.homeJunctionId, junction_id,
                                       s_bfs_path_scratch, &path_len);
        if (!found) {
            uart_print_str_P(PSTR("!! compute_all_routes: no path from home J"));
            uart_print_int((int16_t)s_hdr_scratch.homeJunctionId);
            uart_print_str_P(PSTR(" to dest "));
            uart_print_int((int16_t)d);
            uart_print_str_P(PSTR(" (junction "));
            uart_print_int((int16_t)junction_id);
            uart_print_str_P(
                PSTR(") -- graph may be disconnected or edges not yet taught both ways."));
            uart_println();
            all_ok = 0;
            continue;
        }

        TurnPlan plan;
        if (!build_turn_plan(s_bfs_path_scratch, path_len, &plan)) {
            uart_print_str_P(PSTR("!! compute_all_routes: build_turn_plan failed for dest "));
            uart_print_int((int16_t)d);
            uart_print_str_P(PSTR(" -- arm resolution mismatch somewhere along the path."));
            uart_println();
            all_ok = 0;
            continue;
        }

        if (eeprom_storage_write_turnplan(d, &plan) != EEPROM_OK) {
            uart_print_str_P(PSTR("!! compute_all_routes: EEPROM write failed for dest "));
            uart_print_int((int16_t)d);
            uart_println();
            all_ok = 0;
        } else {
            uart_print_str_P(PSTR("Compute Routes: dest "));
            uart_print_int((int16_t)d);
            uart_print_str_P(PSTR(" (J"));
            uart_print_int((int16_t)junction_id);
            uart_print_str_P(PSTR(") -> hopCount="));
            uart_print_int((int16_t)plan.hopCount);
            uart_println();
        }
    }
    return all_ok;
}

void ui_hook_erase_site(void) { eeprom_storage_format(); }

uint8_t ui_hook_get_junction_count(void) {
    return (eeprom_storage_read_header(&s_hdr_scratch) == EEPROM_OK) ? s_hdr_scratch.junctionCount
                                                                     : 0;
}

uint8_t ui_hook_add_destination(uint8_t junction_id) {
    if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK)
        return 0;
    if (s_hdr_scratch.destCount >= MAX_DESTINATIONS)
        return 0;

    uint8_t idx = s_hdr_scratch.destCount;
    memset(s_destname_scratch, 0, sizeof(s_destname_scratch));
    s_destname_scratch[0] = 'D';
    s_destname_scratch[1] = 'e';
    s_destname_scratch[2] = 's';
    s_destname_scratch[3] = 't';
    s_destname_scratch[4] = (char)('1' + idx);
    s_destname_scratch[5] = '\0';

    if (eeprom_storage_write_destname(idx, s_destname_scratch, junction_id, 0) != EEPROM_OK)
        return 0;

    s_hdr_scratch.destCount = (uint8_t)(idx + 1);
    if (eeprom_storage_write_header(&s_hdr_scratch) != EEPROM_OK)
        return 0;

    ui.dest_count = s_hdr_scratch.destCount;
    memcpy(ui.dest_names[idx], s_destname_scratch, DEST_NAME_LEN);

    // Bug fix: naming a destination used to leave it with no TurnPlan
    // until Compute Routes was run again afterward -- confirmed as a real
    // point of confusion (naming a destination, then computing routes,
    // silently left that destination undeliverable if Compute Routes had
    // already been run once before). A destination should never exist
    // without a valid route to it, so recompute immediately. Non-fatal if
    // this fails (e.g. no path exists yet because more junctions still
    // need teaching) -- the destination is still saved; delivery's own
    // "No route, run Compute Routes" check catches that case.
    ui_hook_compute_all_routes();
    return 1;
}

void ui_hook_teach_start_turn(void) { teach_start_turn_measure(); }
void ui_hook_teach_finish_turn(void) { teach_finish_turn_measure(); }

void ui_hook_delete_destination(uint8_t dest_idx) {
    if (eeprom_storage_read_header(&s_hdr_scratch) != EEPROM_OK)
        return;
    if (dest_idx >= s_hdr_scratch.destCount)
        return;

    eeprom_storage_delete_destination(dest_idx, &s_hdr_scratch);
    eeprom_storage_write_header(&s_hdr_scratch);

    // Re-sync the in-RAM copy the delivery/delete menus read from EEPROM's
    // now-compacted layout, so the deleted destination disappears from
    // every menu immediately without a reboot.
    ui.dest_count = s_hdr_scratch.destCount;
    for (uint8_t d = 0; d < ui.dest_count && d < UI_MAX_DEST; d++) {
        uint8_t jid, aidx;
        eeprom_storage_read_destname(d, ui.dest_names[d], &jid, &aidx);
    }
}

int main(void) {
    watchdog_boot_safe();

    usart_init(9600);
    motor_init();
    ir_line_init();
    sonar_init();

    i2c_init(100000);
    lcd_init();

    timer_ms_init();
    sei();
    _delay_ms(100);

    // mpu6050_init()'s return value used to be discarded here -- if the
    // gyro's power/I2C bus wasn't fully settled by this point (100ms after
    // boot), the wake-from-sleep I2C write could silently fail and NOTHING
    // ever retried it for the rest of the session, leaving the gyro dead
    // until the next reset. Confirmed on hardware as the root cause of
    // "gyro only works after plugging in USB" -- a USB-serial adapter's
    // DTR line typically resets the board on connect, which just gave
    // mpu6050_init() an accidental second attempt after more power-on
    // settling time, not because USB itself does anything to the gyro.
    // Retry with a short delay between attempts instead of trying exactly
    // once, bounded so a genuine wiring/hardware fault still surfaces
    // clearly rather than hanging forever.
    uint8_t gyro_ok = 0;
    for (uint8_t attempt = 0; attempt < MPU6050_INIT_MAX_ATTEMPTS; attempt++) {
        if (mpu6050_init() == 0) {
            gyro_ok = 1;
            break;
        }
        watchdog_pet();
        _delay_ms(MPU6050_INIT_RETRY_DELAY_MS);
    }
    if (!gyro_ok) {
        uart_print_str_P(PSTR("!! Gyro init failed after retries -- check wiring/power."));
        uart_println();
        ui_show_status("Gyro init FAIL", "Check wiring");
        _delay_ms(1500);
    }

    g_gyro_bias_z = mpu6050_calibrate_bias_z(200);

    g_line_speed = ui_hook_get_base_speed();
    recompute_derived_speeds();

    buzzer_init();
    watchdog_init();
    ui_init();

    uart_println();
    uart_print_str_P(PSTR("=== Ward Runner combined firmware (counting nav) ==="));
    uart_println();

    // Boot beep: two short tones, so the buzzer is verified on every power-up
    // instead of only being exercised once a delivery finishes. Runs before
    // the main loop, so nothing else is competing for Timer2 yet.
    uart_print_str_P(PSTR("Buzzer self-test: two beeps"));
    uart_println();
    for (uint8_t i = 0; i < 2; i++) {
        buzzer_beep_ms(200);
        watchdog_pet();
        for (uint8_t d = 0; d < 15; d++) { _delay_ms(10); watchdog_pet(); }
    }

    uint8_t graph_ok = (eeprom_storage_read_header(&s_hdr_scratch) == EEPROM_OK);
    if (!graph_ok) {
        uart_print_str_P(
            PSTR("EEPROM graph header missing/invalid -- treating as unformatted, not a fault."));
        uart_println();
        uart_print_str_P(PSTR("Use Settings -> Configure New Site to format, or Settings -> Name "
                              "Junctions to teach."));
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
        uint32_t tick_start_ms = timer_ms_now();
        watchdog_pet();
        uint8_t l = ir_left_active();
        uint8_t m = ir_mid_active();
        uint8_t r = ir_right_active();

        ui_poll_buttons();

        // Buzzer: two distinct non-blocking cadences depending on ui.state.
        // UI_ARRIVED_CONFIRM: steady 500ms on/off until OK is pressed.
        // UI_INTERRUPTED (CANCEL-during-driving, or a fatal routing
        // failure -- see ui.leg_fatal): fast 150ms-on/300ms-off beeping,
        // audibly distinct from arrival so the operator can tell "arrived"
        // from "stuck/blocked" without looking at the LCD. Both states
        // already transition away from themselves on any button press (OK
        // or CANCEL), so leaving the state is sufficient to silence the
        // buzzer -- no separate "any button" wiring needed.
        // timer_ms_now()-based (not _delay_ms()), so button polling and the
        // watchdog keep running through the whole wait.
        {
            static uint32_t buzz_last_ms = 0;
            uint16_t beep_ms = 0, gap_ms = 0;
            if (ui.state == UI_ARRIVED_CONFIRM) {
                beep_ms = 300; // steady, unhurried: "your delivery is here"
                gap_ms = 700;
            } else if (ui.state == UI_INTERRUPTED) {
                beep_ms = 120; // short and urgent: "stuck / blocked"
                gap_ms = 200;
            }

            if (beep_ms != 0) {
                uint32_t now = timer_ms_now();
                if (now - buzz_last_ms >= (uint32_t)(beep_ms + gap_ms)) {
                    buzz_last_ms = now;
                    // Blocking, unlike the rest of this loop. Both states
                    // are stationary waits for a button press, so there is
                    // no control loop to starve -- and the interrupt-driven
                    // tone, though correct in isolation, stayed silent here
                    // (see buzzer_beep_blocking()'s comment).
                    buzzer_beep_ms(beep_ms);
                    watchdog_pet();
                }
            }
        }

        if (ui.state == UI_HELLO) {
            if (!hello_started) {
                hello_start_ms = timer_ms_now();
                hello_started = 1;
            }
            if (timer_ms_now() - hello_start_ms > 2000) {
                ui.state = UI_START_MENU;
                ui.start_anchor_index = 0; // default: Home
                ui_show_start_menu();
            }
        } else {
            hello_started = 0;
        }

        if (ui.state == UI_RUNNING) {
            uint8_t arrived = junction_arrival_update(l, m, r);
            line_follow_step(l, m, r);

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
                delivery_handle_junction_hit();
            }
        } else if (ui.state == UI_TEACH_MODE_DRIVE) {
            teach_heading_integrate_step();

            static uint8_t s_trace_last_l = 0, s_trace_last_m = 0, s_trace_last_r = 0;
            if (l != s_trace_last_l || m != s_trace_last_m || r != s_trace_last_r) {
                uart_print_str_P(PSTR("sensors L="));
                uart_print_int((int16_t)l);
                uart_print_str_P(PSTR(" M="));
                uart_print_int((int16_t)m);
                uart_print_str_P(PSTR(" R="));
                uart_print_int((int16_t)r);
                uart_println();
                s_trace_last_l = l;
                s_trace_last_m = m;
                s_trace_last_r = r;
            }

            uint8_t arrived = junction_arrival_update(l, m, r);
            if (arrived) {
                uart_print_str_P(PSTR(">>> junction arrival debounced"));
                uart_println();
            }

            uint8_t btn = ui.btn_debounced;
            static uint8_t s_teach_paused_shown = 0;
            if (btn == BTN_ADC_UP) {
                motor_forward(g_line_speed);
                if (s_teach_paused_shown)
                    ui_show_status("Teach: driving", "UP/DN OK=stop");
                s_teach_paused_shown = 0;
            } else if (btn == BTN_ADC_DOWN) {
                motor_reverse(g_line_speed);
                if (s_teach_paused_shown)
                    ui_show_status("Teach: driving", "UP/DN OK=stop");
                s_teach_paused_shown = 0;
            } else if (btn == BTN_ADC_OK) {
                motor_stop();
                if (!s_teach_paused_shown) {
                    ui_show_status("Teach paused", "CANCEL=exit");
                    s_teach_paused_shown = 1;
                }
            } else {
                motor_stop();
                s_teach_paused_shown = 0;
            }

            if (arrived) {
                ui.teach_pick_junction_count = ui_hook_get_junction_count();
                ui.teach_pick_cursor = 0;
                ui.state = UI_TEACH_JUNCTION_PICK;
                ui_show_teach_junction_pick();
            }

            if (btn == BTN_ADC_CANCEL) {
                motor_stop();
                ui.state = UI_SETTINGS_MENU;
                ui_show_settings_menu();
            }
        } else if (ui.state == UI_TEACH_TURN_MEASURE) {
            // Bug fix: teach_heading_integrate_step() was previously only
            // called from the UI_TEACH_MODE_DRIVE branch above -- during
            // the actual hand-pivot (this state), the gyro was never
            // sampled at all, so g_leg_heading_accum stayed frozen at 0
            // regardless of how far the robot was really turned. This is
            // the only other place a pivot can happen, so it needs the
            // same integration call every tick.
            teach_heading_integrate_step();

            // Visibility: print the live running total periodically during
            // the pivot so a dead/frozen gyro is obvious in real time on
            // UART, rather than only finding out the final rounded result
            // after pressing OK.
            static uint32_t s_pivot_trace_last_ms = 0;
            uint32_t trace_now = timer_ms_now();
            if (trace_now - s_pivot_trace_last_ms >= 250) {
                s_pivot_trace_last_ms = trace_now;
                uart_print_str_P(PSTR("  pivot accum="));
                uart_print_float(g_leg_heading_accum, 2);
                uart_println();
            }
        }

        // Fixed-period loop tick, replacing a flat _delay_ms(10). A plain
        // trailing delay makes the actual tick period "10ms + however long
        // the rest of this iteration took" -- fine for the old bang-bang/P
        // steering, but the new D term (line_follow_apply_error()) computes
        // "change in error per tick," which is only meaningful if ticks are
        // evenly spaced. This waits only for whatever time is LEFT until
        // the next LINE_FOLLOW_TICK_MS boundary, so a loop iteration that
        // took longer just shortens (never negates) the wait, keeping the
        // period fixed without ever blocking longer than necessary. Also
        // preserves JUNCTION_DEBOUNCE_LOOPS/JUNCTION_SWEEP_MAX_LOOPS'
        // existing tick-count-based timing assumption (both tuned against
        // "1 tick ~= 10ms"), since the nominal period is unchanged.
        // _delay_ms() needs a compile-time constant on AVR (it inlines a
        // cycle-count busy-loop), so a runtime-computed remainder can't be
        // passed to it directly -- spin on timer_ms_now() instead, which
        // costs nothing extra since this is a busy-wait either way.
        // Spin on the counter's LOW BYTE only. timer_ms_now() takes a
        // cli()/sei() pair to read all four bytes atomically, so polling it
        // in a tight loop holds interrupts off for much of the tick -- that
        // starved the 5kHz buzzer ISR badly enough to silence the piezo
        // entirely, while the same driver worked in an isolated sketch. A
        // single byte cannot tear, so this needs no critical section at
        // all. LINE_FOLLOW_TICK_MS is far below the 256ms wrap point, and
        // unsigned subtraction handles the wrap correctly regardless.
        uint8_t tick_start_low = (uint8_t)tick_start_ms;
        while ((uint8_t)(timer_ms_now_low() - tick_start_low) < LINE_FOLLOW_TICK_MS) {
            // busy-wait for the remainder of this tick's fixed period
        }
    }
}
