#define F_CPU 16000000UL
#include "../mpu_stall_ramp.h"
#include "drivers/i2c.h"
#include "drivers/ir_line.h"
#include "drivers/motor.h"
#include "drivers/mpu6050.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include "drivers/watchdog.h"
#include <avr/io.h>
#include <util/delay.h>

// Base speed constants -- these are the STARTING duty cycles the stall-ramp
// adjusts from at each stop->drive transition, not fixed values anymore.
// Adjust these based on chassis weight; the ramp only ever moves UP from
// here to compensate for sag, it never lowers below these.
#define LINE_SPEED_BASE 200       // Base forward cruise speed
#define SLOW_STEER_SPEED_BASE 200 // Gentle inner wheel speed (instead of stopping)
#define SCAN_SPEED                                                                                 \
    200 // Slow speed used when searching/recovering -- not ramped,
        // see note below in the loop-transition logic

// Track History States
typedef enum { TRACK_CENTER, TRACK_LEFT, TRACK_RIGHT } TrackHistory;

// Which branch category the previous loop iteration was in -- used only to
// detect the moment we transition FROM stopped/recovering INTO active
// driving, so the stall-ramp runs once at that transition instead of every
// loop tick (mpu_stall_ramp() can block up to ~480ms worst case, see
// mpu_stall_ramp.h -- calling it every 10ms tick would visibly stutter
// steering).
typedef enum { MOTION_STOPPED, MOTION_DRIVING } MotionCategory;

static mpu_stall_calib_t g_stall_calib;
static uint8_t g_line_speed = LINE_SPEED_BASE;
static uint8_t g_slow_steer_speed = SLOW_STEER_SPEED_BASE;

// Re-confirms (and if needed, ramps up) the two drive-branch speeds against
// current battery/load conditions. Called once at boot and once at every
// stopped->driving transition -- NOT every loop iteration, see header note
// above. If the ramp hard-faults (motors genuinely can't move), stops the
// motors and holds -- this is deliberately not silently ignored, since
// driving with unconfirmed motion risks running the chassis blind.
static uint8_t reconfirm_speeds(void) {
    uint8_t confirmed = mpu_stall_ramp(motor_forward, LINE_SPEED_BASE, &g_stall_calib);
    if (confirmed == 0) {
        motor_stop();
        uart_print_str("STALL FAULT: no motion after max ramp attempts, halting.");
        uart_println();
        return 0;
    }

    // Scale SLOW_STEER_SPEED by the same proportion LINE_SPEED got ramped,
    // so the gentle-steer/fast-steer ratio stays consistent instead of the
    // two speeds drifting apart or slow-steer ending up faster than line-speed.
    uint16_t scaled_slow = ((uint16_t)SLOW_STEER_SPEED_BASE * confirmed) / LINE_SPEED_BASE;
    if (scaled_slow > 255)
        scaled_slow = 255;

    g_line_speed = confirmed;
    g_slow_steer_speed = (uint8_t)scaled_slow;

    uart_print_str("Speeds reconfirmed: line=");
    uart_print_int((int16_t)g_line_speed);
    uart_print_str(" slow_steer=");
    uart_print_int((int16_t)g_slow_steer_speed);
    uart_println();
    return 1;
}

int main(void) {
    watchdog_boot_safe();

    usart_init(9600);
    motor_init();
    ir_line_init();
    i2c_init(100000);
    mpu6050_init(); // wakes MPU6050 -- must run before any accel/gyro read

    watchdog_init();

    uart_println();
    uart_print_str("=== LINE_FOLLOW (auto speed) ===");
    uart_println();
    uart_print_str("Keep rover STATIONARY and level for calibration...");
    uart_println();
    for (uint16_t i = 0; i < 50; i++) { // 500ms in pet-interleaved chunks
        watchdog_pet();
        _delay_ms(10);
    }
    mpu_stall_calibrate(0, &g_stall_calib); // axis 0=X placeholder, see mpu_stall_ramp.h

    if (!reconfirm_speeds()) {
        while (1) {
            watchdog_pet();
            _delay_ms(100);
        } // hard fault, halted in reconfirm_speeds()
    }

    TrackHistory last_active = TRACK_CENTER;
    MotionCategory last_motion = MOTION_STOPPED; // forces one ramp check on the first drive tick

    while (1) {
        // ir_line.h returns 1 = active/on-tape, 0 = off-tape (floor).
        uint8_t l = ir_left_active();
        uint8_t m = ir_mid_active();
        uint8_t r = ir_right_active();
        watchdog_pet();

        uint8_t on_line_now = (m && !l && !r) || (l && !r) || (r && !l);

        // Stopped->driving transition: re-check speeds BEFORE committing to
        // this tick's motor command, so the very first movement out of a
        // stop is already at a confirmed-working duty. Junction crawl
        // (branch 1, all-on-tape) and loss-recovery (branch 5) both count
        // as "stopped" for this purpose -- SCAN_SPEED search sweeps are
        // deliberately NOT ramped (they're a slow diagnostic crawl, not a
        // committed drive speed, and ramping mid-search would fight the
        // sweep-back logic's own timing).
        if (on_line_now && last_motion == MOTION_STOPPED) {
            if (!reconfirm_speeds()) {
                last_motion = MOTION_STOPPED;
                _delay_ms(10);
                continue; // halted inside reconfirm_speeds(), don't fall through to steering
            }
        }
        last_motion = on_line_now ? MOTION_DRIVING : MOTION_STOPPED;

        // --- 1. JUNCTION / ALL-ON-TAPE CHECK ---
        // All sensors on tape at once means either a real junction (wide
        // tape patch) or a corner sharp enough that all 3 sensors cross the
        // line simultaneously. Can't tell which from this reading alone, so
        // pivot toward whichever side was tracking just before this --
        // correct for a sharp corner, and harmless for a real junction
        // (junction-arrival handling in the combined build takes over
        // before this matters; this standalone sketch has no junction
        // logic of its own).
        if (l && m && r) {
            if (last_active == TRACK_LEFT) {
                // Was drifted left just before hitting all-black -- corner bends left, pivot left.
                motor_a_forward(g_slow_steer_speed);
                motor_b_forward(g_line_speed);
            } else if (last_active == TRACK_RIGHT) {
                // Was drifted right just before hitting all-black -- corner bends right, pivot
                // right.
                motor_a_forward(g_line_speed);
                motor_b_forward(g_slow_steer_speed);
            } else {
                // Was centered -- genuinely ambiguous (real junction, or a
                // corner too sharp to have shown drift first), crawl straight.
                motor_forward(g_slow_steer_speed);
            }
            // last_active deliberately NOT reset to TRACK_CENTER here --
            // preserves the pivot direction in case the next tick is STILL
            // all-black (mid-corner) or drops to all-white (missed the
            // corner entirely), so branch 5 below can keep using it too.
        }

        // --- 2. STRAIGHT LINE TRACKING ---
        // Middle is on tape, sides are off -> centered
        else if (m && !l && !r) {
            motor_forward(g_line_speed);
            last_active = TRACK_CENTER;
        }

        // --- 3. GENTLE LEFT STEER ---
        // Left sensor on tape, right off -> line is under/left of us, drifted left
        else if (l && !r) {
            // Keep both wheels moving forward: Inner (left) slow, Outer (right) fast
            motor_a_forward(g_slow_steer_speed);
            motor_b_forward(g_line_speed);
            last_active = TRACK_LEFT;
        }

        // --- 4. GENTLE RIGHT STEER ---
        // Right sensor on tape, left off -> line is under/right of us, drifted right
        else if (r && !l) {
            // Keep both wheels moving forward: Outer (left) fast, Inner (right) slow
            motor_a_forward(g_line_speed);
            motor_b_forward(g_slow_steer_speed);
            last_active = TRACK_RIGHT;
        }

        // --- 5. LOSS RECOVERY (All off-tape / Indeterminate) ---
        // No sensor on tape -> we slipped completely off the line
        else if (!l && !m && !r) {
            // Consult our state memory to decide which way to sweep back.
            // SCAN_SPEED intentionally not ramped -- see note above.
            if (last_active == TRACK_LEFT) {
                // Slipped off to the right, so the line is on our left.
                // Reverse left wheel slowly, move right wheel forward slowly.
                motor_a_reverse(SCAN_SPEED);
                motor_b_forward(SCAN_SPEED);
            } else if (last_active == TRACK_RIGHT) {
                // Slipped off to the left, so the line is on our right.
                // Move left wheel forward slowly, reverse right wheel slowly.
                motor_a_forward(SCAN_SPEED);
                motor_b_reverse(SCAN_SPEED);
            } else {
                // No tracking history at all (e.g. started on white with no
                // prior drift or pivot direction recorded) -- genuinely no
                // information to steer from, crawl forward searching.
                motor_forward(g_slow_steer_speed);
            }
        }
        // TRACK_LEFT/TRACK_RIGHT branches above rotate one wheel in reverse
        // toward the last known direction -- covers both "drifted off the
        // side" (set by branches 3/4) and "corner too sharp, pivoted, then
        // fully lost the line" (set by branch 1 above), so recovery always
        // has a real direction to rotate toward whenever one was ever known.

        _delay_ms(10);
    }
}
