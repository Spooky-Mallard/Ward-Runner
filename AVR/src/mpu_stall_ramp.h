#pragma once
// Accelerometer-based motor stall detection + PWM ramp.
//
// Problem: battery sag under load (motor stall / direction change) means a
// fixed PWM duty that moves the chassis on a fresh battery may not move it
// later in the same session. No free ADC pin exists for direct voltage
// sensing, so this uses the MPU6050 accelerometer purely as a binary motion
// detector: after commanding a duty cycle, sample accel briefly and check
// whether the chassis actually accelerated. If not, step duty up and retry.
//
// Deliberately NOT accelerometer integration for speed/position -- MPU6050
// accel integration drifts far too fast (seconds, not minutes) to trust for
// anything beyond "did a jolt happen in this ~60ms window," which is all
// stall detection needs.
//
// VERIFY ON HARDWARE (flagged per request, before trusting this design):
//   1. Wake-from-sleep: PWR_MGMT_1 (0x6B) bit 6 (SLEEP) must be 0 for accel
//      reads to return live data. This header assumes mpu6050_init() (in
//      drivers/mpu6050.h) already ran earlier in boot and cleared it --
//      confirmed by reading that driver: it writes PWR_MGMT_1=0x00 during
//      init. If you ever call this header's functions from a context where
//      mpu6050_init() has NOT already run, accel reads will return garbage
//      (typically flat 0 or stuck values) with no I2C error, since the
//      chip still ACKs the read -- it just isn't sampling. Not re-woken
//      here on purpose, to avoid clobbering gyro config already set.
//   2. ACCEL_XOUT_H = register 0x3B is correct per the MPU6050/MPU9250
//      family register map -- X/Y/Z accel are 6 consecutive bytes
//      (XOUT_H, XOUT_L, YOUT_H, YOUT_L, ZOUT_H, ZOUT_L), matching the
//      gyro burst-read pattern your mpu6050.h already uses at 0x43.
//   3. ACCEL_CONFIG (register 0x1C) is NEVER WRITTEN here, so the chip is
//      relying on whatever full-scale range is already configured (device
//      default on power-up is +/-2g, 16384 LSB/g) -- this header does not
//      convert raw values to g at all, since stall detection only needs a
//      relative jolt-vs-baseline comparison, not physical units. If
//      something elsewhere in the project ever writes ACCEL_CONFIG to a
//      different range, MPU_STALL_MOTION_MARGIN below may need retuning
//      (a coarser range = fewer LSB per g = same physical jolt produces a
//      smaller raw delta).
//   4. Axis choice (0=X/1=Y/2=Z) is a placeholder per your request --
//      confirm empirically which axis reads a clear jolt on forward
//      acceleration for your actual chassis mounting orientation, the same
//      way Z was already confirmed as yaw for gyro turning.
//   5. Chassis MUST be stationary and level during mpu_stall_calibrate() --
//      exactly like mpu6050_calibrate_bias_z(), a moving or tilted
//      calibration bakes in a bad baseline.

#include "drivers/i2c.h"
#include "drivers/watchdog.h"
#include <stdint.h>
#include <util/delay.h>

#define MPU_STALL_ADDR 0x68
#define MPU_STALL_REG_ACCEL_XOUT_H 0x3B // X/Y/Z accel, 6 consecutive bytes

// --- Tunable constants -----------------------------------------------------
// If the ramp triggers too EASILY (steps up duty on a battery that's
// actually fine, or during normal small vibration): raise
// MPU_STALL_CALIB_SAMPLES for a steadier baseline, raise
// MPU_STALL_MOTION_MARGIN so more jolt is required to count as "moved," or
// raise MPU_STALL_WINDOW_SAMPLES so a couple of noisy samples can't false-
// trigger motion detection early (note: this makes real-motion detection
// faster to confirm, not slower -- it only takes one sample over margin).
//
// If the ramp triggers too RARELY / doesn't catch real stalls (motors
// audibly straining but ramp never steps up): lower
// MPU_STALL_MOTION_MARGIN, or increase MPU_STALL_WINDOW_MS to give a weak
// jolt more time to show up in a sample.
//
// If the rover ends up sitting at a stepped-up duty too often across a
// whole run (ramp is "solving" a problem that should instead prompt a
// recharge): lower MPU_STALL_MAX_ATTEMPTS or MPU_STALL_DUTY_CEILING so it
// fails fast/loud instead of quietly compensating indefinitely.
#define MPU_STALL_CALIB_SAMPLES   20  // samples averaged for the stationary baseline
#define MPU_STALL_WINDOW_MS       60  // total motion-check window, milliseconds
#define MPU_STALL_WINDOW_SAMPLES  6   // samples taken across that window
#define MPU_STALL_MOTION_MARGIN   800 // raw LSB delta above baseline that counts as "moved"
#define MPU_STALL_DUTY_STEP       10  // duty increment per failed attempt
#define MPU_STALL_MAX_ATTEMPTS    8   // give up after this many ramp steps
#define MPU_STALL_DUTY_CEILING    255 // hard cap, never command above this

// --- Types -------------------------------------------------------------

typedef struct {
    int16_t baseline;  // mean stationary reading on the calibrated axis
    int16_t threshold; // baseline +/- MPU_STALL_MOTION_MARGIN, precomputed
    uint8_t axis;       // 0=X, 1=Y, 2=Z -- which axis this calibration is for
} mpu_stall_calib_t;

// Motor PWM write function pointer shape: caller's existing motor duty
// setter, e.g. void motor_a_forward(uint8_t duty). Passed in rather than
// this header calling motor.h directly, so this file has no hard dependency
// on which motor/direction is being ramped -- caller decides.
typedef void (*mpu_stall_motor_fn_t)(uint8_t duty);

// --- Raw accel read ------------------------------------------------------

// Burst-reads X/Y/Z accel into *out_x/*out_y/*out_z. Returns 0 on success,
// non-zero on I2C failure (caller should treat a failed read as "no motion
// detected this sample," not crash the ramp loop).
static inline uint8_t mpu_stall_read_accel_xyz(int16_t *out_x, int16_t *out_y, int16_t *out_z) {
    uint8_t reg = MPU_STALL_REG_ACCEL_XOUT_H;
    if (i2c_write(MPU_STALL_ADDR, &reg, 1) != 0)
        return 1;

    uint8_t buf[6];
    if (i2c_read(MPU_STALL_ADDR, buf, 6) != 0)
        return 1;

    *out_x = (int16_t)((buf[0] << 8) | buf[1]);
    *out_y = (int16_t)((buf[2] << 8) | buf[3]);
    *out_z = (int16_t)((buf[4] << 8) | buf[5]);
    return 0;
}

// Reads only the axis requested (0=X, 1=Y, 2=Z) from a full burst read --
// the MPU6050 doesn't support reading a single axis cheaper than all three,
// so this still does the full 6-byte burst and discards the other two.
static inline uint8_t mpu_stall_read_axis_(uint8_t axis, int16_t *out) {
    int16_t x, y, z;
    if (mpu_stall_read_accel_xyz(&x, &y, &z) != 0)
        return 1;
    *out = (axis == 0) ? x : (axis == 1) ? y : z;
    return 0;
}

// --- Calibration ---------------------------------------------------------

// Call once at boot with the rover stationary and level. Averages
// MPU_STALL_CALIB_SAMPLES readings on the given axis (0=X/1=Y/2=Z) and
// fills out a baseline + precomputed threshold. Mirrors
// mpu6050_calibrate_bias_z()'s "must be still" contract.
static inline void mpu_stall_calibrate(uint8_t axis, mpu_stall_calib_t *out_calib) {
    int32_t sum = 0;
    uint16_t got = 0;

    for (uint16_t i = 0; i < MPU_STALL_CALIB_SAMPLES; i++) {
        int16_t v;
        if (mpu_stall_read_axis_(axis, &v) == 0) {
            sum += v;
            got++;
        }
        _delay_ms(1);
    }

    out_calib->axis = axis;
    out_calib->baseline = got ? (int16_t)(sum / (int32_t)got) : 0;
    out_calib->threshold = (int16_t)(out_calib->baseline + MPU_STALL_MOTION_MARGIN);
}

// --- Motion detection ------------------------------------------------------

// Samples MPU_STALL_WINDOW_SAMPLES readings spread evenly across
// MPU_STALL_WINDOW_MS, on the axis given in *calib. Returns 1 the instant
// any single sample's absolute deviation from baseline exceeds the
// calibrated threshold margin (early-out, doesn't wait out the full window
// once motion is confirmed); returns 0 if the whole window elapses with no
// sample crossing it. Calls watchdog_pet() every sample since this loop can
// span multiple iterations and must not starve the 1s watchdog.
static inline uint8_t mpu_stall_check_motion(const mpu_stall_calib_t *calib) {
    const uint16_t per_sample_ms = MPU_STALL_WINDOW_MS / MPU_STALL_WINDOW_SAMPLES;

    for (uint8_t i = 0; i < MPU_STALL_WINDOW_SAMPLES; i++) {
        watchdog_pet();

        int16_t v;
        if (mpu_stall_read_axis_(calib->axis, &v) == 0) {
            int16_t delta = (int16_t)(v - calib->baseline);
            if (delta < 0) delta = (int16_t)-delta;
            if (delta >= (calib->threshold - calib->baseline))
                return 1; // motion confirmed, no need to sample further
        }

        _delay_ms(per_sample_ms);
    }
    return 0;
}

// --- Stall ramp --------------------------------------------------------

// Commands start_duty via motor_write(), checks for motion, and if none is
// seen within one window, steps duty up by MPU_STALL_DUTY_STEP and retries
// -- up to MPU_STALL_MAX_ATTEMPTS and never exceeding MPU_STALL_DUTY_CEILING.
//
// Returns the duty cycle that produced confirmed motion (already commanded
// to motor_write() -- caller doesn't need to re-set it). Returns 0 if every
// attempt ran out with no motion detected: this is a HARD FAULT (motors
// genuinely can't move the chassis, not just sag) and the caller MUST stop
// the motors rather than leave them running at the last/max duty -- this
// function deliberately does not do that itself, since it doesn't know
// which direction/motors to stop (see main.c example).
static inline uint8_t mpu_stall_ramp(mpu_stall_motor_fn_t motor_write,
                                      uint8_t start_duty,
                                      const mpu_stall_calib_t *calib) {
    uint16_t duty = start_duty; // uint16_t so the step loop can't wrap past 255 mid-add

    for (uint8_t attempt = 0; attempt < MPU_STALL_MAX_ATTEMPTS; attempt++) {
        watchdog_pet();

        if (duty > MPU_STALL_DUTY_CEILING) duty = MPU_STALL_DUTY_CEILING;
        motor_write((uint8_t)duty);

        if (mpu_stall_check_motion(calib))
            return (uint8_t)duty;

        if (duty >= MPU_STALL_DUTY_CEILING)
            break; // already at the ceiling and still no motion, no point retrying higher

        duty = (uint16_t)(duty + MPU_STALL_DUTY_STEP);
    }

    return 0; // hard fault -- caller must stop motors, see header comment above
}
