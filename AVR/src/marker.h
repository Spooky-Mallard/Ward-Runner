#pragma once
// Junction marker decoder.
//
// Physical design (per project brief): a short distance before a junction's
// widened 3-sensor "you are at a junction" patch, a sequence of small tabs
// offset left or right of centreline encode a 6-bit junction ID. A tab
// triggers the outer sensor AND the middle sensor simultaneously (the
// middle sensor keeps driving the robot straight throughout the read).
// Each tab is a discrete edge event, not a timed pulse.
//
// Frame: [START: L L R] [6 bits, MSB first, L=1/R=0] [END: R R L]
//
// Bit width is 6 (64 IDs) rather than 8: comfortably covers the 32-junction
// design sizing with 2x headroom, while keeping the marker (and therefore
// the decode time before the physical junction) as short as possible.
//
// START/END are deliberately non-palindromic and mutually distinct from
// each other's reversal, so the very first 3 tab events tell the decoder
// both "begin decoding" and "which direction am I reading in" in one step:
//   START        = L L R
//   END          = R R L
//   reverse(START) = R L L
//   reverse(END)   = L R R
// All four 3-tuples are pairwise distinct.
//
// Reverse-traversal correction: reading the SAME physical tabs from the
// opposite direction both (a) encounters them in reverse physical order,
// and (b) flips every tab's left/right identity, since left/right is
// robot-relative, not room-relative. Recovering the original ID requires
// BOTH reversing the buffered bit order AND flipping every bit's value.
// Doing only one of the two gives a wrong ID — worked example (junction
// ID 23 = 010111): forward tape bits are R L R L L L; read backward, the
// raw buffered bits are 000101; reverse-order alone gives 101000 (=40,
// wrong); flip-alone gives 111010 (=58, wrong); reverse-then-flip gives
// 010111 (=23, correct). See project HTML docs for the full derivation.

#include <stdint.h>

#define MARKER_ID_BITS 6
#define MARKER_ID_MASK 0x3F

typedef enum {
    MARKER_STATE_IDLE,     // watching for a START pattern amid normal line-following
    MARKER_STATE_DECODING, // START matched, buffering bits (then watching for END)
    MARKER_STATE_DONE      // ID decoded and ready via marker_get_id()
} marker_state_t;

typedef enum { TAB_NONE, TAB_LEFT, TAB_RIGHT } tab_event_t;

// Debounce depth: a candidate tab level (or its release) must hold for this
// many consecutive marker_update() calls before it's accepted as real.
// Raw hardware traces showed a tab's outer sensor flickering on/off/on
// several times right at the physical edge of a tab (mechanical/optical
// noise as the sensor crosses the boundary), which broke the clean 3-event
// START/END sequence marker_update() needs. If START/END still misfires
// after this fix, try raising this value or slowing MARKER read-time drive
// speed; if legitimate tabs start getting missed/merged, lower it.
#define MARKER_TAB_DEBOUNCE_COUNT 3

typedef struct {
    marker_state_t state;
    tab_event_t event_history[3]; // rolling window of the last 3 tab events
    uint8_t bit_buffer;           // accumulates up to 6 bits, MSB-first, canonical forward order
    uint8_t bits_collected;
    uint8_t direction;            // 0=unknown, 1=forward, 2=backward
    uint8_t decoded_id;           // valid once state == MARKER_STATE_DONE
    uint8_t last_l, last_m, last_r; // previous DEBOUNCED sensor levels, for edge detection
    uint8_t debounced_left_tab, debounced_right_tab; // current accepted (post-debounce) tab levels
    uint8_t left_count, right_count; // consecutive-call counters toward MARKER_TAB_DEBOUNCE_COUNT
} marker_decoder_t;

static marker_decoder_t marker_dec = {
    MARKER_STATE_IDLE, {TAB_NONE, TAB_NONE, TAB_NONE}, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

// Debounces the raw left/right tab candidate levels: only flips
// debounced_left_tab/debounced_right_tab once the raw level has been
// consistently on (or off) for MARKER_TAB_DEBOUNCE_COUNT consecutive calls,
// filtering brief flicker at a tab's physical edge.
static inline void marker_debounce_step_(uint8_t l, uint8_t m, uint8_t r) {
    uint8_t left_tab_raw  = l && m && !r;
    uint8_t right_tab_raw = r && m && !l;

    if (left_tab_raw == marker_dec.debounced_left_tab) {
        marker_dec.left_count = 0;
    } else {
        marker_dec.left_count++;
        if (marker_dec.left_count >= MARKER_TAB_DEBOUNCE_COUNT) {
            marker_dec.debounced_left_tab = left_tab_raw;
            marker_dec.left_count = 0;
        }
    }

    if (right_tab_raw == marker_dec.debounced_right_tab) {
        marker_dec.right_count = 0;
    } else {
        marker_dec.right_count++;
        if (marker_dec.right_count >= MARKER_TAB_DEBOUNCE_COUNT) {
            marker_dec.debounced_right_tab = right_tab_raw;
            marker_dec.right_count = 0;
        }
    }
}

// Edge-detects a discrete tab event from the DEBOUNCED current vs. previous
// tab level (see marker_debounce_step_ above). A tab = outer sensor AND
// middle simultaneously active; must be a NEW edge (inactive last call,
// active this call), not a sustained level, so a robot briefly stationary
// over a tab doesn't emit repeated events.
static inline tab_event_t marker_read_tab_edge_(uint8_t l, uint8_t m, uint8_t r) {
    marker_debounce_step_(l, m, r);

    uint8_t left_tab_now   = marker_dec.debounced_left_tab;
    uint8_t right_tab_now  = marker_dec.debounced_right_tab;
    uint8_t left_tab_prev  = marker_dec.last_l && marker_dec.last_m && !marker_dec.last_r;
    uint8_t right_tab_prev = marker_dec.last_r && marker_dec.last_m && !marker_dec.last_l;

    tab_event_t ev = TAB_NONE;
    if (left_tab_now && !left_tab_prev) ev = TAB_LEFT;
    else if (right_tab_now && !right_tab_prev) ev = TAB_RIGHT;

    // last_l/last_m/last_r now track the DEBOUNCED tab state (encoded back
    // into l/m/r-shaped booleans) rather than raw instantaneous sensor
    // levels, so left_tab_prev/right_tab_prev above stay consistent with
    // what was actually accepted, not raw noise.
    marker_dec.last_l = (uint8_t)(left_tab_now && !right_tab_now);
    marker_dec.last_m = (uint8_t)(left_tab_now || right_tab_now);
    marker_dec.last_r = (uint8_t)(right_tab_now && !left_tab_now);
    return ev;
}

// Call once per main-loop iteration with the SAME l/m/r reads already taken
// for line-following — never re-reads sensors itself. Advances the decode
// state machine; a completed/failed marker must be consumed (marker_get_id
// then marker_reset) before starting a new one.
static inline void marker_update(uint8_t l, uint8_t m, uint8_t r) {
    tab_event_t ev = marker_read_tab_edge_(l, m, r);
    if (ev == TAB_NONE) return;

    marker_dec.event_history[0] = marker_dec.event_history[1];
    marker_dec.event_history[1] = marker_dec.event_history[2];
    marker_dec.event_history[2] = ev;

    if (marker_dec.state == MARKER_STATE_IDLE) {
        if (marker_dec.event_history[0] == TAB_LEFT &&
            marker_dec.event_history[1] == TAB_LEFT &&
            marker_dec.event_history[2] == TAB_RIGHT) {
            marker_dec.state = MARKER_STATE_DECODING;
            marker_dec.direction = 1; // forward
            marker_dec.bit_buffer = 0;
            marker_dec.bits_collected = 0;
        } else if (marker_dec.event_history[0] == TAB_RIGHT &&
                   marker_dec.event_history[1] == TAB_LEFT &&
                   marker_dec.event_history[2] == TAB_LEFT) {
            marker_dec.state = MARKER_STATE_DECODING;
            marker_dec.direction = 2; // backward
            marker_dec.bit_buffer = 0;
            marker_dec.bits_collected = 0;
        }
        return;
    }

    if (marker_dec.state == MARKER_STATE_DECODING) {
        if (marker_dec.bits_collected < MARKER_ID_BITS) {
            marker_dec.bit_buffer = (uint8_t)((marker_dec.bit_buffer << 1) | (ev == TAB_LEFT ? 1 : 0));
            marker_dec.bits_collected++;
            return;
        }

        if (marker_dec.direction == 1 &&
            marker_dec.event_history[0] == TAB_RIGHT &&
            marker_dec.event_history[1] == TAB_RIGHT &&
            marker_dec.event_history[2] == TAB_LEFT) {
            marker_dec.decoded_id = marker_dec.bit_buffer & MARKER_ID_MASK;
            marker_dec.state = MARKER_STATE_DONE;
        } else if (marker_dec.direction == 2 &&
                   marker_dec.event_history[0] == TAB_LEFT &&
                   marker_dec.event_history[1] == TAB_RIGHT &&
                   marker_dec.event_history[2] == TAB_RIGHT) {
            uint8_t reversed = 0;
            for (uint8_t i = 0; i < MARKER_ID_BITS; i++) {
                reversed = (uint8_t)((reversed << 1) | ((marker_dec.bit_buffer >> i) & 0x01));
            }
            marker_dec.decoded_id = (uint8_t)(~reversed) & MARKER_ID_MASK;
            marker_dec.state = MARKER_STATE_DONE;
        }
        // else: malformed marker (noise/misread) — stays in DECODING past
        // the expected END; caller-side junction-arrival timeout is
        // responsible for forcing a reset if no valid marker completes
        // before the junction patch is reached (see main loop design).
        return;
    }
}

static inline uint8_t marker_has_result(void) { return marker_dec.state == MARKER_STATE_DONE; }
static inline uint8_t marker_get_id(void) { return marker_dec.decoded_id; }
static inline uint8_t marker_direction(void) { return marker_dec.direction; }
static inline uint8_t marker_is_idle(void) { return marker_dec.state == MARKER_STATE_IDLE; }

static inline void marker_reset(void) {
    marker_dec.state = MARKER_STATE_IDLE;
    marker_dec.bits_collected = 0;
    marker_dec.direction = 0;
    marker_dec.event_history[0] = TAB_NONE;
    marker_dec.event_history[1] = TAB_NONE;
    marker_dec.event_history[2] = TAB_NONE;
}
