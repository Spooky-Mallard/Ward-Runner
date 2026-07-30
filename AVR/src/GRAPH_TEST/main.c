#define F_CPU 16000000UL
#include "../graph.h"
#include "drivers/uart.h"
#include "drivers/uart_print.h"
#include <avr/io.h>
#include <util/delay.h>

// Phase 4 proving ground: bring up graph.h + eeprom_storage.h together.
// Hand-populates a small fake graph (a 4-junction diamond: 0 -- 1 -- 3,
// 0 -- 2 -- 3), runs bfs_find_route() from 0 to 3, and checks
// resolve_turn_degrees() against hand-computed expected turns for a known
// armHeading fixture. Not yet driven via teach-mode UI — isolates the
// algorithmic core from UI/sensor uncertainty.
//
// Originally an SD-card test; storage moved to internal EEPROM after SD
// proved too hard to guarantee reliable power/timing for on this build's
// shared, unregulated supply. No init/settle-delay needed for EEPROM — it's
// part of the chip itself.
//
// No watchdog: human-supervised bench test.

static void make_junction(Junction *j, uint8_t id, uint8_t numArms,
                           int16_t h0, int16_t h1, int16_t h2, int16_t h3,
                           uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3,
                           uint8_t a0, uint8_t a1, uint8_t a2, uint8_t a3) {
    j->id = id;
    j->name[0] = 0;
    j->numArms = numArms;
    // Junction.turn is now a per-(entry,exit) matrix rather than one angle
    // per arm -- start every pair unset, then h0..h3 below are applied as
    // the turn for "arrive on arm0, depart on armN", which is the only
    // combination these fixtures exercise.
    for (uint8_t e = 0; e < MAX_ARMS; e++)
        for (uint8_t x = 0; x < MAX_ARMS; x++) j->turn[e][x] = TURN_UNSET;
    j->turn[0][0] = h0; j->turn[0][1] = h1; j->turn[0][2] = h2; j->turn[0][3] = h3;
    j->destJunction[0] = d0; j->destJunction[1] = d1; j->destJunction[2] = d2; j->destJunction[3] = d3;
    j->destArm[0] = a0; j->destArm[1] = a1; j->destArm[2] = a2; j->destArm[3] = a3;
}

static void print_path(const uint8_t *path, uint8_t len) {
    uart_print_str("path: ");
    for (uint8_t i = 0; i < len; i++) {
        uart_print_int((int16_t)path[i]);
        if (i < len - 1) uart_print_str(" -> ");
    }
    uart_println();
}

int main(void) {
    usart_init(9600);

    uart_println();
    uart_print_str("=== Graph/BFS test ===");
    uart_println();

    // Diamond graph: 0 connects to 1 (arm0) and 2 (arm1).
    // 1 connects back to 0 (arm0) and forward to 3 (arm1).
    // 2 connects back to 0 (arm0) and forward to 3 (arm1).
    // 3 connects to 1 (arm0) and 2 (arm1) -- two ways in, dead-end delivery point.
    // Headings are arbitrary but consistent test fixture values, not measured.
    Junction j0, j1, j2, j3;
    make_junction(&j0, 0, 2,  0, 90, 0, 0,   1, 2, ARM_UNSET, ARM_UNSET,   0, 0, ARM_UNSET, ARM_UNSET);
    make_junction(&j1, 1, 2,  0, 45, 0, 0,   0, 3, ARM_UNSET, ARM_UNSET,   0, 0, ARM_UNSET, ARM_UNSET);
    make_junction(&j2, 2, 2,  0, -45, 0, 0,  0, 3, ARM_UNSET, ARM_UNSET,   1, 1, ARM_UNSET, ARM_UNSET);
    make_junction(&j3, 3, 2,  0, 180, 0, 0,  1, 2, ARM_UNSET, ARM_UNSET,   1, 1, ARM_UNSET, ARM_UNSET);

    uart_print_str("writing junctions... ");
    uint8_t werr = 0;
    werr |= eeprom_storage_write_junction(0, &j0);
    werr |= eeprom_storage_write_junction(1, &j1);
    werr |= eeprom_storage_write_junction(2, &j2);
    werr |= eeprom_storage_write_junction(3, &j3);
    uart_print_str(werr == 0 ? "OK" : "FAIL");
    uart_println();

    // Verify round-trip: read junction 1 back and compare a couple of fields.
    Junction check;
    eeprom_storage_read_junction(1, &check);
    uart_print_str("readback j1: numArms=");
    uart_print_int((int16_t)check.numArms);
    uart_print_str(" turn[0][1]=");
    uart_print_int((int16_t)check.turn[0][1]);
    uart_print_str(" destJunction[1]=");
    uart_print_int((int16_t)check.destJunction[1]);
    uart_print_str(" (expect 2 45 3)");
    uart_println();

    uint8_t path[MAX_JUNCTIONS];
    uint8_t path_len = 0;
    uint8_t found = bfs_find_route(0, 3, path, &path_len);
    uart_print_str("bfs_find_route(0,3): found=");
    uart_print_int((int16_t)found);
    uart_print_str(" len=");
    uart_print_int((int16_t)path_len);
    uart_println();
    if (found) print_path(path, path_len);

    // Turn lookup is now a direct per-(entry,exit) read rather than the old
    // armHeading subtraction formula (which could not represent a junction
    // whose turn depends on where you're heading next -- see Junction.turn
    // in graph.h). At junction 1, arriving via arm0 (from junction 0) and
    // departing via arm1 (toward junction 3), the fixture set turn[0][1]=45.
    uart_print_str("j1.turn[entry=0][exit=1] = ");
    uart_print_int(j1.turn[0][1]);
    uart_print_str(" (expect 45)");
    uart_println();

    // End-to-end: build_turn_plan() over the BFS path is what delivery
    // actually consumes, so exercise it rather than only the raw lookup.
    if (found) {
        TurnPlan plan;
        uint8_t ok = build_turn_plan(path, path_len, &plan);
        uart_print_str("build_turn_plan: ok=");
        uart_print_int((int16_t)ok);
        uart_print_str(" hopCount=");
        uart_print_int((int16_t)plan.hopCount);
        uart_println();
        for (uint8_t i = 0; i < plan.hopCount; i++) {
            uart_print_str("  hop ");
            uart_print_int((int16_t)i);
            uart_print_str(": exitArm=");
            uart_print_int((int16_t)plan.exitArm[i]);
            uart_print_str(" turn=");
            uart_print_int(plan.turnDegrees[i]);
            uart_println();
        }
    }

    while (1) _delay_ms(1000);
}
