#pragma once
// Junction graph: per-junction arm headings (for turn resolution) and BFS
// route search over plain undirected connectivity.
//
// Two separate jobs, deliberately kept apart:
//   1. WHICH junctions to visit — bfs_find_route(), a plain hop-count search
//      over connectivity alone (destJunction[] IS the adjacency list, no
//      separate structure). Run once, offline, from "Compute Routes."
//   2. WHICH WAY to turn at each one — build_turn_plan() reads each hop's
//      armHeading[] value directly (see its own comment below for why),
//      precomputed once offline, not searched or computed live. Never
//      needs to know the robot's absolute heading/compass direction.
//
// armHeading[] is an INCREMENTAL turn amount (how far the operator
// physically pivoted, measured fresh from teach mode's reset-just-before-
// each-pivot accumulator), not an absolute reference angle -- confirmed on
// hardware after an earlier subtraction-based formula
// (armHeading[exit]-armHeading[entry]+180, designed for a directional-
// graph-avoidance scheme that assumed armHeading was absolute) produced
// spurious ~180 degree turns at straight-through junctions. Storing an
// incremental-per-arm value instead of MAX_ARMS*MAX_ARMS explicit
// per-pair turns is still the right tradeoff (most pairs go untaught, and
// it's what teach mode can naturally measure), just applied directly now
// instead of through subtraction.
//
// Why BFS not Dijkstra: edges are unweighted by design (brief: "junction
// count matters more than physical distance"). Each taught leg counts as
// one hop regardless of tape length, since minimizing the number of turns
// — each a precision-dependent gyro pivot and a real failure point — matters
// more than minimizing travel distance. Dijkstra would need a per-edge
// weight (tape length or drive time) that teach mode has no reliable way to
// measure anyway, since a human drives teach mode at inconsistent speed.

#include "drivers/watchdog.h"
#include <stdint.h>

// Sized for internal ATmega328P EEPROM (1KB total) rather than the SD card
// this project originally used -- SD's power/timing requirements proved too
// hard to guarantee on this build's shared/unregulated supply, so storage
// moved to the chip's internal EEPROM instead (see eeprom_storage.h). 8
// junctions / 4 destinations comfortably covers the demo scope (max ~4
// junctions needed) with headroom, and fits well under 1KB: junctions
// 8*26=208B, routes 4*(8+1)=36B, destnames 4*10=40B, header ~6B, total
// ~290B.
#define MAX_JUNCTIONS 8
#define MAX_ARMS 4
#define MAX_DESTINATIONS 4
#define JUNCTION_NAME_LEN 8
#define DEST_NAME_LEN 8
#define ARM_UNSET 0xFF // sentinel: this arm slot is untaught / no connection
// Sentinel for Junction.turn[entry][exit]: this entry/exit pair was never
// taught. Deliberately not 0 -- 0 is a legitimate taught value (driving
// straight through a junction, e.g. the dead-end acknowledgements in teach
// mode), so it cannot double as "no data."
#define TURN_UNSET ((int16_t)-32768)

typedef struct {
    uint8_t id;                       // 0..31; redundant with SD sector index, kept for sanity-checking on read
    char name[JUNCTION_NAME_LEN];     // optional short label, not required to be set
    uint8_t numArms;                  // how many arms actually taught (0..MAX_ARMS)
    // The pivot to perform when passing THROUGH this junction, indexed by
    // [arm arrived on][arm departed on], in degrees, gyro-measured during
    // teach mode. TURN_UNSET = that entry/exit combination was never taught.
    //
    // This replaced a flat armHeading[MAX_ARMS] (one angle per arm, indexed
    // only by the ARRIVING arm). That model could not represent a junction
    // where the same approach leads to different branches: confirmed on
    // hardware, J1 entered from J0 needs +82 to continue to J2 but -90 to
    // continue to J4, and both legs wrote the same armHeading[0] slot. The
    // last teach pass won, so a J0->J1->J2 delivery executed -90 and turned
    // left toward J4 instead. The turn is a function of the entry AND exit
    // arm together, so it has to be stored per pair.
    int16_t turn[MAX_ARMS][MAX_ARMS];
    uint8_t destJunction[MAX_ARMS];   // which junction each arm connects to (ARM_UNSET = untaught)
    uint8_t destArm[MAX_ARMS];        // which arm of destJunction[i] this arm connects to (that junction's entry arm)
} Junction; // 1+8+1+4*4*2+4+4 = 50 bytes

// Counting-based navigation: a precomputed, per-destination sequence of
// which arm to take at each junction HIT along a route, indexed by hop
// count (0-based: hop 0 is the first junction crossed after leaving home)
// rather than by junction id. Built once, offline, from a BFS path -- the
// runtime delivery loop never looks up a Junction record or decodes an id
// at all, it just counts all-3-sensor crossings and indexes into this.
//
// isAnchor[i]/anchorJunctionId[i]: hop i is a "named" junction (a taught
// destination or a dead-end, numArms==1) if isAnchor[i] is set. Reaching
// one lets the runtime self-correct its hop counter to i, healing a
// missed/double count anywhere earlier in the route, since these are the
// only points where the robot's actual position is independently knowable
// without decoding an id.
//
// Defined here (before eeprom_storage.h's #include below) since
// eeprom_storage_read/write_turnplan() need this type visible; same
// ordering reason Junction is defined above the include.
#define TURN_PLAN_MAX_HOPS MAX_JUNCTIONS
typedef struct {
    uint8_t hopCount;
    uint8_t exitArm[TURN_PLAN_MAX_HOPS];
    int16_t turnDegrees[TURN_PLAN_MAX_HOPS]; // gyro turn angle at this hop -- the exact armHeading
                                              // value teach mode recorded for the arriving arm at
                                              // this hop's destination junction, applied directly as
                                              // a turn relative to the robot's current heading (see
                                              // build_turn_plan()). Delivery turns via
                                              // turn_to_angle_gyro(), never by hand; only teach mode's
                                              // pivot-measurement is manual.
    uint8_t isAnchor[TURN_PLAN_MAX_HOPS];
    uint8_t anchorJunctionId[TURN_PLAN_MAX_HOPS];
} TurnPlan; // 1 + 8 + 8*2 + 8 + 8 = 41 bytes

// Full junction table is never held resident in SRAM at once -- callers
// read one Junction at a time from internal EEPROM via
// eeprom_storage_read_junction() (see eeprom_storage.h) as needed: during
// delivery, only the current junction; during BFS, one per node expansion.
// At this reduced 8-junction sizing the whole table would only be 208
// bytes, small enough it COULD be SRAM-resident, but the one-at-a-time
// pattern is kept anyway for consistency with how BFS was originally
// designed and because avr-libc's eeprom_read_block() is cheap enough that
// there's no real cost to keep doing it this way.
//
// eeprom_storage.h is included here (after Junction is defined above)
// rather than the other way around, since bfs_find_route() below needs
// eeprom_storage_read_junction()/EEPROM_OK. eeprom_storage.h's own
// #pragma once makes this safe regardless of which of the two headers a
// caller includes first.
#include "eeprom_storage.h"

// Normalizes any angle into (-180, 180].
// Given a junction record and the id of the next junction in the route,
// finds which arm leads there. Returns 0xFF if no arm matches (shouldn't
// happen for a BFS-produced route against a consistent graph, but a caller
// must treat 0xFF as "route/graph mismatch, halt" rather than guess).
static inline uint8_t find_exit_arm(const Junction *j, uint8_t next_junction_id) {
    for (uint8_t arm = 0; arm < j->numArms; arm++) {
        if (j->destJunction[arm] == next_junction_id) return arm;
    }
    return 0xFF;
}

static Junction turnplan_junction_scratch;

// Walks a BFS path (path[0]==start, path[out_len-1]==target) into a
// TurnPlan. path[] itself is only ever the sequence of junction ids taken
// to build the plan offline -- it is NOT retained or consulted again once
// this returns; delivery only ever touches the TurnPlan afterward.
//
// Turn angle model (confirmed against how teach mode actually measures):
// armHeading[] is NOT an absolute compass heading -- it's the INCREMENTAL
// pivot the operator physically turned, measured fresh from whatever
// direction the robot happened to be facing at that moment (teach mode
// resets the gyro accumulator to 0 right before every pivot). So the turn
// to execute at delivery time is exactly that recorded value, applied as
// a relative turn from the robot's current heading -- turn_to_angle_gyro()
// already turns relative to current heading, not to an absolute bearing,
// so no further math is needed. There is no entry-arm subtraction and no
// +180 correction: those assumed armHeading was an absolute reference
// angle, which isn't how it's actually taught.
//
// The recorded angle for hop i (arriving at path[i+1]) lives on
// path[i+1]'s OWN junction record, at whichever arm points back to
// path[i] -- that's exactly the arm teach_finish_turn_measure() writes
// to (armHeading[new_arm] on the ARRIVING junction, not the departing
// one), so this reads path[i+1] first to find that arm via
// find_exit_arm(path[i+1]'s record, path[i]), then takes its armHeading.
//
// Returns 1 on success, 0 if any hop's exit arm couldn't be resolved
// (graph/path mismatch -- shouldn't happen for a BFS-produced path against
// a consistent graph, same failure mode find_exit_arm() itself guards).
static inline uint8_t build_turn_plan(const uint8_t *path, uint8_t path_len, TurnPlan *out) {
    if (path_len == 0 || path_len > TURN_PLAN_MAX_HOPS + 1) return 0;

    out->hopCount = (uint8_t)(path_len - 1);
    for (uint8_t i = 0; i < out->hopCount; i++) {
        uint8_t from_id = path[i];
        uint8_t to_id = path[i + 1];

        if (eeprom_storage_read_junction(from_id, &turnplan_junction_scratch) != EEPROM_OK) return 0;

        uint8_t exit_arm = find_exit_arm(&turnplan_junction_scratch, to_id);
        if (exit_arm == 0xFF) return 0;
        out->exitArm[i] = exit_arm;

        if (eeprom_storage_read_junction(to_id, &turnplan_junction_scratch) != EEPROM_OK) return 0;
        uint8_t arrival_arm = find_exit_arm(&turnplan_junction_scratch, from_id);

        // The pivot at to_id depends on BOTH the arm arrived on and the arm
        // departed on -- see Junction.turn's comment for the hardware-
        // confirmed bug that a single per-arm angle caused. The departing
        // arm is whichever one points at the NEXT junction in the path; on
        // the final hop there is no next junction (the robot stops at the
        // destination), so no turn is executed there at all.
        int16_t turn_deg = 0;
        if (arrival_arm != 0xFF && (i + 1) < out->hopCount) {
            uint8_t next_id = path[i + 2];
            uint8_t depart_arm = find_exit_arm(&turnplan_junction_scratch, next_id);
            if (depart_arm != 0xFF) {
                int16_t t = turnplan_junction_scratch.turn[arrival_arm][depart_arm];
                if (t != TURN_UNSET) turn_deg = t;
            }
        }
        out->turnDegrees[i] = turn_deg;

        uint8_t is_last_hop = (i == (uint8_t)(out->hopCount - 1));
        uint8_t is_dead_end = (turnplan_junction_scratch.numArms == 1);
        if (is_last_hop || is_dead_end) {
            out->isAnchor[i] = 1;
            out->anchorJunctionId[i] = to_id;
        } else {
            out->isAnchor[i] = 0;
            out->anchorJunctionId[i] = 0xFF;
        }
    }
    return 1;
}

// --- BFS ---
// Scratch arrays are module-static (not stack-local) since they're only
// ever used one call at a time (single-threaded, no recursion) and keeping
// them off the stack avoids a 96-byte transient stack spike during the
// deepest point of route computation.
static uint8_t bfs_visited[MAX_JUNCTIONS];
static uint8_t bfs_queue[MAX_JUNCTIONS];
static uint8_t bfs_parent[MAX_JUNCTIONS];
static Junction bfs_junction_scratch;
static uint8_t bfs_rev_path[MAX_JUNCTIONS];

// Finds the shortest (fewest-hops) path from start_id to target_id over
// the taught graph. Junction records are fetched one at a time from SD as
// each node is expanded — destJunction[] inside each on-SD record IS the
// adjacency list, so no separate in-SRAM graph structure is built or held.
// out_path must have room for MAX_JUNCTIONS entries. Returns 1 if a path
// was found (out_path/out_len populated, path[0]==start_id,
// path[out_len-1]==target_id), 0 if unreachable or a read failed.
//
// Queue-bound proof: each junction id is marked visited at the moment it
// is enqueued (not at dequeue), so it can enter bfs_queue at most once —
// q_tail can therefore never exceed MAX_JUNCTIONS, making the fixed-size
// array provably sufficient with no overflow check needed.
static inline uint8_t bfs_find_route(uint8_t start_id, uint8_t target_id, uint8_t *out_path, uint8_t *out_len) {
    for (uint8_t i = 0; i < MAX_JUNCTIONS; i++) {
        bfs_visited[i] = 0;
        bfs_parent[i] = 0xFF;
    }

    uint8_t q_head = 0, q_tail = 0;
    bfs_queue[q_tail++] = start_id;
    bfs_visited[start_id] = 1;

    if (start_id == target_id) {
        out_path[0] = start_id;
        *out_len = 1;
        return 1;
    }

    while (q_head != q_tail) {
        watchdog_pet(); // each iteration does an EEPROM read; at the reduced
                         // 8-junction sizing this loop is short, but pet
                         // anyway for consistency/safety margin.

        uint8_t cur = bfs_queue[q_head++];

        if (eeprom_storage_read_junction(cur, &bfs_junction_scratch) != EEPROM_OK) continue;

        for (uint8_t arm = 0; arm < bfs_junction_scratch.numArms; arm++) {
            uint8_t neighbor = bfs_junction_scratch.destJunction[arm];
            if (neighbor == 0xFF || bfs_visited[neighbor]) continue;

            bfs_visited[neighbor] = 1;
            bfs_parent[neighbor] = cur;

            if (neighbor == target_id) {
                // Reconstruct immediately: walk parent[] back to start, then reverse.
                uint8_t len = 0;
                uint8_t node = target_id;
                while (node != start_id) {
                    bfs_rev_path[len++] = node;
                    node = bfs_parent[node];
                }
                bfs_rev_path[len++] = start_id;
                for (uint8_t i = 0; i < len; i++) out_path[i] = bfs_rev_path[len - 1 - i];
                *out_len = len;
                return 1;
            }

            bfs_queue[q_tail++] = neighbor;
        }
    }

    return 0; // target unreachable from start
}
