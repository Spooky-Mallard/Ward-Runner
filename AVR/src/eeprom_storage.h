#pragma once
// Graph storage layer: (de)serializes Junction records, destination names,
// and precomputed routes to/from the ATmega328P's internal EEPROM (1KB).
//
// Drop-in replacement for the project's original sd_storage.h (SD-over-SPI)
// -- same function names/signatures, so graph.h/main.c/ui.h needed no logic
// changes, only this backend swap. SD proved too hard to guarantee reliable
// power/timing for on this build's shared, unregulated supply (see
// STALL_RAMP_TEST/main.c and the various *_TEST sketches' history fighting
// SD_ERR_CMD0 on cold boot). Internal EEPROM has none of that: no SPI mode,
// no chip-select, no card bring-up sequence, no external power rail at all
// -- it's part of the ATmega328P itself.
//
// Tradeoff: only 1KB total, hence graph.h's reduced MAX_JUNCTIONS=8 /
// MAX_DESTINATIONS=4 sizing (fits demo scope of ~4 junctions with margin).
// avr/eeprom.h's eeprom_read_block()/eeprom_update_block() are used instead
// of raw byte pointers -- update_block only writes bytes that actually
// changed, extending EEPROM write-cycle lifetime (~100k cycles/byte) versus
// unconditionally rewriting every byte on every save.
//
// Mutual include with graph.h: this file needs the Junction struct/consts
// (defined in graph.h), and graph.h's bfs_find_route() needs the functions
// declared here. Both files use #pragma once, so it's safe for either to
// be included first -- whichever runs first pulls in the other before
// continuing.
#include "graph.h"
#include "drivers/watchdog.h"
#include <avr/eeprom.h>
#include <string.h>

// --- Layout: fixed byte offsets within the 1KB EEPROM, mirroring
// sd_storage.h's fixed-sector approach but as byte ranges instead of
// 512-byte sectors (no benefit to sector alignment here, EEPROM has no
// block-size constraint).
#define EEPROM_OFF_HEADER     0
#define EEPROM_HEADER_SIZE    6

#define EEPROM_OFF_JUNCTIONS  (EEPROM_OFF_HEADER + EEPROM_HEADER_SIZE)
// id + name + numArms + turn[entry][exit] (int16 each) + destJunction + destArm
#define EEPROM_JUNCTION_SIZE  (1 + JUNCTION_NAME_LEN + 1 + (MAX_ARMS * MAX_ARMS * 2) + MAX_ARMS + MAX_ARMS) // 50 @ MAX_ARMS=4
#define EEPROM_OFF_JUNCTION(id) (EEPROM_OFF_JUNCTIONS + ((uint16_t)(id) * EEPROM_JUNCTION_SIZE))

#define EEPROM_OFF_DESTNAMES  (EEPROM_OFF_JUNCTIONS + ((uint16_t)MAX_JUNCTIONS * EEPROM_JUNCTION_SIZE))
#define EEPROM_DESTNAME_ENTRY_SIZE (DEST_NAME_LEN + 1 + 1) // name + junctionId + armIdx

#define EEPROM_OFF_ROUTES     (EEPROM_OFF_DESTNAMES + ((uint16_t)MAX_DESTINATIONS * EEPROM_DESTNAME_ENTRY_SIZE))
// TurnPlan: hopCount + exitArm[] + turnDegrees[] (int16, gyro turn angle) +
// isAnchor[] + anchorJunctionId[] -- see graph.h. Replaces the old raw
// junction-id-path storage now that delivery counts junction hits instead
// of decoding ids, so what needs to persist is "which arm/angle at hop N"
// rather than "which junction at hop N."
#define EEPROM_ROUTE_ENTRY_SIZE (1 + MAX_JUNCTIONS + (MAX_JUNCTIONS * 2) + MAX_JUNCTIONS + MAX_JUNCTIONS)
#define EEPROM_OFF_ROUTE(destIdx) (EEPROM_OFF_ROUTES + ((uint16_t)(destIdx) * EEPROM_ROUTE_ENTRY_SIZE))

// User-configurable base drive speed (see ui.h's "Set Speed" Settings item):
// a single byte, separate from the graph/route data above so formatting the
// graph (Configure New Site) never touches it. 0xFF (EEPROM's erased-state
// value) means "never set" -- callers must treat 0xFF as "use the
// hardcoded default," not as a literal speed value.
#define EEPROM_OFF_BASE_SPEED (EEPROM_OFF_ROUTES + ((uint16_t)MAX_DESTINATIONS * EEPROM_ROUTE_ENTRY_SIZE))
#define EEPROM_BASE_SPEED_UNSET 0xFF

#define EEPROM_TOTAL_USED (EEPROM_OFF_BASE_SPEED + 1)
// Compile-time sanity check: the ATmega328P has exactly 1024 bytes of
// internal EEPROM. If MAX_JUNCTIONS/MAX_DESTINATIONS are ever raised without
// checking this, the layout would silently overlap itself.
typedef char eeprom_storage_fits_[ (EEPROM_TOTAL_USED <= 1024) ? 1 : -1 ];

#define EEPROM_OK          0
#define EEPROM_ERR_READ    1
#define EEPROM_ERR_WRITE   2

#define EEPROM_MAGIC_0 0x57 // 'W'
#define EEPROM_MAGIC_1 0x52 // 'R'
#define EEPROM_FORMAT_VERSION 1

typedef struct {
    uint8_t junctionCount;
    uint8_t destCount;
    uint8_t homeJunctionId;
} GraphHeader;

// --- Header -------------------------------------------------------------

static inline uint8_t eeprom_storage_read_header(GraphHeader *hdr) {
    uint8_t buf[EEPROM_HEADER_SIZE];
    eeprom_read_block(buf, (const void *)EEPROM_OFF_HEADER, EEPROM_HEADER_SIZE);
    if (buf[0] != EEPROM_MAGIC_0 || buf[1] != EEPROM_MAGIC_1) return EEPROM_ERR_READ;
    // buf[2] = format version, not yet checked (only version 1 exists)
    hdr->junctionCount = buf[3];
    hdr->destCount = buf[4];
    hdr->homeJunctionId = buf[5];
    return EEPROM_OK;
}

static inline uint8_t eeprom_storage_write_header(const GraphHeader *hdr) {
    uint8_t buf[EEPROM_HEADER_SIZE] = {0};
    buf[0] = EEPROM_MAGIC_0;
    buf[1] = EEPROM_MAGIC_1;
    buf[2] = EEPROM_FORMAT_VERSION;
    buf[3] = hdr->junctionCount;
    buf[4] = hdr->destCount;
    buf[5] = hdr->homeJunctionId;
    eeprom_update_block(buf, (void *)EEPROM_OFF_HEADER, EEPROM_HEADER_SIZE);
    return EEPROM_OK;
}

// Writes magic + zeroed header + blanks every junction record (all arms
// ARM_UNSET). Used by the "Configure New Site" Settings screen.
static inline uint8_t eeprom_storage_format(void) {
    GraphHeader hdr = {0, 0, 0};
    eeprom_storage_write_header(&hdr);

    uint8_t buf[EEPROM_JUNCTION_SIZE];
    for (uint8_t id = 0; id < MAX_JUNCTIONS; id++) {
        watchdog_pet(); // one EEPROM write per junction, up to MAX_JUNCTIONS in a row

        memset(buf, 0, sizeof(buf));
        buf[0] = id;
        // name[] left zeroed; numArms=0 at offset 1+JUNCTION_NAME_LEN.
        uint16_t off = 1 + JUNCTION_NAME_LEN + 1;
        // turn[entry][exit] = TURN_UNSET, not 0 -- 0 is a legitimate taught
        // turn (straight through a junction), so it cannot mean "untaught."
        for (uint8_t e = 0; e < MAX_ARMS; e++) {
            for (uint8_t x = 0; x < MAX_ARMS; x++) {
                buf[off++] = (uint8_t)(((int16_t)TURN_UNSET >> 8) & 0xFF);
                buf[off++] = (uint8_t)((int16_t)TURN_UNSET & 0xFF);
            }
        }
        for (uint8_t a = 0; a < MAX_ARMS; a++) buf[off++] = ARM_UNSET; // destJunction
        for (uint8_t a = 0; a < MAX_ARMS; a++) buf[off++] = ARM_UNSET; // destArm

        eeprom_update_block(buf, (void *)EEPROM_OFF_JUNCTION(id), EEPROM_JUNCTION_SIZE);
    }
    return EEPROM_OK;
}

// --- Junctions ------------------------------------------------------------

// Manual byte-packing (not a raw struct memcpy) to avoid any dependence on
// avr-gcc's struct padding layout -- same rationale as the original
// sd_storage.h, kept identical here.
static inline uint8_t eeprom_storage_read_junction(uint8_t id, Junction *out) {
    if (id >= MAX_JUNCTIONS) return EEPROM_ERR_READ;

    uint8_t buf[EEPROM_JUNCTION_SIZE];
    eeprom_read_block(buf, (const void *)EEPROM_OFF_JUNCTION(id), EEPROM_JUNCTION_SIZE);

    out->id = buf[0];
    memcpy(out->name, &buf[1], JUNCTION_NAME_LEN);
    uint16_t off = 1 + JUNCTION_NAME_LEN;
    out->numArms = buf[off++];
    for (uint8_t e = 0; e < MAX_ARMS; e++) {
        for (uint8_t x = 0; x < MAX_ARMS; x++) {
            int16_t hi = buf[off++];
            int16_t lo = buf[off++];
            out->turn[e][x] = (int16_t)((hi << 8) | (lo & 0xFF));
        }
    }
    for (uint8_t a = 0; a < MAX_ARMS; a++) out->destJunction[a] = buf[off++];
    for (uint8_t a = 0; a < MAX_ARMS; a++) out->destArm[a] = buf[off++];
    return EEPROM_OK;
}

static inline uint8_t eeprom_storage_write_junction(uint8_t id, const Junction *j) {
    if (id >= MAX_JUNCTIONS) return EEPROM_ERR_WRITE;

    uint8_t buf[EEPROM_JUNCTION_SIZE] = {0};
    buf[0] = id;
    memcpy(&buf[1], j->name, JUNCTION_NAME_LEN);
    uint16_t off = 1 + JUNCTION_NAME_LEN;
    buf[off++] = j->numArms;
    for (uint8_t e = 0; e < MAX_ARMS; e++) {
        for (uint8_t x = 0; x < MAX_ARMS; x++) {
            buf[off++] = (uint8_t)((j->turn[e][x] >> 8) & 0xFF);
            buf[off++] = (uint8_t)(j->turn[e][x] & 0xFF);
        }
    }
    for (uint8_t a = 0; a < MAX_ARMS; a++) buf[off++] = j->destJunction[a];
    for (uint8_t a = 0; a < MAX_ARMS; a++) buf[off++] = j->destArm[a];

    eeprom_update_block(buf, (void *)EEPROM_OFF_JUNCTION(id), EEPROM_JUNCTION_SIZE);
    return EEPROM_OK;
}

// --- Turn plans (counting-based navigation) --------------------------------
// See graph.h's TurnPlan struct / build_turn_plan(). Manual byte-packing,
// same rationale as eeprom_storage_read/write_junction() -- no dependence
// on struct padding layout.
static inline uint8_t eeprom_storage_read_turnplan(uint8_t destIdx, TurnPlan *out) {
    if (destIdx >= MAX_DESTINATIONS) return EEPROM_ERR_READ;

    uint8_t buf[EEPROM_ROUTE_ENTRY_SIZE];
    eeprom_read_block(buf, (const void *)EEPROM_OFF_ROUTE(destIdx), EEPROM_ROUTE_ENTRY_SIZE);
    uint16_t off = 0;
    out->hopCount = buf[off++];
    memcpy(out->exitArm, &buf[off], MAX_JUNCTIONS); off += MAX_JUNCTIONS;
    for (uint8_t i = 0; i < MAX_JUNCTIONS; i++) {
        int16_t hi = buf[off++];
        int16_t lo = buf[off++];
        out->turnDegrees[i] = (int16_t)((hi << 8) | (lo & 0xFF));
    }
    memcpy(out->isAnchor, &buf[off], MAX_JUNCTIONS); off += MAX_JUNCTIONS;
    memcpy(out->anchorJunctionId, &buf[off], MAX_JUNCTIONS);
    return EEPROM_OK;
}

static inline uint8_t eeprom_storage_write_turnplan(uint8_t destIdx, const TurnPlan *plan) {
    if (destIdx >= MAX_DESTINATIONS) return EEPROM_ERR_WRITE;

    uint8_t buf[EEPROM_ROUTE_ENTRY_SIZE];
    uint16_t off = 0;
    buf[off++] = plan->hopCount;
    memcpy(&buf[off], plan->exitArm, MAX_JUNCTIONS); off += MAX_JUNCTIONS;
    for (uint8_t i = 0; i < MAX_JUNCTIONS; i++) {
        buf[off++] = (uint8_t)((plan->turnDegrees[i] >> 8) & 0xFF);
        buf[off++] = (uint8_t)(plan->turnDegrees[i] & 0xFF);
    }
    memcpy(&buf[off], plan->isAnchor, MAX_JUNCTIONS); off += MAX_JUNCTIONS;
    memcpy(&buf[off], plan->anchorJunctionId, MAX_JUNCTIONS);
    eeprom_update_block(buf, (void *)EEPROM_OFF_ROUTE(destIdx), EEPROM_ROUTE_ENTRY_SIZE);
    return EEPROM_OK;
}

// --- Destination names ------------------------------------------------------

// All MAX_DESTINATIONS entries are stored back-to-back and read/written as
// a whole rather than per-entry, matching the original sd_storage.h's
// "naming destinations is an infrequent, human-paced setup operation"
// rationale -- at this reduced sizing (4*10=40 bytes) it's cheap regardless.
static inline uint8_t eeprom_storage_read_destname(uint8_t destIdx, char *name, uint8_t *junctionId, uint8_t *armIdx) {
    if (destIdx >= MAX_DESTINATIONS) return EEPROM_ERR_READ;

    uint16_t off = EEPROM_OFF_DESTNAMES + ((uint16_t)destIdx * EEPROM_DESTNAME_ENTRY_SIZE);
    uint8_t buf[EEPROM_DESTNAME_ENTRY_SIZE];
    eeprom_read_block(buf, (const void *)off, EEPROM_DESTNAME_ENTRY_SIZE);
    memcpy(name, buf, DEST_NAME_LEN);
    *junctionId = buf[DEST_NAME_LEN];
    *armIdx = buf[DEST_NAME_LEN + 1];
    return EEPROM_OK;
}

static inline uint8_t eeprom_storage_write_destname(uint8_t destIdx, const char *name, uint8_t junctionId, uint8_t armIdx) {
    if (destIdx >= MAX_DESTINATIONS) return EEPROM_ERR_WRITE;

    uint16_t off = EEPROM_OFF_DESTNAMES + ((uint16_t)destIdx * EEPROM_DESTNAME_ENTRY_SIZE);
    uint8_t buf[EEPROM_DESTNAME_ENTRY_SIZE];
    memcpy(buf, name, DEST_NAME_LEN);
    buf[DEST_NAME_LEN] = junctionId;
    buf[DEST_NAME_LEN + 1] = armIdx;
    eeprom_update_block(buf, (void *)off, EEPROM_DESTNAME_ENTRY_SIZE);
    return EEPROM_OK;
}

// Removes destination destIdx and shifts every later destination (name +
// turn plan) down by one slot, so destination indices stay contiguous
// 0..destCount-2 afterward -- callers (the delivery menu, Name
// Destinations) all assume a dense 0..destCount-1 range, so a "tombstone"
// approach (leaving a hole) would need every caller to skip holes instead;
// shifting keeps that assumption valid with no other code changes needed.
// hdr must be the CALLER's already-read header; this updates hdr->destCount
// in place and the caller is responsible for writing it back (matches the
// existing convention where main.c owns the single shared header
// read/modify/write, not this layer).
static inline uint8_t eeprom_storage_delete_destination(uint8_t destIdx, GraphHeader *hdr) {
    if (destIdx >= hdr->destCount) return EEPROM_ERR_WRITE;

    for (uint8_t i = destIdx; i + 1 < hdr->destCount; i++) {
        char name[DEST_NAME_LEN];
        uint8_t junctionId, armIdx;
        eeprom_storage_read_destname((uint8_t)(i + 1), name, &junctionId, &armIdx);
        eeprom_storage_write_destname(i, name, junctionId, armIdx);

        TurnPlan plan;
        eeprom_storage_read_turnplan((uint8_t)(i + 1), &plan);
        eeprom_storage_write_turnplan(i, &plan);
    }

    hdr->destCount--;
    return EEPROM_OK;
}

// --- User-configurable base drive speed ---

// Returns the saved base speed, or EEPROM_BASE_SPEED_UNSET (0xFF) if never
// set -- caller is responsible for substituting its own hardcoded default
// in that case (see main.c's boot sequence).
static inline uint8_t eeprom_storage_read_base_speed(void) {
    return eeprom_read_byte((const uint8_t *)EEPROM_OFF_BASE_SPEED);
}

static inline void eeprom_storage_write_base_speed(uint8_t speed) {
    eeprom_update_byte((uint8_t *)EEPROM_OFF_BASE_SPEED, speed);
}
