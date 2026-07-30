# Ward Runner — Autonomous Line-Guided Delivery Rover

*An autonomous, line-guided delivery rover for hospital wards, offices, and institutional buildings*

## 1. Overview

Ward Runner is a small autonomous rover that carries physical items — medication, samples, documents, small equipment — between fixed points inside a building, following a pre-installed tape track rather than building its own map. It is designed to replace the person who currently has to stop what they are doing and walk an item across a ward, floor, or building, in situations where that person's time is better spent on their actual job.

The system is built entirely from parts already validated in earlier coursework: an ATmega328P microcontroller running bare-metal AVR firmware, IR reflectance sensors for line and identifier tracking, an MPU6050 for heading control during turns, HC-SR04 ultrasonic sensors for obstacle detection, and an L298N-driven tank-track chassis. No mapping, no SLAM, and no onboard AI are required — the intelligence lives in a small, pre-installed graph of the building's junctions, not in the robot trying to learn the building itself.

**Single-tier system.** Unlike the Self-drive mapping rover, Ward Runner has no Raspberry Pi and no companion computer. All control, routing, and storage lives entirely on the ATmega328P. Networked multi-robot dispatch is a later phase (see Roadmap), not part of the base build.

## 2. Problem Statement

In hospital wards, offices, and similar institutional buildings, moving small physical items between fixed points — medication from a pharmacy to a ward, a document between offices, a sample between a collection point and a lab — is still done by a person walking it there by hand. This is a poor use of staff time, particularly in healthcare settings where the person capable of making the delivery (a nurse, a lab technician) is also the person whose time is most valuable elsewhere.

Automated alternatives exist, but they do not fit the budget or scale of most Ugandan institutions. Pneumatic tube systems — the standard hospital solution internationally — move items through a fixed network of tubes using compressed air, and are effective, but require permanent infrastructure built into the walls of a facility, a size limit of roughly 1.5–3 kg per carrier, and a cost structure aimed at large, well-funded hospitals. There is little evidence that pneumatic tube systems are in common use across small and medium-sized Ugandan hospitals, which instead rely on manual runners by default.

Consumer devices such as smartphone LiDAR solve a completely different problem — one-off room scanning for a single user — and offer no ongoing delivery capability at all.

## 3. Target Users

The medical-ward use case is the primary focus of this proposal, but the underlying robot — a tape-guided carrier with a taught junction graph — is a general pattern, not a hospital-specific one. It belongs to a well-established category of industrial robot called an AGV (Automated Guided Vehicle), already standard equipment in warehouses; this project applies the same proven approach to smaller institutions that could never justify industrial AGV pricing.

- **Hospital wards and small-to-medium clinics** — moving medication, samples, or documents between a pharmacy/lab and a ward, without pulling a nurse away from patient care.
- **Large offices and law firms** — routing documents or small packages between departments on the same floor.
- **Supermarkets and retail stores** — carrying stock from a storeroom to shelves for restocking, along fixed aisle routes.
- **Warehouses** — the same line-guided carrier pattern already used industrially, here at a fraction of commercial AGV cost.
- **Airports and large institutional buildings** — moving documents, small equipment, or supplies between fixed points across long corridors.
- **Institutional buildings generally** (university departments, government offices) — any setting with a fixed, repeatable delivery route between two or more known points.

## 4. Proposed Solution

Ward Runner follows a physical line — ordinary tape laid on the floor — between a set of fixed points in a building. Multiple destinations are supported through branching tape paths: at each branch, the robot identifies exactly which junction it has reached using a short coded marker built into the tape itself, looks up the correct turn for its current delivery in an onboard table, and executes that turn. A simple onboard terminal (LCD and buttons) lets ward staff enter a destination, add a job to the queue, and confirm receipt of a delivered item.

> The path is installed once, by tape, and does not require the robot to build or understand a map. All routing intelligence is a short lookup table keyed by junction identifier — the same approach used by building signage and lift call systems, adapted to a physical track.

## 5. System Architecture

The rover's onboard control is handled entirely by the ATmega328P, running bare-metal AVR firmware with no Arduino framework. This differs from the team's earlier mapping-rover project (Self-drive), which required a Raspberry Pi to build and serve a live occupancy map — a genuinely heavy computational task. Ward Runner's "map" is a small, fixed graph of a few dozen junctions installed ahead of time, and routing over a graph that size is well within what an 8-bit microcontroller can hold in a few kilobytes of flash. **No Raspberry Pi or WiFi module is required for the base build.**

A networked, multi-robot dispatch layer — where staff can call a robot from a terminal elsewhere in the building — is a natural extension, but is architected as a later phase: one central server coordinating a fleet, rather than a companion computer riding on each robot. See Roadmap (Section 13).

## 6. Line Following

Three IR reflectance sensors are mounted in a row across the front of the chassis, facing down at the floor. Each sensor works by emitting infrared light and measuring how much bounces back: light-coloured floor reflects strongly, while dark tape absorbs most of the light. Reading all three sensors together tells the robot exactly where the line sits relative to the chassis — if the left sensor sees the line, the robot steers right to recentre; if the right sensor sees it, the robot steers left. The middle sensor alone being active means the robot is correctly centred and should continue straight.

## 7. Junction Detection and Identification

A junction is detected when all three sensors trigger at once, corresponding to a deliberately widened patch of tape at every branch point in the track. This event alone tells the robot "a junction is here" but not which junction, or which way to turn — that information comes from a separate coded marker placed a short distance before the physical branch, so the robot decides its turn while still going straight, then executes it at the widened patch.

### Marker encoding

Each marker is a short sequence of tape tabs placed just to the left or right of the centreline. As the robot rolls over them, a tab on the left triggers the left sensor alongside the middle sensor and is read as a binary 1; a tab on the right triggers the right sensor alongside the middle and is read as a 0. The middle sensor continues to drive the robot straight throughout, so reading the marker does not interrupt forward motion. A short, distinctive start pattern signals the firmware to begin decoding; once decoding begins, the normal steering response to left/right triggers is suspended and those triggers are instead appended to a bit buffer until six to eight bits have been collected, yielding a unique junction identifier.

Each tab is a discrete event, not a timed pulse — the robot counts which side triggered, in order, without needing wheel-speed correlation.

### Routing table

The junction identifier is looked up against a small onboard table — "at junction 7, for a delivery to Ward 34, turn right" — rather than the marker itself encoding a destination. This keeps every marker simple regardless of how many wards the building has: the number of unique markers needed scales with the number of physical junctions in the building (typically a few dozen), not with the number of destinations, and a six-bit code already provides 64 possible junction identifiers.

## 8. Installing and Configuring the Junction Graph

The physical tape and junction markers are installed once, by hand, by whoever sets up the building. Separately, the robot needs to be told what that layout looks like — the junction graph and routing table referenced above. This does not require reprogramming the AVR firmware for every new site; it is a setup process carried out through the onboard LCD/button terminal, in two steps.

### Step 1 — teach mode

After the tape is installed, a technician manually drives the robot, using a simple manual-control mode on the terminal buttons, along every leg of the new track once. Each time the robot crosses a junction marker it has not seen before, it automatically logs a new junction identifier, together with which junction it just came from and which direction it took to reach the new one. The graph of how junctions connect to each other is built by the robot experiencing the track directly, rather than a person typing the structure out by hand.

### Step 2 — naming destinations

Once the graph exists, the technician works through a short LCD menu assigning human-meaningful names to specific junction identifiers — for example, "Junction 23 = Ward 14" or "Junction 9 = Pharmacy." This is the only step that involves text-like input, and can be limited to short numeric codes to remain workable on a basic button interface rather than requiring a full keyboard.

### Storage and updates

The graph and destination names are stored in the ATmega328P's onboard EEPROM (1KB), which persists across power cycles without needing a Raspberry Pi or SD card. Buildings with more junctions than comfortably fit in 1KB can add a small external I2C EEPROM chip (e.g. 24LC256), which sits on the same I2C bus already carrying the LCD. If the tape layout changes later — a new branch added, a junction relocated — only the affected section needs to be re-taught; there is no need to reflash firmware.

> This is what makes the robot installable rather than merely demonstrable: a facilities technician, not the original developers, can set it up in a new building using the process above.

### Computing routes from the graph

Teach mode on its own only records raw connectivity — which junctions are directly linked, and in which direction. On its own, that would not tell the robot how to reach a destination; a delivery to Ward A does not happen by the robot wandering junction to junction until it happens to arrive. Instead, once the graph exists, a standard graph-search algorithm (breadth-first search, since junction count matters more than physical distance here) runs once over it, computing the shortest sequence of junctions from the robot's home point to every named destination. A small graph of a few dozen junctions is well within what the ATmega328P can search directly.

The output of that search — for example, junctions 1, 4, 6, 7 to reach Ward A — is stored as the routing table referenced earlier: at each junction along that path, an entry records which way to turn for that specific destination. The robot never searches or guesses during an actual delivery; by the time it is moving, the route has already been worked out and reduced to a lookup at each junction it passes.

## 9. Turn Execution

Once a turn instruction has been resolved, the robot stops responding to the line sensors entirely and executes the turn open-loop, using the MPU6050's gyro heading to pivot a target number of degrees — the same tilt/heading correction already validated on the earlier mapping rover (Self-drive). Line sensors and the turn manoeuvre never run at the same time, which avoids any risk of the steering correction and the turn decision fighting each other. After the pivot completes, the sensors resume and the robot searches for the line directly ahead, which it finds immediately since the new tape leg begins exactly where the turn ends.

## 10. Obstacle Handling

The dual HC-SR04 ultrasonic sensors are repurposed here for forward obstacle detection along the delivery route. If an obstacle blocks the path, the robot halts and signals the blockage on its onboard terminal rather than attempting to force through or silently failing. If the line itself is briefly interrupted (a small gap or scuff), the robot continues straight for a short distance to attempt reacquisition before flagging a fault.

## 11. Delivery Workflow

A member of staff enters a destination on the robot's onboard LCD/button terminal, or hands it an item at its home point. The robot navigates to the destination using the junction logic above, and waits there until the receiving staff member confirms receipt on the terminal — the robot does not proceed to its next job or return home until this confirmation is given, which prevents an item being left unclaimed. A simple queue allows one additional job to be accepted if the robot is interrupted mid-route; the current delivery is always completed before the queued one begins.

## 12. Why Not an Existing Solution

| Approach | Ongoing delivery capability | Infrastructure required | Approximate cost |
|---|---|---|---|
| Manual runner (status quo) | Yes | None | Ongoing staff time, not a one-off cost |
| Pneumatic tube system | Yes | Permanent tubing built into walls | High — aimed at large hospitals |
| Smartphone LiDAR scan | No — one-off room scan only | None | Cost of a high-end smartphone |
| Ward Runner (proposed) | Yes | Tape track only, no wall infrastructure | Low — see budget below |

Ward Runner's case rests on filling the gap between manual runners and pneumatic tube systems: automated and repeatable like a tube system, but installed with tape rather than wall infrastructure, and priced for institutions that could never justify a full pneumatic network.

## 13. Bill of Materials and Budget

Figures in Ugandan Shillings (UGX), sourced from Bbiri Applied ICT Centre (bbiri-centre.com), Kampala. Components already held from the earlier mapping-rover project (Self-drive) are listed separately at zero additional cost.

### Already owned — no additional cost

| Component | Qty | Reference price |
|---|---|---|
| Ultrasonic Sensor HC-SR04 | 1 | 10,000 |
| Arduino board (carries the ATmega328P) | 1 | — |
| 16x2 LCD + I2C backpack | 1 | 20,000 |

### To purchase

| Component | Qty | Unit price | Subtotal |
|---|---|---|---|
| L298N, 2-motor motor driver | 1 | 12,000 | 12,000 |
| Tank crawler chassis, metal panel | 1 | 120,000 | 120,000 |
| 12x18cm perforated prototype board | 1 | 6,000 | 6,000 |
| Male pin header | 1 | 2,000 | 2,000 |
| MPU6050 gyroscope + accelerometer | 1 | 15,000 | 15,000 |
| Double 18650 battery shield V8 (5V 3A / 3V 1A) | 1 | 30,000 | 30,000 |
| Rechargeable 18650 Li-ion battery | 1 | 20,000 | 20,000 |
| 3.7V 18650 battery holder | 1 | 5,000 | 5,000 |
| Ultrasonic sensor bracket | 2 | 5,000 | 10,000 |
| 10kΩ / 20kΩ resistors (est., pack) | 1 | 2,000 | 2,000 |
| IR sensor, line tracking | 3 | 8,000 | 24,000 |
| Buzzer (est.) | 1 | 2,000 | 2,000 |
| Tape for track, plus wiring/misc (est.) | 1 | 5,000 | 5,000 |
| **Total to purchase** | | | **253,000** |

*Note: the figures marked "est." (resistor pack, buzzer, tape/misc) are not on the Bbiri Centre shopping list and are rough placeholders — confirm exact prices before final costing. Every other figure above is a direct quote from bbiri-centre.com. This total covers one robot capable of single-route, single-destination-at-a-time delivery with an onboard terminal; it excludes track installation labour and any future networking/dispatch hardware, scoped separately under Roadmap.*

## 14. Roadmap

1. **Phase 1 — MVP:** single robot, tape-only routing, onboard terminal for destination entry and receipt confirmation. No networking. No Raspberry Pi.
2. **Phase 2 — Remote calling:** a central dispatch server (a single Raspberry Pi for the building, not one per robot) holding the master junction graph and a request queue; each robot gains a low-cost WiFi coprocessor (ESP8266/ESP32) to receive jobs and report status, while the ATmega328P retains full real-time control of motors and sensors.
3. **Phase 3 — Marker durability upgrade:** replacing tape-based junction markers with small RFID tags at each junction, for institutions where tape wear from foot and cart traffic is a concern.
4. **Phase 4 — Multi-robot fleet:** queue and routing logic on the dispatch server extended to coordinate several robots operating on the same track network simultaneously.

## 15. Suggested Phased Implementation Order (Build)

1. **Motor driver + line-following firmware (AVR)** — H-bridge wiring, PWM speed control, IR sensor reads, basic line-centering control loop.
2. **Junction detection** — detect the widened three-sensor trigger patch, distinguish it from ordinary line-following.
3. **Marker decoding** — implement the start-pattern detector and left/right tab bit-buffer decode into a junction identifier.
4. **MPU6050 integration (I2C)** — gyro heading read, verified pivot-to-target-heading turn execution with line sensors disabled during the pivot.
5. **EEPROM graph storage** — teach-mode logging of junction connectivity to onboard EEPROM, plus the destination-naming LCD menu.
6. **BFS route computation** — run breadth-first search over the taught graph, produce and store the per-junction routing table for each named destination.
7. **Obstacle handling** — dual HC-SR04 forward-facing obstacle stop/fault behavior, line-gap reacquisition logic.
8. **Delivery workflow + queue** — LCD/button destination entry, receipt confirmation gating, single-job queue.
9. **Integration test** — full end-to-end delivery run on an installed tape track with at least one branch, from destination entry to confirmed receipt.

## 16. Open Items / Not Yet Decided

- Exact EEPROM layout (bytes per junction record, max junctions before needing the external 24LC256).
- Final tab spacing/timing tolerances for reliable marker decoding at normal driving speed.
- Whether the six-bit or eight-bit junction ID width is used (64 vs 256 junctions) — affects marker length and decode time.
