# Technical Report

# for

# Ward Runner — An Autonomous Line-Guided Delivery Rover

**Prepared by**

Group Name: `[TODO: place your group number here]`

| Reg No #         | Stud No #         | Name           |
| ---------------- | ----------------- | -------------- |
| `[TODO: Reg No]` | `[TODO: Stud No]` | `[TODO: Name]` |
| `[TODO: Reg No]` | `[TODO: Stud No]` | `[TODO: Name]` |
| `[TODO: Reg No]` | `[TODO: Stud No]` | `[TODO: Name]` |
| `[TODO: Reg No]` | `[TODO: Stud No]` | `[TODO: Name]` |
| `[TODO: Reg No]` | `[TODO: Stud No]` | `[TODO: Name]` |

**Mentor:** `[TODO: place your mentor's name here]`

**Course:** CSC 1304 Practical Skills Development

**Date:** `[TODO: place the date of submission here]`

---

## Contents

*`[TODO: In Word, delete this list and press F9 on the template's existing TOC field to regenerate page numbers automatically. Do not type the contents by hand.]`*

- Abstract
- 1 Introduction
  - 1.1 User Challenge
  - 1.2 Project Goals
  - 1.3 Functional Requirements
- 2 Project Results
  - 2.1 Product Design
  - 2.2 Product Functionality and Screenshots
  - 2.3 Project Website and Repository
- 3 Limitations and Next Steps
  - 3.1 Limitations
  - 3.2 Next Steps
- References
- 4 Appendix A – Project Work Plan
- Appendix B – Contribution by Team Members

---

## Abstract

In hospital wards, offices and similar institutional buildings, small items — medication, laboratory samples, documents — are still moved from place to place by a member of staff who stops what they are doing and walks the item there. In a hospital this is usually a nurse or a laboratory technician, which means the person making the delivery is often the person whose time is worth the most elsewhere.

Ward Runner is an autonomous delivery rover that carries those items along a track of ordinary tape laid on the floor. It is built on an ATmega328P microcontroller programmed bare-metal in C, and uses three infrared reflectance sensors to follow the tape, an MPU6050 gyroscope to execute turns, an ultrasonic sensor to stop for obstacles, and a 16×2 LCD with four buttons as its operator terminal.

The robot does not attempt to build a map of the building. Instead, a technician drives it around the track once in a "teach mode", during which the robot records the junctions it crosses and the turns performed at each. That taught graph is stored in the microcontroller's internal EEPROM and survives power cycles. When a delivery is requested, a breadth-first search over the stored graph produces the shortest sequence of junctions to the destination, which is reduced to a list of turns before the robot starts moving. The robot performs no searching while it is driving; it counts junctions and executes the turn already computed for each one.

The completed rover follows tape, detects and turns at junctions, routes between taught destinations, stops for obstacles, and waits for a member of staff to confirm receipt before accepting another job. The firmware occupies 16,846 bytes of the 32 KB flash available.

---

## 1 Introduction

This document reports on the design, construction and testing of Ward Runner, a delivery robot built for the CSC 1304 Practical Skills Development course. It describes the problem the robot addresses, the design decisions taken, the system as actually built, and an honest account of what the robot does not yet do.

The report is organised as follows. Section 1 sets out the problem and the goals of the project, and lists what the robot is required to do. Section 2 covers the design of the system and the functionality delivered, with photographs and screenshots of the working robot. Section 3 states the limitations of the current build and describes what would be done next. Appendix A gives the project work plan, and Appendix B records what each member of the group contributed.

### 1.1 User Challenge

Moving small physical items between fixed points inside an institutional building is, in most Ugandan hospitals and offices, still a manual task. Medication travels from a pharmacy to a ward in somebody's hands. A sample goes from a collection point to a laboratory the same way. A document moves between two offices on the same floor because a person carried it there.

The cost of this is not the walking itself but who does the walking. In a ward, the staff member available to make the trip is typically a nurse or a technician, and the time spent away from patients or from laboratory work is time that cannot be recovered. The trips are short, frequent, and entirely predictable — the same route, between the same two points, several times a day.

Automated alternatives exist but do not fit. Pneumatic tube systems are the standard hospital solution internationally, moving carriers through a network of tubes using compressed air. They work well, but they require tubing built permanently into the walls of the building, limit each carrier to roughly 1.5–3 kg, and are priced for large, well-funded hospitals. There is little evidence of them being in general use across small and medium Ugandan hospitals, which default to manual runners instead. Industrial automated guided vehicles solve the same problem in warehouses, but at a cost no small clinic could justify.

What is missing is something between the two: automated and repeatable like a tube system, but installed with tape rather than construction work, and cheap enough for an institution that will never buy a pneumatic network.

### 1.2 Project Goals

Ward Runner is a small tracked rover that carries items between fixed points in a building by following a line of tape on the floor. Its goal is to remove short, repetitive, predictable delivery trips from staff workload without requiring any permanent alteration to the building.

The design rests on one decision: the robot is not asked to understand the building. It has no map, no SLAM, no camera and no onboard machine learning. The route is physically present on the floor as tape, and the robot's only model of the building is a small graph of junctions — which junction connects to which, and what turn to make between them. A graph of that size fits comfortably in a few hundred bytes of EEPROM and can be searched by an 8-bit microcontroller in a fraction of a second. This is what allows the entire system to run on a single ATmega328P with no companion computer, no Raspberry Pi and no network connection.

The second decision that shapes the product is that the junction graph is taught, not programmed. A facilities technician installs the tape, drives the robot around each leg of the track once using the buttons on the robot itself, and confirms each junction on the LCD as it is crossed. The robot builds the graph from that drive. Assigning names to destinations is a short menu operation afterwards. No part of installing Ward Runner in a new building requires reflashing firmware or editing source code, which is what separates a robot that can be installed from one that can only be demonstrated by the people who built it.

### 1.3 Functional Requirements

The system's required behaviour falls into seven areas.

**1.3.1 Line following.** The robot shall follow a dark tape line on a light floor using three downward-facing infrared reflectance sensors. It shall correct its heading in proportion to how far it has drifted from the line, continue a correction already in progress if the line is briefly lost, and search for the line rather than stopping when all sensors read dark.

**1.3.2 Junction detection.** The robot shall recognise a junction by all three sensors triggering simultaneously on a widened patch of tape. It shall debounce this to avoid counting one junction twice, reject prolonged all-sensor readings caused by wide curves, and continue driving a short distance after detection so that the wheels — which sit behind the sensors — reach the junction centre before any turn begins.

**1.3.3 Turn execution.** On reaching a junction that requires a turn, the robot shall stop responding to the line sensors, pivot using gyroscope feedback towards the taught angle, and stop the pivot as soon as the centre sensor reacquires the tape. Line following and turning shall never run simultaneously.

**1.3.4 Teaching and configuration.** A technician shall be able to drive the robot manually with the buttons, record each junction crossed as either new or already known, record the pivot angle performed at each junction, name destinations, and erase a site's stored graph to configure a new one. All of this shall be done through the robot's own terminal.

**1.3.5 Routing.** Given a start point and a named destination, the robot shall compute the shortest path in junction hops using breadth-first search over the taught graph, and reduce that path to a sequence of turns before movement begins. Routing shall not occur while the robot is driving.

**1.3.6 Delivery workflow.** An operator shall be able to select one or more destinations, start a run, and be alerted on arrival. The robot shall wait for explicit confirmation of receipt before continuing, so that an item is never left unattended. It shall be possible to interrupt a run and resume it.

**1.3.7 Obstacle handling.** The robot shall poll for obstacles ahead while driving, stop when one is detected within the configured distance, alert the operator audibly and on the display, and resume on command.

---

## 2 Project Results

### 2.1 Product Design

Ward Runner is a single-tier embedded system. All sensing, control, routing and storage run on one ATmega328P at 16 MHz, programmed against avr-libc without the Arduino framework.

#### 2.1.1 System architecture

```mermaid
graph TB
    subgraph Sensing
        IR[3x IR reflectance sensors<br/>D2 / D3 / D4]
        GY[MPU6050 gyroscope<br/>I2C]
        SON[HC-SR04 ultrasonic<br/>D6 trig / D8 echo]
        BTN[4 buttons via<br/>resistor ladder, A3]
    end

    subgraph Controller["ATmega328P — 16 MHz, bare-metal C"]
        LOOP[Main loop<br/>fixed 10 ms tick]
        PID[PID line-follow<br/>controller]
        JD[Junction detection<br/>and debounce]
        NAV[Counting navigation<br/>and turn execution]
        BFS[BFS route search<br/>and turn planner]
        UI[UI state machine]
        EE[(Internal EEPROM<br/>1 KB — junction graph)]
    end

    subgraph Actuation
        MOT[L298N driver<br/>2x DC motors]
        LCD[16x2 LCD<br/>I2C]
        BUZ[Buzzer]
        UART[UART 9600<br/>diagnostics]
    end

    IR --> LOOP
    GY --> LOOP
    SON --> LOOP
    BTN --> UI
    LOOP --> PID
    LOOP --> JD
    JD --> NAV
    NAV --> BFS
    BFS <--> EE
    UI <--> EE
    PID --> MOT
    NAV --> MOT
    UI --> LCD
    UI --> BUZ
    LOOP --> UART
```

*Figure 1 — System architecture. `[DIAGRAM: optionally redraw this as a labelled block diagram for the printed report]`*

The main loop runs on a fixed 10 ms tick. Each tick reads the three IR sensors, polls the buttons, services the buzzer, and then dispatches on the current state of the user-interface state machine. The tick period is held constant by waiting only for the time remaining in the period rather than by a flat delay, because the derivative term of the line-following controller computes a change in error per tick and is only meaningful if ticks are evenly spaced.

#### 2.1.2 Line-following control

With only three binary sensors there is no continuous measure of position error. The five meaningful on-track sensor patterns are instead mapped to a coarse error scale from −2 to +2:

| Left | Middle | Right | Error | Meaning                        |
|:----:|:------:|:-----:|:-----:| ------------------------------ |
| 0    | 1      | 0     | 0     | Centred                        |
| 1    | 1      | 0     | −1    | Drifted slightly right of tape |
| 0    | 1      | 1     | +1    | Drifted slightly left of tape  |
| 1    | 0      | 0     | −2    | Drifted hard right of tape     |
| 0    | 0      | 1     | +2    | Drifted hard left of tape      |

A full PID controller acts on this error. The proportional term (gain 18) supplies the main response. The derivative term (gain 6) reacts to how fast the error is changing, allowing a stronger correction on a fast drift without making the robot twitchy when centred. The integral term (gain 1) accumulates persistent error.

The integral term was added to solve a specific observed failure. On a long sweeping curve the proportional term settles at a steady offset and never quite pulls the robot back to centre, and the derivative term contributes nothing at all while the error is constant, so at higher speeds the robot would gradually leave the tape. Because the error signal has only five discrete values, an unbounded integrator would wind up badly and overshoot on exit from the curve, so it is clamped to ±20 and reset to zero whenever the error changes sign or the line is lost.

Two behaviours were also corrected during testing. When all three sensors read dark, the robot previously drove straight; it now continues whichever correction was already in progress, because snapping to "straight" immediately after reacquiring the line mid-turn drove it back off the tape. Separately, the reduced speeds used for steering and scanning were originally computed as a fraction of the base speed, which at real speeds placed them below the motors' stall threshold — the wheels would audibly strain without moving. They are now fixed offsets below the base speed, each clamped to a hard floor.

That floor is a hardware property of this chassis: the motors do not turn at all below a PWM duty of approximately 170, and the threshold rises as the battery discharges. Because of this, the speed setting exposed to the operator is ten discrete levels rather than a raw 0–255 value, so it is impossible to select a speed that silently does nothing.

#### 2.1.3 The junction graph

The building's layout is stored as a graph of junctions. Each junction has up to four *arms*, each arm being a physical leg of tape leading to another junction.

```c
typedef struct {
    uint8_t id;
    char    name[8];
    uint8_t numArms;
    int16_t turn[4][4];        // pivot angle, indexed [arm arrived on][arm departed on]
    uint8_t destJunction[4];   // which junction each arm leads to
    uint8_t destArm[4];        // which arm of that junction this connects to
} Junction;                    // 50 bytes
```

The turn angles are held in a two-dimensional array indexed by both the arm the robot arrived on and the arm it departs on. An earlier design stored a single angle per arm, indexed only by the arriving arm, and this was found on hardware to be wrong: at junction J1 approached from J0, continuing to J2 required a pivot of +82°, while continuing to J4 required −90°. Both legs wrote to the same slot, the later teaching pass overwrote the earlier one, and a delivery bound for J2 turned left towards J4 instead. The turn is a function of the entry and exit arms together, so it must be stored per pair. An angle of 0° is a legitimate taught value meaning "straight through", so a separate sentinel value of −32768 marks a pair that was never taught.

#### 2.1.4 Storage layout

The graph lives in the ATmega328P's internal 1 KB EEPROM, which persists across power cycles.

| Region            | Size             | Contents                                                                                   |
| ----------------- | ---------------- | ------------------------------------------------------------------------------------------ |
| Header            | 6 B              | Magic bytes `'W' 'R'`, format version, junction count, destination count, home junction ID |
| Junctions         | 8 × 50 B = 400 B | One `Junction` record per junction                                                         |
| Destination names | 4 × 10 B = 40 B  | Name, junction ID, arm index                                                               |
| Turn plans        | 4 × 41 B = 164 B | Precomputed route to each destination                                                      |
| Base speed        | 1 B              | Operator's saved speed setting                                                             |

A compile-time assertion fails the build if the total ever exceeds 1024 bytes. The design was originally built around an SD card, but the power and timing requirements of SD proved unreliable on this build's shared battery supply, so storage was moved to internal EEPROM and the capacities reduced to suit.

#### 2.1.5 Routing

Route computation is deliberately separated into two questions.

*Which junctions to visit* is answered by breadth-first search. The `destJunction` array inside each stored junction record is itself the adjacency list, so no separate graph structure is built in RAM; junction records are read from EEPROM one at a time as each node is expanded. Breadth-first search rather than Dijkstra's algorithm is used because the edges are unweighted by design. Each taught leg counts as one hop regardless of the length of tape, since minimising the number of turns — each a precision-dependent gyro pivot and a genuine point of failure — matters more than minimising distance travelled. A weighted algorithm would in any case need per-edge lengths that teach mode has no reliable way to measure, since a human drives it at inconsistent speed.

*Which way to turn at each junction* is answered separately, by reading the taught angle for the relevant entry/exit arm pair out of each junction along the path. The result is a turn plan: a list of turn angles indexed by hop number.

During an actual delivery the robot performs no search and never looks up a junction by identity. It counts junction crossings and indexes into the turn plan. Junctions that are dead ends or named destinations are marked as *anchors* in the plan, and reaching one allows the robot to correct its hop counter, recovering from a miscount earlier in the route.

#### 2.1.6 Turn execution

When a turn is required, the robot drives forward for a further 300 ms so the wheels reach the junction centre, then stops and pivots under gyroscope control. Rather than trusting the taught angle alone, the pivot polls the centre IR sensor and stops the moment the tape is reacquired. This was necessary because small errors in teaching and in gyro calibration leave the robot close to but not exactly on the new leg, and once off by a few degrees, dead reckoning has no way to correct itself. The sensors are ignored until at least one third of the commanded angle has been turned, so that the robot does not immediately stop on the tape it just arrived on. A 5-second timeout ends the pivot if the tape is never found.

#### 2.1.7 Hardware and pin allocation

Every input/output pin on the ATmega328P is allocated.

| Pin             | Function                                      |
| --------------- | --------------------------------------------- |
| D0 / D1         | UART transmit and receive (diagnostics)       |
| D2 / D3 / D4    | IR reflectance sensors — left, middle, right  |
| D5              | Motor B direction input IN4                   |
| D6              | Ultrasonic trigger                            |
| D7              | SD card chip select (unused in current build) |
| D8              | Ultrasonic echo                               |
| D9 / D10        | Motor PWM outputs (Timer1, OC1A/OC1B)         |
| D11 / D12 / D13 | SPI bus                                       |
| A0 / A1 / A2    | Motor direction inputs IN1–IN3                |
| A3              | Four buttons via resistor ladder              |
| A4 / A5         | I²C bus — LCD and MPU6050                     |

Two pin conflicts had to be resolved. The four buttons could not each have a pin, so they share a single analog input through a resistor ladder, each button producing a distinct voltage — the same technique used by common LCD keypad shields. That required freeing an analog pin, which was done by moving the motor driver's IN4 input to D5. An earlier revision placed the button ladder on "A6", which does not physically exist on the 28-pin DIP package used by the Arduino Uno; only ADC0–ADC5 are bonded out on that package.

The second conflict was over Timer1. The shared HC-SR04 driver uses Timer1 input capture for echo timing, but the motor driver uses Timer1 for PWM generation, and initialising the ultrasonic driver silently broke motor speed control. Rather than modify a driver shared with another project, a project-local ultrasonic module was written that busy-waits on the raw echo pin instead of using the timer.

`[PHOTO: the assembled robot, showing chassis, sensor mount and electronics]`

`[PHOTO: the soldered perforated board / wiring detail]`

`[PHOTO: the 3D-printed body designed in Onshape]`

### 2.2 Product Functionality and Screenshots

All functions below are operated from the robot's own 16×2 LCD and four buttons.

**2.2.1 Teaching a track.** The technician selects Teach Mode from the settings menu and drives the robot with the UP and DOWN buttons. When the robot crosses a junction, the display prompts for whether this is a new junction or one already taught, listing the known ones. After confirming, the technician pivots the robot by hand to face the next leg while the gyroscope measures the angle turned, presses OK, and drives on. The robot records the connection between the two junctions in both directions and stores the measured pivot angle against the entry and exit arms used. Junctions already having taught arms offer a further choice: create a new arm here, or simply pass through via an existing one, which is what allows the technician to drive back across known territory to reach an unexplored part of the track.

`[SCREENSHOT: LCD showing the junction pick prompt during teach mode]`

`[SCREENSHOT: LCD showing "Pivot now / OK when done" during angle measurement]`

`[SCREENSHOT: LCD showing a logged leg, e.g. "J0(a1)->J1 a0 / deg=82"]`

**2.2.2 Naming destinations.** Once the graph exists, the technician assigns names to junctions through a short menu. A destination cannot exist without a route, so routes are recomputed automatically the moment a destination is named.

`[SCREENSHOT: LCD showing the destination naming menu]`

**2.2.3 Computing routes.** The Compute Routes function runs breadth-first search from the home junction to every named destination and stores the resulting turn plans. Failures are reported specifically — an unreachable destination is distinguished from a graph whose edges were only taught in one direction.

`[SCREENSHOT: LCD showing route computation complete]`

**2.2.4 Making a delivery.** An operator selects a starting point, selects one or more destinations, and confirms. The robot computes the route for the first leg, drives, turns at each junction according to the plan, and stops on arrival. Because destinations are dead ends, a chained multi-destination run pivots roughly 180° at each destination before starting the next leg.

`[SCREENSHOT: LCD showing destination selection]`

`[SCREENSHOT: LCD showing "Delivering..." during a run]`

**2.2.5 Arrival and receipt confirmation.** On arrival the robot stops and sounds a steady 500 ms on/off tone until a member of staff presses OK. The robot does not move on until that confirmation is given, which is what prevents an item being left unclaimed.

`[SCREENSHOT: LCD showing the arrival confirmation prompt]`

**2.2.6 Obstacle handling.** The ultrasonic sensor is polled every 200 ms while driving. An obstacle within 15 cm stops the robot, which then displays an interrupted state and sounds a distinctly faster 150 ms on / 300 ms off alarm, so that "blocked" is audibly different from "arrived" without looking at the display. The run resumes on command.

`[SCREENSHOT: LCD showing the obstacle/interrupted state]`

**2.2.7 Diagnostics.** The robot continuously reports state over UART at 9600 baud — sensor transitions, junction detections, taught legs with their measured angles, computed routes, turn angles executed and gyro failures. This was the primary debugging tool throughout the project.

`[SCREENSHOT: UART terminal output showing a teach session or a delivery run]`

`[PHOTO: the demo track laid out in tape, showing Home, J0–J3 and the destination legs]`

### 2.3 Project Website and Repository

Repository: `[TODO: public repository URL — no git remote is currently configured for this project]`

Project website: `[TODO: project website URL, if one is required]`

---

## 3 Limitations and Next Steps

### 3.1 Limitations

**Capacity.** The build supports at most 8 junctions, 4 arms per junction and 4 named destinations, limited by the 1 KB internal EEPROM. This is enough for the demonstration track and for a small ward, but not for a whole hospital floor. The fix is known and does not require redesign: a 24LC256 external EEPROM on the I²C bus already carrying the LCD would raise the ceiling substantially.

**No spare input/output.** Every pin on the microcontroller is allocated. The four buttons already share one analog pin through a resistor ladder. Any additional sensor would require either freeing an existing pin or moving to a larger microcontroller.

**Battery-dependent motor behaviour.** The motors do not turn below a PWM duty of about 170, and this threshold rises as the battery discharges. Speeds are clamped above the floor, but the robot's low-speed behaviour still degrades as the battery drains, and there is no battery monitoring to warn of this.

**Coarse position sensing.** Three binary sensors give only five distinguishable positions relative to the tape. The PID controller works on that coarse signal, but it cannot resolve small errors and it cannot handle sharp corners — the track must be laid with wide-radius curves. More sensors, or analog rather than digital reads, would give a finer error signal.

**Navigation is dead reckoning over junction counts.** The robot counts junction crossings; it does not identify junctions while driving. A missed or doubled count puts it on the wrong part of the route. Marking dead ends and destinations as anchors lets it re-synchronise at those points, but a miscount between two anchors is not detected. An earlier design decoded a printed identifier at each junction, which would remove this weakness, but proved less reliable than counting on the tape quality available.

**Multi-arm turn data not exhaustively validated.** Storing turn angles per entry/exit arm pair fixed a confirmed wrong-turn fault at a fork. The corrected scheme has been tested, but not across every possible combination of arms at a junction with three or more branches. This is the first place to investigate if a delivery ever turns the wrong way.

**Gyroscope drift.** The gyro bias is measured once at start-up over 200 samples and used for the whole session. Over a long run the accumulated heading estimate drifts. Stopping the pivot on the line sensor rather than on angle alone limits the practical effect, but the underlying drift is uncorrected.

**Single job at a time.** The robot completes its current delivery before starting a queued one, and it has no way to be summoned from elsewhere in a building — the operator must be standing at the robot to give it a job.

**No networking.** There is no wireless capability, no fleet coordination and no remote monitoring in this build.

### 3.2 Next Steps

**Remote calling.** The clearest next step is allowing staff to summon the robot from where they are rather than walking to it. This would use a single central dispatch computer for the building holding the master graph and a job queue, with a low-cost WiFi coprocessor on the robot receiving jobs and reporting status. The ATmega328P would keep full real-time control of motors and sensors; the coprocessor would only handle messaging.

**More durable junction markers.** Tape wears under foot and trolley traffic. Replacing the widened tape patch at each junction with a small RFID tag would make junction detection largely immune to wear, and would also restore positive junction identification, removing the dead-reckoning weakness described above.

**Larger storage.** Adding the external EEPROM would lift the junction and destination limits enough to cover a realistic building rather than a demonstration track.

**Multiple robots.** With a dispatch server in place, extending the queue and routing logic to coordinate several robots on one track network is the natural extension, and is the point at which the system becomes useful to a large facility.

**Battery monitoring.** Given the measured dependence of motor behaviour on supply voltage, a voltage divider on a spare analog input — which would first require freeing a pin — would let the robot warn when its behaviour is about to degrade, and return to its charging point rather than stalling mid-route.

---

## References

*`[TODO: verify each entry below against the actual edition or datasheet revision your group consulted, and confirm formatting against the IEEE citation guide before submission. Entries marked with an asterisk need a specific source chosen and its full publication details filled in.]`*

[1] Microchip Technology Inc., *ATmega48A/PA/88A/PA/168A/PA/328/P Data Sheet*, Microchip Technology Inc., Chandler, AZ, USA, 2020.

[2] InvenSense Inc., *MPU-6000 and MPU-6050 Product Specification*, Rev. 3.4, InvenSense Inc., San Jose, CA, USA, 2013.

[3] InvenSense Inc., *MPU-6000 and MPU-6050 Register Map and Descriptions*, Rev. 4.2, InvenSense Inc., San Jose, CA, USA, 2013.

[4] STMicroelectronics, *L298 Dual Full-Bridge Driver Data Sheet*, STMicroelectronics, Geneva, Switzerland, 2000.

[5] ElecFreaks, *HC-SR04 Ultrasonic Ranging Module Data Sheet*. `[TODO: confirm publisher and year of the datasheet revision used]`

[6] K. Ogata, *Modern Control Engineering*, 5th ed. Upper Saddle River, NJ, USA: Prentice Hall, 2010.

[7] K. J. Åström and T. Hägglund, *PID Controllers: Theory, Design, and Tuning*, 2nd ed. Research Triangle Park, NC, USA: Instrument Society of America, 1995.

[8] T. H. Cormen, C. E. Leiserson, R. L. Rivest, and C. Stein, *Introduction to Algorithms*, 3rd ed. Cambridge, MA, USA: MIT Press, 2009.

[9] S. M. LaValle, *Planning Algorithms*. Cambridge, U.K.: Cambridge Univ. Press, 2006.

[10] R. Siegwart, I. R. Nourbakhsh, and D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed. Cambridge, MA, USA: MIT Press, 2011.

[11] `[TODO: * a survey or journal article on service and delivery robots in hospitals — choose one the group actually read and cite it in full]`

[12] `[TODO: * a source on pneumatic tube systems in hospital logistics, supporting the comparison made in Section 1.1]`

[13] Bbiri Applied ICT Centre, "Component pricing," Kampala, Uganda. [Online]. Available: https://bbiri-centre.com `[TODO: confirm the exact page consulted and add the access date]`

[14] IEEE, *IEEE Citation Reference*. [Online]. Available: http://www.ieee.org/documents/ieeecitationref.pdf

---

## 4 Appendix A – Project Work Plan

The project ran over four weeks in July 2026. Work proceeded in overlapping phases: mechanical assembly and firmware development ran in parallel through the first two weeks, while the body design and the navigation software were developed concurrently in the second half.

```mermaid
gantt
    title Ward Runner — Project Work Plan (July 2026)
    dateFormat YYYY-MM-DD
    axisFormat %d %b

    section Planning
    Project brief and research        :done, a1, 2026-07-02, 3d

    section Hardware
    Chassis assembly                  :done, b1, 2026-07-07, 1d
    IR sensor hardware                :done, b2, 2026-07-09, 1d
    Soldering to perforated board     :done, b3, 2026-07-10, 5d
    First sensor-mount enclosure      :done, b4, 2026-07-12, 3d

    section Body Design
    CAD design in Onshape             :done, c1, 2026-07-15, 2d
    3D printing of body               :done, c2, 2026-07-17, 1d

    section Firmware
    Motor control and turning         :done, d1, 2026-07-07, 2d
    Interim presentation              :milestone, d2, 2026-07-08, 0d
    Line sensing software             :done, d3, 2026-07-09, 3d
    Line-following control loop       :done, d4, 2026-07-12, 5d
    Combined firmware integration     :done, d5, 2026-07-17, 3d

    section Navigation
    Teach mode and EEPROM graph       :done, e1, 2026-07-20, 4d
    BFS routing and turn planning     :done, e2, 2026-07-23, 4d
    PID tuning on hardware            :done, e3, 2026-07-26, 3d
    Turn-matrix correction            :done, e4, 2026-07-28, 2d

    section Documentation
    Technical report and SRS          :active, f1, 2026-07-30, 2d
```

*Figure 2 — Project Gantt chart.*

`[DIAGRAM: if the Mermaid chart above does not render in your submission format, redraw it in Word or Excel using the table below, or export the rendered chart as an image and insert it here]`

**Work plan in table form (fallback):**

| #   | Activity                              | Start  | End    | Duration  |
| --- | ------------------------------------- | ------ | ------ | --------- |
| 1   | Project brief and background research | 2 Jul  | 4 Jul  | 3 days    |
| 2   | Chassis assembly                      | 7 Jul  | 7 Jul  | 1 day     |
| 3   | Motor control and turning firmware    | 7 Jul  | 8 Jul  | 2 days    |
| 4   | **Interim presentation**              | 8 Jul  | 8 Jul  | milestone |
| 5   | IR sensor hardware build              | 9 Jul  | 9 Jul  | 1 day     |
| 6   | Line sensing software                 | 9 Jul  | 11 Jul | 3 days    |
| 7   | Soldering onto perforated board       | 10 Jul | 14 Jul | 5 days    |
| 8   | First sensor-mount enclosure          | 12 Jul | 14 Jul | 3 days    |
| 9   | Line-following control loop           | 12 Jul | 16 Jul | 5 days    |
| 10  | CAD body design (Onshape)             | 15 Jul | 16 Jul | 2 days    |
| 11  | 3D printing of body                   | 17 Jul | 17 Jul | 1 day     |
| 12  | Combined firmware integration         | 17 Jul | 19 Jul | 3 days    |
| 13  | Teach mode and EEPROM graph storage   | 20 Jul | 23 Jul | 4 days    |
| 14  | BFS routing and turn planning         | 23 Jul | 26 Jul | 4 days    |
| 15  | PID tuning on hardware                | 26 Jul | 28 Jul | 3 days    |
| 16  | Turn-matrix correction and retest     | 28 Jul | 29 Jul | 2 days    |
| 17  | Technical report and SRS              | 30 Jul | 31 Jul | 2 days    |

---

## Appendix B – Contribution by Team Members

*`[TODO: replace each <Name> with the actual group member, and adjust the contribution text so it reflects what that person actually did. The task descriptions below are drawn from the real workstreams of the project and are provided as a starting point, not as an allocation.]`*

| No. | Team Member | Contribution                                                                                                                                                                                                                                                                                                                      |
| --- | ----------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1.  | `<Name>`    | Firmware architecture and control systems. Implemented the bare-metal main loop and fixed-tick scheduler, the PID line-following controller including the integral term and anti-windup clamping, and the motor speed-floor handling. Tuned control gains on hardware.                                                            |
| 2.  | `<Name>`    | Navigation and routing software. Implemented the junction graph data structure, EEPROM storage and serialisation, breadth-first route search, turn-plan generation, and the counting-based delivery navigation with anchor re-synchronisation.                                                                                    |
| 3.  | `<Name>`    | Teach mode and operator interface. Implemented the LCD/button user-interface state machine, the teach-mode workflow including junction picking and pass-through handling, gyro-based pivot angle measurement, destination naming and the delivery workflow with receipt confirmation.                                             |
| 4.  | `<Name>`    | Hardware design and assembly. Assembled the tracked chassis and drive train, wired and soldered the electronics onto the perforated prototype board, designed and resolved the pin allocation including the button resistor ladder, and designed the robot body in Onshape for 3D printing.                                       |
| 5.  | `<Name>`    | Integration, testing and documentation. Built and laid out the demonstration track, ran hardware test sessions using the UART diagnostic output, identified and reported control and routing faults, maintained the project brief and design documentation, and prepared this report and the software requirements specification. |
