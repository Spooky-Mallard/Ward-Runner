# Software Requirements Specification

# for

# Ward Runner — An Autonomous Line-Guided Delivery Rover

**Version 1.0**

**Prepared by**

Group Name: `[TODO: place your group number here]`

| Name           | Reg No #         | E-mail           |
| -------------- | ---------------- | ---------------- |
| `[TODO: Name]` | `[TODO: Reg No]` | `[TODO: e-mail]` |
| `[TODO: Name]` | `[TODO: Reg No]` | `[TODO: e-mail]` |
| `[TODO: Name]` | `[TODO: Reg No]` | `[TODO: e-mail]` |
| `[TODO: Name]` | `[TODO: Reg No]` | `[TODO: e-mail]` |
| `[TODO: Name]` | `[TODO: Reg No]` | `[TODO: e-mail]` |

**Mentor:** `[TODO: place your mentor's name here]`

**Course:** CSC 1304 Practical Skills Development

**Date:** `[TODO: place the date of submission here]`

---

## Contents

*`[TODO: In Word, delete this list and press F9 on the template's existing TOC field to regenerate page numbers automatically.]`*

- Revisions
- 1 Introduction
  - 1.1 Document Purpose
  - 1.2 Product Scope
  - 1.3 Intended Audience and Document Overview
  - 1.4 Definitions, Acronyms and Abbreviations
  - 1.5 Document Conventions
  - 1.6 References and Acknowledgments
- 2 Overall Description
  - 2.1 Product Perspective
  - 2.2 Product Functionality
  - 2.3 Users and Characteristics
  - 2.4 Operating Environment
  - 2.5 Design and Implementation Constraints
  - 2.6 User Documentation
  - 2.7 Assumptions and Dependencies
- 3 Specific Requirements
  - 3.1 External Interface Requirements
  - 3.2 Functional Requirements
  - 3.3 Behaviour Requirements
- 4 Other Non-functional Requirements
  - 4.1 Performance Requirements
  - 4.2 Safety and Security Requirements
  - 4.3 Software Quality Attributes
- 5 Other Requirements
- Appendix B – Group Log

---

## Revisions

| Version | Primary Author(s)                                            | Description of Version                                                                                                                                                                                                                                                                                                                                   | Date Completed |
| ------- | ------------------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------- |
| 1.0     | `[TODO: names of the group members who wrote this document]` | Initial release. Documents the requirements of the Ward Runner delivery rover as designed, built and tested during the July 2026 recess term. Covers the single-tier ATmega328P build with taught junction graph, breadth-first routing and onboard operator terminal. Networking and multi-robot dispatch are explicitly out of scope for this version. | `[TODO: date]` |

---

## 1 Introduction

Ward Runner is an autonomous delivery robot that carries small items between fixed points inside a building by following a track of tape laid on the floor. It is built on a single ATmega328P microcontroller programmed bare-metal in C, and needs no companion computer, no network connection and no map of the building.

This section states the purpose and scope of this document, identifies who it is written for, defines the terms used throughout, and describes the conventions the document follows.

### 1.1 Document Purpose

This Software Requirements Specification describes the requirements of the Ward Runner delivery rover firmware, release 1.0. It covers the complete software of the robot: line following, junction detection, turn execution, the teach-mode configuration workflow, graph storage, route computation, the delivery workflow, obstacle handling and the operator terminal.

The document specifies the entire system rather than a subsystem, because Ward Runner is a single-tier product in which all software runs on one microcontroller. Where the roadmap anticipates later phases — a central dispatch server, wireless job delivery, multi-robot coordination — those are named as future work and are not specified here. The requirements below describe what release 1.0 does, and are written so that each can be checked against the delivered robot.

### 1.2 Product Scope

Ward Runner carries physical items — medication, samples, documents, small equipment — between fixed points in a hospital ward, office or similar institutional building. It travels along ordinary tape laid on the floor and turns at junctions in that tape according to a route computed before it starts moving.

The benefit is the recovery of staff time. The trips the robot replaces are short, repetitive and predictable, and in a hospital they are typically made by a nurse or laboratory technician whose time is more valuable elsewhere. Existing automated alternatives do not fit institutions of this size: pneumatic tube systems require tubing built into the building's walls and are priced for large hospitals, while industrial automated guided vehicles cost far more than a small clinic can justify. Ward Runner occupies the gap — automated and repeatable, but installed with tape rather than construction work.

Two properties define the product. First, the robot holds no map and performs no mapping; its model of the building is a small graph of junctions, which is enough to route between destinations and small enough to store in a kilobyte. Second, that graph is taught rather than programmed: a technician drives the robot around a new track once and the robot records what it experiences. Installing Ward Runner in a new building therefore requires no firmware changes and no involvement from the developers.

### 1.3 Intended Audience and Document Overview

This document is written for four groups of readers.

The **course facilitator and mentor** assessing the project will find the complete requirements set, with Sections 2 and 3 giving the fullest picture of what was specified and built. The **client or prospective user** — the facility that would deploy the robot — should read Sections 1.2, 2.2, 2.3 and 2.4 to understand what the robot does and what it needs to operate. **Developers maintaining or extending the firmware** should read Section 3 in full, along with the constraints in Section 2.5, since those constraints explain many decisions that would otherwise look arbitrary. **Testers** should work primarily from Sections 3.2, 4.1 and 4.2, which state the requirements in verifiable terms.

A reader new to the project is advised to read Section 1.2 for scope, then Section 2 in full for context, before entering the detailed requirements in Section 3. Sections 4 and 5 cover non-functional requirements and may be read independently.

### 1.4 Definitions, Acronyms and Abbreviations

| Term             | Definition                                                                                                                                                  |
| ---------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **ADC**          | Analog-to-Digital Converter. Used here to read four buttons from one pin via a resistor ladder.                                                             |
| **AGV**          | Automated Guided Vehicle. The established industrial category to which Ward Runner belongs.                                                                 |
| **Anchor**       | A junction on a route whose identity is independently knowable — a dead end or a named destination. Reaching one lets the robot correct its junction count. |
| **Arm**          | One physical leg of tape leaving a junction. A junction has up to four arms.                                                                                |
| **avr-libc**     | The standard C library for AVR microcontrollers, used in place of the Arduino framework.                                                                    |
| **AVR**          | The Atmel/Microchip 8-bit microcontroller architecture used by the ATmega328P.                                                                              |
| **BFS**          | Breadth-First Search. The graph search used to find the route with the fewest junction hops.                                                                |
| **Debounce**     | Requiring a signal to persist for several consecutive readings before accepting it, to reject noise.                                                        |
| **EEPROM**       | Electrically Erasable Programmable Read-Only Memory. Non-volatile storage holding the junction graph.                                                       |
| **Flash**        | Non-volatile program memory holding the firmware. 32 KB on the ATmega328P.                                                                                  |
| **Home**         | The junction the robot starts from, fixed as the first junction ever taught (identifier 0).                                                                 |
| **Hop**          | One junction-to-junction leg of a route. Routes are measured in hops, not distance.                                                                         |
| **I²C**          | Inter-Integrated Circuit. The two-wire bus carrying the LCD and the gyroscope.                                                                              |
| **IR**           | Infrared. The reflectance sensors that detect the tape are infrared emitter/detector pairs.                                                                 |
| **ISR**          | Interrupt Service Routine.                                                                                                                                  |
| **Junction**     | A point where tape branches, marked by a widened patch that triggers all three sensors.                                                                     |
| **LCD**          | Liquid Crystal Display. The robot's 16-character, 2-line operator display.                                                                                  |
| **Leg**          | A single taught drive between two adjacent junctions.                                                                                                       |
| **MCU**          | Microcontroller Unit. Here, the ATmega328P.                                                                                                                 |
| **MPU6050**      | The gyroscope and accelerometer module used to measure turn angles.                                                                                         |
| **PID**          | Proportional–Integral–Derivative. The control algorithm used for line following.                                                                            |
| **PWM**          | Pulse-Width Modulation. Used to control motor speed; expressed as a duty value from 0 to 255.                                                               |
| **SLAM**         | Simultaneous Localisation and Mapping. Explicitly *not* used by this product.                                                                               |
| **SRAM**         | Static Random-Access Memory. Working memory, 2 KB on the ATmega328P.                                                                                        |
| **Teach mode**   | The configuration workflow in which a technician drives the robot around a new track to build the junction graph.                                           |
| **Turn plan**    | The precomputed list of turn angles for a route, indexed by hop number.                                                                                     |
| **UART / USART** | Universal (Synchronous/) Asynchronous Receiver-Transmitter. Serial port used for diagnostics.                                                               |
| **Watchdog**     | A hardware timer that resets the microcontroller if the software stops responding.                                                                          |

### 1.5 Document Conventions

This document follows the IEEE formatting requirements as adapted for CSC 1304.

**Formatting conventions.** Body text is Arial 11 point, single spaced, with 1 inch margins. Section and subsection headings follow the numbering of the course template. Italics are used for editorial comments and for emphasis. Source code identifiers, register names, pin names and literal values appear in a monospaced font.

**Naming conventions for requirements.** Every requirement carries a unique identifier so that it can be referenced and tested:

- `FR-n.m` — Functional requirement, where `n` is the functional area and `m` the requirement within it.
- `PR-n` — Performance requirement.
- `SR-n` — Safety or security requirement.
- `QA-n` — Software quality attribute requirement.
- `CN-n` — Design or implementation constraint.

**Requirement wording.** "Shall" denotes a mandatory requirement. "Should" denotes a recommendation whose omission is acceptable. "May" denotes an optional capability. Numeric values given without qualification are the values implemented and verified in release 1.0.

### 1.6 References and Acknowledgments

*`[TODO: verify each entry against the edition or datasheet revision your group actually consulted. Entries marked with an asterisk require a specific source to be chosen and its details completed.]`*

[1] Microchip Technology Inc., *ATmega48A/PA/88A/PA/168A/PA/328/P Data Sheet*, Microchip Technology Inc., Chandler, AZ, USA, 2020.

[2] InvenSense Inc., *MPU-6000 and MPU-6050 Product Specification*, Rev. 3.4, InvenSense Inc., San Jose, CA, USA, 2013.

[3] InvenSense Inc., *MPU-6000 and MPU-6050 Register Map and Descriptions*, Rev. 4.2, InvenSense Inc., San Jose, CA, USA, 2013.

[4] STMicroelectronics, *L298 Dual Full-Bridge Driver Data Sheet*, STMicroelectronics, Geneva, Switzerland, 2000.

[5] ElecFreaks, *HC-SR04 Ultrasonic Ranging Module Data Sheet*. `[TODO: confirm publisher and year of the revision used]`

[6] K. Ogata, *Modern Control Engineering*, 5th ed. Upper Saddle River, NJ, USA: Prentice Hall, 2010.

[7] K. J. Åström and T. Hägglund, *PID Controllers: Theory, Design, and Tuning*, 2nd ed. Research Triangle Park, NC, USA: Instrument Society of America, 1995.

[8] T. H. Cormen, C. E. Leiserson, R. L. Rivest, and C. Stein, *Introduction to Algorithms*, 3rd ed. Cambridge, MA, USA: MIT Press, 2009.

[9] S. M. LaValle, *Planning Algorithms*. Cambridge, U.K.: Cambridge Univ. Press, 2006.

[10] R. Siegwart, I. R. Nourbakhsh, and D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed. Cambridge, MA, USA: MIT Press, 2011.

[11] `[TODO: * a survey or journal article on service and delivery robots in hospitals]`

[12] `[TODO: * a source on pneumatic tube systems in hospital logistics]`

[13] Bbiri Applied ICT Centre, "Component pricing," Kampala, Uganda. [Online]. Available: https://bbiri-centre.com `[TODO: add access date]`

[14] IEEE, *IEEE Citation Reference*. [Online]. Available: http://www.ieee.org/documents/ieeecitationref.pdf

**Acknowledgments.** The infrared line sensing, gyroscope turn control and ultrasonic ranging driver modules were carried over from the group's earlier mapping-rover project and adapted for this build. `[TODO: add any acknowledgment of your mentor, the department, or others who assisted]`

---

## 2 Overall Description

### 2.1 Product Perspective

Ward Runner is a new, self-contained product rather than a replacement for or a component of an existing system. It was developed from scratch during the recess term, although several low-level driver modules were reused from the group's earlier mapping-rover project.

The product is deliberately single-tier. An earlier project by the same group required a Raspberry Pi alongside the microcontroller because building and serving a live occupancy map is genuinely heavy computation. Ward Runner has no such requirement: its model of the building is a fixed graph of a few junctions, installed ahead of time, and searching a graph that size is well within the capability of an 8-bit microcontroller. There is therefore no companion computer, no operating system and no network stack in this product.

The robot interacts with four things in its environment: the **tape track** on the floor, which is the only infrastructure the building must provide; the **operator**, who gives it jobs and confirms deliveries through its own display and buttons; the **technician**, who teaches it a new track; and **obstacles**, which it detects and stops for.

```mermaid
graph LR
    TECH[Facilities<br/>Technician]
    OP[Delivery Staff<br/>Operator]
    ROBOT[Ward Runner<br/>Rover]
    TAPE[Tape Track<br/>with junctions]
    OBS[Obstacles<br/>people, trolleys]
    ITEM[Item carried]

    TECH -->|installs tape| TAPE
    TECH -->|teaches graph<br/>via buttons| ROBOT
    OP -->|selects destination| ROBOT
    OP -->|confirms receipt| ROBOT
    ROBOT -->|follows| TAPE
    ROBOT -->|detects and stops for| OBS
    ROBOT -->|carries| ITEM
    ROBOT -->|status, alerts| OP
```

*Figure 1 — Product context diagram.*

Internally the software is organised in three layers. A **hardware abstraction layer** of driver modules covers the motors, infrared sensors, gyroscope, ultrasonic sensor, display, buzzer, serial port, timer and watchdog. Above that sit the **application modules**: the junction graph and route search, EEPROM storage, the ultrasonic polling module and the user-interface state machine. The **main loop** ties these together on a fixed timing tick.

`[DIAGRAM: optionally redraw Figure 1 as a labelled context diagram for the printed document]`

### 2.2 Product Functionality

The major functions of the system are:

- **Follow a tape line.** Track a dark line on a light floor using three infrared reflectance sensors and a PID control loop, correcting in proportion to measured drift.
- **Detect junctions.** Recognise a widened patch of tape where all three sensors trigger together, debounced against noise and against the false triggers produced by wide curves.
- **Execute turns.** Pivot at a junction under gyroscope control to a taught angle, stopping as soon as the centre sensor reacquires the tape.
- **Teach a track.** Build a junction graph by being manually driven around a new track once, recording junctions, their connections, and the pivot angle performed at each.
- **Store the graph.** Persist junctions, connections, turn angles, destination names and settings in internal EEPROM across power cycles.
- **Compute routes.** Find the fewest-hop path between two junctions by breadth-first search and reduce it to a sequence of turns before driving begins.
- **Deliver items.** Accept one or more destinations from an operator, drive the computed route, and alert on arrival.
- **Confirm receipt.** Hold position and continue alerting until a member of staff confirms the item has been taken.
- **Detect obstacles.** Poll ahead while driving, stop when something is too close, alert distinctly, and resume on command.
- **Report diagnostics.** Emit a continuous account of sensor state, junction events, taught legs, computed routes and faults over the serial port.

The data flow between these functions is shown below.

```mermaid
graph TD
    A[IR sensors] --> B[Line-follow<br/>PID controller]
    A --> C[Junction<br/>detection]
    B --> D[Motor outputs]
    C --> E{In delivery<br/>run?}
    E -->|yes| F[Counting<br/>navigation]
    E -->|no, teaching| G[Teach-mode<br/>recorder]
    F --> H[Turn plan lookup]
    H --> I[Gyro turn with<br/>line reacquisition]
    I --> D
    G --> J[(EEPROM<br/>junction graph)]
    K[Operator input<br/>buttons] --> L[UI state machine]
    L --> M[BFS route search]
    M --> J
    M --> H
    L --> N[LCD and buzzer]
    O[Ultrasonic sensor] --> P[Obstacle check]
    P --> L
```

*Figure 2 — Data flow between major functions.*

### 2.3 Users and Characteristics

**Delivery staff (primary user).** Nurses, laboratory technicians, clerks and similar staff who send and receive items. They use the robot many times a day but use only a small part of its functionality: selecting a destination, starting a run, and confirming receipt. They should require no training beyond a short demonstration, cannot be assumed to have any technical background, and will often be interacting with the robot while occupied with something else. This is the most important user group to satisfy: if the delivery and confirmation flow is not obvious, the product fails regardless of how well it navigates.

**Facilities technician (installer).** The person who installs the robot in a new building. They lay the tape, drive the robot through teach mode, name the destinations and set the driving speed. They use the system rarely — once per site, plus occasional re-teaching when a track changes — but use its most complex functionality. They can be assumed to be technically competent and willing to follow a written procedure, but cannot be assumed to know anything about the firmware's internals. Making this role possible for someone outside the development group is what makes the product installable rather than merely demonstrable.

**Developer or maintainer.** A person modifying or extending the firmware. They require the serial diagnostic output, the test sketches and this document. They are assumed to be competent in embedded C and to have the toolchain and a programmer available. This group is the least important to satisfy in terms of interface design, but the constraints in Section 2.5 exist largely for their benefit.

### 2.4 Operating Environment

**Hardware platform.** The software runs on an ATmega328P 8-bit microcontroller clocked at 16 MHz, in the 28-pin DIP package used by the Arduino Uno. Available resources are 32 KB of flash program memory, 2 KB of SRAM and 1 KB of internal EEPROM. Release 1.0 occupies 16,846 bytes of flash. The robot is carried on a tracked chassis driven by two DC motors through an L298N dual H-bridge, powered from rechargeable 18650 lithium-ion cells through a battery shield.

**Peripherals.** Three infrared reflectance sensors face downwards at the floor; an MPU6050 gyroscope and a 16×2 character LCD share an I²C bus; an HC-SR04 ultrasonic sensor faces forward; a buzzer and four buttons complete the interface.

**Software platform.** There is no operating system. The firmware is a single-threaded bare-metal C program compiled with avr-gcc against avr-libc, running directly on the hardware with no scheduler, no dynamic memory allocation and no framework layer. It coexists with no other software.

**Physical environment.** The robot requires an indoor, level, hard floor of a light colour, with a track of dark tape laid on it. Junctions must be marked by a widened patch of tape, and curves must be of a wide radius rather than sharp corners. Lighting should be reasonably consistent, since the infrared sensors are calibrated against the floor's reflectance. The environment is assumed to be shared with people and trolleys, which the obstacle detection exists to handle.

**Minimum platform requirements.** An ATmega328P or compatible AVR microcontroller with at least 20 KB free flash, 1 KB SRAM and 1 KB EEPROM; two PWM-capable output pins on a single timer for motor control; an I²C bus; one ADC input; and a serial port for diagnostics.

### 2.5 Design and Implementation Constraints

**CN-1 — Storage capacity.** The junction graph must fit in the 1 KB internal EEPROM. This limits the system to 8 junctions, 4 arms per junction and 4 named destinations. A compile-time assertion fails the build if the layout exceeds 1024 bytes. The design was originally built around an SD card, but SD's power and timing requirements could not be guaranteed on this build's shared, unregulated supply, so storage was moved to internal EEPROM and capacities reduced accordingly.

**CN-2 — No spare input/output pins.** Every digital and analog pin on the microcontroller is allocated. The four buttons cannot each have a pin and instead share a single ADC input through a resistor ladder. Freeing that pin required moving the motor driver's IN4 signal to a digital pin. Any new peripheral requires freeing an existing pin or changing microcontroller. Note also that only ADC0–ADC5 are physically bonded out on the 28-pin DIP package; higher ADC channel numbers exist only on surface-mount packages.

**CN-3 — Timer contention.** Motor PWM generation and the shared ultrasonic driver both require Timer1, and initialising the latter silently disables motor speed control. Since the ultrasonic driver is shared with another project and could not be modified, a project-local ultrasonic module was written that busy-waits on the raw echo pin instead of using timer input capture.

**CN-4 — Motor stall threshold.** The motors do not rotate below a PWM duty of approximately 170, and this threshold rises as the battery discharges. Every computed speed must be clamped above this floor. Steering and scanning speeds must be fixed offsets below the base speed rather than fractions of it, because fractional values fall below the floor at realistic speeds. The operator-facing speed control must expose discrete levels rather than a raw 0–255 value so that an inoperable speed cannot be selected.

**CN-5 — Coarse sensor resolution.** Three binary infrared sensors yield only five distinguishable positions relative to the tape. The control algorithm must work from this coarse, discrete error signal, which in turn constrains the integral term to a tightly bounded accumulator and requires the physical track to use wide-radius curves rather than sharp corners.

**CN-6 — No operating system or scheduler.** All software runs in one loop with no threads, no preemption and no dynamic memory allocation. Every operation must either complete quickly or explicitly service the watchdog, and long-running work such as route computation must occur while stationary.

**CN-7 — SRAM budget.** With 2 KB of SRAM, large buffers cannot be placed on the stack. The junction table is never held resident in memory; records are read from EEPROM one at a time. Search scratch arrays are statically allocated rather than stack-local to avoid transient stack growth during route computation.

**CN-8 — EEPROM write endurance.** Internal EEPROM tolerates a finite number of write cycles per byte. Writes must therefore be confined to configuration events — teaching, naming, route computation, settings changes — and must never occur inside the control loop.

**CN-9 — Real-time control timing.** The main loop must maintain a fixed tick period, because the derivative term of the controller measures change in error per tick. The period must be held by waiting only for the remaining time in the tick, not by a fixed delay after variable-length work.

**CN-10 — Bare-metal implementation required.** The course requires programming the microcontroller directly against avr-libc without the Arduino framework, which constrains all peripheral access to direct register manipulation.

### 2.6 User Documentation

Three documents will be delivered with the software.

An **operator quick-reference** of one page, intended to be laminated and kept with the robot, covering how to select a destination, start a delivery, confirm receipt, and what the two different alarm tones mean. It is aimed at staff who will receive no formal training.

An **installation and teaching guide** for the facilities technician, covering how to lay tape and mark junctions, the required order of operations for teach mode, how to handle a junction that has already been taught, how to name destinations, how to compute routes, and how to erase a site and start again. A working draft of this guide exists in the project repository as `teach_mode_usage.md` and forms the basis of the delivered version.

A **maintenance and troubleshooting note** for developers, describing the serial diagnostic output, what correct output looks like during teaching and delivery, the standalone test programs available for each subsystem, and the known fault signatures — for example, what a failed gyroscope initialisation looks like against a genuinely disconnected sensor.

All three will be delivered as PDF documents. No online help or tutorial system is provided, as the robot has no network connection and a two-line display.

### 2.7 Assumptions and Dependencies

- The floor is level, hard and light-coloured, and the tape used is dark enough to give reliable infrared contrast against it.
- The track is laid with wide-radius curves. Sharp corners are assumed not to occur, as the control loop cannot recover from them.
- Junctions are marked by a widened patch of tape sufficient to trigger all three sensors simultaneously.
- The track is installed correctly and completely before teach mode is run, and is not altered afterwards without re-teaching the affected section.
- Every destination is a dead end, so that the robot arrives facing into it and pivots to depart.
- The technician drives each leg of the track in both directions during teaching, so that edges exist in both directions in the graph. A route cannot be found across an edge taught in only one direction.
- Ambient lighting is reasonably stable, since sensor thresholds are calibrated once against the installation environment.
- The battery is adequately charged. Motor behaviour degrades as voltage falls, and the system has no battery monitoring to warn of this.
- Staff will confirm receipt when they take an item. The robot cannot detect that an item has been removed and relies on this confirmation.
- The MPU6050 gyroscope is present and functional at start-up. Bias is calibrated once during initialisation and assumed stable for the session.
- The robot operates alone on its track. There is no coordination between multiple robots in this release.
- Component availability and pricing are as quoted by the local supplier used for the project's costing.

---

## 3 Specific Requirements

### 3.1 External Interface Requirements

#### 3.1.1 User Interfaces

The entire operator interface consists of a 16-character by 2-line character LCD and four buttons: UP, DOWN, OK and CANCEL. There is no other input or output for the user.

The interface is a state machine. Broadly, states fall into five groups: a start-up greeting; the delivery flow (choosing a start point, choosing destinations, confirming, running, arriving, confirming receipt); the interrupted flow (obstacle or cancellation, with the option to resume or add another destination); the settings menu (teach mode, naming destinations, deleting destinations, computing routes, configuring a new site, setting speed, system information); and the teach-mode flow (manual driving, junction picking, pass-through selection, pivot measurement, leg confirmation).

Conventions applied consistently across all screens:

- UP and DOWN move a cursor through a list or adjust a value; the current item is marked with a `>` character.
- OK confirms the current selection or advances to the next step.
- CANCEL returns to the previous screen, and during a delivery run stops the robot and enters the interrupted state.
- Line 1 states what the screen is; line 2 states either the current selection or which buttons are available.
- Errors are shown as a two-line message naming the problem and the action available, for example a failure to find a route between two junctions.
- Because the display is only 16 characters wide, names are abbreviated and junction identifiers are shown in a compact form giving both the junction and the arm involved.

`[SCREENSHOT: start menu]`
`[SCREENSHOT: destination selection screen]`
`[SCREENSHOT: running / delivering screen]`
`[SCREENSHOT: arrival confirmation screen]`
`[SCREENSHOT: obstacle interrupted screen]`
`[SCREENSHOT: settings menu]`
`[SCREENSHOT: teach mode driving screen]`
`[SCREENSHOT: teach mode junction pick screen]`
`[SCREENSHOT: teach mode pivot measurement screen]`

`[DIAGRAM: a menu tree showing the five screen groups and the transitions between them would strengthen this section]`

#### 3.1.2 Hardware Interfaces

| Peripheral                  | Connection                                         | Interface characteristics                                                                                                                                                                                                                    |
| --------------------------- | -------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| IR reflectance sensors (×3) | Digital inputs, three pins                         | Active-low digital reads. Each sensor returns one bit: tape detected or not. Thresholds are set on the sensor modules themselves.                                                                                                            |
| DC motors (×2) via L298N    | 2 PWM outputs, 4 direction outputs                 | Speed by PWM duty 0–255 on a shared timer; direction by two digital lines per motor. Effective range begins at approximately 170.                                                                                                            |
| MPU6050 gyroscope           | I²C, 100 kHz                                       | Register-level reads of the Z-axis angular rate. Requires a wake-from-sleep write at start-up, which is retried up to 20 times at 100 ms intervals because the write can fail if power has not settled. Bias is calibrated over 200 samples. |
| HC-SR04 ultrasonic sensor   | 1 digital output (trigger), 1 digital input (echo) | A 10 µs trigger pulse; echo pulse width proportional to distance. Measured by busy-wait polling rather than timer capture, to avoid conflicting with motor PWM.                                                                              |
| 16×2 LCD                    | I²C, 100 kHz, via backpack                         | Character-mode writes through a serial expander on the shared I²C bus.                                                                                                                                                                       |
| Buttons (×4)                | 1 ADC input                                        | A resistor ladder produces a distinct voltage per button. The software compares the converted value against threshold bands to identify which button is pressed, and treats an idle reading near full scale as no press.                     |
| Buzzer                      | 1 digital output                                   | On/off control. Cadence is generated in software so that the main loop is never blocked.                                                                                                                                                     |
| Serial port                 | UART, 9600 baud 8N1                                | Diagnostic output.                                                                                                                                                                                                                           |

#### 3.1.3 Software Interfaces

The firmware runs directly on the microcontroller with **no operating system**, no kernel, no scheduler and no filesystem. Its only external software dependency is **avr-libc**, the standard C library for AVR devices, which supplies the delay routines, EEPROM read and write primitives, program-space string handling and integer conversion functions used throughout.

The build toolchain is **avr-gcc** targeting `atmega328p`, with **avrdude** used to program the device over a serial bootloader. Neither is required at run time.

Internally the firmware is organised against a hardware abstraction layer of header-only driver modules — motors, infrared sensors, gyroscope, I²C, display, buzzer, serial, millisecond timer, gyroscope turn control and watchdog — which are shared with the group's other robotics project. Application code depends only on those interfaces and not on register details, which is what allows the same drivers to serve two different robots.

There is no interface to any database, network service, or other application.

#### 3.1.4 Communications Interfaces

The robot has **no wireless capability and no network connection** in release 1.0. It communicates over two buses, both local to the robot.

The **serial port** operates at 9600 baud, 8 data bits, no parity, one stop bit, and carries human-readable diagnostic output in one direction only. It reports sensor transitions, junction detections, taught legs with measured angles, route computations, executed turn angles and fault conditions. It is used during installation and debugging and is not required for normal operation.

The **I²C bus** operates at 100 kHz and carries two devices, the display and the gyroscope, each at its own address. Bus arbitration is handled by the hardware peripheral.

No data leaves the robot, so no encryption, authentication or transport security is required. Should the roadmap's wireless dispatch phase be implemented, message authentication between robot and dispatch server would need to be specified at that point; it is out of scope here.

### 3.2 Functional Requirements

#### 3.2.1 Line following

**FR-1.1** The system shall read three infrared reflectance sensors on every control tick and classify the reading into one of five on-track positions, an all-sensors-active reading, or an all-sensors-dark reading.

**FR-1.2** The system shall compute a position error from the on-track reading on a scale from −2 to +2, where negative values indicate drift to the right of the tape and positive values drift to the left.

**FR-1.3** The system shall apply a proportional, integral and derivative correction to the error and drive the two motors differentially, with one motor's speed increased and the other's decreased by the correction.

**FR-1.4** The system shall clamp both motor outputs to the motor stall floor as a lower bound and to full scale as an upper bound.

**FR-1.5** The system shall reset the integral accumulator whenever the error changes sign or reaches zero, and shall clamp the accumulator to a fixed bound in both directions.

**FR-1.6** On an all-sensors-dark reading, the system shall continue whichever steering correction was last committed to, and shall drive straight only if the robot was last centred.

**FR-1.7** On an all-sensors-active reading outside a junction context, the system shall sweep towards the side on which the tape was last seen in order to reacquire it.

**FR-1.8** The system shall reset the derivative and integral history whenever control passes between line following and any other mode.

#### 3.2.2 Junction detection

**FR-2.1** The system shall register a junction when all three sensors read active for a fixed number of consecutive control ticks.

**FR-2.2** The system shall register at most one junction event per continuous all-sensors-active period.

**FR-2.3** The system shall discard an all-sensors-active period that persists beyond a maximum number of ticks, treating it as the artefact of a wide curve rather than a junction.

**FR-2.4** The system shall reset the junction detection state when a run is resumed after an interruption, so that a robot stopped on a junction does not immediately re-trigger.

**FR-2.5** On registering a junction during a delivery, the system shall continue driving forward for a fixed period before stopping, so that the wheels reach the junction centre.

#### 3.2.3 Turn execution

**FR-3.1** The system shall disable line following for the entire duration of a turn.

**FR-3.2** The system shall pivot by rotating the motors in opposite directions and integrating the gyroscope's angular rate, corrected by the calibrated bias, to track the angle turned.

**FR-3.3** The system shall poll the centre infrared sensor during a pivot and stop the pivot immediately when tape is detected, provided at least one third of the commanded angle has already been turned.

**FR-3.4** The system shall abandon a pivot and stop the motors if the commanded angle has not been reached within a fixed timeout, and shall report this on the serial port.

**FR-3.5** On completing a turn, the system shall return to line following without commanding a direction, allowing the next control tick to steer from the actual sensor reading.

#### 3.2.4 Teaching and configuration

**FR-4.1** The system shall provide a manual driving mode in which UP drives forward, DOWN drives in reverse, and releasing both stops the motors.

**FR-4.2** On detecting a junction during teaching, the system shall prompt the technician to identify it as either a new junction or one already taught, listing existing junctions for selection.

**FR-4.3** The system shall assign identifiers to new junctions automatically in sequence, and shall permanently designate the first junction taught as the home position.

**FR-4.4** Where a selected junction already has taught arms, the system shall additionally offer the option of passing through it via an existing arm, writing nothing to that junction's record.

**FR-4.5** The system shall provide a pivot measurement step in which the gyroscope accumulates the angle through which the robot is turned by hand, terminated by the operator.

**FR-4.6** The system shall record each taught leg in both directions, so that each of the two junctions holds an arm referring to the other and to the corresponding arm index.

**FR-4.7** The system shall store the measured pivot angle against the junction at which the pivot occurred, indexed by both the arm arrived on and the arm departed on.

**FR-4.8** The system shall reuse an existing arm that already points at the junction concerned rather than creating a duplicate, so that re-teaching an already-known leg is idempotent.

**FR-4.9** The system shall record no pivot angle where the robot was placed at a junction rather than driven into it, since no through-turn occurred.

**FR-4.10** The system shall refuse to add an arm to a junction that already has the maximum number, and shall report this to the operator.

**FR-4.11** The system shall allow the operator to assign a name to a junction, making it a delivery destination.

**FR-4.12** The system shall allow the operator to delete a destination and shall compact the remaining destinations so that no gap is left.

**FR-4.13** The system shall allow the operator to erase all stored site data and reinitialise storage, subject to explicit confirmation.

**FR-4.14** The system shall allow the operator to set the driving speed as one of ten discrete levels and shall persist that choice.

#### 3.2.5 Routing

**FR-5.1** The system shall find the path with the fewest junction hops between two junctions using breadth-first search over the stored graph.

**FR-5.2** The system shall treat each junction's arm destinations as the adjacency list directly, reading junction records from storage one at a time rather than building a graph in memory.

**FR-5.3** The system shall reduce a found path to a turn plan giving, for each hop, the exit arm, the turn angle and whether that junction is an anchor.

**FR-5.4** The system shall determine each hop's turn angle from the taught value for the combination of arriving arm and departing arm at that junction, and shall use a turn of zero where no value was taught.

**FR-5.5** The system shall mark as anchors those junctions that are dead ends or the final destination.

**FR-5.6** The system shall compute a route immediately before each leg begins, rather than relying only on precomputed routes, so that a run may start from any taught point.

**FR-5.7** The system shall report a failure to find a route and shall not begin driving, distinguishing a disconnected graph from a storage read failure.

**FR-5.8** The system shall recompute stored routes automatically whenever a new destination is named.

#### 3.2.6 Delivery workflow

**FR-6.1** The system shall allow the operator to choose the starting point of a run, defaulting to the home junction.

**FR-6.2** The system shall allow the operator to select one or more destinations for a run and to confirm before movement begins.

**FR-6.3** The system shall count junction crossings during a run and index the turn plan by that count, without identifying junctions individually.

**FR-6.4** The system shall correct its hop counter on reaching an anchor.

**FR-6.5** The system shall treat arrival at the final hop's junction as arrival at the destination and shall execute no turn there.

**FR-6.6** On arrival, the system shall stop, display an arrival prompt and sound a steady alert until the operator confirms receipt.

**FR-6.7** The system shall not begin a further leg until receipt of the current item has been confirmed.

**FR-6.8** Where a further destination is queued, the system shall pivot to face back along the arm it arrived on before computing the next leg, since destinations are dead ends.

**FR-6.9** The system shall track its own position across a multi-leg run, starting each leg from the point at which the previous leg ended.

**FR-6.10** The system shall allow a run to be interrupted by the operator and subsequently resumed or abandoned.

#### 3.2.7 Obstacle handling and diagnostics

**FR-7.1** The system shall measure the distance ahead at a fixed interval while driving.

**FR-7.2** The system shall stop the motors and enter an interrupted state when a valid measurement falls below the configured obstacle distance.

**FR-7.3** The system shall sound an alert during the interrupted state that is audibly distinct in cadence from the arrival alert.

**FR-7.4** The system shall resume the run on operator command, restarting the motors and clearing junction detection state.

**FR-7.5** The system shall distinguish a recoverable interruption from a fatal routing failure, and shall not offer to resume the latter.

**FR-7.6** The system shall emit diagnostic output over the serial port covering sensor transitions, junction events, taught legs with their measured angles, computed routes, executed turn angles, and all fault conditions.

**FR-7.7** The system shall report a gyroscope read failure rather than silently substituting a zero rate, since a failed read and a stationary robot are otherwise indistinguishable.

**FR-7.8** The system shall retry gyroscope initialisation a bounded number of times at start-up and shall display a clear failure message if all attempts fail.

### 3.3 Behaviour Requirements

#### 3.3.1 Use Case View

Three actors interact with the system.

**Delivery Staff** send and receive items. **Facilities Technician** installs and configures the robot for a site. **Maintainer** diagnoses and updates the firmware.

| Use case           | Actor                             | Description                                                                                                |
| ------------------ | --------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| Send Item          | Delivery Staff                    | Place an item on the robot, choose a starting point and one or more destinations, and start the run.       |
| Confirm Receipt    | Delivery Staff                    | Acknowledge at the destination that the item has been taken, releasing the robot for further work.         |
| Interrupt Run      | Delivery Staff                    | Stop the robot mid-route, then resume or abandon the delivery.                                             |
| Handle Obstacle    | System (triggered by environment) | Detect an obstruction ahead, stop, alert, and await instruction.                                           |
| Teach Track        | Facilities Technician             | Drive the robot around a newly taped track, identifying junctions and measuring turns, to build the graph. |
| Name Destination   | Facilities Technician             | Assign a name to a taught junction so it can be chosen as a delivery target.                               |
| Delete Destination | Facilities Technician             | Remove a destination from the list.                                                                        |
| Compute Routes     | Facilities Technician             | Generate and store routes from home to every named destination.                                            |
| Configure New Site | Facilities Technician             | Erase all stored data and reinitialise for a new building.                                                 |
| Set Speed          | Facilities Technician             | Choose the robot's driving speed from ten levels.                                                          |
| View Diagnostics   | Maintainer                        | Observe serial output during operation to diagnose behaviour.                                              |

```mermaid
graph LR
    STAFF([Delivery Staff])
    TECH([Facilities Technician])
    MAINT([Maintainer])

    UC1(Send Item)
    UC2(Confirm Receipt)
    UC3(Interrupt Run)
    UC4(Handle Obstacle)
    UC5(Teach Track)
    UC6(Name Destination)
    UC7(Delete Destination)
    UC8(Compute Routes)
    UC9(Configure New Site)
    UC10(Set Speed)
    UC11(View Diagnostics)

    STAFF --- UC1
    STAFF --- UC2
    STAFF --- UC3
    STAFF --- UC4
    TECH --- UC5
    TECH --- UC6
    TECH --- UC7
    TECH --- UC8
    TECH --- UC9
    TECH --- UC10
    MAINT --- UC11
```

*Figure 3 — Use case diagram.*

`[DIAGRAM: redraw Figure 3 in standard UML use case notation — actors as stick figures, use cases as ellipses inside a system boundary — if required for the printed document]`

The principal system states and the transitions between them are shown below.

```mermaid
stateDiagram-v2
    [*] --> Greeting
    Greeting --> StartMenu : after 2 s

    StartMenu --> DestinationMenu : OK
    DestinationMenu --> Confirm : OK
    Confirm --> Running : OK

    Running --> Running : junction hit, turn executed
    Running --> Interrupted : obstacle or CANCEL
    Running --> Arrived : final hop reached

    Interrupted --> Running : resume
    Interrupted --> StartMenu : abandon

    Arrived --> AddAnother : receipt confirmed
    AddAnother --> Running : further destination queued
    AddAnother --> StartMenu : run complete

    StartMenu --> SettingsMenu : CANCEL
    SettingsMenu --> TeachDrive : teach mode
    TeachDrive --> JunctionPick : junction detected
    JunctionPick --> PassThroughPick : junction already has arms
    JunctionPick --> TurnMeasure : new arm to teach
    PassThroughPick --> TurnMeasure : new arm here
    PassThroughPick --> LegLogged : pass through existing arm
    TurnMeasure --> LegLogged : OK pressed
    LegLogged --> TeachDrive : continue
    TeachDrive --> SettingsMenu : CANCEL
    SettingsMenu --> StartMenu : CANCEL
```

*Figure 4 — Principal states and transitions.*

---

## 4 Other Non-functional Requirements

### 4.1 Performance Requirements

**PR-1 — Control loop period.** The line-following control loop shall execute at a fixed period of 10 ms. A constant period is required because the derivative term measures change in error per tick; a variable period makes that term meaningless. The loop shall wait only for the time remaining in the period, so that a long iteration shortens the wait rather than extending the period.

**PR-2 — Obstacle detection latency.** The distance ahead shall be sampled at least every 200 ms while driving, and the motors shall stop within one control tick of a measurement below 15 cm. Worst-case time from an obstacle entering range to the motors stopping is therefore approximately 210 ms.

**PR-3 — Junction detection timing.** A junction shall be registered only after all three sensors have read active for 5 consecutive ticks, that is 50 ms, and an all-active period exceeding 40 ticks (400 ms) shall be discarded as a curve artefact. After registration the robot shall continue forward for 300 ms before stopping to turn, to bring the wheels onto the junction centre.

**PR-4 — Turn completion.** A pivot shall complete within 5 seconds. If the commanded angle has not been reached by then the pivot shall be abandoned, the motors stopped and the condition reported, so that a failed turn cannot stall the robot indefinitely.

**PR-5 — Start-up time.** The robot shall be ready to accept operator input within approximately 5 seconds of power-on. This covers peripheral initialisation, gyroscope initialisation with up to 20 retries at 100 ms intervals, bias calibration over 200 samples, and a 2 second greeting display.

**PR-6 — Route computation.** A route shall be computed and reduced to a turn plan before the motors start, and the computation shall complete quickly enough to be imperceptible to the operator. Computation occurs only while stationary; no search is performed while driving.

**PR-7 — Resource budget.** The firmware shall fit within the microcontroller's 32 KB of flash and 2 KB of SRAM, with sufficient margin for the stack. Release 1.0 occupies 16,846 bytes of flash.

**PR-8 — Storage bound.** The stored site data shall not exceed the 1 KB internal EEPROM. Compliance shall be enforced at compile time.

### 4.2 Safety and Security Requirements

**SR-1 — Obstacle stop.** The robot shall stop rather than attempt to push past an obstruction detected ahead, and shall alert the operator both visually and audibly. It shall not resume without an explicit instruction. This protects people, particularly in a ward environment, and protects the carried item.

**SR-2 — Watchdog recovery.** A hardware watchdog shall reset the microcontroller if the main loop stops servicing it, so that a software fault results in a restart into a stopped state rather than a robot driving out of control. The watchdog shall be configured safely at boot to avoid a reset loop, and shall be serviced during long operations such as route computation.

**SR-3 — Fail-safe motor stop.** The motors shall be stopped on every transition out of a driving state, including obstacle detection, operator cancellation, arrival, teach-mode exit and every error condition. The default behaviour in any unexpected state shall be stationary.

**SR-4 — Custody of the item.** The robot shall remain at its destination, alerting, until a person confirms receipt, so that an item — which may be medication — is never left unattended in a corridor. It shall not accept a further job until that confirmation is given.

**SR-5 — Distinguishable alerts.** The arrival alert and the fault alert shall differ audibly in cadence, so that staff can distinguish a completed delivery from a blocked or faulted robot without looking at the display.

**SR-6 — Destructive operations confirmed.** Erasing a site's stored graph shall require explicit confirmation on a dedicated screen, since the operation destroys work that can only be recovered by re-teaching the entire track.

**SR-7 — Turn isolation.** Line following and turning shall never be active simultaneously, so that steering corrections and a commanded pivot cannot act against each other.

**Security.** The robot holds no personal or sensitive data, has no network interface and accepts no remote commands, so its exposure is limited to physical access. The security model is accordingly physical: anyone who can reach the buttons can operate the robot. This is considered acceptable for the intended deployment, where the robot is inside a controlled building. Should the wireless dispatch phase be implemented, authentication of job requests would become necessary and would have to be specified at that time.

### 4.3 Software Quality Attributes

#### 4.3.1 Reliability

The system shall recover automatically from software faults through the watchdog, shall bound every potentially non-terminating operation with a timeout, and shall verify stored data before use. Storage carries magic bytes and a format version, and a record that fails validation is reported as an unformatted graph rather than acted upon. Peripheral initialisation that can transiently fail shall be retried a bounded number of times and its failure reported clearly rather than left silent, since a silently dead sensor is far harder to diagnose than one that announces itself.

#### 4.3.2 Portability

Hardware access shall be confined to driver modules with defined interfaces, so that application logic contains no direct register manipulation. This has been demonstrated in practice: the same driver set serves both this robot and the group's earlier mapping rover. Pin assignments shall be defined as named constants in one place per driver, so that moving a signal to a different pin is a one-line change — as was required when the button ladder forced the relocation of a motor control signal.

#### 4.3.3 Maintainability

The firmware shall be organised into modules with a single responsibility each, and the interface between the user-interface layer and the application shall be a defined set of callback functions, so that the two can be modified independently. Non-obvious decisions shall be documented at the point in the source where they take effect, stating the reason and, where relevant, the observed failure that motivated them — the motor stall floor, the timer conflict and the turn-angle indexing scheme are all documented this way, because each looks arbitrary without its history.

#### 4.3.4 Testability

Each subsystem shall have a standalone test program that exercises it in isolation on the target hardware. Twelve such programs exist, covering motor control, infrared calibration in both digital and analog modes, the gyroscope, I²C device scanning, ultrasonic polling, line following with and without gyroscope assistance, the graph and route search, the user interface, teach mode, button calibration and motor stall characterisation. The system shall also emit sufficient diagnostic output over the serial port to reconstruct its decision-making after the fact, since a moving robot cannot be inspected under a debugger.

#### 4.3.5 Usability

The delivery and receipt flow shall be operable by staff with no training beyond a short demonstration. Controls shall behave consistently across every screen, with the same button meaning the same thing throughout. The interface shall make invalid input impossible rather than merely rejecting it: the speed setting exposes ten discrete levels rather than a raw value, because the usable range begins partway up the scale and a raw control would allow the operator to select a value that silently does nothing. Where the display cannot show enough information for the technician to verify what was recorded, the same information shall also be available on the serial port.

#### 4.3.6 Design for Change

The parameters most likely to require adjustment — control gains, speed floor and levels, debounce counts, obstacle distance, coast time, timeouts and capacity limits — shall be defined as named constants in one place rather than embedded in code. Storage shall carry a format version so that a future layout change can be detected and handled rather than silently misread. The capacity limits shall be defined so that raising them requires changing only the constants and providing larger storage, which is what makes the planned external memory upgrade a change of configuration rather than of design.

---

## 5 Other Requirements

**Storage format versioning.** Stored site data carries a two-byte signature and a format version number. Firmware shall verify both before using stored data and shall treat a mismatch as an unformatted device, prompting the technician to configure the site rather than acting on data it cannot interpret. Any future change to the record layout shall increment the version number.

**Reuse objectives.** The driver layer is shared with the group's earlier mapping-rover project and is maintained as common code outside this project's source tree. Changes to a shared driver shall be checked against both projects. Conversely, where a shared driver cannot meet this project's needs — as with the ultrasonic driver's use of a timer required for motor control — a project-local module shall be written rather than the shared driver modified.

**Legal and regulatory.** No specific regulatory requirement applies to the robot as built for this course. Deployment in a clinical environment would require review against the relevant local health and safety requirements for equipment operating in patient areas, which is outside the scope of this release.

**Internationalisation.** The interface is English only, constrained by a 16-character display. No internationalisation is provided or planned for this release.

---

## Appendix B – Group Log

*`[TODO: Complete this log with your group's actual meetings, attendance and decisions. The activity column is pre-filled from the project's real development timeline; add meeting dates, who attended, what was decided and any consultations with your mentor or with users.]`*

| Date           | Activity                                                                                         | Participants | Notes / Decisions                                                                                                 |
| -------------- | ------------------------------------------------------------------------------------------------ | ------------ | ----------------------------------------------------------------------------------------------------------------- |
| 2 Jul 2026     | Project brief written; background research into delivery robots, pneumatic tube systems and AGVs | `[TODO]`     | Decided on a single-tier ATmega328P design with no companion computer, and on tape-guided navigation over mapping |
| 7 Jul 2026     | Chassis assembly; first motor control and turning firmware                                       | `[TODO]`     | `[TODO]`                                                                                                          |
| 8 Jul 2026     | **Interim presentation**                                                                         | `[TODO]`     | `[TODO: record feedback received]`                                                                                |
| 9 Jul 2026     | Infrared sensor hardware built; line sensing software written                                    | `[TODO]`     | `[TODO]`                                                                                                          |
| 10–14 Jul 2026 | Electronics soldered onto perforated prototype board                                             | `[TODO]`     | `[TODO]`                                                                                                          |
| 12–14 Jul 2026 | First sensor-mount enclosure built                                                               | `[TODO]`     | `[TODO]`                                                                                                          |
| 12–16 Jul 2026 | Line-following control loop developed and tuned                                                  | `[TODO]`     | Bang-bang steering replaced with proportional control after oscillation observed on hardware                      |
| 15–16 Jul 2026 | Robot body designed in CAD (Onshape)                                                             | `[TODO]`     | `[TODO]`                                                                                                          |
| 17 Jul 2026    | Body 3D printed; combined firmware integrated                                                    | `[TODO]`     | `[TODO]`                                                                                                          |
| 20–23 Jul 2026 | Teach mode and EEPROM graph storage implemented                                                  | `[TODO]`     | Storage moved from SD card to internal EEPROM after power and timing problems on the shared supply                |
| 23–26 Jul 2026 | Breadth-first routing and turn planning implemented                                              | `[TODO]`     | Breadth-first search chosen over Dijkstra since edges are unweighted by design                                    |
| 26–28 Jul 2026 | PID tuning on hardware                                                                           | `[TODO]`     | Integral term added after the robot was observed leaving the tape on wide curves at speed                         |
| 28–29 Jul 2026 | Turn-angle storage corrected and retested                                                        | `[TODO]`     | Single angle per arm replaced by an angle per entry/exit arm pair, after a wrong turn was observed at a fork      |
| 30 Jul 2026    | Technical report and this specification prepared                                                 | `[TODO]`     | `[TODO]`                                                                                                          |
| `[TODO]`       | `[TODO: add any mentor consultations or user interviews]`                                        | `[TODO]`     | `[TODO]`                                                                                                          |
