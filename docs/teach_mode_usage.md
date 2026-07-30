# Teach Mode — How It's Supposed to Work

This is a plain-language walkthrough of teach mode on the real robot, written so you
can tell "this is working correctly" apart from "this is a bug" without guessing.
It matches the current firmware in `AVR/src/main.c` / `AVR/src/ui.h`, including the
move to auto-numbered junctions (see "Junction IDs are now auto-assigned" below) —
teach mode no longer reads a physical tab marker to identify a junction at all.

## What teach mode is for

Before the robot can deliver anything, it needs a map: which physical junctions
exist, which junction connects to which (over which arm), and which direction to
turn at each one. Teach mode is how you build that map by manually driving the robot
over your real track once. Nothing about delivery works until at least one teaching
pass has been done and (usually) "Compute Routes" has run afterward.

## Required order of operations

1. **Run "Configure New Site" at least once before you can name destinations.**
   This formats the EEPROM and writes a header record. Teach mode itself does *not*
   write that header — only Configure New Site does. If you try to name a
   destination before ever running Configure New Site, you'll get a clean
   `"Dest save FAIL (full/no graph)"` message rather than silent corruption — that's
   expected, not a bug. Run Configure New Site, then teach, then name destinations.
2. Configure New Site is destructive — it erases every taught junction. Don't run
   it again after teaching unless you actually want to start over.
3. After teaching your junctions, run "Compute Routes" once before attempting a
   delivery — this precomputes the actual paths the robot will follow; deliveries
   never search for a route live.

## Step by step: teaching junctions

1. From the Hello screen, hold **UP for ~5 seconds** to enter Settings.

2. Settings menu shows one item at a time; UP/DOWN cycles through them. Select
   **"Name Junctions"** and press **OK**.

3. The LCD shows `"Teach: driving / UP/DN OK=stop"`. Drive the robot with **UP**
   (forward) and **DOWN** (reverse) over your track. There is no marker to read
   anymore — a junction is just the plain all-3-sensor crossing patch, the same
   detector delivery uses.

4. When the robot crosses a junction (all three IR sensors active together,
   briefly, then clear — a real turn-in-progress lasts much longer and won't
   trigger this), the LCD shows a picker:

   ```
   Junction hit:
   > New OK=confirm
   ```

   **UP/DOWN cycle through "New" and every junction already taught this
   session** (`> Link J0`, `> Link J1`, ...). "New" is always the default
   selection. Press **OK** on "New" for a junction you haven't taught before —
   the firmware auto-assigns the next sequential id (0, 1, 2, ... in the order
   junctions are first discovered) and prints:

   ```
   Teach: first junction of session, id=<N>
   ```

   (or the "Arrived id=&lt;N&gt;..." line from step 6 below, if this isn't the
   first junction of the session). You never type or read an ID off the track
   — see "Junction IDs are now auto-assigned" further down for why.

5. Press **OK** to acknowledge and keep driving. The LCD returns to
   `"Teach: driving"`.

6. Drive to the next junction. When it's crossed, you'll see the same
   New/Link picker again — pick **New** for a genuinely new junction. Once
   confirmed, this is a **three-step acknowledge → pivot → confirm**
   sequence, not a single OK press. The LCD shows:
   
   ```
   Arrived
   id=7 OK=start
   ```
   
   This step does **not** record anything yet — it just confirms the ID was
   read. UART prints:
   
   ```
   Teach: arrived id=7, OK to start pivot measurement
   ```

7. **Now physically pivot the chassis by hand** to face the direction you're
   about to drive — but **not yet**. First press **OK** to mark the *start*
   of the turn. The LCD changes to:
   
   ```
   Pivot now
   OK when done
   ```
   
   Only after seeing this screen should you actually turn the robot by hand.
   This is the fix for the old design, where the gyro was integrating
   continuously in the background from the moment you arrived — through the
   dwell time, through the button press itself, through the actual turn —
   with no clear boundary around what counted as "the turn." That produced
   angles that didn't match the real pivot. Now the heading accumulator is
   reset at the exact moment you press OK here, so only the motion between
   this press and the next one counts.

   **A second bug used to make this screen always record 0 degrees no
   matter how far you actually turned the robot** — the gyro was only ever
   being read while the LCD showed `"Teach: driving"`, never while it
   showed `"Pivot now"`, so the turn itself was invisible to the firmware
   even though the screen said to go ahead and turn. This is fixed: the
   gyro is now sampled every tick while `"Pivot now"` is on screen.

   **UART now prints the live running total every ~250ms during the pivot**
   (`  pivot accum=<value>`), so you can watch the number move in real time
   as you turn the robot by hand, instead of only finding out the final
   rounded result after pressing OK. If the number never moves off `0.00`
   during a real hand turn, watch for a `"!! gyro read failed during
   heading integration"` line — that means the I2C read itself is failing
   (loose wiring, bad connection), a different problem from the
   never-being-called bug above and something no software fix here can
   correct. If the number *does* move but the final rounded result still
   looks wrong, that's more likely a calibration issue (see the next
   section) than a code bug.

   **Turn angle math — fixed.** An earlier version of this firmware
   computed the delivery turn as `armHeading[exit] - armHeading[entry] +
   180`, which produced a spurious ~180° turn at every straight-through
   hop even with correctly-measured angles (confirmed on real hardware:
   two real ~70-80° turns taught correctly still made the robot spin 180°
   at delivery time). The bug was a wrong mental model of what
   `armHeading` represents — it is not an absolute reference angle to
   subtract against, it's the *incremental* pivot the operator physically
   turned at that moment, measured fresh from wherever the robot happened
   to be facing (teach mode resets the gyro accumulator right before every
   pivot). The fix: delivery now applies each hop's recorded armHeading
   value directly, as a turn relative to the robot's current heading —
   exactly matching how `turn_to_angle_gyro()` already turns (relative to
   current heading, never to an absolute compass bearing). No more
   subtraction, no more `+180`. If you taught J0→J1 as a 70° turn and
   J1→J2 as a 79° turn, delivery now turns 70° at the first junction and
   79° at the second — not 70+79 stacked, and not offset by any extra
   180°.

   **A previous bug also silently erased a junction's recorded angle the
   next time you taught a leg away from it** — every junction after the
   first has two connections (one back, one forward), and each needs its
   own arm slot; the buggy code reused the SAME slot for both, so teaching
   a second leg away from a junction overwrote its first leg's
   `armHeading`/link entirely, even though the angle had been correctly
   measured and logged moments earlier. This is why an angle could show up
   correctly in the `Leg logged:` line during teaching, yet still turn out
   as 0° or wrong at delivery time — it really had been erased, just not
   by the write you were watching. Each new outbound connection now gets
   its own free arm slot, so earlier legs' data survives.

8. Pivot the chassis to point down the next leg of track. When done, press
   **OK** again. *This* is the point where the leg actually gets written —
   the LCD now shows the real numbers:
   
   ```
   J3->J7 a0        <- line 1: from-junction -> to-junction, arm index
   deg=-135         <- line 2: measured heading change in degrees
   ```
   
   UART prints the same information in full:
   
   ```
   Leg logged: J3 arm0 -> J7 arm0 heading_delta=-135
   ```
   
   This means: an edge between junction 3 and junction 7 was just recorded, in
   both directions (junction 7 now knows it connects back to junction 3, and
   junction 3 now knows it connects to junction 7), with a real gyro-measured
   heading captured from exactly the pivot window in step 7-8.

9. Press **OK** again to return to driving, and repeat steps 6-8 for every
   junction on your track.

10. To end a teaching session, press **CANCEL** — this now returns you to the
    Settings menu (not all the way back to Hello), so you can immediately go
    teach a destination or run Compute Routes without re-entering Settings
    from scratch.

Note: the very **first** junction of a session has no previous junction to
measure a turn against, so it skips the pivot steps entirely — you'll just
see `"New junction / id=<N> OK=continue"` and a single OK returns you to
driving, same as before.

## What "good" UART output looks like

A clean teaching pass over three junctions looks like:

```
Teach: first junction of session, id=3
Teach: arrived id=7, OK to start pivot measurement
Teach: pivot window started
Leg logged: J3 arm0 -> J7 arm0 heading_delta=-135
Teach: arrived id=12, OK to start pivot measurement
Teach: pivot window started
Leg logged: J7 arm0 -> J12 arm0 heading_delta=90
```

A junction crossing can no longer fail to "decode" — there's nothing to decode
anymore. The only way a crossing goes wrong now is picking the wrong option on
the New/Link screen (see "Closing a loop" below) — there's no marker-fault
message to watch for any more.

## Junction IDs are now auto-assigned

Delivery navigation stopped needing junction IDs at all once it moved to
counting-based navigation (see `docs/counting_navigation_usage.html`) — the
robot just counts how many junctions it has crossed and looks up which arm to
take, never asking "which junction is this?" Teach mode has now followed the
same logic: since nothing downstream ever reads a junction's ID as anything
other than an internal bookkeeping number, there's no reason to physically
encode one on the track and read it back. Junction IDs are simply assigned in
the order junctions are first discovered — id 0 is whichever junction you
taught first (ever, or this session if extending an existing graph), id 1 is
the second, and so on.

**This means the physical tab markers that used to encode a 6-bit ID before
each junction are no longer needed at all.** You can build a track with
nothing but the plain 3-sensor junction patches — no tabs, no marker
alignment to get right, no per-session marker calibration. If your track
still has old tab markers left on it from before this change, that's fine —
they're simply ignored (the firmware never reads them), no need to remove
them unless you want to.

Junction names (`J-0`, `J-1`, ...) shown on `Name Destinations`' picker and in
UART logs are still auto-generated from these numeric ids, purely for
readability — they carry no other meaning and are never typed in or read off
anything physical.

### Closing a loop — or resuming at any already-taught junction

Because there's no marker, the robot has no way to tell "I've physically
returned to junction 0" from "this looks like a new junction." **You have to
tell it.** This applies whether you're closing an actual physical loop, or
simply choosing to resume teaching from a junction you already taught earlier
in the session (e.g. to add a second arm/branch to it) — both are the same
"Link" action from the robot's point of view.

When you cross a junction — whether it's genuinely new or one you've already
taught — the picker shows **every taught junction unconditionally**, not
filtered by any notion of "likely" or "nearby." Use **UP/DOWN** to cycle
through `> New` (auto-assigns the next id) and `> Link J0`, `> Link J1`, ...
for every junction taught so far, then press OK. Picking a `Link` entry
connects the current crossing to that existing junction's record instead of
creating a duplicate.

**Line 1 now shows a count/position indicator**, e.g. `Pick (2/3):`, so you
always know how many junctions exist and where the cursor is — this was
previously a real gap: with only one option shown at a time and no sense of
"how many are there," it was easy to lose track mid-session and pick `New`
by mistake for what should have been a link back to an existing junction,
creating an unwanted duplicate. If you're not sure how many junctions you've
taught, just cycle DOWN once — the `(x/y)` indicator's `y` is the total.

If you accidentally pick "New" for what was actually a loop closure or an
intended resume point, you'll end up with two separate junction records for
the same physical spot — re-teach that leg, or fix it by hand via the EEPROM
if you're comfortable doing so; there's no automatic way to merge two
junction records after the fact.

**After the leg completes, the status screen now shows both arm indices**,
e.g. `J2(a1)->J3 a0` on line 1: `J2(a1)` is the arm just auto-assigned on the
junction you departed from (previously only ever printed to UART's
`Leg logged:` line — invisible without a laptop connected), and `->J3 a0` is
the arriving junction's own new arm, as before. This is the number you need
if you're tracking which physical exit corresponds to which arm index for a
multi-arm junction — for example, confirming that resuming at J2 to teach a
second branch actually landed in arm slot 1, not overwriting arm 0's already-
taught leg.

## Naming destinations shows "(none taught)" right after teaching — fixed

Previously, teach mode wrote each `Junction` record to EEPROM but never
updated the site header's junction count, so Name Destinations' picker
(which reads that count) always showed no taught junctions — even
immediately after teaching, same session, no reboot. Every point in this
firmware that creates a brand-new junction record now also increments and
persists that count, so a junction taught a moment ago shows up in the
picker right away.

## Naming destinations

1. Settings → **"Name Destinations"**.
2. The LCD shows `"Name dest at J: > J<n>"` — UP/DOWN cycles through your *taught
   junctions* (not existing destinations). If it shows `"(none taught)"`, you
   haven't taught any junctions yet, or you haven't run Configure New Site (see
   "Required order of operations" above).
3. Press **OK** on the junction you want to name as a destination. The system
   auto-generates a name (`Dest1`, `Dest2`, ...) rather than asking you to type one
   — there's no practical way to type free text with 4 buttons and a 16x2 screen,
   and the name is cosmetic (routing uses the junction ID internally, never the
   name). You'll see `"Dest saved"` on success.
4. CANCEL from this screen returns to Settings without saving anything.

**You do not need to run Compute Routes again after naming a destination.**
Previously, naming a destination left it with no computed route until Compute
Routes was run a second time afterward — confirmed as a real point of
confusion (name → compute worked; compute → name silently left the new
destination undeliverable). Saving a destination now automatically
recomputes routes for every destination immediately, so the order you do
these two steps in no longer matters.

### Deleting a destination

Settings → **"Delete Destination"**. UP/DOWN cycles through your saved
destinations by their actual name (the same `Dest1`/`Dest2`/... you'll see
in the delivery menu, not a blind index), OK deletes the one shown and
shifts every later destination down to fill the gap (so destination
indices always stay contiguous). CANCEL backs out without deleting
anything. There is no undo — you'll need to re-run Name Destinations for
that junction again if you delete the wrong one.

## Stray CANCEL presses during teaching — fixed

Some sessions saw the robot randomly drop out of teach mode back to
Settings with no CANCEL press, unrelated to driving over tape or any other
identifiable trigger. Cause: every teach-mode screen *except* the "driving"
screen itself reads buttons through a path that acted on a single raw ADC
sample with no debounce — a brief noise spike landing in the CANCEL
threshold band for one read was enough to eject immediately. Button reads
across the whole UI (not just teach mode) now require 3 consecutive
identical readings before a new button value is accepted, matching the
debounce already used for the "driving" screen's own UP/DOWN/OK reads. If
stray CANCELs still happen after this fix, that points at a wiring/hardware
issue (loose connection, real voltage noise on the ladder) rather than
software debounce timing.

## Known current limitation — read this before trusting turn angles at a fork

The heading (`armHeading`) recorded for each junction's arm is currently only
directly re-measured on the **arriving** side of each edge — when junction B is
linked back to junction A during teaching, junction A's arm gets pointed at
junction B correctly, but its own stored heading value is not independently
re-measured at that moment. This has **not been proven wrong** — for a simple
point-to-point or loop track (the kind used for a demo), it works. It has also
not yet been proven correct for a junction with 3+ arms that requires departing
via a non-reference arm. If a real delivery ever turns the *wrong direction* at a
junction with more than 2 arms, this is the first place to look — check the
`turn_deg=` value UART prints at delivery time (in `delivery_handle_junction_arrival()`)
against the physical layout. This was deliberately left unchanged this round rather
than rewritten speculatively, since there's no way to validate a rewrite without
a real fork on a real track to test against.
