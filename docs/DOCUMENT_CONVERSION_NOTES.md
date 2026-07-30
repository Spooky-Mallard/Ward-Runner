# Ward Runner — Document Conversion Notes

How to move `Ward_Runner_Technical_Report.md` and `Ward_Runner_SRS.md` into the supplied CSC1304 Word templates, and what still needs filling in before submission.

---

## 1. Why this approach

The two supplied templates (`Report-template-CSC1304.doc`, `SRS-template-CSC1304.doc`) are legacy binary Word documents. They carry things a Markdown file cannot: the automatic table of contents field, the page footers with running page numbers, and the heading styles the marker expects.

So: **do not replace the templates.** Open each template, delete the italic guidance text inside each section, and paste the corresponding content in. The section numbering in both `.md` files already matches the templates exactly, so this is a section-by-section copy.

Both original templates have been left untouched in this directory.

---

## 2. Formatting requirements

The SRS template states these explicitly, and the same settings should be used for both documents:

| Setting | Value |
|---|---|
| Body font | **Arial 11 pt** (12 pt also permitted) |
| Line spacing | Single |
| Margins | 1 inch all round |
| Italics | Used for editorial comments only |
| Headings | Use the template's existing heading styles — do not restyle them |

**Note on fonts:** Bookman Old Style and Georgia are not usable here. The template mandates Arial, and marks may be deducted for deviating from it.

After pasting, select all body text (`Ctrl+A` / `Cmd+A`) and set the font to Arial 11 in one operation, then re-apply the template's heading styles to the headings. Pasting with **Keep Text Only** avoids importing Markdown artefacts, but it strips tables — so paste tables separately (see §4).

---

## 3. Regenerating the table of contents

Each `.md` file contains a plain contents list purely as a reading aid. **Delete it.** The template already has a real TOC field.

To update the template's TOC in Word: click anywhere in the TOC, then press `F9` (Windows) or `Fn+F9` / right-click → *Update Field* (Mac), and choose **Update entire table**. Do this last, after all content is in place and headings are styled, so page numbers are correct.

---

## 4. Tables

Both documents use tables heavily. Markdown tables will not paste into Word as tables.

For each one: in Word use *Insert → Table*, size it to match, and fill it in. Alternatively paste the Markdown table into a spreadsheet first (splitting on the `|` character), then copy from there into Word, which preserves the grid.

Tables that must be reproduced:

**Technical Report** — title-page member table; sensor pattern/error table; EEPROM layout table; pin allocation table; work plan fallback table (17 rows); contribution table (5 rows).

**SRS** — title-page member table; revisions table; definitions and acronyms table (~26 rows); hardware interfaces table; use case table; group log table (15 rows).

---

## 5. Diagrams

Both documents contain Mermaid diagram blocks. These do not render in Word.

Three options, in order of preference:

1. **Render and insert as images.** Paste the Mermaid source into <https://mermaid.live>, export as PNG or SVG, and insert the image. Fastest route to a good-looking result.
2. **Redraw in Word.** Use *Insert → SmartArt* or *Shapes*. Slower but fully editable and consistent with the rest of the document.
3. **Redraw by hand** and photograph or scan, if hand-drawn figures are acceptable to your mentor.

Diagrams needing this treatment:

| Document | Figure | Content |
|---|---|---|
| Report | Figure 1 | System architecture block diagram |
| Report | Figure 2 | Gantt chart (a table fallback is already provided if you prefer) |
| SRS | Figure 1 | Product context diagram |
| SRS | Figure 2 | Data flow between major functions |
| SRS | Figure 3 | Use case diagram — **redraw in proper UML notation** (stick-figure actors, ellipse use cases, system boundary box) if your marker expects standard notation |
| SRS | Figure 4 | State transition diagram |

Delete the Mermaid code blocks once the images are in place. Keep the figure captions.

---

## 6. Section mapping

Section numbers already match. Confirm each template section receives content and none is left with its original guidance text:

**Technical Report:** Abstract · 1 Introduction (1.1 User Challenge, 1.2 Project Goals, 1.3 Functional Requirements) · 2 Project Results (2.1 Product Design, 2.2 Product Functionality and Screenshots, 2.3 Project Website and Repository) · 3 Limitations and Next Steps (3.1 Limitations, 3.2 Next Steps) · References · Appendix A Project Work Plan · Appendix B Contribution by Team Members.

**SRS:** Revisions · 1 Introduction (1.1–1.6) · 2 Overall Description (2.1–2.7) · 3 Specific Requirements (3.1 External Interfaces with 3.1.1–3.1.4, 3.2 Functional Requirements, 3.3 Behaviour Requirements) · 4 Other Non-functional Requirements (4.1–4.3) · 5 Other Requirements · Appendix B Group Log.

---

## 7. Page budgets

The report template caps three sections. At Arial 11 these are tight, so check after pasting:

| Section | Limit |
|---|---|
| 1 Introduction | 2 pages |
| 2 Project Results | 3 pages |
| 3 Limitations and Next Steps | 1 page |

If Results runs long, the first thing to cut is detail from §2.1.2 (line-following control) — the reasoning there is valuable but compressible. Do not cut the limitations; markers look for honest ones.

The SRS has no stated page limit.

---

## 8. Placeholder checklist

There are **109 placeholders** across the two documents: 81 `[TODO]`, 19 `[SCREENSHOT]`, 5 `[DIAGRAM]`, 4 `[PHOTO]`.

To find remaining ones at any point:

```bash
grep -n "\[TODO\|\[PHOTO\|\[SCREENSHOT\|\[DIAGRAM" docs/Ward_Runner_*.md
```

### 8.1 Group details — both documents

- [ ] Group number (both title pages)
- [ ] Five members' names, registration numbers, student numbers (report) and e-mail addresses (SRS)
- [ ] Mentor's name (both)
- [ ] Submission date (both)
- [ ] SRS revisions table: primary authors and date completed

> The report template ships with **four** member slots; both documents have been set up for **five**. Add the extra row to the template's table when pasting.

### 8.2 Photographs needed (4)

- [ ] Assembled robot — chassis, sensor mount, electronics
- [ ] Soldered perforated board / wiring detail
- [ ] 3D-printed body (the Onshape design)
- [ ] Demonstration track laid out in tape, showing Home, J0–J3 and destination legs

### 8.3 Screenshots needed (19)

**Report §2.2** — teach mode junction pick prompt; "Pivot now / OK when done"; logged leg display; destination naming menu; route computation complete; destination selection; "Delivering…"; arrival confirmation; obstacle/interrupted state; UART terminal output during a teach session or delivery run.

**SRS §3.1.1** — start menu; destination selection; running/delivering; arrival confirmation; obstacle interrupted; settings menu; teach mode driving; teach mode junction pick; teach mode pivot measurement.

> LCD screens photograph acceptably with a phone if the display is well lit and shot straight on. For the UART output, a screenshot of the terminal window is fine.

### 8.4 References to complete

- [ ] `[11]` A survey or journal article on hospital service and delivery robots — pick one the group actually read
- [ ] `[12]` A source on pneumatic tube systems in hospital logistics, supporting the Section 1.1 comparison
- [ ] `[5]` HC-SR04 datasheet — confirm publisher and revision year
- [ ] `[13]` Bbiri Applied ICT Centre — confirm exact page and add access date
- [ ] Verify all other entries against the editions actually consulted

The reference list covers the research areas discussed: PID control (Ogata; Åström & Hägglund), breadth-first search and topological navigation (Cormen et al.; LaValle), AGVs and mobile robotics (Siegwart et al.), plus the datasheets for every major component. Both documents share the same list, so complete it once and copy.

### 8.5 Other items

- [ ] Repository URL — **no git remote is currently configured for this project.** The report template requires a public repository link, so create one and push before submission.
- [ ] Project website URL, if required
- [ ] Report Appendix B — reassign the five contribution descriptions to the right people. The text describes real workstreams from the project, but the allocation is a guess and must be corrected.
- [ ] SRS Appendix B — complete the group log with actual meeting dates, attendance and decisions. Activities and technical decisions are pre-filled from the development history; participants and meeting notes are not.
- [ ] SRS §1.6 — add acknowledgments for your mentor, department or anyone who assisted.

---

## 9. Template requirement minimums

The SRS template states minimum counts for several sections. All are met, with margin:

| Requirement | Minimum | Provided |
|---|---|---|
| §2.5 Design and implementation constraints | 5 | **10** (CN-1 … CN-10) |
| §4.1 Performance requirements | 5 | **8** (PR-1 … PR-8) |
| §4.2 Safety requirements | 3 | **7** (SR-1 … SR-7), plus a security discussion |
| §4.3 Quality attributes | 2 | **6** (reliability, portability, maintainability, testability, usability, design for change) |

The template also asks that quality attributes state *how* each is achieved rather than simply asserting it — §4.3 is written accordingly.

---

## 10. Accuracy note

Both documents describe the firmware **as it currently stands**, verified against the source rather than against older design notes. Three sources in this repository are out of date and were deliberately not used:

- `docs/firmware_architecture.html` and the older build notes describe **SD card storage** — storage moved to internal EEPROM after power and timing problems on the shared supply.
- The same sources describe **coded marker decoding** at junctions — this was replaced by counting-based navigation.
- `docs/teach_mode_usage.md` §"Known current limitation" describes a turn-angle bug — this was fixed by the change to per-entry/exit-arm turn storage on 29 July.

If a marker or mentor asks about discrepancies between the documents and those older files, the documents are correct.

Figures cited in the documents that can be re-verified from the code:

| Claim | Source |
|---|---|
| 16,846 bytes flash used | `AVR/build/.build.log` |
| 8 junctions / 4 arms / 4 destinations | `AVR/src/graph.h` |
| PID gains 18 / 6 / 1, integral clamp ±20 | `AVR/src/main.c` |
| 10 ms tick, 15 cm obstacle stop, 200 ms sonar poll, 300 ms coast | `AVR/src/main.c` |
| 5-tick junction debounce, 40-tick sweep cap | `AVR/src/main.c` |
| PWM floor 170, 10 speed levels | `AVR/src/main.c` |
| 5 s turn timeout, 2° angle tolerance | `drivers/turn_gyro.h` |
| Pin allocation | `AVR/src/*.h`, `drivers/*.h` |
| 12 test programs | `AVR/src/*/main.c` |
