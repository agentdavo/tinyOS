# Task: develop the milling spindle from concept to a design that can be reviewed for manufacture

You are the design engineer for a motorised CNC spindle. This repository holds a concept with a
calculation and simplified CAD. Turn it into a complete, consistent mechanical design: verified
calculations, a full parametric CAD model built on Open CASCADE (OCCT), STEP files, a bill of
materials and dimensioned manufacturing drawings.

Nobody has built this spindle. Your result is a design for a qualified engineer to review, not a
release for manufacture. Say so on every drawing.

## Read first

1. `CLAUDE.md`: the rules of this repository. They apply to you too.
2. `scripts/mill_spindle.py`: the calculation and all present parts. It is the source of the design.
3. `machines/STRUCTURE.md`, sections "The spindle" and "What it does not know".
4. `scripts/mill_plates.py` (`CARTRIDGE`, the ram) and `scripts/mill_structure.py`: how the spindle sits
   in the machine and how the parts page is written.
5. `machine/spindlelock.*`, `machine/spindlehealth.*`, `machine/toolchanger.*`, `hal/wasm/toolpods.tsv`:
   what the control expects from the sensors, the lock and the clamp.

Run `python scripts/mill_spindle.py` and record its output as the baseline before changing anything.
The present design can be seen at https://agentdavo.github.io/tinyOS/machines/spindle.html.

## What the spindle has to do

| Requirement | Value |
|---|---|
| Use | Milling, drilling, gear skiving; held still for turning tools |
| Speed | 15,000 rpm |
| Tool interface | Capto C3 / PSC 32, ISO 26623, coolant through the tool |
| Tool pull | 15 kN aimed at; 12 kN is the least allowed, springs are then changed |
| Tool change | By a swing arm; hydraulic release at 120 bar; the tool stays in without power or pressure |
| Held for turning | 2,000 N at the edge, 100 mm below the coupling and 22 mm beside the axis; steps of 22.5° have to fit |
| Stiffness at the face, at rest | At least the present 85 N/µm radially and 255 N/µm axially |
| Envelope | 106 mm housing diameter inside the ram. Keep the flange, its 12 M8 and the position of the face |
| Mass | About 22 kg now, with a tool. More costs the machine dynamic stiffness |

## The present concept

- **Bearings**: four SKF 71912 ACE/HCP4A in front (set QBC, preload A), centres 52.5, 65.5, 78.5 and 91.5 mm
  from the face. Two 71908 ACE/HCP4A behind (DB) at 288 and 300 mm, sliding in the housing. Oil-air lubrication.
- **Motor**: Siemens 1FE1042-6WN: 11 Nm continuous, 14 Nm for 40 % of the time, 14.4 kW from 12,500 rpm.
  Water jacket of 95 mm. The rotor is shrunk on a 44 mm seat.
- **Shaft**: 332 mm long, assembled from behind. First bending mode 827 Hz with a tool; it turns at 250 Hz.
- **Clamp**: 28 groups of 3 disc springs 28 x 14.2 x 1.5 give 5.2 kN. A 10° cone and six segments with 45°
  flanks turn that into about 15 kN, or 12 to 19 kN for friction from 0.14 to 0.06. The release needs 10.2 kN on
  846 mm². The cylinder floats and hooks into claws on the shaft, so the bearings do not feel it.
- **Lock**: a ring with 48 face teeth joins shaft and housing. 120 bar gives 34.4 kN, 2.9 times what is needed.
  Eight springs lift it by 2.2 mm.
- **Encoder**: Renishaw RESOLUTE on a RESA30 ring of 75 mm, BiSS-C, 26 bit.
- **Sensors**: drawbar position (analogue, 0.01 mm), lock up and down, Pt1000 at both bearing sets and in the winding,
  vibration at the front housing, pressure of the release oil.

## What is missing or doubtful

Start from this list, and look for more.

1. The clamping force rests on a quoted guide value, not on ISO 26623. The receiver's shape and tolerances need the
   standard or the maker's data.
2. The four front bearings stand face to face. Where do the oil-air nozzles and spacers go, and does the
   shaft stay stiff enough with them?
3. The stiffness of the 71908 is an estimate from the 71909. Stiffness is only known at rest, not at 15,000 rpm.
4. The stator's inner diameter was worked out from the rotor's inertia. It has to come from Siemens' drawing.
5. Not analysed: bearing life; fits and preload at speed and temperature; the torque the rotor's shrink fit carries;
   shaft fatigue, above all at the thin wall round the polygon and at the bore steps; stress in gripper and
   drawbar; life of the disc springs; heat from motor and bearings.
6. Not modelled in detail: face teeth, seals and labyrinth, oil, water, air and coolant channels, O-ring
   grooves, spacers, most screws, keyways or other anti-rotation, balancing planes, cable exits, connections.
7. The rear bearings slide. What keeps them preloaded and stops the outer rings from turning?
8. What happens if the lock or the release is energised while the shaft turns, or if oil, water or air fails?

## How to work

**Never invent data.** Each input goes into one table with its value, unit, source and status: `standard`,
`catalogue`, `calculated`, `estimate` or `open`. Link the document and give the page. If a standard or drawing
is not freely available, mark the value `open`, name what is needed, and carry on with a stated estimate.
Do not quote the content of a standard you have not read. Ask before downloading files or creating accounts.

**One source of truth.** Every dimension lives in the parametric Python code. CAD, drawings, parts list and
calculation all read it from there. Never edit a generated file by hand.

**Work in phases, and stop for my approval after phase 1 and phase 3.**

### Phase 1: review
- Check every formula and figure in `mill_spindle.py` by an independent method. List errors plainly.
- Write the requirements, the input table, the open points and the risks.
- Compare real alternatives where a choice is doubtful, at least: bearing arrangement and spacers, the type of
  clamp (own gripper against a bought clamping set), and the lock.
- Propose the plan and file layout, and what you would change in the concept and why.

### Phase 2: calculation
Write it as Python scripts that run in about a minute each, with units in the names or comments:
- Bearing loads and life (ISO 281), preload, speed limit, stiffness at rest and at speed.
- Shaft: static deflection and critical speeds with gyroscopic effect, with no tool, a typical tool and the heaviest tool.
- Fits at assembly, at rest and at 15,000 rpm, cold and warm. Shrink fit of the rotor, with a safety factor.
- Clamp: force chain with friction, contact pressure, stress, spring life over the expected number of clampings.
- Lock: tooth load, contact pressure, stiffness, tilting. Fatigue of the shaft at its weakest sections.
- Heat balance and growth of the shaft towards the tool. Needed flow of water, oil-air and sealing air.
- Bolted joints, hydraulic areas and wall thickness at 120 bar with a stated test pressure.

Check beam results against a finite element model and give the difference. Show how results depend on
the uncertain inputs.

### Phase 3: CAD
- Use a Python library built on OCCT with exact B-rep solids, such as build123d or CadQuery, not meshes.
  The repository uses `netgen.occ` (OCCT 7.8.1, Python 3.14). Check whether your library supports that Python version;
  if not, use a virtual environment of its own outside the repository and exchange parts as STEP.
- Model each made part completely: chamfers, radii, undercuts, threads as cosmetic data, holes, channels, grooves,
  seal seats and tooth form. Bought parts are envelopes with correct connection dimensions, clearly named as such.
- Build one assembly with names, materials, colours and positions, in four states: milling, locked, tool
  released, no tool.
- Test automatically: every solid valid and closed; no unintended interference in any state; running gaps
  at least the stated minimum, including growth by heat and speed; every channel connected from inlet to outlet and
  not cutting another; every part can be assembled in the stated order, and every screw reached with a tool.
- Export one STEP file per part and one for the assembly. Read each back, and compare volume and bounding box.

### Phase 4: drawings
OCCT gives you exact sections and hidden-line projection (`HLRBRep`), and tolerances as data in STEP AP242
(XCAF). It has no finished tool for drawing sheets. So:
- Try build123d (`project_to_viewport`, its drafting objects, SVG and DXF export) and FreeCAD TechDraw on **one part, the shaft**,
  before choosing. Check the documentation of the installed versions. TechDraw may need its GUI to export PDF.
- Make a sheet for each made part, an assembly section with item numbers and a parts list, and a schematic for oil, water, air
  and coolant. Output PDF and DXF at true scale, on A3 or A2.
- Follow ISO: first-angle projection, line types to ISO 128, dimensions to ISO 129-1, fits to ISO 286, geometrical
  tolerances to ISO 1101 with datums to ISO 5459, surface texture to ISO 21920.
- Each sheet has a title block, material, heat treatment and hardness depth, mass, scale, general tolerances, edge condition,
  balancing grade where it turns, revision, and the note "Design study. Not released for manufacture."
- Dimension by function, from the datums the part runs on. Each bearing seat, shrink seat, polygon, tooth face and sealing face needs
  size, form, position and surface. Give a dimension once. Derive tolerances from the calculation and
  explain the ones that are tight.
- **Take every number from the model, never type it.** A test compares each dimension with the solid.
  Another checks that every feature is dimensioned and that no text overlaps.
- Turn every sheet into an image and look at it before you call it done.
- If your OCCT binding supports it, also write the tolerances of the shaft into its AP242 file, read the file back and
  report what survived. This is an extra, not a replacement for the drawings.

### Phase 5: documents
- Assembly and test instruction: order, temperatures for shrinking, preload check, run-out limits, balancing, running-in,
  pressure test, first start.
- Bill of materials with order numbers, quantities, material and mass. No prices unless you have a source.
- Failure analysis: for each failure, its effect, how the control sees it, and what is still unprotected.

### Phase 6: back into this repository
- Update `mill_spindle.py` and keep `pieces()`, `figures()` and `page()` working for the scripts that use them.
- Regenerate with `python scripts/mill_spindle.py --page machines/sim_spindle.js` and, for the parts page, with
  `mill_structure.py --page machines/sim_parts.js`.
- If shape, stiffness, inertia, stroke or pressure changed, also change the places named in `CLAUDE.md` under
  "Spindle of the browser machine", and the `health` line in `scripts/wasm_tools.js`.
- Run the tests in `.github/workflows/simulator.yml` that concern the spindle, the clamp, clearance and the lock.
- Update `machines/STRUCTURE.md`, with what is still unknown.

## Where files go

- Sources: `scripts/spindle/`. Calculation report: `machines/spindle_design.md`.
- STEP, PDF and DXF: `machines/cad/spindle/`. Everything in `machines/` is published on the project's public website
  after a push to `main`. Put no copied catalogue drawings, supplier CAD or text of standards there.
- Disk space is short: keep temporary files out of the repository and delete your own when done.
- Do not commit, push or order anything unless I ask.

## Done means

- One command rebuilds all calculations, CAD, drawings and the parts list; a second run gives the same result.
- All automatic checks pass. If one does not, say which, with its output.
- No value without a source or status. Open points are listed in order of risk, with who or what can close each.
- The final summary gives a table of old against new: stiffness, first critical speed, bearing life, clamping force, lock
  safety, mass and length. It says plainly what is calculated, what is estimated and what only a test can show.

Begin with phase 1. Read, run the baseline, then show me the review and your plan before writing any CAD.
