# Instructables Worksheet — KempeTrisectorLab

**Working title:** KempeTrisectorLab — Exact Mechanical Angle-Trisection Linkage CAD Kit  
**Contest context:** draft for the Instructables “Made with Math” format, deadline January 25, 2027  
**Submission state:** local draft only; not submitted, not registered, not published

## Honesty and evidence statement

This worksheet currently documents a **CAD-render-only** design.

- No physical print has been fabricated for this project.
- No physical assembly, measurement, photograph, video, or user test exists for this project.
- No claim is made that the snap fits, tolerances, or motion have been physically validated.
- The generated STL files, geometry audit, and interactive browser simulation are real digital artifacts.
- Any future physical build section must be written only after an actual build and must include real measurements and photographs.

## Step 1 — The mathematical idea

A finite straightedge-and-compass construction cannot trisect an arbitrary angle. Pierre Wantzel proved this in 1837: straightedge-and-compass operations are limited to field extensions of power-of-two degree, while arbitrary-angle trisection generally requires solving an irreducible cubic.

Alfred Bray Kempe's 1875 linkage is not a straightedge-and-compass construction. It uses rigid links and pinned revolute joints. Those extra mechanical constraints allow exact angle copying in nested contraparallelograms.

The demonstrator uses three nested crossed cells. With `r = 2` and `u = 9 mm`:

```text
outer:  AB = CD = r³u = 72 mm,  AC = BD = r²u = 36 mm
middle: AC = FE = r²u = 36 mm,  AF = CE = ru  = 18 mm
inner:  AF = HG = ru  = 18 mm,  AH = FG = u   = 9 mm
```

Because the short side of one cell is the long side of the next, similar contraparallelograms copy the same included angle twice:

```text
∠BAC = ∠CAF = ∠FAH = θ/3
```

The designed input range is 15° to 135° on the crossed assembly branch.

## Step 2 — Digital materials list

The generated CAD kit contains:

| Item | Count | Purpose |
|---|---:|---|
| graduated tabletop base plate | 1 | fixed link AB, pivot bores at A and B, 0–135° recessed scale |
| moving linkage bars | 7 | seven moving rigid links; AB is fixed into the base, giving Kempe's eight-link chain |
| slotted snap-pivot pins | 10 | eight nominal joint/fixed-pin positions plus two spares |
| annular spacer collars | 19 | nominal z-tier spacing collars plus spares |
| assembly preview STL | 1 | inspection-only CAD arrangement, not a print plate |

The three links pivoted at A have rigid ray extensions reaching the degree scale. The extensions do not change the active pivot lengths AH = 9 mm, AF = 18 mm, or AC = 36 mm; they only make the three directions readable.

## Step 3 — Generate the CAD locally

From the repository root:

```sh
python3 cad/generate_trisector.py
```

The script uses only the Python standard library. It writes binary STL files and `cad/dimensions.json`. No network access or package installation is required.

Generated print-oriented files:

1. `cad/kempe_trisector_baseplate.stl`
2. `cad/kempe_trisector_links_print_plate.stl`
3. `cad/kempe_trisector_snap_pins_print_plate.stl`

Generated inspection-only file:

- `cad/kempe_trisector_z_tier_assembly_preview.stl` — do not print this suspended assembly as one object.

## Step 4 — Inspect the interactive geometry proof

Open `index.html` in a local browser. The page is self-contained and does not use a CDN or network request.

Judge-friendly sequence:

1. Select **Run 30 s judge demo**.
2. Watch θ move smoothly through the designed 15°–135° operating sweep.
3. Observe that ∠BAC, ∠CAF, and ∠FAH remain numerically equal.
4. Note the maximum angle residual readout; the ideal double-precision closure is roundoff-scale and the audit requirement is below 10⁻¹² degree.
5. Use **Cancel demo** to stop early or **Run 30 s judge demo** again to replay.
6. Use **Export SVG** if a local vector snapshot is needed.

## Step 5 — Intended print layout (not yet physically validated)

Nominal design intent only:

- Print the base plate flat, broad face down.
- Print all seven links flat, broad face down.
- Print pins upright on their flange faces.
- Do not use supports.
- Do not scale the files.
- Suggested starting material: PETG for compliant pins, PLA for links and base.
- Suggested starting settings: 0.4 mm nozzle, 0.2 mm layers, four perimeters, 40% infill, 3 mm brim.

These are not reported results. A first physical prototype should be treated as a tolerance experiment.

## Step 6 — Intended assembly order

The z-tier map is:

| Tier | Moving link |
|---:|---|
| 0 | DB outer short |
| 1 | CD outer long |
| 2 | AC outer short ray |
| 3 | AF middle short ray |
| 4 | FE middle long |
| 5 | AH inner short input ray |
| 6 | HG inner long |

Conceptual assembly sequence:

1. Identify fixed pivot A and fixed pivot B on the base. Their center spacing is exactly 72 mm.
2. Start with DB at tier 0 and CD at tier 1; connect C–D and D–B with the appropriately sized snap pins and collars.
3. Add the AC ray at tier 2, AF ray at tier 3, and FE at tier 4. Confirm that E remains the intermediate pivot on CD and G remains the intermediate pivot on FE.
4. Add the AH input ray at tier 5 and HG at tier 6.
5. Use the collars to fill empty tier gaps. Do not overtighten or force snap pins.
6. Confirm that every joint rotates freely by hand before attempting a full sweep.
7. Keep the mechanism on the documented crossed contraparallelogram branch. If a cell is assembled into the non-crossed parallelogram branch, disassemble and reassemble rather than forcing it through a singular position.

These instructions are a design draft, not a report of a completed assembly.

## Step 7 — How to read an angle

1. Align the AH input-ray extension with the desired input angle θ on the recessed degree scale.
2. The AF extension should read 2θ/3 from the fixed AB baseline.
3. The AC extension should read θ/3 from the fixed AB baseline.
4. Equivalently, the three adjacent openings ∠BAC, ∠CAF, and ∠FAH are equal.

In a physical build, backlash, hole clearance, print shrinkage, friction, and branch instability can create visible error. Those effects are not represented as physical measurements here.

## Step 8 — Verification evidence already present

The deterministic digital audit reports:

- 1,201 poses over 15°–135°;
- maximum angular residual `2.7000623958883807e-13` degree in the generator's double-precision closure;
- zero rigid-link collision violations over 25,221 pair-samples;
- 0.40 mm minimum vertical gap between adjacent link tiers;
- 0.32 mm radial pin/bore running clearance;
- watertight, positive-volume binary STL output;
- all artifacts within 180 × 180 mm.

These are computational geometry results, not physical measurements.

## Step 9 — Safety and practical cautions

- Snap-fit pins may crack if forced, especially in brittle material.
- Small printed parts are choking hazards.
- Do not use the demonstrator as a precision metrology instrument without independent calibration.
- Contraparallelograms have assembly-mode instability. Never force the linkage through a flat or singular configuration.

## Step 10 — Remaining work before any real submission

Before a genuine contest entry, a builder should:

1. print all parts and record actual print settings;
2. measure bore and pin dimensions with calibrated tools;
3. document fit iterations honestly;
4. photograph every assembly stage;
5. film a real 30-second motion demonstration;
6. compare the physical scale readings with a protractor or calibrated angle reference;
7. revise this worksheet so every physical claim is tied to observed evidence.

No such physical evidence is claimed in the current draft.
