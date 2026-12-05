# Instructables Worksheet — KempeTrisectorLab

**Working title:** KempeTrisectorLab — Exact Mechanical Angle-Trisection Linkage CAD Kit  
**Contest context:** draft for the Instructables “Made with Math” format, deadline January 25, 2027  
**Submission state:** local draft only; not submitted, not registered, not published

## Honesty and evidence statement

This worksheet currently documents a **CAD-render-only** design.

- No physical print has been fabricated for this project.
- No physical assembly, measurement, photograph, video, or user test exists for this project.
- No claim is made that the snap fits, tolerances, or motion have been physically validated.
- The generated STL files, geometry audits, and interactive browser simulation are real digital artifacts.
- Any future physical build section must be written only after an actual build and must include real measurements and photographs.

## Step 1 — The mathematical idea

A finite straightedge-and-compass construction cannot trisect an arbitrary angle. Pierre Wantzel proved this in 1837: straightedge-and-compass operations are limited to field extensions of power-of-two degree, while arbitrary-angle trisection generally requires solving an irreducible cubic.

Alfred Bray Kempe's 1875 linkage is not a straightedge-and-compass construction. It uses rigid links and pinned revolute joints. Those extra mechanical constraints allow exact angle copying in nested contraparallelograms.

The demonstrator uses three nested crossed cells. With `r = 2` and `u = 9 mm`:

```text
outer:  AB = CD = r³u = 72 mm,  AC = BD = r²u = 36 mm
middle: AC = FE = r²u = 36 mm,  AF = CE = ru  = 18 mm
inner:  AF = HG = ru  = 18 mm,  AH = FG = u   =  9 mm
```

Because the short side of one cell is the long side of the next, similar contraparallelograms copy the same included angle twice:

```text
∠BAC = ∠CAF = ∠FAH = θ/3
```

The designed input range is 15° to 135° on the crossed assembly branch.

## Step 2 — Digital materials list

The generated CAD kit contains exactly:

| Item | Count | Purpose |
|---|---:|---|
| graduated base plate | 1 | fixed link AB, pivot bores at A and B, standoff collars, two guide ribs, the AF standoff pier, 0–135° recessed scale |
| moving links | 7 | seven rigid links with integral standoff hubs; AB is fixed into the base, giving Kempe's eight-link chain |
| A long snap pin | 2 | joint A: one installed, one spare |
| B base snap pin | 2 | joint B: one installed, one spare |
| D span snap pin | 2 | joint D: one installed, one spare |
| E span snap pin | 2 | joint E: one installed, one spare |
| Short snap pin | 5 | joints C, F, G and H: four installed, one spare |
| loose collars or shims | 0 | none needed: every tier gap is set by an integral standoff hub |
| assembly preview STL | 1 | inspection-only CAD arrangement, not a print plate |

Snap-pin counts by pin type (the names printed in `cad/dimensions.json`):

| Pin type | Count |
|---|---:|
| A long | 2 |
| B base | 2 |
| D span | 2 |
| E span | 2 |
| Short | 5 |

That is 13 snap pins in total, 8 installed and 5 spares, and 0 loose spacers. The three links pivoted at A have rigid ray extensions reaching the degree scale. The extensions do not change the active pivot lengths AH = 9 mm, AF = 18 mm, or AC = 36 mm; they only make the three directions readable.

## Step 3 — Generate the CAD locally

From the repository root:

```sh
python3 cad/generate_trisector.py
```

The script uses only the Python standard library. It runs the kinematic, interference, support and assembly audits first and writes nothing if any of them fails. It then writes binary STL files and `cad/dimensions.json`. No network access or package installation is required.

Generated print-oriented files:

1. `cad/kempe_trisector_baseplate.stl`
2. `cad/kempe_trisector_links_print_plate.stl`
3. `cad/kempe_trisector_pins_print_plate.stl`

Generated inspection-only file:

- `cad/kempe_trisector_assembly_preview.stl` — every part at its assembled position; do not print this as one object.

## Step 4 — Inspect the interactive geometry proof

Open `index.html` in a local browser. The page is self-contained and does not use a CDN or network request.

Judge-friendly sequence:

1. Select **Run 30 s judge demo**.
2. Watch θ move smoothly through the designed 15°–135° operating sweep and back.
3. Observe that ∠BAC, ∠CAF, and ∠FAH remain numerically equal; the status line shows the three measured gaps next to θ/3.
4. Note the maximum angle residual readout; the ideal double-precision closure is roundoff-scale and the audit requirement is below 10⁻¹² degree.
5. Use **Cancel demo** to stop early or **Run 30 s judge demo** again to replay.
6. Use **Export SVG** if a local vector snapshot is needed.

## Step 5 — How the joints are built

Each joint has three parts: a standoff hub, the two links it separates, and a flush snap pin.

- The **lower link** carries an integral **standoff hub** around its bore. The hub is the boss extended upward, and its height is exactly the distance to the underside of the link it carries.
- The **upper link** rests on the hub.
- A **flush snap pin** is inserted from above. Its flange sits in a counterbore in the upper link's top face and its snap ridge catches a counterbore in the lower link's bottom face, so the pin is recessed at both ends and never leaves the Z range of the two elements it joins.

The tier stack is:

| Tier | Z range (mm) | Links |
|---:|---|---|
| 0 | 5.0–8.0 | AH input ray, DB |
| 1 | 8.6–11.6 | HG |
| 2 | 12.2–15.2 | FE |
| 3 | 15.8–18.8 | AF ray |
| 4 | 19.4–22.4 | CD |
| 5 | 23.0–26.0 | AC ray |

The base plate occupies 0 to 4.0 mm and carries 1.0 mm standoff collars at A and B, a guide rib under the AH input ray's inner boss, a guide rib that follows the DB link's moving end, and a standoff pier that carries the AF ray at A.

Per-joint bill of materials. Every pin is inserted from above with its flange as the visible cap.

| Joint | Upper element | Lower element | Standoff | Pin type | Pin length |
|---|---|---|---:|---|---:|
| A | AC ray | base | collar 1.0 mm, pier, AF hub 4.2 mm | A long | 25.8 |
| B | DB | base | collar 1.0 mm | B base | 7.8 |
| C | AC ray | CD | CD hub 0.6 mm | Short | 6.4 |
| D | CD | DB | DB hub 11.4 mm | D span | 17.2 |
| E | CD | FE | FE hub 4.2 mm | E span | 10.0 |
| F | AF ray | FE | FE hub 0.6 mm | Short | 6.4 |
| G | FE | HG | HG hub 0.6 mm | Short | 6.4 |
| H | HG | AH ray | AH hub 0.6 mm | Short | 6.4 |

Pin lengths are in millimetres and are derived from each joint's own stack: 0.8 mm flange + retained stack + 0.2 mm axial play + 1.75 mm tip. The snap ridge and counterbore seat are shallow conical transitions rather than horizontal underside shelves, so the five pin types print on one plate without support; a pin of the wrong length will not sit flush and should not be forced.

## Step 6 — Intended print layout (not yet physically validated)

Nominal design intent only:

- Print the base plate flat, broad face down; the collars, guide ribs and standoff pier rise from its top face and need no support.
- Print all seven links flat, broad face down; the standoff hubs rise from the top face and need no support.
- Print pins upright on their flange faces.
- Do not use supports.
- Do not scale the files.
- Suggested starting material: PETG for the compliant pins, PLA or PETG for the links and base.
- Suggested starting settings: 0.4 mm nozzle, 0.2 mm layers, four perimeters, 40% infill, 3 mm brim.

The base plate is 170 × 130 mm, so it fits a 180 × 180 mm bed together with the 3 mm brim (176 × 136 mm).

These are not reported results. A first physical prototype should be treated as a tolerance experiment.

## Step 7 — Intended assembly order

The order below was checked digitally at every pose of the sweep: each link can be lowered onto its supports and each pin inserted from above without striking an installed part. Posing the linkage near θ = 75° makes handling easiest, but any pose in the 15°–135° range works.

1. Place the base plate on the table with the scale readable.
2. Lower **DB** onto the B standoff collar, with its moving end over the curved guide rib. Insert the **B base pin** at B.
3. Lower the **AH input ray** onto the A collar, with its inner boss over the short guide arc.
4. Lower **HG** onto the AH ray's hub at H. Insert a **Short pin** at H.
5. Lower **FE** onto HG's hub at G. Insert a **Short pin** at G.
6. Lower the **AF ray** onto FE's hub at F and onto the standoff pier at A. Insert a **Short pin** at F.
7. Lower **CD** onto DB's tall hub at D and FE's hub at E. Insert the **D span pin** at D and the **E span pin** at E.
8. Lower the **AC ray** onto CD's hub at C and the AF ray's hub at A. Insert a **Short pin** at C.
9. Insert the **A long pin** at A, through the AC ray, the AF ray, the AH ray and the base collar.
10. Confirm that every joint rotates freely by hand before attempting a full sweep.
11. Keep the mechanism on the documented crossed contraparallelogram branch. If a cell is assembled into the non-crossed parallelogram branch, disassemble and reassemble rather than forcing it through a singular position.

AF is seated before CD on purpose: below about 37° the AF ray's footprint overlaps CD's C-boss, but CD can always be lowered past AF because CD sits above it.

These instructions are a design draft, not a report of a completed assembly.

## Step 8 — How to read an angle

1. Look from directly above the AH input ray's pointed tip and align its recessed centreline groove with the desired input angle θ on the degree scale.
2. The AF ray should read 2θ/3 from the fixed AB baseline, and the AC ray should read θ/3. Both sit higher above the scale than the AH ray, so read them from directly above as well to avoid parallax, or use a camera held overhead.
3. Equivalently, the three adjacent openings ∠BAC, ∠CAF, and ∠FAH are equal.

Each pivot has a nominal 0.64 mm diametral clearance, so a short link can swing a few degrees of play: take up the play in one direction before reading, or average readings taken from both sides.

In a physical build, backlash, hole clearance, print shrinkage, friction, and branch instability can create visible error. Those effects are not represented as physical measurements here.

## Step 9 — Verification evidence already present

The deterministic digital audit reports:

- 1,201 poses over 15°–135°;
- a raw double-precision closure residual below 10⁻¹² degree (about 3 × 10⁻¹³ degree; the tracked JSON stores the value rounded to the bound because the last digits differ between computers);
- a hardware-level interference sweep over links, standoff hubs, pins and base features: 0 violations over 1,603,335 pair checks with a 0.30 mm required clearance;
- a 0.6 mm minimum vertical gap between adjacent tiers and a 1.0 mm gap between the plate and the lowest links, both set by printed geometry rather than loose shims;
- 0.64 mm diametral pin/bore running clearance (0.32 mm radial) and a 1.6 mm minimum wall around every bore;
- watertight, positive-volume binary STL output with every printed part seated at z = 0;
- all artifacts within 180 × 180 mm, including the base plate with its 3 mm brim.

These are computational geometry results, not physical measurements.

## Step 10 — Safety and practical cautions

- Snap-fit pins may crack if forced, especially in brittle material.
- Small printed parts are choking hazards.
- Do not use the demonstrator as a precision metrology instrument without independent calibration.
- Contraparallelograms have assembly-mode instability. Never force the linkage through a flat or singular configuration.

## Step 11 — Remaining work before any real submission

Before a genuine contest entry, a builder should:

1. print all parts and record actual print settings;
2. measure bore, hub and pin dimensions with calibrated tools;
3. document fit iterations honestly, including the snap retention of each pin type;
4. photograph every assembly stage;
5. film a real 30-second motion demonstration;
6. compare the physical scale readings with a protractor or calibrated angle reference;
7. revise this worksheet so every physical claim is tied to observed evidence.

No such physical evidence is claimed in the current draft.
