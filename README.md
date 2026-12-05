# KempeTrisectorLab

**Exact Mechanical Angle-Trisection Linkage CAD Kit** — a zero-dependency, local-only design-and-verification package for a printable demonstrator of Alfred Bray Kempe's 1875 nested-contraparallelogram angle trisector.

This repository is a **CAD-render-only study**. It has **not** been physically printed, assembled, measured, photographed, submitted, registered, or entered anywhere. Every printability statement is a nominal design intention that still requires independent physical validation.

## What is included

- `cad/generate_trisector.py` — parametric Python standard-library generator for watertight binary STL files; it also runs the kinematic, interference, support and assembly audits and refuses to write artifacts if any of them fails.
- `cad/trisector_reference.scad` — readable parametric OpenSCAD reference model of the same architecture.
- `index.html` — offline HTML5/Canvas interactive geometry studio with a 30-second judge demo, cancellation/replay, live exactness readouts, the tier stack, and SVG export.
- `tests/test_suite.py` — deterministic `python3 -m unittest` verification suite with an independent 3D interference model.
- `INSTRUCTABLES_WORKSHEET.md` — honest draft worksheet for the Instructables “Made with Math” format.

No runtime dependency is downloaded, installed, embedded from a CDN, or required beyond a Python 3 standard library and a modern local browser for the optional interactive page. If `node` is on the `PATH`, the test suite also executes the studio's JavaScript; otherwise that one check is skipped.

## Exact linkage geometry

The normalized characteristic length cascade is:

```text
1 : r : r² : r³  with r = 2
```

With `u = 9 mm`, the manufactured center distances are:

```text
u   =  9 mm   AH = FG
ru  = 18 mm   AF = CE = HG
r²u = 36 mm   AC = BD = FE
r³u = 72 mm   AB = CD
```

The three nested crossed cells share the exact side cascade:

```text
outer:  AB = CD = r³u,  AC = BD = r²u
middle: AC = FE = r²u,  AF = CE = ru
inner:  AF = HG = ru,   AH = FG = u
```

Thus the short side of each larger cell is the long side of the next smaller cell. Similar contraparallelograms copy the same opening angle twice:

```text
∠BAC = ∠CAF = ∠FAH = θ/3
```

where `θ = ∠HAB` is the input angle. The designed operational sweep is **15° to 135°** on the documented crossed-link branch.

## Joint architecture

The printable mechanism is a stack of flat links in six horizontal tiers. Each moving joint is built the same way:

1. The **lower link** carries an **integral standoff hub** around its bore. The hub is the boss extended upward; its height is exactly the distance to the underside of the link it carries.
2. The **upper link** rests on that hub.
3. A **flush snap pin** is inserted from above. Its flange sits in a counterbore in the upper link's top face and its snap ridge catches a counterbore in the lower link's bottom face, so the pin is recessed at both ends.

Because no pin hardware ever leaves the Z range of the two elements it joins, pins cannot strike links that pass over a joint. Because every tier gap is set by a printed hub, there are **no loose shims or collars**. The base plate carries 1 mm standoff collars under the two lowest links, a guide rib under the AH input ray's inner boss, a guide rib that follows the DB link's moving end, and a standoff pier that carries the AF ray's hub end.

| Tier | Z range (mm) | Links |
|---:|---|---|
| base | 0–4.0 (collars and ribs to 5.0, pier to 15.8) | fixed link AB |
| 0 | 5.0–8.0 | AH input ray, DB |
| 1 | 8.6–11.6 | HG |
| 2 | 12.2–15.2 | FE |
| 3 | 15.8–18.8 | AF ray |
| 4 | 19.4–22.4 | CD |
| 5 | 23.0–26.0 | AC ray |

DB is the only link that shares a tier; it never comes within 19 mm of the AH ray. The AH input ray sits lowest, 1 mm above the plate, where it reads the degree scale with minimal parallax.

| Joint | Upper element | Lower element | Standoff | Pin type | Pin length |
|---|---|---|---:|---|---:|
| A | AC ray | base | collar 1.0 mm, pier, AF hub 4.2 mm | A long | 25.8 mm |
| B | DB | base | collar 1.0 mm | B base | 7.8 mm |
| C | AC ray | CD | CD hub 0.6 mm | Short | 6.4 mm |
| D | CD | DB | DB hub 11.4 mm | D span | 17.2 mm |
| E | CD | FE | FE hub 4.2 mm | E span | 10.0 mm |
| F | AF ray | FE | FE hub 0.6 mm | Short | 6.4 mm |
| G | FE | HG | HG hub 0.6 mm | Short | 6.4 mm |
| H | HG | AH ray | AH hub 0.6 mm | Short | 6.4 mm |

Each pin's length is derived from its own stack: flange 0.8 mm + retained stack + 0.2 mm axial play + 1.75 mm tip region. The snap ridge and its mating counterbore seat use 1.0 mm conical transitions below 43 degrees from vertical so the print plates need no support. Minimum wall thickness around any bore, counterbore or hub is 1.6 mm.

## Quick start

From the repository root:

```sh
python3 cad/generate_trisector.py
python3 -m unittest
```

The generator writes into `cad/` by default; `--out DIRECTORY` writes elsewhere. The test suite only ever runs the generator into a temporary directory, so running the tests never modifies a tracked file.

Optional interactive studio: open `index.html` directly in a local browser. It performs no network access. The OpenSCAD file is a reference model and is not required for STL generation.

## Generated STL artifacts

All coordinates are millimetres. All print plates fit within a 180 × 180 mm nominal bed envelope, have positive signed volume, closed oriented manifold edges, no zero-area triangles after float32 storage, and every printed part seated at `z = 0`. The current deterministic generation metrics are:

| STL | Triangles | Bytes | Signed volume (mm³) | XY footprint (mm) | Z range (mm) |
|---|---:|---:|---:|---:|---|
| `cad/kempe_trisector_baseplate.stl` | 4,780 | 239,084 | 88,056.219 | 170.000 × 130.000 | 0–15.8 |
| `cad/kempe_trisector_links_print_plate.stl` | 16,412 | 820,684 | 7,432.037 | 85.200 × 118.400 | 0–14.4 |
| `cad/kempe_trisector_pins_print_plate.stl` | 29,952 | 1,497,684 | 2,427.176 | 72.600 × 17.600 | 0–25.8 |
| `cad/kempe_trisector_assembly_preview.stl` | 39,624 | 1,981,284 | 96,845.846 | 170.000 × 130.000 | 0–26 |

The base plate measures 170 × 130 mm, so it still fits a 180 × 180 mm bed together with the suggested 3 mm brim (176 × 136 mm). The assembly-preview STL is **not** a print plate. It places the base, all seven links with their hubs and all eight pins at their assembled positions so the mechanism can be inspected in a CAD viewer. Print the flat plates instead.

## Verification summary

The generator refuses to produce artifacts unless every audit passes, and an independent test suite re-derives the key results without importing the generator:

- exact trisection: the raw double-precision closure residual is asserted below `1e-12` degree at 1,201 poses from 15° through 135° (it is about `3e-13` degree); rigid-link closure and collinear intermediate-pivot constraints hold to `1e-9` mm;
- **hardware-level interference sweep**: every link, standoff hub, pin section and base feature is tested against every solid it is not joined to, in Z and in plan, at 1,201 poses — **0 violations over 1,603,335 pair checks** (190 solids, 1,335 pairs that share a Z range), with a required clearance of 0.30 mm;
- smallest planar gap between solids that share a Z range: 3.27 mm to a foreign link (the E standoff hub under the AF ray's pointer), 1.30 mm from the A pin shank to the HG boss it passes, 12.84 mm between the two links that share tier 0; the 0.50 mm entries are a pin section sitting inside a counterbore of its own link;
- smallest vertical gap between solids that overlap in plan: 0.60 mm (the tier gap); the base gap is 1.0 mm;
- every pin is seated flush: its lowest point is 0.1 mm above the bottom face of the element it retains, and its flange stays 0.1 mm below the top face of the link it caps;
- every designed resting support stays engaged over the whole sweep (the DB guide rib remains 3.9–4.9 mm from D, inside the flat bottom annulus of the DB boss);
- the 15-step assembly order is feasible at every pose in the sweep: each link can be lowered onto its supports and each pin inserted from above without striking an installed part;
- the detector is proven non-vacuous: the test suite plants four deliberate defects (a pin reaching through an occupied tier, hardware protruding above a link, a same-tier overlap, an obstacle under the input ray) and requires each to be reported;
- binary STL byte structure, positive volume, closed manifold edges, float32 degeneracy, bed fit, and byte-identical regeneration;
- the committed STL and JSON files are byte-identical to a fresh generation, and running the suite changes no tracked file;
- the studio's own JavaScript is executed in Node: its live closure stays below `1e-12` degree and the 30-second demo eases 15° → 135° → 15° on schedule;
- offline-browser hygiene and absence of CDN/external dependencies;
- documentation honesty, including no fabricated physical print claims and no hardcoded local paths.

## Print-intent notes (not physical results)

These are design-intent starting points only, not verified instructions or claims:

- base plate and links broad-face-down, no support; the standoff hubs and the base pier print as short upright tubes;
- pins upright on their flange faces, no support;
- PETG is suggested for the compliant snap pins; PLA or PETG for the links and base;
- 0.4 mm nozzle, 0.2 mm layer height, four perimeters, 40% infill, 3 mm brim;
- do not scale the STL files because bore compensation, counterbores and tier spacing are dimensional features.

A physical prototype may require tuning for printer calibration, material, humidity, and snap-fit tolerance. Do not force a pin if the fit is tight.

## Reading an angle

The AH input ray carries a recessed centreline groove and a pointed tip that reaches past the 62 mm tick radius, 1 mm above the scale. Read θ with your eye directly above the pointer tip, then check that the AF and AC rays read 2θ/3 and θ/3. The nominal 0.64 mm diametral pivot clearance lets each short link swing by a few degrees of play, so take up the play in one direction (push the rays gently toward increasing angle) before reading, or average readings taken from both sides.

## Constructibility context

Wantzel's 1837 theorem concerns only straightedge-and-compass constructions. It does not prohibit exact mechanisms outside that instrument class. Kempe's linkage uses rigid bars and revolute joints—additional algebraic constraints—and therefore does not contradict Wantzel. The interactive page explains this distinction in more detail.

## Publication status

This project intentionally does **not** include scripts or instructions to push, deploy, register, submit, or transmit anything. The repository is public on GitHub and the interactive studio is live at <https://aariv.xyz/kempe-trisector-lab/>. What is published is software and CAD data only; the design itself has not been submitted, registered, or entered anywhere.

## License

MIT; see `LICENSE`.
