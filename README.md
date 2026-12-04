# KempeTrisectorLab

**Exact Mechanical Angle-Trisection Linkage CAD Kit** — a zero-dependency, local-only design-and-verification package for a printable demonstrator of Alfred Bray Kempe's 1875 nested-contraparallelogram angle trisector.

This repository is a **CAD-render-only study**. It has **not** been physically printed, assembled, measured, photographed, submitted, registered, deployed, or entered anywhere. Every printability statement is a nominal design intention that still requires independent physical validation.

## What is included

- `cad/generate_trisector.py` — parametric Python standard-library generator for watertight binary STL files.
- `cad/trisector_reference.scad` — readable parametric OpenSCAD reference model.
- `index.html` — offline HTML5/Canvas interactive geometry studio with a 30-second judge demo, cancellation/replay, exactness readouts, and SVG export.
- `tests/test_suite.py` — deterministic `python3 -m unittest` verification suite.
- `INSTRUCTABLES_WORKSHEET.md` — honest draft worksheet for the Instructables “Made with Math” format.

No runtime dependency is downloaded, installed, embedded from a CDN, or required beyond a Python 3 standard library and a modern local browser for the optional interactive page.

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

## Quick start

From the repository root:

```sh
python3 cad/generate_trisector.py
python3 -m unittest
```

Optional interactive studio: open `index.html` directly in a local browser. It performs no network access. The OpenSCAD file is a reference model and is not required for STL generation.

## Generated STL artifacts

All coordinates are millimetres. All generated artifacts fit within a 180 × 180 mm nominal bed envelope and have positive signed volume. The current deterministic generation metrics are:

| STL | Triangles | Bytes | Signed volume (mm³) | XY footprint (mm) | Z range (mm) |
|---|---:|---:|---:|---:|---:|
| `cad/kempe_trisector_baseplate.stl` | 2,788 | 139,484 | 97,450.126 | 175.000 × 140.000 | 0–4 |
| `cad/kempe_trisector_links_print_plate.stl` | 5,980 | 299,084 | 13,915.073 | 84.000 × 114.000 | 0–3 |
| `cad/kempe_trisector_snap_pins_print_plate.stl` | 32,768 | 1,638,484 | 5,198.226 | 78.250 × 68.250 | 0–30 |
| `cad/kempe_trisector_z_tier_assembly_preview.stl` | 8,768 | 438,484 | 111,365.199 | 175.000 × 140.000 | 0–28 |

The assembly-preview STL is **not** a print plate. It suspends the seven moving links in their intended z tiers so the mechanism can be inspected in a CAD viewer. Print the flat plates instead.

## Verification summary

The generator and independent test suite check:

- exact trisection residual below `1e-12` degree across 1,201 samples from 15° through 135°;
- rigid-link closure and collinear intermediate-pivot constraints;
- seven distinct z tiers with 0 collision violations across 25,221 link-pair samples;
- minimum vertical link-to-link air gap of 0.40 mm;
- snap-pin shaft/bore radial clearance of 0.32 mm, above the required 0.30 mm minimum;
- binary STL byte structure, positive volume, closed manifold edge pairing, and bed fit;
- offline-browser hygiene and absence of CDN/external dependencies;
- documentation honesty, including no fabricated physical print claims and no hardcoded local paths.

## Print-intent notes (not physical results)

These are design-intent starting points only, not verified instructions or claims:

- base plate and links broad-face-down, no support;
- pins upright on flange faces, no support;
- PETG is suggested for compliant slotted snap pins; PLA is suggested for rigid links/base;
- 0.4 mm nozzle, 0.2 mm layer height, four perimeters, 40% infill, 3 mm brim;
- do not scale the STL files because bore compensation and tier spacing are dimensional features.

A physical prototype may require tuning for printer calibration, material, humidity, and snap-fit tolerance. Do not force a pin if the fit is tight.

## Constructibility context

Wantzel's 1837 theorem concerns only straightedge-and-compass constructions. It does not prohibit exact mechanisms outside that instrument class. Kempe's linkage uses rigid bars and revolute joints—additional algebraic constraints—and therefore does not contradict Wantzel. The interactive page explains this distinction in more detail.

## Local-only boundary

This project intentionally does **not** include scripts or instructions to push, deploy, register, submit, or transmit anything. Git history, if initialized locally, is local-only unless a user independently chooses otherwise.

## License

MIT; see `LICENSE`.
