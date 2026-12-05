"""Deterministic verification suite for KempeTrisectorLab.

Everything uses the Python standard library.  The suite independently checks
Kempe's nested-contraparallelogram closure, exact angle trisection, a
hardware-level 3D interference sweep (links, standoff hubs, snap pins and base
features), flush pin seating, binary STL topology, reproducibility, offline
browser hygiene, OpenSCAD metadata, and honesty of the documentation.  It uses
no network access and never pushes, deploys, registers, or submits anything.

The generator is only ever run into a temporary directory, so running the
tests never modifies a tracked file.
"""

from __future__ import print_function

import hashlib
import html.parser
import itertools
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CAD = ROOT / 'cad'

# Independent copies of the nominal dimensions.  Duplicating them here is
# deliberate: accidental generator drift should fail the tests rather than be
# silently approved by importing the implementation.
RATIO_R = 2.0
UNIT_MM = 9.0
L0 = UNIT_MM
L1 = RATIO_R * UNIT_MM
L2 = RATIO_R * RATIO_R * UNIT_MM
L3 = RATIO_R * RATIO_R * RATIO_R * UNIT_MM
SWEEP_MIN = 15.0
SWEEP_MAX = 135.0
SAMPLES = 1201
POINTER_TIP = 64.0

LINK_T = 3.0
TIER_GAP = 0.6
PITCH = LINK_T + TIER_GAP
BASE_T = 4.0
BASE_GAP = 1.0
MIN_CLEARANCE = 0.30

PIN_R = 2.5
BORE_R = 2.82
BOSS_R = 5.2
HUB_R = 4.6
AF_A_BOSS_R = 8.0
FLANGE_R = 3.3
FLANGE_T = 0.8
CB_R = 3.6
FLANGE_CB_DEPTH = 0.9
RIDGE_R = 3.12
RIDGE_CB_DEPTH = 2.05
RIDGE_CATCH_RAMP = 1.0
RIDGE_EXIT_RAMP = 0.25
RIDGE_BAND = 0.35
RIDGE_REGION = RIDGE_CATCH_RAMP + RIDGE_BAND + RIDGE_EXIT_RAMP + 0.15
PLAY = 0.2

BASE_W = 170.0
BASE_H = 130.0
ORIGIN = (52.0, 56.0)
COLLAR_R = 5.2
AH_RIB = (12.95, 13.9)
DB_RIB_OFFSET = 4.4
DB_RIB_HALF = 0.5
PIER = (5.7, 7.6, 244.0, 266.0)

TIER_OF = {'ah_ray': 0, 'db': 0, 'hg': 1, 'fe': 2, 'af_ray': 3, 'cd': 4, 'ac_ray': 5}
EXPECTED_JOINTS = {
    'A': ('ac_ray', 'base'), 'B': ('db', 'base'), 'C': ('ac_ray', 'cd'), 'D': ('cd', 'db'),
    'E': ('cd', 'fe'), 'F': ('af_ray', 'fe'), 'G': ('fe', 'hg'), 'H': ('hg', 'ah_ray'),
}
# Local-x capsules (x_a, x_b, radius) for each link; joints sit at exact lengths.
CAPSULES = {
    'ah_ray': [(0, 0, BOSS_R), (L0, L0, BOSS_R), (L0, 20, 2.4), (20, 32, 2.0), (32, 44, 1.7), (44, POINTER_TIP, 1.4), (58, POINTER_TIP, 1.2)],
    'af_ray': [(0, 0, AF_A_BOSS_R), (L1, L1, BOSS_R), (0, L1, 3.0), (L1, 28, 2.4), (28, 38, 2.0), (38, 48, 1.7), (48, POINTER_TIP, 1.4), (58, POINTER_TIP, 1.2)],
    'ac_ray': [(0, 0, BOSS_R), (L2, L2, BOSS_R), (0, L2, 3.0), (L2, 46, 2.4), (46, 54, 1.8), (54, POINTER_TIP, 1.4), (58, POINTER_TIP, 1.2)],
    'hg': [(0, 0, BOSS_R), (L1, L1, BOSS_R), (0, L1, 3.0)],
    'fe': [(0, 0, BOSS_R), (L0, L0, BOSS_R), (L2, L2, BOSS_R), (0, L2, 3.0)],
    'cd': [(0, 0, BOSS_R), (L1, L1, BOSS_R), (L3, L3, BOSS_R), (0, L3, 3.0)],
    'db': [(0, 0, BOSS_R), (L2, L2, BOSS_R), (0, L2, 3.0)],
}
BORE_X = {
    'ah_ray': {'A': 0.0, 'H': L0}, 'db': {'D': 0.0, 'B': L2}, 'hg': {'H': 0.0, 'G': L1},
    'fe': {'F': 0.0, 'G': L0, 'E': L2}, 'af_ray': {'A': 0.0, 'F': L1},
    'cd': {'C': 0.0, 'E': L1, 'D': L3}, 'ac_ray': {'A': 0.0, 'C': L2},
}
STL_NAMES = (
    'kempe_trisector_baseplate.stl',
    'kempe_trisector_links_print_plate.stl',
    'kempe_trisector_pins_print_plate.stl',
    'kempe_trisector_assembly_preview.stl',
)


def generate_artifacts(target_dir):
    command = [sys.executable, str(CAD / 'generate_trisector.py'), '--out', str(target_dir)]
    result = subprocess.run(
        command,
        cwd=str(ROOT),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
    )
    if result.returncode != 0:
        raise RuntimeError(
            'CAD generator failed\nSTDOUT:\n%s\nSTDERR:\n%s' % (result.stdout, result.stderr))
    return result


def tracked_file_hashes():
    tracked = subprocess.run(['git', 'ls-files', '-z'], cwd=str(ROOT), stdout=subprocess.PIPE).stdout
    names = [name.decode() for name in tracked.split(b'\x00') if name]
    return {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in names if (ROOT / name).is_file()}


TRACKED_BEFORE = tracked_file_hashes()
GENERATION_DIR = Path(tempfile.mkdtemp(prefix='kempe-trisector-tests-'))
GENERATION_RESULT = generate_artifacts(GENERATION_DIR)
DIMENSIONS = json.loads((GENERATION_DIR / 'dimensions.json').read_text(encoding='ascii'))
TRACKED_AFTER = tracked_file_hashes()


def atexit_cleanup():
    shutil.rmtree(str(GENERATION_DIR), ignore_errors=True)


import atexit
atexit.register(atexit_cleanup)


# ---------------------------------------------------------------------------
# Independent planar geometry
# ---------------------------------------------------------------------------

def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def polar_deg(point):
    return math.degrees(math.atan2(point[1], point[0])) % 360.0


def circle_intersections(center0, radius0, center1, radius1):
    dx = center1[0] - center0[0]
    dy = center1[1] - center0[1]
    separation = math.hypot(dx, dy)
    along = (separation * separation + radius0 * radius0 - radius1 * radius1) / (2.0 * separation)
    height_sq = radius0 * radius0 - along * along
    if height_sq < -1.0e-9:
        raise AssertionError('independent circle closure impossible')
    height = math.sqrt(max(0.0, height_sq))
    ux = dx / separation
    uy = dy / separation
    nx = -uy
    ny = ux
    mx = center0[0] + along * ux
    my = center0[1] + along * uy
    return [
        (mx + height * nx, my + height * ny),
        (mx - height * nx, my - height * ny),
    ]


def independent_pose(theta_deg):
    beta_deg = theta_deg / 3.0
    beta = math.radians(beta_deg)
    A = (0.0, 0.0)
    B = (L3, 0.0)
    C = (L2 * math.cos(beta), L2 * math.sin(beta))
    D = min(circle_intersections(C, L3, B, L2), key=lambda point: point[1])
    e_fraction = L1 / L3
    E = (C[0] + e_fraction * (D[0] - C[0]), C[1] + e_fraction * (D[1] - C[1]))
    F = min(circle_intersections(A, L1, E, L2), key=polar_deg)
    g_fraction = L0 / L2
    G = (F[0] + g_fraction * (E[0] - F[0]), F[1] + g_fraction * (E[1] - F[1]))
    H = min(circle_intersections(A, L0, G, L1), key=polar_deg)
    angle_c = polar_deg(C)
    angle_f = polar_deg(F)
    angle_h = polar_deg(H)
    length_errors = {
        'AB': abs(distance(A, B) - L3), 'AC': abs(distance(A, C) - L2), 'CD': abs(distance(C, D) - L3),
        'DB': abs(distance(D, B) - L2), 'CE': abs(distance(C, E) - L1), 'AF': abs(distance(A, F) - L1),
        'FE': abs(distance(F, E) - L2), 'FG': abs(distance(F, G) - L0), 'AH': abs(distance(A, H) - L0),
        'HG': abs(distance(H, G) - L1),
    }
    residuals = {
        'angle_c': abs(angle_c - beta_deg),
        'angle_f': abs(angle_f - 2.0 * beta_deg),
        'angle_h': abs(angle_h - 3.0 * beta_deg),
        'gap equality 1': abs(angle_c - (angle_f - angle_c)),
        'gap equality 2': abs((angle_f - angle_c) - (angle_h - angle_f)),
    }
    return {
        'theta': theta_deg, 'beta': beta_deg, 'A': A, 'B': B, 'C': C, 'D': D, 'E': E, 'F': F, 'G': G, 'H': H,
        'angle_c': angle_c, 'angle_f': angle_f, 'angle_h': angle_h,
        'gap1': angle_c, 'gap2': angle_f - angle_c, 'gap3': angle_h - angle_f,
        'length_errors': length_errors, 'max_length_error': max(length_errors.values()),
        'residuals': residuals, 'max_residual': max(residuals.values()),
    }


def sweep_thetas(samples=SAMPLES):
    return [SWEEP_MIN + (SWEEP_MAX - SWEEP_MIN) * index / (samples - 1) for index in range(samples)]


def sweep_poses(samples=SAMPLES):
    return [independent_pose(theta) for theta in sweep_thetas(samples)]


def collinearity_error(a, b, c):
    cross = (c[0] - a[0]) * (b[1] - a[1]) - (c[1] - a[1]) * (b[0] - a[0])
    return abs(cross) / distance(a, c)


# ---------------------------------------------------------------------------
# Independent 3D interference model
# ---------------------------------------------------------------------------

def tier_bottom(tier):
    return BASE_T + BASE_GAP + tier * PITCH


def tier_top(tier):
    return tier_bottom(tier) + LINK_T


def plate_point(point):
    return (ORIGIN[0] + point[0], ORIGIN[1] + point[1])


def point_segment_distance(point, start, end):
    vx = end[0] - start[0]
    vy = end[1] - start[1]
    wx = point[0] - start[0]
    wy = point[1] - start[1]
    denominator = vx * vx + vy * vy
    if denominator <= 0.0:
        return math.hypot(wx, wy)
    parameter = max(0.0, min(1.0, (wx * vx + wy * vy) / denominator))
    return math.hypot(wx - parameter * vx, wy - parameter * vy)


def orientation(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect(a, b, c, d):
    return orientation(a, b, c) * orientation(a, b, d) < 0.0 and orientation(c, d, a) * orientation(c, d, b) < 0.0


def segment_distance(a, b, c, d):
    if segments_intersect(a, b, c, d):
        return 0.0
    return min(point_segment_distance(a, c, d), point_segment_distance(b, c, d),
               point_segment_distance(c, a, b), point_segment_distance(d, a, b))


def point_in_polygon(point, polygon):
    inside = False
    count = len(polygon)
    for index in range(count):
        a = polygon[index]
        b = polygon[(index + 1) % count]
        if (a[1] > point[1]) != (b[1] > point[1]):
            if point[0] < a[0] + (point[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]):
                inside = not inside
    return inside


def plan_gap(first, second):
    kinds = (first['kind'], second['kind'])
    if kinds == ('circle', 'circle'):
        (x1, y1, r1), (x2, y2, r2) = first['data'], second['data']
        return math.hypot(x1 - x2, y1 - y2) - r1 - r2
    if kinds == ('capsule', 'capsule'):
        (ax, ay, bx, by, r1), (cx, cy, dx, dy, r2) = first['data'], second['data']
        return segment_distance((ax, ay), (bx, by), (cx, cy), (dx, dy)) - r1 - r2
    if kinds == ('circle', 'capsule'):
        (cx, cy, r1), (ax, ay, bx, by, r2) = first['data'], second['data']
        return point_segment_distance((cx, cy), (ax, ay), (bx, by)) - r1 - r2
    if kinds == ('capsule', 'circle'):
        (ax, ay, bx, by, r1), (cx, cy, r2) = first['data'], second['data']
        return point_segment_distance((cx, cy), (ax, ay), (bx, by)) - r1 - r2
    if kinds == ('circle', 'poly'):
        (cx, cy, r), polygon = first['data'], second['data']
        if point_in_polygon((cx, cy), polygon):
            return -r
        return min(point_segment_distance((cx, cy), polygon[i], polygon[(i + 1) % len(polygon)]) for i in range(len(polygon))) - r
    if kinds == ('poly', 'circle'):
        (cx, cy, r), polygon = second['data'], first['data']
        if point_in_polygon((cx, cy), polygon):
            return -r
        return min(point_segment_distance((cx, cy), polygon[i], polygon[(i + 1) % len(polygon)]) for i in range(len(polygon))) - r
    if kinds == ('capsule', 'poly'):
        (ax, ay, bx, by, r), polygon = first['data'], second['data']
        return _capsule_polygon_gap((ax, ay), (bx, by), r, polygon)
    if kinds == ('poly', 'capsule'):
        (ax, ay, bx, by, r), polygon = second['data'], first['data']
        return _capsule_polygon_gap((ax, ay), (bx, by), r, polygon)
    raise AssertionError('unsupported pair ' + repr(kinds))


def _capsule_polygon_gap(a, b, radius, polygon):
    count = len(polygon)
    for index in range(count):
        if segments_intersect(a, b, polygon[index], polygon[(index + 1) % count]):
            return -radius
    if point_in_polygon(a, polygon) or point_in_polygon(b, polygon):
        return -radius
    best = min(point_segment_distance(point, a, b) for point in polygon)
    for index in range(count):
        best = min(best, point_segment_distance(a, polygon[index], polygon[(index + 1) % count]))
        best = min(best, point_segment_distance(b, polygon[index], polygon[(index + 1) % count]))
    return best - radius


def z_gap(first, second):
    return max(first['z0'], second['z0']) - min(first['z1'], second['z1'])


def solid(owner, joints, kind, data, z0, z1, label, rests=None):
    return {'owner': owner, 'joints': frozenset(joints), 'kind': kind, 'data': data, 'z0': z0, 'z1': z1,
            'label': label, 'rests': rests}


def hub_height(link, joint):
    """Height of the standoff hub a lower link carries for the joint's upper link."""
    upper, lower = EXPECTED_JOINTS[joint]
    if link != lower:
        return 0.0
    upper_bottom = tier_bottom(TIER_OF[upper])
    return upper_bottom - tier_top(TIER_OF[link])


def link_solids(link, pose):
    placements = {
        'ah_ray': (pose['A'], pose['angle_h']), 'af_ray': (pose['A'], pose['angle_f']), 'ac_ray': (pose['A'], pose['angle_c']),
        'hg': (pose['H'], math.degrees(math.atan2(pose['G'][1] - pose['H'][1], pose['G'][0] - pose['H'][0]))),
        'fe': (pose['F'], math.degrees(math.atan2(pose['E'][1] - pose['F'][1], pose['E'][0] - pose['F'][0]))),
        'cd': (pose['C'], math.degrees(math.atan2(pose['D'][1] - pose['C'][1], pose['D'][0] - pose['C'][0]))),
        'db': (pose['D'], math.degrees(math.atan2(pose['B'][1] - pose['D'][1], pose['B'][0] - pose['D'][0]))),
    }
    origin, angle = placements[link]
    origin = plate_point(origin)
    ca, sa = math.cos(math.radians(angle)), math.sin(math.radians(angle))

    def world(x):
        return (origin[0] + x * ca, origin[1] + x * sa)

    z0, z1 = tier_bottom(TIER_OF[link]), tier_top(TIER_OF[link])
    solids = []
    for xa, xb, radius in CAPSULES[link]:
        joints = [joint for joint, x in BORE_X[link].items() if xa - radius - 1e-9 <= x <= xb + radius + 1e-9]
        a, b = world(xa), world(xb)
        solids.append(solid(link, joints, 'capsule', (a[0], a[1], b[0], b[1], radius), z0, z1, link + ' body'))
    # The A stack: AF carries the hub that AC rests on (base collar carries AH,
    # the base pier carries AF); every other lower link carries its hub.
    for joint, x in BORE_X[link].items():
        height = hub_height(link, joint)
        if joint == 'A' and link == 'af_ray':
            height = tier_bottom(TIER_OF['ac_ray']) - tier_top(TIER_OF['af_ray'])
        if height > 0.0:
            center = world(x)
            solids.append(solid(link, (joint,), 'circle', (center[0], center[1], HUB_R), z1, z1 + height,
                                link + ' hub ' + joint, rests='ac_ray' if joint == 'A' else EXPECTED_JOINTS[joint][0]))
    return solids


def pin_solids(joint, pose):
    upper, lower = EXPECTED_JOINTS[joint]
    upper_shoulder = tier_top(TIER_OF[upper]) - FLANGE_CB_DEPTH
    lower_ceiling = (0.0 if lower == 'base' else tier_bottom(TIER_OF[lower])) + RIDGE_CB_DEPTH
    stack = upper_shoulder - lower_ceiling
    x, y = plate_point(pose[joint]) if joint not in ('A', 'B') else (ORIGIN if joint == 'A' else (ORIGIN[0] + L3, ORIGIN[1]))
    catch = lower_ceiling - PLAY
    return [
        solid('pin', (joint,), 'circle', (x, y, FLANGE_R), upper_shoulder, upper_shoulder + FLANGE_T, joint + ' flange'),
        solid('pin', (joint,), 'circle', (x, y, PIN_R), catch, upper_shoulder, joint + ' shank'),
        solid('pin', (joint,), 'circle', (x, y, RIDGE_R), catch - RIDGE_CATCH_RAMP - RIDGE_BAND, catch - RIDGE_CATCH_RAMP, joint + ' ridge'),
        solid('pin', (joint,), 'circle', (x, y, 2.32), catch - RIDGE_REGION, catch - RIDGE_CATCH_RAMP - RIDGE_BAND, joint + ' tip'),
    ], stack


def db_rib_centerline(samples=61):
    line = []
    for theta in sweep_thetas(samples):
        pose = independent_pose(theta)
        d, b = pose['D'], pose['B']
        length = distance(d, b)
        line.append(plate_point((d[0] + DB_RIB_OFFSET * (b[0] - d[0]) / length, d[1] + DB_RIB_OFFSET * (b[1] - d[1]) / length)))
    return line


def base_solids():
    solids = [solid('base', ('A', 'B'), 'poly', [(0.0, 0.0), (BASE_W, 0.0), (BASE_W, BASE_H), (0.0, BASE_H)], 0.0, BASE_T, 'base plate')]
    b_pivot = (ORIGIN[0] + L3, ORIGIN[1])
    solids.append(solid('base', ('A',), 'circle', (ORIGIN[0], ORIGIN[1], COLLAR_R), BASE_T, BASE_T + BASE_GAP, 'A collar', rests='ah_ray'))
    solids.append(solid('base', ('B',), 'circle', (b_pivot[0], b_pivot[1], COLLAR_R), BASE_T, BASE_T + BASE_GAP, 'B collar', rests='db'))
    mid = 0.5 * (AH_RIB[0] + AH_RIB[1])
    arc = [(ORIGIN[0] + mid * math.cos(math.radians(degree)), ORIGIN[1] + mid * math.sin(math.radians(degree)))
           for degree in [10.0 + 130.0 * index / 51.0 for index in range(52)]]
    rib_radius = 0.5 * (AH_RIB[1] - AH_RIB[0])
    for index in range(len(arc) - 1):
        solids.append(solid('base', ('H',), 'capsule', (arc[index][0], arc[index][1], arc[index + 1][0], arc[index + 1][1], rib_radius),
                            BASE_T, BASE_T + BASE_GAP, 'AH guide rib', rests='ah_ray'))
    rib = db_rib_centerline()
    for index in range(len(rib) - 1):
        solids.append(solid('base', ('D',), 'capsule', (rib[index][0], rib[index][1], rib[index + 1][0], rib[index + 1][1], DB_RIB_HALF),
                            BASE_T, BASE_T + BASE_GAP, 'DB guide rib', rests='db'))
    inner, outer, start, end = PIER
    polygon = []
    for index in range(7):
        angle = math.radians(start + (end - start) * index / 6.0)
        polygon.append((ORIGIN[0] + inner * math.cos(angle), ORIGIN[1] + inner * math.sin(angle)))
    for index in range(6, -1, -1):
        angle = math.radians(start + (end - start) * index / 6.0)
        polygon.append((ORIGIN[0] + outer * math.cos(angle), ORIGIN[1] + outer * math.sin(angle)))
    solids.append(solid('base', ('A',), 'poly', polygon, BASE_T, tier_bottom(TIER_OF['af_ray']), 'AF pier', rests='af'))
    return solids


def exempt(first, second):
    if first['owner'] == second['owner']:
        return True
    if first['joints'] & second['joints']:
        return True
    return first.get('rests') == second['owner'] or second.get('rests') == first['owner']


def pose_solids(pose):
    solids = list(base_solids())
    for link in TIER_OF:
        solids.extend(link_solids(link, pose))
    for joint in EXPECTED_JOINTS:
        solids.extend(pin_solids(joint, pose)[0])
    return solids


def interference_sweep(samples, extra_solids=None):
    """Return (violations, checks, minimum foreign gap) over the sweep.

    Z ranges are pose-independent in this architecture, so the pairs that can
    interfere in Z are computed once and only their plan distance is swept.
    """
    template = pose_solids(independent_pose(SWEEP_MIN))
    if extra_solids:
        template = template + extra_solids(independent_pose(SWEEP_MIN))
    pairs = [(i, j) for i in range(len(template)) for j in range(i + 1, len(template))
             if not exempt(template[i], template[j]) and z_gap(template[i], template[j]) < MIN_CLEARANCE]
    violations = []
    checks = 0
    minimum = (float('inf'), None, None, None)
    for theta in sweep_thetas(samples):
        pose = independent_pose(theta)
        solids = pose_solids(pose)
        if extra_solids:
            solids = solids + extra_solids(pose)
        for i, j in pairs:
            gap = plan_gap(solids[i], solids[j])
            checks += 1
            if gap < minimum[0]:
                minimum = (gap, theta, solids[i]['label'], solids[j]['label'])
            if gap < MIN_CLEARANCE:
                violations.append((theta, solids[i]['label'], solids[j]['label'], gap))
    return violations, checks, minimum


# ---------------------------------------------------------------------------
# Binary STL parsing helpers
# ---------------------------------------------------------------------------

def read_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84 or (len(data) - 84) % 50 != 0:
        raise AssertionError(path.name + ' has invalid binary STL byte length')
    declared = struct.unpack('<I', data[80:84])[0]
    if declared != (len(data) - 84) // 50:
        raise AssertionError(path.name + ' triangle count does not match byte length')
    triangles = []
    offset = 84
    for _ in range(declared):
        normal = struct.unpack_from('<3f', data, offset)
        offset += 12
        vertices = []
        for _vertex in range(3):
            vertices.append(struct.unpack_from('<3f', data, offset))
            offset += 12
        attribute = struct.unpack_from('<H', data, offset)[0]
        offset += 2
        triangles.append({'normal': normal, 'vertices': vertices, 'attribute': attribute})
    return {'path': path, 'data': data, 'count': declared, 'triangles': triangles}


def sub3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def dot3(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def triangle_signed_volume(vertices):
    a, b, c = vertices
    return (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0


def stl_volume(stl):
    return sum(triangle_signed_volume(item['vertices']) for item in stl['triangles'])


def stl_bounds(stl):
    xs, ys, zs = [], [], []
    for item in stl['triangles']:
        for vertex in item['vertices']:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def connected_components(stl):
    """Union-find over shared float32 vertices; returns {root: [triangle indices]}."""
    parent = {}

    def find(item):
        while parent[item] != item:
            parent[item] = parent[parent[item]]
            item = parent[item]
        return item

    for index, item in enumerate(stl['triangles']):
        keys = [tuple(vertex) for vertex in item['vertices']]
        for key in keys:
            parent.setdefault(key, key)
        root = find(keys[0])
        for key in keys[1:]:
            other = find(key)
            if other != root:
                parent[other] = root
    components = {}
    for index, item in enumerate(stl['triangles']):
        components.setdefault(find(tuple(item['vertices'][0])), []).append(index)
    return components


# ---------------------------------------------------------------------------
# Exact kinematics
# ---------------------------------------------------------------------------

class TestExactKinematics(unittest.TestCase):
    def test_ratio_cascade_exact(self):
        self.assertEqual((L0, L1, L2, L3), (9.0, 18.0, 36.0, 72.0))
        self.assertEqual(L1 / L0, RATIO_R)
        self.assertEqual(L2 / L1, RATIO_R)
        self.assertEqual(L3 / L2, RATIO_R)
        self.assertEqual(DIMENSIONS['kempe']['ratio_r'], RATIO_R)
        self.assertEqual(DIMENSIONS['kempe']['unit_mm'], UNIT_MM)
        self.assertEqual(DIMENSIONS['kempe']['characteristic_lengths_mm'], [9.0, 18.0, 36.0, 72.0])

    def test_exact_trisection_residual_across_sweep(self):
        worst = 0.0
        worst_theta = None
        for pose in sweep_poses():
            if pose['max_residual'] > worst:
                worst = pose['max_residual']
                worst_theta = pose['theta']
        self.assertLess(worst, 1.0e-12, 'worst residual %.17g deg at theta %.12f' % (worst, worst_theta))

    def test_angle_gaps_are_equal_across_sweep(self):
        for pose in sweep_poses(241):
            expected = pose['theta'] / 3.0
            self.assertAlmostEqual(pose['gap1'], expected, places=12)
            self.assertAlmostEqual(pose['gap2'], expected, places=12)
            self.assertAlmostEqual(pose['gap3'], expected, places=12)

    def test_rigid_link_closure_across_sweep(self):
        self.assertLess(max(pose['max_length_error'] for pose in sweep_poses()), 1.0e-9)

    def test_intermediate_pivots_stay_collinear(self):
        worst = 0.0
        for pose in sweep_poses(241):
            worst = max(worst, collinearity_error(pose['C'], pose['E'], pose['D']), collinearity_error(pose['F'], pose['G'], pose['E']))
        self.assertLess(worst, 1.0e-9)

    def test_endpoint_and_mid_sweep_ray_directions(self):
        for theta in (15.0, 60.0, 135.0):
            pose = independent_pose(theta)
            self.assertAlmostEqual(pose['angle_c'], theta / 3.0, places=12)
            self.assertAlmostEqual(pose['angle_f'], 2.0 * theta / 3.0, places=12)
            self.assertAlmostEqual(pose['angle_h'], theta, places=12)

    def test_dimensions_json_residual_is_bounded_not_a_platform_literal(self):
        audit = DIMENSIONS['kempe']['audit']
        self.assertEqual(audit['sample_count'], SAMPLES)
        self.assertEqual(audit['residual_bound_deg'], 1.0e-12)
        # Stored rounded to the bound so the tracked file is platform-stable;
        # the raw value must still be below the bound (checked by the generator).
        self.assertEqual(audit['max_abs_angle_residual_deg'], round(audit['max_abs_angle_residual_deg'], 12))
        self.assertLess(audit['max_abs_angle_residual_deg'], audit['residual_bound_deg'])
        self.assertLess(audit['max_link_length_error_mm'], 1.0e-9)
        self.assertNotRegex(str(audit['max_abs_angle_residual_deg']), r'e-1[0-9]\d')


# ---------------------------------------------------------------------------
# Hardware-level interference sweep
# ---------------------------------------------------------------------------

class TestHardwareInterferenceSweep(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.violations, cls.checks, cls.minimum = interference_sweep(SAMPLES)

    def test_zero_collisions_over_full_sweep(self):
        self.assertEqual(self.violations, [], 'first violation: %r' % (self.violations[:1],))
        self.assertGreater(self.checks, 1_000_000)

    def test_sweep_is_not_vacuous(self):
        # The tightest foreign pair must be a real, named pair with a sane gap.
        gap, theta, first, second = self.minimum
        self.assertIsNotNone(first)
        self.assertGreaterEqual(gap, MIN_CLEARANCE)
        self.assertLess(gap, 2.0, 'nothing in the model comes close, so the sweep may be blind')

    def test_detector_catches_a_pin_through_an_occupied_tier(self):
        # The revision-1 defect class: a shank at F reaching down through HG's
        # tier (HG passes 0.78 mm from F at low theta) must be reported.
        def fake(pose):
            x, y = plate_point(pose['F'])
            return [solid('fake', ('F',), 'circle', (x, y, PIN_R), tier_bottom(TIER_OF['hg']), tier_top(TIER_OF['hg']), 'fake long shank')]
        violations, _checks, _minimum = interference_sweep(61, fake)
        hits = [item for item in violations if 'fake long shank' in item[1:3] and 'hg body' in item[1:3]]
        self.assertTrue(hits, violations[:3])
        self.assertLess(min(item[3] for item in hits), 0.0)

    def test_detector_catches_hardware_protruding_above_a_link(self):
        # A flange left standing above FE at G would enter AF's tier, where
        # AF's pointer passes 2.3 mm from G; it must be reported.
        def fake(pose):
            x, y = plate_point(pose['G'])
            return [solid('fake', ('G',), 'circle', (x, y, FLANGE_R), tier_top(TIER_OF['fe']), tier_top(TIER_OF['fe']) + FLANGE_T, 'fake protruding flange')]
        violations, _checks, _minimum = interference_sweep(61, fake)
        hits = [item for item in violations if 'fake protruding flange' in item[1:3] and 'af_ray body' in item[1:3]]
        self.assertTrue(hits, violations[:3])

    def test_detector_catches_same_tier_overlap(self):
        def fake(pose):
            # A disc in DB's tier placed right on top of DB's moving end.
            x, y = plate_point(pose['D'])
            return [solid('fake', (), 'circle', (x, y, 3.0), tier_bottom(0), tier_top(0), 'fake same-tier disc')]
        violations, _checks, _minimum = interference_sweep(11, fake)
        self.assertTrue(any('fake same-tier disc' in item[1:3] and 'db body' in item[1:3] for item in violations))

    def test_detector_catches_an_obstacle_under_the_input_ray(self):
        # A 1 mm post on the base 9 mm from A along AB would sit under AH's
        # H boss at theta = 15 degrees; it must be reported.
        def fake(pose):
            return [solid('fake', (), 'circle', (ORIGIN[0] + 9.0, ORIGIN[1], 1.0), BASE_T, BASE_T + BASE_GAP, 'fake post under AH')]
        violations, _checks, _minimum = interference_sweep(11, fake)
        self.assertTrue(any('fake post under AH' in item[1:3] and 'ah_ray body' in item[1:3] for item in violations), violations[:3])

    def test_key_foreign_clearances(self):
        # Re-run a short sweep and read specific tight pairs.
        template = pose_solids(independent_pose(60.0))
        wanted = {
            ('E shank', 'af_ray body'): 5.0,  # E pin passes AF's tier under its pointer
            ('fe hub E', 'af_ray body'): 3.0,  # E standoff hub rises through AF's tier
            ('A shank', 'hg body'): 1.0,      # A pin passes HG's tier beside its H boss
            ('ah_ray body', 'db body'): 12.0,  # the only same-tier pair
            ('AF pier', 'ah_ray body'): 0.4,  # pier clears AH's A boss
        }
        best = {key: float('inf') for key in wanted}
        for theta in sweep_thetas(121):
            solids = pose_solids(independent_pose(theta))
            for i in range(len(solids)):
                for j in range(i + 1, len(solids)):
                    a, b = solids[i], solids[j]
                    if exempt(a, b) or z_gap(a, b) >= MIN_CLEARANCE:
                        continue
                    key = (a['label'], b['label'])
                    alt = (b['label'], a['label'])
                    if key in best:
                        best[key] = min(best[key], plan_gap(a, b))
                    elif alt in best:
                        best[alt] = min(best[alt], plan_gap(a, b))
        for key, bound in wanted.items():
            self.assertLess(best[key], float('inf'), 'pair %r never shares a Z range' % (key,))
            self.assertGreaterEqual(best[key], bound, 'pair %r only %.3f mm apart' % (key, best[key]))

    def test_tiers_separate_every_plan_crossing_by_at_least_the_gap(self):
        # Any two non-exempt solids that overlap in plan must be separated in
        # Z by at least the tier gap (0.6 mm), except designated contacts (0).
        template = pose_solids(independent_pose(60.0))
        separated = [(i, j) for i in range(len(template)) for j in range(i + 1, len(template))
                     if not exempt(template[i], template[j]) and z_gap(template[i], template[j]) >= MIN_CLEARANCE]
        worst = float('inf')
        for theta in sweep_thetas(61):
            solids = pose_solids(independent_pose(theta))
            for i, j in separated:
                if plan_gap(solids[i], solids[j]) < 0.0:
                    worst = min(worst, z_gap(solids[i], solids[j]))
        self.assertGreaterEqual(worst, TIER_GAP - 1e-9)

    def test_generator_audit_agrees_with_independent_sweep(self):
        audit = DIMENSIONS['hardware_collision_audit']
        self.assertEqual(audit['collision_violations'], 0)
        self.assertEqual(audit['sample_count'], SAMPLES)
        self.assertEqual(audit['clearance_rule_mm'], MIN_CLEARANCE)
        self.assertGreaterEqual(audit['min_planar_gap_mm'], MIN_CLEARANCE)
        self.assertGreaterEqual(audit['min_vertical_gap_between_plan_overlapping_solids_mm']['min_vertical_gap_mm'], TIER_GAP - 1e-9)
        self.assertIn('rest', audit['exemption_rule'])


# ---------------------------------------------------------------------------
# Flush pins, standoff supports and architecture
# ---------------------------------------------------------------------------

class TestFlushPinsAndSupports(unittest.TestCase):
    def test_every_pin_is_recessed_inside_its_stack(self):
        joints = DIMENSIONS['joint_architecture']['joints']
        for joint, spec in joints.items():
            self.assertEqual(spec['pin_lowest_z_mm'], round(spec['lower_bottom_z_mm'] + RIDGE_CB_DEPTH - PLAY - RIDGE_REGION, 6), joint)
            self.assertGreaterEqual(spec['pin_lowest_z_mm'], spec['lower_bottom_z_mm'], joint + ' pin protrudes below its lower element')
            self.assertLessEqual(spec['flange_z_mm'][1], spec['flange_z_mm'][0] + FLANGE_T + 1e-9)
            self.assertAlmostEqual(spec['pin_length_mm'], FLANGE_T + spec['retained_stack_mm'] + PLAY + RIDGE_REGION, places=6)
            # The catch face sits PLAY below the counterbore ceiling; the
            # ridge band lies one ramp below the catch face.
            self.assertAlmostEqual(spec['ridge_z_mm'][1], spec['lower_counterbore_ceiling_z_mm'] - PLAY - RIDGE_CATCH_RAMP, places=6)
            self.assertAlmostEqual(spec['ridge_z_mm'][0], spec['lower_counterbore_ceiling_z_mm'] - PLAY - RIDGE_CATCH_RAMP - RIDGE_BAND, places=6)

    def test_independent_pin_stacks_match_generator(self):
        joints = DIMENSIONS['joint_architecture']['joints']
        pose = independent_pose(60.0)
        for joint in EXPECTED_JOINTS:
            _solids, stack = pin_solids(joint, pose)
            self.assertAlmostEqual(joints[joint]['retained_stack_mm'], stack, places=6, msg=joint)
            self.assertEqual((joints[joint]['upper'], joints[joint]['lower']), EXPECTED_JOINTS[joint], joint)

    def test_pin_types_and_bom_counts(self):
        counts = DIMENSIONS['pin_type_counts']
        self.assertEqual(counts, {'A_long': 2, 'B_base': 2, 'D_span': 2, 'E_span': 2, 'short': 5})
        self.assertEqual(DIMENSIONS['pin_layout'] and len(DIMENSIONS['pin_layout']), 13)
        lengths = {item['pin_type']: item['length_mm'] for item in DIMENSIONS['pin_layout']}
        self.assertEqual(lengths, {'A_long': 25.8, 'B_base': 7.8, 'D_span': 17.2, 'E_span': 10.0, 'short': 6.4})

    def test_tier_table_matches_independent_model(self):
        table = DIMENSIONS['joint_architecture']['tier_table']
        self.assertEqual(len(table), 6)
        for row in table:
            self.assertEqual(row['z_range_mm'], [round(tier_bottom(row['tier']), 6), round(tier_top(row['tier']), 6)])
            self.assertEqual(sorted(row['links']), sorted(name for name in TIER_OF if TIER_OF[name] == row['tier']))
        self.assertEqual(DIMENSIONS['joint_architecture']['tier_order']['db'], 0)
        self.assertEqual(DIMENSIONS['joint_architecture']['tier_order']['ah_ray'], 0)

    def test_walls_and_clearances(self):
        fit = DIMENSIONS['pin_fit']
        self.assertGreaterEqual(fit['minimum_wall_mm'], 1.6)
        self.assertGreaterEqual(fit['diametral_clearance_mm'], 0.30)
        self.assertAlmostEqual(fit['diametral_clearance_mm'], 2.0 * (BORE_R - PIN_R), places=12)
        self.assertGreaterEqual(BOSS_R - CB_R, 1.6)
        self.assertGreaterEqual(HUB_R - BORE_R, 1.6)
        self.assertGreaterEqual(fit['snap_ridge']['catch_beyond_bore_mm'], 0.2)
        self.assertLessEqual(fit['snap_ridge']['catch_ramp_angle_from_vertical_deg'], 43.0)
        self.assertLessEqual(fit['snap_ridge']['counterbore_cone_angle_from_vertical_deg'], 43.0)
        self.assertGreaterEqual(RIDGE_CB_DEPTH, PLAY + RIDGE_REGION + 0.05)
        self.assertGreaterEqual(DIMENSIONS['joint_architecture']['tier_gap_mm'], MIN_CLEARANCE)
        self.assertGreaterEqual(DIMENSIONS['joint_architecture']['base_to_tier0_gap_mm'], MIN_CLEARANCE)

    def test_db_guide_rib_stays_under_the_db_boss(self):
        rib = db_rib_centerline(241)
        for pose in sweep_poses(241):
            d = plate_point(pose['D'])
            nearest = min(distance(point, d) for point in rib)
            self.assertGreaterEqual(nearest - DB_RIB_HALF, CB_R + MIN_CLEARANCE - 1e-6)
            self.assertLessEqual(nearest + DB_RIB_HALF, BOSS_R - 0.2 + 1e-3)

    def test_assembly_order_is_feasible_everywhere(self):
        audit = DIMENSIONS['assembly_audit']
        self.assertEqual(audit['common_clear_theta_ranges_deg'], [[15.0, 135.0]])
        actions = [step['action'] for step in audit['steps']]
        self.assertEqual(actions, [
            'place db', 'insert B pin', 'place ah_ray', 'place hg', 'insert H pin', 'place fe', 'insert G pin',
            'place af_ray', 'insert F pin', 'place cd', 'insert D pin', 'insert E pin',
            'place ac_ray', 'insert C pin', 'insert A pin',
        ])
        for step in audit['steps']:
            self.assertEqual(step['blocked_sample_count'], 0, step['action'])

    def test_bed_envelope_holds_with_the_suggested_brim(self):
        settings = DIMENSIONS['print_settings']
        self.assertEqual(settings['brim_mm'], 3)
        self.assertLessEqual(settings['bed_envelope_with_brim_mm'][0], 180.0)
        self.assertLessEqual(settings['bed_envelope_with_brim_mm'][1], 180.0)
        self.assertEqual(settings['bed_envelope_with_brim_mm'], [BASE_W + 6.0, BASE_H + 6.0])


# ---------------------------------------------------------------------------
# STL integrity
# ---------------------------------------------------------------------------

class TestBinarySTLIntegrity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.stls = {name: read_binary_stl(CAD / name) for name in STL_NAMES}

    def test_expected_files_exist(self):
        for name in STL_NAMES:
            path = CAD / name
            self.assertTrue(path.is_file(), name + ' missing')
            self.assertGreater(path.stat().st_size, 84)
        self.assertFalse((CAD / 'kempe_trisector_z_tier_assembly_preview.stl').exists())
        self.assertFalse((CAD / 'kempe_trisector_snap_pins_print_plate.stl').exists())

    def test_binary_byte_structure_and_headers(self):
        for name, stl in self.stls.items():
            self.assertEqual(len(stl['data']), 84 + 50 * stl['count'])
            self.assertNotEqual(stl['data'][:80].strip(), b'')
            self.assertTrue(all(byte < 128 for byte in stl['data'][:80]))
            self.assertFalse(stl['data'][:5] == b'solid')
            self.assertTrue(all(item['attribute'] == 0 for item in stl['triangles']))

    def test_closed_oriented_manifold_edges(self):
        for name, stl in self.stls.items():
            undirected = {}
            directed = {}
            for item in stl['triangles']:
                vertices = item['vertices']
                for index in range(3):
                    a = vertices[index]
                    b = vertices[(index + 1) % 3]
                    key = (a, b) if a <= b else (b, a)
                    undirected[key] = undirected.get(key, 0) + 1
                    directed[(a, b)] = directed.get((a, b), 0) + 1
            bad = [edge for edge, count in undirected.items() if count != 2]
            self.assertEqual(bad, [], name + ' non-manifold edge count ' + str(len(bad)))
            for edge in directed:
                self.assertEqual(directed.get((edge[1], edge[0]), 0), 1, name + ' oriented edge mismatch')

    def test_no_degenerate_triangles_after_float32_storage(self):
        for name, stl in self.stls.items():
            for item in stl['triangles']:
                a, b, c = item['vertices']
                area = 0.5 * norm3(cross3(sub3(b, a), sub3(c, a)))
                self.assertGreater(area, 1.0e-8, name + ' has a zero-area triangle at %r' % (a,))

    def test_positive_volume(self):
        for name, stl in self.stls.items():
            self.assertGreater(stl_volume(stl), 0.0, name + ' non-positive signed volume')

    def test_bed_fit_and_nonnegative_z(self):
        for name, stl in self.stls.items():
            xb, yb, zb = stl_bounds(stl)
            self.assertLessEqual(xb[1] - xb[0], 180.0, name)
            self.assertLessEqual(yb[1] - yb[0], 180.0, name)
            self.assertGreaterEqual(zb[0], 0.0, name)

    def test_every_component_is_seated_on_the_bed(self):
        expected = {
            'kempe_trisector_baseplate.stl': 1,
            'kempe_trisector_links_print_plate.stl': 7,
            'kempe_trisector_pins_print_plate.stl': 13,
        }
        for name, count in expected.items():
            stl = self.stls[name]
            components = connected_components(stl)
            self.assertEqual(len(components), count, name)
            for indices in components.values():
                z_values = [stl['triangles'][index]['vertices'][k][2] for index in indices for k in range(3)]
                self.assertAlmostEqual(min(z_values), 0.0, places=5, msg=name + ' has a floating component')

    def test_base_plate_envelope_and_pier_height(self):
        stl = self.stls['kempe_trisector_baseplate.stl']
        xb, yb, zb = stl_bounds(stl)
        self.assertAlmostEqual(xb[1] - xb[0], BASE_W, places=4)
        self.assertAlmostEqual(yb[1] - yb[0], BASE_H, places=4)
        self.assertAlmostEqual(zb[1], tier_bottom(TIER_OF['af_ray']), places=4)

    def test_dimensions_metadata_matches_stl_files(self):
        for name, stl in self.stls.items():
            metadata = DIMENSIONS['stl_files'][name]
            xb, yb, zb = stl_bounds(stl)
            self.assertEqual(metadata['triangles'], stl['count'])
            self.assertEqual(metadata['bytes'], len(stl['data']))
            self.assertAlmostEqual(metadata['signed_volume_mm3'], stl_volume(stl), delta=0.02)
            self.assertAlmostEqual(metadata['bed_footprint_mm'][0], xb[1] - xb[0], places=4)
            self.assertAlmostEqual(metadata['bed_footprint_mm'][1], yb[1] - yb[0], places=4)
            self.assertAlmostEqual(metadata['bounds_mm']['z_mm'][0], zb[0], places=4)
            self.assertAlmostEqual(metadata['bounds_mm']['z_mm'][1], zb[1], places=4)

    def test_normals_are_finite_unit_and_oriented(self):
        for name, stl in self.stls.items():
            checked = 0
            for item in stl['triangles'][::max(1, stl['count'] // 500)]:
                vertices = item['vertices']
                normal = item['normal']
                self.assertTrue(all(math.isfinite(component) for component in normal))
                self.assertAlmostEqual(norm3(normal), 1.0, delta=2.0e-6)
                a, b, c = vertices
                recomputed = cross3(sub3(b, a), sub3(c, a))
                recomputed_length = norm3(recomputed)
                self.assertGreater(recomputed_length, 0.0)
                cosine = dot3(normal, recomputed) / recomputed_length
                self.assertGreater(cosine, 0.99999, name + ' normal points against triangle winding')
                checked += 1
            self.assertGreater(checked, 20)

    def test_vertices_are_finite(self):
        for name, stl in self.stls.items():
            for item in stl['triangles']:
                for vertex in item['vertices']:
                    self.assertTrue(all(math.isfinite(component) for component in vertex), name)

    def test_link_bores_read_from_stl_are_the_exact_pivot_lengths(self):
        # The committed link plate must carry bores at 0/18/72 (CD), 0/36 (AC,
        # DB), 0/18 (AF), 0/9 (AH), 0/9/36 (FE) and 0/18 (HG) in local x.
        stl = self.stls['kempe_trisector_links_print_plate.stl']
        layout = DIMENSIONS['link_layout']
        expected = {
            'cd': [0.0, L1, L3], 'ac_ray': [0.0, L2], 'af_ray': [0.0, L1], 'ah_ray': [0.0, L0],
            'db': [0.0, L2], 'fe': [0.0, L0, L2], 'hg': [0.0, L1],
        }
        for item in layout:
            ox, oy = item['origin_xy_mm']
            z_bottom = 0.0
            centers = []
            for want in expected[item['part']]:
                cx, cy = ox + want, oy
                # Count bottom-face vertices within 3.0 mm of the bore centre.
                near = [v for tri in stl['triangles'] for v in tri['vertices']
                        if abs(v[2] - z_bottom) < 1e-4 and 2.5 < math.hypot(v[0] - cx, v[1] - cy) < 3.7]
                self.assertGreaterEqual(len(near), 32, item['part'] + ' bore at %.1f missing' % want)
                centers.append((cx, cy))
            for first, second in itertools.combinations(centers, 2):
                self.assertGreater(distance(first, second), 8.0)

    def test_pin_plate_carries_the_five_pin_lengths(self):
        stl = self.stls['kempe_trisector_pins_print_plate.stl']
        tops = {}
        for item in DIMENSIONS['pin_layout']:
            x, y = item['center_xy_mm']
            z_values = [v[2] for tri in stl['triangles'] for v in tri['vertices'] if math.hypot(v[0] - x, v[1] - y) < 4.0]
            self.assertAlmostEqual(max(z_values), item['length_mm'], places=3, msg=item['part'])
            tops[item['pin_type']] = max(z_values)
        self.assertEqual(len(tops), 5)
        for measured, expected in zip(sorted(tops.values()), [6.4, 7.8, 10.0, 17.2, 25.8]):
            self.assertAlmostEqual(measured, expected, places=3)


# ---------------------------------------------------------------------------
# Offline interactive studio
# ---------------------------------------------------------------------------

class AssetCollector(html.parser.HTMLParser):
    def __init__(self):
        html.parser.HTMLParser.__init__(self)
        self.external = []
        self.canonical = []
        self.tags = set()
        self.ids = set()
        self.csp = ''

    def handle_starttag(self, tag, attrs):
        self.tags.add(tag)
        attrs = dict(attrs)
        if 'id' in attrs:
            self.ids.add(attrs['id'])
        if tag == 'meta' and attrs.get('http-equiv', '').lower() == 'content-security-policy':
            self.csp = attrs.get('content', '')
        for key in ('src', 'href'):
            value = attrs.get(key)
            if value and not value.startswith('#') and not value.startswith('data:'):
                if tag == 'link' and key == 'href' and attrs.get('rel') == 'canonical' and value == 'https://aariv.xyz/kempe-trisector-lab/':
                    self.canonical.append(value)
                else:
                    self.external.append((tag, key, value))


NODE_HARNESS = r"""
const fs = require('fs');
const vm = require('vm');
const html = fs.readFileSync(process.argv[2], 'utf8');
const match = html.match(/<script>([\s\S]*?)<\/script>/);
if (!match) { console.log(JSON.stringify({error: 'no inline script'})); process.exit(0); }
const elements = {};
function makeElement(id) {
  const gradientProxy = new Proxy({}, { get: (target, property) => (property === 'then' ? undefined : (() => gradientProxy)) });
  const ctxProxy = new Proxy({}, { get: (target, property) => (typeof property === 'string' && ['fillStyle','strokeStyle','lineWidth','font','textAlign','textBaseline','shadowColor','shadowBlur','shadowOffsetY','globalAlpha'].includes(property) ? target[property] : (() => ctxProxy)), set: (target, property, value) => { target[property] = value; return true; } });
  return {
    id: id, style: {}, textContent: '', innerHTML: '', value: '', checked: true, width: 1280, height: 880,
    listeners: {},
    addEventListener: function (type, handler) { this.listeners[type] = handler; },
    appendChild: function () {}, remove: function () {}, click: function () {},
    getContext: function () { return ctxProxy; },
    getBoundingClientRect: function () { return { width: 1280, height: 880 }; },
  };
}
function el(id) { if (!elements[id]) { elements[id] = makeElement(id); } return elements[id]; }
const rafQueue = [];
const sandbox = {
  console: console,
  Math: Math, Number: Number, String: String, Array: Array, Object: Object, JSON: JSON, isFinite: isFinite, Date: Date, setTimeout: function (fn) { return 0; },
  document: { getElementById: el, createElement: function () { return makeElement('created'); }, body: { appendChild: function () {} } },
  window: { addEventListener: function () {}, devicePixelRatio: 1 },
  performance: { now: function () { return 0; } },
  requestAnimationFrame: function (cb) { rafQueue.push(cb); return rafQueue.length; },
  cancelAnimationFrame: function () {},
  Blob: function () {}, URL: { createObjectURL: function () { return ''; }, revokeObjectURL: function () {} },
};
sandbox.window.document = sandbox.document;
vm.createContext(sandbox);
vm.runInContext(match[1], sandbox);
const api = sandbox.window.kempeStudio;
if (!api) { console.log(JSON.stringify({error: 'kempeStudio export missing'})); process.exit(0); }
const residuals = [];
let worstClosure = 0;
for (let i = 0; i <= 240; i += 1) {
  const theta = 15 + 120 * i / 240;
  const pose = api.solvePose(theta);
  residuals.push(pose.maxResidual);
  worstClosure = Math.max(worstClosure, pose.maxLengthError);
}
api.startDemo();
const frames = [];
while (rafQueue.length) {
  const cb = rafQueue.shift();
  const times = frames.length === 0 ? [0, 7500, 15000, 22500, 30000, 30000.5] : [30000.5];
  for (const t of times) { cb(t); frames.push({at: t, theta: api.getTheta(), status: el('demoStatus').innerHTML}); }
}
const tier = api.tierTable();
console.log(JSON.stringify({
  worstResidual: Math.max.apply(null, residuals),
  worstClosure: worstClosure,
  frames: frames,
  tierTable: tier,
  exported: Object.keys(api).sort(),
}));
"""


SOCIAL_URL = 'https://aariv.xyz/kempe-trisector-lab/'
# The only tags whose content may hold an absolute URL: this page's own
# first-party Open Graph and Twitter tags, and only at its own address.
SOCIAL_META = re.compile(r'<meta (?:property|name)="(?:og|twitter):[^"]+" content="' + re.escape(SOCIAL_URL) + r'[^"]*">')


class TestOfflineStudio(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.text = (ROOT / 'index.html').read_text(encoding='utf-8')
        parser = AssetCollector()
        parser.feed(cls.text)
        cls.parser = parser

    def test_csp_and_no_external_assets(self):
        self.assertIn("connect-src 'none'", self.parser.csp)
        self.assertIn("default-src 'none'", self.parser.csp)
        self.assertEqual(self.parser.external, [])
        self.assertEqual(self.parser.canonical, ['https://aariv.xyz/kempe-trisector-lab/'])
        # Absolute URLs are allowed only inside this page's own first-party
        # social preview tags.  They describe the page to link unfurlers and
        # are never fetched by the page itself.
        without_social = SOCIAL_META.sub('', self.text).replace('<link rel="canonical" href="https://aariv.xyz/kempe-trisector-lab/" />', '')
        urls = re.findall(r'https?://[^\s"\']+', without_social)
        # The only other URI is the required SVG XML namespace identifier.  It is a
        # namespace name, not a fetched asset or network dependency.
        self.assertEqual(sorted(set(urls)), ['http://www.w3.org/2000/svg'])
        self.assertNotIn('cdn.', self.text.lower())

    def test_social_preview_tags_and_card(self):
        base = 'https://aariv.xyz/kempe-trisector-lab/'
        card = base + 'docs/og-preview.png'
        tags = dict(re.findall(r'<meta\s+(?:property|name)="([^"]+)"\s+content="([^"]*)">', self.text))
        self.assertEqual(tags['og:url'], base)
        self.assertEqual(tags['og:image'], card)
        self.assertEqual(tags['twitter:card'], 'summary_large_image')
        self.assertEqual(tags['twitter:image'], card)
        self.assertIn('KempeTrisectorLab', tags['og:title'])
        self.assertTrue(tags['og:description'].strip())
        # These three first-party tags are the only meta tags that name a URL.
        self.assertEqual(sorted(key for key, value in tags.items() if '://' in value), ['og:image', 'og:url', 'twitter:image'])
        # The card they point at is a 1200 x 630, 8-bit RGB PNG.
        header = (ROOT / 'docs' / 'og-preview.png').read_bytes()[:33]
        self.assertEqual(header[:8], b'\x89PNG\r\n\x1a\n')
        self.assertEqual(struct.unpack('>IIBB', header[16:26]), (1200, 630, 8, 2))

    def test_required_canvas_and_controls_exist(self):
        required_ids = {
            'mechanismCanvas', 'thetaSlider', 'thetaNumber', 'demoButton', 'cancelDemoButton',
            'svgButton', 'showScale', 'showArcs', 'showConstruction', 'showTiers', 'showLabels',
        }
        self.assertTrue(required_ids.issubset(self.parser.ids))
        self.assertIn('canvas', self.parser.tags)

    def test_thirty_second_demo_cancel_replay_logic(self):
        self.assertIn('elapsed / 30000', self.text)
        self.assertIn('cancelAnimationFrame', self.text)
        self.assertIn('requestAnimationFrame', self.text)
        self.assertIn('Run 30 s judge demo', self.text)
        self.assertIn('Cancel demo', self.text)

    def test_svg_export_is_local_and_self_contained(self):
        self.assertIn('function exportSvg()', self.text)
        self.assertIn('image/svg+xml;charset=utf-8', self.text)
        self.assertIn('Blob', self.text)
        self.assertIn('URL.createObjectURL', self.text)
        self.assertIn('kempe-trisector-theta-', self.text)

    def test_studio_states_the_real_architecture_and_audit(self):
        # The page must describe the hub-and-flush-pin architecture and quote
        # the hardware-level audit, not the old link-pair-only number.
        self.assertIn('standoff hub', self.text)
        self.assertIn('flush snap pin', self.text)
        self.assertNotIn('25,221', self.text)
        self.assertIn('0 violations / ' + format(DIMENSIONS['hardware_collision_audit']['planar_checks'], ','), self.text)
        self.assertIn('0.6 mm', self.text)
        self.assertIn('tier 0', self.text)
        self.assertIn('window.kempeStudio', self.text)

    def test_constructibility_explanation_present(self):
        for phrase in ('Wantzel (1837)', 'Kempe (1875)', 'straightedge-and-compass', 'degree-three extension', 'transcends'):
            self.assertIn(phrase, self.text)
        self.assertIn('does not contradict Wantzel', self.text)

    def test_exactness_and_ratio_explanation_present(self):
        self.assertIn('1 : r : r² : r³', self.text)
        self.assertIn('9 : 18 : 36 : 72 mm', self.text)
        self.assertIn('10⁻¹² degree', self.text)
        self.assertIn('∠BAC', self.text)
        self.assertIn('∠CAF', self.text)
        self.assertIn('∠FAH', self.text)

    def test_inline_script_contains_independent_circle_closure(self):
        self.assertIn('function circleIntersections', self.text)
        self.assertIn('L0 = UNIT', self.text)
        self.assertIn('RATIO_R = 2', self.text)
        self.assertIn('SWEEP_MIN = 15', self.text)
        self.assertIn('SWEEP_MAX = 135', self.text)
        self.assertNotIn('<script src=', self.text.lower())

    def test_javascript_executes_and_trisects(self):
        node = shutil.which('node')
        if node is None:
            self.skipTest('node is not installed; the studio script was not executed')
        script_path = Path(GENERATION_DIR) / 'studio_harness.js'
        script_path.write_text(NODE_HARNESS, encoding='utf-8')
        result = subprocess.run([node, str(script_path), str(ROOT / 'index.html')],
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True, timeout=120)
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(result.stdout.strip().splitlines()[-1])
        self.assertNotIn('error', report, report)
        self.assertLess(report['worstResidual'], 1.0e-12)
        self.assertLess(report['worstClosure'], 1.0e-9)
        frames = report['frames']
        thetas = [frame['theta'] for frame in frames]
        self.assertAlmostEqual(thetas[0], 15.0, places=6)
        self.assertAlmostEqual(thetas[2], 135.0, places=6)
        self.assertAlmostEqual(thetas[4], 15.0, places=6)
        self.assertAlmostEqual(thetas[1], 75.0, places=6)
        self.assertTrue(all(a <= b for a, b in zip(thetas[:2], thetas[1:3])), 'sweep must rise to the crest')
        self.assertTrue(all(a >= b for a, b in zip(thetas[2:5], thetas[3:6])), 'sweep must fall back to 15')
        self.assertIn('Complete', frames[-1]['status'])
        self.assertEqual(len(report['tierTable']), 6)
        self.assertEqual(report['tierTable'][0]['links'], ['ah_ray', 'db'])


# ---------------------------------------------------------------------------
# Reference CAD, documentation honesty, and reproducibility
# ---------------------------------------------------------------------------

class TestReferenceCAD(unittest.TestCase):
    def test_openscad_reference_exists_with_exact_ratio(self):
        text = (CAD / 'trisector_reference.scad').read_text(encoding='utf-8')
        self.assertIn('ratio_r = 2.0', text)
        self.assertIn('unit_mm = 9.0', text)
        self.assertIn('function kempe_pose', text)
        self.assertIn('graduated_baseplate', text)
        self.assertIn('snap_pin_reference', text)

    def test_openscad_tracks_the_joint_architecture(self):
        text = (CAD / 'trisector_reference.scad').read_text(encoding='utf-8')
        for phrase in ('tier_gap = 0.6', 'standoff_hub', 'flange_counterbore', 'ridge_counterbore', 'af_standoff_pier', 'db_guide_rib', 'ah_guide_rib'):
            self.assertIn(phrase, text)
        self.assertNotIn('base_to_tier0_gap = 0.6', text)

    def test_openscad_has_no_external_dependencies(self):
        text = (CAD / 'trisector_reference.scad').read_text(encoding='utf-8')
        self.assertNotRegex(text, r'^\s*(include|use)\s*<')
        self.assertNotIn('http://', text)
        self.assertNotIn('https://', text)

    def test_python_generator_is_standard_library_only_and_offline(self):
        source = (CAD / 'generate_trisector.py').read_text(encoding='utf-8')
        imports = sorted(set(re.findall(r'^(?:import|from)\s+([A-Za-z_][A-Za-z0-9_]*)', source, re.MULTILINE)))
        allowed = {'argparse', 'itertools', 'json', 'math', 'struct', 'pathlib', 'sys'}
        self.assertTrue(set(imports) <= allowed, imports)
        for forbidden in ('socket', 'urllib', 'requests', 'numpy', 'trimesh', 'stl'):
            self.assertNotRegex(source, r'^(?:import|from)\s+' + re.escape(forbidden) + r'\b')


class TestDocumentationHonesty(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.readme = (ROOT / 'README.md').read_text(encoding='utf-8')
        cls.worksheet = (ROOT / 'INSTRUCTABLES_WORKSHEET.md').read_text(encoding='utf-8')
        cls.combined = cls.readme + '\n' + cls.worksheet

    def test_no_hardcoded_local_paths_or_email_addresses(self):
        for text in (self.readme, self.worksheet):
            self.assertNotRegex(text, r'/Users/[^\s)`]+')
            self.assertNotRegex(text, r'/home/[^\s)`]+')
            self.assertNotRegex(text, r'[A-Za-z]:\\\\Users\\\\')
            self.assertNotRegex(text, r'\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b')

    def test_cad_render_only_disclosure_is_prominent(self):
        self.assertIn('CAD-render-only study', self.readme)
        self.assertIn('not** been physically printed', self.readme)
        self.assertIn('CAD-render-only', self.worksheet)
        self.assertIn('No physical print has been fabricated', self.worksheet)
        self.assertIn('not submitted', self.worksheet)

    def test_no_fabricated_physical_print_claims(self):
        banned_patterns = [
            r'\bI printed\b', r'\bwe printed\b', r'\bsuccessfully printed\b', r'\btested on (my|our|the) printer\b',
            r'\bprinted and assembled\b', r'\bphysical tests? (showed|confirmed|passed)\b', r'\bmeasured on the printed\b',
            r'\bphoto(?:graph)? of (?:my|our|the) printed\b',
        ]
        for pattern in banned_patterns:
            self.assertIsNone(re.search(pattern, self.combined, re.IGNORECASE), pattern)

    def test_no_push_deploy_register_or_submission_instructions(self):
        forbidden_commands = ('git push', 'ssh ', 'scp ', 'rsync ', 'curl ', 'wget ', 'npm publish')
        for command in forbidden_commands:
            self.assertNotIn(command, self.combined.lower())
        self.assertIn('not** include scripts or instructions to push, deploy, register, submit', self.readme)

    def test_documented_metrics_match_generation(self):
        for name in STL_NAMES:
            metadata = DIMENSIONS['stl_files'][name]
            self.assertIn(format(metadata['triangles'], ','), self.readme, name + ' triangle count')
            self.assertIn(format(metadata['bytes'], ','), self.readme, name + ' byte count')
        audit = DIMENSIONS['hardware_collision_audit']
        self.assertIn(format(audit['planar_checks'], ','), self.readme)
        self.assertIn(format(audit['planar_checks'], ','), self.worksheet)
        self.assertNotIn('2.7000623958883807e-13', self.combined)
        self.assertNotIn('25,221', self.combined)

    def test_bom_counts_match_generated_cad(self):
        counts = DIMENSIONS['pin_type_counts']
        # Per-joint bill of materials: every joint appears with its pin type.
        for joint, spec in DIMENSIONS['joint_architecture']['joints'].items():
            self.assertIn('| ' + joint + ' |', self.worksheet, 'joint ' + joint + ' missing from the BOM table')
        self.assertIn('| A long | 2 |', self.worksheet)
        self.assertIn('| B base | 2 |', self.worksheet)
        self.assertIn('| D span | 2 |', self.worksheet)
        self.assertIn('| E span | 2 |', self.worksheet)
        self.assertIn('| Short | 5 |', self.worksheet)
        self.assertEqual(sum(counts.values()), 13)
        self.assertIn('13 snap pins', self.worksheet.lower())
        self.assertIn('0 loose', self.worksheet.lower())
        self.assertIn('moving links | 7', self.worksheet.lower())

    def test_tier_table_and_pin_table_match_generated_cad(self):
        for row in DIMENSIONS['joint_architecture']['tier_table']:
            self.assertIn('| %d | %.1f–%.1f |' % (row['tier'], row['z_range_mm'][0], row['z_range_mm'][1]), self.worksheet)
        for joint, spec in DIMENSIONS['joint_architecture']['joints'].items():
            self.assertIn('%.1f' % spec['pin_length_mm'], self.worksheet, joint + ' pin length')

    def test_required_safety_and_branch_honesty(self):
        self.assertIn('assembly-mode instability', self.worksheet)
        self.assertIn('never force the linkage', self.worksheet.lower())
        self.assertIn('precision metrology instrument', self.worksheet)
        self.assertIn('not represented as physical measurements', self.worksheet)

    def test_reading_notes_mention_play_and_parallax(self):
        self.assertIn('parallax', self.worksheet.lower())
        self.assertIn('play', self.worksheet.lower())
        self.assertIn('from directly above', self.worksheet.lower())


class TestReproducibility(unittest.TestCase):
    def test_tracked_stls_are_byte_identical_to_a_fresh_generation(self):
        for name in STL_NAMES + ('dimensions.json',):
            self.assertEqual(sha256(CAD / name), sha256(GENERATION_DIR / name), name + ' is stale')

    def test_generation_is_byte_deterministic(self):
        second = Path(tempfile.mkdtemp(prefix='kempe-trisector-tests-2-'))
        try:
            generate_artifacts(second)
            for name in STL_NAMES + ('dimensions.json',):
                self.assertEqual(sha256(GENERATION_DIR / name), sha256(second / name), name)

            self.assertEqual(DIMENSIONS['reporting']['float_significant_digits'], 12)

            def published_floats(value):
                if isinstance(value, bool):
                    return []
                if isinstance(value, float):
                    return [value]
                if isinstance(value, dict):
                    return [found for item in value.values() for found in published_floats(item)]
                if isinstance(value, list):
                    return [found for item in value for found in published_floats(item)]
                return []

            values = list(published_floats(DIMENSIONS))
            self.assertGreater(len(values), 1000)
            for value in values:
                self.assertEqual(float('%.12g' % value), value, '%r carries more than 12 significant digits' % value)
                self.assertFalse(value == 0.0 and math.copysign(1.0, value) < 0.0)

            tightest = DIMENSIONS['hardware_collision_audit']['tightest_pairs']
            tightest_gaps = [row['planar_gap_mm'] for row in tightest]
            self.assertEqual(tightest_gaps, sorted(tightest_gaps))
        finally:
            shutil.rmtree(str(second), ignore_errors=True)

    def test_running_the_suite_never_modifies_tracked_files(self):
        # The suite only generates into temporary directories, so no tracked
        # file may change across the generation run performed at import.
        self.assertEqual(TRACKED_AFTER, TRACKED_BEFORE)
        self.assertEqual(tracked_file_hashes(), TRACKED_BEFORE)

    def test_generator_console_reports_required_audits(self):
        output = GENERATION_RESULT.stdout
        self.assertIn('trisection residual:', output)
        self.assertIn('collision violations: 0', output)
        self.assertIn('hardware pair checks', output)
        self.assertIn('kempe_trisector_baseplate.stl', output)
        self.assertIn('dimensions.json', output)


if __name__ == '__main__':
    unittest.main()
