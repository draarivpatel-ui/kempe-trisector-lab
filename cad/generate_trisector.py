#!/usr/bin/env python3
"""Generate watertight binary STL artifacts for KempeTrisectorLab.

KempeTrisectorLab is a zero-dependency, local-only CAD kit for a Kempe (1875)
nested-contraparallelogram angle-trisection demonstrator.  Everything in this
file uses the Python standard library and millimetre units.

Joint architecture (revision 2)
--------------------------------
Every moving joint is a stacked pair: the lower link carries an integral
standoff hub around its bore, the upper link rests on that hub, and a snap pin
inserted from above is recessed at both ends (flange in a counterbore in the
upper link's top face, snap ridge caught in a counterbore in the lower link's
bottom face).  No pin hardware therefore ever leaves the Z range of the two
elements it joins, so pins cannot strike links that pass over a joint.  The
base plate carries 1 mm standoff collars under the two lowest links, a guide
rib under the AH input ray's inner boss, a guide rib under the DB link's moving
end, and a standoff pier that carries the AF ray's hub end.

Each moving link occupies exactly one horizontal tier and only DB shares its
tier (with AH, which it never approaches closer than 19 mm).  The generator
proves the architecture with a hardware-level interference sweep over the full
operating range: every link capsule, standoff hub, pin section and base feature
is tested against every non-joined solid in Z and in plan.

Print artifacts are flat print plates.  A separate assembly-preview STL places
every solid at its assembled position for inspection; it is not a print plate.
"""

import argparse
import itertools
import json
import math
import struct
from pathlib import Path

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0
ROOT = Path(__file__).resolve().parent

# Exact Kempe geometric progression.  With RATIO_R = 2 and UNIT_MM = 9 mm,
# the four characteristic lengths are 9, 18, 36, and 72 mm.
RATIO_R = 2.0
UNIT_MM = 9.0
LEN0_MM = UNIT_MM                 # AH = FG
LEN1_MM = RATIO_R * UNIT_MM       # AF = CE = HG
LEN2_MM = RATIO_R**2 * UNIT_MM    # AC = BD = FE
LEN3_MM = RATIO_R**3 * UNIT_MM    # AB = CD
FIXED_PIVOT_SPACING_MM = LEN3_MM

# Designed operational input-angle sweep.  theta is angle HAB; its three equal
# parts are angle BAC, angle CAF and angle FAH.
SWEEP_MIN_DEG = 15.0
SWEEP_MAX_DEG = 135.0
SWEEP_SAMPLES = 1201

# Pivot fit.  The running bore is 0.64 mm larger in diameter than the pin
# shank (0.32 mm radial), above the 0.30 mm diametral minimum once FDM hole
# shrinkage is allowed for.
PIN_SHAFT_RADIUS_MM = 2.5
PIN_RADIAL_CLEARANCE_MM = 0.32
PIN_DIAMETRAL_CLEARANCE_MM = 2.0 * PIN_RADIAL_CLEARANCE_MM
BORE_RADIUS_MM = PIN_SHAFT_RADIUS_MM + PIN_RADIAL_CLEARANCE_MM
BORE_SEGMENTS = 64
BORE_POLYGON_RADIUS_MM = BORE_RADIUS_MM / math.cos(math.pi / BORE_SEGMENTS)
MIN_CLEARANCE_MM = 0.30

# Flush snap pin.  The flange and the ridge each sit in a counterbore, so the
# pin is recessed inside the stack it retains.  RIDGE_REGION_MM is the tip
# length from the ridge catch face to the pin point; PIN_AXIAL_PLAY_MM is the
# gap between the catch face and the counterbore ceiling when assembled.
FLANGE_RADIUS_MM = 3.3
FLANGE_THICKNESS_MM = 0.8
FLANGE_CB_RADIUS_MM = 3.6
FLANGE_CB_DEPTH_MM = 0.9
RIDGE_RADIUS_MM = 3.12
RIDGE_CB_RADIUS_MM = 3.6
RIDGE_CB_DEPTH_MM = 2.05
RIDGE_CATCH_RAMP_MM = 1.0
RIDGE_EXIT_RAMP_MM = 0.25
RIDGE_BAND_MM = 0.35
TIP_TAPER_MM = 0.15
RIDGE_REGION_MM = RIDGE_CATCH_RAMP_MM + RIDGE_BAND_MM + RIDGE_EXIT_RAMP_MM + TIP_TAPER_MM
PIN_AXIAL_PLAY_MM = 0.2
FINGER_RADIUS_MM = 2.32
RELIEF_BORE_RADIUS_MM = 1.3
TIP_RADIUS_MM = 1.5
RIDGE_CATCH_ANGLE_DEG = math.degrees(math.atan2(RIDGE_RADIUS_MM - FINGER_RADIUS_MM, RIDGE_CATCH_RAMP_MM))
COUNTERBORE_CONE_ANGLE_DEG = math.degrees(math.atan2(RIDGE_CB_RADIUS_MM - BORE_RADIUS_MM, RIDGE_CATCH_RAMP_MM))
PIN_ANGULAR_SEGMENTS = 72

# Links and tiers.  Each link is a 3.0 mm plate; tiers are separated by a real
# 0.6 mm air gap set by the integral standoff hubs, never by loose shims.
LINK_THICKNESS_MM = 3.0
TIER_GAP_MM = 0.6
TIER_PITCH_MM = LINK_THICKNESS_MM + TIER_GAP_MM
BASE_THICKNESS_MM = 4.0
BASE_GAP_MM = 1.0
BOSS_RADIUS_MM = 5.2            # material around every bore (>= 1.6 mm wall)
HUB_RADIUS_MM = BOSS_RADIUS_MM - 0.6  # standoff hubs sit inside the boss rim, leaving a 0.6 mm ledge
WEB_RADIUS_MM = 3.0
AF_A_BOSS_RADIUS_MM = 8.0       # enlarged to cover the base standoff pier
POINTER_TIP_MM = 64.0
SPIKE_START_MM = 60.0
SPIKE_BASE_HALF_WIDTH_MM = 1.2
GROOVE_WIDTH_MM = 0.5
GROOVE_DEPTH_MM = 0.4

TIER_OF = {
    'ah_ray': 0,
    'db': 0,
    'hg': 1,
    'fe': 2,
    'af_ray': 3,
    'cd': 4,
    'ac_ray': 5,
}
TIER_COUNT = 1 + max(TIER_OF.values())

# Tabletop base.  Pivot A is offset so the mechanism envelope, the 0..135
# degree scale and the DB guide rib all stay inside a 170 x 130 mm plate,
# which still fits a 180 x 180 mm bed with a 3 mm brim.
BASE_WIDTH_MM = 170.0
BASE_HEIGHT_MM = 130.0
BASE_CORNER_RADIUS_MM = 8.0
FIXED_ORIGIN_ON_PLATE = (52.0, 56.0)  # pivot A in base-plate coordinates
COLLAR_RADIUS_MM = BOSS_RADIUS_MM
COLLAR_HEIGHT_MM = BASE_GAP_MM
AH_RIB_INNER_MM = 12.95
AH_RIB_OUTER_MM = 13.9
AH_RIB_AZIMUTH_DEG = (10.0, 140.0)
DB_RIB_OFFSET_MM = 4.4
DB_RIB_HALF_WIDTH_MM = 0.5
PIER_INNER_MM = 5.7
PIER_OUTER_MM = 7.6
PIER_AZIMUTH_DEG = (244.0, 266.0)
PIER_TOP_Z_MM = None  # filled from the AF tier below

# Graduated input scale.
SCALE_RADIUS_INNER_MM = 50.0
SCALE_RADIUS_OUTER_MM = 62.0
SCALE_LABEL_RADIUS_MM = 44.0
SCALE_RECESS_DEPTH_MM = 0.45
ASSEMBLY_PREVIEW_THETA_DEG = 60.0
BED_LIMIT_MM = 180.0
BRIM_MM = 3.0


def tier_bottom_z(tier):
    return BASE_THICKNESS_MM + BASE_GAP_MM + tier * TIER_PITCH_MM


def tier_top_z(tier):
    return tier_bottom_z(tier) + LINK_THICKNESS_MM


PIER_TOP_Z_MM = tier_bottom_z(TIER_OF['af_ray'])
STACK_TOP_Z_MM = tier_top_z(TIER_COUNT - 1)


def subtract3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def normal_for(a, b, c):
    normal = cross3(subtract3(b, a), subtract3(c, a))
    length = math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
    if length <= 0.0:
        raise ValueError('zero-length triangle normal')
    return (normal[0] / length, normal[1] / length, normal[2] / length)


def signed_area(points):
    total = 0.0
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        total += point[0] * following[1] - following[0] * point[1]
    return total * 0.5


def distance_2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def clockwise_loop(points):
    if signed_area(points) > 0.0:
        return list(reversed(points))
    return list(points)


def counter_clockwise_loop(points):
    if signed_area(points) < 0.0:
        return list(reversed(points))
    return list(points)


# A small angular phase keeps bore vertices off the y = 0 axis so the ear
# slicer's hole bridges never land exactly on an outline vertex.
BORE_PHASE_RAD = math.radians(0.37)


def circle_polygon(center, radius, segments=BORE_SEGMENTS, phase=BORE_PHASE_RAD):
    """Counter-clockwise regular polygon; its flats lie inside the circle."""
    return [
        (
            center[0] + radius * math.cos(phase + TAU * index / segments),
            center[1] + radius * math.sin(phase + TAU * index / segments),
        )
        for index in range(segments)
    ]


# The planar triangulator below is a compact adaptation of the ear slicing
# method popularized by the ISC-licensed mapbox earcut library.  It is included
# here so the generator remains self-contained and uses only the Python standard
# library.  The input loops produced above are clean, non-intersecting, and
# oriented: outer CCW, holes clockwise.
class TriNode(object):
    __slots__ = ('index', 'x', 'y', 'prev', 'next', 'steiner')

    def __init__(self, index, x, y):
        self.index = index
        self.x = x
        self.y = y
        self.prev = None
        self.next = None
        self.steiner = False


def insert_node(index, x, y, last):
    node = TriNode(index, x, y)
    if last is None:
        node.prev = node
        node.next = node
    else:
        node.next = last.next
        node.prev = last
        last.next.prev = node
        last.next = node
    return node


def remove_node(node):
    node.next.prev = node.prev
    node.prev.next = node.next


def linked_ring(points, start, end):
    if end - start < 3:
        return None
    last = None
    # Loops are authored in the required orientation already: the outer plate
    # boundary is CCW and pivot bore loops are clockwise.  Preserve that ordering.
    for index in range(start, end):
        point = points[index]
        last = insert_node(index, point[0], point[1], last)
    if last is not None and same_node_point(last, last.next):
        remove_node(last)
        last = last.next
    return last


def ear_area(p, q, r):
    # Negative for a counter-clockwise triangle; this is the orientation
    # convention used by the ear slicing recurrence below.
    return (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y)


def same_node_point(a, b):
    return a.x == b.x and a.y == b.y


def filter_points(start, end=None):
    if start is None:
        return start
    if end is None:
        end = start
    node = start
    again = True
    while again or node != end:
        again = False
        if (not node.steiner and (same_node_point(node, node.next) or ear_area(node.prev, node, node.next) == 0.0)):
            remove_node(node)
            node = end = node.prev
            if node == node.next:
                return None
            again = True
        else:
            node = node.next
    return end


def point_in_ear_triangle(ax, ay, bx, by, cx, cy, px, py):
    return (
        (cx - px) * (ay - py) - (ax - px) * (cy - py) >= 0.0
        and (ax - px) * (by - py) - (bx - px) * (ay - py) >= 0.0
        and (bx - px) * (cy - py) - (cx - px) * (by - py) >= 0.0
    )


def is_ear(node):
    a = node.prev
    b = node
    c = node.next
    if ear_area(a, b, c) >= 0.0:
        return False
    scan = node.next.next
    while scan != node.prev:
        if (point_in_ear_triangle(a.x, a.y, b.x, b.y, c.x, c.y, scan.x, scan.y)
                and ear_area(scan.prev, scan, scan.next) >= 0.0):
            return False
        scan = scan.next
    return True


def earcut_linked(start, triangles, pass_number=0):
    if start is None:
        return
    ear = start
    stop = ear
    while ear.prev != ear.next:
        previous = ear.prev
        following = ear.next
        if is_ear(ear):
            triangles.append((previous.index, ear.index, following.index))
            remove_node(ear)
            ear = following.next
            stop = following.next
            continue
        ear = following
        if ear == stop:
            if pass_number == 0:
                earcut_linked(filter_points(ear), triangles, 1)
            elif pass_number == 1:
                ear = cure_local_intersections(ear, triangles)
                earcut_linked(ear, triangles, 2)
            elif pass_number == 2:
                split_earcut(ear, triangles)
            break


def segments_intersect(p1, q1, p2, q2):
    if (same_node_point(p1, q1) and same_node_point(p2, q2)) or (same_node_point(p1, q2) and same_node_point(p2, q1)):
        return True
    return ((ear_area(p1, q1, p2) > 0.0) != (ear_area(p1, q1, q2) > 0.0)
            and (ear_area(p2, q2, p1) > 0.0) != (ear_area(p2, q2, q1) > 0.0))


def locally_inside(a, b):
    if ear_area(a.prev, a, a.next) < 0.0:
        return ear_area(a, b, a.next) >= 0.0 and ear_area(a, a.prev, b) >= 0.0
    return ear_area(a, b, a.prev) < 0.0 or ear_area(a, a.next, b) < 0.0


def cure_local_intersections(start, triangles):
    node = start
    first = True
    while first or node != start:
        first = False
        a = node.prev
        b = node.next.next
        if (not same_node_point(a, b) and segments_intersect(a, node, node.next, b)
                and locally_inside(a, b) and locally_inside(b, a)):
            triangles.append((a.index, node.index, b.index))
            remove_node(node)
            remove_node(node.next)
            node = start = b
        node = node.next
    return node


def intersects_polygon(a, b):
    node = a
    first = True
    while first or node != a:
        first = False
        if (node.index != a.index and node.next.index != a.index
                and node.index != b.index and node.next.index != b.index
                and segments_intersect(node, node.next, a, b)):
            return True
        node = node.next
    return False


def middle_inside(a, b):
    node = a
    first = True
    inside = False
    px = (a.x + b.x) * 0.5
    py = (a.y + b.y) * 0.5
    while first or node != a:
        first = False
        if ((node.y > py) != (node.next.y > py)
                and px < (node.next.x - node.x) * (py - node.y) / (node.next.y - node.y) + node.x):
            inside = not inside
        node = node.next
    return inside


def valid_diagonal(a, b):
    return (a.next.index != b.index and a.prev.index != b.index
            and not intersects_polygon(a, b)
            and locally_inside(a, b) and locally_inside(b, a) and middle_inside(a, b))


def split_polygon(a, b):
    a2 = TriNode(a.index, a.x, a.y)
    b2 = TriNode(b.index, b.x, b.y)
    an = a.next
    bp = b.prev
    a.next = b
    b.prev = a
    a2.next = an
    an.prev = a2
    b2.next = a2
    a2.prev = b2
    bp.next = b2
    b2.prev = bp
    return b2


def split_earcut(start, triangles):
    a = start
    first_a = True
    while first_a or a != start:
        first_a = False
        b = a.next.next
        while b != a.prev:
            if a.index != b.index and valid_diagonal(a, b):
                c = split_polygon(a, b)
                a = filter_points(a, a.next)
                c = filter_points(c, c.next)
                earcut_linked(a, triangles)
                earcut_linked(c, triangles)
                return
            b = b.next
        a = a.next


def leftmost_node(start):
    node = start
    leftmost = start
    first = True
    while first or node != start:
        first = False
        if node.x < leftmost.x:
            leftmost = node
        node = node.next
    return leftmost


def find_hole_bridge(hole, outer_node):
    node = outer_node
    first = True
    hx = hole.x
    hy = hole.y
    qx = -float('inf')
    bridge = None
    while first or node != outer_node:
        first = False
        if hy <= node.y and hy >= node.next.y and node.next.y - node.y != 0.0:
            x = node.x + (hy - node.y) * (node.next.x - node.x) / (node.next.y - node.y)
            if x <= hx and x > qx:
                qx = x
                if x == hx:
                    if hy == node.y:
                        return node
                    if hy == node.next.y:
                        return node.next
                bridge = node if node.x < node.next.x else node.next
        node = node.next

    if bridge is None:
        return None
    if hx == qx:
        return bridge.prev

    stop = bridge
    mx = bridge.x
    my = bridge.y
    tangent_min = float('inf')
    node = bridge.next
    while node != stop:
        hx_or_qx = hx if hy < my else qx
        qx_or_hx = qx if hy < my else hx
        if (hx >= node.x and node.x >= mx
                and point_in_ear_triangle(hx_or_qx, hy, mx, my, qx_or_hx, hy, node.x, node.y)):
            tangent = abs(hy - node.y) / (hx - node.x)
            if (tangent < tangent_min or (tangent == tangent_min and node.x > bridge.x)) and locally_inside(node, hole):
                bridge = node
                tangent_min = tangent
        node = node.next
    return bridge


def eliminate_hole(hole, outer_node):
    bridge = find_hole_bridge(hole, outer_node)
    if bridge is not None:
        linked = split_polygon(bridge, hole)
        filter_points(linked, linked.next)


def eliminate_holes(points, hole_indices, outer_node):
    queue = []
    for position, start in enumerate(hole_indices):
        end = hole_indices[position + 1] if position + 1 < len(hole_indices) else len(points)
        hole_ring = linked_ring(points, start, end)
        if hole_ring == hole_ring.next:
            hole_ring.steiner = True
        queue.append(leftmost_node(hole_ring))
    queue.sort(key=lambda node: node.x)
    for hole in queue:
        eliminate_hole(hole, outer_node)
        outer_node = filter_points(outer_node, outer_node.next)
    return outer_node


def triangulate_face_with_holes(outer, holes):
    """Triangulate the oriented planar face without artificial overlapping slits."""
    points = list(outer)
    hole_indices = []
    for hole in holes:
        hole_indices.append(len(points))
        points.extend(hole['points'])
    outer_node = linked_ring(points, 0, len(outer))
    if outer_node is None:
        raise ValueError('outer plate loop cannot be linked for triangulation')
    if hole_indices:
        outer_node = eliminate_holes(points, hole_indices, outer_node)
    raw = []
    earcut_linked(outer_node, raw)
    # A polygon with h holes and n vertices needs n + 2h - 2 triangles; the
    # slicer may drop collinear vertices, so the count can only be lower.
    # The area check below is the exact integrity invariant.
    if len(raw) > len(points) + 2 * len(hole_indices) - 2 or len(raw) < 3 * 0 + 1:
        raise ValueError('unexpected planar triangle count %d' % len(raw))

    expected_area = signed_area(outer) + sum(signed_area(hole['points']) for hole in holes)
    checked = []
    triangle_area = 0.0
    for a_index, b_index, c_index in raw:
        triangle_points = [points[a_index], points[b_index], points[c_index]]
        area = signed_area(triangle_points)
        if area < 0.0:
            b_index, c_index = c_index, b_index
            area = -area
        if area <= 1.0e-12:
            raise ValueError('ear triangulation emitted a degenerate planar triangle')
        triangle_area += area
        checked.append((a_index, b_index, c_index))
    if abs(triangle_area - expected_area) > max(1.0e-7, abs(expected_area) * 1.0e-9):
        raise ValueError('planar triangulation area mismatch: expected %.12f got %.12f' % (expected_area, triangle_area))
    return points, checked, expected_area


def rotated_rectangle_loop(center, width, height, angle_deg):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    result = []
    for x, y in ((-width / 2.0, -height / 2.0), (width / 2.0, -height / 2.0),
                 (width / 2.0, height / 2.0), (-width / 2.0, height / 2.0)):
        result.append((center[0] + x * ca - y * sa, center[1] + x * sa + y * ca))
    return result


def radial_tick_loop(angle_deg, radius0, radius1, width):
    angle = math.radians(angle_deg)
    ux = math.cos(angle)
    uy = math.sin(angle)
    vx = -uy
    vy = ux
    origin = FIXED_ORIGIN_ON_PLATE
    points = []
    for radius, side in ((radius0, -1.0), (radius0, 1.0), (radius1, 1.0), (radius1, -1.0)):
        points.append((
            origin[0] + radius * ux + side * width * 0.5 * vx,
            origin[1] + radius * uy + side * width * 0.5 * vy,
        ))
    return points


SEVEN_SEGMENTS = {
    '0': 'abcdef',
    '1': 'bc',
    '2': 'abged',
    '3': 'abgcd',
    '4': 'fgbc',
    '5': 'afgcd',
    '6': 'afgedc',
    '7': 'abc',
    '8': 'abcdefg',
    '9': 'abcfgd',
}


def digit_segment_rectangles(character, x0, y0, digit_width=2.8, digit_height=5.0, stroke=0.45, gap=0.65):
    """Non-overlapping seven-segment rectangular recesses for one digit.

    Small real gaps separate the strokes.  This keeps every recess a simple
    quadrilateral and avoids overlapping holes in the top-surface triangulation.
    """
    w = digit_width
    h = digit_height
    t = stroke
    g = gap
    upper_len = (h - g) - (h / 2.0 + g)
    lower_len = (h / 2.0 - g) - g
    specs = {
        'a': (x0 + w / 2.0, y0 + h - t / 2.0, w - 2.0 * g, t),
        'd': (x0 + w / 2.0, y0 + t / 2.0, w - 2.0 * g, t),
        'g': (x0 + w / 2.0, y0 + h / 2.0, w - 2.0 * g, t),
        'f': (x0 + t / 2.0, y0 + (h / 2.0 + g + h - g) / 2.0, t, upper_len),
        'e': (x0 + t / 2.0, y0 + (g + h / 2.0 - g) / 2.0, t, lower_len),
        'b': (x0 + w - t / 2.0, y0 + (h / 2.0 + g + h - g) / 2.0, t, upper_len),
        'c': (x0 + w - t / 2.0, y0 + (g + h / 2.0 - g) / 2.0, t, lower_len),
    }
    return [specs[item] for item in SEVEN_SEGMENTS[character]]


def scale_groove_loops():
    """Return all recessed degree-scale grooves as clockwise quadrilateral loops."""
    grooves = []
    for degree in range(0, 136, 5):
        major = degree % 15 == 0
        radius0 = SCALE_RADIUS_INNER_MM if major else 52.0
        radius1 = SCALE_RADIUS_OUTER_MM if major else 59.0
        width = 1.1 if major else 0.7
        points = clockwise_loop(radial_tick_loop(degree, radius0, radius1, width))
        grooves.append({
            'points': points,
            'kind': 'major_tick' if major else 'minor_tick',
            'angle_deg': float(degree),
        })

    digit_width = 2.8
    digit_height = 5.0
    digit_pitch = 3.45
    digit_index = 0
    for degree in range(0, 136, 15):
        label = str(degree)
        angle = math.radians(degree)
        center_x = FIXED_ORIGIN_ON_PLATE[0] + SCALE_LABEL_RADIUS_MM * math.cos(angle)
        center_y = FIXED_ORIGIN_ON_PLATE[1] + SCALE_LABEL_RADIUS_MM * math.sin(angle)
        total_width = len(label) * digit_width + (len(label) - 1) * 0.65
        x = center_x - total_width / 2.0
        y0 = center_y - digit_height / 2.0
        for character in label:
            for rect_x, rect_y, rect_w, rect_h in digit_segment_rectangles(character, x, y0):
                digit_index += 1
                # A sub-perceptual 0.013-degree deterministic rotation avoids
                # exactly collinear bridge cases in the embedded ear slicer.
                # It is 0.004 mm or less at the stroke ends and has no effect on
                # the nominal dimensions or readability.
                rotation = 0.013 * digit_index
                points = clockwise_loop(rotated_rectangle_loop((rect_x, rect_y), rect_w, rect_h, rotation))
                grooves.append({
                    'points': points,
                    'kind': 'digit_segment',
                    'label': label,
                    'angle_deg': float(degree),
                    'character': character,
                })
            x += digit_pitch
    return grooves

# ---------------------------------------------------------------------------
# Mesh assembly helpers
# ---------------------------------------------------------------------------

def add_triangle(triangles, a, b, c):
    normal = normal_for(a, b, c)
    if sum(component * component for component in normal) <= 0.0:
        raise ValueError('degenerate triangle')
    triangles.append((a, b, c))


def add_planar_face(triangles, planar_points, surface_triangles, z, upward):
    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        a = (a2[0], a2[1], z)
        b = (b2[0], b2[1], z)
        c = (c2[0], c2[1], z)
        if upward:
            add_triangle(triangles, a, b, c)
        else:
            add_triangle(triangles, a, c, b)


def add_side_wall_range(triangles, loop, z_bottom, z_top):
    """Vertical wall along an oriented loop: CCW gives outward normals."""
    count = len(loop)
    for index in range(count):
        following = (index + 1) % count
        b0 = (loop[index][0], loop[index][1], z_bottom)
        b1 = (loop[following][0], loop[following][1], z_bottom)
        t0 = (loop[index][0], loop[index][1], z_top)
        t1 = (loop[following][0], loop[following][1], z_top)
        add_triangle(triangles, b0, b1, t1)
        add_triangle(triangles, b0, t1, t0)


def add_annulus(triangles, inner, outer, z, upward):
    """Flat ring between two counter-clockwise polygons with matching vertices."""
    if len(inner) != len(outer):
        raise ValueError('annulus loops must have matching vertex counts')
    count = len(inner)
    for index in range(count):
        following = (index + 1) % count
        a = (inner[index][0], inner[index][1], z)
        b = (outer[index][0], outer[index][1], z)
        c = (outer[following][0], outer[following][1], z)
        d = (inner[following][0], inner[following][1], z)
        if upward:
            add_triangle(triangles, a, b, c)
            add_triangle(triangles, a, c, d)
        else:
            add_triangle(triangles, a, c, b)
            add_triangle(triangles, a, d, c)


def add_tapered_annulus(triangles, inner, inner_z, outer, outer_z, upward):
    """Conical ring between matching counter-clockwise polygons at two heights."""
    if len(inner) != len(outer):
        raise ValueError('tapered annulus loops must have matching vertex counts')
    count = len(inner)
    for index in range(count):
        following = (index + 1) % count
        a = (inner[index][0], inner[index][1], inner_z)
        b = (outer[index][0], outer[index][1], outer_z)
        c = (outer[following][0], outer[following][1], outer_z)
        d = (inner[following][0], inner[following][1], inner_z)
        if upward:
            add_triangle(triangles, a, b, c)
            add_triangle(triangles, a, c, d)
        else:
            add_triangle(triangles, a, c, b)
            add_triangle(triangles, a, d, c)


def decimate_loop(points):
    """Drop exact duplicates and points that lie exactly on their neighbours' segment.

    The ear slicer removes such points internally; doing it first keeps its
    triangle-count invariant exact.
    """
    pts = [tuple(point) for point in points]
    changed = True
    while changed and len(pts) > 3:
        changed = False
        result = []
        count = len(pts)
        for index in range(count):
            a = pts[index - 1]
            b = pts[index]
            c = pts[(index + 1) % count]
            if b == a:
                changed = True
                continue
            if (a[0] - b[0]) * (c[1] - b[1]) - (a[1] - b[1]) * (c[0] - b[0]) == 0.0 and c != b:
                changed = True
                continue
            result.append(b)
        pts = result
    return pts


def as_holes(loops):
    return [{'points': decimate_loop(loop)} for loop in loops]


def add_polygon_cap(triangles, loop_ccw, z, upward):
    planar_points, surface_triangles, _area = triangulate_face_with_holes(loop_ccw, [])
    add_planar_face(triangles, planar_points, surface_triangles, z, upward)


def add_quad_cap(triangles, loop, z, upward):
    if len(loop) != 4:
        raise AssertionError('quad cap expected four points')
    ordered = counter_clockwise_loop(loop) if upward else clockwise_loop(loop)
    a = (ordered[0][0], ordered[0][1], z)
    b = (ordered[1][0], ordered[1][1], z)
    c = (ordered[2][0], ordered[2][1], z)
    d = (ordered[3][0], ordered[3][1], z)
    if upward:
        add_triangle(triangles, a, b, c)
        add_triangle(triangles, a, c, d)
    else:
        add_triangle(triangles, a, c, b)
        add_triangle(triangles, a, d, c)


def translate_triangles(triangles, offset):
    ox, oy, oz = offset
    return [
        (
            (a[0] + ox, a[1] + oy, a[2] + oz),
            (b[0] + ox, b[1] + oy, b[2] + oz),
            (c[0] + ox, c[1] + oy, c[2] + oz),
        )
        for a, b, c in triangles
    ]


def rotate_translate_triangles(triangles, angle_deg, offset):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    ox, oy, oz = offset
    result = []
    for a, b, c in triangles:
        transformed = []
        for point in (a, b, c):
            x = point[0] * ca - point[1] * sa + ox
            y = point[0] * sa + point[1] * ca + oy
            transformed.append((x, y, point[2] + oz))
        result.append(tuple(transformed))
    return result


def flip_z_triangles(triangles, z_pivot):
    """Map z -> z_pivot - z (a reflection) and re-orient every triangle."""
    result = []
    for a, b, c in triangles:
        a2 = (a[0], a[1], z_pivot - a[2])
        b2 = (b[0], b[1], z_pivot - b[2])
        c2 = (c[0], c[1], z_pivot - c[2])
        result.append((a2, c2, b2))
    return result


def transformed_point(point, angle_deg, offset):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    return (
        point[0] * ca - point[1] * sa + offset[0],
        point[0] * sa + point[1] * ca + offset[1],
    )


def write_binary_stl(path, triangles, header_text):
    count = len(triangles)
    header = header_text.encode('ascii')[:80].ljust(80, b' ')
    with path.open('wb') as output:
        output.write(header)
        output.write(struct.pack('<I', count))
        for a, b, c in triangles:
            normal = normal_for(a, b, c)
            output.write(struct.pack('<3f', *normal))
            output.write(struct.pack('<3f', *a))
            output.write(struct.pack('<3f', *b))
            output.write(struct.pack('<3f', *c))
            output.write(struct.pack('<H', 0))
    expected_bytes = 84 + count * 50
    if path.stat().st_size != expected_bytes:
        raise AssertionError('binary STL byte length mismatch for ' + path.name)
    return count


def mesh_volume(triangles):
    volume = 0.0
    for a, b, c in triangles:
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return volume


def bounds_of(triangles):
    xs = []
    ys = []
    zs = []
    for triangle in triangles:
        for vertex in triangle:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return {
        'x_mm': [min(xs), max(xs)],
        'y_mm': [min(ys), max(ys)],
        'z_mm': [min(zs), max(zs)],
    }


def assert_manifold(triangles, label):
    undirected = {}
    directed = {}
    for triangle in triangles:
        for index in range(3):
            a = triangle[index]
            b = triangle[(index + 1) % 3]
            undirected_key = (a, b) if a <= b else (b, a)
            undirected[undirected_key] = undirected.get(undirected_key, 0) + 1
            directed[(a, b)] = directed.get((a, b), 0) + 1
    bad = [edge for edge, count in undirected.items() if count != 2]
    if bad:
        raise AssertionError(label + ' has %d non-manifold undirected edges' % len(bad))
    for edge in directed:
        if directed.get((edge[1], edge[0]), 0) != 1:
            raise AssertionError(label + ' has an oriented boundary edge')


def validate_bed_fit(bounds, label):
    x_width = bounds['x_mm'][1] - bounds['x_mm'][0]
    y_width = bounds['y_mm'][1] - bounds['y_mm'][0]
    if x_width > BED_LIMIT_MM + 1.0e-9 or y_width > BED_LIMIT_MM + 1.0e-9:
        raise AssertionError(label + ' exceeds the 180 x 180 mm print-bed envelope')
    if bounds['z_mm'][0] < -1.0e-9:
        raise AssertionError(label + ' extends below z=0')


def published(value):
    """Round published floats so the report does not depend on the Python build."""
    if isinstance(value, bool) or not isinstance(value, (float, dict, list, tuple)):
        return value
    if isinstance(value, float):
        rounded = float('%.12g' % value)
        return 0.0 if rounded == 0.0 else rounded
    if isinstance(value, dict):
        return dict((key, published(item)) for key, item in value.items())
    return [published(item) for item in value]


# ---------------------------------------------------------------------------
# Kempe nested-contraparallelogram kinematics
# ---------------------------------------------------------------------------

def circle_intersections(center0, radius0, center1, radius1):
    """Return both circle intersections, or raise if the rigid closure is impossible."""
    dx = center1[0] - center0[0]
    dy = center1[1] - center0[1]
    separation = math.hypot(dx, dy)
    if separation <= 1.0e-12:
        raise ValueError('concentric circle intersection is degenerate')
    if separation > radius0 + radius1 + 1.0e-9:
        raise ValueError('circle closure impossible: centers too far apart')
    if separation < abs(radius0 - radius1) - 1.0e-9:
        raise ValueError('circle closure impossible: one circle inside the other')
    along = (separation * separation + radius0 * radius0 - radius1 * radius1) / (2.0 * separation)
    height_sq = radius0 * radius0 - along * along
    if height_sq < -1.0e-8:
        raise ValueError('circle closure has negative height')
    height = math.sqrt(max(0.0, height_sq))
    ux = dx / separation
    uy = dy / separation
    nx = -uy
    ny = ux
    midpoint_x = center0[0] + along * ux
    midpoint_y = center0[1] + along * uy
    return [
        (midpoint_x + height * nx, midpoint_y + height * ny),
        (midpoint_x - height * nx, midpoint_y - height * ny),
    ]


def polar_angle_deg(point):
    return math.degrees(math.atan2(point[1], point[0])) % 360.0


def unit_ray(angle_deg):
    angle = math.radians(angle_deg)
    return (math.cos(angle), math.sin(angle))


def ray_point(origin, angle_deg, length):
    ux, uy = unit_ray(angle_deg)
    return (origin[0] + length * ux, origin[1] + length * uy)


def collinearity_error_mm(a, b, c):
    """Distance of b from the infinite line through a and c."""
    cross = (c[0] - a[0]) * (b[1] - a[1]) - (c[1] - a[1]) * (b[0] - a[0])
    return abs(cross) / max(distance_2d(a, c), 1.0e-12)


def kempe_pose(theta_deg):
    """Return the exact rigid closure for input angle theta = angle HAB.

    The inverse-kinematic parameter is beta = theta/3, the direction of link
    AC.  Only C is placed directly from beta.  Every other moving joint is then
    closed by circle intersections and by the fixed collinear division points E
    and G.  The returned residuals therefore test the linkage constraints rather
    than merely restating the input trisection.
    """
    if not (SWEEP_MIN_DEG - 1.0e-12 <= theta_deg <= SWEEP_MAX_DEG + 1.0e-12):
        raise ValueError('theta outside the designed operational sweep')
    beta_deg = theta_deg / 3.0
    beta = math.radians(beta_deg)
    a = (0.0, 0.0)
    b = (LEN3_MM, 0.0)

    # Outer contraparallelogram A-B-D-C: AB=CD=r^3 u, AC=BD=r^2 u.
    c = (LEN2_MM * math.cos(beta), LEN2_MM * math.sin(beta))
    d_candidates = circle_intersections(c, LEN3_MM, b, LEN2_MM)
    # The lower-y branch is the crossed (contraparallelogram) assembly over the
    # whole designed sweep.  The other branch is the non-crossing parallelogram
    # mode and is intentionally rejected.
    d = min(d_candidates, key=lambda point: point[1])

    # E is a rigidly fixed point on CD with CE = r u.  The middle cell is
    # A-C-E-F with AC=FE=r^2 u and CE=AF=r u.
    e_fraction = LEN1_MM / LEN3_MM
    e = (c[0] + e_fraction * (d[0] - c[0]), c[1] + e_fraction * (d[1] - c[1]))
    f_candidates = circle_intersections(a, LEN1_MM, e, LEN2_MM)
    f = min(f_candidates, key=lambda point: polar_angle_deg(point))

    # G is a rigidly fixed point on FE with FG = u.  The inner cell is
    # A-F-G-H with AF=HG=r u and FG=AH=u.
    g_fraction = LEN0_MM / LEN2_MM
    g = (f[0] + g_fraction * (e[0] - f[0]), f[1] + g_fraction * (e[1] - f[1]))
    h_candidates = circle_intersections(a, LEN0_MM, g, LEN1_MM)
    h = min(h_candidates, key=lambda point: polar_angle_deg(point))

    angle_c = polar_angle_deg(c)
    angle_f = polar_angle_deg(f)
    angle_h = polar_angle_deg(h)
    length_checks = {
        'AB_fixed_mm': abs(distance_2d(a, b) - LEN3_MM),
        'AC_mm': abs(distance_2d(a, c) - LEN2_MM),
        'CD_mm': abs(distance_2d(c, d) - LEN3_MM),
        'DB_mm': abs(distance_2d(d, b) - LEN2_MM),
        'CE_mm': abs(distance_2d(c, e) - LEN1_MM),
        'AF_mm': abs(distance_2d(a, f) - LEN1_MM),
        'FE_mm': abs(distance_2d(f, e) - LEN2_MM),
        'FG_mm': abs(distance_2d(f, g) - LEN0_MM),
        'AH_mm': abs(distance_2d(a, h) - LEN0_MM),
        'HG_mm': abs(distance_2d(h, g) - LEN1_MM),
    }
    angle_checks = {
        'C_minus_beta_deg': abs(angle_c - beta_deg),
        'F_minus_2beta_deg': abs(angle_f - 2.0 * beta_deg),
        'H_minus_3beta_deg': abs(angle_h - 3.0 * beta_deg),
        'gap_BAC_minus_gap_CAF_deg': abs((angle_c - 0.0) - (angle_f - angle_c)),
        'gap_CAF_minus_gap_FAH_deg': abs((angle_f - angle_c) - (angle_h - angle_f)),
    }
    return {
        'theta_deg': theta_deg,
        'beta_deg': beta_deg,
        'A': a, 'B': b, 'C': c, 'D': d, 'E': e, 'F': f, 'G': g, 'H': h,
        'angle_c_deg': angle_c,
        'angle_f_deg': angle_f,
        'angle_h_deg': angle_h,
        'max_angle_residual_deg': max(angle_checks.values()),
        'angle_residuals': angle_checks,
        'max_link_length_error_mm': max(length_checks.values()),
        'length_errors': length_checks,
        'collinearity_error_mm': max(collinearity_error_mm(c, e, d), collinearity_error_mm(f, g, e)),
    }


def sweep_thetas(sample_count=SWEEP_SAMPLES):
    return [SWEEP_MIN_DEG + (SWEEP_MAX_DEG - SWEEP_MIN_DEG) * index / (sample_count - 1) for index in range(sample_count)]


def math_audit(sample_count=SWEEP_SAMPLES):
    samples = [kempe_pose(theta) for theta in sweep_thetas(sample_count)]
    return {
        'sample_count': sample_count,
        'theta_min_deg': SWEEP_MIN_DEG,
        'theta_max_deg': SWEEP_MAX_DEG,
        'beta_min_deg': SWEEP_MIN_DEG / 3.0,
        'beta_max_deg': SWEEP_MAX_DEG / 3.0,
        # Rounded to 1e-12 so the tracked JSON is identical on every platform
        # (the raw value is ~3e-13 and differs in the last digits between
        # machines); the generator asserts the raw value is below the bound.
        'max_abs_angle_residual_deg': round(max(s['max_angle_residual_deg'] for s in samples), 12),
        'residual_bound_deg': 1.0e-12,
        'residual_note': 'raw double-precision closure residual is asserted below residual_bound_deg; the stored value is rounded to that bound',
        'max_link_length_error_mm': round(max(s['max_link_length_error_mm'] for s in samples), 12),
        'max_collinearity_error_mm': round(max(s['collinearity_error_mm'] for s in samples), 12),
        'exact_ratio_specification': 'inner:middle:outer short sides = 1:r:r^2 with r=2; characteristic lengths 9:18:36:72 mm',
    }


# ---------------------------------------------------------------------------
# Joint architecture: tiers, standoff hubs, flush pins, base supports
# ---------------------------------------------------------------------------

LINK_LABELS = {
    'ah_ray': 'AH input ray (tier 0)',
    'db': 'DB outer short link (tier 0)',
    'hg': 'HG inner long link (tier 1)',
    'fe': 'FE middle long link (tier 2)',
    'af_ray': 'AF middle ray (tier 3)',
    'cd': 'CD outer long link (tier 4)',
    'ac_ray': 'AC outer ray (tier 5)',
}

# Every link is a union of capsules along its local x axis: (x_a, x_b, radius).
# Bools sit at the kinematic pivot distances; the three rays taper to a spike
# that reaches past the 62 mm tick radius.
LINK_CAPSULES = {
    'ah_ray': [(0.0, 0.0, BOSS_RADIUS_MM), (LEN0_MM, LEN0_MM, BOSS_RADIUS_MM),
               (LEN0_MM, 20.0, 2.4), (20.0, 32.0, 2.0), (32.0, 44.0, 1.7),
               (44.0, POINTER_TIP_MM, 1.4), (58.0, POINTER_TIP_MM, 1.2)],
    'af_ray': [(0.0, 0.0, AF_A_BOSS_RADIUS_MM), (LEN1_MM, LEN1_MM, BOSS_RADIUS_MM),
               (0.0, LEN1_MM, WEB_RADIUS_MM), (LEN1_MM, 28.0, 2.4), (28.0, 38.0, 2.0),
               (38.0, 48.0, 1.7), (48.0, POINTER_TIP_MM, 1.4), (58.0, POINTER_TIP_MM, 1.2)],
    'ac_ray': [(0.0, 0.0, BOSS_RADIUS_MM), (LEN2_MM, LEN2_MM, BOSS_RADIUS_MM),
               (0.0, LEN2_MM, WEB_RADIUS_MM), (LEN2_MM, 46.0, 2.4), (46.0, 54.0, 1.8),
               (54.0, POINTER_TIP_MM, 1.4), (58.0, POINTER_TIP_MM, 1.2)],
    'hg': [(0.0, 0.0, BOSS_RADIUS_MM), (LEN1_MM, LEN1_MM, BOSS_RADIUS_MM), (0.0, LEN1_MM, WEB_RADIUS_MM)],
    'fe': [(0.0, 0.0, BOSS_RADIUS_MM), (LEN0_MM, LEN0_MM, BOSS_RADIUS_MM),
           (LEN2_MM, LEN2_MM, BOSS_RADIUS_MM), (0.0, LEN2_MM, WEB_RADIUS_MM)],
    'cd': [(0.0, 0.0, BOSS_RADIUS_MM), (LEN1_MM, LEN1_MM, BOSS_RADIUS_MM),
           (LEN3_MM, LEN3_MM, BOSS_RADIUS_MM), (0.0, LEN3_MM, WEB_RADIUS_MM)],
    'db': [(0.0, 0.0, BOSS_RADIUS_MM), (LEN2_MM, LEN2_MM, BOSS_RADIUS_MM), (0.0, LEN2_MM, WEB_RADIUS_MM)],
}
RAY_LINKS = ('ah_ray', 'af_ray', 'ac_ray')

# Local x position of every bore on every link.
LINK_JOINT_X = {
    'ah_ray': {'A': 0.0, 'H': LEN0_MM},
    'db': {'D': 0.0, 'B': LEN2_MM},
    'hg': {'H': 0.0, 'G': LEN1_MM},
    'fe': {'F': 0.0, 'G': LEN0_MM, 'E': LEN2_MM},
    'af_ray': {'A': 0.0, 'F': LEN1_MM},
    'cd': {'C': 0.0, 'E': LEN1_MM, 'D': LEN3_MM},
    'ac_ray': {'A': 0.0, 'C': LEN2_MM},
}

# Pin joints: the upper link is pinned from above onto the lower element.
JOINTS = {
    'A': {'upper': 'ac_ray', 'lower': 'base', 'point': 'A', 'note': 'fixed input stack: base, AH, AF, AC on one pin'},
    'B': {'upper': 'db', 'lower': 'base', 'point': 'B', 'note': 'fixed outer pivot'},
    'C': {'upper': 'ac_ray', 'lower': 'cd', 'point': 'C', 'note': 'adjacent tiers'},
    'D': {'upper': 'cd', 'lower': 'db', 'point': 'D', 'note': 'spans tiers 1-3 on an 11.4 mm standoff hub'},
    'E': {'upper': 'cd', 'lower': 'fe', 'point': 'E', 'note': 'spans tier 3 on a 4.2 mm standoff hub'},
    'F': {'upper': 'af_ray', 'lower': 'fe', 'point': 'F', 'note': 'adjacent tiers'},
    'G': {'upper': 'fe', 'lower': 'hg', 'point': 'G', 'note': 'adjacent tiers'},
    'H': {'upper': 'hg', 'lower': 'ah_ray', 'point': 'H', 'note': 'adjacent tiers'},
}
A_STACK = ('base', 'ah_ray', 'af_ray', 'ac_ray')


def element_top_z(name):
    return BASE_THICKNESS_MM if name == 'base' else tier_top_z(TIER_OF[name])


def element_bottom_z(name):
    return 0.0 if name == 'base' else tier_bottom_z(TIER_OF[name])


def round6(value):
    return round(value + 0.0, 6)


def joint_pin_spec(joint):
    spec = JOINTS[joint]
    upper_shoulder = element_top_z(spec['upper']) - FLANGE_CB_DEPTH_MM
    lower_ceiling = element_bottom_z(spec['lower']) + RIDGE_CB_DEPTH_MM
    stack = round6(upper_shoulder - lower_ceiling)
    length = round6(FLANGE_THICKNESS_MM + stack + PIN_AXIAL_PLAY_MM + RIDGE_REGION_MM)
    return {
        'joint': joint,
        'upper': spec['upper'],
        'lower': spec['lower'],
        'upper_shoulder_z_mm': round6(upper_shoulder),
        'lower_counterbore_ceiling_z_mm': round6(lower_ceiling),
        'retained_stack_mm': stack,
        'pin_length_mm': length,
        'flange_z_mm': [round6(upper_shoulder), round6(upper_shoulder + FLANGE_THICKNESS_MM)],
        'shank_z_mm': [round6(lower_ceiling - PIN_AXIAL_PLAY_MM), round6(upper_shoulder)],
        'ridge_z_mm': [round6(lower_ceiling - PIN_AXIAL_PLAY_MM - RIDGE_CATCH_RAMP_MM - RIDGE_BAND_MM),
                       round6(lower_ceiling - PIN_AXIAL_PLAY_MM - RIDGE_CATCH_RAMP_MM)],
        'tip_z_mm': [round6(lower_ceiling - PIN_AXIAL_PLAY_MM - RIDGE_REGION_MM),
                     round6(lower_ceiling - PIN_AXIAL_PLAY_MM - RIDGE_CATCH_RAMP_MM - RIDGE_BAND_MM)],
        'pin_lowest_z_mm': round6(lower_ceiling - PIN_AXIAL_PLAY_MM - RIDGE_REGION_MM),
        'lower_bottom_z_mm': round6(element_bottom_z(spec['lower'])),
    }


PIN_SPECS = {joint: joint_pin_spec(joint) for joint in JOINTS}


def pin_type_name(stack):
    return {
        PIN_SPECS['A']['retained_stack_mm']: 'A_long',
        PIN_SPECS['B']['retained_stack_mm']: 'B_base',
        PIN_SPECS['D']['retained_stack_mm']: 'D_span',
        PIN_SPECS['E']['retained_stack_mm']: 'E_span',
        PIN_SPECS['C']['retained_stack_mm']: 'short',
    }[stack]


def link_bores(name):
    """Bore features for every joint of a link, derived from the architecture."""
    bores = []
    for joint, x in LINK_JOINT_X[name].items():
        bore = {'joint': joint, 'x': x, 'flange_cb': False, 'ridge_cb': False, 'hub_height_mm': 0.0}
        if joint == 'A':
            # A stack bottom to top: base collar carries AH, the base pier
            # carries AF, and AF's standoff hub carries AC.
            index = A_STACK.index(name)
            if index == len(A_STACK) - 1:
                bore['flange_cb'] = True
            if name == 'af_ray':
                bore['hub_height_mm'] = element_bottom_z('ac_ray') - element_top_z('af_ray')
        else:
            spec = JOINTS[joint]
            if name == spec['upper']:
                bore['flange_cb'] = True
            else:
                bore['ridge_cb'] = True
                bore['hub_height_mm'] = element_bottom_z(spec['upper']) - element_top_z(name)
        bores.append(bore)
    return bores


def link_placement(name, pose):
    """World origin and direction (degrees) of a link's local x axis at a pose."""
    points = {
        'ah_ray': (pose['A'], pose['angle_h_deg']),
        'af_ray': (pose['A'], pose['angle_f_deg']),
        'ac_ray': (pose['A'], pose['angle_c_deg']),
        'hg': (pose['H'], math.degrees(math.atan2(pose['G'][1] - pose['H'][1], pose['G'][0] - pose['H'][0]))),
        'fe': (pose['F'], math.degrees(math.atan2(pose['E'][1] - pose['F'][1], pose['E'][0] - pose['F'][0]))),
        'cd': (pose['C'], math.degrees(math.atan2(pose['D'][1] - pose['C'][1], pose['D'][0] - pose['C'][0]))),
        'db': (pose['D'], math.degrees(math.atan2(pose['B'][1] - pose['D'][1], pose['B'][0] - pose['D'][0]))),
    }
    return points[name]


def fixed_pivot_on_plate(label):
    origin = FIXED_ORIGIN_ON_PLATE
    if label == 'A':
        return origin
    return (origin[0] + FIXED_PIVOT_SPACING_MM, origin[1])


def absolute_mechanism_point(point):
    return (FIXED_ORIGIN_ON_PLATE[0] + point[0], FIXED_ORIGIN_ON_PLATE[1] + point[1])


def db_rib_centerline(samples=61):
    """Guide rib under the DB link's moving end: D's path offset toward B.

    The rib stays 3.9..4.9 mm from D, inside the flat bottom annulus of the
    DB boss (outside its 3.6 mm counterbore, inside its 5.2 mm rim) at every
    pose, so DB always rests on it.
    """
    line = []
    for theta in sweep_thetas(samples):
        pose = kempe_pose(theta)
        d = pose['D']
        b = pose['B']
        toward_b = (b[0] - d[0], b[1] - d[1])
        length = math.hypot(*toward_b)
        unit = (toward_b[0] / length, toward_b[1] / length)
        line.append(absolute_mechanism_point((d[0] + DB_RIB_OFFSET_MM * unit[0], d[1] + DB_RIB_OFFSET_MM * unit[1])))
    return line


def ah_rib_centerline(samples=52):
    origin = FIXED_ORIGIN_ON_PLATE
    mid = 0.5 * (AH_RIB_INNER_MM + AH_RIB_OUTER_MM)
    return [
        (origin[0] + mid * math.cos(math.radians(degree)), origin[1] + mid * math.sin(math.radians(degree)))
        for degree in [AH_RIB_AZIMUTH_DEG[0] + (AH_RIB_AZIMUTH_DEG[1] - AH_RIB_AZIMUTH_DEG[0]) * index / (samples - 1) for index in range(samples)]
    ]


def pier_polygon(inner=PIER_INNER_MM, outer=PIER_OUTER_MM, segments=6):
    origin = FIXED_ORIGIN_ON_PLATE
    start, end = PIER_AZIMUTH_DEG
    points = []
    for index in range(segments + 1):
        angle = math.radians(start + (end - start) * index / segments)
        points.append((origin[0] + inner * math.cos(angle), origin[1] + inner * math.sin(angle)))
    for index in range(segments, -1, -1):
        angle = math.radians(start + (end - start) * index / segments)
        points.append((origin[0] + outer * math.cos(angle), origin[1] + outer * math.sin(angle)))
    return counter_clockwise_loop(points)


def strip_polygon(centerline, half_width):
    """CCW outline of a constant-width strip along a polyline."""
    left = []
    right = []
    count = len(centerline)
    for index, point in enumerate(centerline):
        before = centerline[max(0, index - 1)]
        after = centerline[min(count - 1, index + 1)]
        dx = after[0] - before[0]
        dy = after[1] - before[1]
        length = math.hypot(dx, dy)
        if length <= 0.0:
            raise ValueError('degenerate strip centerline')
        nx = -dy / length
        ny = dx / length
        left.append((point[0] + half_width * nx, point[1] + half_width * ny))
        right.append((point[0] - half_width * nx, point[1] - half_width * ny))
    return counter_clockwise_loop(left + list(reversed(right)))


def arc_rib_polygon(inner=AH_RIB_INNER_MM, outer=AH_RIB_OUTER_MM, segments=52):
    origin = FIXED_ORIGIN_ON_PLATE
    start, end = AH_RIB_AZIMUTH_DEG
    points = []
    for index in range(segments + 1):
        angle = math.radians(start + (end - start) * index / segments)
        points.append((origin[0] + inner * math.cos(angle), origin[1] + inner * math.sin(angle)))
    for index in range(segments, -1, -1):
        angle = math.radians(start + (end - start) * index / segments)
        points.append((origin[0] + outer * math.cos(angle), origin[1] + outer * math.sin(angle)))
    return counter_clockwise_loop(points)


# ---------------------------------------------------------------------------
# Plan distance between collision primitives
# ---------------------------------------------------------------------------

def point_segment_distance_2d(point, start, end):
    vx = end[0] - start[0]
    vy = end[1] - start[1]
    wx = point[0] - start[0]
    wy = point[1] - start[1]
    denominator = vx * vx + vy * vy
    if denominator <= 0.0:
        return math.hypot(wx, wy)
    parameter = (wx * vx + wy * vy) / denominator
    parameter = max(0.0, min(1.0, parameter))
    return math.hypot(wx - parameter * vx, wy - parameter * vy)


def orientation_2d(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect_2d(a, b, c, d):
    ab_c = orientation_2d(a, b, c)
    ab_d = orientation_2d(a, b, d)
    cd_a = orientation_2d(c, d, a)
    cd_b = orientation_2d(c, d, b)
    if ab_c * ab_d < 0.0 and cd_a * cd_b < 0.0:
        return True
    # Collinear touching counts as intersecting for a clearance audit.
    if ab_c == 0.0 and min(a[0], b[0]) - 1e-12 <= c[0] <= max(a[0], b[0]) + 1e-12 and min(a[1], b[1]) - 1e-12 <= c[1] <= max(a[1], b[1]) + 1e-12:
        return True
    if ab_d == 0.0 and min(a[0], b[0]) - 1e-12 <= d[0] <= max(a[0], b[0]) + 1e-12 and min(a[1], b[1]) - 1e-12 <= d[1] <= max(a[1], b[1]) + 1e-12:
        return True
    return False


def segment_distance_2d(a, b, c, d):
    if segments_intersect_2d(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance_2d(a, c, d),
        point_segment_distance_2d(b, c, d),
        point_segment_distance_2d(c, a, b),
        point_segment_distance_2d(d, a, b),
    )


def point_in_polygon_2d(point, polygon):
    inside = False
    count = len(polygon)
    for index in range(count):
        a = polygon[index]
        b = polygon[(index + 1) % count]
        if (a[1] > point[1]) != (b[1] > point[1]):
            crossing_x = a[0] + (point[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if point[0] < crossing_x:
                inside = not inside
    return inside


def circle_polygon_gap(circle, polygon):
    cx, cy, radius = circle
    if point_in_polygon_2d((cx, cy), polygon):
        return -radius
    count = len(polygon)
    best = float('inf')
    for index in range(count):
        best = min(best, point_segment_distance_2d((cx, cy), polygon[index], polygon[(index + 1) % count]))
    return best - radius


def capsule_polygon_gap(capsule, polygon):
    ax, ay, bx, by, radius = capsule
    count = len(polygon)
    for index in range(count):
        c = polygon[index]
        d = polygon[(index + 1) % count]
        if segments_intersect_2d((ax, ay), (bx, by), c, d):
            return -radius
    best = min(point_segment_distance_2d(c, (ax, ay), (bx, by)) for c in polygon)
    for index in range(count):
        best = min(best, point_segment_distance_2d((ax, ay), polygon[index], polygon[(index + 1) % count]))
        best = min(best, point_segment_distance_2d((bx, by), polygon[index], polygon[(index + 1) % count]))
    if point_in_polygon_2d((ax, ay), polygon) or point_in_polygon_2d((bx, by), polygon):
        return -radius
    return best - radius


def plan_gap(first, second):
    """Planar clearance between two primitives (negative means overlap)."""
    kinds = (first['kind'], second['kind'])
    if kinds == ('circle', 'circle'):
        cx, cy, r1 = first['data']
        dx, dy, r2 = second['data']
        return math.hypot(cx - dx, cy - dy) - r1 - r2
    if kinds == ('capsule', 'capsule'):
        ax, ay, bx, by, r1 = first['data']
        cx, cy, dx, dy, r2 = second['data']
        return segment_distance_2d((ax, ay), (bx, by), (cx, cy), (dx, dy)) - r1 - r2
    if kinds == ('circle', 'capsule'):
        cx, cy, r1 = first['data']
        ax, ay, bx, by, r2 = second['data']
        return point_segment_distance_2d((cx, cy), (ax, ay), (bx, by)) - r1 - r2
    if kinds == ('capsule', 'circle'):
        ax, ay, bx, by, r1 = first['data']
        cx, cy, r2 = second['data']
        return point_segment_distance_2d((cx, cy), (ax, ay), (bx, by)) - r1 - r2
    if kinds == ('circle', 'poly'):
        return circle_polygon_gap(first['data'], second['data'])
    if kinds == ('poly', 'circle'):
        return circle_polygon_gap(second['data'], first['data'])
    if kinds == ('capsule', 'poly'):
        return capsule_polygon_gap(first['data'], second['data'])
    if kinds == ('poly', 'capsule'):
        return capsule_polygon_gap(second['data'], first['data'])
    raise ValueError('unsupported primitive pair ' + repr(kinds))


def z_gap(first, second):
    return max(first['z0'], second['z0']) - min(first['z1'], second['z1'])


# ---------------------------------------------------------------------------
# Hardware-level interference model
# ---------------------------------------------------------------------------

def make_prim(owner, joints, role, kind, data, z0, z1, label, rests=None):
    """One collision solid.  `rests` names the single link allowed to sit on a support."""
    return {
        'owner': owner, 'joints': frozenset(joints), 'role': role, 'kind': kind,
        'data': data, 'z0': z0, 'z1': z1, 'label': label, 'rests': rests,
    }


def base_primitives():
    prims = [make_prim('base', ('A', 'B'), 'base_plate', 'poly',
                      [(0.0, 0.0), (BASE_WIDTH_MM, 0.0), (BASE_WIDTH_MM, BASE_HEIGHT_MM), (0.0, BASE_HEIGHT_MM)],
                      0.0, BASE_THICKNESS_MM, 'base plate')]
    for label in ('A', 'B'):
        center = fixed_pivot_on_plate(label)
        prims.append(make_prim('base', (label,), 'base_collar', 'circle', (center[0], center[1], COLLAR_RADIUS_MM),
                               BASE_THICKNESS_MM, BASE_THICKNESS_MM + COLLAR_HEIGHT_MM, label + ' collar',
                               rests='ah_ray' if label == 'A' else 'db'))
    rib = ah_rib_centerline()
    rib_radius = 0.5 * (AH_RIB_OUTER_MM - AH_RIB_INNER_MM)
    for index in range(len(rib) - 1):
        prims.append(make_prim('base', ('H',), 'base_rib', 'capsule',
                               (rib[index][0], rib[index][1], rib[index + 1][0], rib[index + 1][1], rib_radius),
                               BASE_THICKNESS_MM, BASE_THICKNESS_MM + COLLAR_HEIGHT_MM, 'AH guide rib', rests='ah_ray'))
    rib = db_rib_centerline()
    for index in range(len(rib) - 1):
        prims.append(make_prim('base', ('D',), 'base_rib', 'capsule',
                               (rib[index][0], rib[index][1], rib[index + 1][0], rib[index + 1][1], DB_RIB_HALF_WIDTH_MM),
                               BASE_THICKNESS_MM, BASE_THICKNESS_MM + COLLAR_HEIGHT_MM, 'DB guide rib', rests='db'))
    prims.append(make_prim('base', ('A',), 'base_pier', 'poly', pier_polygon(),
                           BASE_THICKNESS_MM, PIER_TOP_Z_MM, 'AF standoff pier', rests='af_ray'))
    return prims


def link_primitives(name, pose):
    origin, angle = link_placement(name, pose)
    origin = absolute_mechanism_point(origin)
    z0 = tier_bottom_z(TIER_OF[name])
    z1 = z0 + LINK_THICKNESS_MM
    prims = []
    bores = link_bores(name)
    for xa, xb, radius in LINK_CAPSULES[name]:
        joints = [bore['joint'] for bore in bores if xa - radius - 1e-9 <= bore['x'] <= xb + radius + 1e-9]
        a = transformed_point((xa, 0.0), angle, origin)
        b = transformed_point((xb, 0.0), angle, origin)
        prims.append(make_prim(name, joints, 'link_body', 'capsule', (a[0], a[1], b[0], b[1], radius), z0, z1,
                               LINK_LABELS[name] + ' capsule'))
    for bore in bores:
        if bore['hub_height_mm'] > 0.0:
            center = transformed_point((bore['x'], 0.0), angle, origin)
            prims.append(make_prim(name, (bore['joint'],), 'standoff_hub', 'circle',
                                   (center[0], center[1], HUB_RADIUS_MM), z1, z1 + bore['hub_height_mm'],
                                   LINK_LABELS[name] + ' hub at ' + bore['joint'],
                                   rests=JOINTS[bore['joint']]['upper'] if bore['joint'] in JOINTS else 'ac_ray'))
    return prims


def joint_world_point(joint, pose):
    if joint in ('A', 'B'):
        return fixed_pivot_on_plate(joint)
    return absolute_mechanism_point(pose[joint])


def pin_primitives(joint, pose):
    spec = PIN_SPECS[joint]
    x, y = joint_world_point(joint, pose)
    owner = 'pin_' + joint
    return [
        make_prim(owner, (joint,), 'pin_flange', 'circle', (x, y, FLANGE_RADIUS_MM), spec['flange_z_mm'][0], spec['flange_z_mm'][1], joint + ' pin flange'),
        make_prim(owner, (joint,), 'pin_shank', 'circle', (x, y, PIN_SHAFT_RADIUS_MM), spec['shank_z_mm'][0], spec['shank_z_mm'][1], joint + ' pin shank'),
        make_prim(owner, (joint,), 'pin_ridge', 'circle', (x, y, RIDGE_RADIUS_MM), spec['ridge_z_mm'][0], spec['ridge_z_mm'][1], joint + ' pin ridge'),
        make_prim(owner, (joint,), 'pin_tip', 'circle', (x, y, FINGER_RADIUS_MM), spec['tip_z_mm'][0], spec['tip_z_mm'][1], joint + ' pin tip'),
    ]


def exempt_pair(first, second):
    # Same solid, the joined pair at a shared joint, or the one link designed
    # to rest on a support (its plate bottom is exactly the support's top).
    if first['owner'] == second['owner']:
        return True
    if first['joints'] & second['joints']:
        return True
    return first.get('rests') == second['owner'] or second.get('rests') == first['owner']


def pose_primitives(pose):
    prims = list(base_primitives())
    for name in TIER_OF:
        prims.extend(link_primitives(name, pose))
    for joint in JOINTS:
        prims.extend(pin_primitives(joint, pose))
    return prims


def pair_category(first, second):
    roles = sorted((first['role'], second['role']))
    owners = sorted((first['owner'] if not first['owner'].startswith('pin_') else 'pin', second['owner'] if not second['owner'].startswith('pin_') else 'pin'))
    return roles[0] + '/' + roles[1] + ' (' + owners[0] + ' vs ' + owners[1] + ')'


def hardware_collision_audit(sample_count=SWEEP_SAMPLES):
    """Sweep every link, hub, pin and base feature against every non-joined solid.

    Two solids collide when their Z ranges are closer than MIN_CLEARANCE_MM and
    their plan footprints are closer than MIN_CLEARANCE_MM at the same pose.
    Primitives that share a joint tag are the joined pair (or its designated
    resting contact) and are the only exemptions.
    """
    thetas = sweep_thetas(sample_count)
    template = pose_primitives(kempe_pose(thetas[0]))
    pairs = []
    for first_index in range(len(template)):
        for second_index in range(first_index + 1, len(template)):
            first = template[first_index]
            second = template[second_index]
            if exempt_pair(first, second):
                continue
            if z_gap(first, second) < MIN_CLEARANCE_MM:
                pairs.append((first_index, second_index))
    separated = [
        (i, j) for i in range(len(template)) for j in range(i + 1, len(template))
        if not exempt_pair(template[i], template[j]) and z_gap(template[i], template[j]) >= MIN_CLEARANCE_MM
    ]
    violations = []
    checks = 0
    minimum_keys = {}
    minimums = {}
    tightest = []
    for theta in thetas:
        prims = pose_primitives(kempe_pose(theta))
        published_theta = round(theta, 4)
        for first_index, second_index in pairs:
            first = prims[first_index]
            second = prims[second_index]
            gap = plan_gap(first, second)
            checks += 1
            category = pair_category(first, second)
            comparison_gap = published(gap)
            published_gap = round(comparison_gap, 4)
            candidate_key = (comparison_gap, published_theta, first['label'], second['label'])
            if category not in minimum_keys or candidate_key < minimum_keys[category]:
                minimum_keys[category] = candidate_key
                minimums[category] = {
                    'min_planar_gap_mm': published_gap,
                    'at_theta_deg': published_theta,
                    'pair': [first['label'], second['label']],
                    'z_ranges_mm': [[first['z0'], first['z1']], [second['z0'], second['z1']]],
                }
            if comparison_gap < 2.0:
                tightest.append((comparison_gap, published_theta, first['label'], second['label']))
            if gap < MIN_CLEARANCE_MM:
                violations.append({'theta_deg': theta, 'pair': [first['label'], second['label']], 'planar_gap_mm': gap})
        tightest.sort()
        del tightest[12:]
    # Informational: smallest vertical gap among solids that overlap in plan.
    vertical_probe = sweep_thetas(121)
    vertical_min = None
    vertical_key = None
    for theta in vertical_probe:
        prims = pose_primitives(kempe_pose(theta))
        published_theta = round(theta, 4)
        for first_index, second_index in separated:
            gap = plan_gap(prims[first_index], prims[second_index])
            if gap < 0.0:
                zg = z_gap(prims[first_index], prims[second_index])
                comparison_z_gap = published(zg)
                published_z_gap = round(comparison_z_gap, 4)
                candidate_key = (comparison_z_gap, published_theta, prims[first_index]['label'], prims[second_index]['label'])
                if vertical_key is None or candidate_key < vertical_key:
                    vertical_key = candidate_key
                    vertical_min = {
                        'min_vertical_gap_mm': published_z_gap,
                        'at_theta_deg': published_theta,
                        'pair': [prims[first_index]['label'], prims[second_index]['label']],
                    }
    return {
        'sample_count': sample_count,
        'theta_min_deg': SWEEP_MIN_DEG,
        'theta_max_deg': SWEEP_MAX_DEG,
        'clearance_rule_mm': MIN_CLEARANCE_MM,
        'primitive_count': len(template),
        'z_overlapping_pair_count': len(pairs),
        'planar_checks': checks,
        'collision_violations': len(violations),
        'violations': violations[:20],
        'min_planar_gap_mm': min(record['min_planar_gap_mm'] for record in minimums.values()),
        'min_vertical_gap_between_plan_overlapping_solids_mm': vertical_min,
        'tightest_pairs': [
            {'planar_gap_mm': round(gap, 4), 'theta_deg': round(theta, 4), 'pair': [a, b]} for gap, theta, a, b in tightest
        ],
        'minimum_gap_by_category': minimums,
        'metadata_tie_rule': 'minimum and tightest-pair ties are ordered by 12-significant-digit gap, theta, then pair name; collision violations are evaluated on unrounded geometry',
        'exemption_rule': 'primitives sharing an owner or a joint tag are the joined pair; a support is exempt only from the single link designed to rest on it; every other pair is tested',
    }


def support_contact_audit(sample_count=SWEEP_SAMPLES):
    """Verify each designed resting contact stays engaged over the sweep."""
    rib = db_rib_centerline(241)
    rib_min = float('inf')
    rib_max = 0.0
    for theta in sweep_thetas(sample_count):
        d = absolute_mechanism_point(kempe_pose(theta)['D'])
        nearest = min(math.hypot(point[0] - d[0], point[1] - d[1]) for point in rib)
        rib_min = min(rib_min, nearest)
        rib_max = max(rib_max, nearest)
    ah_inner = AH_RIB_INNER_MM - LEN0_MM
    ah_outer = AH_RIB_OUTER_MM - LEN0_MM
    return {
        'db_rib_distance_from_D_mm': [round(rib_min - DB_RIB_HALF_WIDTH_MM, 4), round(rib_max + DB_RIB_HALF_WIDTH_MM, 4)],
        'db_boss_flat_annulus_mm': [RIDGE_CB_RADIUS_MM, BOSS_RADIUS_MM],
        'ah_rib_distance_from_H_mm': [round(ah_inner, 4), round(ah_outer, 4)],
        'pier_outer_radius_mm': PIER_OUTER_MM,
        'af_A_boss_radius_mm': AF_A_BOSS_RADIUS_MM,
        'engaged': (rib_min - DB_RIB_HALF_WIDTH_MM >= RIDGE_CB_RADIUS_MM + MIN_CLEARANCE_MM - 1e-9
                    and rib_max + DB_RIB_HALF_WIDTH_MM <= BOSS_RADIUS_MM - 0.2 + 1e-9
                    and ah_inner >= RIDGE_CB_RADIUS_MM + MIN_CLEARANCE_MM - 1e-9
                    and ah_outer <= BOSS_RADIUS_MM - 0.2 + 1e-9
                    and PIER_OUTER_MM <= AF_A_BOSS_RADIUS_MM - MIN_CLEARANCE_MM + 1e-9),
    }


def architecture_audit():
    """Static checks: wall thickness, flush pins, tier separation, hub fit."""
    problems = []
    if BOSS_RADIUS_MM - FLANGE_CB_RADIUS_MM < 1.6 - 1e-9:
        problems.append('boss wall around flange counterbore below 1.6 mm')
    if BOSS_RADIUS_MM - RIDGE_CB_RADIUS_MM < 1.6 - 1e-9:
        problems.append('boss wall around ridge counterbore below 1.6 mm')
    if HUB_RADIUS_MM - BORE_RADIUS_MM < 1.6 - 1e-9:
        problems.append('hub wall below 1.6 mm')
    if COLLAR_RADIUS_MM - BORE_RADIUS_MM < 1.6 - 1e-9:
        problems.append('collar wall below 1.6 mm')
    if TIER_GAP_MM < MIN_CLEARANCE_MM or BASE_GAP_MM < MIN_CLEARANCE_MM:
        problems.append('tier or base gap below minimum clearance')
    if PIN_DIAMETRAL_CLEARANCE_MM < MIN_CLEARANCE_MM:
        problems.append('pin diametral clearance below minimum')
    if RIDGE_CB_DEPTH_MM < PIN_AXIAL_PLAY_MM + RIDGE_REGION_MM + 0.05:
        problems.append('ridge counterbore too shallow for a flush tip')
    if RIDGE_CATCH_ANGLE_DEG > 43.0 or COUNTERBORE_CONE_ANGLE_DEG > 43.0:
        problems.append('snap-ridge print transition exceeds 43 degrees from vertical')
    if RIDGE_RADIUS_MM - BORE_RADIUS_MM < 0.2:
        problems.append('ridge catch below 0.2 mm')
    for joint, spec in PIN_SPECS.items():
        if spec['pin_lowest_z_mm'] < spec['lower_bottom_z_mm'] - 1e-9:
            problems.append(joint + ' pin protrudes below its lower element')
        if spec['flange_z_mm'][1] > element_top_z(spec['upper']) + 1e-9:
            problems.append(joint + ' flange protrudes above its upper link')
        if abs(spec['pin_lowest_z_mm'] - spec['lower_bottom_z_mm'] - (RIDGE_CB_DEPTH_MM - PIN_AXIAL_PLAY_MM - RIDGE_REGION_MM)) > 1e-9:
            problems.append(joint + ' pin seating inconsistent')
    for name in TIER_OF:
        for bore in link_bores(name):
            if bore['hub_height_mm'] > 0.0 and bore['flange_cb']:
                problems.append(name + ' bore cannot carry a hub and a flange counterbore')
    return {'problems': problems, 'ok': not problems}


# ---------------------------------------------------------------------------
# Assembly feasibility audit
# ---------------------------------------------------------------------------

# AF is seated before CD: below 37 degrees the AF ray's footprint overlaps
# CD's C-boss, but CD can always be lowered past AF because it sits above it.
ASSEMBLY_STEPS = [
    ('place', 'db'), ('pin', 'B'), ('place', 'ah_ray'), ('place', 'hg'), ('pin', 'H'),
    ('place', 'fe'), ('pin', 'G'), ('place', 'af_ray'), ('pin', 'F'),
    ('place', 'cd'), ('pin', 'D'), ('pin', 'E'),
    ('place', 'ac_ray'), ('pin', 'C'), ('pin', 'A'),
]
# The insertion column is the flange's own swept circle; the standard
# clearance rule is applied to it like every other pair.
INSERTION_COLUMN_RADIUS_MM = FLANGE_RADIUS_MM


def assembly_audit(sample_count=241):
    thetas = sweep_thetas(sample_count)
    placed = []
    inserted = []
    steps = []
    for kind, item in ASSEMBLY_STEPS:
        blocked = []
        for theta in thetas:
            pose = kempe_pose(theta)
            if kind == 'place':
                incoming = link_primitives(item, pose)
                obstacles = []
                for name in placed:
                    if TIER_OF[name] > TIER_OF[item]:
                        obstacles.extend(link_primitives(name, pose))
                obstacles.extend(base_primitives())
                # A lowered link can only strike solids that rise above its
                # final bottom face; supports it lands on end exactly there.
                for obstacle in obstacles:
                    struck = False
                    for prim in incoming:
                        if exempt_pair(prim, obstacle):
                            continue
                        if obstacle['z1'] > prim['z0'] + MIN_CLEARANCE_MM and plan_gap(prim, obstacle) < MIN_CLEARANCE_MM:
                            blocked.append((theta, prim['label'], obstacle['label']))
                            struck = True
                            break
                    if struck:
                        break
            else:
                spec = PIN_SPECS[item]
                x, y = joint_world_point(item, pose)
                column = make_prim('column', (item,), 'column', 'circle', (x, y, INSERTION_COLUMN_RADIUS_MM),
                                   element_top_z(spec['upper']), STACK_TOP_Z_MM + 5.0, item + ' insertion column')
                obstacles = list(base_primitives())
                for name in placed:
                    obstacles.extend(link_primitives(name, pose))
                for joint in inserted:
                    obstacles.extend(pin_primitives(joint, pose))
                # Only solids that actually rise into the column can be struck;
                # the upper link the column starts from ends exactly there.
                for obstacle in obstacles:
                    if exempt_pair(column, obstacle):
                        continue
                    if z_gap(column, obstacle) < 1.0e-9 and plan_gap(column, obstacle) < MIN_CLEARANCE_MM:
                        blocked.append((theta, column['label'], obstacle['label']))
                        break
        if kind == 'place':
            placed.append(item)
        else:
            inserted.append(item)
        clear = [theta for theta in thetas if not any(b[0] == theta for b in blocked)]
        steps.append({
            'step': len(steps) + 1,
            'action': ('place ' + item) if kind == 'place' else ('insert ' + item + ' pin'),
            'clear_theta_ranges_deg': ranges_of(clear, sample_count),
            'blocked_sample_count': len(blocked),
            'first_blocker': (blocked[0][1] + ' vs ' + blocked[0][2]) if blocked else None,
        })
    step_clear = [[any(lo - 1e-9 <= theta <= hi + 1e-9 for lo, hi in step['clear_theta_ranges_deg']) for step in steps] for theta in thetas]
    common = [theta for index, theta in enumerate(thetas) if all(step_clear[index])]
    return {
        'steps': steps,
        'common_clear_theta_ranges_deg': ranges_of(common, sample_count),
        'recommended_pose_theta_deg': (round(0.5 * (common[0] + common[-1]), 1) if common else None),
        'insertion_column_radius_mm': INSERTION_COLUMN_RADIUS_MM,
        'sample_count': sample_count,
    }


def ranges_of(sorted_values, sample_count=241):
    if not sorted_values:
        return []
    step = (SWEEP_MAX_DEG - SWEEP_MIN_DEG) / (sample_count - 1)
    ranges = []
    start = sorted_values[0]
    previous = sorted_values[0]
    for value in sorted_values[1:]:
        if value - previous > step * 1.5:
            ranges.append([round(start, 4), round(previous, 4)])
            start = value
        previous = value
    ranges.append([round(start, 4), round(previous, 4)])
    return ranges


# ---------------------------------------------------------------------------
# Printable parts
# ---------------------------------------------------------------------------

def capsule_profile(x, capsule):
    xa, xb, radius = capsule
    if xa <= x <= xb:
        return radius
    distance = (xa - x) if x < xa else (x - xb)
    if distance >= radius:
        return 0.0
    return math.sqrt(max(0.0, radius * radius - distance * distance))


def link_outline(name, step=0.2):
    """CCW outline: the exact union profile of the link's capsules plus a spike."""
    capsules = LINK_CAPSULES[name]
    x_min = min(xa - radius for xa, xb, radius in capsules)
    x_max = max(xb + radius for xa, xb, radius in capsules)
    is_ray = name in RAY_LINKS
    if is_ray:
        x_max = POINTER_TIP_MM
    # Sample set: a grid shifted off the axis, the exact kink points where the
    # profile changes (capsule joints, the spike base, both ends) and nothing
    # within 0.02 mm of a kink.  Near-duplicate samples would produce sliver
    # triangles that collapse once the STL is stored as float32.
    kinks = {x_min, x_max}
    for xa, xb, radius in capsules:
        for value in (xa, xb):
            if x_min < value < x_max:
                kinks.add(value)
    if is_ray:
        kinks.add(SPIKE_START_MM)
    shift = 0.00073
    count = int((x_max - x_min) / step)
    grid = [x_min + shift + index * step for index in range(count + 1)]
    xs = [x for x in grid if x < x_max and all(abs(x - kink) > 0.02 for kink in kinks)]
    if is_ray:
        # The spike is a straight taper: keep only its base and apex so the
        # slicer never sees roundoff-collinear slivers along it.
        xs = [x for x in xs if x < SPIKE_START_MM]
    xs = sorted(set(xs) | kinks)
    spike_base = max(capsule_profile(SPIKE_START_MM, capsule) for capsule in capsules)

    def width(x):
        value = max(capsule_profile(x, capsule) for capsule in capsules)
        if is_ray and x > SPIKE_START_MM:
            value = min(value, spike_base * (POINTER_TIP_MM - x) / (POINTER_TIP_MM - SPIKE_START_MM))
        # Snap roundoff-scale widths to zero so an end cap is a single apex
        # vertex rather than a sliver a few nanometres wide.
        return value if value > 1.0e-6 else 0.0

    points = [(x, width(x)) for x in xs] + [(x, -width(x)) for x in reversed(xs)]
    clean = []
    for point in points:
        if clean and abs(point[0] - clean[-1][0]) < 1.0e-6 and abs(point[1] - clean[-1][1]) < 1.0e-6:
            continue
        clean.append(point)
    if abs(clean[0][0] - clean[-1][0]) < 1.0e-6 and abs(clean[0][1] - clean[-1][1]) < 1.0e-6:
        clean.pop()
    return counter_clockwise_loop(decimate_loop(clean))


def link_groove(name):
    """Centreline index groove rectangle on a ray's top face (CCW)."""
    last_bore = max(bore['x'] for bore in link_bores(name))
    start = last_bore + BOSS_RADIUS_MM + 1.0
    end = 58.0
    half = 0.5 * GROOVE_WIDTH_MM
    return [(start, -half), (end, -half), (end, half), (start, half)]


def build_link_mesh(name):
    """One moving link: plate, counterbored bores, standoff hubs, index groove."""
    thickness = LINK_THICKNESS_MM
    outline = link_outline(name)
    bores = link_bores(name)
    bore_template = circle_polygon((0.0, 0.0), BORE_POLYGON_RADIUS_MM)
    cb_template = circle_polygon((0.0, 0.0), FLANGE_CB_RADIUS_MM)
    hub_template = circle_polygon((0.0, 0.0), HUB_RADIUS_MM)

    def shifted(loop, x):
        return [(point[0] + x, point[1]) for point in loop]

    bottom_holes = [clockwise_loop(shifted(cb_template if bore['ridge_cb'] else bore_template, bore['x'])) for bore in bores]
    top_holes = []
    for bore in bores:
        if bore['hub_height_mm'] > 0.0:
            loop = hub_template
        elif bore['flange_cb']:
            loop = cb_template
        else:
            loop = bore_template
        top_holes.append(clockwise_loop(shifted(loop, bore['x'])))
    groove = link_groove(name) if name in RAY_LINKS else None
    if groove is not None:
        top_holes.append(clockwise_loop(groove))

    bottom_points, bottom_triangles, _bottom_area = triangulate_face_with_holes(outline, as_holes(bottom_holes))
    top_points, top_triangles, top_area = triangulate_face_with_holes(outline, as_holes(top_holes))
    triangles = []
    add_planar_face(triangles, bottom_points, bottom_triangles, 0.0, upward=False)
    add_planar_face(triangles, top_points, top_triangles, thickness, upward=True)
    add_side_wall_range(triangles, outline, 0.0, thickness)
    for bore in bores:
        x = bore['x']
        bore_loop = shifted(bore_template, x)
        cb_loop = shifted(cb_template, x)
        hub_loop = shifted(hub_template, x)
        hub = bore['hub_height_mm']
        z_low = RIDGE_CB_DEPTH_MM if bore['ridge_cb'] else 0.0
        z_high = thickness + hub
        if bore['flange_cb']:
            z_high = thickness - FLANGE_CB_DEPTH_MM
        add_side_wall_range(triangles, clockwise_loop(bore_loop), z_low, z_high)
        if bore['ridge_cb']:
            taper_start = RIDGE_CB_DEPTH_MM - RIDGE_CATCH_RAMP_MM
            add_side_wall_range(triangles, clockwise_loop(cb_loop), 0.0, taper_start)
            add_tapered_annulus(triangles, bore_loop, RIDGE_CB_DEPTH_MM, cb_loop, taper_start, upward=False)
        if bore['flange_cb']:
            add_side_wall_range(triangles, clockwise_loop(cb_loop), thickness - FLANGE_CB_DEPTH_MM, thickness)
            add_annulus(triangles, bore_loop, cb_loop, thickness - FLANGE_CB_DEPTH_MM, upward=True)
        if hub > 0.0:
            add_side_wall_range(triangles, hub_loop, thickness, thickness + hub)
            add_annulus(triangles, bore_loop, hub_loop, thickness + hub, upward=True)
    if groove is not None:
        floor_z = thickness - GROOVE_DEPTH_MM
        add_side_wall_range(triangles, clockwise_loop(groove), floor_z, thickness)
        add_quad_cap(triangles, groove, floor_z, upward=True)
    metadata = {
        'label': LINK_LABELS[name],
        'tier': TIER_OF[name],
        'z_range_mm': [tier_bottom_z(TIER_OF[name]), tier_top_z(TIER_OF[name])],
        'thickness_mm': thickness,
        'boss_radius_mm': BOSS_RADIUS_MM,
        'capsules_local_x_mm': [list(capsule) for capsule in LINK_CAPSULES[name]],
        'bores': [{
            'joint': bore['joint'],
            'local_x_mm': bore['x'],
            'running_bore_diameter_mm': 2.0 * BORE_RADIUS_MM,
            'flange_counterbore_top': bore['flange_cb'],
            'ridge_counterbore_bottom': bore['ridge_cb'],
            'standoff_hub_height_mm': bore['hub_height_mm'],
            'running_bore_length_mm': thickness - (FLANGE_CB_DEPTH_MM if bore['flange_cb'] else 0.0) - (RIDGE_CB_DEPTH_MM if bore['ridge_cb'] else 0.0) + bore['hub_height_mm'],
        } for bore in bores],
        'outline_points': len(outline),
        'planar_material_area_mm2': round(top_area, 6),
        'index_groove': (link_groove(name) if name in RAY_LINKS else None),
    }
    return triangles, metadata


def snap_pin_mesh(joint):
    """Flush snap pin for one joint, built as a single manifold shell.

    Print orientation: the flange face lies on the bed and the slotted tip
    points up.  In the assembly the pin is inverted and inserted tip first, so
    the flange becomes the visible cap in the upper link and the ridge catches
    the counterbore ceiling of the lower element.  Four flexure fingers are
    separated by four axial slots that end in a floor above a central relief
    bore.
    """
    spec = PIN_SPECS[joint]
    length = spec['pin_length_mm']
    z_catch = FLANGE_THICKNESS_MM + spec['retained_stack_mm'] + PIN_AXIAL_PLAY_MM
    if length < 6.0:
        raise ValueError('pin too short for the flush snap profile')
    z_slot = max(2.0, z_catch - 5.35)
    z_relief = z_slot - 0.8
    z_top = length
    r_inner = RELIEF_BORE_RADIUS_MM
    r_shaft = PIN_SHAFT_RADIUS_MM
    r_flange = FLANGE_RADIUS_MM
    r_finger = FINGER_RADIUS_MM
    profile = [
        (z_slot, r_shaft),
        (z_slot + 0.3, r_finger),
        (z_catch, r_finger),
        (z_catch + RIDGE_CATCH_RAMP_MM, RIDGE_RADIUS_MM),
        (z_catch + RIDGE_CATCH_RAMP_MM + RIDGE_BAND_MM, RIDGE_RADIUS_MM),
        (z_catch + RIDGE_CATCH_RAMP_MM + RIDGE_BAND_MM + RIDGE_EXIT_RAMP_MM, r_finger),
        (z_top, TIP_RADIUS_MM),
    ]
    segments = PIN_ANGULAR_SEGMENTS
    units = [(math.cos(TAU * index / segments), math.sin(TAU * index / segments)) for index in range(segments)]

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    def material_segment(index):
        degrees = ((index + 0.5) * 360.0 / segments) % 90.0
        return 10.0 <= degrees < 80.0

    def boundary_kind(index):
        degrees = (index * 360.0 / segments) % 90.0
        if abs(degrees - 10.0) < 1.0e-8:
            return 'start'
        if abs(degrees - 80.0) < 1.0e-8:
            return 'end'
        return None

    def radius_at(z):
        for index in range(len(profile) - 1):
            z0, r0 = profile[index]
            z1, r1 = profile[index + 1]
            if abs(z - z0) < 1.0e-12:
                return r0
            if abs(z - z1) < 1.0e-12:
                return r1
            if z0 < z < z1:
                return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
        raise ValueError('pin profile interpolation outside slotted region')

    triangles = []

    # Flange bottom cap, oriented downward, and the flange cylinder.
    center_bottom = (0.0, 0.0, 0.0)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_bottom, point(r_flange, 0.0, following), point(r_flange, 0.0, index))
        p00 = point(r_flange, 0.0, index)
        p01 = point(r_flange, 0.0, following)
        p10 = point(r_flange, FLANGE_THICKNESS_MM, index)
        p11 = point(r_flange, FLANGE_THICKNESS_MM, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)
        inner_i = point(r_shaft, FLANGE_THICKNESS_MM, index)
        inner_j = point(r_shaft, FLANGE_THICKNESS_MM, following)
        outer_i = point(r_flange, FLANGE_THICKNESS_MM, index)
        outer_j = point(r_flange, FLANGE_THICKNESS_MM, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Solid precision shank from the flange shoulder to the slot floor.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_shaft, FLANGE_THICKNESS_MM, index)
        p01 = point(r_shaft, FLANGE_THICKNESS_MM, following)
        p10 = point(r_shaft, z_slot, index)
        p11 = point(r_shaft, z_slot, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    # Central relief bore below the slot floor and its floor disk.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_inner, z_relief, index)
        p01 = point(r_inner, z_relief, following)
        p10 = point(r_inner, z_slot, index)
        p11 = point(r_inner, z_slot, following)
        add_triangle(triangles, p00, p11, p01)
        add_triangle(triangles, p00, p10, p11)
    center_relief = (0.0, 0.0, z_relief)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_relief, point(r_inner, z_relief, index), point(r_inner, z_relief, following))

    # Outer and inner surfaces of the four flexure fingers.
    for level in range(len(profile) - 1):
        z0, r0 = profile[level]
        z1, r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r0, z0, index)
            p01 = point(r0, z0, following)
            p10 = point(r1, z1, index)
            p11 = point(r1, z1, following)
            add_triangle(triangles, p00, p01, p11)
            add_triangle(triangles, p00, p11, p10)
            q00 = point(r_inner, z0, index)
            q01 = point(r_inner, z0, following)
            q10 = point(r_inner, z1, index)
            q11 = point(r_inner, z1, following)
            add_triangle(triangles, q00, q11, q01)
            add_triangle(triangles, q00, q10, q11)

    # Flat annular finger tops.
    r_top = profile[-1][1]
    for index in range(segments):
        if not material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_top, index)
        inner_j = point(r_inner, z_top, following)
        outer_i = point(r_top, z_top, index)
        outer_j = point(r_top, z_top, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Slot floors and radial slot walls.
    r_slot_outer = profile[0][1]
    for index in range(segments):
        if material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_slot, index)
        inner_j = point(r_inner, z_slot, following)
        outer_i = point(r_slot_outer, z_slot, index)
        outer_j = point(r_slot_outer, z_slot, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)
    z_levels = [z for z, _radius in profile]
    for index in range(segments):
        kind = boundary_kind(index)
        if kind is None:
            continue
        for level in range(len(z_levels) - 1):
            z0 = z_levels[level]
            z1 = z_levels[level + 1]
            inner_bottom = point(r_inner, z0, index)
            inner_top = point(r_inner, z1, index)
            outer_bottom = point(radius_at(z0), z0, index)
            outer_top = point(radius_at(z1), z1, index)
            if kind == 'start':
                add_triangle(triangles, inner_bottom, outer_bottom, outer_top)
                add_triangle(triangles, inner_bottom, outer_top, inner_top)
            else:
                add_triangle(triangles, inner_bottom, outer_top, outer_bottom)
                add_triangle(triangles, inner_bottom, inner_top, outer_top)
    return {
        'triangles': triangles,
        'joint': joint,
        'pin_type': pin_type_name(spec['retained_stack_mm']),
        'length_mm': length,
        'retained_stack_mm': spec['retained_stack_mm'],
        'slot_floor_z_mm': z_slot,
        'relief_floor_z_mm': z_relief,
        'finger_length_mm': z_top - z_slot,
        'flange_diameter_mm': 2.0 * r_flange,
        'shank_diameter_mm': 2.0 * r_shaft,
        'ridge_diameter_mm': 2.0 * RIDGE_RADIUS_MM,
        'relief_bore_diameter_mm': 2.0 * r_inner,
    }


def build_baseplate():
    """Tabletop base: pivot bores with flush counterbores, standoff collars,
    guide ribs, the AF standoff pier, and the recessed degree scale."""
    outer = rounded_rectangle(BASE_WIDTH_MM, BASE_HEIGHT_MM, BASE_CORNER_RADIUS_MM, corner_segments=10)
    pivots = {label: fixed_pivot_on_plate(label) for label in ('A', 'B')}
    bore_template = circle_polygon((0.0, 0.0), BORE_POLYGON_RADIUS_MM)
    cb_template = circle_polygon((0.0, 0.0), RIDGE_CB_RADIUS_MM)
    collar_template = circle_polygon((0.0, 0.0), COLLAR_RADIUS_MM)

    def shifted(loop, center):
        return [(point[0] + center[0], point[1] + center[1]) for point in loop]

    features = [
        ('AH guide rib', arc_rib_polygon(), BASE_THICKNESS_MM + COLLAR_HEIGHT_MM),
        ('DB guide rib', strip_polygon(db_rib_centerline(), DB_RIB_HALF_WIDTH_MM), BASE_THICKNESS_MM + COLLAR_HEIGHT_MM),
        ('AF standoff pier', pier_polygon(), PIER_TOP_Z_MM),
    ]
    grooves = scale_groove_loops()
    bottom_holes = [clockwise_loop(shifted(cb_template, pivots[label])) for label in ('A', 'B')]
    top_holes = [clockwise_loop(groove['points']) for groove in grooves]
    top_holes += [clockwise_loop(shifted(collar_template, pivots[label])) for label in ('A', 'B')]
    top_holes += [clockwise_loop(loop) for _name, loop, _top in features]

    bottom_points, bottom_surface, bottom_area = triangulate_face_with_holes(outer, as_holes(bottom_holes))
    top_points, top_surface, top_area = triangulate_face_with_holes(outer, as_holes(top_holes))
    triangles = []
    add_planar_face(triangles, bottom_points, bottom_surface, 0.0, upward=False)
    add_planar_face(triangles, top_points, top_surface, BASE_THICKNESS_MM, upward=True)
    add_side_wall_range(triangles, outer, 0.0, BASE_THICKNESS_MM)
    for label in ('A', 'B'):
        bore_loop = shifted(bore_template, pivots[label])
        cb_loop = shifted(cb_template, pivots[label])
        collar_loop = shifted(collar_template, pivots[label])
        add_side_wall_range(triangles, clockwise_loop(bore_loop), RIDGE_CB_DEPTH_MM, BASE_THICKNESS_MM + COLLAR_HEIGHT_MM)
        taper_start = RIDGE_CB_DEPTH_MM - RIDGE_CATCH_RAMP_MM
        add_side_wall_range(triangles, clockwise_loop(cb_loop), 0.0, taper_start)
        add_tapered_annulus(triangles, bore_loop, RIDGE_CB_DEPTH_MM, cb_loop, taper_start, upward=False)
        add_side_wall_range(triangles, collar_loop, BASE_THICKNESS_MM, BASE_THICKNESS_MM + COLLAR_HEIGHT_MM)
        add_annulus(triangles, bore_loop, collar_loop, BASE_THICKNESS_MM + COLLAR_HEIGHT_MM, upward=True)
    groove_floor_z = BASE_THICKNESS_MM - SCALE_RECESS_DEPTH_MM
    for groove in grooves:
        loop_cw = groove['points']
        if len(loop_cw) != 4:
            raise AssertionError('degree-scale groove is not a quadrilateral')
        add_side_wall_range(triangles, loop_cw, groove_floor_z, BASE_THICKNESS_MM)
        add_quad_cap(triangles, loop_cw, groove_floor_z, upward=True)
    for _name, loop, top in features:
        add_side_wall_range(triangles, loop, BASE_THICKNESS_MM, top)
        add_polygon_cap(triangles, loop, top, upward=True)
    metadata = {
        'width_mm': BASE_WIDTH_MM,
        'height_mm': BASE_HEIGHT_MM,
        'thickness_mm': BASE_THICKNESS_MM,
        'fixed_pivot_A_mm': list(pivots['A']),
        'fixed_pivot_B_mm': list(pivots['B']),
        'fixed_pivot_spacing_mm': distance_2d(pivots['A'], pivots['B']),
        'standoff_collar': {'radius_mm': COLLAR_RADIUS_MM, 'height_mm': COLLAR_HEIGHT_MM, 'at': ['A', 'B']},
        'flush_counterbore_bottom_face': {'radius_mm': RIDGE_CB_RADIUS_MM, 'depth_mm': RIDGE_CB_DEPTH_MM, 'catch_cone_axial_length_mm': RIDGE_CATCH_RAMP_MM, 'catch_cone_angle_from_vertical_deg': COUNTERBORE_CONE_ANGLE_DEG, 'at': ['A', 'B']},
        'ah_guide_rib': {'radial_range_mm': [AH_RIB_INNER_MM, AH_RIB_OUTER_MM], 'azimuth_deg': list(AH_RIB_AZIMUTH_DEG), 'height_mm': COLLAR_HEIGHT_MM},
        'db_guide_rib': {'offset_from_D_mm': DB_RIB_OFFSET_MM, 'width_mm': 2.0 * DB_RIB_HALF_WIDTH_MM, 'height_mm': COLLAR_HEIGHT_MM, 'follows': 'D path over the full 15..135 degree sweep'},
        'af_standoff_pier': {'radial_range_mm': [PIER_INNER_MM, PIER_OUTER_MM], 'azimuth_deg': list(PIER_AZIMUTH_DEG), 'top_z_mm': PIER_TOP_Z_MM},
        'degree_scale': {
            'center_mm': list(pivots['A']),
            'angular_range_deg': [0.0, 135.0],
            'minor_tick_spacing_deg': 5.0,
            'major_tick_spacing_deg': 15.0,
            'minor_tick_radial_range_mm': [52.0, 59.0],
            'major_tick_radial_range_mm': [SCALE_RADIUS_INNER_MM, SCALE_RADIUS_OUTER_MM],
            'label_radius_mm': SCALE_LABEL_RADIUS_MM,
            'recess_depth_mm': SCALE_RECESS_DEPTH_MM,
            'tick_groove_count': 28,
            'digit_segment_groove_count': len([item for item in grooves if item['kind'] == 'digit_segment']),
            'total_groove_count': len(grooves),
        },
        'planar_material_area_mm2': round(bottom_area, 6),
        'top_material_area_outside_recesses_mm2': round(top_area, 6),
    }
    return triangles, metadata


def build_links_print_plate():
    part_order = ('cd', 'ac_ray', 'af_ray', 'ah_ray', 'db', 'fe', 'hg')
    triangles = []
    layout = []
    geometry = {}
    for index, name in enumerate(part_order):
        mesh, metadata = build_link_mesh(name)
        geometry[name] = metadata
        x = 12.0
        y = 14.0 + 18.0 * index
        triangles.extend(translate_triangles(mesh, (x, y, 0.0)))
        layout.append({
            'part': name,
            'kind': 'moving_link',
            'label': LINK_LABELS[name],
            'origin_xy_mm': [x, y],
            'assembly_tier': TIER_OF[name],
            'assembly_z_range_mm': metadata['z_range_mm'],
        })
    return triangles, {'layout': layout, 'link_geometry': geometry}


def build_pins_print_plate():
    """One pin per joint plus one spare of every pin type."""
    order = ['A', 'B', 'D', 'E', 'C', 'F', 'G', 'H']
    spare_for = {'A': 'A', 'B': 'B', 'D': 'D', 'E': 'E', 'C': 'C'}
    plans = [(joint, False) for joint in order] + [(joint, True) for joint in spare_for]
    triangles = []
    layout = []
    for index, (joint, spare) in enumerate(plans):
        spec = snap_pin_mesh(joint)
        x = 8.0 + 11.0 * (index % 7)
        y = 8.0 + 11.0 * (index // 7)
        triangles.extend(translate_triangles(spec['triangles'], (x, y, 0.0)))
        layout.append({
            'part': 'pin_' + joint + ('_spare' if spare else ''),
            'kind': 'spare_pin' if spare else 'snap_pin',
            'joint': joint,
            'pin_type': spec['pin_type'],
            'center_xy_mm': [x, y],
            'length_mm': spec['length_mm'],
            'retained_stack_mm': spec['retained_stack_mm'],
            'flange_diameter_mm': spec['flange_diameter_mm'],
            'shank_diameter_mm': spec['shank_diameter_mm'],
            'ridge_diameter_mm': spec['ridge_diameter_mm'],
            'finger_length_mm': spec['finger_length_mm'],
        })
    counts = {}
    for item in layout:
        counts[item['pin_type']] = counts.get(item['pin_type'], 0) + 1
    return triangles, {'layout': layout, 'pin_count': len(layout), 'pin_type_counts': counts}


def build_assembly_preview():
    """Every solid at its assembled position for inspection (not a print plate)."""
    pose = kempe_pose(ASSEMBLY_PREVIEW_THETA_DEG)
    base_triangles, base_metadata = build_baseplate()
    triangles = list(base_triangles)
    layout = []
    for name in sorted(TIER_OF, key=lambda item: (TIER_OF[item], item)):
        mesh, metadata = build_link_mesh(name)
        origin, angle = link_placement(name, pose)
        origin = absolute_mechanism_point(origin)
        z_bottom = tier_bottom_z(TIER_OF[name])
        triangles.extend(rotate_translate_triangles(mesh, angle, (origin[0], origin[1], z_bottom)))
        layout.append({'part': name, 'tier': TIER_OF[name], 'z_range_mm': [z_bottom, z_bottom + LINK_THICKNESS_MM], 'origin_mm': list(origin), 'angle_deg': round(angle, 6)})
    for joint in JOINTS:
        spec = snap_pin_mesh(joint)
        x, y = joint_world_point(joint, pose)
        pivot = PIN_SPECS[joint]['upper_shoulder_z_mm'] + FLANGE_THICKNESS_MM
        placed = flip_z_triangles(spec['triangles'], pivot)
        triangles.extend(translate_triangles(placed, (x, y, 0.0)))
        layout.append({'part': 'pin_' + joint, 'joint': joint, 'pin_type': spec['pin_type'], 'center_xy_mm': [x, y], 'z_range_mm': [PIN_SPECS[joint]['pin_lowest_z_mm'], PIN_SPECS[joint]['flange_z_mm'][1]]})
    return triangles, {
        'preview_theta_deg': ASSEMBLY_PREVIEW_THETA_DEG,
        'printability_note': 'inspection-only assembly preview; do not print as one piece; print the flat print plates instead',
        'contents': 'base with collars, guide ribs and standoff pier; all seven links with standoff hubs; all eight snap pins',
        'baseplate': base_metadata,
        'layout': layout,
    }


def rounded_rectangle(width, height, radius, corner_segments=8):
    """CCW rounded rectangle in the positive XY quadrant with lower-left at (0,0)."""
    if radius <= 0.0 or radius * 2.0 >= min(width, height):
        raise ValueError('invalid rounded-rectangle corner radius')
    half_pi = math.pi / 2.0
    corners = [
        (width - radius, radius, -half_pi),
        (width - radius, height - radius, 0.0),
        (radius, height - radius, half_pi),
        (radius, radius, math.pi),
    ]
    points = []
    for center_x, center_y, start_angle in corners:
        for step in range(corner_segments + 1):
            angle = start_angle + half_pi * step / corner_segments
            point = (center_x + radius * math.cos(angle), center_y + radius * math.sin(angle))
            if points and distance_2d(point, points[-1]) < 1.0e-12:
                continue
            points.append(point)
    if signed_area(points) <= 0.0:
        raise ValueError('rounded rectangle is not counter-clockwise')
    return points


def generate(out_dir=None):
    out_dir = Path(out_dir) if out_dir else ROOT
    out_dir.mkdir(parents=True, exist_ok=True)
    exact_audit = math_audit(SWEEP_SAMPLES)
    if not exact_audit['max_abs_angle_residual_deg'] < exact_audit['residual_bound_deg']:
        raise AssertionError('Kempe trisection angular residual exceeds 1e-12 degree')
    if not exact_audit['max_link_length_error_mm'] < 1.0e-9:
        raise AssertionError('Kempe rigid-link closure error exceeds 1e-9 mm')
    architecture = architecture_audit()
    if not architecture['ok']:
        raise AssertionError('joint architecture checks failed: ' + '; '.join(architecture['problems']))
    hardware = hardware_collision_audit(SWEEP_SAMPLES)
    if hardware['collision_violations'] != 0:
        raise AssertionError('hardware collision audit found %d violations' % hardware['collision_violations'])
    supports = support_contact_audit(SWEEP_SAMPLES)
    if not supports['engaged']:
        raise AssertionError('a designed resting support disengages over the sweep')
    assembly = assembly_audit(241)
    if not assembly['common_clear_theta_ranges_deg']:
        raise AssertionError('no assembly pose clears every insertion step')

    base_triangles, base_metadata = build_baseplate()
    link_triangles, link_metadata = build_links_print_plate()
    pin_triangles, pin_metadata = build_pins_print_plate()
    assembly_triangles, assembly_metadata = build_assembly_preview()

    outputs = [
        ('kempe_trisector_baseplate.stl', base_triangles, 'KempeTrisectorLab graduated base plate with standoff collars, guide ribs and pier', base_metadata),
        ('kempe_trisector_links_print_plate.stl', link_triangles, 'KempeTrisectorLab seven-link print plate with standoff hubs', link_metadata),
        ('kempe_trisector_pins_print_plate.stl', pin_triangles, 'KempeTrisectorLab flush snap pin print plate', pin_metadata),
        ('kempe_trisector_assembly_preview.stl', assembly_triangles, 'KempeTrisectorLab assembled inspection preview; do not print as one piece', assembly_metadata),
    ]
    stl_metadata = {}
    for filename, triangles, header, metadata in outputs:
        assert_manifold(triangles, filename)
        volume = mesh_volume(triangles)
        if volume <= 0.0:
            raise AssertionError(filename + ' has non-positive signed volume')
        bounds = bounds_of(triangles)
        validate_bed_fit(bounds, filename)
        count = write_binary_stl(out_dir / filename, triangles, header)
        stl_metadata[filename] = {
            'triangles': count,
            'bytes': 84 + count * 50,
            'signed_volume_mm3': round(volume, 6),
            'bounds_mm': {key: [round(value, 6) for value in values] for key, values in bounds.items()},
            'bed_footprint_mm': [round(bounds['x_mm'][1] - bounds['x_mm'][0], 6), round(bounds['y_mm'][1] - bounds['y_mm'][0], 6)],
            'role': metadata.get('printability_note', 'printable base plate' if 'baseplate' in filename else 'printable flat print plate'),
        }

    tier_table = []
    for tier in range(TIER_COUNT):
        tier_table.append({
            'tier': tier,
            'z_range_mm': [tier_bottom_z(tier), tier_top_z(tier)],
            'links': sorted(name for name in TIER_OF if TIER_OF[name] == tier),
        })
    dimensions = {
        'schema': 'kempe-trisector-lab.dimensions.v2',
        'units': 'mm',
        'reporting': {
            'float_significant_digits': 12,
            'note': 'floats are rounded to 12 significant digits so that the report is identical across Python builds',
        },
        'kempe': {
            'ratio_r': RATIO_R,
            'unit_mm': UNIT_MM,
            'characteristic_lengths_mm': [LEN0_MM, LEN1_MM, LEN2_MM, LEN3_MM],
            'short_side_geometric_ratio': '1:r:r^2',
            'long_to_short_ratio_within_each_cell': RATIO_R,
            'link_length_assignments_mm': {'AH_FG': LEN0_MM, 'AF_CE_HG': LEN1_MM, 'AC_BD_FE': LEN2_MM, 'AB_CD': LEN3_MM},
            'cell_equations': [
                'outer: AB=CD=r^3*u and AC=BD=r^2*u',
                'middle: AC=FE=r^2*u and AF=CE=r*u',
                'inner: AF=HG=r*u and AH=FG=u',
            ],
            'angle_equalities': 'angle BAC = angle CAF = angle FAH = theta/3',
            'sweep_note': 'audited over the full designed 15..135 degree operational input sweep',
            'audit': exact_audit,
        },
        'joint_architecture': {
            'summary': 'every joint: lower link carries an integral standoff hub, upper link rests on it, flush snap pin inserted from above is recessed at both ends',
            'tier_order': TIER_OF,
            'tier_pitch_mm': TIER_PITCH_MM,
            'tier_gap_mm': TIER_GAP_MM,
            'base_to_tier0_gap_mm': BASE_GAP_MM,
            'link_thickness_mm': LINK_THICKNESS_MM,
            'tier_table': tier_table,
            'stack_top_z_mm': STACK_TOP_Z_MM,
            'joints': {joint: dict(PIN_SPECS[joint], note=JOINTS[joint]['note']) for joint in JOINTS},
            'a_stack_bottom_to_top': list(A_STACK),
            'a_stack_supports': {'ah_ray': 'base collar at A', 'af_ray': 'base standoff pier', 'ac_ray': 'AF standoff hub at A'},
            'resting_supports_bottom_to_top': {
                'base collar A': 'ah_ray', 'AH guide rib': 'ah_ray', 'base collar B': 'db', 'DB guide rib': 'db',
                'AH hub at H': 'hg', 'HG hub at G': 'fe', 'FE hub at F': 'af_ray', 'base pier': 'af_ray',
                'AF hub at A': 'ac_ray', 'CD hub at C': 'ac_ray', 'DB hub at D': 'cd', 'FE hub at E': 'cd',
            },
            'architecture_checks': architecture,
            'support_contacts': supports,
        },
        'pin_fit': {
            'pin_shaft_radius_mm': PIN_SHAFT_RADIUS_MM,
            'pin_nominal_diameter_mm': 2.0 * PIN_SHAFT_RADIUS_MM,
            'radial_clearance_mm': PIN_RADIAL_CLEARANCE_MM,
            'diametral_clearance_mm': PIN_DIAMETRAL_CLEARANCE_MM,
            'minimum_required_clearance_mm': MIN_CLEARANCE_MM,
            'running_bore_diameter_mm': 2.0 * BORE_RADIUS_MM,
            'bore_segments': BORE_SEGMENTS,
            'bore_polygon_circumradius_mm': BORE_POLYGON_RADIUS_MM,
            'bore_polygon_apothem_mm': BORE_POLYGON_RADIUS_MM * math.cos(math.pi / BORE_SEGMENTS),
            'flange': {'radius_mm': FLANGE_RADIUS_MM, 'thickness_mm': FLANGE_THICKNESS_MM, 'counterbore_radius_mm': FLANGE_CB_RADIUS_MM, 'counterbore_depth_mm': FLANGE_CB_DEPTH_MM},
            'snap_ridge': {'radius_mm': RIDGE_RADIUS_MM, 'catch_beyond_bore_mm': RIDGE_RADIUS_MM - BORE_RADIUS_MM, 'counterbore_radius_mm': RIDGE_CB_RADIUS_MM, 'counterbore_depth_mm': RIDGE_CB_DEPTH_MM, 'axial_play_mm': PIN_AXIAL_PLAY_MM, 'catch_ramp_mm': RIDGE_CATCH_RAMP_MM, 'exit_ramp_mm': RIDGE_EXIT_RAMP_MM, 'catch_ramp_angle_from_vertical_deg': RIDGE_CATCH_ANGLE_DEG, 'counterbore_cone_angle_from_vertical_deg': COUNTERBORE_CONE_ANGLE_DEG, 'tip_region_mm': RIDGE_REGION_MM},
            'boss_radius_mm': BOSS_RADIUS_MM,
            'minimum_wall_mm': min(BOSS_RADIUS_MM - FLANGE_CB_RADIUS_MM, BOSS_RADIUS_MM - RIDGE_CB_RADIUS_MM, HUB_RADIUS_MM - BORE_RADIUS_MM, COLLAR_RADIUS_MM - BORE_RADIUS_MM),
            'snap_note': 'the ridge is larger than the running bore only until it expands inside the counterbore; the running shaft/bore diametral clearance is %.2f mm' % PIN_DIAMETRAL_CLEARANCE_MM,
        },
        'hardware_collision_audit': hardware,
        'assembly_audit': assembly,
        'baseplate': base_metadata,
        'link_layout': link_metadata['layout'],
        'link_geometry': link_metadata['link_geometry'],
        'pin_layout': pin_metadata['layout'],
        'pin_type_counts': pin_metadata['pin_type_counts'],
        'assembly_preview': assembly_metadata,
        'stl_files': stl_metadata,
        'print_settings': {
            'material': 'PETG suggested for the compliant snap pins; PLA or PETG for links and base',
            'layer_height_mm': 0.2,
            'first_layer_height_mm': 0.24,
            'nozzle_diameter_mm': 0.4,
            'perimeters': 4,
            'top_solid_layers': 5,
            'bottom_solid_layers': 4,
            'infill_percent': 40,
            'brim_mm': BRIM_MM,
            'bed_envelope_with_brim_mm': [BASE_WIDTH_MM + 2 * BRIM_MM, BASE_HEIGHT_MM + 2 * BRIM_MM],
            'orientation': 'base plate and links flat; pins upright on their flange faces',
            'supports': 'none',
        },
    }
    published_dimensions = published(dimensions)
    text = json.dumps(published_dimensions, indent=2, sort_keys=True) + '\n'
    (out_dir / 'dimensions.json').write_text(text, encoding='ascii')
    print('Generated KempeTrisectorLab CAD artifacts:')
    for filename in sorted(stl_metadata):
        print('  %s: %d triangles, %d bytes, volume %.3f mm^3' % (
            filename, stl_metadata[filename]['triangles'], stl_metadata[filename]['bytes'], stl_metadata[filename]['signed_volume_mm3']))
    print('  dimensions.json')
    print('  trisection residual: %.17g degrees over %d samples' % (
        max(kempe_pose(theta)['max_angle_residual_deg'] for theta in sweep_thetas(SWEEP_SAMPLES)), SWEEP_SAMPLES))
    print('  collision violations: %d over %d hardware pair checks (%d primitives, %d Z-overlapping pairs)' % (
        hardware['collision_violations'], hardware['planar_checks'], hardware['primitive_count'], hardware['z_overlapping_pair_count']))
    print('  minimum planar gap between Z-overlapping solids: %.4f mm' % hardware['min_planar_gap_mm'])
    print('  assembly pose range clear for every step: %s degrees' % hardware_ranges_text(assembly['common_clear_theta_ranges_deg']))
    return published_dimensions


def hardware_ranges_text(ranges):
    if not ranges:
        return 'none'
    return ', '.join('%.1f..%.1f' % (low, high) for low, high in ranges)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Generate KempeTrisectorLab STL artifacts.')
    parser.add_argument('--out', default=None, help='output directory (default: the cad directory next to this script)')
    arguments = parser.parse_args()
    generate(arguments.out)
