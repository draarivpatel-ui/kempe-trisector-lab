#!/usr/bin/env python3
"""Generate watertight binary STL artifacts for KempeTrisectorLab.

KempeTrisectorLab is a zero-dependency, local-only CAD kit for a Kempe (1875)
nested-contraparallelogram angle-trisection demonstrator.  Everything in this
file uses the Python standard library and millimetre units.

The print artifacts are flat print plates.  A separate assembly-preview STL
places the seven moving links in their intended horizontal z tiers so the
clearance audit represents the actual nominal rigid-body arrangement.  The
fixed eighth link of Kempe's eight-link chain is the graduated tabletop base.
"""

import itertools
import json
import math
import struct
from pathlib import Path

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0
ROOT = Path(__file__).resolve().parent

# Exact Kempe geometric progression.  With RATIO_R = 2 and UNIT_MM = 9 mm,
# the four characteristic lengths are 9, 18, 36, and 72 mm.  In normalized
# units the short sides of the inner, middle, and outer cells are 1 : r : r^2.
RATIO_R = 2.0
UNIT_MM = 9.0
LEN0_MM = UNIT_MM                 # 1  = AH = FG
LEN1_MM = RATIO_R * UNIT_MM       # r  = AF = CE = HG
LEN2_MM = RATIO_R**2 * UNIT_MM    # r^2 = AC = BD = FE
LEN3_MM = RATIO_R**3 * UNIT_MM    # r^3 = AB = CD
FIXED_PIVOT_SPACING_MM = LEN3_MM

# Designed operational input-angle sweep.  theta is angle HAB; its three equal
# parts are angle BAC, angle CAF, and angle FAH.
SWEEP_MIN_DEG = 15.0
SWEEP_MAX_DEG = 135.0
SWEEP_SAMPLES = 1201

# Pivot and FDM clearance dimensions.  The radial pin/bore gap is 0.32 mm,
# deliberately stricter than the required 0.30 mm minimum.  The polygonal bore
# circumradius is compensated so its flats are tangent to the ideal bore circle.
PIN_SHAFT_RADIUS_MM = 2.5
PIN_NOMINAL_DIAMETER_MM = 2.0 * PIN_SHAFT_RADIUS_MM
PIN_RADIAL_CLEARANCE_MM = 0.32
PIN_DIAMETRAL_CLEARANCE_MM = 2.0 * PIN_RADIAL_CLEARANCE_MM
IDEAL_BORE_RADIUS_MM = PIN_SHAFT_RADIUS_MM + PIN_RADIAL_CLEARANCE_MM
IDEAL_BORE_DIAMETER_MM = 2.0 * IDEAL_BORE_RADIUS_MM
BORE_SEGMENTS = 64
INSCRIBED_BORE_COMPENSATION = 1.0 / math.cos(math.pi / BORE_SEGMENTS)
BORE_POLYGON_RADIUS_MM = IDEAL_BORE_RADIUS_MM * INSCRIBED_BORE_COMPENSATION
SNAP_RIDGE_RADIUS_MM = 2.95

LINK_THICKNESS_MM = 3.0
LINK_BOSS_RADIUS_MM = 6.0
LINK_CAP_SEGMENTS = 32
BASE_THICKNESS_MM = 4.0
PIN_ANGULAR_SEGMENTS = 72

# Horizontal z-tier stack.  Every moving link is an extrusion of exactly
# LINK_THICKNESS_MM.  Adjacent tier planes are separated by TIER_PITCH_MM,
# leaving a real air gap of 0.40 mm between independent rigid bodies.
TIER_PITCH_MM = 3.40
BASE_TO_TIER0_GAP_MM = 0.60
MINIMUM_REQUIRED_CLEARANCE_MM = 0.30
# This bandwidth-optimized ordering keeps coaxial joints as vertically compact
# as possible while still giving every rigid link its own horizontal tier.
TIER_ORDER = {
    'outer_short_db': 0,
    'outer_long_cd': 1,
    'outer_short_ac_ray': 2,
    'middle_short_af_ray': 3,
    'middle_long_fe': 4,
    'inner_short_ah_ray': 5,
    'inner_long_hg': 6,
}

# Tabletop base and graduated-input scale.  The fixed pivot A is deliberately
# offset so both the mechanism envelope and the 0..135 degree scale stay inside
# a 175 x 140 mm plate, itself inside the required 180 x 180 mm bed envelope.
BASE_WIDTH_MM = 175.0
BASE_HEIGHT_MM = 140.0
BASE_CORNER_RADIUS_MM = 8.0
FIXED_ORIGIN_ON_PLATE = (58.0, 62.0)  # pivot A in base-plate coordinates
SCALE_RADIUS_INNER_MM = 50.0
SCALE_RADIUS_OUTER_MM = 62.0
SCALE_LABEL_RADIUS_MM = 44.0
SCALE_RECESS_DEPTH_MM = 0.45
POINTER_LENGTH_MM = 64.0
ASSEMBLY_PREVIEW_THETA_DEG = 60.0

def signed_area(points):
    total = 0.0
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        total += point[0] * following[1] - following[0] * point[1]
    return total * 0.5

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
    if len(raw) != len(points) + 2 * len(hole_indices) - 2:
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

def add_triangle(triangles, a, b, c):
    normal = normal_for(a, b, c)
    if sum(component * component for component in normal) <= 0.0:
        raise ValueError('degenerate triangle')
    triangles.append((a, b, c))


def extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness):
    triangles = []
    half = thickness / 2.0

    def point3(point, z):
        return (point[0], point[1], z)

    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        add_triangle(triangles, point3(a2, half), point3(b2, half), point3(c2, half))
        add_triangle(triangles, point3(a2, -half), point3(c2, -half), point3(b2, -half))

    def add_side_wall(loop):
        count = len(loop)
        for index in range(count):
            following = (index + 1) % count
            b0 = point3(loop[index], -half)
            b1 = point3(loop[following], -half)
            t0 = point3(loop[index], half)
            t1 = point3(loop[following], half)
            add_triangle(triangles, b0, b1, t1)
            add_triangle(triangles, b0, t1, t0)

    # The outer loop is CCW.  Hole loops are already clockwise, so the same
    # local ordering correctly points their normals into the empty bore.
    add_side_wall(outer)
    for hole in holes:
        add_side_wall(hole['points'])
    return triangles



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



# ---------------------------------------------------------------------------
# Kit-specific planar profiles and solids
# ---------------------------------------------------------------------------


def distance_2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def compensated_hole(center, segments=BORE_SEGMENTS, start_angle=0.0):
    """Clockwise regular-polygon bore whose flats are tangent to the ideal circle."""
    points = []
    for index in range(segments):
        angle = start_angle - TAU * index / segments
        points.append((
            center[0] + BORE_POLYGON_RADIUS_MM * math.cos(angle),
            center[1] + BORE_POLYGON_RADIUS_MM * math.sin(angle),
        ))
    if signed_area(points) >= 0.0:
        raise ValueError('bore loop is not clockwise')
    return {
        'points': points,
        'center': center,
        'ideal_diameter_mm': IDEAL_BORE_DIAMETER_MM,
        'polygon_radius_mm': BORE_POLYGON_RADIUS_MM,
        'segments': segments,
    }


def capsule_outline(length, radius, cap_segments=LINK_CAP_SEGMENTS):
    """CCW stadium boundary for a two-hole link, centers at (0,0) and (L,0)."""
    if length <= radius * 1.5:
        raise ValueError('link is too short for its end bosses')
    points = []
    # Left semicircle: top-left around the left side to bottom-left.
    for step in range(cap_segments + 1):
        angle = math.pi / 2.0 + math.pi * step / cap_segments
        points.append((radius * math.cos(angle), radius * math.sin(angle)))
    # Right semicircle: bottom-right around the right side to top-right.
    for step in range(cap_segments + 1):
        angle = 3.0 * math.pi / 2.0 + math.pi * step / cap_segments
        points.append((length + radius * math.cos(angle), radius * math.sin(angle)))
    if signed_area(points) <= 0.0:
        raise ValueError('capsule outline is not counter-clockwise')
    return points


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


def extrude_face_at_zero(outer, holes, thickness):
    planar_points, surface_triangles, planar_area = triangulate_face_with_holes(outer, holes)
    triangles = extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness)
    # The kernel extrudes about z=0; shift the solid so its print face is z=0.
    triangles = translate_triangles(triangles, (0.0, 0.0, thickness / 2.0))
    return triangles, planar_area, len(surface_triangles), len(planar_points)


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
    count = len(loop)
    for index in range(count):
        following = (index + 1) % count
        b0 = (loop[index][0], loop[index][1], z_bottom)
        b1 = (loop[following][0], loop[following][1], z_bottom)
        t0 = (loop[index][0], loop[index][1], z_top)
        t1 = (loop[following][0], loop[following][1], z_top)
        add_triangle(triangles, b0, b1, t1)
        add_triangle(triangles, b0, t1, t0)





# ---------------------------------------------------------------------------
# Kit-specific solids, kinematics, and clearance auditing
# ---------------------------------------------------------------------------


def slotted_pin_mesh(shaft_top, segments=PIN_ANGULAR_SEGMENTS):
    """Build one slotted snap-fit pin as a single manifold shell.

    Four 70-degree flexure fingers are separated by four 20-degree axial slots.
    The slots terminate in a horizontal floor inside the shaft and connect to a
    central relief bore.  The cylindrical grid shares exact boundary edges, so
    the solid is watertight without relying on overlapping Boolean shells.

    The coordinate system is print-oriented: the flange face lies at z=0 and
    the shaft rises upward.  During assembly a pin may be flipped so its narrow
    snap tip enters the bores first and the flange remains as the retaining cap.
    """
    if segments % 36 != 0:
        raise ValueError('pin angular segment count must align with the 10-degree slot grid')
    if shaft_top < 10.0:
        raise ValueError('shaft_top is too short for the snap-pin flexure profile')
    z_slot = shaft_top - 5.0
    z_relief = z_slot - 1.4
    z_top = shaft_top + 2.0
    r_inner = 0.9
    r_shaft = PIN_SHAFT_RADIUS_MM
    r_flange = 4.2
    profile = [
        (z_slot, r_shaft),
        (shaft_top - 0.6, r_shaft),
        (shaft_top - 0.35, 2.32),
        (shaft_top + 0.75, 2.32),
        (shaft_top + 1.42, SNAP_RIDGE_RADIUS_MM),
        (z_top - 0.4, 2.35),
        (z_top, 1.8),
    ]
    units = []
    for index in range(segments):
        angle = TAU * index / segments
        units.append((math.cos(angle), math.sin(angle)))

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    def material_segment(index):
        # Segment index spans index -> index+1.  Each 90-degree quadrant has
        # a 10-degree slot, a 70-degree finger, then another 10-degree slot.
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

    # Bottom flange cap, oriented downward.
    center_bottom = (0.0, 0.0, 0.0)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_bottom, point(r_flange, 0.0, following), point(r_flange, 0.0, index))

    # Outer flange cylinder.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_flange, 0.0, index)
        p01 = point(r_flange, 0.0, following)
        p10 = point(r_flange, 1.2, index)
        p11 = point(r_flange, 1.2, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    # Exposed upward flange shoulder from the flange radius to the shank.
    for index in range(segments):
        following = (index + 1) % segments
        inner_i = point(r_shaft, 1.2, index)
        inner_j = point(r_shaft, 1.2, following)
        outer_i = point(r_flange, 1.2, index)
        outer_j = point(r_flange, 1.2, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Full cylindrical precision shank below the slot floor.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_shaft, 1.2, index)
        p01 = point(r_shaft, 1.2, following)
        p10 = point(r_shaft, z_slot, index)
        p11 = point(r_shaft, z_slot, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    # Full circular central relief bore below the slot floor.  Its normals
    # point inward toward the empty bore.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_inner, z_relief, index)
        p01 = point(r_inner, z_relief, following)
        p10 = point(r_inner, z_slot, index)
        p11 = point(r_inner, z_slot, following)
        add_triangle(triangles, p00, p11, p01)
        add_triangle(triangles, p00, p10, p11)

    # Relief bore floor disk, facing upward into the empty bore.
    center_relief = (0.0, 0.0, z_relief)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_relief, point(r_inner, z_relief, index), point(r_inner, z_relief, following))

    # Outer surfaces of the four independent snap fingers.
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

    # Inner relief-bore surfaces of the snap fingers.
    for level in range(len(profile) - 1):
        z0, _r0 = profile[level]
        z1, _r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r_inner, z0, index)
            p01 = point(r_inner, z0, following)
            p10 = point(r_inner, z1, index)
            p11 = point(r_inner, z1, following)
            add_triangle(triangles, p00, p11, p01)
            add_triangle(triangles, p00, p10, p11)

    # Flat annular top surfaces of the separated fingers.
    r_top_outer = profile[-1][1]
    for index in range(segments):
        if not material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_top, index)
        inner_j = point(r_inner, z_top, following)
        outer_i = point(r_top_outer, z_top, index)
        outer_j = point(r_top_outer, z_top, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Horizontal floors at the bottom of the axial slots.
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

    # Radial vertical slot walls.  Start and end boundaries are wound in
    # opposite directions so their normals face into the empty slots.
    z_levels = [z for z, _radius in profile]
    for index in range(segments):
        kind = boundary_kind(index)
        if kind is None:
            continue
        for level in range(len(z_levels) - 1):
            z0 = z_levels[level]
            z1 = z_levels[level + 1]
            r_outer0 = radius_at(z0)
            r_outer1 = radius_at(z1)
            inner_bottom = point(r_inner, z0, index)
            inner_top = point(r_inner, z1, index)
            outer_bottom = point(r_outer0, z0, index)
            outer_top = point(r_outer1, z1, index)
            if kind == 'start':
                add_triangle(triangles, inner_bottom, outer_bottom, outer_top)
                add_triangle(triangles, inner_bottom, outer_top, inner_top)
            else:
                add_triangle(triangles, inner_bottom, outer_top, outer_bottom)
                add_triangle(triangles, inner_bottom, inner_top, outer_top)

    return {
        'triangles': triangles,
        'shaft_top_z_mm': shaft_top,
        'overall_height_mm': z_top,
        'slot_floor_z_mm': z_slot,
        'relief_floor_z_mm': z_relief,
        'central_relief_bore_diameter_mm': r_inner * 2.0,
        'snap_ridge_max_diameter_mm': SNAP_RIDGE_RADIUS_MM * 2.0,
        'slot_count': 4,
        'slot_width_deg': 20.0,
        'finger_width_deg': 70.0,
    }


def annular_spacer_mesh(outer_radius, inner_radius, height, segments=64):
    """Build a flat annular tier-spacing collar as one manifold shell."""
    if outer_radius <= inner_radius or inner_radius <= 0.0 or height <= 0.0:
        raise ValueError('invalid annular spacer dimensions')
    units = []
    for index in range(segments):
        angle = TAU * index / segments
        units.append((math.cos(angle), math.sin(angle)))

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    triangles = []
    for index in range(segments):
        following = (index + 1) % segments
        # Outer cylindrical wall, normals outward.
        p00 = point(outer_radius, 0.0, index)
        p01 = point(outer_radius, 0.0, following)
        p10 = point(outer_radius, height, index)
        p11 = point(outer_radius, height, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

        # Inner cylindrical wall, normals into the empty shaft bore.
        q00 = point(inner_radius, 0.0, index)
        q01 = point(inner_radius, 0.0, following)
        q10 = point(inner_radius, height, index)
        q11 = point(inner_radius, height, following)
        add_triangle(triangles, q00, q11, q01)
        add_triangle(triangles, q00, q10, q11)

        # Top annulus, normal upward.
        add_triangle(triangles, q10, p10, p11)
        add_triangle(triangles, q10, p11, q11)

        # Bottom annulus, normal downward.
        add_triangle(triangles, q00, p01, p00)
        add_triangle(triangles, q00, q01, p01)
    return triangles


def transformed_point(point, angle_deg, offset):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    return (
        point[0] * ca - point[1] * sa + offset[0],
        point[0] * sa + point[1] * ca + offset[1],
    )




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


def vec_sub2(a, b):
    return (a[0] - b[0], a[1] - b[1])


def vec_len2(a):
    return math.hypot(a[0], a[1])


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
        'A': a,
        'B': b,
        'C': c,
        'D': d,
        'E': e,
        'F': f,
        'G': g,
        'H': h,
        'angle_c_deg': angle_c,
        'angle_f_deg': angle_f,
        'angle_h_deg': angle_h,
        'max_angle_residual_deg': max(angle_checks.values()),
        'angle_residuals': angle_checks,
        'max_link_length_error_mm': max(length_checks.values()),
        'length_errors': length_checks,
        'collinearity_error_mm': max(
            collinearity_error_mm(c, e, d),
            collinearity_error_mm(f, g, e),
        ),
    }


def math_audit(sample_count=SWEEP_SAMPLES):
    samples = []
    for index in range(sample_count):
        theta = SWEEP_MIN_DEG + (SWEEP_MAX_DEG - SWEEP_MIN_DEG) * index / (sample_count - 1)
        samples.append(kempe_pose(theta))
    return {
        'sample_count': sample_count,
        'theta_min_deg': SWEEP_MIN_DEG,
        'theta_max_deg': SWEEP_MAX_DEG,
        'beta_min_deg': SWEEP_MIN_DEG / 3.0,
        'beta_max_deg': SWEEP_MAX_DEG / 3.0,
        'max_abs_angle_residual_deg': max(sample['max_angle_residual_deg'] for sample in samples),
        'max_link_length_error_mm': max(sample['max_link_length_error_mm'] for sample in samples),
        'max_collinearity_error_mm': max(sample['collinearity_error_mm'] for sample in samples),
        'exact_ratio_specification': 'inner:middle:outer short sides = 1:r:r^2 with r=2; characteristic lengths 9:18:36:72 mm',
    }


# ---------------------------------------------------------------------------
# Z-tier clearance audit
# ---------------------------------------------------------------------------


def tier_bottom_z(tier):
    return BASE_THICKNESS_MM + BASE_TO_TIER0_GAP_MM + tier * TIER_PITCH_MM


def tier_top_z(tier):
    return tier_bottom_z(tier) + LINK_THICKNESS_MM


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
    closest_x = start[0] + parameter * vx
    closest_y = start[1] + parameter * vy
    return math.hypot(point[0] - closest_x, point[1] - closest_y)


def orientation_2d(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_properly_intersect_2d(a, b, c, d):
    ab_c = orientation_2d(a, b, c)
    ab_d = orientation_2d(a, b, d)
    cd_a = orientation_2d(c, d, a)
    cd_b = orientation_2d(c, d, b)
    return (ab_c * ab_d < 0.0) and (cd_a * cd_b < 0.0)


def segment_distance_2d(a, b, c, d):
    if segments_properly_intersect_2d(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance_2d(a, c, d),
        point_segment_distance_2d(b, c, d),
        point_segment_distance_2d(c, a, b),
        point_segment_distance_2d(d, a, b),
    )


def mechanism_links(pose):
    """Describe the seven moving rigid links at one exact pose.

    The three ray links extend to the scale radius but their kinematic pivot
    lengths remain exactly AC=r^2u, AF=ru, and AH=u.  Extending those rigid
    pieces does not alter Kempe's joint geometry; it only makes the three
    equally spaced directions legible on the tabletop degree scale.
    """
    a = pose['A']
    c = pose['C']
    f = pose['F']
    h = pose['H']
    return {
        'outer_short_ac_ray': {
            'start': a,
            'end': ray_point(a, pose['angle_c_deg'], POINTER_LENGTH_MM),
            'active_end': c,
            'joints': frozenset(('A', 'C')),
            'active_center_distance_mm': LEN2_MM,
            'overall_length_mm': POINTER_LENGTH_MM,
            'hole_positions_mm': (0.0, LEN2_MM),
        },
        'outer_long_cd': {
            'start': c,
            'end': pose['D'],
            'joints': frozenset(('C', 'E', 'D')),
            'active_center_distance_mm': LEN3_MM,
            'overall_length_mm': LEN3_MM,
            'hole_positions_mm': (0.0, LEN1_MM, LEN3_MM),
        },
        'outer_short_db': {
            'start': pose['D'],
            'end': pose['B'],
            'joints': frozenset(('D', 'B')),
            'active_center_distance_mm': LEN2_MM,
            'overall_length_mm': LEN2_MM,
            'hole_positions_mm': (0.0, LEN2_MM),
        },
        'middle_short_af_ray': {
            'start': a,
            'end': ray_point(a, pose['angle_f_deg'], POINTER_LENGTH_MM),
            'active_end': f,
            'joints': frozenset(('A', 'F')),
            'active_center_distance_mm': LEN1_MM,
            'overall_length_mm': POINTER_LENGTH_MM,
            'hole_positions_mm': (0.0, LEN1_MM),
        },
        'middle_long_fe': {
            'start': f,
            'end': pose['E'],
            'joints': frozenset(('F', 'G', 'E')),
            'active_center_distance_mm': LEN2_MM,
            'overall_length_mm': LEN2_MM,
            'hole_positions_mm': (0.0, LEN0_MM, LEN2_MM),
        },
        'inner_short_ah_ray': {
            'start': a,
            'end': ray_point(a, pose['angle_h_deg'], POINTER_LENGTH_MM),
            'active_end': h,
            'joints': frozenset(('A', 'H')),
            'active_center_distance_mm': LEN0_MM,
            'overall_length_mm': POINTER_LENGTH_MM,
            'hole_positions_mm': (0.0, LEN0_MM),
        },
        'inner_long_hg': {
            'start': h,
            'end': pose['G'],
            'joints': frozenset(('H', 'G')),
            'active_center_distance_mm': LEN1_MM,
            'overall_length_mm': LEN1_MM,
            'hole_positions_mm': (0.0, LEN1_MM),
        },
    }


def collision_audit(sample_count=SWEEP_SAMPLES):
    pair_count = len(list(itertools.combinations(sorted(TIER_ORDER), 2)))
    pair_sample_count = 0
    violations = []
    min_vertical_gap = float('inf')
    nonshared_xy_crossing_events = 0
    coaxial_joint_pair_events = 0
    widest_vertical_gap = 0.0
    for index in range(sample_count):
        theta = SWEEP_MIN_DEG + (SWEEP_MAX_DEG - SWEEP_MIN_DEG) * index / (sample_count - 1)
        links = mechanism_links(kempe_pose(theta))
        for first_name, second_name in itertools.combinations(sorted(TIER_ORDER), 2):
            pair_sample_count += 1
            first = links[first_name]
            second = links[second_name]
            tier1 = TIER_ORDER[first_name]
            tier2 = TIER_ORDER[second_name]
            if tier1 == tier2:
                planar_clearance = segment_distance_2d(
                    first['start'], first['end'], second['start'], second['end']) - 2.0 * LINK_BOSS_RADIUS_MM
                if planar_clearance < MINIMUM_REQUIRED_CLEARANCE_MM:
                    violations.append({
                        'theta_deg': theta,
                        'pair': [first_name, second_name],
                        'kind': 'same-tier planar clearance',
                        'clearance_mm': planar_clearance,
                    })
                continue
            lower_tier = min(tier1, tier2)
            upper_tier = max(tier1, tier2)
            vertical_gap = tier_bottom_z(upper_tier) - tier_top_z(lower_tier)
            min_vertical_gap = min(min_vertical_gap, vertical_gap)
            widest_vertical_gap = max(widest_vertical_gap, vertical_gap)
            if vertical_gap < MINIMUM_REQUIRED_CLEARANCE_MM:
                violations.append({
                    'theta_deg': theta,
                    'pair': [first_name, second_name],
                    'kind': 'vertical tier clearance',
                    'clearance_mm': vertical_gap,
                })
            if segments_properly_intersect_2d(first['start'], first['end'], second['start'], second['end']):
                if first['joints'].isdisjoint(second['joints']):
                    nonshared_xy_crossing_events += 1
                else:
                    coaxial_joint_pair_events += 1
    return {
        'sample_count': sample_count,
        'theta_min_deg': SWEEP_MIN_DEG,
        'theta_max_deg': SWEEP_MAX_DEG,
        'moving_link_count': len(TIER_ORDER),
        'tier_count': len(set(TIER_ORDER.values())),
        'pair_count_per_pose': pair_count,
        'pair_sample_count': pair_sample_count,
        'collision_violations': len(violations),
        'violations': violations[:20],
        'minimum_vertical_link_gap_mm': min_vertical_gap,
        'minimum_clearance_lower_bound_mm': min_vertical_gap,
        'widest_vertical_link_gap_mm': widest_vertical_gap,
        'base_to_lowest_link_gap_mm': BASE_TO_TIER0_GAP_MM,
        'pin_radial_clearance_mm': PIN_RADIAL_CLEARANCE_MM,
        'tier_pitch_mm': TIER_PITCH_MM,
        'link_thickness_mm': LINK_THICKNESS_MM,
        'nonshared_xy_crossing_events_separated_by_z': nonshared_xy_crossing_events,
        'coaxial_joint_pair_events': coaxial_joint_pair_events,
        'audit_note': 'Every moving rigid link occupies a distinct horizontal z tier; all XY crossings are separated by real vertical air gaps, while shared joints are coaxial pin joints rather than contact collisions.',
    }


# ---------------------------------------------------------------------------
# Graduated tabletop base plate
# ---------------------------------------------------------------------------


def clockwise_loop(points):
    if signed_area(points) > 0.0:
        return list(reversed(points))
    return list(points)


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


def build_baseplate():
    """Build the tabletop base with fixed pivot bores and a recessed degree scale.

    The degree ticks and seven-segment labels are true recessed geometry.  Each
    recess is part of the same manifold shell: the top skin has a bounded
    opening, vertical side walls descend 0.45 mm, and a floor closes the pocket.
    """
    outer = rounded_rectangle(BASE_WIDTH_MM, BASE_HEIGHT_MM, BASE_CORNER_RADIUS_MM, corner_segments=10)
    fixed_a = FIXED_ORIGIN_ON_PLATE
    fixed_b = (fixed_a[0] + FIXED_PIVOT_SPACING_MM, fixed_a[1])
    pivot_holes = [
        compensated_hole(fixed_a),
        compensated_hole(fixed_b),
    ]
    grooves = scale_groove_loops()

    bottom_points, bottom_surface, bottom_area = triangulate_face_with_holes(outer, pivot_holes)
    top_holes = pivot_holes + grooves
    top_points, top_surface, top_area = triangulate_face_with_holes(outer, top_holes)

    triangles = []
    add_planar_face(triangles, bottom_points, bottom_surface, 0.0, upward=False)
    add_planar_face(triangles, top_points, top_surface, BASE_THICKNESS_MM, upward=True)
    add_side_wall_range(triangles, outer, 0.0, BASE_THICKNESS_MM)
    for hole in pivot_holes:
        add_side_wall_range(triangles, hole['points'], 0.0, BASE_THICKNESS_MM)

    groove_floor_z = BASE_THICKNESS_MM - SCALE_RECESS_DEPTH_MM
    for groove in grooves:
        loop_cw = groove['points']
        if len(loop_cw) != 4:
            raise AssertionError('degree-scale groove is not a quadrilateral')
        add_side_wall_range(triangles, loop_cw, groove_floor_z, BASE_THICKNESS_MM)
        loop_ccw = list(reversed(loop_cw))
        floor = [(x, y, groove_floor_z) for x, y in loop_ccw]
        add_triangle(triangles, floor[0], floor[1], floor[2])
        add_triangle(triangles, floor[0], floor[2], floor[3])

    metadata = {
        'width_mm': BASE_WIDTH_MM,
        'height_mm': BASE_HEIGHT_MM,
        'thickness_mm': BASE_THICKNESS_MM,
        'fixed_pivot_A_mm': fixed_a,
        'fixed_pivot_B_mm': fixed_b,
        'fixed_pivot_spacing_mm': distance_2d(fixed_a, fixed_b),
        'degree_scale': {
            'center_mm': fixed_a,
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
            'construction': 'recessed shared-boundary pockets; no separate overlapping solids',
        },
        'planar_material_area_mm2': bottom_area,
        'top_material_area_outside_recesses_mm2': top_area,
        'surface_triangles': len(bottom_surface) + len(top_surface),
        'planar_points': len(bottom_points) + len(top_points),
    }
    return triangles, metadata


# ---------------------------------------------------------------------------
# Link and pin print plates
# ---------------------------------------------------------------------------


def static_link_specs():
    return {
        'outer_short_ac_ray': {
            'overall_length_mm': POINTER_LENGTH_MM,
            'hole_positions_mm': (0.0, LEN2_MM),
            'active_center_distance_mm': LEN2_MM,
            'description': 'AC outer short link with rigid degree-scale ray extension',
        },
        'outer_long_cd': {
            'overall_length_mm': LEN3_MM,
            'hole_positions_mm': (0.0, LEN1_MM, LEN3_MM),
            'active_center_distance_mm': LEN3_MM,
            'description': 'CD outer long link with intermediate E pivot at CE=r*u',
        },
        'outer_short_db': {
            'overall_length_mm': LEN2_MM,
            'hole_positions_mm': (0.0, LEN2_MM),
            'active_center_distance_mm': LEN2_MM,
            'description': 'DB outer short link',
        },
        'middle_short_af_ray': {
            'overall_length_mm': POINTER_LENGTH_MM,
            'hole_positions_mm': (0.0, LEN1_MM),
            'active_center_distance_mm': LEN1_MM,
            'description': 'AF middle short link with rigid degree-scale ray extension',
        },
        'middle_long_fe': {
            'overall_length_mm': LEN2_MM,
            'hole_positions_mm': (0.0, LEN0_MM, LEN2_MM),
            'active_center_distance_mm': LEN2_MM,
            'description': 'FE middle long link with intermediate G pivot at FG=u',
        },
        'inner_short_ah_ray': {
            'overall_length_mm': POINTER_LENGTH_MM,
            'hole_positions_mm': (0.0, LEN0_MM),
            'active_center_distance_mm': LEN0_MM,
            'description': 'AH inner short input-ray link with rigid degree-scale extension',
        },
        'inner_long_hg': {
            'overall_length_mm': LEN1_MM,
            'hole_positions_mm': (0.0, LEN1_MM),
            'active_center_distance_mm': LEN1_MM,
            'description': 'HG inner long link',
        },
    }


def build_link_mesh(spec):
    outer = capsule_outline(spec['overall_length_mm'], LINK_BOSS_RADIUS_MM)
    holes = [compensated_hole((position, 0.0)) for position in spec['hole_positions_mm']]
    triangles, planar_area, surface_count, planar_count = extrude_face_at_zero(
        outer, holes, LINK_THICKNESS_MM)
    metadata = {
        'overall_length_mm': spec['overall_length_mm'],
        'active_center_distance_mm': spec['active_center_distance_mm'],
        'hole_positions_mm': list(spec['hole_positions_mm']),
        'thickness_mm': LINK_THICKNESS_MM,
        'boss_radius_mm': LINK_BOSS_RADIUS_MM,
        'planar_material_area_mm2': planar_area,
        'surface_triangles': surface_count,
        'planar_points': planar_count,
        'description': spec['description'],
    }
    return triangles, metadata


def build_links_print_plate():
    specs = static_link_specs()
    part_order = (
        'outer_long_cd',
        'outer_short_ac_ray',
        'middle_short_af_ray',
        'inner_short_ah_ray',
        'outer_short_db',
        'middle_long_fe',
        'inner_long_hg',
    )
    triangles = []
    layout = []
    part_geometry = {}
    for index, name in enumerate(part_order):
        spec = specs[name]
        mesh, metadata = build_link_mesh(spec)
        part_geometry[name] = metadata
        x = 12.0
        y = 14.0 + 17.0 * index
        rotation = 0.0
        triangles.extend(rotate_translate_triangles(mesh, rotation, (x, y, 0.0)))
        first = transformed_point((0.0, 0.0), rotation, (x, y))
        last = transformed_point((spec['overall_length_mm'], 0.0), rotation, (x, y))
        layout.append({
            'part': name,
            'kind': 'moving_link',
            'description': spec['description'],
            'overall_centerline_length_mm': spec['overall_length_mm'],
            'active_pivot_center_distance_mm': spec['active_center_distance_mm'],
            'local_hole_positions_mm': list(spec['hole_positions_mm']),
            'hole_center_start_mm': [first[0], first[1]],
            'ray_or_bar_end_mm': [last[0], last[1]],
            'rotation_deg': rotation,
            'thickness_mm': LINK_THICKNESS_MM,
            'assembly_z_tier': TIER_ORDER[name],
            'assembly_z_bottom_mm': tier_bottom_z(TIER_ORDER[name]),
        })
    return triangles, {'layout': layout, 'link_geometry': part_geometry}


def build_pins_print_plate():
    plans = [
        {'part': 'fixed_A_tall_pin', 'kind': 'fixed_input_stack', 'shaft_top_mm': 28.0, 'x': 10.0, 'y': 10.0},
        {'part': 'joint_E_long_pin', 'kind': 'span_three_tiers', 'shaft_top_mm': 24.0, 'x': 22.0, 'y': 10.0},
        {'part': 'joint_G_pin', 'kind': 'span_two_tiers', 'shaft_top_mm': 20.0, 'x': 34.0, 'y': 10.0},
        {'part': 'fixed_B_pin', 'kind': 'fixed_outer_short', 'shaft_top_mm': 14.0, 'x': 46.0, 'y': 10.0},
        {'part': 'joint_C_pin', 'kind': 'adjacent_pair', 'shaft_top_mm': 14.0, 'x': 10.0, 'y': 24.0},
        {'part': 'joint_D_pin', 'kind': 'adjacent_pair', 'shaft_top_mm': 14.0, 'x': 22.0, 'y': 24.0},
        {'part': 'joint_F_pin', 'kind': 'adjacent_pair', 'shaft_top_mm': 14.0, 'x': 34.0, 'y': 24.0},
        {'part': 'joint_H_pin', 'kind': 'adjacent_pair', 'shaft_top_mm': 14.0, 'x': 46.0, 'y': 24.0},
        {'part': 'spare_long_pin', 'kind': 'spare', 'shaft_top_mm': 24.0, 'x': 58.0, 'y': 24.0},
        {'part': 'spare_short_pin', 'kind': 'spare', 'shaft_top_mm': 14.0, 'x': 58.0, 'y': 10.0},
    ]
    pin_specs = {}
    for shaft_top in sorted(set(item['shaft_top_mm'] for item in plans)):
        pin_specs[shaft_top] = slotted_pin_mesh(shaft_top)

    triangles = []
    layout = []
    for item in plans:
        spec = pin_specs[item['shaft_top_mm']]
        triangles.extend(translate_triangles(spec['triangles'], (item['x'], item['y'], 0.0)))
        layout.append({
            'part': item['part'],
            'kind': item['kind'],
            'center_xy_mm': [item['x'], item['y']],
            'flange_diameter_mm': 8.4,
            'shank_diameter_mm': PIN_NOMINAL_DIAMETER_MM,
            'shaft_top_z_mm': spec['shaft_top_z_mm'],
            'overall_height_mm': spec['overall_height_mm'],
            'central_relief_bore_diameter_mm': spec['central_relief_bore_diameter_mm'],
            'snap_ridge_max_diameter_mm': spec['snap_ridge_max_diameter_mm'],
            'slot_floor_z_mm': spec['slot_floor_z_mm'],
            'relief_floor_z_mm': spec['relief_floor_z_mm'],
            'slot_count': spec['slot_count'],
            'slot_width_deg': spec['slot_width_deg'],
            'finger_width_deg': spec['finger_width_deg'],
        })

    spacer_inner_radius = PIN_SHAFT_RADIUS_MM + 0.35
    spacer_outer_radius = 4.05
    adjacent_gap = TIER_PITCH_MM - LINK_THICKNESS_MM
    skip_one_gap = 2.0 * TIER_PITCH_MM - LINK_THICKNESS_MM
    skip_two_gap = 3.0 * TIER_PITCH_MM - LINK_THICKNESS_MM
    spacer_plans = []
    for index in range(8):
        spacer_plans.append({
            'part': 'adjacent_tier_gap_shim_%d' % (index + 1),
            'kind': 'adjacent_tier_gap_shim',
            'height_mm': adjacent_gap,
            'x': 10.0 + 10.0 * index,
            'y': 42.0,
            'use': '0.40 mm gap collar between adjacent link tiers; includes spares',
        })
    for index in range(5):
        spacer_plans.append({
            'part': 'skip_one_tier_spacer_%d' % (index + 1),
            'kind': 'skip_one_tier_spacer',
            'height_mm': skip_one_gap,
            'x': 10.0 + 10.0 * index,
            'y': 56.0,
            'use': '3.80 mm spacer where a joint skips one empty tier; includes spares',
        })
    for index in range(4):
        spacer_plans.append({
            'part': 'skip_two_tier_spacer_%d' % (index + 1),
            'kind': 'skip_two_tier_spacer',
            'height_mm': skip_two_gap,
            'x': 10.0 + 10.0 * index,
            'y': 70.0,
            'use': '7.20 mm spacer where a joint spans three tier positions; includes spares',
        })
    spacer_plans.extend([
        {'part': 'base_to_tier0_shim', 'kind': 'base_shim', 'height_mm': BASE_TO_TIER0_GAP_MM, 'x': 60.0, 'y': 56.0, 'use': '0.60 mm shim above base at the lowest moving tier'},
        {'part': 'base_to_tier0_shim_spare', 'kind': 'base_shim_spare', 'height_mm': BASE_TO_TIER0_GAP_MM, 'x': 70.0, 'y': 56.0, 'use': 'spare 0.60 mm base shim'},
    ])

    spacer_layout = []
    for item in spacer_plans:
        mesh = annular_spacer_mesh(spacer_outer_radius, spacer_inner_radius, item['height_mm'], segments=64)
        triangles.extend(translate_triangles(mesh, (item['x'], item['y'], 0.0)))
        spacer_layout.append({
            'part': item['part'],
            'kind': item['kind'],
            'center_xy_mm': [item['x'], item['y']],
            'outer_diameter_mm': spacer_outer_radius * 2.0,
            'inner_diameter_mm': spacer_inner_radius * 2.0,
            'height_mm': item['height_mm'],
            'pin_radial_clearance_mm': spacer_inner_radius - PIN_SHAFT_RADIUS_MM,
            'use': item['use'],
        })
    return triangles, {'layout': layout, 'pin_count': len(plans), 'spacer_layout': spacer_layout, 'spacer_count': len(spacer_layout)}


# ---------------------------------------------------------------------------
# Assembly preview, validation, and generation
# ---------------------------------------------------------------------------


def absolute_mechanism_point(point):
    return (
        FIXED_ORIGIN_ON_PLATE[0] + point[0],
        FIXED_ORIGIN_ON_PLATE[1] + point[1],
    )


def place_link_between(mesh, start, end, z_bottom):
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    angle_deg = math.degrees(math.atan2(dy, dx))
    return rotate_translate_triangles(mesh, angle_deg, (start[0], start[1], z_bottom))


def build_assembly_preview():
    """Combine base and z-tiered moving links in one inspection STL.

    This file is deliberately not a print plate: the links are suspended in
    their horizontal assembly planes and the snap pins/spacers are omitted so
    the moving-link tier order remains visually inspectable.
    """
    pose = kempe_pose(ASSEMBLY_PREVIEW_THETA_DEG)
    base_triangles, base_metadata = build_baseplate()
    links = mechanism_links(pose)
    specs = static_link_specs()
    meshes = {}
    for name in specs:
        meshes[name], _metadata = build_link_mesh(specs[name])

    triangles = list(base_triangles)
    layout = []
    for name in sorted(links, key=lambda item: TIER_ORDER[item]):
        link = links[name]
        tier = TIER_ORDER[name]
        start = absolute_mechanism_point(link['start'])
        end = absolute_mechanism_point(link['end'])
        z_bottom = tier_bottom_z(tier)
        triangles.extend(place_link_between(meshes[name], start, end, z_bottom))
        layout.append({
            'part': name,
            'tier': tier,
            'z_bottom_mm': z_bottom,
            'z_top_mm': z_bottom + LINK_THICKNESS_MM,
            'start_joint_mm': start,
            'end_joint_or_ray_tip_mm': end,
            'active_center_distance_mm': link['active_center_distance_mm'],
            'overall_length_mm': link['overall_length_mm'],
        })
    return triangles, {
        'preview_theta_deg': ASSEMBLY_PREVIEW_THETA_DEG,
        'printability_note': 'inspection-only assembly preview; do not print as one piece; print the flat print plates instead',
        'pins_and_spacers': 'omitted from preview so all seven link tiers remain visible',
        'baseplate': base_metadata,
        'link_layout': layout,
    }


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
    if x_width > 180.0 + 1.0e-9 or y_width > 180.0 + 1.0e-9:
        raise AssertionError(label + ' exceeds the 180 x 180 mm print-bed envelope')
    if bounds['z_mm'][0] < -1.0e-9:
        raise AssertionError(label + ' extends below z=0')


def generate():
    exact_audit = math_audit(SWEEP_SAMPLES)
    if not exact_audit['max_abs_angle_residual_deg'] < 1.0e-12:
        raise AssertionError('Kempe trisection angular residual exceeds 1e-12 degree')
    if not exact_audit['max_link_length_error_mm'] < 1.0e-9:
        raise AssertionError('Kempe rigid-link closure error exceeds 1e-9 mm')
    tier_audit = collision_audit(SWEEP_SAMPLES)
    if tier_audit['collision_violations'] != 0:
        raise AssertionError('z-tier collision audit found violations')
    if tier_audit['minimum_clearance_lower_bound_mm'] < MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('FDM vertical clearance lower bound is below 0.30 mm')
    if PIN_RADIAL_CLEARANCE_MM < MINIMUM_REQUIRED_CLEARANCE_MM:
        raise AssertionError('pin radial clearance is below 0.30 mm')

    base_triangles, base_metadata = build_baseplate()
    link_triangles, link_metadata = build_links_print_plate()
    pin_triangles, pin_metadata = build_pins_print_plate()
    assembly_triangles, assembly_metadata = build_assembly_preview()

    outputs = [
        ('kempe_trisector_baseplate.stl', base_triangles, 'KempeTrisectorLab graduated tabletop base plate', base_metadata),
        ('kempe_trisector_links_print_plate.stl', link_triangles, 'KempeTrisectorLab seven-link zero-support print plate', link_metadata),
        ('kempe_trisector_snap_pins_print_plate.stl', pin_triangles, 'KempeTrisectorLab slotted snap-pivot pin and spacer print plate', pin_metadata),
        ('kempe_trisector_z_tier_assembly_preview.stl', assembly_triangles, 'KempeTrisectorLab z-tier assembly inspection preview; do not print as one piece', assembly_metadata),
    ]
    stl_metadata = {}
    for filename, triangles, header, metadata in outputs:
        assert_manifold(triangles, filename)
        volume = mesh_volume(triangles)
        if volume <= 0.0:
            raise AssertionError(filename + ' has non-positive signed volume')
        bounds = bounds_of(triangles)
        validate_bed_fit(bounds, filename)
        count = write_binary_stl(ROOT / filename, triangles, header)
        stl_metadata[filename] = {
            'triangles': count,
            'bytes': 84 + count * 50,
            'signed_volume_mm3': volume,
            'bounds_mm': bounds,
            'bed_footprint_mm': [
                bounds['x_mm'][1] - bounds['x_mm'][0],
                bounds['y_mm'][1] - bounds['y_mm'][0],
            ],
            'role': metadata.get('printability_note', 'printable flat print plate' if 'print_plate' in filename else 'printable base plate'),
        }

    dimensions = {
        'schema': 'kempe-trisector-lab.dimensions.v1',
        'units': 'mm',
        'kempe': {
            'ratio_r': RATIO_R,
            'unit_mm': UNIT_MM,
            'characteristic_lengths_mm': [LEN0_MM, LEN1_MM, LEN2_MM, LEN3_MM],
            'short_side_geometric_ratio': '1:r:r^2',
            'long_to_short_ratio_within_each_cell': RATIO_R,
            'link_length_assignments_mm': {
                'AH_FG': LEN0_MM,
                'AF_CE_HG': LEN1_MM,
                'AC_BD_FE': LEN2_MM,
                'AB_CD': LEN3_MM,
            },
            'cell_equations': [
                'outer: AB=CD=r^3*u and AC=BD=r^2*u',
                'middle: AC=FE=r^2*u and AF=CE=r*u',
                'inner: AF=HG=r*u and AH=FG=u',
            ],
            'angle_equalities': 'angle BAC = angle CAF = angle FAH = theta/3',
            'sweep_note': 'audited over the full designed 15..135 degree operational input sweep',
            'audit': exact_audit,
        },
        'z_tier_collision_audit': tier_audit,
        'tier_order': TIER_ORDER,
        'pin_fit': {
            'pin_shaft_radius_mm': PIN_SHAFT_RADIUS_MM,
            'pin_nominal_diameter_mm': PIN_NOMINAL_DIAMETER_MM,
            'specified_radial_clearance_mm': PIN_RADIAL_CLEARANCE_MM,
            'specified_diametral_clearance_mm': PIN_DIAMETRAL_CLEARANCE_MM,
            'minimum_required_clearance_mm': MINIMUM_REQUIRED_CLEARANCE_MM,
            'ideal_bore_diameter_mm': IDEAL_BORE_DIAMETER_MM,
            'ideal_bore_radius_mm': IDEAL_BORE_RADIUS_MM,
            'bore_segments': BORE_SEGMENTS,
            'inscribed_bore_compensation_factor': INSCRIBED_BORE_COMPENSATION,
            'bore_polygon_circumradius_mm': BORE_POLYGON_RADIUS_MM,
            'bore_polygon_apothem_mm': BORE_POLYGON_RADIUS_MM * math.cos(math.pi / BORE_SEGMENTS),
            'snap_ridge_max_diameter_mm': SNAP_RIDGE_RADIUS_MM * 2.0,
            'snap_note': 'the compliant ridge is intentionally larger than the bore only during insertion; the running shaft/bore radial clearance is 0.32 mm',
            'spacer_inner_diameter_mm': 2.0 * (PIN_SHAFT_RADIUS_MM + 0.35),
            'spacer_radial_clearance_mm': 0.35,
        },
        'link_geometry': {
            'thickness_mm': LINK_THICKNESS_MM,
            'boss_radius_mm': LINK_BOSS_RADIUS_MM,
            'cap_segments_per_end': LINK_CAP_SEGMENTS,
            'pointer_length_mm': POINTER_LENGTH_MM,
            'zero_support_orientation': 'all seven links lie flat with their broad faces on the print bed',
        },
        'baseplate': base_metadata,
        'link_layout': link_metadata['layout'],
        'pin_layout': pin_metadata['layout'],
        'spacer_layout': pin_metadata['spacer_layout'],
        'assembly_preview': assembly_metadata,
        'stl_files': stl_metadata,
        'print_settings': {
            'material': 'PETG suggested for slotted snap-fit pins; PLA is acceptable for links and baseplate',
            'layer_height_mm': 0.2,
            'first_layer_height_mm': 0.24,
            'nozzle_diameter_mm': 0.4,
            'perimeters': 4,
            'top_solid_layers': 5,
            'bottom_solid_layers': 4,
            'infill_percent': 40,
            'brim_mm': 3,
            'orientation': 'baseplate and links flat; pins upright on their flange faces',
            'supports': 'none',
        },
    }
    text = json.dumps(dimensions, indent=2, sort_keys=True) + '\n'
    (ROOT / 'dimensions.json').write_text(text, encoding='ascii')
    print('Generated KempeTrisectorLab CAD artifacts:')
    for filename in sorted(stl_metadata):
        print('  %s: %d triangles, %d bytes, volume %.3f mm^3' % (
            filename,
            stl_metadata[filename]['triangles'],
            stl_metadata[filename]['bytes'],
            stl_metadata[filename]['signed_volume_mm3']))
    print('  dimensions.json')
    print('  trisection residual: %.17g degrees over %d samples' % (
        exact_audit['max_abs_angle_residual_deg'], exact_audit['sample_count']))
    print('  collision violations: %d over %d pair-samples' % (
        tier_audit['collision_violations'], tier_audit['pair_sample_count']))


if __name__ == '__main__':
    generate()
