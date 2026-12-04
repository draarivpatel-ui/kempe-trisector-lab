"""Deterministic verification suite for KempeTrisectorLab.

Everything uses the Python standard library.  The suite independently checks
Kempe's nested-contraparallelogram closure, exact angle trisection, z-tier
clearance, binary STL topology, offline-browser hygiene, OpenSCAD metadata,
and honesty of the documentation.  It uses no network access and never pushes,
deploys, registers, or submits anything.
"""

from __future__ import print_function

import hashlib
import html.parser
import itertools
import json
import math
import re
import struct
import subprocess
import sys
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
POINTER_LENGTH = 64.0
LINK_THICKNESS = 3.0
TIER_PITCH = 3.4
BASE_THICKNESS = 4.0
BASE_TO_TIER0_GAP = 0.6
MIN_CLEARANCE = 0.30
PIN_SHAFT_RADIUS = 2.5
PIN_RADIAL_CLEARANCE = 0.32
IDEAL_BORE_RADIUS = 2.82
EXPECTED_TIERS = {
    'outer_short_db': 0,
    'outer_long_cd': 1,
    'outer_short_ac_ray': 2,
    'middle_short_af_ray': 3,
    'middle_long_fe': 4,
    'inner_short_ah_ray': 5,
    'inner_long_hg': 6,
}
STL_NAMES = (
    'kempe_trisector_baseplate.stl',
    'kempe_trisector_links_print_plate.stl',
    'kempe_trisector_snap_pins_print_plate.stl',
    'kempe_trisector_z_tier_assembly_preview.stl',
)


def generate_artifacts():
    command = [sys.executable, str(CAD / 'generate_trisector.py')]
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


GENERATION_RESULT = generate_artifacts()
DIMENSIONS = json.loads((CAD / 'dimensions.json').read_text(encoding='ascii'))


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
    F = min(circle_intersections(A, L1, E, L2), key=lambda point: polar_deg(point))
    g_fraction = L0 / L2
    G = (F[0] + g_fraction * (E[0] - F[0]), F[1] + g_fraction * (E[1] - F[1]))
    H = min(circle_intersections(A, L0, G, L1), key=lambda point: polar_deg(point))
    angle_c = polar_deg(C)
    angle_f = polar_deg(F)
    angle_h = polar_deg(H)
    length_errors = {
        'AB': abs(distance(A, B) - L3),
        'AC': abs(distance(A, C) - L2),
        'CD': abs(distance(C, D) - L3),
        'DB': abs(distance(D, B) - L2),
        'CE': abs(distance(C, E) - L1),
        'AF': abs(distance(A, F) - L1),
        'FE': abs(distance(F, E) - L2),
        'FG': abs(distance(F, G) - L0),
        'AH': abs(distance(A, H) - L0),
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
        'theta': theta_deg,
        'beta': beta_deg,
        'A': A, 'B': B, 'C': C, 'D': D, 'E': E, 'F': F, 'G': G, 'H': H,
        'angle_c': angle_c,
        'angle_f': angle_f,
        'angle_h': angle_h,
        'gap1': angle_c,
        'gap2': angle_f - angle_c,
        'gap3': angle_h - angle_f,
        'length_errors': length_errors,
        'max_length_error': max(length_errors.values()),
        'residuals': residuals,
        'max_residual': max(residuals.values()),
    }


def sweep_poses(samples=SAMPLES):
    for index in range(samples):
        theta = SWEEP_MIN + (SWEEP_MAX - SWEEP_MIN) * index / (samples - 1)
        yield independent_pose(theta)


def collinearity_error(a, b, c):
    cross = (c[0] - a[0]) * (b[1] - a[1]) - (c[1] - a[1]) * (b[0] - a[0])
    return abs(cross) / distance(a, c)


# ---------------------------------------------------------------------------
# Binary STL parsing helpers
# ---------------------------------------------------------------------------


def read_binary_stl(path):
    data = path.read_bytes()
    if len(data) < 84 or (len(data) - 84) % 50 != 0:
        raise AssertionError(path.name + ' has invalid binary STL byte length')
    declared = struct.unpack('<I', data[80:84])[0]
    actual = (len(data) - 84) // 50
    if declared != actual:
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
    if offset != len(data):
        raise AssertionError(path.name + ' has trailing bytes')
    return {'path': path, 'data': data, 'count': declared, 'triangles': triangles}


def sub3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def dot3(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def triangle_signed_volume(vertices):
    a, b, c = vertices
    return (
        a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0])
    ) / 6.0


def stl_volume(stl):
    return sum(triangle_signed_volume(item['vertices']) for item in stl['triangles'])


def stl_bounds(stl):
    xs = []
    ys = []
    zs = []
    for item in stl['triangles']:
        for vertex in item['vertices']:
            xs.append(vertex[0])
            ys.append(vertex[1])
            zs.append(vertex[2])
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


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
        worst = max(pose['max_length_error'] for pose in sweep_poses())
        self.assertLess(worst, 1.0e-9)

    def test_intermediate_pivots_stay_collinear(self):
        worst = 0.0
        for pose in sweep_poses(241):
            worst = max(
                worst,
                collinearity_error(pose['C'], pose['E'], pose['D']),
                collinearity_error(pose['F'], pose['G'], pose['E']),
            )
        self.assertLess(worst, 1.0e-9)

    def test_endpoint_and_mid_sweep_ray_directions(self):
        for theta in (15.0, 60.0, 135.0):
            pose = independent_pose(theta)
            self.assertAlmostEqual(pose['angle_c'], theta / 3.0, places=12)
            self.assertAlmostEqual(pose['angle_f'], 2.0 * theta / 3.0, places=12)
            self.assertAlmostEqual(pose['angle_h'], theta, places=12)

    def test_dimensions_json_matches_geometry_audit(self):
        audit = DIMENSIONS['kempe']['audit']
        independent_worst = max(pose['max_residual'] for pose in sweep_poses())
        self.assertEqual(audit['sample_count'], SAMPLES)
        self.assertLess(audit['max_abs_angle_residual_deg'], 1.0e-12)
        self.assertAlmostEqual(audit['max_abs_angle_residual_deg'], independent_worst, delta=2.0e-13)
        self.assertLess(audit['max_link_length_error_mm'], 1.0e-9)


# ---------------------------------------------------------------------------
# Collision and clearance audit
# ---------------------------------------------------------------------------


class TestCollisionClearance(unittest.TestCase):
    def test_zero_collisions_reported(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertEqual(audit['collision_violations'], 0)
        self.assertEqual(audit['violations'], [])
        self.assertEqual(audit['pair_count_per_pose'], 21)
        self.assertEqual(audit['pair_sample_count'], 21 * SAMPLES)

    def test_minimum_fdm_clearances(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertGreaterEqual(audit['minimum_vertical_link_gap_mm'], MIN_CLEARANCE)
        self.assertGreaterEqual(audit['pin_radial_clearance_mm'], MIN_CLEARANCE)
        self.assertGreaterEqual(audit['base_to_lowest_link_gap_mm'], MIN_CLEARANCE)
        self.assertAlmostEqual(audit['minimum_vertical_link_gap_mm'], TIER_PITCH - LINK_THICKNESS, places=12)

    def test_unique_tier_assignment(self):
        self.assertEqual(DIMENSIONS['tier_order'], EXPECTED_TIERS)
        self.assertEqual(len(set(EXPECTED_TIERS.values())), len(EXPECTED_TIERS))
        self.assertEqual(sorted(EXPECTED_TIERS.values()), list(range(7)))

    def test_independent_z_gap_calculation(self):
        def bottom(tier):
            return BASE_THICKNESS + BASE_TO_TIER0_GAP + tier * TIER_PITCH
        def top(tier):
            return bottom(tier) + LINK_THICKNESS
        gaps = []
        for first, second in itertools.combinations(sorted(set(EXPECTED_TIERS.values())), 2):
            gaps.append(bottom(second) - top(first))
        self.assertAlmostEqual(min(gaps), TIER_PITCH - LINK_THICKNESS, places=12)
        self.assertGreaterEqual(min(gaps), MIN_CLEARANCE)

    def test_xy_crossings_are_explicitly_z_separated(self):
        audit = DIMENSIONS['z_tier_collision_audit']
        self.assertGreater(audit['nonshared_xy_crossing_events_separated_by_z'], 0)
        self.assertGreater(audit['coaxial_joint_pair_events'], 0)
        self.assertEqual(audit['tier_count'], 7)
        self.assertIn('distinct horizontal z tier', audit['audit_note'])

    def test_pin_fit_metadata(self):
        fit = DIMENSIONS['pin_fit']
        self.assertEqual(fit['pin_shaft_radius_mm'], PIN_SHAFT_RADIUS)
        self.assertEqual(fit['specified_radial_clearance_mm'], PIN_RADIAL_CLEARANCE)
        self.assertAlmostEqual(fit['ideal_bore_radius_mm'], IDEAL_BORE_RADIUS, places=12)
        self.assertGreaterEqual(fit['specified_radial_clearance_mm'], MIN_CLEARANCE)
        self.assertGreater(fit['bore_polygon_apothem_mm'], IDEAL_BORE_RADIUS - 1.0e-4)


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

    def test_binary_byte_structure_and_headers(self):
        for name, stl in self.stls.items():
            self.assertEqual(len(stl['data']), 84 + 50 * stl['count'])
            self.assertNotEqual(stl['data'][:80].strip(), b'')
            self.assertTrue(all(byte < 128 for byte in stl['data'][:80]))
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

    def test_positive_volume(self):
        for name, stl in self.stls.items():
            self.assertGreater(stl_volume(stl), 0.0, name + ' non-positive signed volume')

    def test_bed_fit_and_nonnegative_z(self):
        for name, stl in self.stls.items():
            xb, yb, zb = stl_bounds(stl)
            self.assertLessEqual(xb[1] - xb[0], 180.0, name)
            self.assertLessEqual(yb[1] - yb[0], 180.0, name)
            self.assertGreaterEqual(zb[0], 0.0, name)

    def test_dimensions_metadata_matches_stl_files(self):
        for name, stl in self.stls.items():
            metadata = DIMENSIONS['stl_files'][name]
            xb, yb, zb = stl_bounds(stl)
            self.assertEqual(metadata['triangles'], stl['count'])
            self.assertEqual(metadata['bytes'], len(stl['data']))
            self.assertAlmostEqual(metadata['signed_volume_mm3'], stl_volume(stl), delta=0.02)
            self.assertAlmostEqual(metadata['bed_footprint_mm'][0], xb[1] - xb[0], places=5)
            self.assertAlmostEqual(metadata['bed_footprint_mm'][1], yb[1] - yb[0], places=5)
            self.assertAlmostEqual(metadata['bounds_mm']['z_mm'][0], zb[0], places=5)
            self.assertAlmostEqual(metadata['bounds_mm']['z_mm'][1], zb[1], places=5)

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


# ---------------------------------------------------------------------------
# Offline interactive studio
# ---------------------------------------------------------------------------


class AssetCollector(html.parser.HTMLParser):
    def __init__(self):
        html.parser.HTMLParser.__init__(self)
        self.external = []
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
                self.external.append((tag, key, value))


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
        urls = re.findall(r'https?://[^\s"\']+', self.text)
        # The only URI is the required SVG XML namespace identifier.  It is a
        # namespace name, not a fetched asset or network dependency.
        self.assertEqual(sorted(set(urls)), ['http://www.w3.org/2000/svg'])
        self.assertNotIn('cdn.', self.text.lower())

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
        self.assertIn('replayed', self.text.lower())

    def test_svg_export_is_local_and_self_contained(self):
        self.assertIn('function exportSvg()', self.text)
        self.assertIn('image/svg+xml;charset=utf-8', self.text)
        self.assertIn('Blob', self.text)
        self.assertIn('URL.createObjectURL', self.text)
        self.assertIn('kempe-trisector-theta-', self.text)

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


# ---------------------------------------------------------------------------
# Reference CAD, documentation honesty, and determinism
# ---------------------------------------------------------------------------


class TestReferenceCAD(unittest.TestCase):
    def test_openscad_reference_exists_with_exact_ratio(self):
        text = (CAD / 'trisector_reference.scad').read_text(encoding='utf-8')
        self.assertIn('ratio_r = 2.0', text)
        self.assertIn('unit_mm = 9.0', text)
        self.assertIn('function kempe_pose', text)
        self.assertIn('graduated_baseplate', text)
        self.assertIn('snap_pin_reference', text)

    def test_openscad_has_no_external_dependencies(self):
        text = (CAD / 'trisector_reference.scad').read_text(encoding='utf-8')
        self.assertNotRegex(text, r'^\s*(include|use)\s*<',)
        self.assertNotIn('http://', text)
        self.assertNotIn('https://', text)

    def test_python_generator_is_standard_library_only_and_offline(self):
        source = (CAD / 'generate_trisector.py').read_text(encoding='utf-8')
        imports = sorted(set(re.findall(r'^(?:import|from)\s+([A-Za-z_][A-Za-z0-9_]*)', source, re.MULTILINE)))
        self.assertEqual(imports, ['itertools', 'json', 'math', 'pathlib', 'struct'])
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
            r'\bI printed\b',
            r'\bwe printed\b',
            r'\bsuccessfully printed\b',
            r'\btested on (my|our|the) printer\b',
            r'\bprinted and assembled\b',
            r'\bphysical tests? (showed|confirmed|passed)\b',
            r'\bmeasured on the printed\b',
            r'\bphoto(?:graph)? of (?:my|our|the) printed\b',
        ]
        for pattern in banned_patterns:
            self.assertIsNone(re.search(pattern, self.combined, re.IGNORECASE), pattern)

    def test_no_push_deploy_register_or_submission_instructions(self):
        forbidden_commands = ('git push', 'ssh ', 'scp ', 'rsync ', 'curl ', 'wget ', 'npm publish')
        for command in forbidden_commands:
            self.assertNotIn(command, self.combined.lower())
        self.assertIn('not** include scripts or instructions to push, deploy, register, submit', self.readme)

    def test_documented_stl_metrics_match_generation(self):
        for name in STL_NAMES:
            metadata = DIMENSIONS['stl_files'][name]
            triangles = format(metadata['triangles'], ',')
            byte_count = format(metadata['bytes'], ',')
            self.assertIn(triangles, self.readme)
            self.assertIn(byte_count, self.readme)
        self.assertIn('2.7000623958883807e-13', self.worksheet)

    def test_required_safety_and_branch_honesty(self):
        self.assertIn('assembly-mode instability', self.worksheet)
        self.assertIn('never force the linkage', self.worksheet.lower())
        self.assertIn('precision metrology instrument', self.worksheet)
        self.assertIn('not represented as physical measurements', self.worksheet)


class TestDeterministicGeneration(unittest.TestCase):
    def test_generation_is_byte_deterministic(self):
        targets = [CAD / name for name in STL_NAMES] + [CAD / 'dimensions.json']
        before = {path.name: sha256(path) for path in targets}
        result = generate_artifacts()
        self.assertEqual(result.returncode, 0)
        after = {path.name: sha256(path) for path in targets}
        self.assertEqual(before, after)

    def test_generator_console_reports_required_audits(self):
        output = GENERATION_RESULT.stdout
        self.assertIn('trisection residual:', output)
        self.assertIn('collision violations: 0', output)
        self.assertIn('kempe_trisector_baseplate.stl', output)
        self.assertIn('dimensions.json', output)


if __name__ == '__main__':
    unittest.main()
