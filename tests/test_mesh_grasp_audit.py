"""Standalone unit & integration tests for mesh_grasp_audit.py (zero external deps)."""

from __future__ import annotations

import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import mesh_grasp_audit as auditor  # noqa: E402


def _write_binary_stl(path: Path, verts: list[tuple[float, float, float]], faces: list[tuple[int, int, int]]) -> None:
    buf = bytearray(b"HULL6_TEST_STL".ljust(80, b"\x00"))
    buf.extend(struct.pack("<I", len(faces)))
    for i0, i1, i2 in faces:
        v0, v1, v2 = verts[i0], verts[i1], verts[i2]
        buf.extend(struct.pack("<12fH", 0.0, 0.0, 0.0, *v0, *v1, *v2, 0))
    path.write_bytes(bytes(buf))


def _write_obj(path: Path, verts: list[tuple[float, float, float]], faces: list[tuple[int, int, int]]) -> None:
    lines = [f"v {x} {y} {z}" for x, y, z in verts]
    lines += [f"f {a + 1} {b + 1} {c + 1}" for a, b, c in faces]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _unit_box(sx: float, sy: float, sz: float, invert: bool = False):
    verts = [
        (0.0, 0.0, 0.0), (sx, 0.0, 0.0), (sx, sy, 0.0), (0.0, sy, 0.0),
        (0.0, 0.0, sz), (sx, 0.0, sz), (sx, sy, sz), (0.0, sy, sz),
    ]
    faces = [
        (0, 2, 1), (0, 3, 2),  # bottom (-z)
        (4, 5, 6), (4, 6, 7),  # top (+z)
        (0, 1, 5), (0, 5, 4),  # front (-y)
        (2, 3, 7), (2, 7, 6),  # back (+y)
        (0, 4, 7), (0, 7, 3),  # left (-x)
        (1, 2, 6), (1, 6, 5),  # right (+x)
    ]
    if invert:
        faces = [(a, c, b) for a, b, c in faces]
    return verts, faces


def _concave_l_prism():
    poly = [(0.0, 0.0), (0.06, 0.0), (0.06, 0.02), (0.02, 0.02), (0.02, 0.06), (0.0, 0.06)]
    n = len(poly)
    verts = [(x, y, 0.0) for x, y in poly] + [(x, y, 0.04) for x, y in poly]
    top_tris = [(0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 5)]
    faces = [(a, c, b) for a, b, c in top_tris] + [(a + n, b + n, c + n) for a, b, c in top_tris]
    for i in range(n):
        j = (i + 1) % n
        faces.append((i, j, j + n))
        faces.append((i, j + n, i + n))
    return verts, faces


class MeshGraspAuditTests(unittest.TestCase):
    def test_clean_convex_cube_binary_stl_passes_strict(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "cube_50mm.stl"
            verts, faces = _unit_box(0.05, 0.05, 0.05)
            _write_binary_stl(p, verts, faces)

            res = subprocess.run(
                [sys.executable, str(ROOT / "mesh_grasp_audit.py"), str(p), "--strict"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            self.assertIn("[CLEAN]", res.stdout)
            self.assertIn("https://hull6.com", res.stdout)
            self.assertNotRegex(res.stdout.lower(), r"[a-z0-9-]+\.hull6\.com")
            self.assertNotIn("$", res.stdout)

            report = auditor.audit_mesh(p)
            self.assertTrue(report["topology"]["watertight"])
            self.assertFalse(report["concavity"]["is_concave"])
            self.assertAlmostEqual(report["geometry"]["signed_volume_m3"], 0.05 ** 3, places=9)

    def test_concave_l_prism_detects_reflex_edge_and_warns_convex_hull(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "l_bracket.obj"
            verts, faces = _concave_l_prism()
            _write_obj(p, verts, faces)

            report = auditor.audit_mesh(p)
            self.assertEqual(report["status"], "warnings")
            self.assertTrue(report["topology"]["watertight"])
            self.assertTrue(report["concavity"]["is_concave"])
            self.assertGreaterEqual(report["concavity"]["max_concave_angle_deg"], 85.0)
            warn_codes = {w["code"] for w in report["warnings"]}
            self.assertIn("concave_mesh_requires_decomposition", warn_codes)

    def test_detects_inverted_normals_holes_and_millimeter_units(self):
        with tempfile.TemporaryDirectory() as tmp:
            # 1. Inverted closed cube exported in millimeters (60 x 60 x 60 m!)
            p_inv = Path(tmp) / "inverted_mm.stl"
            verts, faces = _unit_box(60.0, 60.0, 60.0, invert=True)
            _write_binary_stl(p_inv, verts, faces)
            rep_inv = auditor.audit_mesh(p_inv)
            self.assertEqual(rep_inv["status"], "errors_found")
            self.assertIn("inverted_normals", {e["code"] for e in rep_inv["errors"]})
            self.assertIn("suspected_millimeter_units", {w["code"] for w in rep_inv["warnings"]})

            # 2. Open mesh with a missing face (hole -> 3 boundary edges)
            p_hole = Path(tmp) / "hole.obj"
            verts2, faces2 = _unit_box(0.05, 0.05, 0.05)
            _write_obj(p_hole, verts2, faces2[:-1])
            res = subprocess.run(
                [sys.executable, str(ROOT / "mesh_grasp_audit.py"), str(p_hole), "--json"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 1)
            rep_hole = json.loads(res.stdout)
            self.assertFalse(rep_hole["topology"]["watertight"])
            self.assertEqual(rep_hole["topology"]["boundary_edges"], 3)
            self.assertIn("open_mesh_not_watertight", {e["code"] for e in rep_hole["errors"]})


if __name__ == "__main__":
    unittest.main()
