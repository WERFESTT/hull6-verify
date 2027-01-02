"""Standalone unit & integration tests for urdf_physics_audit.py (zero external deps)."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import urdf_physics_audit as auditor  # noqa: E402


CLEAN_URDF = """<?xml version="1.0"?>
<robot name="clean_gripper">
  <link name="base_link">
    <inertial>
      <mass value="1.2"/>
      <inertia ixx="0.01" ixy="0.0" ixz="0.0" iyy="0.01" iyz="0.0" izz="0.01"/>
    </inertial>
    <visual><geometry><box size="0.1 0.1 0.05"/></geometry></visual>
    <collision><geometry><box size="0.1 0.1 0.05"/></geometry></collision>
  </link>
  <link name="finger_left">
    <inertial>
      <mass value="0.15"/>
      <inertia ixx="0.0004" ixy="0.00002" ixz="0.0" iyy="0.0005" iyz="0.0" izz="0.0006"/>
    </inertial>
    <visual><geometry><mesh filename="meshes/finger.stl" scale="1 1 1"/></geometry></visual>
    <collision><geometry><box size="0.02 0.02 0.08"/></geometry></collision>
  </link>
  <joint name="left_finger_joint" type="revolute">
    <parent link="base_link"/>
    <child link="finger_left"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.8" upper="0.8" effort="12.0" velocity="4.0"/>
  </joint>
</robot>
"""


BROKEN_URDF = """<?xml version="1.0"?>
<robot name="broken_hand">
  <link name="base_link"/>
  <link name="bad_inertia_link">
    <inertial>
      <mass value="0.5"/>
      <!-- Violates triangle inequality: 0.01 + 0.01 < 0.09 -->
      <inertia ixx="0.01" ixy="0.0" ixz="0.0" iyy="0.01" iyz="0.0" izz="0.09"/>
    </inertial>
    <visual><geometry><mesh filename="meshes/does_not_exist.stl" scale="0.001 0.001 0.001"/></geometry></visual>
  </link>
  <link name="non_pd_link">
    <inertial>
      <mass value="0.3"/>
      <!-- Diagonal > 0, but off-diagonal ixy=0.05 makes determinant negative! -->
      <inertia ixx="0.01" ixy="0.05" ixz="0.0" iyy="0.01" iyz="0.0" izz="0.01"/>
    </inertial>
    <collision><geometry><sphere radius="-0.02"/></geometry></collision>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base_link"/>
    <child link="bad_inertia_link"/>
    <axis xyz="0 0 0"/>
    <!-- Degrees instead of radians! -->
    <limit lower="-90" upper="90" effort="0" velocity="0"/>
  </joint>
  <joint name="j2" type="prismatic">
    <parent link="bad_inertia_link"/>
    <child link="non_pd_link"/>
    <axis xyz="1 0 0"/>
    <limit lower="0.1" upper="0.02" effort="5.0" velocity="1.0"/>
  </joint>
</robot>
"""


class UrdfPhysicsAuditTests(unittest.TestCase):
    def test_eigenvalues_exact_for_known_symmetric_matrix(self):
        # Matrix with off-diagonal coupling: diag(2,2,2) + offdiag(1,0,0) -> eigenvalues 1, 2, 3
        l1, l2, l3 = auditor.symmetric_3x3_eigenvalues(2.0, 1.0, 0.0, 2.0, 0.0, 2.0)
        self.assertAlmostEqual(l1, 1.0, places=9)
        self.assertAlmostEqual(l2, 2.0, places=9)
        self.assertAlmostEqual(l3, 3.0, places=9)

    def test_clean_urdf_passes_with_zero_errors_and_warnings(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "meshes").mkdir()
            (root / "meshes" / "finger.stl").write_bytes(b"solid test\nendsolid test\n")
            urdf = root / "clean.urdf"
            urdf.write_text(CLEAN_URDF, encoding="utf-8")

            res = subprocess.run(
                [sys.executable, str(ROOT / "urdf_physics_audit.py"), str(urdf), "--strict"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
            self.assertIn("[CLEAN]", res.stdout)
            self.assertIn("https://hull6.com", res.stdout)
            self.assertNotRegex(res.stdout.lower(), r"[a-z0-9-]+\.hull6\.com")
            self.assertNotIn("$", res.stdout)

    def test_broken_urdf_catches_all_physics_and_collision_defects(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            urdf = root / "broken.urdf"
            urdf.write_text(BROKEN_URDF, encoding="utf-8")

            res = subprocess.run(
                [sys.executable, str(ROOT / "urdf_physics_audit.py"), str(urdf), "--json"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 1)
            report = json.loads(res.stdout)
            self.assertEqual(report["status"], "errors_found")
            err_codes = {item["code"] for item in report["errors"]}
            warn_codes = {item["code"] for item in report["warnings"]}
            self.assertTrue(
                {
                    "inertia_triangle_inequality_violated",
                    "non_positive_definite_inertia",
                    "missing_mesh_file",
                    "zero_joint_axis",
                    "suspected_degree_limits",
                    "inverted_joint_limits",
                    "invalid_sphere_radius",
                }
                <= err_codes,
                err_codes,
            )
            self.assertTrue(
                {
                    "moving_link_missing_collision",
                    "suspicious_mesh_scale",
                    "missing_or_zero_effort_limit",
                    "missing_or_zero_velocity_limit",
                }
                <= warn_codes,
                warn_codes,
            )

    def test_package_root_resolves_package_uri_and_rejects_doctype(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            pkg = root / "my_pkg" / "meshes"
            pkg.mkdir(parents=True)
            (pkg / "palm.obj").write_text("v 0 0 0\n", encoding="utf-8")
            urdf = root / "pkg.urdf"
            urdf.write_text(
                '<robot name="pkg_test"><link name="base">'
                '<inertial><mass value="1.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>'
                '<collision><geometry><mesh filename="package://my_pkg/meshes/palm.obj"/></geometry></collision>'
                '</link></robot>',
                encoding="utf-8",
            )
            report = auditor.audit_urdf(urdf, package_roots={"my_pkg": root / "my_pkg"})
            self.assertEqual(report["status"], "clean", report)
            self.assertEqual(report["summary"]["mesh_refs_checked"], 1)
            self.assertEqual(report["summary"]["mesh_refs_missing"], 0)

            evil = root / "evil.urdf"
            evil.write_text('<!DOCTYPE foo [<!ENTITY x "y">]><robot name="x"/>', encoding="utf-8")
            with self.assertRaises(auditor.UrdfAuditError):
                auditor.audit_urdf(evil)


if __name__ == "__main__":
    unittest.main()
