#!/usr/bin/env python3
"""Zero-dependency URDF physics, inertia, topology & collision auditor (MIT).

Pure Python 3.10+ standard library — no ROS 2, urdfpy, yourdfpy, or pip packages.
Inspects a robot URDF file in one pass and reports every structural, physical,
inertial, joint-limit, and collision-mesh defect that causes simulation blow-ups
or silent contact failures in Isaac Sim (PhysX), MuJoCo, Gazebo, or PyBullet.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree


SCHEMA_VERSION = "hull6.urdf_physics_audit/v1"
MAX_URDF_BYTES = 16 * 1024 * 1024
MAX_XML_NODES = 65_536
MAX_XML_DEPTH = 64

VALID_JOINT_TYPES = {"fixed", "revolute", "continuous", "prismatic", "floating", "planar"}
MOVING_JOINT_TYPES = {"revolute", "continuous", "prismatic"}


class UrdfAuditError(ValueError):
    """Raised when the input file cannot be read or is not valid XML/URDF."""


class _SafeXmlBuilder(ElementTree.TreeBuilder):
    def __init__(self) -> None:
        super().__init__()
        self.nodes = 0
        self.depth = 0

    def start(self, tag: str, attrs: dict[str, str]):
        self.nodes += 1
        self.depth += 1
        if self.nodes > MAX_XML_NODES or self.depth > MAX_XML_DEPTH:
            raise UrdfAuditError("urdf_xml_structure_limit_exceeded")
        return super().start(tag, attrs)

    def end(self, tag: str):
        self.depth -= 1
        return super().end(tag)

    def doctype(self, name: str, public_id: str | None, system_id: str | None) -> None:
        raise UrdfAuditError("urdf_doctype_forbidden")


def _parse_float(raw: str | None) -> float | None:
    if raw is None or not raw.strip():
        return None
    try:
        val = float(raw.strip())
    except ValueError:
        return math.nan
    return val


def _parse_vec3(raw: str | None) -> tuple[float, float, float] | None:
    if raw is None or not raw.strip():
        return None
    parts = raw.strip().split()
    if len(parts) != 3:
        return (math.nan, math.nan, math.nan)
    vals: list[float] = []
    for p in parts:
        try:
            vals.append(float(p))
        except ValueError:
            vals.append(math.nan)
    return (vals[0], vals[1], vals[2])


def symmetric_3x3_eigenvalues(
    ixx: float, ixy: float, ixz: float, iyy: float, iyz: float, izz: float
) -> tuple[float, float, float]:
    """Compute exact sorted eigenvalues (l1 <= l2 <= l3) of a 3x3 real symmetric matrix.

    Uses the analytic Smith (1961) / trigonometric formula for symmetric 3x3 matrices
    so zero external math libraries (numpy/scipy) are needed.
    """
    p1 = ixy * ixy + ixz * ixz + iyz * iyz
    if p1 == 0.0:
        vals = sorted((ixx, iyy, izz))
        return (vals[0], vals[1], vals[2])
    q = (ixx + iyy + izz) / 3.0
    p2 = (ixx - q) ** 2 + (iyy - q) ** 2 + (izz - q) ** 2 + 2.0 * p1
    p = math.sqrt(p2 / 6.0)
    if p == 0.0:
        return (q, q, q)
    inv_p = 1.0 / p
    b00 = (ixx - q) * inv_p
    b11 = (iyy - q) * inv_p
    b22 = (izz - q) * inv_p
    b01 = ixy * inv_p
    b02 = ixz * inv_p
    b12 = iyz * inv_p
    det_b = (
        b00 * (b11 * b22 - b12 * b12)
        - b01 * (b01 * b22 - b12 * b02)
        + b02 * (b01 * b12 - b11 * b02)
    )
    r = max(-1.0, min(1.0, 0.5 * det_b))
    phi = math.acos(r) / 3.0
    eig3 = q + 2.0 * p * math.cos(phi)
    eig1 = q + 2.0 * p * math.cos(phi + (2.0 * math.pi / 3.0))
    eig2 = 3.0 * q - eig1 - eig3
    vals = sorted((eig1, eig2, eig3))
    return (vals[0], vals[1], vals[2])


def _resolve_mesh_path(
    filename: str,
    urdf_dir: Path,
    package_roots: dict[str, Path],
    fallback_roots: list[Path],
) -> tuple[Path | None, str]:
    """Resolve a URDF mesh filename to a local path when possible.

    Returns (resolved_path_or_none, resolution_kind) where resolution_kind is one of:
    'relative', 'file_uri', 'package_resolved', 'package_unresolved'.
    """
    cleaned = filename.strip()
    if cleaned.startswith("package://"):
        rest = cleaned[len("package://") :]
        pkg, _, rel = rest.partition("/")
        if pkg in package_roots:
            return (package_roots[pkg] / rel, "package_resolved")
        for root in fallback_roots:
            candidate = root / pkg / rel
            if candidate.exists():
                return (candidate, "package_resolved")
            candidate_direct = root / rel
            if candidate_direct.exists():
                return (candidate_direct, "package_resolved")
        return (None, "package_unresolved")
    if cleaned.startswith("file://"):
        return (Path(cleaned[len("file://") :]), "file_uri")
    p = Path(cleaned)
    return (p if p.is_absolute() else (urdf_dir / p), "relative")


@dataclass(frozen=True)
class _JointRecord:
    name: str
    kind: str
    parent: str
    child: str
    mimic_joint: str | None


def audit_urdf(
    urdf_path: Path,
    *,
    package_roots: dict[str, Path] | None = None,
    fallback_roots: list[Path] | None = None,
) -> dict:
    """Audit a URDF file for physics, inertia, topology, joint & collision defects."""
    if not urdf_path.is_file():
        raise UrdfAuditError(f"urdf_file_not_found: {urdf_path}")
    raw = urdf_path.read_bytes()
    if len(raw) > MAX_URDF_BYTES:
        raise UrdfAuditError("urdf_file_too_large")
    urdf_sha256 = hashlib.sha256(raw).hexdigest()

    try:
        root = ElementTree.fromstring(
            raw, parser=ElementTree.XMLParser(target=_SafeXmlBuilder())
        )
    except ElementTree.ParseError as exc:
        raise UrdfAuditError(f"urdf_xml_invalid: {exc}") from exc

    if root.tag != "robot":
        raise UrdfAuditError(f"urdf_robot_root_required (got <{root.tag}>)")

    robot_name = (root.get("name") or "").strip() or "(unnamed)"
    urdf_dir = urdf_path.resolve().parent
    pkg_map = {k: Path(v) for k, v in (package_roots or {}).items()}
    fb_roots = [Path(p) for p in (fallback_roots or [])]

    errors: list[dict[str, object]] = []
    warnings: list[dict[str, object]] = []

    def add_err(code: str, target: str, detail: str) -> None:
        errors.append({"code": code, "target": target, "detail": detail})

    def add_warn(code: str, target: str, detail: str) -> None:
        warnings.append({"code": code, "target": target, "detail": detail})

    # ------------------------------------------------------------------
    # 1. Collect links & joints first so we know which links are moving
    # ------------------------------------------------------------------
    link_nodes = root.findall("link")
    joint_nodes = root.findall("joint")

    link_names: list[str] = []
    seen_links: set[str] = set()
    link_map: dict[str, ElementTree.Element] = {}
    for idx, lnode in enumerate(link_nodes):
        lname = (lnode.get("name") or "").strip()
        if not lname:
            add_err("link_name_missing", f"link[{idx}]", "link element is missing a name attribute")
            continue
        if any(ch.isspace() for ch in lname):
            add_err("link_name_whitespace", lname, "link name contains whitespace")
        if lname in seen_links:
            add_err("duplicate_link_name", lname, f"duplicate <link name='{lname}'>")
            continue
        seen_links.add(lname)
        link_names.append(lname)
        link_map[lname] = lnode

    joints: list[_JointRecord] = []
    seen_joints: set[str] = set()
    joints_by_name: dict[str, _JointRecord] = {}
    child_to_parent: dict[str, str] = {}
    child_joint_kind: dict[str, str] = {}

    for idx, jnode in enumerate(joint_nodes):
        jname = (jnode.get("name") or "").strip()
        jtype = (jnode.get("type") or "").strip()
        if not jname:
            add_err("joint_name_missing", f"joint[{idx}]", "joint element is missing a name attribute")
            jname = f"joint[{idx}]"
        elif jname in seen_joints:
            add_err("duplicate_joint_name", jname, f"duplicate <joint name='{jname}'>")
        seen_joints.add(jname)

        if jtype not in VALID_JOINT_TYPES:
            add_err("unsupported_joint_type", jname, f"unsupported joint type '{jtype}'")

        pnode = jnode.find("parent")
        cnode = jnode.find("child")
        parent_link = (pnode.get("link") or "").strip() if pnode is not None else ""
        child_link = (cnode.get("link") or "").strip() if cnode is not None else ""
        if not parent_link or parent_link not in seen_links:
            add_err("invalid_parent_link", jname, f"parent link '{parent_link}' does not exist")
        if not child_link or child_link not in seen_links:
            add_err("invalid_child_link", jname, f"child link '{child_link}' does not exist")
        if parent_link and child_link and parent_link == child_link:
            add_err("self_loop_joint", jname, f"joint connects link '{parent_link}' to itself")
        if child_link and child_link in child_to_parent:
            add_err(
                "multiple_parent_joints",
                child_link,
                f"link '{child_link}' has multiple parent joints (tree topology violated)",
            )
        elif child_link and parent_link:
            child_to_parent[child_link] = parent_link
            child_joint_kind[child_link] = jtype

        # Axis check on moving joints
        if jtype in MOVING_JOINT_TYPES:
            axis_node = jnode.find("axis")
            if axis_node is not None:
                axis_vec = _parse_vec3(axis_node.get("xyz"))
                if axis_vec is None or any(not math.isfinite(c) for c in axis_vec):
                    add_err("invalid_joint_axis", jname, "joint <axis xyz> has non-numeric or non-finite values")
                else:
                    norm = math.sqrt(axis_vec[0] ** 2 + axis_vec[1] ** 2 + axis_vec[2] ** 2)
                    if norm < 1e-6:
                        add_err("zero_joint_axis", jname, "moving joint has zero-length <axis xyz='0 0 0'>")

            # Limits check
            lim = jnode.find("limit")
            if jtype in ("revolute", "prismatic") and lim is None:
                add_err("missing_joint_limits", jname, f"{jtype} joint is missing required <limit> element")
            elif lim is not None:
                lower = _parse_float(lim.get("lower"))
                upper = _parse_float(lim.get("upper"))
                effort = _parse_float(lim.get("effort"))
                velocity = _parse_float(lim.get("velocity"))
                for fld, val in (("lower", lower), ("upper", upper), ("effort", effort), ("velocity", velocity)):
                    if val is not None and not math.isfinite(val):
                        add_err("non_finite_joint_limit", jname, f"<limit {fld}> is not finite")
                if jtype in ("revolute", "prismatic"):
                    if lower is None or upper is None:
                        add_err("incomplete_position_limits", jname, f"{jtype} joint <limit> must declare lower and upper")
                    elif math.isfinite(lower) and math.isfinite(upper):
                        if lower > upper:
                            add_err("inverted_joint_limits", jname, f"lower ({lower}) > upper ({upper})")
                        if jtype == "revolute" and (abs(lower) > 2.0 * math.pi + 0.5 or abs(upper) > 2.0 * math.pi + 0.5):
                            add_err(
                                "suspected_degree_limits",
                                jname,
                                f"revolute limits [{lower}, {upper}] exceed ±2*pi rad (degrees instead of radians?)",
                            )
                if effort is None or (math.isfinite(effort) and effort <= 0.0):
                    add_warn("missing_or_zero_effort_limit", jname, f"moving joint effort limit is {effort} (must be > 0 for actuators)")
                if velocity is None or (math.isfinite(velocity) and velocity <= 0.0):
                    add_warn("missing_or_zero_velocity_limit", jname, f"moving joint velocity limit is {velocity} (must be > 0)")

        mimic_node = jnode.find("mimic")
        mimic_target = (mimic_node.get("joint") or "").strip() if mimic_node is not None else None
        rec = _JointRecord(jname, jtype, parent_link, child_link, mimic_target)
        joints.append(rec)
        if jname not in joints_by_name:
            joints_by_name[jname] = rec

    # Kinematic tree connectivity & cycles
    roots = [ln for ln in link_names if ln not in child_to_parent]
    if not roots and link_names:
        add_err("kinematic_cycle_no_root", robot_name, "no root link found (all links have parents — closed cycle)")
    elif len(roots) > 1:
        add_warn("multiple_root_links", robot_name, f"found {len(roots)} disconnected root links: {', '.join(roots[:6])}")

    for ln in link_names:
        visited: set[str] = set()
        cur = ln
        while cur in child_to_parent:
            if cur in visited:
                add_err("kinematic_cycle", cur, f"kinematic loop detected involving link '{cur}'")
                break
            visited.add(cur)
            cur = child_to_parent[cur]

    # Mimic joint checks
    for j in joints:
        if j.mimic_joint is None:
            continue
        leader = joints_by_name.get(j.mimic_joint)
        if leader is None:
            add_err("invalid_mimic_target", j.name, f"mimic target joint '{j.mimic_joint}' does not exist")
        elif leader.kind == "fixed":
            add_err("mimic_fixed_joint", j.name, f"mimic target '{leader.name}' is a fixed joint")
        elif (j.kind == "prismatic") != (leader.kind == "prismatic"):
            add_err("mimic_unit_mismatch", j.name, f"mimic unit mismatch: {j.kind} mimics {leader.kind} ('{leader.name}')")
        else:
            seen_m: set[str] = {j.name}
            cur_m = leader
            while cur_m is not None and cur_m.mimic_joint is not None:
                if cur_m.name in seen_m:
                    add_err("mimic_cycle", j.name, f"mimic cycle involving '{j.name}'")
                    break
                seen_m.add(cur_m.name)
                cur_m = joints_by_name.get(cur_m.mimic_joint)

    # Determine which links are dynamically active (driven by a moving joint or root with mass)
    moving_links = {j.child for j in joints if j.kind in MOVING_JOINT_TYPES and j.child in seen_links}

    # ------------------------------------------------------------------
    # 2. Physics checks per link: mass, 3x3 inertia tensor, collision & meshes
    # ------------------------------------------------------------------
    links_with_inertial = 0
    links_with_collision = 0
    links_with_visual = 0
    mesh_refs_checked = 0
    mesh_refs_missing = 0
    mesh_refs_unresolved_pkg = 0

    for lname in link_names:
        lnode = link_map[lname]
        is_moving = lname in moving_links
        visuals = lnode.findall("visual")
        collisions = lnode.findall("collision")
        if visuals:
            links_with_visual += 1
        if collisions:
            links_with_collision += 1
        if is_moving and visuals and not collisions:
            add_warn(
                "moving_link_missing_collision",
                lname,
                "moving link has <visual> geometry but no <collision> geometry (will pass through objects)",
            )

        # Inertial audit
        inertial = lnode.find("inertial")
        if inertial is None:
            if is_moving:
                add_err("moving_link_missing_inertial", lname, "moving link has no <inertial> block (undefined mass/inertia)")
        else:
            links_with_inertial += 1
            mass_node = inertial.find("mass")
            mass = _parse_float(mass_node.get("value")) if mass_node is not None else None
            if mass is None or not math.isfinite(mass):
                add_err("invalid_link_mass", lname, "link <mass value> is missing or non-finite")
            elif mass <= 0.0:
                if is_moving:
                    add_err("non_positive_moving_mass", lname, f"moving link mass is {mass} kg (must be > 0)")
                else:
                    add_warn("non_positive_fixed_mass", lname, f"fixed/base link mass is {mass} kg")
            elif is_moving and mass < 1e-5:
                add_warn("tiny_moving_mass", lname, f"moving link mass is {mass:.2e} kg (< 1e-5 kg can destabilize 500+ Hz solvers)")

            inertia_node = inertial.find("inertia")
            if inertia_node is None:
                if is_moving:
                    add_err("missing_inertia_tensor", lname, "moving link <inertial> has no <inertia> element")
            else:
                comps = {k: _parse_float(inertia_node.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
                if any(v is None or not math.isfinite(v) for v in comps.values()):
                    add_err("invalid_inertia_component", lname, f"inertia tensor has missing or non-finite component: {comps}")
                else:
                    ixx, ixy, ixz = float(comps["ixx"]), float(comps["ixy"]), float(comps["ixz"])
                    iyy, iyz, izz = float(comps["iyy"]), float(comps["iyz"]), float(comps["izz"])
                    if ixx <= 0.0 or iyy <= 0.0 or izz <= 0.0:
                        if is_moving:
                            add_err("non_positive_diagonal_inertia", lname, f"diagonal inertia must be > 0 (ixx={ixx}, iyy={iyy}, izz={izz})")
                        else:
                            add_warn("non_positive_fixed_inertia", lname, f"fixed link diagonal inertia <= 0 (ixx={ixx}, iyy={iyy}, izz={izz})")
                    else:
                        l1, l2, l3 = symmetric_3x3_eigenvalues(ixx, ixy, ixz, iyy, iyz, izz)
                        if l1 <= 0.0:
                            add_err(
                                "non_positive_definite_inertia",
                                lname,
                                f"inertia tensor is not positive definite (min principal moment={l1:.4e} <= 0 — causes solver blow-up)",
                            )
                        else:
                            # Rigid-body triangle inequality: l1 + l2 >= l3
                            tol = max(1e-12, 1e-5 * l3)
                            if l1 + l2 + tol < l3:
                                add_err(
                                    "inertia_triangle_inequality_violated",
                                    lname,
                                    f"principal moments ({l1:.3e}, {l2:.3e}, {l3:.3e}) violate rigid-body triangle inequality (l1+l2 < l3)",
                                )
                            if is_moving and l1 < 1e-9:
                                add_warn(
                                    "tiny_principal_inertia",
                                    lname,
                                    f"smallest principal inertia is {l1:.2e} kg*m^2 (< 1e-9 can cause numerical instability)",
                                )
                            if l3 / l1 > 1e4:
                                add_warn(
                                    "ill_conditioned_inertia_ratio",
                                    lname,
                                    f"principal inertia anisotropy ratio l3/l1 = {l3 / l1:.1f} (> 10,000)",
                                )

        # Geometry & mesh path checks across both <visual> and <collision>
        for tag_name, geom_parents in (("visual", visuals), ("collision", collisions)):
            for gidx, parent_el in enumerate(geom_parents):
                geom = parent_el.find("geometry")
                if geom is None:
                    add_warn("empty_geometry_element", f"{lname}:{tag_name}[{gidx}]", f"<{tag_name}> has no <geometry> child")
                    continue
                mesh_el = geom.find("mesh")
                if mesh_el is not None:
                    fname = (mesh_el.get("filename") or "").strip()
                    if not fname:
                        add_err("empty_mesh_filename", f"{lname}:{tag_name}[{gidx}]", "<mesh> is missing filename attribute")
                    else:
                        mesh_refs_checked += 1
                        resolved, res_kind = _resolve_mesh_path(fname, urdf_dir, pkg_map, fb_roots)
                        if res_kind == "package_unresolved":
                            mesh_refs_unresolved_pkg += 1
                            add_warn(
                                "unresolved_package_mesh_uri",
                                f"{lname}:{tag_name}[{gidx}]",
                                f"cannot verify '{fname}' without --package-root",
                            )
                        elif resolved is not None and not resolved.is_file():
                            mesh_refs_missing += 1
                            add_err(
                                "missing_mesh_file",
                                f"{lname}:{tag_name}[{gidx}]",
                                f"mesh file does not exist: {fname} (resolved: {resolved})",
                            )
                    scale_raw = mesh_el.get("scale")
                    if scale_raw is not None:
                        svec = _parse_vec3(scale_raw)
                        if svec is None or any(not math.isfinite(s) or s <= 0.0 for s in svec):
                            add_err("invalid_mesh_scale", f"{lname}:{tag_name}[{gidx}]", f"invalid mesh scale '{scale_raw}' (must be 3 positive numbers)")
                        elif any(s >= 100.0 or s <= 0.002 for s in svec):
                            add_warn(
                                "suspicious_mesh_scale",
                                f"{lname}:{tag_name}[{gidx}]",
                                f"mesh scale {svec} suggests unit conversion (mm vs m) — double-check CAD units",
                            )
                box_el = geom.find("box")
                if box_el is not None:
                    bvec = _parse_vec3(box_el.get("size"))
                    if bvec is None or any(not math.isfinite(v) or v <= 0.0 for v in bvec):
                        add_err("invalid_box_size", f"{lname}:{tag_name}[{gidx}]", f"invalid <box size='{box_el.get('size')}'>")
                cyl_el = geom.find("cylinder")
                if cyl_el is not None:
                    rad = _parse_float(cyl_el.get("radius"))
                    length = _parse_float(cyl_el.get("length"))
                    if rad is None or length is None or not math.isfinite(rad) or not math.isfinite(length) or rad <= 0.0 or length <= 0.0:
                        add_err("invalid_cylinder_dimensions", f"{lname}:{tag_name}[{gidx}]", f"invalid <cylinder radius='{rad}' length='{length}'>")
                sph_el = geom.find("sphere")
                if sph_el is not None:
                    rad = _parse_float(sph_el.get("radius"))
                    if rad is None or not math.isfinite(rad) or rad <= 0.0:
                        add_err("invalid_sphere_radius", f"{lname}:{tag_name}[{gidx}]", f"invalid <sphere radius='{rad}'>")

    status = "errors_found" if errors else ("warnings" if warnings else "clean")
    return {
        "schema_version": SCHEMA_VERSION,
        "status": status,
        "robot_name": robot_name,
        "urdf": str(urdf_path),
        "urdf_sha256": urdf_sha256,
        "summary": {
            "links": len(link_names),
            "moving_links": len(moving_links),
            "joints": len(joints),
            "moving_joints": sum(1 for j in joints if j.kind in MOVING_JOINT_TYPES),
            "root_links": roots,
            "links_with_inertial": links_with_inertial,
            "links_with_visual": links_with_visual,
            "links_with_collision": links_with_collision,
            "mesh_refs_checked": mesh_refs_checked,
            "mesh_refs_missing": mesh_refs_missing,
            "mesh_refs_unresolved_package": mesh_refs_unresolved_pkg,
            "error_count": len(errors),
            "warning_count": len(warnings),
        },
        "errors": errors,
        "warnings": warnings,
    }


def _parse_package_roots(items: list[str] | None) -> tuple[dict[str, Path], list[Path]]:
    named: dict[str, Path] = {}
    fallback: list[Path] = []
    for item in items or []:
        if "=" in item:
            pkg, _, path_str = item.partition("=")
            named[pkg.strip()] = Path(path_str.strip())
        else:
            fallback.append(Path(item.strip()))
    return named, fallback


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Zero-dependency URDF physics, inertia tensor, topology & collision auditor (MIT)."
    )
    parser.add_argument("urdf", type=Path, help="Path to robot.urdf file to audit.")
    parser.add_argument(
        "--package-root",
        action="append",
        default=[],
        help="Optional root directory for package:// URIs (either DIR or pkg_name=DIR; repeatable).",
    )
    parser.add_argument("--json", action="store_true", dest="as_json", help="Print structured JSON report.")
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Exit with code 1 on warnings as well as errors.",
    )
    args = parser.parse_args(argv)

    try:
        named_roots, fallback_roots = _parse_package_roots(args.package_root)
        report = audit_urdf(args.urdf, package_roots=named_roots, fallback_roots=fallback_roots)
    except (UrdfAuditError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if args.as_json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        s = report["summary"]
        print(f"HULL6 URDF Physics Audit [{report['status'].upper()}]: {report['robot_name']} ({report['urdf']})")
        print(
            f"  Topology:  {s['links']} links ({s['moving_links']} moving), "
            f"{s['joints']} joints ({s['moving_joints']} moving), roots={', '.join(s['root_links']) or 'none'}"
        )
        print(
            f"  Geometry:  inertial={s['links_with_inertial']}/{s['links']}, "
            f"visual={s['links_with_visual']}, collision={s['links_with_collision']}, "
            f"meshes={s['mesh_refs_checked']} (missing={s['mesh_refs_missing']}, unresolved_pkg={s['mesh_refs_unresolved_package']})"
        )
        for item in report["errors"]:
            print(f"  [ERROR]   {item['code']} ({item['target']}): {item['detail']}")
        for item in report["warnings"]:
            print(f"  [WARNING] {item['code']} ({item['target']}): {item['detail']}")
        print("  ---")
        print("  Static URDF physics audit complete. For 500 Hz cross-engine contact verification,")
        print("  failure-boundary search, and air-gapped CI release gates (--network=none): https://hull6.com")

    if report["errors"]:
        return 1
    if args.strict and report["warnings"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
