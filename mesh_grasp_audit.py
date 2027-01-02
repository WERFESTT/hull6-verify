#!/usr/bin/env python3
"""Zero-dependency 3D mesh (.stl / .obj) pre-simulation grasp auditor (MIT).

Pure Python 3.10+ standard library — no trimesh, numpy, scipy, or pip packages.
Inspects a 3D part mesh before loading it into Isaac Sim (PhysX), MuJoCo, Gazebo,
or PyBullet and flags defects that break grasp physics: millimeter-vs-meter scale
mistakes, open holes, non-manifold edges, inverted normals, degenerate triangles,
off-center origins, and concave cavities that a single convex hull would seal shut.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import sys


SCHEMA_VERSION = "hull6.mesh_grasp_audit/v1"
MAX_MESH_BYTES = 64 * 1024 * 1024
MAX_TRIANGLES = 500_000


class MeshAuditError(ValueError):
    """Raised when the input 3D mesh file cannot be parsed or exceeds limits."""


def _cross(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a: tuple[float, float, float], b: tuple[float, float, float]) -> tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _norm(v: tuple[float, float, float]) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _is_binary_stl(raw: bytes) -> bool:
    if len(raw) < 84:
        return False
    tri_count = struct.unpack_from("<I", raw, 80)[0]
    expected_size = 84 + tri_count * 50
    if expected_size == len(raw):
        return True
    # Fall back to ASCII check if size doesn't match exact binary header
    return not raw[:256].lstrip().startswith(b"solid")


def _parse_stl(raw: bytes) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]], str]:
    verts: list[tuple[float, float, float]] = []
    vert_index: dict[tuple[int, int, int], int] = {}
    faces: list[tuple[int, int, int]] = []

    def intern_vertex(x: float, y: float, z: float) -> int:
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            idx = len(verts)
            verts.append((x, y, z))
            return idx
        # Quantize at 1e-7 m (0.1 micron) so shared STL triangle vertices weld cleanly
        key = (round(x * 1e7), round(y * 1e7), round(z * 1e7))
        existing = vert_index.get(key)
        if existing is not None:
            return existing
        idx = len(verts)
        verts.append((x, y, z))
        vert_index[key] = idx
        return idx

    if _is_binary_stl(raw):
        tri_count = struct.unpack_from("<I", raw, 80)[0]
        if tri_count == 0:
            raise MeshAuditError("stl_has_zero_triangles")
        if tri_count > MAX_TRIANGLES:
            raise MeshAuditError(f"mesh_triangle_limit_exceeded ({tri_count} > {MAX_TRIANGLES})")
        if 84 + tri_count * 50 > len(raw):
            raise MeshAuditError("stl_binary_truncated")
        offset = 84
        for _ in range(tri_count):
            # 12 floats: normal(3), v1(3), v2(3), v3(3) + uint16 attr
            _, _, _, x1, y1, z1, x2, y2, z2, x3, y3, z3 = struct.unpack_from("<12f", raw, offset)
            offset += 50
            faces.append((intern_vertex(x1, y1, z1), intern_vertex(x2, y2, z2), intern_vertex(x3, y3, z3)))
        return verts, faces, "stl_binary"

    # ASCII STL
    text = raw.decode("utf-8", errors="replace")
    current_tri: list[int] = []
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("vertex "):
            parts = stripped.split()
            if len(parts) != 4:
                raise MeshAuditError("stl_ascii_vertex_malformed")
            try:
                x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
            except ValueError as exc:
                raise MeshAuditError("stl_ascii_vertex_non_numeric") from exc
            current_tri.append(intern_vertex(x, y, z))
            if len(current_tri) == 3:
                faces.append((current_tri[0], current_tri[1], current_tri[2]))
                current_tri.clear()
                if len(faces) > MAX_TRIANGLES:
                    raise MeshAuditError(f"mesh_triangle_limit_exceeded (>{MAX_TRIANGLES})")
    if not faces:
        raise MeshAuditError("stl_ascii_no_triangles")
    return verts, faces, "stl_ascii"


def _parse_obj(raw: bytes) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]], str]:
    verts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, int, int]] = []
    text = raw.decode("utf-8", errors="replace")
    for line in text.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        if stripped.startswith("v "):
            parts = stripped.split()
            if len(parts) < 4:
                raise MeshAuditError("obj_vertex_malformed")
            try:
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            except ValueError as exc:
                raise MeshAuditError("obj_vertex_non_numeric") from exc
        elif stripped.startswith("f "):
            tokens = stripped.split()[1:]
            if len(tokens) < 3:
                continue
            indices: list[int] = []
            for tok in tokens:
                v_str = tok.split("/", 1)[0]
                try:
                    raw_idx = int(v_str)
                except ValueError as exc:
                    raise MeshAuditError(f"obj_face_index_invalid: {tok}") from exc
                idx = raw_idx - 1 if raw_idx > 0 else len(verts) + raw_idx
                if idx < 0 or idx >= len(verts):
                    raise MeshAuditError(f"obj_face_index_out_of_range: {raw_idx}")
                indices.append(idx)
            # Fan triangulation for polygons (quads, n-gons)
            for k in range(1, len(indices) - 1):
                faces.append((indices[0], indices[k], indices[k + 1]))
                if len(faces) > MAX_TRIANGLES:
                    raise MeshAuditError(f"mesh_triangle_limit_exceeded (>{MAX_TRIANGLES})")
    if not verts or not faces:
        raise MeshAuditError("obj_empty_geometry")
    return verts, faces, "obj"


def audit_mesh(mesh_path: Path) -> dict:
    """Audit a .stl or .obj 3D mesh for grasp-simulation readiness."""
    if not mesh_path.is_file():
        raise MeshAuditError(f"mesh_file_not_found: {mesh_path}")
    raw = mesh_path.read_bytes()
    if len(raw) > MAX_MESH_BYTES:
        raise MeshAuditError(f"mesh_file_too_large ({len(raw)} > {MAX_MESH_BYTES})")
    mesh_sha256 = hashlib.sha256(raw).hexdigest()

    suffix = mesh_path.suffix.lower()
    if suffix == ".stl":
        verts, faces, fmt = _parse_stl(raw)
    elif suffix == ".obj":
        verts, faces, fmt = _parse_obj(raw)
    else:
        raise MeshAuditError(f"unsupported_mesh_format: {suffix or '(none)'} (supported: .stl, .obj)")

    errors: list[dict[str, object]] = []
    warnings: list[dict[str, object]] = []

    def add_err(code: str, detail: str) -> None:
        errors.append({"code": code, "detail": detail})

    def add_warn(code: str, detail: str) -> None:
        warnings.append({"code": code, "detail": detail})

    # 1. Finite coordinates & bounding box
    non_finite_verts = sum(1 for v in verts if not all(math.isfinite(c) for c in v))
    if non_finite_verts > 0:
        add_err("non_finite_vertices", f"{non_finite_verts} vertex/vertices contain NaN or Inf")
        raise MeshAuditError(f"non_finite_vertices: {non_finite_verts}")

    xs = [v[0] for v in verts]
    ys = [v[1] for v in verts]
    zs = [v[2] for v in verts]
    min_pt = (min(xs), min(ys), min(zs))
    max_pt = (max(xs), max(ys), max(zs))
    dims = (max_pt[0] - min_pt[0], max_pt[1] - min_pt[1], max_pt[2] - min_pt[2])
    bbox_center = (
        0.5 * (min_pt[0] + max_pt[0]),
        0.5 * (min_pt[1] + max_pt[1]),
        0.5 * (min_pt[2] + max_pt[2]),
    )
    max_dim = max(dims)
    min_dim = min(dims)
    bbox_vol = dims[0] * dims[1] * dims[2]

    if max_dim <= 1e-9:
        add_err("zero_size_mesh", "all mesh vertices collapse to a single point")
    elif min_dim < 1e-5:
        add_warn("flat_or_zero_thickness_mesh", f"minimum bounding dimension is {min_dim:.2e} m (sheet/zero thickness)")

    if max_dim > 2.0:
        add_warn(
            "suspected_millimeter_units",
            f"max dimension is {max_dim:.3f} m (> 2.0 m — exported in millimeters instead of meters?)",
        )
    elif max_dim < 0.002 and max_dim > 1e-9:
        add_warn(
            "suspiciously_tiny_mesh",
            f"max dimension is {max_dim * 1000.0:.3f} mm (< 2 mm — verify units)",
        )

    # 2. Signed volume, center of mass, surface area, degenerate triangles & edge topology
    signed_vol_6 = 0.0
    com_accum = [0.0, 0.0, 0.0]
    surface_area = 0.0
    degenerate_tris = 0

    # Map undirected edge (min_i, max_i) -> list of (tri_idx, directed_is_forward, opposite_vertex_idx)
    edge_incidents: dict[tuple[int, int], list[tuple[int, bool, int]]] = {}
    tri_normals: list[tuple[float, float, float] | None] = []

    for tidx, (i0, i1, i2) in enumerate(faces):
        v0, v1, v2 = verts[i0], verts[i1], verts[i2]
        e1 = _sub(v1, v0)
        e2 = _sub(v2, v0)
        cr = _cross(e1, e2)
        cr_len = _norm(cr)
        area = 0.5 * cr_len
        if area < 1e-12 or i0 == i1 or i1 == i2 or i0 == i2:
            degenerate_tris += 1
            tri_normals.append(None)
            continue
        surface_area += area
        tri_normals.append((cr[0] / cr_len, cr[1] / cr_len, cr[2] / cr_len))

        # Signed tetrahedron volume * 6 relative to origin
        v6 = _dot(v0, _cross(v1, v2))
        signed_vol_6 += v6
        com_accum[0] += v6 * (v0[0] + v1[0] + v2[0])
        com_accum[1] += v6 * (v0[1] + v1[1] + v2[1])
        com_accum[2] += v6 * (v0[2] + v1[2] + v2[2])

        for a, b, opp in ((i0, i1, i2), (i1, i2, i0), (i2, i0, i1)):
            if a < b:
                edge_incidents.setdefault((a, b), []).append((tidx, True, opp))
            else:
                edge_incidents.setdefault((b, a), []).append((tidx, False, opp))

    signed_volume = signed_vol_6 / 6.0
    abs_volume = abs(signed_volume)
    com: tuple[float, float, float] | None = None
    if abs(signed_vol_6) > 1e-18:
        inv = 1.0 / (4.0 * signed_vol_6)
        com = (com_accum[0] * inv, com_accum[1] * inv, com_accum[2] * inv)

    boundary_edges = 0
    non_manifold_edges = 0
    inconsistent_winding_edges = 0
    concave_edges = 0
    max_concave_angle_deg = 0.0
    total_manifold_edges = 0

    # Flip test sign if entire mesh has negative signed volume (inverted winding)
    winding_sign = -1.0 if signed_volume < 0.0 else 1.0

    for (ea, eb), inc in edge_incidents.items():
        deg = len(inc)
        if deg == 1:
            boundary_edges += 1
        elif deg > 2:
            non_manifold_edges += 1
        else:
            total_manifold_edges += 1
            (t1, fwd1, _opp1), (t2, fwd2, opp2) = inc
            if fwd1 == fwd2:
                inconsistent_winding_edges += 1
                continue
            n1 = tri_normals[t1]
            n2 = tri_normals[t2]
            if n1 is None or n2 is None:
                continue
            # Check if vertex opp2 of tri2 lies on the outward side of tri1's plane -> reflex/concave edge!
            va = verts[ea]
            vd = verts[opp2]
            signed_dist = winding_sign * _dot(_sub(vd, va), n1)
            cos_ang = max(-1.0, min(1.0, _dot(n1, n2)))
            angle_deg = math.degrees(math.acos(cos_ang))
            # Scale tolerance to mesh size so tiny floating-point noise on flat quads isn't flagged
            dist_tol = max(1e-7, 1e-5 * max_dim)
            if signed_dist > dist_tol and angle_deg > 10.0:
                concave_edges += 1
                if angle_deg > max_concave_angle_deg:
                    max_concave_angle_deg = angle_deg

    is_watertight = (boundary_edges == 0 and non_manifold_edges == 0 and len(faces) - degenerate_tris >= 4)

    if degenerate_tris > 0:
        add_warn("degenerate_triangles", f"{degenerate_tris} zero-area or repeated-vertex triangle(s)")
    if boundary_edges > 0:
        add_err(
            "open_mesh_not_watertight",
            f"{boundary_edges} open boundary edge(s) — mesh has holes (volume/inertia and collision normals unreliable)",
        )
    if non_manifold_edges > 0:
        add_err(
            "non_manifold_edges",
            f"{non_manifold_edges} non-manifold edge(s) shared by 3+ triangles (can break convex decomposition)",
        )
    if inconsistent_winding_edges > 0:
        add_err(
            "inconsistent_face_winding",
            f"{inconsistent_winding_edges} edge(s) have adjacent triangles with flipped normal orientation",
        )
    if is_watertight and inconsistent_winding_edges == 0 and signed_volume < 0.0:
        add_err(
            "inverted_normals",
            f"closed mesh has negative signed volume ({signed_volume:.4e} m^3) — face normals point inward",
        )

    # Concavity & single-convex-hull warning
    is_concave = concave_edges > 0 and max_concave_angle_deg >= 15.0
    if is_concave:
        add_warn(
            "concave_mesh_requires_decomposition",
            f"detected {concave_edges} concave edge(s) (max reflex angle {max_concave_angle_deg:.1f} deg) — "
            f"a single convex hull collider will seal handles/cavities and create phantom contacts; use CoACD/V-HACD",
        )

    # Origin offset warning (part far from local origin complicates grasp placement)
    origin_offset = _norm(bbox_center)
    if max_dim > 1e-6 and origin_offset > 5.0 * max_dim:
        add_warn(
            "origin_far_from_geometry",
            f"mesh center is {origin_offset:.3f} m from local origin ({origin_offset / max_dim:.1f}x part size)",
        )

    if len(faces) > 50_000:
        add_warn(
            "high_triangle_count",
            f"{len(faces)} triangles (> 50,000 may slow contact solvers unless simplified or decomposed)",
        )

    bbox_fill_ratio = (abs_volume / bbox_vol) if (is_watertight and bbox_vol > 1e-18) else None
    status = "errors_found" if errors else ("warnings" if warnings else "clean")

    return {
        "schema_version": SCHEMA_VERSION,
        "status": status,
        "mesh": str(mesh_path),
        "format": fmt,
        "file_bytes": len(raw),
        "sha256": mesh_sha256,
        "geometry": {
            "vertices": len(verts),
            "triangles": len(faces),
            "degenerate_triangles": degenerate_tris,
            "dimensions_m": {
                "x": round(dims[0], 6),
                "y": round(dims[1], 6),
                "z": round(dims[2], 6),
            },
            "max_dimension_m": round(max_dim, 6),
            "surface_area_m2": round(surface_area, 8),
            "signed_volume_m3": round(signed_volume, 10) if is_watertight else None,
            "bbox_fill_ratio": round(bbox_fill_ratio, 4) if bbox_fill_ratio is not None else None,
            "bbox_center_m": [round(c, 6) for c in bbox_center],
            "center_of_mass_m": [round(c, 6) for c in com] if (is_watertight and com is not None) else None,
        },
        "topology": {
            "watertight": is_watertight,
            "boundary_edges": boundary_edges,
            "non_manifold_edges": non_manifold_edges,
            "inconsistent_winding_edges": inconsistent_winding_edges,
            "inverted_normals": bool(is_watertight and inconsistent_winding_edges == 0 and signed_volume < 0.0),
        },
        "concavity": {
            "is_concave": is_concave,
            "concave_edges": concave_edges,
            "manifold_edges": total_manifold_edges,
            "max_concave_angle_deg": round(max_concave_angle_deg, 2),
        },
        "errors": errors,
        "warnings": warnings,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Zero-dependency 3D mesh (.stl / .obj) pre-simulation grasp auditor (MIT)."
    )
    parser.add_argument("mesh", type=Path, help="Path to .stl or .obj 3D part file.")
    parser.add_argument("--json", action="store_true", dest="as_json", help="Print structured JSON report.")
    parser.add_argument("--strict", action="store_true", help="Exit with code 1 on warnings as well as errors.")
    args = parser.parse_args(argv)

    try:
        report = audit_mesh(args.mesh)
    except (MeshAuditError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if args.as_json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        g = report["geometry"]
        t = report["topology"]
        c = report["concavity"]
        d = g["dimensions_m"]
        print(f"HULL6 3D Mesh Grasp Audit [{report['status'].upper()}]: {report['mesh']} ({report['format']})")
        print(
            f"  Mesh:      {g['vertices']} verts, {g['triangles']} tris (degenerate={g['degenerate_triangles']}), "
            f"dims={d['x']} x {d['y']} x {d['z']} m"
        )
        vol_txt = f"{g['signed_volume_m3']:.6e} m^3" if g["signed_volume_m3"] is not None else "n/a (open)"
        print(
            f"  Topology:  watertight={t['watertight']}, holes={t['boundary_edges']}, "
            f"non_manifold={t['non_manifold_edges']}, inverted={t['inverted_normals']}, vol={vol_txt}"
        )
        print(
            f"  Concavity: concave={c['is_concave']} ({c['concave_edges']} reflex edges, "
            f"max_angle={c['max_concave_angle_deg']} deg)"
        )
        for item in report["errors"]:
            print(f"  [ERROR]   {item['code']}: {item['detail']}")
        for item in report["warnings"]:
            print(f"  [WARNING] {item['code']}: {item['detail']}")
        print("  ---")
        print("  Static 3D mesh audit complete. For CoACD concave decomposition, 500 Hz cross-engine")
        print("  grasp verification, and air-gapped CI release gates (--network=none): https://hull6.com")

    if report["errors"]:
        return 1
    if args.strict and report["warnings"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
