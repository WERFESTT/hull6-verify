#!/usr/bin/env python3
"""Offline, zero-dependency verifier for HULL6 Robotics result archives (.zip).

Checks:
  1. SHA-256 integrity of every archive entry listed in CHECKSUMS.sha256.
  2. Independent recomputation of all 19 full-cycle acceptance criteria from
     ASSESSMENT_INPUTS.json (compared against ASSESSMENT_V2.json).
  3. Independent recomputation of the PhysX vs MuJoCo cross-engine contact audit
     from CROSS_PHYSX.jsonl and CROSS_MUJOCO.jsonl (when present).

Uses only the Python 3 standard library. Does not contact any server.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import zipfile
from pathlib import Path

VERIFIERS_DIR = Path(__file__).resolve().parent / "verifiers"
if str(VERIFIERS_DIR) not in sys.path:
    sys.path.insert(0, str(VERIFIERS_DIR))

import cross_engine_evaluator  # noqa: E402
import verify_criteria  # noqa: E402


def verify_checksums(zf: zipfile.ZipFile) -> tuple[bool, int, list[str]]:
    names = set(zf.namelist())
    if "CHECKSUMS.sha256" not in names:
        return False, 0, ["CHECKSUMS.sha256 missing from archive"]
    checked = 0
    errors: list[str] = []
    for raw_line in zf.read("CHECKSUMS.sha256").decode("utf-8").splitlines():
        line = raw_line.strip()
        if not line:
            continue
        parts = line.split(None, 1)
        if len(parts) != 2:
            errors.append(f"malformed checksum line: {line!r}")
            continue
        expected_hash, member = parts[0].lower(), parts[1].lstrip("*")
        if member not in names:
            errors.append(f"missing member listed in CHECKSUMS.sha256: {member}")
            continue
        actual_hash = hashlib.sha256(zf.read(member)).hexdigest().lower()
        if actual_hash != expected_hash:
            errors.append(f"SHA-256 mismatch for {member}: expected {expected_hash}, got {actual_hash}")
        checked += 1
    if checked == 0:
        errors.append("CHECKSUMS.sha256 contains no file entries")
    return len(errors) == 0, checked, errors


def verify_archive(archive_path: Path) -> dict:
    if not archive_path.is_file():
        raise FileNotFoundError(f"Archive not found: {archive_path}")

    with zipfile.ZipFile(archive_path, "r") as zf:
        names = set(zf.namelist())
        checksums_ok, checksums_checked, checksum_errors = verify_checksums(zf)

        criteria_result = None
        criteria_ok = False
        criteria_error = None
        if "ASSESSMENT_INPUTS.json" in names:
            try:
                criteria_result = verify_criteria.verify_archive(archive_path)
                criteria_ok = True
            except Exception as exc:  # noqa: BLE001
                criteria_error = str(exc)
        else:
            criteria_error = "ASSESSMENT_INPUTS.json missing from archive"

        cross_result = None
        cross_ok = True
        cross_error = None
        if "CROSS_ENGINE.json" in names:
            try:
                cross_result = cross_engine_evaluator.verify(zf)
            except Exception as exc:  # noqa: BLE001
                cross_ok = False
                cross_error = str(exc)

    overall_ok = checksums_ok and criteria_ok and cross_ok
    return {
        "archive": str(archive_path.name),
        "verified": overall_ok,
        "checksums": {
            "ok": checksums_ok,
            "files_checked": checksums_checked,
            "errors": checksum_errors,
        },
        "criteria": {
            "ok": criteria_ok,
            "error": criteria_error,
            "run_id": criteria_result.get("run_id") if isinstance(criteria_result, dict) else None,
            "counts": criteria_result.get("counts") if isinstance(criteria_result, dict) else None,
        },
        "cross_engine": {
            "present": cross_result is not None or cross_error is not None,
            "ok": cross_ok,
            "error": cross_error,
            "summary": {
                "steps": cross_result.get("steps"),
                "physics_hz": cross_result.get("physics_hz"),
                "physx_solver": cross_result.get("physx_solver"),
                "held": cross_result.get("held"),
                "peak_tilt_deg": cross_result.get("peak_tilt_deg"),
                "risk": cross_result.get("risk"),
                "reason": cross_result.get("reason"),
                "first_difference": cross_result.get("first_difference"),
            }
            if isinstance(cross_result, dict)
            else None,
        },
    }


def _print_human(report: dict) -> None:
    status = "VERIFIED OK" if report["verified"] else "VERIFICATION FAILED"
    print(f"HULL6 Archive Verification: {status}")
    print(f"  Archive:    {report['archive']}")
    cs = report["checksums"]
    print(f"  Checksums:  {'OK' if cs['ok'] else 'FAILED'} ({cs['files_checked']} files verified)")
    for err in cs["errors"]:
        print(f"    - {err}")
    cr = report["criteria"]
    if cr["ok"] and cr["counts"]:
        c = cr["counts"]
        print(
            f"  19 Criteria: OK (recomputed) | passed={c.get('passed')} "
            f"violated={c.get('violated')} insufficient_data={c.get('insufficient_data')} "
            f"not_applicable={c.get('not_applicable')}"
        )
    else:
        print(f"  19 Criteria: FAILED ({cr['error']})")
    ce = report["cross_engine"]
    if ce["present"]:
        if ce["ok"] and ce["summary"]:
            s = ce["summary"]
            fd = s.get("first_difference") or {}
            print(
                f"  Cross-Engine: OK ({s.get('steps')} steps @ {s.get('physics_hz')} Hz, {s.get('physx_solver')}) | "
                f"held(PhysX,MuJoCo)={s.get('held')} | risk={s.get('risk')} ({s.get('reason')})"
            )
            if fd:
                print(
                    f"    First divergence: step {fd.get('step')} (t={fd.get('time_s')} s), "
                    f"pad={fd.get('pad')}, channel={fd.get('channel')}, diff={fd.get('percent')}%"
                )
        else:
            print(f"  Cross-Engine: FAILED ({ce['error']})")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Path to a HULL6 result archive (.zip)")
    parser.add_argument("--json", action="store_true", dest="as_json", help="Print JSON output")
    args = parser.parse_args()

    try:
        report = verify_archive(args.archive)
    except Exception as exc:  # noqa: BLE001
        if args.as_json:
            print(json.dumps({"verified": False, "error": str(exc)}, ensure_ascii=False))
        else:
            print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if args.as_json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        _print_human(report)
    return 0 if report["verified"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
