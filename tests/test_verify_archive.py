"""Contract tests for HULL6 offline archive verification."""

from __future__ import annotations

import json
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "verify_archive.py"
RELEASE_DIR = ROOT / "release_assets"


def test_tampered_archive_fails_closed(tmp_path: Path) -> None:
    """Modifying a single byte of a checksummed file must cause non-zero exit."""
    src = RELEASE_DIR / "hull6_ref_case1_physx19_mujoco_drop.zip"
    if not src.is_file():
        return
    tampered = tmp_path / "tampered.zip"
    with zipfile.ZipFile(src, "r") as zin, zipfile.ZipFile(tampered, "w") as zout:
        for item in zin.infolist():
            data = zin.read(item.filename)
            if item.filename == "REPORT.md":
                data = data + b"\n<!-- tampered -->\n"
            zout.writestr(item, data)

    res = subprocess.run(
        [sys.executable, str(SCRIPT), "--json", str(tampered)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 1
    payload = json.loads(res.stdout)
    assert payload["verified"] is False
    assert payload["checksums"]["ok"] is False
    assert any("REPORT.md" in err for err in payload["checksums"]["errors"])


def test_missing_checksums_fails_closed(tmp_path: Path) -> None:
    empty_zip = tmp_path / "no_checksums.zip"
    with zipfile.ZipFile(empty_zip, "w") as zout:
        zout.writestr("REPORT.md", "# empty\n")

    res = subprocess.run(
        [sys.executable, str(SCRIPT), "--json", str(empty_zip)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 1
    payload = json.loads(res.stdout)
    assert payload["verified"] is False
    assert payload["checksums"]["ok"] is False


def test_reference_case1_verifies_end_to_end() -> None:
    src = RELEASE_DIR / "hull6_ref_case1_physx19_mujoco_drop.zip"
    if not src.is_file():
        return
    res = subprocess.run(
        [sys.executable, str(SCRIPT), "--json", str(src)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, res.stderr
    payload = json.loads(res.stdout)
    assert payload["verified"] is True
    assert payload["checksums"]["files_checked"] == 30
    assert payload["criteria"]["counts"]["passed"] == 19
    assert payload["criteria"]["counts"]["violated"] == 0
    ce = payload["cross_engine"]["summary"]
    assert ce["held"] == [True, False]
    assert ce["risk"] == "critical"
    assert ce["reason"] == "hold_disagreement"
    assert ce["first_difference"]["step"] == 5049


def test_reference_case2_verifies_fail_closed_refusal() -> None:
    src = RELEASE_DIR / "hull6_ref_case2_physics_fail_7of19.zip"
    if not src.is_file():
        return
    res = subprocess.run(
        [sys.executable, str(SCRIPT), "--json", str(src)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0, res.stderr
    payload = json.loads(res.stdout)
    assert payload["verified"] is True
    assert payload["checksums"]["files_checked"] == 30
    assert payload["criteria"]["counts"]["passed"] == 7
    assert payload["criteria"]["counts"]["violated"] == 12
    ce = payload["cross_engine"]["summary"]
    assert ce["held"] == [False, False]
    assert ce["first_difference"]["step"] == 3432
