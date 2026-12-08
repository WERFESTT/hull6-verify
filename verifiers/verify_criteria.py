"""Independent revision 2 of the 19-rule assessment. Run on an extracted package or ZIP."""

from __future__ import annotations

import argparse
import gzip
import itertools
import json
import math
import zipfile
from collections import defaultdict
from pathlib import Path

INPUT = "ASSESSMENT_INPUTS.json"
OUTPUT = "ASSESSMENT_V2.json"
VERIFIER = "verify_measurements.py"
FILES = (INPUT, OUTPUT, VERIFIER)
SCHEMA = "hull6.criterion_assessment/v2"
TRANSFER = "minimum_transfer_horizontal_displacement"
STREAKS = {
    "contact_formation_duration": "simultaneous",
    "support_load_transferred_to_three_pads": "free",
    "hold_three_pad_duration": "hold",
    "release_and_retreat_duration": "release",
}
SCALARS = {
    "minimum_measured_lift_reached": ("m", "max(z - initial_z)", ">="),
    "placement_position_error": ("m", "norm(final_xyz - target_xyz)", "<="),
    "placement_orientation_error": (
        "rad",
        "2*acos(abs(dot(unit(q),unit(target_q))))",
        "<=",
    ),
    "final_mug_linear_speed": ("m/s", "norm(final_velocity)", "<="),
    "final_mug_angular_speed": ("rad/s", "norm(final_angular_velocity)", "<="),
}
LABELS = {
    "passed": "пройдено",
    "violated": "нарушено",
    "not_applicable": "не применимо",
    "insufficient_data": "недостаточно данных",
}


def longest(flags):
    best = current = 0
    for flag in flags:
        current = current + 1 if flag else 0
        best = max(best, current)
    return best


def grip(pads, policy):
    allowed = set(policy["allowed"])
    required = set(policy["required"])
    return (
        required.issubset(pads)
        and len(allowed.intersection(pads)) >= policy["minimum_count"]
    )


def controlled_transfer(data):
    """An interrupted grip cannot accrue distance from the original grasp after reacquisition."""
    window = data["transfer"]
    origin = window["origin"]
    first, last = window["range"]
    samples = {r["step"]: r for r in window["rows"]}
    limit = window["limit_m"]
    peak = peak_step = crossing = crossing_value = None
    unknown = []
    possible = False
    continuous = True
    for s in range(first, last + 1):
        row = samples.get(s, {})
        hold = None
        if row.get("complete") is True:
            hold = (
                grip(set(row["pads"]), data["contact_policy"])
                and not row["support"]
                and not row["forbidden"]
            )
        elif row.get("support") or row.get("forbidden"):
            hold = False
        position = row.get("xyz")
        if hold is False:
            break
        if hold is None:
            continuous = False
        if hold is None or position is None or origin is None:
            unknown.append(s if origin is not None else first - 1)
        distance = (
            math.dist(origin[:2], position[:2])
            if origin is not None and position is not None
            else None
        )
        if not continuous or distance is None:
            possible |= distance is None or distance >= limit
            continue
        if peak is None or distance > peak:
            peak, peak_step = distance, s
        if crossing is None and distance >= limit:
            crossing, crossing_value = s, distance
    status = (
        "passed"
        if crossing is not None
        else "insufficient_data"
        if unknown and possible
        else "violated"
    )
    return dict(
        status=status,
        value=peak,
        peak_step=peak_step,
        first_threshold_step=crossing,
        first_threshold_value_m=crossing_value,
        missing_steps=sorted(set(unknown)),
        interval=[first, last],
        reference_step=first - 1,
        limit=limit,
        unit="m",
        fields=[
            "transfer.origin",
            "transfer.rows[].xyz",
            "transfer.rows[].pads",
            "transfer.rows[].complete",
            "transfer.rows[].support",
            "transfer.rows[].forbidden",
            "contact_policy",
            "transfer.range",
        ],
        formula="max(dist_xy(position,pretransfer_origin)) during continuous confirmed TRANSFER grip >= limit",
    )


def evidence_text(rule, missing_label):
    """A readable reference with the same fields as the machine-readable rule."""
    lo, hi = rule["interval"]
    unit = rule["unit"] if isinstance(rule["unit"], str) else ", ".join(rule["unit"])
    value = json.dumps(rule["value"], ensure_ascii=False, separators=(",", ":"))
    limit = json.dumps(rule["limit"], ensure_ascii=False, separators=(",", ":"))
    reference = f"{rule['file']} · {', '.join(rule['fields'])} · {lo}–{hi} · {value} {unit} · {rule['formula']} · {limit} {unit}"
    if rule.get("missing_steps"):
        reference += (
            " · " + missing_label + " " + ", ".join(map(str, rule["missing_steps"]))
        )
    return reference


def evaluate(data):
    if data.get("schema") != "hull6.assessment_inputs/v2":
        raise ValueError("assessment_inputs_schema")
    n = data["steps"]
    measurements = data["measurements"]
    rules = {}

    def add(key, value, limit, formula, unit, fields, ok, interval=None, extra=None):
        item = dict(
            value=value,
            limit=limit,
            formula=formula,
            unit=unit,
            fields=fields,
            interval=interval or [1, n],
            status=(
                "insufficient_data" if ok is None else "passed" if ok else "violated"
            ),
        )
        item.update(extra or {})
        missing = data.get("gaps", {}).get(key, [])
        if missing:
            item.update(status="insufficient_data", missing_steps=missing)
        rules[key] = item

    for key, field in (
        ("physics_step_count", "measured"),
        ("controller_action_count", "delivered"),
    ):
        m = measurements.get(key, {})
        value, limit = m.get(field), m.get("expected")
        add(
            key,
            value,
            limit,
            "count of observed calls == expected",
            "steps" if field == "measured" else "calls",
            [field, "expected"],
            value == limit if None not in (value, limit) else None,
        )
    for key in STREAKS:
        m = measurements.get(key, {})
        lower, upper, limit = (
            m.get(k) for k in ("confirmed", "possible", "required_steps")
        )
        ok = None
        if None not in (lower, upper, limit):
            ok = True if lower >= limit else False if upper < limit else None
        add(
            key,
            lower,
            limit,
            "longest contiguous interval >= required_steps",
            "steps",
            ["confirmed", "possible", "required_steps"],
            ok,
            extra={"possible_steps": upper},
        )
    for key, op in (
        ("robot_support_contact_absent", "==0"),
        ("forbidden_contact_absent", "==0"),
        ("final_robot_object_contact_absent", "==0"),
        ("final_receiving_support_contact", ">0"),
    ):
        m = measurements.get(key, {})
        value = m.get("points")
        missing = m.get("unknown_steps")
        ok = None if value is None else value > 0 if op == ">0" else value == 0
        if missing and value == 0:
            ok = None
        add(
            key,
            value,
            0,
            "number of loaded contacts " + op,
            "contacts",
            ["points", "unknown_steps"],
            ok,
            [n, n] if key.startswith("final_") else [1, n],
        )
    k = "all_three_allowed_pads_observed"
    m = measurements.get(k, {})
    policy = data["contact_policy"]
    ok = grip(set(m["pads"]), policy) if m.get("pads") is not None else None
    if ok is False and m.get("unknown_steps"):
        ok = None
    add(
        k,
        m.get("pads"),
        policy,
        "required subset observed and count(observed intersect allowed) >= minimum_count",
        "pads",
        ["pads", "contact_policy"],
        ok,
    )
    k = "state_streams_finite"
    m = measurements.get(k, {})
    values = [m.get("observed_effort_steps"), m.get("observed_state_steps")]
    expected_samples = m.get("expected_samples", n)
    add(
        k,
        values,
        expected_samples,
        "finite observed state and effort counts == expected samples",
        "samples",
        list(m),
        all(v == expected_samples for v in values) if None not in values else None,
    )
    for key, (unit, formula, op) in SCALARS.items():
        m = measurements.get(key, {})
        value, limit = m.get("value"), m.get("limit")
        ok = (
            None
            if None in (value, limit)
            else value >= limit
            if op == ">="
            else value <= limit
        )
        add(
            key,
            value,
            limit,
            formula + " " + op + " limit",
            unit,
            ["value", "limit"],
            ok,
            [1, n] if key == "minimum_measured_lift_reached" else [n, n],
        )
    k = "mass_properties_readback"
    m = measurements.get(k, {})
    errors, tolerances = m.get("errors", {}), m.get("tolerances", {})
    keys = (
        "mass_kg",
        "center_of_mass_component_m",
        "principal_inertia_kg_m2",
        "principal_axes_rotation_rad",
    )
    checks = [
        errors[k] <= tolerances[k] if k in errors and k in tolerances else None
        for k in keys
    ]
    ok = False if False in checks else None if None in checks else True
    add(
        k,
        errors,
        {k: tolerances.get(k) for k in keys},
        "each absolute error <= matching tolerance",
        ["kg", "m", "kg*m^2", "rad"],
        ["errors", "tolerances"],
        ok,
        [0, 0],
    )
    rules[TRANSFER] = controlled_transfer(data)
    for key, rule in rules.items():
        rule["file"] = INPUT
        if key != TRANSFER:
            rule["fields"] = [
                (
                    "contact_policy"
                    if field == "contact_policy"
                    else "measurements." + key + "." + field
                )
                for field in rule["fields"]
            ]
        if key in data.get("inapplicable", {}):
            rule.update(status="not_applicable", reason=data["inapplicable"][key])
        rule["source"] = data.get("sources", {}).get(key, data.get("source", {}))
    return {
        "schema": SCHEMA,
        "run_id": data["run_id"],
        "source_sha256": data.get("source_sha256", {}),
        "historical_final_xy_m": data.get("historical_final_xy_m"),
        "final_z_m": data.get("final_z_m"),
        "rules": rules,
        "counts": {s: sum(r["status"] == s for r in rules.values()) for s in LABELS},
    }


def mass_errors(expected, measured):
    import numpy as np

    matrix = np.asarray(measured["inertia_about_com_body_local_kg_m2"])
    eigen, axes = np.linalg.eigh((matrix + matrix.T) / 2)
    moment = np.asarray(expected["principal_inertia_kg_m2"])
    axes = axes[:, np.argsort(np.argsort(moment))]
    target = np.asarray(expected["principal_axes_body_from_principal"])
    angles = []
    for signs in itertools.product((-1, 1), repeat=3):
        actual = axes * np.asarray(signs)
        if np.linalg.det(actual) > 0:
            d = target.T @ actual
            angles.append(
                math.atan2(
                    math.hypot(d[2, 1] - d[1, 2], d[0, 2] - d[2, 0], d[1, 0] - d[0, 1])
                    / 2,
                    (np.trace(d) - 1) / 2,
                )
            )
    return dict(
        mass_kg=abs(measured["mass_kg"] - expected["mass_kg"]),
        center_of_mass_component_m=max(
            abs(np.subtract(measured["com_body_local_m"], expected["com_body_local_m"]))
        ),
        principal_inertia_kg_m2=max(abs(eigen - np.sort(moment))),
        principal_axes_rotation_rad=min(angles),
    )


def mug_inputs(files):
    """Consume the original recipient channels by their explicit step numbers."""

    def doc(name):
        return json.loads(files(name))

    def records(name):
        raw = files(name)
        return [
            json.loads(line)
            for line in (
                gzip.decompress(raw) if name.endswith(".gz") else raw
            ).splitlines()
        ]

    def by_step(name):
        rows = records(name)
        result = {r["step"]: r for r in rows}
        if len(result) != len(rows):
            raise ValueError("duplicate_step:" + name)
        return result

    spec, goal = doc("MEASUREMENTS.json"), doc("TARGET.json")
    ident = doc("source-identity.json")
    if not (
        ident["run_id"] == spec["run_id"] == goal["run_id"]
        and goal["job_id"] == ident["job_id"]
        and goal["source_archive_sha256"] == ident["accepted_zip_sha256"]
        and goal["accepted_recipe_sha256"]
        == ident["source_recipe_sha256"]
        == doc("RUN_PARAMETERS.json")["per_run_config"]["source_sha256"]
        and doc("CALCULATION_RECIPE.json")["command_program_sha256"]
        == spec["command_sha256"]
    ):
        raise ValueError("mug_source_binding")
    tr, hand, native = (
        by_step(f)
        for f in (
            "OBJECT_TRAJECTORY.jsonl",
            "HAND_STATE_TRACE.jsonl",
            "STEP_READBACK.jsonl.gz",
        )
    )
    return mug_measurements(
        spec, goal, tr, hand, native, doc("CONTACT_SHAPES.json"),
        records("CONTACT_EVENTS.jsonl"),
        {"accepted_archive": ident["accepted_zip_sha256"], "recipe": ident["source_recipe_sha256"]},
    )


def mug_measurements(spec, goal, tr, hand, native, shapes, events, source_sha256):
    """Evaluate normalized, source-bound observation channels from one mug cycle."""
    n, hz, ref = spec["steps"], spec["physics_hz"], spec["reference_hz"]
    steps = range(1, n + 1)
    c, limits, callbacks = spec["contact_rules"], spec["rules"], spec["callbacks"]
    policy = dict(
        required=c.get("required_pads", []),
        allowed=c["allowed_pads"],
        minimum_count=3,
        forbidden=c.get("forbidden_digits", []),
        force_threshold_n=c["minimum_recorded_contact_force_n"],
    )
    threshold = policy["force_threshold_n"]
    roles = {v["actor"]: v["role"] for v in shapes.values()}
    points, covered = defaultdict(list), defaultdict(set)
    for e in events:
        s = round(e["t_start"] * hz)
        if (
            e["t_start"] != e["t_end"]
            or e["t_start"] != s / hz
            or not math.isclose(
                math.hypot(*e["impulse_ns"]) * hz,
                e["peak_force_n"],
                rel_tol=2e-6,
                abs_tol=1e-10,
            )
        ):
            raise ValueError("contact_clock_or_force")
        a, b = e["contact_body_a"], e["contact_body_b"]
        if "object" in (shapes[a]["role"], shapes[b]["role"]):
            covered[s].update(
                shapes[x]["actor"] for x in (a, b) if shapes[x]["role"] != "object"
            )
        if e["peak_force_n"] > threshold:
            points[s].append((a, b))
    missing = [s for s in steps if s not in native]
    m = {
        "physics_step_count": {"measured": len(native), "expected": n},
        "controller_action_count": {
            "delivered": sum(
                row["t"] == s / hz and len(row["target_rad"]) == 27
                for s, row in hand.items()
            ),
            "expected": n,
        },
        "mass_properties_readback": {
            "errors": mass_errors(spec["mass_expected"], spec["mass_observed"]),
            "tolerances": spec["mass_tolerances"],
        },
    }
    if callbacks["native_post_step_count"] != n or any(
        row["sdk_step"] - s
        != next(iter(native.values()))["sdk_step"] - next(iter(native))
        for s, row in native.items()
    ):
        m["physics_step_count"]["measured"] = -1
    if callbacks["adapter_calls"] != n:
        m["controller_action_count"]["delivered"] = callbacks["adapter_calls"]

    def finite_vec(v):
        return len(v) == 27 and all(math.isfinite(x) for x in v)

    m["state_streams_finite"] = {
        "observed_effort_steps": sum(
            finite_vec(row["explicit_effort_Nm"]) for row in native.values()
        ),
        "observed_state_steps": sum(
            all(
                finite_vec(row[k])
                for k in ("joint_q_rad", "joint_dq_rad_s", "measured_effort_nm")
            )
            for row in hand.values()
        ),
    }
    conditions = {k: [] for k in ("simultaneous", "free", "hold", "release")}
    seen, uncovered, transfer = set(), [], []
    forbidden = robot_support = 0
    final_hand = final_receiver = None
    for s in steps:
        pads = set()
        support = recv = touched = False
        bad = 0
        for a, b in points[s]:
            pair = {shapes[a]["role"], shapes[b]["role"]}
            if pair == {"hand", "support"}:
                robot_support += 1
            if pair == {"object", "support"}:
                support = True
                recv |= "SupportReceiving" in (a, b)
            if pair == {"hand", "object"}:
                touched = True
                pad, obj = (a, b) if shapes[a]["role"] == "hand" else (b, a)
                if pad in policy["allowed"] and obj in c["allowed_object_components"]:
                    pads.add(pad)
                else:
                    bad += 1
        forbidden += bad
        row = native.get(s)
        known = row is not None and not callbacks["contact_callback_errors"]
        if row:
            loaded = {
                name
                for name, impulse in row["impulse_by_actor_Ns"].items()
                if math.hypot(*impulse) / row["native_dt_s"] > threshold
            }
            known &= loaded.issubset(covered[s])
            touched |= any(roles[name] == "hand" for name in loaded)
            support |= any(roles[name] == "support" for name in loaded)
            recv |= "SupportReceiving" in loaded
        if not known:
            uncovered.append(s)
        seen.update(pads)
        enough = grip(pads, policy)
        free = enough and not support and not bad
        phase = hand.get(s, {}).get("phase")
        flags = (
            enough,
            free,
            free and phase == "hold",
            recv and not touched and phase in ("release", "retreat"),
        )
        for (key, series), flag in zip(conditions.items(), flags):
            out_of_phase = (key == "hold" and phase != "hold") or (
                key == "release" and phase not in ("release", "retreat")
            )
            series.append(flag if known or out_of_phase else None)
        if phase == "transfer":
            transfer.append(
                dict(
                    step=s,
                    xyz=tr.get(s, {}).get("position_m"),
                    pads=sorted(pads),
                    support=support,
                    forbidden=bool(bad),
                    complete=known,
                )
            )
        if s == n:
            final_hand, final_receiver = touched, recv
    limits_steps = [
        c["minimum_simultaneous_three_pad_contact_steps"],
        limits["minimum_support_free_three_pad_steps"],
        limits["minimum_hold_three_pad_steps"],
        limits["minimum_release_free_on_receiving_steps"],
    ]
    for (key, which), limit in zip(STREAKS.items(), limits_steps):
        flags = conditions[which]
        m[key] = dict(
            confirmed=longest(x is True for x in flags),
            possible=longest(x is not False for x in flags),
            required_steps=limit * hz / ref,
        )
    for k, num, absence in (
        ("robot_support_contact_absent", robot_support, uncovered),
        ("forbidden_contact_absent", forbidden, uncovered),
        (
            "final_robot_object_contact_absent",
            int(final_hand),
            [n] if n in uncovered else [],
        ),
        (
            "final_receiving_support_contact",
            int(final_receiver),
            [n] if n in uncovered else [],
        ),
    ):
        m[k] = {"points": num, "unknown_steps": len(absence)}
    m["all_three_allowed_pads_observed"] = {
        "pads": sorted(seen),
        "unknown_steps": len(uncovered),
    }
    final = tr.get(n, {})
    xyz = final.get("position_m")
    origin = tr.get(transfer[0]["step"] - 1, {}).get("position_m") if transfer else None
    q = final.get("orientation_xyzw")
    w, x, y, z = goal["expected_placement_mug_orientation_wxyz"]
    qt = (x, y, z, w)
    angle = (
        (
            2
            * math.acos(
                min(
                    1,
                    abs(sum(a * b for a, b in zip(q, qt)))
                    / (math.hypot(*q) * math.hypot(*qt)),
                )
            )
        )
        if q
        else None
    )
    values = (
        max(
            (
                row["position_m"][2] - spec["initial_position_m"][2]
                for row in tr.values()
            ),
            default=None,
        ),
        math.dist(xyz, goal["expected_placement_mug_position_m"]) if xyz else None,
        angle,
        math.hypot(*final["v_m_s"]) if final else None,
        math.hypot(*final["omega_rad_s"]) if final else None,
    )
    lim = (
        limits["minimum_measured_lift_m"],
        goal["maximum_placement_position_error_m"],
        goal["maximum_placement_orientation_error_rad"],
        limits["maximum_final_mug_linear_speed_m_s"],
        limits["maximum_final_mug_angular_speed_rad_s"],
    )
    for key, value, limit in zip(SCALARS, values, lim):
        m[key] = {"value": value, "limit": limit}
    gaps = {}
    if missing:
        for key in ("physics_step_count", "state_streams_finite"):
            gaps[key] = missing
    missing_commands = sorted(set(steps).difference(hand))
    if missing_commands:
        gaps["controller_action_count"] = missing_commands
        gaps["state_streams_finite"] = sorted(set(missing).union(missing_commands))
    missing_poses = sorted(set(steps).difference(tr))
    lift = m["minimum_measured_lift_reached"]
    if missing_poses and (lift["value"] is None or lift["value"] < lift["limit"]):
        gaps["minimum_measured_lift_reached"] = missing_poses
    if n not in tr:
        for key in (
            "placement_position_error",
            "placement_orientation_error",
            "final_mug_linear_speed",
            "final_mug_angular_speed",
        ):
            gaps[key] = [n]
    if uncovered:
        for key in ("robot_support_contact_absent", "forbidden_contact_absent"):
            if not m[key]["points"]:
                gaps[key] = uncovered
        for key in STREAKS:
            v = m[key]
            if v["confirmed"] < v["required_steps"] <= v["possible"]:
                gaps[key] = uncovered
    if not transfer:
        raise ValueError("missing_transfer_schedule")
    object_file = "OBJECT_TRAJECTORY.jsonl"
    joint_file = "HAND_STATE_TRACE.jsonl"
    native_file = "STEP_READBACK.jsonl.gz"
    contact_source = {
        "files": [
            "CONTACT_EVENTS.jsonl",
            "CONTACT_SHAPES.json",
            native_file,
            "MEASUREMENTS.json",
        ],
        "fields": [
            "contact_body_a",
            "contact_body_b",
            "peak_force_n",
            "actor",
            "role",
            "impulse_by_actor_Ns",
            "native_dt_s",
            "contact_rules",
        ],
    }
    sources = {
        k: contact_source
        for k in (
            *STREAKS,
            "robot_support_contact_absent",
            "forbidden_contact_absent",
            "final_robot_object_contact_absent",
            "final_receiving_support_contact",
            "all_three_allowed_pads_observed",
        )
    }
    sources.update(
        {
            "physics_step_count": {
                "files": [native_file, "MEASUREMENTS.json"],
                "fields": ["step", "sdk_step", "callbacks.native_post_step_count"],
            },
            "controller_action_count": {
                "files": [joint_file, "MEASUREMENTS.json"],
                "fields": ["step", "t", "target_rad", "callbacks.adapter_calls"],
            },
            "state_streams_finite": {
                "files": [joint_file, native_file],
                "fields": [
                    "joint_q_rad",
                    "joint_dq_rad_s",
                    "measured_effort_nm",
                    "explicit_effort_Nm",
                ],
            },
            "mass_properties_readback": {
                "files": ["MEASUREMENTS.json"],
                "fields": ["mass_expected", "mass_observed", "mass_tolerances"],
            },
            "minimum_measured_lift_reached": {
                "files": [object_file, "MEASUREMENTS.json"],
                "fields": ["position_m[2]", "initial_position_m[2]"],
            },
            "placement_position_error": {
                "files": [object_file, "TARGET.json"],
                "fields": ["position_m", "expected_placement_mug_position_m"],
            },
            "placement_orientation_error": {
                "files": [object_file, "TARGET.json"],
                "fields": [
                    "orientation_xyzw",
                    "expected_placement_mug_orientation_wxyz",
                ],
            },
            "final_mug_linear_speed": {"files": [object_file], "fields": ["v_m_s"]},
            "final_mug_angular_speed": {
                "files": [object_file],
                "fields": ["omega_rad_s"],
            },
            TRANSFER: {
                "files": [joint_file, object_file, *contact_source["files"]],
                "fields": ["phase", "step", "position_m", *contact_source["fields"]],
            },
        }
    )
    return dict(
        sources=sources,
        schema="hull6.assessment_inputs/v2",
        run_id=spec["run_id"],
        steps=n,
        measurements=m,
        contact_policy=policy,
        gaps=gaps,
        source={
            "files": [
                "MEASUREMENTS.json",
                "TARGET.json",
                "STEP_READBACK.jsonl.gz",
                "HAND_STATE_TRACE.jsonl",
                "OBJECT_TRAJECTORY.jsonl",
                "CONTACT_SHAPES.json",
                "CONTACT_EVENTS.jsonl",
            ]
        },
        source_sha256=source_sha256,
        transfer={
            "origin": origin,
            "range": [transfer[0]["step"], transfer[-1]["step"]],
            "rows": transfer,
            "limit_m": limits["minimum_transfer_horizontal_displacement_m"],
        },
        historical_final_xy_m=math.dist(origin[:2], xyz[:2])
        if origin and xyz
        else None,
        final_z_m=xyz[2] if xyz else None,
    )


def verify_archive(path):
    with zipfile.ZipFile(path) as archive:
        if "ACCEPTANCE.json" in archive.namelist():
            if __package__:
                from .acceptance_passport import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0,str(here if (here/"src/qualification").is_dir() else here.parents[1]))
                from src.qualification.acceptance_passport import verify
            return verify(archive)
        if "MEASUREMENT_REQUESTS.json" in archive.namelist():
            if __package__:
                from .measurement_request_reference import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.measurement_request_reference import verify
            return verify(archive)
        if "CRITERIA_REFERENCE.json" in archive.namelist():
            if __package__:
                from .assessment_reference import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.assessment_reference import verify
            return verify(archive, evaluate, mug_inputs)
        if "HAND_DRIVE_REFERENCE.json" in archive.namelist():
            if __package__:
                from .hand_drive_reference import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.hand_drive_reference import verify
            return verify(archive)
        if "G8_REFERENCE.json" in archive.namelist():
            if __package__:
                from .g8_reference import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.g8_reference import verify
            return verify(archive)
        if "BALANCE_REFERENCE.json" in archive.namelist():
            if __package__:
                from .balance_reference import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.balance_reference import verify
            return verify(archive)
        if "CLOCK_REFERENCE.json" in archive.namelist():
            if __package__:
                from .clock_reference import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.clock_reference import verify
            return verify(archive)
        if "GRIP_REFERENCE.json" in archive.namelist():
            if __package__:
                from .grip_reference import verify
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.grip_reference import verify
            return verify(archive)
        if "CASE.json" in archive.namelist():
            if __package__:
                from .recorded_delivery import verify_case_zip
            else:
                import sys
                here = Path(__file__).resolve().parent
                sys.path.insert(0, str(here if (here / "src/qualification").is_dir() else here.parents[1]))
                from src.qualification.recorded_delivery import verify_case_zip
            return verify_case_zip(archive)
        if INPUT in archive.namelist():
            actual = evaluate(json.loads(archive.read(INPUT)))
            if actual != json.loads(archive.read(OUTPUT)):
                raise ValueError("assessment_mismatch")
            return actual
        return {
            mass: evaluate(mug_inputs(lambda name: archive.read(mass + "/" + name)))
            for mass in ("light", "heavy")
        }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("zip", type=Path)
    p.add_argument("--language", choices=["ru", "en"], default="ru")
    args = p.parse_args()
    result = verify_archive(args.zip)
    if args.language == "ru" and ("rules" in result or set(result) == {"light", "heavy"}):
        for report in [result] if "rules" in result else result.values():
            for rule in report["rules"].values():
                rule["verdict"] = LABELS[rule["status"]]
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
