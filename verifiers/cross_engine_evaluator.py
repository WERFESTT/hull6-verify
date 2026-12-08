"""Сопоставление независимых журналов. Для пересчёта достаточно стандартного Python."""

import json
import math
from itertools import zip_longest

PHYSX = "CROSS_PHYSX.jsonl"
MUJOCO = "CROSS_MUJOCO.jsonl"
RESULT = "CROSS_ENGINE.json"
MODULE = "cross_engine_evaluator.py"
ENTRY = "verify_measurements.py"
FILES = (PHYSX, MUJOCO, RESULT, MODULE)
SCHEMA = "hull6.cross_engine_journal/v1"
LOAD = {"lift", "hold", "transfer"}
PAD_NAMES = tuple(
    "hb_" + name + "_distal_pad"
    for name in ("thumb", "index", "middle", "ring", "little")
)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def vector(value, length):
    return (
        isinstance(value, (tuple, list))
        and len(value) == length
        and all(number(x) for x in value)
    )


def tilt(q, reference):
    def up(axis):
        require(
            vector(axis, 4) and abs(sum(x * x for x in axis) - 1) < 1e-4,
            "invalid_orientation",
        )
        w, x, y, z = axis
        size = sum(i * i for i in axis)
        return (
            2 * (x * z + w * y) / size,
            2 * (y * z - w * x) / size,
            1 - 2 * (x * x + y * y) / size,
        )

    cosine = sum(a * b for a, b in zip(up(q), up(reference)))
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def evaluate(left, right):
    """Оба журнала содержат заголовок и все интервалы, включая интервалы без контакта."""
    streams = (iter(left), iter(right))
    h = [next(s, None) for s in streams]
    require(
        all(isinstance(x, dict) and x.get("schema") == SCHEMA for x in h),
        "invalid_journal_header",
    )
    require([x.get("engine") for x in h] == ["PhysX", "MuJoCo"], "engine_order")
    binding = h[0]["binding"]
    require(
        binding == h[1]["binding"] and binding["physics_hz"] == 500, "different_inputs"
    )
    count = binding["steps"]
    pads = binding["pads"]
    require(
        type(count) is int
        and count > 0
        and pads
        and len(set(pads)) == len(pads)
        and set(pads) <= set(PAD_NAMES),
        "invalid_grid_or_pads",
    )
    policy = binding["policy"]
    floor = policy["minimum_force_n"]
    require(
        number(floor)
        and floor >= 0
        and number(policy["drift_limit_m"])
        and policy["drift_limit_m"] > 0
        and number(policy["minimum_lift_m"])
        and policy["minimum_lift_m"] >= 0
        and vector(binding["initial_position_m"], 3),
        "invalid_policy",
    )
    required = set(policy["required_pads"])
    allowed = set(policy["allowed_pads"])
    require(
        required <= allowed <= set(pads)
        and type(policy["minimum_count"]) is int
        and 0 < policy["minimum_count"] <= len(pads),
        "invalid_grip_policy",
    )
    same_forces = all(x["force_channels"] == ["Fn", "Ft"] for x in h)
    peaks = [{p: [None, None] for p in pads} for _ in h]
    held = [True, True]
    drift = [0.0, 0.0]
    angles = [0.0, 0.0]
    bases = [None, None]
    pose_complete = True
    hold_steps = 0
    max_difference = 0.0
    channels_complete = same_forces
    first = None
    previous = [set(), set()]
    chart = []
    stride = max(1, math.ceil(count / 240))
    steps = 0
    for step, pair in enumerate(zip_longest(*streams), 1):
        require(
            all(
                isinstance(r, dict)
                and type(r.get("step")) is int
                and r["step"] == step
                and number(r.get("time_s"))
                and abs(r["time_s"] - step / 500) < 1e-8
                for r in pair
            ),
            "unaligned_or_incomplete_physics_grid",
        )
        phase = pair[0]["phase"]
        require(
            pair[1]["phase"] == phase and step <= count, "phase_or_duration_mismatch"
        )
        active = [set(), set()]
        unknown = [set(), set()]
        for index, row in enumerate(pair):
            require(set(row["pads"]) == set(pads), "missing_pad")
            for pad, values in row["pads"].items():
                require(
                    isinstance(values, list) and len(values) == 2,
                    "invalid_force_channels",
                )
                for k, v in enumerate(values):
                    if v is None:
                        if same_forces:
                            channels_complete = False
                        continue
                    require(number(v) and v >= 0, "invalid_force")
                    peak = peaks[index][pad][k]
                    peaks[index][pad][k] = v if peak is None else max(v, peak)
                if values[0] is None:
                    if same_forces:
                        unknown[index].add(pad)
                elif values[0] > floor:
                    active[index].add(pad)
            if row.get("position_m") is not None:
                require(vector(row["position_m"], 3), "invalid_position")
            if row.get("orientation_wxyz") is not None:
                angle = tilt(
                    row["orientation_wxyz"], binding["initial_orientation_wxyz"]
                )
                if phase in LOAD:
                    angles[index] = max(angles[index], angle)
            elif phase in LOAD:
                pose_complete = False
            if phase in {"hold", "transfer"}:
                possible = active[index] | unknown[index]
                position_world = row.get("position_m")
                grounded = row.get("supported")
                if (
                    grounded is True
                    or not required <= possible
                    or len(possible & allowed) < policy["minimum_count"]
                    or (
                        position_world is not None
                        and position_world[2] - binding["initial_position_m"][2]
                        < policy["minimum_lift_m"]
                    )
                ):
                    held[index] = False
                elif held[index] is not False and (
                    grounded is None
                    or position_world is None
                    or not required <= active[index]
                    or len(active[index] & allowed) < policy["minimum_count"]
                ):
                    held[index] = None
                if phase == "transfer" and held[index] is False:
                    continue
                position = row.get("palm_relative_m")
                if position is None:
                    pose_complete = False
                else:
                    require(vector(position, 3), "invalid_relative_pose")
                    if bases[index] is None:
                        bases[index] = position
                    drift[index] = max(drift[index], math.dist(bases[index], position))
        if phase == "hold":
            hold_steps += 1
        difference = None
        if phase in LOAD:
            for pad in (p for p in pads if p in required or not required):
                if (
                    pad not in unknown[0]
                    and pad not in unknown[1]
                    and pad in previous[0]
                    and pad in previous[1]
                    and ((pad in active[0]) != (pad in active[1]))
                ):
                    difference = {"reason": "contact_loss", "pad": pad}
                    break
        for pad in pads:
            if not same_forces:
                break
            for channel, (a, b) in enumerate(
                zip(pair[0]["pads"][pad], pair[1]["pads"][pad])
            ):
                if a is None or b is None or max(a, b) <= floor:
                    continue
                pct = 100 * (abs(a - b) / max(a, b))
                max_difference = max(max_difference, pct)
                if pct > 20 + 1e-10 and difference is None:
                    difference = {
                        "reason": "force_difference",
                        "pad": pad,
                        "channel": ["Fn", "Ft"][channel],
                        "percent": pct,
                    }
        if first is None and difference:
            first = {"step": step, "time_s": step / 500, **difference}
        if (
            step == 1
            or step % stride == 0
            or step == count
            or (first and first["step"] == step)
        ):
            totals = []
            for row in pair:
                normal = [v[0] for v in row["pads"].values()]
                totals.append(
                    sum(normal) if all(n is not None for n in normal) else None
                )
            chart.append([step, *totals])
        previous = active
        steps = step
    require(steps == count and hold_steps > 0, "incomplete_hold_or_grid")
    # У старого эталона разнородные каналы сил и отдельные проверенные квитанции.
    if not same_forces:
        require(
            [x.get("force_channels") for x in h] == [["magnitude", None], ["Fn", None]]
            and all(type(x.get("qualified_hold")) is bool for x in h),
            "unknown_force_convention",
        )
        held = [x["qualified_hold"] for x in h]
    if None in held:
        risk, reason = "undetermined", "missing_hold_evidence"
    elif held[0] != held[1]:
        risk, reason = "critical", "hold_disagreement"
    elif not held[0]:
        risk, reason = "undetermined", "both_dropped"
    elif not (pose_complete and channels_complete):
        risk, reason = "undetermined", "missing_measurements"
    elif max_difference > 30 + 1e-10:
        risk, reason = "critical", "force_above_30"
    elif (
        max_difference >= 15 - 1e-10
        or max(drift) > policy["drift_limit_m"]
        or max(angles) >= 1
    ):
        risk, reason = "moderate", "force_tilt_or_drift"
    else:
        risk, reason = "low", "converged"
    return {
        "schema": "hull6.cross_engine_evaluation/v1",
        "run_id": binding["run_id"],
        "steps": count,
        "physics_hz": 500,
        "physx_solver": binding.get("physx_solver"),
        "risk": risk,
        "reason": reason,
        "first_difference": first,
        "held": held,
        "force_channels": [x["force_channels"] for x in h],
        "peaks": peaks,
        "force_difference_pct": max_difference if channels_complete else None,
        "peak_tilt_deg": angles if pose_complete else None,
        "hold_drift_m": drift if pose_complete else None,
        "drift_limit_m": policy["drift_limit_m"],
        "series": chart,
        "hardware_verified": False,
    }


def records(stream):
    for line in stream:
        yield json.loads(line)


def verify(archive):
    require(
        all(archive.namelist().count(name) == 1 for name in (PHYSX, MUJOCO, RESULT)),
        "invalid_cross_archive",
    )
    with archive.open(PHYSX) as left, archive.open(MUJOCO) as right:
        actual = evaluate(records(left), records(right))
    require(actual == json.loads(archive.read(RESULT)), "cross_engine_result_mismatch")
    return actual
