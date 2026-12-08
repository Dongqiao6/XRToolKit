"""Compare two controllers over the same sampled v2 workcell inputs."""

from collections import Counter
import gc
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import platform
import sys
from time import perf_counter_ns

import numpy as np

if __package__:
    from .fast_geometry import FastGeometryReplay
    from .geometry_replay import GeometryReplay
    from .qp_backends import FEASIBILITY_TOL, N, OSQP, SENTINEL, check_solution
    from .run_bench import quantiles, violations
    from .strict_qp import StrictQP
else:
    from fast_geometry import FastGeometryReplay
    from geometry_replay import GeometryReplay
    from qp_backends import FEASIBILITY_TOL, N, OSQP, SENTINEL, check_solution
    from run_bench import quantiles, violations
    from strict_qp import StrictQP


DEFAULT_ACCEL = np.r_[.85, 1.9, np.full(12, 3.8)]


class LegacyController:
    """Prior OSQP path, including the historical abrupt hold for A/B only."""

    def __init__(self, P, max_rows):
        self.P = P
        self.matrix = np.zeros((N + max_rows, N))
        self.matrix[:N] = np.eye(N)
        self.matrix[N:, 0] = 1.
        self.lo = np.full(N + max_rows, -SENTINEL)
        self.hi = np.full(N + max_rows, SENTINEL)
        self.osqp = OSQP(P, self.matrix, self.lo, self.hi)
        self.zero = np.zeros(N)

    def solve(self, linear, lo, hi, A, b, hold):
        n = len(b)
        self.lo[:N], self.hi[:N] = lo, hi
        self.matrix[N:].fill(0.)
        self.matrix[N:, 0] = 1.
        np.copyto(self.matrix[N:N + n], A)
        self.lo[N:N + n] = b
        self.lo[N + n:] = -SENTINEL
        if hold:
            return self.zero, "hold_zero", 0.
        if np.any(lo > hi):
            return self.zero, "infeasible_box", 0.
        answer = self.osqp.run(linear, self.matrix, self.lo, self.hi)
        start = perf_counter_ns()
        accepted, *_ = check_solution(self.P, linear, self.matrix, self.lo, self.hi, answer)
        validation_ms = (perf_counter_ns() - start) * 1e-6
        return (answer.x, "accepted", validation_ms) if accepted else (self.zero, answer.status, validation_ms)


def validate_upgrade_tape(tape):
    required = {"previous", "slack_cap", "joint_lo", "joint_hi"}
    missing = required - tape.keys()
    if missing:
        raise ValueError(f"Expected v2 replay fields: {', '.join(sorted(missing))}")
    frames, max_rows = tape["A"].shape[:2]
    shapes = {key: (frames, N) for key in ("previous", "joint_lo", "joint_hi")}
    shapes["slack_cap"] = (frames, max_rows)
    for key in ("row_distance", "row_closing"):
        if key in tape:
            shapes[key] = (frames, max_rows)
    if "hand_velocity" in tape:
        shapes["hand_velocity"] = (frames, 3)
    if "force_brake" in tape:
        shapes["force_brake"] = (frames,)
    for key, shape in shapes.items():
        value = tape[key]
        if value.shape != shape or (key not in ("row_distance", "row_closing") and not np.isfinite(value).all()):
            raise ValueError(f"Invalid v2 replay field: {key}, expected shape {shape}")
    if np.any(tape["slack_cap"] < 0.):
        raise ValueError("Expected nonnegative slack caps")
    if "brake_joint_travel" in tape:
        travel = tape["brake_joint_travel"]
        if travel.shape != (frames, N) or np.isnan(travel).any() or np.any(travel < 0.):
            raise ValueError("Invalid per-frame braking travel budgets")


class UpgradeRunner:
    def __init__(self, args, tape, strict, dt, acceleration, budget_ms):
        self.tape = tape
        self.strict = strict
        geom = FastGeometryReplay if strict else GeometryReplay
        self.geometry = geom(tape, args.library, True, True, False)
        capacity = tape["A"].shape[1]
        self.A = np.empty((capacity, N))
        self.b = np.empty(capacity)
        self.use_distances = all(key in tape for key in ("row_distance", "row_closing", "hand_velocity"))
        self.geometry_gain = float(tape.get("geometry_cbf_gain", 3.2))
        self.stop_limits = tape.get("brake_joint_travel")
        self.accel = dt * acceleration
        self.human = int(tape["human_index"].item()) if "human_index" in tape else -1
        self.controller = StrictQP(tape["P"], max_rows=capacity, solver="daqp", backup="osqp",
                                   dt=dt, accel=acceleration, budget_ms=budget_ms) if strict else LegacyController(tape["P"], capacity)

    def sample(self, i):
        tape = self.tape
        n = int(tape["row_count"][i])
        row_pair = tape["row_pair"][i, :n]
        start = perf_counter_ns()
        pairs, witnesses, codes = self.geometry.distance_pairs(i)
        geometry_done = perf_counter_ns()
        mapped, jac, valid = self.geometry.point_rows(i, N, pairs, witnesses, codes, row_pair)
        jacobian_done = perf_counter_ns()
        A, b = self.A[:n], self.b[:n]
        np.copyto(A, tape["A"][i, :n])
        np.copyto(b, tape["b"][i, :n])
        if self.use_distances and np.any(valid):
            # Reconstruct each eligible CBF from a new distance and Jacobian.
            # Explicit non-geometric rows (including the closed chain) are retained.
            # A finite stored distance identifies rows using the distance law.
            source = mapped[valid]
            eligible = np.isfinite(tape["row_distance"][i, source]) & np.isfinite(tape["row_closing"][i, source])
            source = source[eligible]
            if len(source):
                pair = row_pair[source]
                geoms = pairs[pair]
                new_distance = witnesses[pair, 0] - self.geometry.radii[geoms].sum(axis=1)
                closing = np.zeros(len(source))
                human_rows = geoms[:, 1] == self.human
                if np.any(human_rows):
                    observed = witnesses[pair[human_rows]]
                    vector = observed[:, 4:7] - observed[:, 1:4]
                    normal = vector / np.linalg.norm(vector, axis=1)[:, None]
                    closing[human_rows] = normal @ tape["hand_velocity"][i]
                A[source] = jac[valid][eligible]
                b[source] += -self.geometry_gain * (new_distance - tape["row_distance"][i, source]) - (closing - tape["row_closing"][i, source])
        else:
            source = ()
        lo, hi, linear = tape["lo"][i], tape["hi"][i], tape["c"][i]
        previous = tape["previous"][i]
        hold = bool(tape["hold"][i])
        slack = tape["slack_cap"][i, :n]
        assembly_done = perf_counter_ns()
        if self.strict:
            forced = bool(tape["force_brake"][i]) if "force_brake" in tape else False
            result = self.controller.solve(linear, lo, hi, A, b, previous=previous, slack_cap=slack,
                                           hold=hold or forced, hold_latched=False,
                                           physical_lo=tape["joint_lo"][i], physical_hi=tape["joint_hi"][i],
                                           stop_limits=None if self.stop_limits is None else self.stop_limits[i])
            stop = perf_counter_ns()
            command, status, validation_ms = result.x, result.status, result.validation_ms
            tier, escalate, residual = result.tier, result.escalate, result.stop_hard_residual
            stop_ticks, stop_margin = result.stop_ticks, result.stop_margin
            slack_max = float(np.max(result.slack, initial=0.)) if result.slack is not None else 0.
        else:
            command, status, validation_ms = self.controller.solve(linear, lo, hi, A, b, hold)
            stop = perf_counter_ns()
            tier, escalate, residual, stop_ticks, stop_margin, slack_max = 0, False, None, 0, None, 0.
        times = np.array((geometry_done - start, jacobian_done - geometry_done, assembly_done - jacobian_done,
                          stop - assembly_done, validation_ms * 1e6, stop - start), dtype=float)
        # The output audit is independent of the timed solver validators.
        if command.shape != (N,) or not np.isfinite(command).all():
            raise RuntimeError(f"Invalid command reached the output audit at tick {tape['tick'][i]}")
        delta = np.abs(command - previous)
        accel_over = np.maximum(0., delta - self.accel)
        hard = slack == 0.
        hard_residual = max(0., np.max(b[hard] - A[hard] @ command, initial=0.),
                            np.max(tape["joint_lo"][i] - command), np.max(command - tape["joint_hi"][i]))
        reference_residual = max(0., np.max(tape["b"][i, :n][hard] - tape["A"][i, :n][hard] @ command, initial=0.))
        return (times, status, tier, hold, bool(escalate), residual, stop_ticks, stop_margin, slack_max, delta,
                accel_over, hard_residual, reference_residual, len(source), len(pairs), int((codes < 0).sum()))


def summarize_run(records, indices, tape, runner, miss_limit):
    (times, statuses, tiers, holds, escalations, stop_residuals, stop_ticks, stop_margins, slacks, deltas, accel_over,
     residuals, reference_residuals, recomputed, queries, unresolved) = zip(*records)
    samples = np.asarray(times)
    total = samples[:, -1]
    qtiles = quantiles(total, 1e-6)
    over8, over16 = violations(total, 8.), violations(total, 16.)
    if over8["ratio"] <= miss_limit and qtiles["p99"] <= 8.:
        decision = "支持 125 Hz 单速率回放预算"
    elif over16["ratio"] <= miss_limit and qtiles["p99"] <= 16.:
        decision = "建议 62.5 Hz+125 Hz 双速率"
    else:
        decision = "本次回放不支持 62.5 Hz 滤波预算"
    data = {name: quantiles(samples[:, axis], 1e-6) for axis, name in enumerate((
        "geometry_ms", "jacobian_ms", "assembly_ms", "qp_and_validation_ms", "validation_ms", "total_cycle_ms"))}
    exceeds = np.max(accel_over, axis=1) > FEASIBILITY_TOL
    accepted_strict = np.isin(tiers, (1, 2))
    bad_accepted = accepted_strict & (np.asarray(residuals) > FEASIBILITY_TOL)
    output = {
        "frames": len(records), **data, "over_8ms": over8, "over_16ms": over16, "frequency_decision": decision,
        "status_counts": dict(Counter(map(str, statuses))), "tiers": {str(t): tiers.count(t) for t in (1, 2, 3)} if runner.strict else None,
        "input_hold_frames": sum(holds), "escalation_count": sum(escalations),
        "escalation_tick_ids": [int(tape["tick"][i]) for i, escalated in zip(indices, escalations) if escalated],
        "strict_accepted_hard_violation_frames": int(bad_accepted.sum()) if runner.strict else None,
        "strict_accepted_max_hard_residual": float(np.max(np.asarray(residuals)[accepted_strict], initial=0.)) if runner.strict else None,
        "strict_accepted_reference_max_hard_residual": float(np.max(np.asarray(reference_residuals)[accepted_strict], initial=0.)) if runner.strict else None,
        "brake_max_predicted_hard_residual": max((float(r) for r in stop_residuals if r is not None), default=None),
        "brake_min_travel_margin": min((float(r) for r in stop_margins if r is not None), default=None),
        "brake_max_stop_ticks": max((int(t) for t in stop_ticks if t is not None), default=0),
        "max_slack": max(slacks), "acceleration_exceedance_frames": int(exceeds.sum()),
        "nonfinite_emitted_commands": 0,
        "max_joint_step_radps": float(np.max(np.asarray(deltas)[:, 2:])),
        "max_acceleration_step_excess": float(np.max(accel_over)),
        "recomputed_geometric_rows": int(sum(recomputed)), "queried_pairs": int(sum(queries)),
        "unresolved_queries": int(sum(unresolved)),
    }
    if runner.strict and "tier" in tape:
        output["tier_matches_live"] = int(np.count_nonzero(np.asarray(tiers) == tape["tier"][indices]))
    return output


def benchmark_upgrade(args, tape):
    validate_upgrade_tape(tape)
    indices = np.arange(len(tape["tick"]))
    if args.limit:
        indices = indices[:args.limit]
    if not len(indices):
        raise ValueError("Empty v2 replay")
    dt = float(tape.get("dt", .008))
    acceleration = np.asarray(tape.get("accel", DEFAULT_ACCEL), dtype=float)
    budget_ms = float(tape.get("qp_budget_ms", 3.))
    root = Path(__file__).resolve().parent
    result = {"mode": "upgrade_ab", "tape_sha256": hashlib.sha256(args.tape.read_bytes()).hexdigest(),
              "source_tape_sha256": str(tape["source_tape_sha256"].item()) if "source_tape_sha256" in tape else None,
              "native_library_sha256": hashlib.sha256(args.library.read_bytes()).hexdigest(),
              "geometry_sources_sha256": {name: hashlib.sha256((root / name).read_bytes()).hexdigest() for name in (
                  "geometry.cpp", "geometry_batch.cpp", "fast_geometry.cpp")},
              "platform": platform.platform(), "machine": platform.machine(), "python": sys.version.split()[0],
              "target_machine_class": platform.system() == "Linux" and platform.machine().lower() in ("arm64", "aarch64"),
              "warmup_frames": min(args.warmup, len(indices)), "gc": args.gc_mode, "dt_s": dt, "qp_budget_ms": budget_ms,
              "acceleration_limits": acceleration.tolist(), "solvers": {"daqp": version("daqp"), "osqp": version("osqp")},
              "source_frame_count": int(tape.get("source_frame_count", len(tape["tick"]))),
              "source_tier2_replacements": tape.get("source_tier2_replacements", np.empty((0, 2), dtype=int)).tolist(),
              "first_last_tick": list(map(int, tape["tick"][indices[[0, -1]]])),
              "inputs": "Both architectures use identical v2 snapshots, original c/limits and recorded preceding commands."
                        " Only mapped converged geometric rows may be replaced. Other rows, including the closed chain, are identical.",
              "timing": "World geometry through candidate command. Excludes independent report-only output audit, initialization,"
                        " I/O, perception, actuator, physics, broad-phase pair selection and scheduler wait."
                        " Samples are treated as 8 ms one-step replays.", "paths": {}}
    for name, strict in (("legacy_gjk_osqp", False), ("fast_daqp_three_tier", True)):
        runner = UpgradeRunner(args, tape, strict, dt, acceleration, budget_ms)
        was_enabled = gc.isenabled()
        gc.collect()
        (gc.enable if args.gc_mode == "on" else gc.disable)()
        try:
            for i in indices[:args.warmup]:
                runner.sample(i)
            records = [runner.sample(i) for i in indices]
        finally:
            (gc.enable if was_enabled else gc.disable)()
        record = summarize_run(records, indices, tape, runner, args.deadline_miss_limit)
        result["paths"][name] = record
        print(f"{name}: {record['frames']} frames, p99 {record['total_cycle_ms']['p99']:.3f} ms, "
              f">8 ms {record['over_8ms']['ratio']:.2%}, acceleration exceedances {record['acceleration_exceedance_frames']}")
        print(record["frequency_decision"], flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf-8")
    return result
